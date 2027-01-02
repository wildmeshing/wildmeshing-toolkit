#pragma once

#include <wmtk/components/simwild/SimWildMesh.h>
#include <wmtk/components/simwild/TagSets.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/simplex/Simplex.hpp>
#include <wmtk/threading/dynamic_parallel_for.hpp>
#include <wmtk/threading/enumerable_thread_specific.hpp>
#include <wmtk/utils/FeatureInputs.hpp>
#include "GrowthShared.hpp"
#include "InputDistance.hpp"
#include "Parameters.h"
#include "TrackedFeatures.hpp"

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace wmtk::components::topological_growth {

template <int D>
class Growth;
class GrowthOperation3d;

/// What Growth keeps of a vertex. The flags are not exclusive; m_is_on_surface is their union.
class VertexExtra
{
public:
    int label = 0;
    /// On I: the entry of Parameters::offsets whose input it is on; else -1.
    int offset = -1;
    bool m_is_on_input = false;
    bool m_is_on_offset = false; // on the front, while Growth remeshes
    bool m_is_on_region = false;
};

class EdgeAttributes
{
public:
    int label = 0;
};

class FaceExtra
{
public:
    int label = 0;
};

class TetExtra
{
public:
    int label = 0;
};

/**
 * @brief The tet mesh that Growth works on: simwild's mesh with the labels of O. The 2D twin is
 * GrowthMesh2d.
 *
 * Tracked faces: region faces (class 0: a region's boundary or a face tag, also under the front)
 * and, while Growth remeshes, front faces (OFFSET_SURFACE_CLASS). The domain wall is not tracked.
 */
class GrowthMesh3d : public simwild::SimWildMesh
{
public:
    GrowthMesh3d(Parameters& params, int num_threads = 0)
        : simwild::SimWildMesh(params, params.eps, num_threads)
        , m_offset_params(params)
    {
        // Growth's data is resized, protected and rolled back with the base's slots.
        m_vertex_attr_group.add(&m_vertex_extra);
        m_face_attr_group.add(&m_face_extra);
        add_edge_attributes(&m_edge_attribute);
        m_tet_attr_group.add(&m_tet_attribute);
        m_tet_attr_group.add(&m_tet_extra);
        p_tet_attrs = &m_tet_attr_group;
    }

    /// The base holds only wmtk::OptimizerParameters; this is the same object, typed.
    Parameters& m_offset_params;

    wmtk::AttributeCollection<VertexExtra> m_vertex_extra;
    wmtk::AttributeCollection<EdgeAttributes> m_edge_attribute;
    wmtk::AttributeCollection<FaceExtra> m_face_extra;
    wmtk::AttributeCollection<TetExtra> m_tet_extra;
    AttributeContainerGroup m_tet_attr_group;

    static constexpr int OFFSET_SURFACE_CLASS = 1;

    /**
     * @name From the input to Growth
     * @{
     */
    /// simwild's init_from_image(), then the output tags, the selection names and the region sides.
    void init_from_input(const simwild::InputData& in);
    /// Labels I and builds each input's distance. Refuses two inputs that share a tet.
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
    /// A vertex on several inputs, and their entries, ascending; VertexExtra::offset is the first.
    std::map<size_t, std::vector<size_t>> m_shared_vertex_entries;

    /// The rounds Growth ran, and whether it converged, for the report.
    int m_loop_turns = 0;
    bool m_converged = false;
    /// The distance to I over the target distance, by vid; Growth sets it at its end.
    std::vector<double> m_distance_over_target;
    std::vector<std::pair<std::string, std::vector<double>>> output_fields() const
    {
        if (m_distance_over_target.empty()) return {};
        return {{"distance_over_target", m_distance_over_target}};
    }

    /**
     * @name Names
     * By ids past m_tags_count a selection names face tags, edge tags and point labels; each map
     * takes such an id to the engine's label.
     * @{
     */
    std::map<int64_t, int> m_face_tag_bit; // -> simwild's m_face_tag_names
    std::map<int64_t, int> m_edge_tag_bit; // -> simwild's m_feature_edge_names
    std::map<int64_t, int> m_point_tag_bit; // -> simwild's m_point_names
    utils::FeatureInputs m_input_features;
    /// The tags of a tet as a selection reads them; kAmbient for a tet of the background.
    CellTag region_of(size_t tid) const;
    CellTag face_own_tags_held(size_t fid) const;
    bool edge_has_tag(size_t eid, int bit) const;
    bool vertex_has_point(size_t vid, int bit) const;
    /// @}

    /**
     * @name The tracked features
     * Read from the input's tags before Growth writes the output tags; each simplex is in one.
     * @{
     */
    using TrackedFeatures = topological_growth::TrackedFeatures;
    int tracked_feature_t(TrackedFeatures& tf, size_t tid);
    int tracked_feature_f(TrackedFeatures& tf, const std::array<size_t, 3>& f);
    int tracked_feature_e(TrackedFeatures& tf, size_t a, size_t b);
    int tracked_feature_v(TrackedFeatures& tf, size_t v);
    bool one_tag_set(const std::vector<size_t>& tids) const;
    bool face_has_own_tag(const std::array<size_t, 3>& f) const;
    /// A tet at the edge or vertex, all in one region with no own tags, so the simplex has the
    /// region's feature; -1 if none.
    size_t plain_tet_at_edge(size_t a, size_t b) const;
    size_t plain_tet_at_vertex(size_t v) const;
    /// @}

    /**
     * @name The front
     * @{
     */
    bool cell_is_offset_band(const size_t tid) const { return m_tet_extra[tid].label == 2; }
    bool face_is_offset(const size_t fid) const
    {
        return m_face_attribute[fid].m_is_surface_fs &&
               m_face_attribute[fid].m_surface_class == OFFSET_SURFACE_CLASS;
    }
    bool face_is_region(const size_t fid) const
    {
        return m_face_attribute[fid].m_is_surface_fs &&
               m_face_attribute[fid].m_surface_class != OFFSET_SURFACE_CLASS;
    }
    /// Whether a face is on the front, by the labels as they are now: a band tet on one side, and
    /// on the other a tet outside O or the domain wall.
    bool face_is_offset_surface_live(const Tuple& f) const;

    /// The front is tracked and held in m_offset_envelope.
    bool m_growth_remeshes = false;
    std::shared_ptr<Envelope> m_offset_envelope;
    void build_offset_envelope(double eps);
    /// Tracks the front: class and flags. Also computes the quality of every tet.
    void label_offset_boundary();
    /// The order of every vertex, for the engine's link condition.
    void init_vertex_order();
    /// Writes m_is_on_offset of one vertex from the labels. It never reads the flag or a face's
    /// class, so no wrong value can spread; m_is_on_surface, a union, is left alone.
    void refresh_offset_membership(size_t vid);

    /// A front face and its normal out of O, twice the face's area long.
    struct FrontFace
    {
        std::array<size_t, 3> vids;
        Vector3d n;
    };
    /// The front face `vids` of the band tet `band`; none if it has no area.
    std::optional<FrontFace> front_face(const std::array<size_t, 3>& vids, size_t band) const;
    /// Degrees between a front face's normal and the gradient of the distance at its centroid: 0
    /// along the field, 180 back to I, NaN with no gradient.
    double field_angle(const FrontFace& f) const;
    /// Normals within foldover_angle of opposite, and one face more than that from the field or
    /// not measurable. Two opposite faces along the field are a ridge of the level set.
    bool is_fold(const FrontFace& a, const FrontFace& b) const;
    /// Whether edge (a, b), with exactly two front faces, is a fold. Reads the tets at a alone.
    bool edge_is_fold(size_t a, size_t b) const;
    size_t count_folds() const;
    /// @}

    /**
     * @name The output tags
     * @{
     */
    /// Each band tet takes the output tags of its entry (`entries` by tid) in place of its own; its
    /// overlays stay. A face inside the band loses its face tags, but one of I.
    void set_offset_tags(const std::vector<size_t>& entries);
    /// Then a region face stays tracked only if it still bounds two regions or is of I: else it
    /// would be held as a surface that bounds nothing.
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
        std::vector<TetrahedronConnectivity> cells;
        std::decay_t<decltype(m_vertex_attribute.m_attributes)> vertex_attribute;
        std::decay_t<decltype(m_vertex_extra.m_attributes)> vertex_extra;
        std::decay_t<decltype(m_edge_attribute.m_attributes)> edge_attribute;
        std::decay_t<decltype(m_feature_edge_attribute.m_attributes)> feature_edge_attribute;
        std::decay_t<decltype(m_face_attribute.m_attributes)> face_attribute;
        std::decay_t<decltype(m_face_extra.m_attributes)> face_extra;
        std::decay_t<decltype(m_tet_attribute.m_attributes)> tet_attribute;
        std::decay_t<decltype(m_tet_extra.m_attributes)> tet_extra;
        const std::vector<size_t>& cells_at(const size_t v) const
        {
            return vertices[v].m_conn_tets;
        }
        const std::array<size_t, 4>& vids(const size_t c) const { return cells[c].m_indices; }
        bool inO(const size_t c) const { return tet_extra[c].label != 0; }
        /// Whether a simplex with that many cells in O and off O was on the front. 2D and 3D
        /// differ: in 2D one on the boundary of the domain was.
        static bool on_front(const size_t in, const size_t off) { return in > 0 && off > 0; }
    };
    /// Copies the entries of a vertex or a tet to `kept`, or back.
    void copy_vertex(Copy& kept, size_t v, bool back);
    void copy_cell(Copy& kept, size_t c, bool back);
    /// Removes the vertices and tets with these ids and above. Their ids are never used again.
    void remove_from(size_t first_vertex, size_t first_cell);
    /// Computes the quality of a tet anew; its AMIPS energy.
    double read_energy(size_t c);
    void swap_all()
    {
        swap_all_edges_all();
        swap_all_faces();
    }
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
    bool vertex_has_tracked_face(size_t vid) const;
    bool vertex_has_region_face(size_t vid) const;

    /// Runs fn(begin, end) over [0, n) in chunks on the mesh's threads. Every item reads the mesh
    /// only and writes its own slots, so the result does not depend on the thread count.
    template <typename F>
    void diagnostic_parallel_for(const size_t n, const size_t chunk, F&& fn) const
    {
        wmtk::threading::dynamic_parallel_for(n, std::max(1, NUM_THREADS), chunk, fn);
    }
    static constexpr size_t kDiagnosticChunk = 64;

    /**
     * @name The engine's hooks
     * @{
     */
    bool is_open_boundary_edge(const Tuple& e) override
    {
        return is_order_2_edge({{e.vid(*this), e.switch_vertex(*this).vid(*this)}});
    }
    bool collapse_is_order_2_edge(const std::array<size_t, 2>& e) override
    {
        return is_order_2_edge(e);
    }
    /// Flips of the diagonal on a tracked surface keep its topology; both kinds need them.
    bool allow_surface_swap() const override { return true; }
    bool vertex_is_on_surface(size_t vid) const override;
    bool face_is_on_surface(size_t fid) const override;

    /// A region face: the envelopes of its labels, read from `attr`, as the new face's slot can
    /// still hold a recycled face's. A front face: m_offset_envelope.
    std::shared_ptr<Envelope> surface_envelope_for_face(
        const std::array<size_t, 3>& vids,
        const FaceAttributes& attr) const override
    {
        // Before the lookup: a split asks about its parent face too, which is gone by then.
        if (attr.m_is_surface_fs && attr.m_surface_class != OFFSET_SURFACE_CLASS) {
            return TetOptimizerMesh::surface_envelope_for_face(vids, attr);
        }
        const auto found = try_tuple_from_face(vids);
        if (!found) return m_envelope; // the parent face of a split, of the front
        const Tuple& f = std::get<0>(*found);
        if (!face_is_offset_surface_live(f)) {
            return TetOptimizerMesh::surface_envelope_for_face(vids, attr);
        }
        const bool on_wall = !f.switch_tetrahedron(*this);
        return m_growth_remeshes && !on_wall ? m_offset_envelope : nullptr;
    }
    /// For a collapse with both ends held: the union of the held faces, so that a vertex cannot
    /// cross a solid of the input onto another of its surfaces. None if an end is on the front.
    std::shared_ptr<Envelope> collapsing_edge_envelope(size_t v1, size_t v2) const override
    {
        if (m_vertex_extra[v1].m_is_on_offset || m_vertex_extra[v2].m_is_on_offset) return nullptr;
        return vertex_is_held(v1) && vertex_is_held(v2) ? m_envelope : nullptr;
    }
    /// What the smoother pulls a vertex to: one on an input curve to its tube, held face or not; a
    /// held one to the envelopes of its faces' labels; one of the front alone to the front's.
    std::shared_ptr<Envelope> smoothing_energy_envelope(const size_t vid) const override
    {
        if (vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::feature)) {
            return tagged_edge_pull_envelope(vid);
        }
        if (vertex_is_held(vid)) return TetOptimizerMesh::smoothing_energy_envelope(vid);
        if (m_growth_remeshes && m_vertex_extra[vid].m_is_on_offset) return m_offset_envelope;
        return nullptr;
    }
    /// Also: a move of a front vertex keeps it at the level set (GrowthOperation3d::move_allowed())
    /// and takes no tet outside O further past its region (region_excess()).
    bool smoothing_position_is_allowed(size_t vid, const Vector3d& p) const override;
    bool smooth_before(const Tuple& t) override;

    /// simwild's is 1, for energies relative to its targets per tag; Growth's are not relative.
    double optimization_stop_metric() const override { return m_params.stop_energy; }
    /// TetWild's: ranked by the energy, not by simwild's targets per tag.
    size_t refine_sizing_around_worst(double max_metric) override;

    bool split_face_before(const Tuple& t) override;
    bool split_face_after(const Tuple& t) override;
    bool split_tet_before(const Tuple& t) override;
    bool split_tet_after(const Tuple& t) override;
    bool invariants(const std::vector<Tuple>& tets) override;

    bool split_before_cells(const Tuple& edge, const std::vector<Tuple>& parents) override;
    bool split_after_cells(size_t v1, size_t v2, size_t v_new, const std::vector<Tuple>& children)
        override;
    bool split_adjust_position(size_t v_new, const std::vector<Tuple>& children) override;

    /// The link condition for every collapse, not only where both ends are on a tracked surface: O
    /// can be a thin shell, and a collapse with one end inside it can pinch its two sides together.
    bool collapse_edge_before(const Tuple& t) override;
    bool collapse_edge_after(const Tuple& t) override;
    void collapse_after_vertex(size_t v1, size_t v2) override;

    /// The tags and the label of the tets a swap makes. A flip of a tracked surface is refused if
    /// it changes the front, mixes two surfaces or crosses a junction.
    bool swap_before_interior(const std::vector<size_t>& tids) override;
    bool swap_before_surface(
        const std::vector<size_t>& tids,
        size_t a,
        size_t b,
        size_t c,
        size_t d) override;
    bool swap_after_cells(const std::vector<size_t>& tids, bool is_surface_flip) override;

    /// Refuses an operation that makes a new fold; a collapse carries a fold of the removed vertex
    /// to the kept one.
    void tracked_surface_before(const std::vector<size_t>& vs, bool all) override;
    bool tracked_surface_after(const std::vector<size_t>& vs, bool all) override;
    /// @}

private:
    friend class Growth<3>; // it calls the engine's protected functions
    friend class GrowthScaffold3d;
    friend class GrowthOperation3d;
    /// Set while Growth remeshes: the smoothing and the folds ask it about the distance to I.
    GrowthOperation3d* m_growth = nullptr;

    /// Labels the input of entry k alone (label 1), on cleared labels.
    void label_offset(size_t k);
    /// Gives a tet, a face or an edge the label 1, and its faces, edges and vertices with it.
    void label_tet(size_t tid);
    void label_face(const Tuple& f);
    void label_edge(const Tuple& e);
    InputDistance input_distance() const;
    void simplicial_embedding();

    /// Holds the edges of I on no face of I, in a tube, and the isolated points of I. The tubes of
    /// simwild's curves are made again from the embedded edges.
    void hold_curves_and_points();
    /// The edge tags with an edge off I; held_by_edge_tag(): one of `tags` is none of them, so its
    /// tube lies around I.
    LabelIds edge_tags_off_input() const;
    static bool held_by_edge_tag(const LabelIds& tags, const LabelIds& off);
    /// By eid: whether the edge is on a face of I.
    std::vector<char> edges_on_input_faces() const;

    /// Whether a tracked face at vid is held in the envelopes of its labels: all are but faces of
    /// the front alone.
    bool vertex_is_held(size_t vid) const;
    /// Whether a face has a face tag, or its two sides differ: a tet's tags, of a band tet its
    /// overlays alone, as the output tags replaced the rest.
    bool face_bounds_regions(const Tuple& f) const;
    bool is_order_2_edge(const std::array<size_t, 2>& e) const { return get_order_of_edge(e) == 2; }

    /// The boundary of each tag's region at load, oriented out of it. The boundaries under the band
    /// are untracked, so only this keeps the tets outside O at the front inside their regions.
    struct RegionSide
    {
        int64_t tag = 0;
        std::shared_ptr<Envelope> env; // around the boundary's faces, for nearest points
        std::vector<Vector3d> face_n; // per face, unit, out of the region
        std::vector<Vector3d> vert_n; // per vertex, the sum of its faces' normals
        std::map<std::array<size_t, 2>, Vector3d> edge_n; // per edge, the same
        size_t n_vertices = 0;
    };
    std::vector<RegionSide> m_region_sides;
    void build_region_sides();
    /// How far front vertex vid at p takes a tet outside O past its region: the largest distance of
    /// p past such a boundary, less the envelope's width; 0 if none.
    double region_excess(size_t vid, const Vector3d& p) const;
    mutable wmtk::threading::enumerable_thread_specific<double> m_region_excess_pre; // smoothing
    wmtk::threading::enumerable_thread_specific<double> m_collapse_region_pre;
    mutable wmtk::threading::enumerable_thread_specific<Vector3d> m_smooth_from;

    /// The band tet of the face between ta and tb (-1: the wall) if it is on the front; else -1.
    size_t band_tet_at_front(size_t ta, size_t tb) const;
    /// The faces at edge (a, b), found from a's tets alone: another thread may hold b's other tets.
    struct EdgeFace
    {
        size_t c; // the face is (a, b, c)
        std::array<size_t, 2> tets; // ascending; the second is -1 on the domain wall
    };
    std::vector<EdgeFace> faces_at_edge(size_t a, size_t b) const;
    /// The edges of the tracked faces with a corner among vs that are folds.
    std::vector<std::array<size_t, 2>> folds_around(const std::vector<size_t>& vs) const;
    wmtk::threading::enumerable_thread_specific<std::vector<std::array<size_t, 2>>> m_folds_before;

    /**
     * @name The labels through the engine's operations
     *
     * The vertices carry the labels of faces and edges: new ones start at 0, and a slot can hold
     * another's label. close_labels() closes them after.
     * @{
     */
    struct Labels // of the faces and edges of some tets, by their sorted vertices, ascending
    {
        std::vector<std::pair<std::array<size_t, 3>, int>> faces;
        std::vector<std::pair<std::array<size_t, 2>, int>> edges;
    };
    /// With `from`, that vertex is renamed `to`, as a collapse does: two simplices that become one
    /// combine their labels, and those with both vertices go.
    void capture_labels(
        const std::vector<size_t>& tids,
        Labels& out,
        size_t from = -1,
        size_t to = -1) const;
    void assign_labels(const std::vector<size_t>& tids, const Labels& captured);
    /// Closes the labels over the tets an operation made (closed_label()) and sets m_is_on_input
    /// of their corners. Only raises: a carried label stays.
    void close_labels(const std::vector<size_t>& tids);
    wmtk::threading::enumerable_thread_specific<Labels> m_labels_swap, m_labels_collapse;
    /// @}

    /// What a split carries, by the old simplices' sorted vertices. A new simplex in an old one of
    /// its own dimension takes all it has; any other is on no surface and starts empty.
    struct SplitCache
    {
        std::vector<size_t> split;
        bool on_region = false;
        std::vector<std::pair<std::array<size_t, 4>, std::pair<simwild::TetAttributes, TetExtra>>>
            tets;
        Labels labels;
        // Of a face's or a tet's split alone; the engine carries them through an edge's.
        std::map<std::array<size_t, 3>, FaceAttributes> face_tags;
        std::map<std::array<size_t, 2>, FeatureEdgeAttributes> edge_tags;
    };
    wmtk::threading::enumerable_thread_specific<SplitCache> m_split_cache;
    void split_before(std::vector<size_t> split, const std::vector<size_t>& tids);
    /// What the new vertex and the children take, but the tags of the faces and edges.
    void split_after(size_t v_new);
    /// A split at the centroid, which carries the faces' and edges' tags itself.
    void centroid_split_before(std::vector<size_t> split, const std::vector<size_t>& tids);
    void centroid_split_after(size_t v_new);

    /// Growth's own rules for a collapse of v1 into v2, then what collapse_after_vertex() needs.
    bool collapse_rules_and_state(size_t v1, size_t v2, double edge_length);
    /// The link of the collapsing edge: only v2 and these can leave the front or a region's
    /// boundary, as only the faces (v1, v2, w) go.
    wmtk::threading::enumerable_thread_specific<std::vector<size_t>> m_collapse_edge_link;

    /// A swap inside one region and one side of the front: the tag set and label of its tets.
    wmtk::threading::enumerable_thread_specific<CellTag> m_swap_tag;
    wmtk::threading::enumerable_thread_specific<int> m_swap_label;
    /// A flip on a tracked surface: a vertex of the ring other than the flip's four names its side,
    /// and a new tet takes that side's tags and label. Refused if a vertex is seen with two sides.
    struct SwapSurfaceSides
    {
        std::map<size_t, std::pair<CellTag, int>> by_vertex;
        /// The surface loses (a,b,c) and (a,b,d) and gains (a,c,d) and (b,c,d): the vertices whose
        /// place on it can change.
        std::array<size_t, 4> abcd{};
        bool on_complex = false; // the two replaced faces are of I
    };
    wmtk::threading::enumerable_thread_specific<SwapSurfaceSides> m_swap_sides;
};

} // namespace wmtk::components::topological_growth
