#pragma once

#include <wmtk/MeshData.hpp>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <type_traits>

#include <wmtk/TetMesh.h>
#include <wmtk/TetOptimizerMesh.h>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/optimization/EnergySum.hpp>
#include <wmtk/optimization/solver.hpp>
#include <wmtk/simplex/Simplex.hpp>
#include <wmtk/threading/dynamic_parallel_for.hpp>
#include <wmtk/threading/enumerable_thread_specific.hpp>
#include <wmtk/utils/FeatureInputs.hpp>
#include "ExactBandIntegral.hpp"
#include "OffsetPotential.hpp"
#include "Parameters.h"

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <wmtk/utils/EnableWarnings.hpp>
// clang-format on

using CellTag = std::set<int64_t>;

namespace wmtk::utils {
class WindingNumberHierarchy;
}


namespace wmtk::components::topological_offset {

class SimplicialComplexBVH;

const int64_t TEMP_OFFSET_TET_TAG = -1;
const CellTag TEMP_OFFSET_TET_TAG_SET{TEMP_OFFSET_TET_TAG};


// for all attributes:
// label: 0=default, 1=input, 2=offset

/**
 * The label is CLOSED: a face, edge or vertex of a simplex carries that simplex's label, the input
 * complex (1) winning over the band (2) and both over 0 -- the rule label_input_complex() and the
 * band growth in construct_offset() write. A face, edge or vertex may also carry 1 of its own (a
 * sheet, wire or point complex). This is the one way two labels combine; the optimization's
 * operations restore the closure with it (TopoOffsetTetMesh::close_labels()).
 */
inline int closed_label(const int a, const int b)
{
    if (a == 1 || b == 1) return 1;
    if (a == 2 || b == 2) return 2;
    return 0;
}

/**
 * @brief Per-vertex data the shared 3D optimizer knows nothing about.
 *
 * Position, rounding, bbox membership, order, sizing and partition live on
 * wmtk::TetOptimizerMesh::VertexAttributes. The three flags here say which tracked surface a
 * vertex belongs to; the base's m_is_on_surface is their union, and they are not exclusive -- a
 * vertex where the offset surface meets another region's boundary carries both. The 2D twin is
 * VertexExtra2d.
 */
class VertexExtra
{
public:
    int label = 0;
    /// The entry of Parameters::offsets whose input complex this vertex is on (label 1), set by
    /// label_input_complex(); -1 on every other vertex, a split's new vertex included.
    int offset = -1;
    /// The labels of the input points on this vertex, bit j for the base's m_point_names[j]: set
    /// at load (init_from_image()), carried by the construction, which only splits, and cleared
    /// by hold_curves_and_points(), from which on the anchors carry them
    /// (TopoOffsetTetMesh::vertex_has_point()).
    LabelIds point_inputs;
    bool m_is_on_input = false; // on the input complex
    bool m_is_on_offset = false; // on the offset surface itself
    bool m_is_on_region = false; // on some OTHER tag region's boundary
    /// The input-complex vertex this offset vertex was split off from by marching_tets(): the
    /// marched edge's endpoint on the complex. -1 for every vertex the march did not make. Written
    /// into the output .msh by save_offset_correspondence; not maintained by the optimization.
    /// The 2D twin is VertexExtra2d::m_corr_input_vid.
    int64_t m_corr_input_vid = -1;
    /// m_corr_input_vid came with the input, from an earlier offset (topological_offset.cpp), not
    /// from this run's march. split_edge_before() throws rather than cut this vertex's edge to the
    /// vertex it names.
    bool m_corr_carried = false;

    /// Which split pass created this vertex, from wmtk::TetOptimizerMesh::m_op_epoch; 0 means not
    /// created by an optimization split. Read only by the needle diagnostics' per-vertex lines.
    /// Assigned at each split, never OR'd -- a recycled slot carries a dead vertex's epoch.
    uint32_t m_born_epoch = 0;

    /// Placed by a label growth split (growth_splits()): at the level set to the last double, so
    /// never split again. Read by growth only.
    bool m_growth_split_point = false;

    /// How much the vertex's latest front solve changed its own error,
    /// |r(after) - r(before)| / front_conv_frac() (r = relative_residual()), in bars -- 0 for a
    /// move that was refused and rolled back -- and the operation group that solve ran in
    /// (TopoOffsetTetMesh::m_smooth_group; -1 = none yet). The debug frames' front_last_change.
    double m_front_change = 0.;
    int m_front_change_group = -1;
};


class EdgeAttributes
{
public:
    int label = 0; // label: 0=default, 1=input, 2=offset
    /// The input's edge tags this edge tiles, bit j for TopoOffsetTetMesh::m_feature_edge_names[j]:
    /// set at load (init_from_image()), carried by the construction's own splits, which copy
    /// this whole, and cleared by hold_curves_and_points(), from which on the engine's feature
    /// tags carry the curves through every operation (TopoOffsetTetMesh::edge_has_tag()).
    LabelIds feature_inputs;
};


/// Per-face construction label; the surface tags themselves are the base's
/// wmtk::SurfaceTagAttributes. Registered with m_face_attr_group.
class FaceExtra
{
public:
    int label = 0; // label: 0=default, 1=input, 2=offset
    /// The face lies on the input's envelope surface group (within its envelope): selectable as
    /// the complex by name, held in that group's envelope. Re-derived by classify_sheet_faces() and
    /// read only before the optimization starts; the optimization's operations carry it with the
    /// label (see m_face_extra in TopoOffsetTetMesh). The 2D twin is EdgeExtra2d::on_curve.
    bool on_sheet = false;

    /// Two faces that a collapse makes one, as the base's SurfaceTagAttributes::merge(): the
    /// labels combine by closed_label(), on_sheet is the OR.
    void merge(const FaceExtra& o)
    {
        label = closed_label(label, o.label);
        on_sheet = on_sheet || o.on_sheet;
    }
};


class TetAttributes
{
public:
    int label = 0; // label: 0=default, 1=input, 2=offset
    CellTag tag;
    double m_quality = 0; // AMIPS energy, kept up to date by smoothing
    /**
     * Rest shape of a plastic cell (TopoOffsetTetMesh::cell_is_plastic(), use_rest_pose): the
     * tet's corners as last stamped, in the oriented order. Stamped for every plastic cell when
     * the loop starts and after every smoothing pass (smoothing_pass_done()), and, in
     * the operations, for every cell a split or a swap creates or a collapse changes, at the
     * change and before the operation's energy rule reads it -- so every rule reads up-to-date
     * rests. Read only while the cell is plastic.
     */
    bool rest_valid = false;
    std::array<Vector3d, 4> rest_pos;
};


/**
 * @brief The offset's tet mesh, on the shared 3D optimizer.
 *
 * Mirrors TopoOffsetTriMesh one dimension up: the construction phase (simplicial embedding,
 * marching tets, growing the band) is entirely its own, and the optimization phase that follows
 * is wmtk::TetOptimizerMesh's, with the offset supplying only policy through the hooks.
 *
 * Two surfaces are tracked. Every tag-region boundary (the input complex's included) keeps the
 * primary class 0; the offset surface is OFFSET_SURFACE_CLASS, the faces across which the
 * incident tet labels differ. The domain wall is not tracked: the box rule holds it, as in
 * tetwild and simwild. Which class-0 faces an envelope holds is face_is_held()'s; only the
 * offset surface is driven toward target_distance.
 */
class TopoOffsetTetMesh : public wmtk::TetOptimizerMesh
{
public: // mode for splitting in marching tets
    enum class EdgeSplitMode {
        Midpoint = 0, // construction: simplicial embedding AND marching_tets
        SphereTrace = 1, // marching_tets (construction_mode): sphere tracing along the edge to
                         // d(x) = m_construction_distance, midpoint when the trace leaves the
                         // edge
        Optimization = 5 // the optimization phase; the shared engine places the vertex
    };

public:
    std::array<size_t, 4> m_init_counts = {{0, 0, 0, 0}};
    size_t m_tags_count;
    /// Tag id of the input's envelope surface group (the .msh triangle elements), or -1. An open
    /// sheet has no tet set whose boundary it is, so it is selectable only through this tag:
    /// a selection (offsets) naming it makes the sheet the complex and the band grows on both of its
    /// sides. The 2D twin is m_curve_tag.
    int64_t m_sheet_tag = -1;
    /// Face tags, read from the input's tagged faces: bit j of a face's input set is
    /// m_face_tag_names[j]. Each name is also a tag id (m_face_tag_bit: id -> bit) so that
    /// a selection (offsets) can name it, but not a tet tag: the ids lie past m_tags_count.
    std::vector<std::string> m_face_tag_names;
    std::map<int64_t, int> m_face_tag_bit;
    /// Whether `tag` names an open sheet: the envelope surface group or a face tag.
    bool is_sheet_tag(int64_t tag) const { return tag == m_sheet_tag || m_face_tag_bit.count(tag); }
    /// Edge tags, the feature curves tetwild and simwild write (a tet mesh's edge block): bit j is
    /// the base's m_feature_edge_names[j], each name a tag id a selection (offsets) can name
    /// (m_edge_tag_bit: id -> bit), past the face tags. Their curves as read, the geometry their
    /// tubes are built around (hold_curves_and_points()) without a reference, are
    /// m_input_features.
    std::map<int64_t, int> m_edge_tag_bit;
    utils::FeatureInputs m_input_features;
    /// Whether edge `eid` tiles edge tag `bit`: by EdgeAttributes::feature_inputs until
    /// hold_curves_and_points() tags the curves, by the engine's feature tags after.
    bool edge_has_tag(size_t eid, int bit) const;
    /// Point labels, the input points' (a tagged mesh's point block): bit j is the base's
    /// m_point_names[j], each name a tag id a selection (offsets) can name (m_point_tag_bit: id ->
    /// bit), an edge tag's id where the two share a name (init_from_image()).
    std::map<int64_t, int> m_point_tag_bit;
    /// Whether vertex `vid` is an input point of label `bit`: by VertexExtra::point_inputs until
    /// hold_curves_and_points() anchors the points, by its anchor's labels after.
    bool vertex_has_point(size_t vid, int bit) const;
    /// Set by hold_curves_and_points(): the engine's feature tags hold the edge tags, and its
    /// anchors the input points.
    bool m_edge_tags_held = false;
    /// The surface group as loaded, kept because the classification below is redone on demand.
    MatrixXd m_sheet_V;
    MatrixXi m_sheet_F;
    /**
     * @brief Mark the mesh faces that lie on the input's envelope surface group
     * (FaceExtra::on_sheet).
     *
     * Geometric, against the sheet's own envelope (the same eps the tag envelopes use), because the
     * .msh carries the sheet with its own vertices and there is no index to match on. Called
     * whenever the complex is labelled, not once at load: the flag is a property of a face and
     * nothing propagates it through split and collapse.
     */
    void classify_sheet_faces();
    /**
     * @brief The distance from p to the input complex as loaded, one-sided by the offset's
     * direction: 0 inside its solid for Out (its label-1 cells as init_input_complex_bvh()
     * captured them) and 0 outside it for In (the solid is then the selection, whose boundary is
     * the complex); the distance to m_input_complex_envelope everywhere else. Both: no solid.
     *
     * Inside means a winding number above 1/2 (wmtk::utils::winding_number_inside()) with respect
     * to the solid's boundary faces, oriented out of it (m_input_solid_winding); a point on that
     * boundary is not inside and is at distance 0 from the envelope's triangles anyway. A complex
     * with no cells has no inside. This is the distance SimplicialComplexBVH::squared_dist()
     * answered (inside any of its tets, else the distance to the tets' faces, the isolated
     * triangles, edges and points) until 2026-10-15, when the 3D offset's distance queries moved
     * onto the envelope: outside the solid the nearest point of the tets' faces is on its
     * boundary, which is what the envelope holds.
     */
    double input_complex_distance(const Vector3d& p) const;
    /// The distance from p to entry k of Parameters::offsets alone, as input_complex_distance()
    /// for the whole complex: one-sided by the entry's direction -- 0 inside its selection's cells
    /// for Out, 0 outside them for In, 0 nowhere for Both -- and the distance to its primitives
    /// elsewhere (infinite for an entry that selects nothing). The march traces each entry's
    /// edges on it. One entry: input_complex_distance() itself.
    double offset_distance(size_t k, const Vector3d& p) const;
    /// Whether cell tid is in entry k's selection: its tags satisfy the entry's expression (a cell
    /// carries no tag of a lower simplex, and no larger simplex adds any).
    bool cell_in_selection(const size_t k, const size_t tid) const
    {
        const ExpressionPtr& expr = m_offset_params.offsets[k].expression;
        return expr && expr->eval(m_tet_attribute[tid].tag);
    }
    /// Whether vertex v, off entry k's boundary, is inside its selection: its cells are all in it
    /// (off the boundary, they are all in it or all out of it).
    bool vertex_in_selection(const size_t k, const size_t v) const
    {
        for (const size_t t : get_one_ring_tids_for_vertex(v)) {
            if (!cell_in_selection(k, t)) return false;
        }
        return true;
    }
    /// The entry of the edge from a complex vertex v_in (label != 0) to v_out (label 0): v_in's,
    /// or, where v_in is on the boundaries of several entries that touch
    /// (m_shared_vertex_entries), the one whose selection's cells hold v_out (an In entry, or a
    /// Both entry's inward side: no band enters another entry's cells); v_out in none of them,
    /// in open space, the Out or Both entry whose level set reaches furthest along the edge --
    /// d_k(v_out) / target_k least, the rule band cells take (cell_piece()). The first if none.
    size_t edge_entry(const size_t v_in, const size_t v_out) const
    {
        const auto it = m_shared_vertex_entries.find(v_in);
        if (it == m_shared_vertex_entries.end()) return offset_of(v_in);
        for (const size_t k : it->second) {
            if (k < m_offset_has_cells.size() && m_offset_has_cells[k] &&
                vertex_in_selection(k, v_out))
                return k;
        }
        size_t best = it->second.front();
        double best_s = std::numeric_limits<double>::infinity();
        for (const size_t k : it->second) {
            if (m_offset_params.direction(k) == Parameters::Offset::Direction::In) continue;
            const double s =
                offset_distance(k, m_vertex_attribute[v_out].m_posf) / offset_target(k);
            if (s < best_s) {
                best_s = s;
                best = k;
            }
        }
        return best;
    }
    /// The entry of an edge (u, v) of the complex: an end's that is on one entry only; where both
    /// ends are shared (m_shared_vertex_entries), the first entry both are on.
    size_t complex_edge_entry(const size_t u, const size_t v) const
    {
        const auto iu = m_shared_vertex_entries.find(u);
        if (iu == m_shared_vertex_entries.end()) return offset_of(u);
        const auto iv = m_shared_vertex_entries.find(v);
        if (iv == m_shared_vertex_entries.end()) return offset_of(v);
        for (const size_t k : iu->second) {
            if (std::find(iv->second.begin(), iv->second.end(), k) != iv->second.end()) return k;
        }
        return offset_of(u);
    }
    /// Whether the edge from a complex vertex v_in (label != 0) to v_out (label 0) leads to the side
    /// of its entry's direction (edge_entry()): always but for In, where v_out must be inside the
    /// selection's cells.
    bool on_offset_side(const size_t v_in, const size_t v_out) const
    {
        const size_t k = edge_entry(v_in, v_out);
        if (m_offset_params.direction(k) != Parameters::Offset::Direction::In) return true;
        return vertex_in_selection(k, v_out);
    }
    /// Per complex vertex on the boundaries of several entries (entries that touch: their
    /// selections share it), those entries, ascending; VertexExtra::offset holds the first.
    /// label_input_complex().
    std::map<size_t, std::vector<size_t>> m_shared_vertex_entries;
    /// Two entries touch and not both are In: their bands can meet off the complex, and
    /// assign_band_regions() and place_piece() read each place's entry by the level sets.
    bool m_open_touch = false;
    /// Per entry, its complex by vertex ids, as label_input_complex() labels it, but for the
    /// closure of its own cells: what init_input_complex_bvh() extracts for that entry alone where
    /// entries touch (an In entry's boundary, a sheet, a curve, points), a face two entries share
    /// once for each.
    struct EntryComplex
    {
        std::set<std::array<size_t, 3>> faces;
        std::set<std::array<size_t, 2>> edges;
        std::set<size_t> vertices;
    };
    std::vector<EntryComplex> m_entry_complex;
    /// The entry of a band cell (label 2): its complex vertex's (VertexExtra::offset), or, at a
    /// vertex several entries share, the In one whose selection holds the cell -- by its tags
    /// before set_offset_tet_tags() overwrites them; after it, by the output tags it wrote
    /// (m_band_tags_entry), else by the winding number of the selection as captured
    /// (m_offset_queries) -- and else the Out or Both one whose level set holds its centroid most
    /// deeply, (d - target) / target least. 0 with one entry.
    size_t band_cell_entry(size_t tid) const;
    /// After set_offset_tet_tags(): each band cell's tag set as it wrote it (its entry's output
    /// tags), to that entry, for the tag sets exactly one entry writes. The operations carry the
    /// tags, so band_cell_entry() reads the entry exactly. MEASURED before (the winding number of
    /// the selection as captured; scan_1 frame 0, 48 touching In entries at 0.1 in an envelope of
    /// 0.124, 2026-11-17): after one collapse pass of the TetWild pass, band cells of cell_38
    /// whose centroids no winding put inside any selection took a neighbour's entry,
    /// close_labels() then labelled front faces as the complex, and the first swap pass threw
    /// "a tracked simplex has an empty input set".
    std::map<CellTag, size_t> m_band_tags_entry;
    /// `tags` without the overlays (m_overlay_tag_ids): what a band writes, or a region is, beneath
    /// the overlays laid over it. A band cell keeps its overlays (set_offset_tet_tags()), and so
    /// does a cell the clean-up flips, so its entry and its region are read without them.
    CellTag without_overlays(CellTag tags) const
    {
        for (const int64_t t : m_overlay_tag_ids) tags.erase(t);
        return tags;
    }
    /// `tags` with the overlays `own` carries: a cell's overlays are its own, laid over whatever it
    /// is or becomes.
    CellTag with_overlays_of(CellTag tags, const CellTag& own) const
    {
        for (const int64_t t : own)
            if (m_overlay_tag_ids.count(t)) tags.insert(t);
        return tags;
    }
    /// offset_distance() off its one side: +infinity where an In entry is 0 (outside its
    /// selection), so that the union of entries (input_complex_distance()) is not 0 there.
    double side_distance(size_t k, const Vector3d& p) const;
    /// Whether p is inside entry k's selection, by OffsetQuery::winding (the test side_distance()
    /// reads); true for an entry that has none, whose side is all of space. The 2D twin is
    /// TopoOffsetTriMesh::inside_selection().
    bool inside_selection(size_t k, const Vector3d& p) const;
    /// Per entry of Parameters::offsets: its selection has cells (label_input_complex()). An In
    /// entry without is dropped; the repulsion passes need one with.
    std::vector<bool> m_offset_has_cells;
    /// Per entry of Parameters::offsets: dropped by label_input_complex() (In, no cells).
    std::vector<bool> m_offset_dropped;
    /// offset_distance()'s engine for each entry, built by init_input_complex_bvh() only when
    /// there are several: the entry's primitives of m_phi_* (query engine, eps 0) and the
    /// winding-number hierarchy of its solid's boundary.
    struct OffsetQuery
    {
        std::shared_ptr<Envelope> envelope;
        std::shared_ptr<const wmtk::utils::WindingNumberHierarchy> winding;
    };
    std::vector<OffsetQuery> m_offset_queries;
    /// Per connected piece of the input complex (m_n_regions): the entry of Parameters::offsets it
    /// belongs to. All 0 for one entry.
    std::vector<int> m_region_offset;
    /// Per entry of Parameters::offsets: its complex is segments and points, no triangles (one
    /// entry: the whole complex). init_input_complex_bvh().
    std::vector<bool> m_offset_curves;
    bool offset_curves(const size_t k) const
    {
        return k < m_offset_curves.size() ? m_offset_curves[k] : m_phi_F.rows() == 0;
    }
    /// The entry of Parameters::offsets a complex vertex (label 1) is on: 0 when there is one, so
    /// that a complex labelled by hand (the unit tests) is that entry's.
    size_t offset_of(const size_t vid) const
    {
        return m_offset_params.offsets.size() <= 1 ? 0 : size_t(m_vertex_extra[vid].offset);
    }
    /// Entry k's target_distance; the run's when there is one entry, as offset_of().
    double offset_target(const size_t k) const
    {
        return m_offset_params.offsets.size() <= 1 ? m_offset_params.target_distance
                                                   : m_offset_params.offsets[k].target_distance;
    }
    /// input_complex_distance()'s inside test: the winding-number hierarchy of the rows of m_phi_F
    /// that bound the solid (m_phi_F_inner != 0), each oriented out of the label-1 cell it bounds.
    /// Built once by init_input_complex_bvh(), only when the complex has cells; null otherwise.
    std::shared_ptr<const wmtk::utils::WindingNumberHierarchy> m_input_solid_winding;

    /**
     * @brief The smooth offset potential, and with it the definition of the offset itself.
     *
     * The offset surface is the level set Phi = c. Built from the same extraction as
     * m_input_complex_envelope, so the two describe the same geometry and the same never-rebuilt
     * rule applies. See OffsetPotential for what Phi is. shared_ptr because OffsetEnergy3D holds
     * one per smoothing call.
     */
    std::shared_ptr<OffsetPotential3D> m_offset_potential;

    /// The band cell of front face (a, b, c), -1 if neither side is band.
    int64_t front_face_band_cell(size_t a, size_t b, size_t c) const;
    /// The field at front vertex vid, potential_for(vid): relative_residual(), residual_length()
    /// and gradient() at the vertex's position.
    double front_vertex_relative_residual(size_t vid) const;
    double front_vertex_residual_length(size_t vid) const;
    Vector3d front_vertex_field_gradient(size_t vid) const;

    /**
     * @brief The input complex as loaded, as an envelope of its primitives (the rows of m_phi_F,
     * or of m_phi_E and m_phi_P): built once, by init_input_complex_bvh(), never rebuilt. Every
     * optimized 3D distance to the input reads it: the euclidean field (m_offset_potential), the
     * repulsion pass, the band term's searches (OffsetPotential.hpp), the exact integral's box
     * queries (m_band_exact), the march and the diagnostics (with input_complex_distance()'s inside
     * test where a distance must be 0 inside the solid). A construction-only mixed union instead
     * queries m_mixed_construction_bvh so its wires and points are included beside the triangles.
     *
     * init_input_complex_bvh() has one call site, before construct_offset() runs, so this holds
     * the original geometry however the elements representing the complex are later remeshed.
     * Rebuilding from the live mesh would redefine the offset distance in terms of a surface the
     * optimizer had just moved. Containment is not its job -- m_envelope holds the complex's
     * boundary in place.
     *
     * A query engine, never asked a containment question: no operation tests against it. It
     * answers nearest_point_feature() -- the foot point plus the feature kind the exact distance
     * derivatives case on -- and the per-primitive queries, which read only the envelope's BVH
     * and its copies of the input, filled by every init() (src/wmtk/envelope/Envelope.cpp). Under
     * offset_field "euclidean" it is built exact at target_distance (euclidean_query_envelope()),
     * and its exact structure is unused; under any other field (refused by the 3D app; unit tests
     * build meshes with none) it is built with eps 0, the query engine alone, whose containment
     * queries throw.
     */
    std::shared_ptr<Envelope> m_input_complex_envelope;
    /// Construction-only unions of triangles, wires and points. The optimizer's envelope
    /// accepts one primitive kind; the march instead queries this complete captured complex.
    std::shared_ptr<SimplicialComplexBVH> m_mixed_construction_bvh;
    std::shared_ptr<SimplicialComplexBVH> m_construction_surface_bvh;
    std::shared_ptr<SimplicialComplexBVH> m_construction_curve_bvh;
    double m_construction_curve_scale = 1.;
    double m_construction_distance_lipschitz = 1.;
    /// input_pad() of m_phi_V, computed once beside m_input_complex_envelope: the rounding
    /// allowance of the band term's box searches on it (OffsetPotential.hpp).
    double m_input_complex_pad = 0.;

    /**
     * @brief One field per connected piece of the input complex, and which one each band vertex
     * is placed on. See TopoOffsetTriMesh::m_region_potentials for the full argument.
     *
     * m_offset_potential is built over the whole selected complex; where two pieces are close
     * the union field has no level set across the gap. A band grown from one piece is placed on
     * that piece's field alone. Pieces are the connected components of the captured complex under
     * vertex connectivity, numbered once in init_input_complex_bvh(); assign_band_regions() maps
     * the band's cells and vertices to them by a flood fill seeded from complex vertices.
     */
    int m_n_regions = 0; ///< connected pieces of the input complex; one field each
    std::vector<std::shared_ptr<OffsetPotential3D>> m_region_potentials; ///< one per piece
    /// One envelope per piece, over that piece's primitives alone (euclidean_query_envelope(), as
    /// m_input_complex_envelope): what assign_band_regions() reads a seed vertex's piece off
    /// (nearest piece), and the euclidean per-piece field's engine. 2D answers the same question
    /// through its BVH's feature ids.
    std::vector<std::shared_ptr<Envelope>> m_region_envelopes;
    std::vector<int64_t> m_phi_vert_region; ///< per m_phi_V row: region index
    std::vector<int64_t> m_phi_seg_region; ///< per m_phi_E row: region index, -1 unknown
    /// per m_phi_E row: an edge of an input's edge tag, which the edge tags hold
    std::vector<bool> m_phi_seg_held;
    std::vector<int64_t> m_phi_face_region; ///< per m_phi_F row: region index, -1 unknown
    std::vector<int64_t> m_phi_point_region; ///< per m_phi_P entry: region index, -1 unknown
    std::vector<int> m_cell_region; ///< per tet: band's region, -1 none, -2 reached from two
    std::vector<int> m_vertex_region; ///< per vertex: region of its band cells, -1 / -2 as above
    void init_region_potentials(double delta, double effective_factor);
    /// Rebuild m_*_region from the mesh. `log` false suppresses the per-turn "[regions]" line:
    /// write_vtu() re-derives the map for its frame diagnostics and puts the old one back.
    void assign_band_regions(bool log = true);
    /// Diagnostic: the front objective of one vertex along its normal, offset term vs total.
    void log_front_profile(size_t vid);
    int vertex_region(const size_t vid) const
    {
        return vid < m_vertex_region.size() ? m_vertex_region[vid] : -1;
    }
    int edge_region(const size_t va, const size_t vb) const
    {
        const int a = vertex_region(va), b = vertex_region(vb);
        return (a >= 0 && a == b) ? a : -1;
    }
    const OffsetPotential3D& potential_for_region(const int region) const
    {
        return (region >= 0 && size_t(region) < m_region_potentials.size())
                   ? *m_region_potentials[size_t(region)]
                   : *m_offset_potential;
    }
    /**
     * @brief Several entries of Parameters::offsets, each piece its entry's target distance: the
     * piece of the input complex a place reads its distance and its field from. A place is given
     * by its vertices (a vertex, an edge, a face, a cell). The piece of the band they are in
     * (m_vertex_region); where two pieces meet -- vertices of two pieces, the one of them with the
     * smaller distance; only when no vertex has one piece, a vertex on band cells of two (-2)
     * offers those cells' pieces (at a vertex two In entries share, a place of one entry's band
     * stays that entry's); off every band, or on vertices not
     * assigned yet (an operation's new vertex, until assign_band_regions() runs again), the
     * nearest piece (nearest_piece()). -1 with one entry, or before the per-piece fields exist:
     * the whole complex's field (m_offset_potential) and the run's distance, as before 2026-11.
     * A cell (n = 4) is the piece of its own band instead (cell_piece(), which takes `tag`).
     */
    int place_piece(const size_t* vids, size_t n, const CellTag* tag = nullptr) const;
    /**
     * @brief place_piece() of a cell: the nearest piece, at the cell's centroid, of the entry
     * whose band it is. Its tag set, where exactly one entry writes it (m_band_tags_entry), names
     * that entry: `tag` (the one a cell not yet band, or not yet made, will carry: the tag a
     * clean-up flip joins, a swap's candidate's), else that of the band cell with these corners.
     * The operations carry the tags, so this is the band the cell is in. Otherwise (shared output
     * tags, none, or no such cell) the entry whose level set holds the centroid most deeply, (d_k -
     * delta_k) / delta_k least, d_k the one-sided distance (side_distance(), +infinity outside an
     * In entry's selection: inside an In body, that body's entry). MEASURED before the tag
     * (2026-11-27, #1208's label-growth-two-bands-3d: boxes a and b, Out at 0.3, level sets
     * overlapping): a cell beyond a's level set and inside b's, at a's band's corners, was read at
     * b's integral, its band term negative, and growth took it into a's band, whose corners then
     * reached 0.42 from a. Not the nearest piece of all:
     * between two Out entries a cell of the farther one's band lies nearer the other's input
     * (several-offsets-optimize-distances, b's band at 0.3 reaching to 0.24 from a at 0.1, read at
     * a's integral beyond a's target, did not converge). A function of the cell's corners'
     * positions and its tags alone, never of the
     * cells around it nor of a table an operation leaves stale: the band term of a cell
     * (band_cell_term()) is its piece's integral, and E must be a function of the mesh for a
     * pass of strictly descending operations to end. An In piece's integral is one-sided (0
     * outside its selection), so a cell read at another body's piece loses its whole band term.
     * MEASURED before (2026-11-26, test offset-several-in-crease): b fills a corner notch of a,
     * both inward at one target; a cell with no corner of one piece read its piece from the
     * regions of the cells around it, b's when a swap made it and a's when the next swap removed
     * it, and three swaps then cycled without end, each booking 1.3e-5 of band term the cells
     * never lost.
     */
    int cell_piece(const size_t* vids, const CellTag* tag = nullptr) const;
    /// The piece nearest to p, by the per-piece envelopes (m_region_envelopes); -1 without them.
    int nearest_piece(const Vector3d& p) const;
    /// Piece r's target distance: its entry's (m_region_offset), its growth_mode stage's while a
    /// stage runs (m_offset_levels). The run's (the smallest entry's) for r < 0 and with one entry.
    double region_delta(const int r) const
    {
        if (m_offset_params.offsets.size() <= 1 || r < 0 || size_t(r) >= m_region_offset.size())
            return m_offset_params.target_distance;
        const size_t k = size_t(m_region_offset[size_t(r)]);
        return m_offset_levels.empty() ? m_offset_params.offsets[k].target_distance
                                       : m_offset_levels[k];
    }
    /// Several entries, growth_mode: each entry's target in the stage running (region_delta());
    /// empty outside the stages. One entry: the stages set target_distance itself, as before.
    std::vector<double> m_offset_levels;
    /// Several entries, growth_mode: each entry's d_0, the distance its march traced to; its
    /// target_distance where it traced to that, or could not trace (marching_tets()).
    std::vector<double> m_growth_starts;
    /// The target distance at a place (place_piece()).
    double place_delta(const size_t* vids, const size_t n) const
    {
        return region_delta(place_piece(vids, n));
    }
    double vertex_delta(const size_t vid) const { return place_delta(&vid, 1); }
    /// front_conv at a place of piece r: front_conv_rel of its entry's target_distance, each piece
    /// its own (Parameters::init() refuses an absolute front_conv for entries of different
    /// distances), fixed through growth_mode's stages as front_conv is for one entry; front_conv
    /// itself with one entry.
    double front_conv_of(const int r) const
    {
        if (m_offset_params.offsets.size() <= 1 || r < 0 || size_t(r) >= m_region_offset.size())
            return m_offset_params.front_conv;
        return m_offset_params.front_conv_rel *
               m_offset_params.offsets[size_t(m_region_offset[size_t(r)])].target_distance;
    }
    /// The bar as a fraction of piece r's current target (front_conv_frac() with one entry): the
    /// unit of a relative residual read on piece r's field.
    double front_conv_frac_of(const int r) const
    {
        if (m_offset_params.offsets.size() <= 1 || r < 0 || size_t(r) >= m_region_offset.size())
            return m_offset_params.front_conv_frac();
        return front_conv_of(r) / std::max(region_delta(r), 1e-16);
    }
    /// The factor that puts a relative residual r of face f's piece in the run's units, |d -
    /// delta| for one entry: delta itself with one entry (`delta`, the run's), front_conv /
    /// front_conv_frac_of(the face's piece) with several, so that the run's measures in lengths
    /// (stencil_max_sq_error(), surface_integral_raw()) compared against front_conv^2 compare
    /// each face's r against its own piece's bar.
    double run_units_scale(const std::array<size_t, 3>& f, const double delta) const
    {
        if (m_offset_params.offsets.size() <= 1) return delta;
        return m_offset_params.front_conv / front_conv_frac_of(place_piece(f.data(), 3));
    }
    const OffsetPotential3D& potential_for(const size_t vid) const
    {
        if (m_offset_params.offsets.size() > 1) return potential_for_region(place_piece(&vid, 1));
        return potential_for_region(vertex_region(vid));
    }
    /// The same selection as potential_for(), as the pointer the energies take a share of. Null
    /// only when m_offset_potential is, which the front placement paths test for.
    std::shared_ptr<const OffsetPotential3D> potential_ptr_for(const size_t vid) const
    {
        const int r =
            m_offset_params.offsets.size() > 1 ? place_piece(&vid, 1) : vertex_region(vid);
        return (r >= 0 && size_t(r) < m_region_potentials.size()) ? m_region_potentials[size_t(r)]
                                                                  : m_offset_potential;
    }
    const OffsetPotential3D& potential_for_edge(const size_t va, const size_t vb) const
    {
        if (m_offset_params.offsets.size() > 1) {
            const std::array<size_t, 2> e{{va, vb}};
            return potential_for_region(place_piece(e.data(), 2));
        }
        return potential_for_region(edge_region(va, vb));
    }
    /// The field of the face (a, b, c) of the offset surface: potential_for_face()'s, by its
    /// vertices; the whole complex's with one entry.
    const OffsetPotential3D& potential_for_face_vids(const size_t a, const size_t b, const size_t c)
        const
    {
        if (m_offset_params.offsets.size() <= 1) return *m_offset_potential;
        const std::array<size_t, 3> f{{a, b, c}};
        return potential_for_region(place_piece(f.data(), 3));
    }
    /// The field of the band cell a live offset face belongs to.
    const OffsetPotential3D& potential_for_face(const Tuple& f) const;

    /**
     * @brief THE ENVELOPES, as in tetwild and simwild. m_envelope (the base's pointer): an
     * Envelope of half-width envelope_size around every HELD face (face_is_held()), and the base's
     * m_input_envelopes, one per label over the held faces carrying it, each held face held to
     * those of its labels (the base's surface_envelope_for_face(); the union with one label or
     * without per_input_envelopes). A face's labels are its face tags and the tet tags of the
     * regions it bounds (assign_face_labels()), as simwild's. Built once by build_envelopes()
     * before anything moves -- after the simplicial embedding, before the repulsion and the march
     * -- and never rebuilt: what they hold is held where it was then, in the loop and in a TetWild
     * pass alike. The offset surface is held by nothing in the loop; only a TetWild pass holds it,
     * to m_offset_envelope (build_final_envelopes()).
     *
     * Which faces are held, asked live of the mesh (the operations carry the cell labels it
     * reads), never stored: every tracked face but the offset surface, in the loop as in a TetWild
     * pass -- the input complex's boundary and every other region boundary (another body, another
     * tag's surface). The domain wall is no tracked face (face_is_tag_boundary()): the box rule
     * holds it, as in tetwild and simwild (a wall vertex is not smoothed, collapses only along its
     * walls, and a split of a wall edge stays on it). Until 2026-11 one envelope held every held
     * face, the wall included, its vertices smoothed inside it; see smooth_before() for why the
     * wall was held so. From then until 2026-11-05 the wall stayed tracked, and this exempted it.
     *
     * Every tracked surface held, as tetwild and simwild hold theirs (Uday, 2026-11-04). From
     * 1c247b2267 (2026-10-13) until then the loop held only the input complex's boundary: every
     * other region boundary stayed a tracked face -- the operations kept its topology -- that
     * nothing held, so the band pushed it aside, and only a TetWild pass held it, where the loop
     * had left it.
     *
     * With a reference (the base's m_has_reference: an `envelope` input that is a labelled
     * reference, the first component's input), held to as simwild holds one: m_envelope and the
     * label envelopes are built around its triangles of this mesh's labels (m_reference_V,
     * m_reference_F, m_reference_labels), not around the held faces, after a held face's label
     * the reference lacks has thrown (require_reference_face_labels()), and a held face outside
     * its labels' envelopes throws before anything moves (check_reference_containment()). So the
     * held surfaces stay within envelope_size of the first component's input however many
     * components came before; built around what each receives, the bound would grow by one
     * envelope per stage. Until 2026-11-05 the offset carried a reference without holding to it.
     */
    bool face_is_held(const Tuple& f) const;
    /// A vertex is held when one of its tracked faces is (face_is_held()): the smoother then
    /// pulls it to and contains it in m_envelope. Asked of the mesh, like face_is_held().
    bool vertex_is_held(size_t vid) const;
    /// With a reference (m_has_reference): its triangles of this mesh's labels on vertices of
    /// their own, each with its labels' bits (io::held_rows()), set by the driver before the
    /// construction; what build_envelopes() builds the envelopes around. Empty otherwise.
    MatrixXd m_reference_V;
    MatrixXi m_reference_F;
    std::vector<LabelIds> m_reference_labels;
    /// The label of bit `bit` of a face's input set (assign_face_labels()), as the output names
    /// it: a face tag's name, else tet tag t's label (io::collect_tags()) for bit F + t - 1, F the
    /// face tags' count. What the reference checks name a label by.
    std::string label_name(size_t bit) const override;
    /// Build m_envelope and the label envelopes from the held faces. Called once, from
    /// construct_offset(), after the simplicial embedding and before the march: the labels are
    /// read off the cells' tags (assign_face_labels()), which the band replaces in the cells it
    /// covers, and with no front yet every tracked face is captured, so every face held later has
    /// its labels' envelopes.
    void build_envelopes();
    /**
     * @brief THE REGION SIDES (EXPERIMENTAL_star_retreat, 2026-11-24): each tet tag's region as
     * the input bounds it -- the held faces between a cell carrying the tag and one without it,
     * at build_envelopes() (before the march), each oriented out of the region -- for its side
     * of a point: outside by more than envelope_size, inside by more, or on it. The band
     * overwrites an unprotected region (its cells take the band's tags) and the faces it covers
     * are untracked, so nothing else keeps the cells outside the band, at the front, inside the
     * regions their tags name: a free front vertex the smoother or a collapse moves past such a
     * region's boundary takes the region with it. MEASURED (2026-11-24, double_sphere in 0.05,
     * tag_1 unprotected): front vertices more than eps past B for their non-band cells' tags, 0
     * at the loop's start, 103 at turn 15 (worst 21 eps); every fold left sits where the region
     * inside B reaches past B, and the retreat there is refused (no face between the two tag
     * sets can be held in B's envelope). Protected, B stays tracked under the band and holds
     * them as a wall.
     */
    struct RegionSide
    {
        int64_t tag = 0;
        std::shared_ptr<Envelope> env; // around the region's boundary faces, for nearest points
        std::vector<Vector3d> face_n; // per boundary face, unit, out of the region
        std::vector<Vector3d> vert_n; // per boundary vertex, the sum of its faces' normals
        std::map<std::array<size_t, 2>, Vector3d> edge_n; // per boundary edge, its faces' sum
        size_t n_vertices = 0;
        std::vector<Vector3d> V; // the boundary faces themselves (the crossing step's chart)
        std::vector<Eigen::Vector3i> F;
    };
    std::vector<RegionSide> m_region_sides;
    /// The crossing step (smooth_after()): moves solved on a chart of the held surface, moves
    /// that took the engine's step for want of one, and why (no region side within reach, no
    /// face under the vertex, a patch not a disk, a degenerate image, the start off the chart).
    mutable std::atomic<size_t> m_crossing_chart_solved{0}, m_crossing_engine_step{0};
    mutable std::array<std::atomic<size_t>, 5> m_crossing_chart_why{};
    void build_region_sides();
    /// How far past its region's boundary, beyond envelope_size, vertex vid at p takes the
    /// non-band cells at it: for each such cell and each region side, the distance p lies on the
    /// wrong side of the region's input (inside a region its tags lack, outside one they name),
    /// less envelope_size; the largest, 0 when none. Front vertices only (elsewhere tracked
    /// faces hold the regions); 0 without region sides.
    double region_excess(size_t vid, const Vector3d& p) const;
    /// The smoother's per-vertex constraint (the base's hook, the feature-point ball): also, a
    /// front vertex's move may not take a cell outside the band further past its region
    /// (region_excess() above what it was where the move started, or above 0).
    bool smoothing_position_is_allowed(const size_t vid, const Vector3d& p) const override;
    mutable wmtk::threading::enumerable_thread_specific<double> m_region_excess_pre;
    mutable wmtk::threading::enumerable_thread_specific<double> m_collapse_region_pre;
    mutable std::atomic<size_t> m_region_side_refused{0};
    /// Give every tracked face its labels, as input-set bits beside its face tags:
    /// bit F + t - 1 (F face tags) for each tet tag t in the tag set of exactly one of its two
    /// tets, ambient (0) carrying none -- simwild's labels (SimWildMesh::init_label_envelopes()) --
    /// and the envelope surface group's tag (m_sheet_tag) on a face of it.
    /// Called by build_envelopes(), before the march; the operations carry the bits after. Not
    /// written: the output takes only the face-tag bits (io::collect_input_set_tags()).
    void assign_face_labels();
    /// The held surfaces' curves and points, as tetwild and simwild hold theirs: the order-2 edges
    /// (rims, non-manifold edges where labelled regions meet) tagged and held in tubes around
    /// themselves, of half-width order2_envelope_ratio x envelope_size, one per label, and the
    /// curve ends and junctions anchored at that radius. After build_envelopes() and before the
    /// march, so the front, which the march makes, is never among them. Until 2026-11 the offset
    /// held no curve and no point; the surface envelope alone held them. With a reference, around
    /// its curves, as simwild's: the driver sets them (the base's set_input_curves()), an order-2
    /// edge in their tubes is held there, a curve end in reach of one of their ends anchored
    /// there, and an edge on none held around itself (TetOptimizerMesh::InputCurves). An input
    /// complex of segments and points (a curve offset's) is held as tetwild holds its feature
    /// curves: its edges tagged with the feature kind and held in the tube around the input's
    /// segments, of half-width feature_envelope_ratio x envelope_size, its curve ends, junctions
    /// and points anchored at that radius (construct_offset() checks the tags survive the march).
    /// Every input point (a point block, VertexExtra::point_inputs), selected or not, is anchored
    /// at that radius with its label, as tetwild and simwild anchor theirs; with a reference, on
    /// the nearest of its points of its label (the base's set_reference_points()).
    void hold_curves_and_points();
    /// The feature curves as the operations left them (hold_curves_and_points()): the
    /// feature-tagged edges, those of them outside their tube, and, for a complex of segments, its
    /// edges and those of them without the feature tag.
    struct InputCurveCounts
    {
        size_t tagged = 0, outside = 0, complex = 0, complex_untagged = 0;
    };
    InputCurveCounts input_curve_counts() const;
    /// After the loop: what hold_curves_and_points() set up, measured rather than assumed --
    /// input_curve_counts(), and anchors with no vertex in their ball. A warning iff there is a
    /// defect.
    void audit_input_curves() const;
    /// A TetWild pass's envelopes: the offset surface's envelope (build_offset_envelope()), all it
    /// adds. Every other tracked surface it holds is held in the loop's envelopes, where
    /// build_envelopes() captured it. Until 2026-11-04 it also swapped m_envelope for one that
    /// held every other region boundary where the loop had left it (and
    /// release_final_envelopes() put the loop's back).
    void build_final_envelopes();
    /// A TetWild pass: every tracked surface held (the final envelopes; the front in its envelope,
    /// smoothed like any held vertex), TetWild's own rules for the operations and the smoother
    /// (m_tetwild_pass, m_op_rules), mesh_improvement(max_its), everything put back and the band regions
    /// re-derived. Returns the max AMIPS after it. The final pass and
    /// optimize_construction_pass() both run it; `what` names it in the log. `coarsen` (the final
    /// pass's): mesh_improvement()'s closing coarsening pass (coarsen_mesh()) runs, if coarsen_pass
    /// allows it, its collapses kept only where the max AMIPS over the changed cells does not rise
    /// and the changed faces pass the offset half (collapse_after_connectivity()); one
    /// [coarsening] line logs it. max_its 0: no iterations and no bare sweeps, the coarsening
    /// alone -- the "final coarsening" the loop runs when it converges at the final target with
    /// max AMIPS already under stop_energy (no final pass).
    double tetwild_pass(const char* what, int max_its, bool coarsen = false);
    /**
     * @brief optimize_construction: TetWild on the mesh as constructed, before the loop (and
     * before an init_optimize loop). Called by optimize_offset() after the "construction" frame.
     *
     * Every vertex's sizing scalar is set to 1 first, so the pass starts from the field at 1
     * everywhere. Then tetwild_pass() with the offset surface held in an envelope of eps
     * m_construction_distance / 2 -- half the distance the march traced it to, d_0 when
     * growth_mode applies (m_construction_envelope_eps, this pass only; the final pass
     * keeps envelope_size) -- and every other tracked surface in m_envelope, under TetWild's own
     * rules (m_op_rules: no band term); then the loop's setup redone on its result (vertex order,
     * plastic rests). The loop starts from the sizing field the pass leaves.
     */
    void optimize_construction_pass(const std::string& front_envelope);
    /// The offset surface's envelope eps while optimize_construction_pass() runs: half the
    /// distance the march traced the front to, m_construction_distance / 2. 0 at every other time,
    /// when build_offset_envelope() takes envelope_size (the final pass included).
    double m_construction_envelope_eps = 0.;
    /// Which envelope that is, for the log: "half_traced_distance", "envelope_size", "front_conv".
    std::string m_construction_envelope_name;
    /**
     * @brief An in-memory image of the mesh, to put it back as it was (for growth_mode "smart":
     * the revert after a failed attempt). Taken on a consolidated mesh: the tets in tid order,
     * each as oriented_tet_vids() gives it -- the order the face and edge slots (4 tid + j,
     * 6 tid + j) are keyed on -- and copies of every per-element collection over the live slots:
     * the vertex group (m_vertex_attribute, m_vertex_extra), the face group (m_face_attribute,
     * m_face_extra), the edge group (m_edge_attribute) and m_tet_attribute.
     */
    struct MeshSnapshot
    {
        size_t n_vertices = 0;
        std::vector<std::array<size_t, 4>> tets;
        std::vector<VertexAttributes> vertex;
        std::vector<VertexExtra> vertex_extra;
        std::vector<FaceAttributes> face;
        std::vector<FaceExtra> face_extra;
        std::vector<EdgeAttributes> edge;
        std::vector<TetAttributes> tet;
    };
    /// Consolidate, record the image, and rebuild the mesh from it at once (restore_snapshot()):
    /// the mesh then IS what a restore gives, so every attempt from the image -- the first, and
    /// each one after a revert -- starts from identical storage (the rebuild orders each vertex's
    /// tet fan by tid; consolidation keeps the old order). Refused with feature-edge or
    /// feature-point tracking on: their collections are not in the image. Between passes only.
    MeshSnapshot take_snapshot();
    /// Put the mesh back as `s` holds it: the connectivity rebuilt (init_with_isolated_vertices(),
    /// which clears the old one and resizes every collection), the collections' live slots copied
    /// back, the band regions re-derived. Not restored: run counters, the debug-frame sequence.
    /// Between passes only.
    void restore_snapshot(const MeshSnapshot& s);

    /// Inside tetwild_pass(): every tracked face is held, the offset surface to m_offset_envelope
    /// (surface_envelope_for_face(), face_is_held()); a front vertex is smoothed like every other
    /// held vertex, pulled to and contained in its envelope (smoothing_energy_envelope()); every
    /// cell's energy, where it is still read (tet_energy(): the logs and frames), is its
    /// equilateral AMIPS term alone, no band term; the plastic medium is off; and the operations
    /// and the smoother follow TetWild's own rules (m_op_rules, set there too).
    bool m_tetwild_pass = false;

    /**
     * @brief Which rules the operations and the smoother follow -- the one switch for them.
     *
     * Loop (the default; the loop and the repulsion passes): this component's energy E. Every rule
     * compares the SUM of tet_energy() over the cells an operation changes, before against after:
     * collapses (collapse_before_vertex() / collapse_after_connectivity()), swaps
     * (swap_after_cells(); the 4-4 / 5-6 case search, swap_edge_44_energy(), and the face swap's
     * gate, swap_face_before(), on candidate_energy()), the smoothing veto and the projected step
     * (smoothing_ring_energy()), the split gate (EXPERIMENTAL_split_energy_gate). The engine's
     * AMIPS^3 rules admit everything (collapse_quality_allowed(), swap_quality_allowed()), and the
     * smoother minimises the vertex's part of E (smoothing_extra_energy()) with this component's
     * solver criterion (smoothing_solver()).
     *
     * TetWild (every TetWild pass, tetwild_pass(): optimize_construction's and the final pass):
     * TetWild's own. The engine's rules
     * on the MAX of AMIPS^3 over those cells: collapse_quality_allowed() and swap_quality_allowed()
     * as the base has them, the base's scores in the 4-4 / 5-6 search and the base's face swap
     * gate; no sum rule and no split gate. The smoother is TetOptimizerMesh::smooth_after(): the
     * raw sum of AMIPS over the one-ring (AMIPSEnergy3D; no extra energy), its quality veto and
     * projected step on the ring's max (smoothing_ring_energy() the base's), the engine's solver
     * criterion (rel_grad_norm_tol 0). TetWild's bare coarsening passes run too
     * (optimization_bare_coarsen_passes()).
     */
    enum class OpRules { Loop, TetWild };
    OpRules m_op_rules = OpRules::Loop;
    bool tetwild_rules() const { return m_op_rules == OpRules::TetWild; }

    /**
     * @brief The envelope the offset surface may not leave during a TetWild pass (tetwild_pass()),
     * of eps envelope_size (optimize_construction's pass: half the traced distance),
     * built by build_offset_envelope() from the surface as it is just
     * before that pass. Null until then: the loop holds the offset surface to no
     * envelope. The surface is a closed manifold by then (offset_is_manifold() is the driver's
     * check), so it is one triangle set with no junctions: a face is either on it or not, and
     * surface_envelope_for_face() answers an offset face with this envelope alone.
     */
    std::shared_ptr<Envelope> m_offset_envelope;
    void build_offset_envelope();

    /// Hard error if any vertex is on both the input complex and the offset surface -- a state
    /// no placement satisfies. Called at construction.
    void check_no_vertex_on_both_surfaces(const char* when) const;

    /// TetWild's loop, the front placed inside its smoothing passes. `final_stage` false is the
    /// init_optimize loop: it returns on convergence without the final TetWild pass and
    /// without deciding the verdict.
    /// `refine` false skips the halving. `label` names the loop in its log. `max_turns` > 0 caps
    /// the turns in place of max_rounds (growth_mode "smart"'s attempts). `turned_free`: a converged
    /// turn with any offset face turned from the field (turned_face_census()) ends the loop as not
    /// converged, before the
    /// verdict and the final TetWild pass. Returns whether the loop converged (free of turned faces
    /// when asked) within its turns.
    bool optimize_offset_loop(
        bool final_stage = true,
        bool refine = true,
        const std::string& label = std::string(),
        int max_turns = 0,
        bool turned_free = false);
    /**
     * @brief The loop's local_operations(ops). Under EXPERIMENTAL_front_pocket_split, the group's
     * operation passes in one call and then each of its ops[3] smoothing passes in a call of its
     * own, front_pocket_split() right before each: the engine's group runs its operation pass
     * straight into smooth_all_vertices(k), and smoothing_pass_done() runs before a pass's debug
     * frame, so neither offers the point before a smoothing pass. Off: local_operations(ops).
     * `where` names the group in the [pocket split] lines.
     */
    void loop_group(const std::array<int, 4>& ops, const std::string& where);
    /**
     * @brief EXPERIMENTAL_front_pocket_split. Invariant: no cell is PINNED when a smoothing pass
     * of the loop starts. A pinned cell is a cell outside the input complex, band or not, whose
     * four corners are all front vertices (on the offset surface, VertexExtra::m_is_on_offset).
     *
     * Why. (1) Only smoothing moves vertices, and no vertex joins or leaves the offset surface
     * during a smoothing pass, so a cell can only be flattened during smoothing, and only from a
     * cell that is pinned when the pass starts. (2) The band term depends only on the band as a
     * region (under the exact rule, the one measured, it is the integral of
     * (d - target_distance) / target_distance over the band), so moving a vertex that is not on
     * the offset surface does not change it (a vertex on the input complex carries no band term,
     * smoothing_extra_energy()): the AMIPS term alone moves such a vertex, and it keeps the
     * vertex's cells shaped. A pinned cell has no such corner. The band term pulls its four
     * corners onto the level set d = target_distance, so the level set fixes the cell's shape --
     * a sliver -- and where the level set curves the wrong way the energy flattens the cell to
     * zero volume, a fold of the offset surface. (3) Hence the invariant.
     *
     * How. Each pinned cell has its longest edge that is on no live offset-surface face split by
     * the loop's own split (split_edge()), the next longest when that is refused. The midpoint is
     * off the offset surface and a corner of every cell the split makes, so such a split makes no
     * pinned cell and removes at least one. A pinned cell with all six edges on the offset surface
     * has instead the longest edge of one of its faces that is not an offset face split: its two
     * children are pinned, each with an edge off the offset surface, which the next round splits.
     * A pinned cell with all four faces on the offset surface, a one-cell component of its label,
     * has its longest edge split: both children have all six edges on the offset surface and the
     * face between them off it, and the next rounds split them as above. Rescanned until nothing
     * is left to split, at most kPocketMaxRounds rounds.
     * One [pocket split] line, `where` naming the pass. A no-op with the key off and in a TetWild
     * pass. The measurements: the spec doc.
     */
    void front_pocket_split(const std::string& where);
    /**
     * @brief EXPERIMENTAL_label_cleanup (see the spec). The one exception to labels being fixed
     * after construction: a cell on the band / non-band interface whose own geometry puts it on
     * the other side of the level set takes the other label, where the flip keeps the topology of
     * both. Invariant: the number of connected components (face adjacency) of the band and of the
     * non-band region is the same before and after; a change throws.
     *
     * Serial passes in tid order over the cells with a front face, reading the current labels,
     * until a pass flips nothing; positions do not move, and a cell's side test reads its own
     * corners alone, so a cell flips at most once and the passes end. After each flip every
     * value derived from labels at the cell's closure is re-derived (the closed labels, the
     * front's cached face class, the front flags of its corners); after the passes the corners'
     * vertex order and the band-region map. One [label cleanup] line. Called by loop_group()
     * after the operation passes; a no-op with the key "off".
     */
    /// `side`: the key's mode (Cleanup), or label growth's corner rule (Corners, label_growth()):
    /// a non-band cell joins the band iff every corner is inside the level set, a band cell leaves
    /// it iff every corner is beyond; every other test is the same for both. Returns the flips.
    /// As TopoOffsetTriMesh::label_cleanup().
    /// Cleanup: the loop's clean-up (EXPERIMENTAL_label_cleanup). Corners: label growth's corner rule.
    /// Star: no single-cell flips, only the whole-star retreat (EXPERIMENTAL_star_retreat).
    enum class FlipSide { Cleanup, Corners, Star };
    size_t label_cleanup(const std::string& where, FlipSide side = FlipSide::Cleanup);

    /**
     * @brief label_growth (see the spec; 2D 2026-11-20, 3D the same rules one dimension up):
     * after construction, before the optimization, grow the band toward the level set:
     * label_cleanup() under the corner rule, then rounds of level-set splits (growth_splits())
     * each followed by the corner rule's flips, until a round splits nothing. Calls
     * prepare_front() first. As TopoOffsetTriMesh::label_growth().
     */
    void label_growth();
    /**
     * @brief Label growth's splits: every edge from a front vertex u more than the trace's
     * tolerance inside the level set, not itself a growth split point, to a vertex w beyond, in
     * any non-band cell at u, split where the march's sphere trace from u stops
     * (sphere_trace_on_edge(), on the band's distance to the cell's piece's target). A u within
     * the tolerance is on the level set by the march's own standard; an edge whose point rounds
     * onto w is not split. Serial. Returns {splits, edges the shared split refused, edges not
     * split for u on the level set or the point on w}. As 2D.
     */
    /// `retreat` (EXPERIMENTAL_star_retreat's rounds): the band's retreat instead -- band cells at a
    /// held front vertex more than front_conv beyond the level set, to corners more than front_conv
    /// inside, split at the first point at or beyond -- and only at the vertices the star retreat
    /// listed (m_retreat_splits).
    std::array<size_t, 3> growth_splits(const std::string& where, bool retreat = false);
    /**
     * @brief THE HELD SURFACE at a held vertex v (EXPERIMENTAL_star_retreat's surface cut, see
     * label_cleanup()): the held region face at v with the least sorted corner ids (any one,
     * deterministically), the envelope of its labels -- around that surface's input, built before
     * the march (build_envelopes()) -- and its normal n, which only orients the sides. None when no
     * region face holds v, or the face carries more than one label with per-input envelopes (an
     * intersection of envelopes, which has no nearest point to ask).
     */
    struct HeldSurface
    {
        Vector3d n;
        std::shared_ptr<Envelope> env;
    };
    std::optional<HeldSurface> held_surface_at(size_t v) const;
    /// The side of the held surface's input a point x is on: 0 inside its envelope (on the
    /// surface), else the sign of n . (x - y), y the input's nearest point to x. Never a sign near
    /// zero: |x - y| is at least the envelope's width, along the input's normal at y, which turns
    /// little from n over one vertex's star. MEASURED (2026-11-24, double_sphere in 0.05 and 0.1):
    /// the plane of the face at v instead (n . (x - x_v)) gave a corner on the plane to the last
    /// double outside the envelope, and the cut an edge of length 1.4e-17.
    int held_surface_side(const HeldSurface& S, const Vector3d& x) const;
    /// The surface cut's splits (EXPERIMENTAL_star_retreat): at each vertex label_cleanup()'s star
    /// retreat listed (m_surface_cuts), every edge of its band cells from one side of its held
    /// surface to the other split at a point inside the surface's envelope, found by bisection on
    /// the side (as bisection_on_edge() finds the level set): the exact point growth_point() of a
    /// dyadic fraction, its rounding where that inverts no cell (split_adjust_position()). An edge
    /// whose bracket closes with no point inside is not split. Serial; clears the list. Returns
    /// {splits, refused, edges with no point inside}.
    std::array<size_t, 3> surface_cut_splits(const std::string& where);
    std::vector<size_t> m_surface_cuts;
    /// The held front vertices label_cleanup()'s star retreat listed for the next round's retreat
    /// splits (growth_splits() `retreat_only`): their stars pass every test but the corners
    /// inside the level set, which the splits put on it. Cleared by growth_splits().
    std::vector<size_t> m_retreat_splits;
    /// The labels a face between cells tagged a and b carries (assign_face_labels()'s rule): each
    /// tet tag of one side the other side lacks, ambient none.
    LabelIds tag_boundary_labels(const CellTag& a, const CellTag& b) const;
    /**
     * @brief The bisection of the star retreat's splits (growth_splits() `retreat`) and of its test
     * of the star as they would leave it: x(s) = u + s (w - u) exact (growth_point()), d
     * read at its rounding, keeping d(x(lo)) < delta <= d(x(hi)) until the bracket's two points
     * round to neighbouring doubles, nothing between them to read; returns that lo, the last
     * point inside the level set the doubles resolve (0: the crossing rounds onto u). s is a
     * dyadic fraction k / 2^n, n <= 52, exact in a double. No tolerance (Uday, 2026-11-20; growth's
     * own splits use the march's trace since 2026-11-25, growth_splits()).
     */
    /// `beyond`: the first point at or beyond the level set (hi) instead of the last inside (lo).
    double bisection_on_edge(
        size_t u,
        size_t w,
        const ExactBandIntegral& be,
        double delta,
        bool beyond = false) const;
    /// The exact point u + s (w - u) of the edge (u, w), from the endpoints' exact positions.
    Vector3r growth_point(size_t u, size_t w, double s) const
    {
        const Vector3r pu = m_vertex_attribute[u].pos();
        const Vector3r pw = m_vertex_attribute[w].pos();
        return pu + (pw - pu) * Rational(s);
    }
    /// A pending growth split: the shared split's position hook (split_adjust_position()) puts
    /// the new vertex at growth_point(u, w, s). Unset outside growth_splits().
    struct GrowthSplit
    {
        size_t u = 0;
        double s = 0.5;
        bool active = false;
        size_t new_vertex = size_t(-1); ///< set by split_adjust_position()
    };
    GrowthSplit m_growth_split;
    /**
     * @brief The optimization's setup that label growth also reads, run once by whichever of
     * label_growth() and optimize_offset() comes first: the optimization split mode, the front
     * face classes (label_offset_boundary()), the membership and DEBUG_held_topology's baselines,
     * the vertex order (the clean-up re-derives it at the flipped cells' corners) and the plastic
     * medium (the clean-up's eligibility reads it).
     */
    void prepare_front();
    bool m_front_prepared = false;
    /**
     * @name The level set out of reach (2026-11-10)
     * The band would have to touch a held object it did not touch as constructed to reach the
     * level set: the last clean-up's non-band cells wholly inside the level set (the one-sided
     * side test) that the held objects' test kept out of the band, or else a held object the
     * band does not touch with a point more than front_conv inside the level set
     * (held_object_inside_level_set()). At a settled turn and at the loop's end,
     * check_level_set_reachable() throws on either (warns under throw_on_unreachable_level_set
     * false).
     * @{
     */
    void check_level_set_reachable(const std::string& when);
    /// The condition itself, where the clean-up's cells are a sign of it only: a held object off
    /// the input complex -- the box, the boundary between two tag sets, the sheet and the face
    /// tags, the held curves with their anchors, each connected part of each by itself -- whose
    /// part no band cell touches has a point more than front_conv inside a piece's level set, on
    /// the side its entry grows on. The band may never touch it (the construction set the
    /// topology), so the level set is out of reach. Empty if none; else the deepest, described.
    /// MEASURED before it (2026-11-25, unreachable-level-set-throws, p offset to 0.3 with a region
    /// boundary or the box 0.25 from p, label growth on): growth carried the front against the
    /// held surface, every cell the clean-up kept out had a corner on the level set, so none was
    /// wholly inside it, and the run converged with the front's edge midpoints 1.73 front_conv
    /// inside the level set, untouched by the settle exit (it tests vertices).
    std::string held_object_inside_level_set() const;
    size_t m_unreachable_cells = 0;
    std::string m_unreachable_where;
    /// The last settle test's verdict (settle_refinement_turn()).
    bool m_turn_settled = false;
    /**
     * @brief The level set out of reach on a held surface's patch (2026-11-26): run once by the
     * driver, after the construction and label growth, when the optimization follows.
     *
     * A PATCH is a connected part of a held surface off the input complex as the input has it:
     * the input's held faces with one key (held_face_key()) joined across their shared edges,
     * except along the curves where the surface meets another held surface or the input
     * (held_face_parts()). The band's edge on a held surface cannot cross those curves without
     * changing its topology there. An UNCOVERED PIECE is held_face_parts() of the held faces off
     * the input complex with no band cell on either side, now. Out of reach, by either of:
     *  - an uncovered piece lies on a patch whose every point is more than front_conv inside a
     *    piece's level set, on the side its entry grows on: the band must end covering the patch,
     *    and the uncovered piece cannot vanish;
     *  - the band covers a patch that lies wholly more than front_conv beyond the level set of
     *    every piece: the band cannot leave it without opening a hole.
     * Every bound is conservative, so a reachable case never fires: d over a patch is bounded
     * above by, per triangle, the least corner distance plus the longest edge (d is
     * 1-Lipschitz), and below by min_triangle_distance(); both widened by the input's rounding
     * allowance (m_input_complex_pad). A piece is put on a patch geometrically (the guard is in
     * held_patch_out_of_reach()); a piece that cannot be put on one patch is skipped.
     * check_held_patches_reachable() throws on either (warns under throw_on_unreachable_level_set
     * false). MEASURED before it (prism_out_0.05D with one held sphere over it, target 0.173,
     * 2026-11-26): the sphere pokes through one face of the prism in a cap whose top is 0.033
     * from the body; after the march the cap's top was an uncovered piece of 75 faces, after
     * growth 1 face 0.0325 from the body, and the run went 30 turns unresolved without
     * check_level_set_reachable() firing: held_object_inside_level_set() skips a held object the
     * band touches, and no non-band cell lay wholly inside the level set.
     */
    void check_held_patches_reachable();
    /// The condition (see check_held_patches_reachable()): empty if neither holds, else the one
    /// found, described.
    std::string held_patch_out_of_reach() const;
    /// The patches from the input as it is now (see check_held_patches_reachable()): called by
    /// construct_offset() before the march, when the faces are the input's and the tags are the
    /// input's (set_offset_tet_tags() retags the band, untrack_covered_boundaries() then drops
    /// the faces the band covers from both sides). Stores each patch's key and its faces'
    /// corner positions; d over them is asked by the check, of envelope_for(), which is never
    /// rebuilt, so it is the input's d either way.
    void record_held_patches();
    /// The key of held face f off the input complex, as held_object_inside_level_set() forms it:
    /// "box" (no cell beyond it), "sheet" (one tag set on both sides: the sheet or a face tag),
    /// "region a|b" (the two tag sets, sorted).
    std::string held_face_key(const Tuple& f) const;
    /// keep_protected_crossings false: held face f bounds two tag sets that differ in
    /// protected tags only (Parameters::topology_tags() of both sides equal): a protected
    /// surface, held, whose contact with the band may change topology, so the held-patch and
    /// held-object checks skip it. False under keep_protected_crossings.
    bool protected_only_boundary(const Tuple& f) const;
    /// The connected parts of `faces`: two of them sharing an edge are joined iff they are the
    /// only two of `faces` at the edge, have one key (`keys`, per face; a negative key joins
    /// nothing), and the edge is not of the input complex (label 1). So a part ends where its
    /// surface meets the input or any other face of `faces`. Per face, its part, numbered
    /// 0, 1, ... in the order of `faces`.
    std::vector<size_t> held_face_parts(
        const std::vector<Tuple>& faces,
        const std::vector<int>& keys) const;
    struct HeldPatch
    {
        std::string key; ///< held_face_key()
        std::vector<std::array<Vector3d, 3>> tris; ///< the input's faces, by corner positions
    };
    std::vector<HeldPatch> m_held_patches;
    /** @} */
    /**
     * @name The held objects (2026-11-10)
     * The input complex (label 1), the held curves (tagged edges) and points (anchors), the
     * region boundaries and the box (the mesh boundary): the objects the optimization keeps the
     * construction's topology on (label_cleanup()'s label-change test marks them). A held edge is
     * tagged, of the input complex, or an edge of a held face; a held vertex is an anchor, of the
     * input complex, or a corner of a held edge; so the held simplices are closed under taking
     * faces.
     * @{
     */
    bool held_object_face(const Tuple& f) const;
    bool held_object_edge(size_t a, size_t b) const;
    bool held_object_vertex(size_t v) const;
    /// DEBUG_held_topology: per label, band then non-band, the number of connected components
    /// and the Euler characteristic of the held simplices it touches, one copy per chamber (the
    /// cells around a simplex joined across faces that are not held).
    /// With `vertex_touch`, also each held vertex's position and whether the band, the
    /// non-band, touches it in some chamber: what a change is located by.
    /// With `by_kind`, the same restricted to each kind of held object: the input complex, the
    /// held curves and points, the region boundaries, the box (each with its faces).
    std::array<int64_t, 4> held_topology_signature(
        std::map<std::array<double, 3>, std::array<bool, 2>>* vertex_touch = nullptr,
        std::array<std::array<int64_t, 4>, 4>* by_kind = nullptr) const;
    /// DEBUG_held_topology: the signature against the last one; a change is logged, naming
    /// `pass` and the turn. The first call (after the construction) is the baseline.
    void held_topology_check(const std::string& pass);
    std::optional<std::array<int64_t, 4>> m_held_topology;
    std::map<std::array<double, 3>, std::array<bool, 2>> m_held_vertex_touch;
    std::array<std::array<int64_t, 4>, 4> m_held_topology_by_kind{};
    mutable std::vector<std::pair<size_t, Vector3d>> m_held_curve_band_components;
    mutable std::array<size_t, 2> m_held_curve_counts{}, m_held_curve_counts_before{};
    size_t m_held_stale_order2 = 0;
    size_t m_held_topology_changes = 0;
    /** @} */
    /// EXPERIMENTAL_band_volume_rule "surface": how much the face term changes if cell tid's
    /// label flips (band <-> background): + its faces shared with a cell of its own label (they
    /// become front faces), - its faces shared with a cell of the other label (they stop being
    /// front faces); a face on an input-complex cell or on the domain boundary counts neither way.
    /// What label_cleanup()'s surface flips compare against 0.
    double label_flip_surface_change(size_t tid) const;
    /// EXPERIMENTAL_label_cleanup "energy_decrease": the most passes one clean-up runs.
    static constexpr int kEnergyDecreasePasses = 100;
    static constexpr int kPocketMaxRounds = 10;
    /// Set while front_pocket_split() splits: split_edge_before() skips the longest-edge order.
    bool m_pocket_splitting = false;
    /// EXPERIMENTAL_settle_mark "vertex_split": the front edges the last settled turn chose to
    /// split (settle_refinement_turn()); front_pocket_split() splits them and clears the list.
    std::vector<std::array<size_t, 2>> m_settle_split_edges;
    /// HELD-FACE SPLIT: the crossing vertices whose crossing step was refused because a held face
    /// at them left its envelope (smooth_after()'s crossing_step()), each as two positions: where
    /// the step left the vertex, and the first refused try. By position, since the turn's
    /// consolidation renumbers the vertices before the next smoothing pass; by the vertex alone,
    /// since the next turn's collapse pass removes many of its neighbours (MEASURED, out 0.10:
    /// about half the edges listed by both ends were gone by the split). front_pocket_split()
    /// finds each vertex again, asks which of its held faces leave their envelope with it at the
    /// refused try now (held_faces_outside_at()), splits their edges at it, and clears the list.
    /// The 3D twin of 2D's held-segment split.
    mutable std::vector<std::array<std::array<double, 3>, 2>> m_held_split_moves;
    mutable std::mutex m_held_split_mutex;
    /// The held faces at `vid` that leave their containment envelope with `vid` at `y` and their
    /// other corners where they are, each as its three vertices (the held-face split).
    std::vector<std::array<size_t, 3>> held_faces_outside_at(size_t vid, const Vector3d& y) const;

    /// init_optimize: optimize_offset() opens with a stencil_order loop
    /// without refinement. Set by marching_tets(), only when the target is beyond the maximum
    /// marchable distance.
    bool m_init_optimize = false;
    /// Leads every debug frame label: i during the init_optimize loop, g<k> during growth_mode
    /// "linear"'s stage k < N, s0 / s<L>a<A> during growth_mode "smart"'s level 0 / level L's
    /// attempt A, empty otherwise.
    std::string m_frame_prefix;
    /// growth_mode "linear": stages k = 0..N (N = linear_growth_steps), stage k at
    /// growth_stage_target(m_growth_start, target_distance, k, N). Before each stage
    /// target_distance is set to its target and the field rebuilt on it (init_offset_potential());
    /// stages before the last are optimize_offset_loop(false, true) to convergence, their frames
    /// led by g<k>; stage N is the ordinary loop. A stage before the last that does not converge
    /// stops the run there, target_distance and the field set back for the verdict.
    void linear_growth();
    /**
     * @brief growth_mode "smart": which target to try next from the last converged distance,
     * and what an attempt's result means. Pure, so it is unit-tested apart from the mesh.
     *
     * From `base` (d_0, then each converged distance) the j-th try after j failures is at
     * base + (delta - base) / 2^j: delta itself first. A success at delta is the end; a success
     * below it becomes the new base (j and the failures start again); `max_fails` failures from
     * one base give up.
     */
    struct SmartGrowthSchedule
    {
        double base; ///< the last converged distance
        double delta; ///< target_distance
        int max_fails; ///< smart_growth_max_fails
        int j = 0; ///< failed attempts from base, so halvings of the step
        int level = 1; ///< level 0 is the loop at d_0; each success below delta adds one
        double target() const { return j == 0 ? delta : base + (delta - base) / std::ldexp(1., j); }
        enum class Next { Done, Advance, Retry, GiveUp };
        Next report(const bool converged)
        {
            if (converged) {
                if (j == 0) return Next::Done;
                base = target();
                j = 0;
                ++level;
                return Next::Advance;
            }
            ++j;
            return j >= max_fails ? Next::GiveUp : Next::Retry;
        }
    };
    /// growth_mode "smart" (see the spec doc): the loop at d_0 up to max_rounds turns (throws when
    /// it does not converge), then attempts of smart_growth_attempts turns each, as
    /// SmartGrowthSchedule picks their targets, each judged converged and free of faces turned
    /// from the field (optimize_offset_loop(..., turned_free true)). The mesh is stored (take_snapshot()) after
    /// level 0 and after every success, and put back (restore_snapshot()) after every failure;
    /// SmartGrowthSchedule::Next::GiveUp throws. The attempt at target_distance is the final
    /// stage: on success it runs the final TetWild pass and decides the verdict.
    void smart_growth();
    /// Stage k of n's target: d0 + k (delta - d0) / n, so d0 at k = 0, and delta itself at k = n
    /// (not the formula, which rounding can leave a hair off it).
    static double growth_stage_target(double d0, double delta, int k, int n);

    /// Max over the front vertices of ||grad F . n||, F the vertex's front objective
    /// (front_objective()). Logged as the loop's gradient reference.
    double front_gradient_linf();
    /// Its value on the band as constructed, measured once before turn 1.
    double m_front_gradient_reference = 0.;

    EdgeSplitMode m_edge_split_mode = EdgeSplitMode::Midpoint;

    // tag name maps
    std::map<std::string, int64_t> m_tag_name_to_id;
    std::map<int64_t, std::string> m_tag_id_to_name;
    /// The input's overlay tags by name (InputData::overlay_names), set before init_from_image(),
    /// which turns them into ids. A cell is the background (tag 0) iff it carries no tag but
    /// overlays; the run keeps that, and collect_tags() checks it on the way out.
    std::vector<std::string> m_overlay_tag_names;
    std::set<int64_t> m_overlay_tag_ids;
    /// Per entry: it selects an edge tag (a curve offset), whose segments the input's edge tags
    /// already hold (hold_curves_and_points()).
    std::vector<bool> m_offset_edge_tag;

    // if in 'singlebody' mode
    bool m_singlebody = false;
    int64_t m_single_tag;

    // just for retaining in output. dont actually use
    bool m_has_envelope = false;
    MatrixXd m_V_envelope;
    MatrixXi m_F_envelope;
    // m_envelope itself lives on the base, which is what checks tracked-surface triangles
    // against it.
    double m_envelope_eps = -1;

    /**
     * @brief SurfaceTagAttributes::m_surface_class: which of the two tracked surfaces a face
     * belongs to. Same scheme as 2D.
     *
     * OFFSET is the surface the optimization places at target_distance. Every other tracked
     * face -- the input complex, another body's boundary -- keeps the primary class 0 and is
     * envelope-checked by the shared operations exactly as in tetwild and simwild, when it is
     * held (face_is_held()). The domain wall is no tracked face: the box rule holds it.
     */
    static constexpr int INPUT_SURFACE_CLASS = 0;
    static constexpr int OFFSET_SURFACE_CLASS = 1;

    /// The base holds only wmtk::OptimizerParameters; this is the same object, typed.
    Parameters& m_offset_params;

    using VertexExtraCol = wmtk::AttributeCollection<VertexExtra>;
    using EdgeAttCol = wmtk::AttributeCollection<EdgeAttributes>;
    using FaceExtraCol = wmtk::AttributeCollection<FaceExtra>;
    using TetAttCol = wmtk::AttributeCollection<TetAttributes>;
    // m_vertex_attribute and m_face_attribute are the base's; these are registered alongside
    // them in its attribute groups.
    VertexExtraCol m_vertex_extra;
    FaceExtraCol m_face_extra;
    EdgeAttCol m_edge_attribute;
    TetAttCol m_tet_attribute;

    /**
     * @name m_face_extra through the optimization's operations
     *
     * Carried exactly as the base carries m_face_attribute (TetOptimizerMeshSplit.cpp,
     * TetOptimizerMeshCollapse.cpp, TetOptimizerMeshSwaps.cpp), at the canonical face id, which
     * is where every reader looks:
     *   - split: a face of the parents is captured by its sorted vertices (split_before_cells());
     *     afterwards a child face that is a parent face keeps its value, the two halves of a
     *     parent face containing the edge take that face's, and the new faces between a link
     *     edge and the midpoint are reset (split_after_cells()).
     *   - collapse: (v1,l1,l2) and (v2,l1,l2) around the edge are merged (FaceExtra::merge())
     *     onto (v2,l1,l2) (collapse_before_vertex() / collapse_after_vertex()); the other faces
     *     are renamed in place and keep their slots.
     *   - swap: the old cells' faces are captured (swap_before_interior() /
     *     swap_before_surface()); a new cell's face that was one of them keeps its value, every
     *     other face of the new cells is reset (swap_after_cells()) -- but a flip's two new
     *     surface faces, which take the complex's 1 and on_sheet from the two faces they replace
     *     (SwapSurfaceSides::on_complex).
     * close_labels() and the label flip read the label live -- a face of the complex with no
     * label-1 cell beside it (an In entry's selection boundary, the wall two In entries share, a
     * sheet, a 'both' entry's boundary) has nothing to take its 1 from but the carry -- which is
     * why it has to be carried. MEASURED before the flip carried it (2026-11-26, test
     * offset-complex-keeps-its-label): 32, 109 and 10 faces of the complex read 2 after three
     * rounds on the wall, the 'both' box (13 of its corners off the input) and the sheet. A rule
     * in close_labels() that labelled 1 a face between an In band cell and a cell outside the
     * selection covered the one-box case alone (d1f522bea5); with the carry it is not needed.
     *
     * The edge label is carried the same way (edge_label_capture() / edge_label_assign()): an
     * edge's slot is its lowest incident tet's, so an operation that changes the tets around an
     * edge moves it to a slot holding another edge's value or a dead one's. After that, every
     * operation closes the labels over the cells it made (close_labels()).
     * @{
     */
    using FaceExtraMap = std::map<std::array<size_t, 3>, FaceExtra>;
    /// The faces of `tids`, by sorted vertices, first value kept (as face_attribute_tracker()).
    void face_extra_capture(const std::vector<size_t>& tids, FaceExtraMap& out) const;
    /// Every face of `tids`: its captured value when it was captured, else reset.
    void face_extra_assign(const std::vector<size_t>& tids, const FaceExtraMap& captured);
    /// The split's and the swap's capture, per thread.
    wmtk::threading::enumerable_thread_specific<FaceExtraMap> m_face_extra_split, m_face_extra_swap;
    /// The collapse's merged faces around the edge: (merged value, the two link vertices).
    wmtk::threading::enumerable_thread_specific<
        std::vector<std::pair<FaceExtra, std::array<size_t, 2>>>>
        m_face_extra_collapse;
    using EdgeLabelMap = std::map<std::array<size_t, 2>, int>;
    /// The edges of `tids` by sorted vertices; `from`, when given, renamed `to` first (a
    /// collapse's v1 -> v2). Two edges meeting at one key combine by closed_label().
    void edge_label_capture(
        const std::vector<size_t>& tids,
        EdgeLabelMap& out,
        size_t from = size_t(-1),
        size_t to = size_t(-1)) const;
    /// Every edge of `tids`: its captured label when it was captured, else 0.
    void edge_label_assign(const std::vector<size_t>& tids, const EdgeLabelMap& captured);
    /// The split's, the swap's and the collapse's edge capture, per thread.
    wmtk::threading::enumerable_thread_specific<EdgeLabelMap> m_edge_label_split, m_edge_label_swap,
        m_edge_label_collapse;
    /**
     * Restore the closure over `tids`, the cells an operation made: each cell's label onto its
     * faces, each face's onto its edges, each edge's onto its ends (closed_label()), and then
     * VertexExtra::m_is_on_input of every corner from its label, as
     * mark_input_complex_vertices() defines it. Only raises: a carried label stays.
     */
    void close_labels(const std::vector<size_t>& tids);
    /// @}

    TopoOffsetTetMesh(Parameters& _m_offset_params, int _num_threads = 0)
        : wmtk::TetOptimizerMesh(_m_offset_params, nullptr)
        , m_offset_params(_m_offset_params)
    {
        NUM_THREADS = _num_threads;
        // The base owns the vertex, edge and face slots; register the offset's own data with
        // its groups so it is resized, protected and rolled back with them.
        m_vertex_attr_group.add(&m_vertex_extra);
        m_face_attr_group.add(&m_face_extra);
        add_edge_attributes(&m_edge_attribute);
        p_tet_attrs = &m_tet_attribute;

        m_collapse_check_link_condition = false;
        m_collapse_check_manifold = false;

        // As in 2D. The per-vertex Newton solver logs a line per smoothing attempt at info level,
        // which is one line per vertex per pass and buries the run's own output.
        optimization::deactivate_opt_logger();
    }

    ~TopoOffsetTetMesh() override = default;

    ////// wmtk::TetOptimizerMesh hooks

    double cell_quality(const size_t tid) const override { return m_tet_attribute[tid].m_quality; }
    void set_cell_quality(const size_t tid, const double q) override
    {
        m_tet_attribute[tid].m_quality = q;
    }

    /**
     * @brief THE per-tet energy E(t), read from the mesh as it is -- the cell's corners and its
     * label, nothing hypothetical. E = the sum of E(t) over the live cells (global_energy()) is
     * the one energy of the 3D loop.
     *
     *     tet_energy(t) = cell_energy(oriented_tet_vids(t), get_quality(t),
     *                                 cell_is_offset_band(t) && !m_tetwild_pass)
     *
     *     cell_energy(vids, A^3, band) = MAX_ENERGY                          if A^3 >= MAX_ENERGY
     *                                  = (w / s^3) vol A^3 + [band] b(vids)  otherwise
     *
     * w = offset_amips_weight, s = stop_energy (optimization_stop_metric()), so a cell at the stop
     * energy costs about w vol. A^3 is the base's TetOptimizerMesh::get_quality(), the AMIPS^3 the
     * engine stores as the cell quality; its MAX_ENERGY (unscoreable) is the cell's energy. vol A^3
     * is vol_amips3(), from the exact AMIPS^3 and the edge lengths, never from a determinant. b is
     * band_cell_term(): the band cell's part of int_B (d - delta) / delta dV, as an upper bound
     * that no split raises -- vol times the min over all input triangles P of the corner mean of
     * (d_P - delta) / delta. Both terms are volumes, so E converges under refinement. Before the
     * march, while the repulsion runs (m_repulsion_potential set), a cell also carries
     * repulsion_cell_term(); there is no band then. A cell's energy depends on its own four
     * corners and its label alone: an operation changes the energy of the cells it changes and
     * of no other -- except under use_rest_pose, where a plastic cell's (cell_is_plastic(), outside
     * the band and the complex) AMIPS term is vol A^3 against its stamped rest
     * (TetAttributes::rest_pos, VolAMIPSEnergy3D::value_of()), so a restamp changes it too: every
     * plastic cell after each smoothing pass, and the cells an operation makes or changes at that
     * operation. All-plastic operations are decided as exact ties (plastic_tie()), not by
     * comparing the sums.
     *
     * WHERE IT IS COMPARED: always as the SUM of tet_energy() over the cells an operation changes,
     * before against after, the cells summed in the same order each time -- in the loop. In a
     * TetWild pass none of the rules below reads it: TetWild's own decide (m_op_rules).
     *   - Collapse: before = the sum over v1's ring (collapse_before_vertex()); after = the sum
     *     over the survivor's ring less v2's old cells outside v1's ring, which keep their corners
     *     and labels (collapse_after_connectivity()). Refused unless after <= before (a tie passes,
     *     a NaN refuses). Not in coarsening.
     *   - Swaps (3-2, 4-4, 5-6, face swap, interior or a flip of a tracked surface): before = the
     *     sum over the replaced cells (swap_before_interior() / swap_before_surface()); refused
     *     unless the sum over the new cells, labels written, is STRICTLY below it
     *     (swap_after_cells()). Strict, so a swap pass terminates.
     *   - Smoothing (smooth_vertex_under_energy(), smooth_repulsion_vertex()):
     *     the sum over the vertex's ring after the move may not exceed the sum before.
     *   - Split: no rule, unless EXPERIMENTAL_split_energy_gate (the children's sum strictly below
     *     the parents').
     * The engine's own AMIPS^3 rules for collapses and swaps are off: collapse_quality_allowed()
     * and swap_quality_allowed() admit everything, and this energy decides in their place.
     *
     * BAND TERM THAT CANCELS (band_term_cancels()): under EXPERIMENTAL_band_volume_rule "exact"
     * or "front_flux", a collapse or swap whose old cells are all band cells makes new cells that
     * are all band cells too -- a swap gives every new cell the ring's one label (interior) or a
     * ring vertex's side, all of them band (flip); a collapse's new cells are v1's old cells in
     * their own slots with their own labels -- and the new cells cover the region the old ones
     * did. So the band region B is unchanged, and the band term, the integral of (d - delta) /
     * delta over B, changes by exactly 0 -- where value() is exact. On a rule-(a) piece
     * (ExactBandIntegral) value() is an upper bound that depends on the cell, and its change is not
     * 0. So the ring must also be clear of the input's bisectors: no old, candidate or new cell
     * flagged by ExactBandIntegral::front_flux_flag() or beyond its reach (distance_bound()), the
     * test BandVolumeEnergy3D's front form makes for the same reason. Every such cell is made of
     * the ring's vertices, and both tests flag a subset of points only if they flag the points,
     * so the ring's vertices are tested once, before the operation. Such an operation compares
     * its sums without the band term (band_term = false in tet_energy(), tet_energy_sum(),
     * candidate_energy()): before, candidates and after alike. Not under "corner_bound": its
     * per-cell bound changes with the cells. MEASURED on the cube
     * (target 1e-2, bar 1e-4, front_flux, 15 turns, serial, 516 s): these operations spent 97.4 s
     * (19% of the run) integrating band cells, their band change was |dJ| <= 1.2e-13 delta V
     * (rounding), and reading it as 0 flipped 0 of their decisions.
     *
     * CANDIDATE CELLS: the 4-4 and 5-6 case searches (TetMesh::swap_edge_44() / ::swap_edge_56(),
     * scored through swap_edge_44_energy() / swap_edge_56_energy()) and the face swap's gate
     * (swap_face_before()) score cells that do not exist yet, by the same sum: the current cells
     * by the before-sum (op_case 0), a candidate configuration by the sum of candidate_energy()
     * over its cells -- cell_energy() at the candidate's four positions (a swap moves no vertex)
     * with the label swap_after_cells() will write (the ring's one label for an interior swap, the
     * side of a ring vertex the cell contains for a flip). A candidate is taken only when its sum
     * is strictly below the current cells'. swap_after_cells() then applies the rule again on the
     * real cells and stays THE rule; under perform_sanity_checks it compares the committed
     * configuration's score with the sum it reads (swap_scoring_check()). Until 2026-09-28 the
     * search and the gate scored AMIPS^3 alone, so a swap that lowers the energy while raising
     * AMIPS was discarded before the rule saw it: at the cube 1e-3, 93.5% of the valence-4 surface
     * edges whose flip would cut the front's error raised max AMIPS.
     *
     * THE SMOOTHER minimises the vertex's part of E (smoothing_extra_energy()): the AMIPS term
     * over its ring (amips3_energy()) and, unless an input envelope holds the vertex, the band
     * term of its band cells (band_volume_energy_at()) -- the held-vertex exception is measured
     * there; under "exact" not where that term cancels (above), being a constant. Every move is
     * then judged by the ring's sum of this energy: a vertex held on a surface through the engine's
     * projected step, which takes the first projected position where that sum drops
     * (smoothing_ring_energy()); every other vertex through the veto after its solve
     * (smooth_vertex_under_energy()).
     *
     * The front's face measure (face_offset_term()) is not part of E: the exit, the refinement and
     * the frames read it.
     */
    double tet_energy(size_t tid, bool band_term = true) const;
    /// Whether an operation whose old cells are `tids` leaves the band term unchanged exactly, so
    /// its sums leave it out; see tet_energy(), BAND TERM THAT CANCELS.
    bool band_term_cancels(const std::vector<size_t>& tids) const
    {
        // "exact_swept": every operation's sums leave the band term out, and its rule adds the
        // band term's exact change (EXACT SWEPT CHANGE below)
        if (swept_rule()) return true;
        if (m_offset_params.band_volume_rule != "exact" &&
            m_offset_params.band_volume_rule != "front_flux")
            return false;
        // The cells' sum keeps its value only within one piece's integral: every cell of one
        // piece, and a body of no other piece, which a new cell of the same region could take
        // instead (cell_piece()). Until 2026-11-26 the ring's vertices together picked one piece,
        // so a ring of two bodies' cells (a flip of the wall two In entries share) was tested on
        // one body's integral alone.
        std::vector<size_t> vids;
        int piece = -1;
        for (size_t i = 0; i < tids.size(); ++i) {
            if (!cell_is_offset_band(tids[i])) return false;
            const std::array<size_t, 4> vs = oriented_tet_vids(tids[i]);
            const int r = place_piece(vs.data(), 4);
            if (i == 0) piece = r;
            if (r != piece) return false;
            for (const size_t v : vs) vids.push_back(v);
        }
        if (piece >= 0 && size_t(piece) < m_region_offset.size() &&
            std::count(
                m_region_offset.begin(),
                m_region_offset.end(),
                m_region_offset[size_t(piece)]) > 1)
            return false;
        wmtk::vector_unique(vids);
        std::vector<Vector3d> pts;
        pts.reserve(vids.size());
        for (const size_t v : vids) pts.push_back(m_vertex_attribute[v].m_posf);
        const int n = int(pts.size());
        const ExactBandIntegral& eb = *band_exact_for(piece);
        if (eb.front_flux_flag(pts.data(), n)) return false;
        return eb.distance_bound(pts.data(), n) <= eb.front_flux_reach();
    }
    /**
     * EXACT SWEPT CHANGE (EXPERIMENTAL_band_volume_rule "exact_swept", 2026-10-22). The energy is
     * "exact"'s -- b(t) = J_t / delta, J_t = ExactBandIntegral::value() -- but an operation's rule
     * does not integrate its cells before and after: it compares the AMIPS terms of the cells it
     * changes (band_term_cancels() is true for every one) plus the CHANGE of the band term
     * E* / delta, E* = int_B (d - delta) dV, B the union of the band cells, which lives only
     * where B changes, and is integrated exactly there by value() on small tets:
     *
     *   - a vertex v moving from x0 to x1 (smoothing, the projected step, a collapse's v1 moving
     *     onto v2): dE* = sum over the faces f of the boundary of B through v of
     *     sign_f value(conv(x0, x1, a_f, b_f)), f = (v, a_f, b_f) ordered so that its normal
     *     (a_f - x0) x (b_f - x0) points out of B (away from the band cell's fourth corner), and
     *     sign_f = sign((x1 - x0) . that normal) -- +1 where B grows. Why: a band cell
     *     t = [v, a, b, p] moved to [x1, a, b, p] differs from [x0, a, b, p] by the 3-chain
     *     -[x0, x1, b, p] + [x0, x1, a, p] - [x0, x1, a, b] (the boundary of the 4-simplex
     *     [x0, x1, a, b, p] is a 3-cycle, and a 3-cycle in R^3 integrates every function to 0),
     *     one oriented tet per face of t through v, each face as it bounds t (outward). Over the
     *     band cells the faces between two of them cancel; the boundary faces of B are left, each
     *     with the oriented tet [x0, x1, a_f, b_f], whose integral is sign_f times the unsigned
     *     one. Exact for mixed signs and for any move that inverts no cell; a collapse's cells
     *     through v2 become flat and drop out the same way. A vertex on no boundary face of B: 0.
     *   - a swap replacing the cells O by the cells N over the same region: dE* = int over the
     *     3-chain D = (band cells of N) - (band cells of O). D's boundary is the signed sum of the
     *     outward faces of N's band cells less O's (equal faces cancel), and D = cone(p, dD) for
     *     any point p (D - cone(p, dD) is a 3-cycle), so dE* = sum over the faces F of dD of
     *     m_F sign(det[F - p]) value(conv(p, F)), p the vertex on the most faces of dD (their
     *     cones are flat). An interior swap (one label over the ring, no boundary face of B
     *     changes): 0 without a call; a surface flip, (a,b,c) + (a,b,d) -> (a,c,d) + (b,c,d):
     *     dD = the boundary of the tet (a, b, c, d) and dE* = +/- value(a, b, c, d), one call.
     *   - a split: 0 (the children tile the parents, labels inherited).
     * The decisions read these changes; tet_energy(), the settle test and every whole-mesh sum
     * read "exact"'s J_t. Where value() takes rule (a)'s bound on a curved piece, the bound
     * depends on the cell, and the swept change is not the difference of the cells' bounds.
     * MEASURED (mac-mini, 2026-10-22, 3 turns, on main), every accepted operation's swept change
     * against the change of its cells' sum of value(): within 1.2e-18 on the cube outward and
     * inward; on the screw piece 15 within 2.7e-15 on exact pieces, up to 2.1e-3 (front
     * smoothing) where a rule-(a) piece is involved. Under TetWild's rules (m_op_rules) every
     * operation keeps TetWild's own: no sum rule reads any of this.
     *
     * Several entries (Parameters::offsets): each band cell t integrates its own piece's
     * integrand, r(t) = place_piece() of its corners (band_cell_term()), so E* / delta is the sum
     * over the pieces r of E*_r / delta_r, E*_r = int_{B_r} (d_r - delta_r) dV, B_r the band
     * cells of piece r, and the change is the sum of each B_r's:
     *   - a vertex move: the boundary faces of B_r through v -- the cell across not a band cell
     *     of piece r, so a face between band cells of two pieces bounds both -- each swept tet
     *     integrated as its cell's piece (band_swept_faces(), one list per piece, the pieces read
     *     where the move starts). A cell whose piece the operation changes (its corners' pieces,
     *     a collapse replacing one; or, where no corner has one, nearest_piece() of its first
     *     corner's position) adds b_{r1}(t) - b_{r0}(t) on the cell after the operation
     *     (band_relabel_change()).
     *   - a swap: band_chain_change() at the cells' piece where its band cells, old and new, are
     *     all of one; otherwise, per piece, band_chain_change() of that piece's old and new band
     *     cells (swap_swept_change(); until 2026-11-26 the change of its cells' own terms, see
     *     there).
     * With one entry every cell is piece -1, and every change is the one above, bit for bit.
     * MEASURED (several-offsets-optimize-distances, its case b one cube at 0.3, a at 0.1, 0.5
     * apart, 5 turns, 1 thread), each change against the change of its cells' band_cell_term():
     * with the moving vertex's piece read for every face, a face between band cells of two
     * pieces read as inside B, and a swap's cells read at one piece, 18 of 10028 smoothing moves
     * (17 decided otherwise), 286 of 72596 collapses (150; 258 cells changing piece) and 9 of
     * 2540 swaps (7; each with band cells of two pieces) were off, and b's front ended at 0.252
     * against the check's 0.285, not converged ("exact" passes); now none is off (to 1e-9 of the
     * terms), 49 cells changing piece in collapses, and b's front passes. The 2D twin
     * (TopoOffsetTriMesh, EXACT SWEPT CHANGE) failed the same check at 0.278.
     */
    /// "exact_swept" (EXACT SWEPT CHANGE).
    bool swept_rule() const { return m_offset_params.band_volume_rule == "exact_swept"; }
    /// EXACT SWEPT CHANGE: dE* / delta for vid moving from x0 to x1, the boundary faces of B
    /// through vid read from the mesh (labels, connectivity, the other corners' positions), each
    /// piece's cells as theirs; the change of a cell's piece aside (band_relabel_change()). `st`
    /// collects value()'s statistics (rule-(a) pieces) when given.
    double band_swept_change(
        size_t vid,
        const Vector3d& x0,
        const Vector3d& x1,
        ExactBandIntegral::Stats* st = nullptr) const;
    /// EXACT SWEPT CHANGE, several entries: the boundary faces of B_r through a vertex as
    /// (a_f, b_f), B_r the band cells of piece r (place_piece() of the cell; -1, the only one,
    /// with one entry).
    struct SweptFacesOfPiece
    {
        int piece = -1;
        std::vector<std::array<Vector3d, 2>> faces;
    };
    /// band_swept_change() in two halves: the boundary faces of each B_r through vid, ordered out
    /// of B_r at x0 (no value() call), one list per piece in the order the ring first meets it,
    /// and the sum over them for a move x0 -> x1, each list at its piece's distance and
    /// integral. A boundary face of B_r has one cell of B_r at it, the cell across it not one
    /// (another piece's, no band cell, or none: the domain wall). The pieces are read on the mesh
    /// as it is (place_piece()).
    void band_swept_faces(size_t vid, const Vector3d& x0, std::vector<SweptFacesOfPiece>& pieces)
        const;
    double band_swept_sum(
        const Vector3d& x0,
        const Vector3d& x1,
        const std::vector<SweptFacesOfPiece>& pieces,
        ExactBandIntegral::Stats* st = nullptr) const;
    /// EXACT SWEPT CHANGE: the band cells among tids with their pieces (place_piece()), sorted,
    /// read before an operation for band_relabel_change().
    std::vector<std::pair<size_t, int>> band_cell_pieces(const std::vector<size_t>& tids) const;
    /// EXACT SWEPT CHANGE: the change of the band term where an operation changed a cell's piece:
    /// the sum over the band cells t among tids whose piece r1 now is not the r0 `before` gives
    /// them of b_{r1}(t) - b_{r0}(t), t as it now is; 0 with one entry.
    double band_relabel_change(
        const std::vector<size_t>& tids,
        const std::vector<std::pair<size_t, int>>& before) const;
    /// EXACT SWEPT CHANGE: dE* / delta for the band cells `old_band` replaced by `new_band` over
    /// the same region, all of piece `piece` (-1: the whole complex's integral and the run's
    /// distance, one entry's), at the current positions (a swap moves no vertex).
    double band_chain_change(
        const std::vector<std::array<size_t, 4>>& old_band,
        const std::vector<std::array<size_t, 4>>& new_band,
        ExactBandIntegral::Stats* st = nullptr,
        int piece = -1) const;
    /// "exact_swept": the swap in flight's dE* / delta, `new_band` the band cells among its new
    /// cells (by candidate_label() in the case search, by the labels written in the rule), the
    /// old ones SwapRecord::old_band. Where the band cells, old and new, are all of one piece
    /// (place_piece(); the old ones' read before the swap): 0 for an interior swap,
    /// band_chain_change() at that piece for a flip. Otherwise, per piece, band_chain_change() of
    /// its old and new band cells (EXACT SWEPT CHANGE, several entries).
    double swap_swept_change(const std::vector<std::array<size_t, 4>>& new_band, bool flip);
    /// "exact_swept": the smoother's acceptance after a solve moved vid from x0 to where it is.
    /// The move stands iff the ring's AMIPS change (tet_energy_sum(ring, false) - amips_before)
    /// plus band_swept_change() is <= 0 (a tie passes, a NaN refuses); if not, the step is
    /// halved toward x0 and tested again, up to kSweptHalvings times, then refused. The halved
    /// positions are on the segment between two valid positions, and the positions at which
    /// vid's ring has no inverted cell are an intersection of half-spaces, so they are valid
    /// too (tested anyway, exactly). Counts into c. At a position where the solve's search model
    /// took its last value, the model's value is the change (BandVolumeEnergy3D::swept_value_at(),
    /// the same function of the same inputs), each piece's model its piece's. The faces and the
    /// cells' pieces are read with vid at x0, where the move starts. MEASURED (Thingi 70565 piece 16 inward at 0.5
    /// delta_1, 1 thread, turn 7, 2026-11-02): in 8977 of 8977 front solves the model's last value
    /// was at the solve's end, bit-equal to band_swept_change() there; the test's value() calls
    /// took 5.0 s of the turn's 260 s.
    static constexpr int kSweptHalvings = 4;
    struct SweptCounters
    {
        std::atomic<size_t> solves{0}, refused{0};
        std::array<std::atomic<size_t>, kSweptHalvings + 1> accepted{};
    };
    bool swept_accept(
        size_t vid,
        const std::vector<size_t>& ring,
        const Vector3d& x0,
        double amips_before,
        SweptCounters& c);
    mutable SweptCounters m_swept_front, m_swept_nonfront;
    /// "exact_swept": the search models band_volume_energy_at() built last on this thread, one per
    /// piece in band_swept_faces()'s order, for swept_accept().
    mutable wmtk::threading::enumerable_thread_specific<
        std::vector<std::shared_ptr<const BandVolumeEnergy3D>>>
        m_swept_model;
    /// "exact_swept": the smoother's search model's derivative evaluations, and of them those
    /// taken from the ring's band cells (BandVolumeEnergy3D::set_swept()), per pass.
    mutable BandVolumeEnergy3D::SweptDerivCounts m_swept_derivs;
    /// "exact_swept", the projected step: the vertex smooth_vertex_under_energy() smooths, and at the
    /// `stored` call of smoothing_ring_energy() its position, its boundary faces of each B_r
    /// (band_swept_faces()) and its band cells' pieces (band_cell_pieces()), which every
    /// candidate's band change is taken from.
    struct SweptStored
    {
        size_t vid = 0;
        Vector3d x0 = Vector3d::Zero();
        std::vector<SweptFacesOfPiece> pieces;
        std::vector<std::pair<size_t, int>> cell_pieces;
    };
    mutable wmtk::threading::enumerable_thread_specific<SweptStored> m_swept_stored;
    /**
     * @brief What the shared smoother's projected step compares for a vertex held on a surface:
     * the sum of tet_energy() over the one-ring, the rule every other move answers to (under
     * TetWild's rules, m_op_rules, the base's max over the ring). The step
     * takes the first projected position where it is strictly below the sum before the move.
     *
     * Read on the mesh as it is in both calls: the engine asks for the value before the move
     * (`stored`) before its solve moves the vertex, and a candidate's after the candidate is
     * placed. Until this hook the step took the first position where the ring's MAX of
     * offset_amips_weight AMIPS^3 dropped, and the veto after it refused a move that raised the
     * sum -- measured on the cube (target 1e-2, bar 1e-4, serial, 7 turns): 5,270 such refusals
     * of 21,687 held moves, 2,964 of them moves whose AMIPS part fell and whose band part rose.
     * Now the step looks on along its shorter steps for a position E accepts.
     */
    double smoothing_ring_energy(const std::vector<Tuple>& ring, const bool stored) const override
    {
        // TetWild's rules (m_op_rules): the base's max over the ring.
        if (tetwild_rules()) return TetOptimizerMesh::smoothing_ring_energy(ring, stored);
        double s = 0.;
        if (swept_rule()) {
            // "exact_swept": the ring's AMIPS terms plus the band term's change from the position
            // at the `stored` call (EXACT SWEPT CHANGE); the vertex is the one
            // smooth_vertex_under_energy() is smoothing, the same in both calls
            for (const Tuple& loc : ring) s += tet_energy(loc.tid(*this), false);
            auto& st = m_swept_stored.local();
            const size_t vid = st.vid;
            const auto vs = oriented_tet_vids(ring.front().tid(*this));
            if (std::find(vs.begin(), vs.end(), vid) == vs.end()) {
                log_and_throw_error(
                    "exact_swept: the projected step's ring is not vertex {}'s",
                    vid);
            }
            std::vector<size_t> tids;
            for (const Tuple& loc : ring) tids.push_back(loc.tid(*this));
            if (stored) {
                // the faces and the cells' pieces where the move starts (swept_accept())
                st.x0 = m_vertex_attribute[vid].m_posf;
                band_swept_faces(vid, st.x0, st.pieces);
                st.cell_pieces = band_cell_pieces(tids);
                return s;
            }
            return s + band_swept_sum(st.x0, m_vertex_attribute[vid].m_posf, st.pieces) +
                   band_relabel_change(tids, st.cell_pieces);
        }
        for (const Tuple& loc : ring) s += tet_energy(loc.tid(*this));
        // EXPERIMENTAL_band_volume_rule "surface": the offset faces through the vertex move with
        // it (smooth_vertex_under_energy() names it off the front).
        if (surface_energy()) {
            const size_t vid = m_smoothing_vid.local();
            if (vid != size_t(-1) && m_vertex_extra[vid].m_is_on_offset) s += surface_term_at(vid);
        }
        return s;
    }
    /// vol AMIPS^3 of a valid cell from its AMIPS^3 and edge lengths, never from a determinant:
    /// AMIPS = tr / det(J)^(2/3) gives vol = (sqrt2/12) (tr/AMIPS)^(3/2), so vol AMIPS^3 =
    /// (sqrt2/12) tr^(3/2) sqrt(AMIPS^3), tr = tr(J^T J) = (1/2) sum over the six edges of |e|^2 (no
    /// cancellation). Measured: a nearly flat tet (exact 6V = 1.5e-21, edges ~1.5) whose double
    /// determinant came out 0 was priced at 0 against an exact 1.7e21, and a collapse that made it
    /// passed the rule (one-slot model, stage 2: max AMIPS 1.9e14).
    double vol_amips3(const std::array<size_t, 4>& vids, const double amips3) const
    {
        double tr = 0.;
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) {
                tr += (m_vertex_attribute[vids[size_t(i)]].m_posf -
                       m_vertex_attribute[vids[size_t(j)]].m_posf)
                          .squaredNorm();
            }
        }
        tr *= 0.5;
        return std::sqrt(2.) / 12. * tr * std::sqrt(tr) * std::sqrt(amips3);
    }

    /**
     * @brief b(t), one band cell's part of int_B (d - delta) / delta dV, as an upper bound:
     *
     *     vol * min over ALL input triangles P of (1/4) sum over the 4 corners q of
     *           (d_P(q) - delta) / delta,
     *
     * d_P the distance to input triangle P alone, delta = target_distance, vol the cell's unsigned
     * volume (the cell is valid wherever this is read). An upper bound on the exact
     * vol * mean of (d - delta)/delta for every P: d <= d_P, and the convex d_P lies below its
     * linear interpolant. A function of the four corners alone, and no split raises it: each
     * child's min includes the parent's minimiser, whose finer interpolant lies lower. Exact where
     * one triangle's distance is affine on the cell. Signed: about -vol for a cell at the input,
     * positive beyond the level set. A volume, as vol AMIPS^3 is. One input region only (the
     * triangles are the whole input's): refused otherwise.
     *
     * Why the corner bound rather than a quadrature of d over the cell: corners on the input read
     * (d - delta)/delta = -1 whatever the cell's interior is, so the mean over the four corners and
     * the centroid read a band tet with all four corners on the input as -1.57 against a dense
     * +4.83, and the whole band as -41.0 against a dense +13.1 (one-slot model, stage 1, cells
     * about 10x target_distance). Why the min over ALL triangles rather than over each corner's
     * nearest plus a triangle stored on the cell at the last split pass: over 2000 band cells with
     * a front vertex on the last frames of the cube (24 triangles) and 100026 (1736), the corners'
     * nearest missed the min in 0.1% and 4.5% of the cells, by up to 23 and 70 bars -- corners lie
     * on input edges and vertices, where triangles tie -- and the term depended on how the cell
     * was made. No triangle outside the corners' nearest (ties included) had a smaller mean; the
     * exact search is min_mean_distance(), on m_input_complex_envelope.
     *
     * That is EXPERIMENTAL_band_volume_rule "corner_bound". Under "exact", the default, b(t) is
     * J_t / delta, J_t = int_t (d - delta) dV in closed form (ExactBandIntegral::value()): exact
     * up to rounding, and an upper bound only on the pieces of t where two features' regions
     * meet on a curved border (rule (a)). Under "front_flux" b(t) is the same J_t / delta: the
     * front form changes how the smoother evaluates the band term, not the term. A cell's part
     * of the front form is oint_dt G.n dA + D_t (ExactBandIntegral.hpp), which IS
     * int_t (d - delta) dV by the divergence theorem, so the operations, the veto and the global
     * energy read it as value() computes it. The two can differ only on rule-(a) pieces, where
     * value() takes an upper bound and the front form labels the piece exactly, or throws where
     * a curved bisector crosses it. See the spec doc. `tag`: the tag set the cell carries as a
     * band cell where it is not one yet (cell_piece()).
     */
    double band_cell_term(const std::array<size_t, 4>& vids, const CellTag* tag = nullptr) const
    {
        if (m_offset_params.band_volume_rule == "exact" ||
            m_offset_params.band_volume_rule == "front_flux" || swept_rule()) {
            // EXPERIMENTAL_band_volume_rule "exact" (and "front_flux", whose per-cell quantity
            // it is, see above): J_t / delta, J_t = int_t (d - delta) dV in closed form
            // (ExactBandIntegral), in place of the corner bound. The cell's own piece's distance
            // and integral (place_piece(); the run's and the whole complex's with one entry).
            return band_cell_term(vids, place_piece(vids.data(), 4, tag));
        }
        int64_t best = -1;
        return band_cell_corner_bound(vids, best, tag);
    }
    /// band_cell_term()'s J_t / delta ("exact" and the rules that take its term) at piece r's
    /// distance and integral, whatever the cell's piece: EXACT SWEPT CHANGE's change of a cell's
    /// piece.
    double band_cell_term(const std::array<size_t, 4>& vids, const int r) const
    {
        const std::array<Vector3d, 4> p = {
            {m_vertex_attribute[vids[0]].m_posf,
             m_vertex_attribute[vids[1]].m_posf,
             m_vertex_attribute[vids[2]].m_posf,
             m_vertex_attribute[vids[3]].m_posf}};
        const double delta = region_delta(r);
        return band_exact_for(r)->value(p, delta) / delta;
    }
    /// band_cell_term()'s value, with its minimising triangle in `best`.
    double band_cell_corner_bound(
        const std::array<size_t, 4>& vids,
        int64_t& best,
        const CellTag* tag = nullptr) const
    {
        const int r = place_piece(vids.data(), 4, tag);
        const double delta = region_delta(r);
        std::array<Vector3d, 4> p;
        for (int j = 0; j < 4; ++j) p[size_t(j)] = m_vertex_attribute[vids[size_t(j)]].m_posf;
        const double vol = std::abs((p[1] - p[0]).dot((p[2] - p[0]).cross(p[3] - p[0]))) / 6.;
        const double md =
            min_mean_distance(*envelope_for(r), m_input_complex_pad, p.data(), 4, best);
        return vol * ((md - delta) / delta);
    }
    /// EXPERIMENTAL_band_volume_rule "exact" or "front_flux", or EXPERIMENTAL_settle_refinement
    /// with settle_mark "max" (its exact max over a front face): the input's triangles for the
    /// exact integral, built once by init_offset_potential() on m_input_complex_envelope.
    std::shared_ptr<const ExactBandIntegral> m_band_exact;
    /// Several entries of Parameters::offsets: one exact integral per piece of the input complex,
    /// over its own primitives at its own distance (init_band_exact()); empty otherwise.
    std::vector<std::shared_ptr<const ExactBandIntegral>> m_region_band_exact;
    /// The exact integral a place of piece r reads (place_piece()): its piece's, with several
    /// entries; m_band_exact, the whole complex's, otherwise.
    const std::shared_ptr<const ExactBandIntegral>& band_exact_for(const int r) const
    {
        return (r >= 0 && size_t(r) < m_region_band_exact.size()) ? m_region_band_exact[size_t(r)]
                                                                  : m_band_exact;
    }
    /// The distance engine a place of piece r reads: its piece's envelope (m_region_envelopes),
    /// with several entries; m_input_complex_envelope, the whole complex's, otherwise.
    const std::shared_ptr<Envelope>& envelope_for(const int r) const
    {
        return (m_offset_params.offsets.size() > 1 && r >= 0 &&
                size_t(r) < m_region_envelopes.size())
                   ? m_region_envelopes[size_t(r)]
                   : m_input_complex_envelope;
    }
    /// The AMIPS term's weight, w / s^3 (w = offset_amips_weight, s = stop_energy): the term is
    /// w vol (AMIPS / s)^3, about w vol for a cell at the stop energy.
    double band_amips_weight() const
    {
        const double s = optimization_stop_metric();
        return m_offset_params.offset_amips_weight / (s * s * s);
    }
    /// One cell's energy from its corners, its AMIPS^3 and its band label; see tet_energy().
    /// `tag`: a candidate's tag set (candidate_tag()), as band_cell_term() takes it.
    double cell_energy(
        const std::array<size_t, 4>& vids,
        const double amips3,
        const bool band,
        const CellTag* tag = nullptr) const
    {
        if (amips3 >= MAX_ENERGY) return MAX_ENERGY;
        double a = band_amips_weight() * vol_amips3(vids, amips3);
        // EXPERIMENTAL_band_volume_rule "surface": no cell carries an offset term; it lives on the
        // front's faces (surface_face_term()), which every rule adds beside the cells' sums.
        if (band && !surface_energy()) a += band_cell_term(vids, tag);
        if (m_repulsion_potential) a += repulsion_cell_term(vids);
        return a;
    }
    /// The sum of tet_energy() over `tids`, in their order: what every rule compares.
    double tet_energy_sum(const std::vector<size_t>& tids, bool band_term = true) const;
    /// cell_energy() of a candidate cell of the swap in flight, which does not exist yet, with the
    /// label swap_after_cells() will write. See tet_energy(), CANDIDATE CELLS.
    double candidate_energy(const std::array<size_t, 4>& vids);
    /// The label swap_after_cells() will write on the candidate cell vids (candidate_energy(),
    /// and "exact_swept"'s case search).
    int candidate_label(const std::array<size_t, 4>& vids);
    /// The tag set swap_after_cells() will write on the candidate cell vids, as candidate_label()
    /// the label (cell_piece() reads a band cell's entry from it).
    CellTag candidate_tag(const std::array<size_t, 4>& vids);
    /// Collapses and swaps refused for raising E over the cells they change, per operation group
    /// ([band volume energy]).
    mutable std::atomic<int> m_volume_reject_collapse{0}, m_volume_reject_swap{0};
    /// EXPERIMENTAL_split_energy_gate: the split in flight's parents' sum of tet_energy() (taken in
    /// split_before_cells()), and the splits refused for not lowering it, per operation group.
    mutable wmtk::threading::enumerable_thread_specific<double> m_split_energy_before;
    mutable std::atomic<int> m_volume_reject_split{0};

    /// E, the sum of tet_energy() over every live tet: the [band volume energy] lines'. Under
    /// EXPERIMENTAL_band_volume_rule "surface" plus surface_term_total().
    double global_energy() const;
    /// The offset energy: band_cell_term() summed over the band cells, E without its AMIPS term;
    /// under "surface" surface_term_total(). What the settle test compares
    /// (settle_refinement_turn()).
    double offset_energy() const;

    /**
     * @name EXPERIMENTAL_band_volume_rule "surface" (2026-10-27, Spencer's HackMD "Global surface
     * integral", revised the same day; offset weight 1 since 2026-10-28): E = (w / s^3) sum_t V_t
     * A(t)^3 + L / front_conv^2
     * sum over the front's faces of O(f), L the bounding box diagonal, O(f) = (A_f / |S|) sum over the stencil points x_i
     * (face_stencil(): stencil_order, EXPERIMENTAL_stencil_type) of (d(x_i) - delta)^2. No cell
     * carries an offset term (cell_energy()); every rule adds the faces it changes beside its
     * cells' sums: a collapse the offset faces through its two ends before against the survivor's
     * after, a flip of the offset surface its two faces out and two in, a split the faces on the
     * edge against the new vertex's, a smoothing move the faces through the vertex. A face outside
     * those is unchanged by the operation and left out of both sides.
     * @{
     */
    bool surface_energy() const { return m_offset_params.band_volume_rule == "surface"; }
    /// W = L / front_conv_frac()^2, L the bounding box diagonal (diag_l): W A_f mean r^2, r =
    /// (d - delta) / delta, is L (A_f / |S|) sum
    /// (d - delta)^2 / front_conv^2 -- a volume, as the AMIPS term (w / s^3) V A^3 is, both
    /// integrands 1 at convergence (HackMD, 2026-10-27 revision).
    double surface_term_weight(int piece = -1) const;
    /// W A_f m_f of triangle (a, b, c), its corners read in ascending vertex order so every
    /// reader gets the same number (SurfaceOffsetError3D::face_value()); +inf where a stencil
    /// point is unmeasurable; 0 without a potential.
    double surface_face_term(size_t a, size_t b, size_t c) const;
    /// surface_face_term() summed over the live offset faces through vid.
    double surface_term_at(size_t vid) const;
    /// ... over every live offset face.
    double surface_term_total() const;
    /// O*, the settle test's metric under "surface" (HackMD "settlement option 2"): the max over
    /// every live offset face's stencil points (face_stencil(), stencil_order) of
    /// (d - delta)^2, a squared length; +inf when a point is unmeasurable, 0 without a front or
    /// a potential.
    double stencil_max_sq_error() const;
    /// The max over face f's stencil points (face_stencil()) of (d - delta)^2, +inf when a point is
    /// unmeasurable, 0 without a potential: one face's share of O* (stencil_max_sq_error() is its
    /// max over the front), and EXPERIMENTAL_settle_mark "stencil"'s test.
    double face_stencil_max_sq(const std::array<size_t, 3>& f) const;
    /// O_g = int over the front of (d - delta)^2 dS by the faces' stencils, sum_f (A_f / |S|)
    /// sum_k (d(x_k) - delta)^2: the face term without its weight, a squared length times an
    /// area; EXPERIMENTAL_settle_test "bar"'s metric. +inf where a point is unmeasurable.
    double surface_integral_raw() const;
    /// What the settle test compares turn to turn: offset_energy() under the volume rules; under
    /// "surface" stencil_max_sq_error() (EXPERIMENTAL_settle_test "stall") or
    /// surface_integral_raw() ("bar").
    double settle_metric() const
    {
        if (!surface_energy()) return offset_energy();
        return m_offset_params.settle_test == "bar" ? surface_integral_raw()
                                                    : stencil_max_sq_error();
    }
    /// The live offset faces through vid, as sorted vertex triples (for_each_live_offset_face_at()).
    void live_offset_faces_at(size_t vid, std::vector<std::array<size_t, 3>>& out) const;
    /// The vertex the shared smoother is placing on this thread, for smoothing_ring_energy()
    /// (which is handed the ring alone); size_t(-1) outside smooth_vertex_under_energy() and at a front vertex.
    mutable wmtk::threading::enumerable_thread_specific<size_t> m_smoothing_vid{size_t(-1)};
    /** @} */
    /// 1 / front_conv_frac()^2: the factor that turns a squared relative error into a squared
    /// error in units of the tolerance. The scale of face_offset_term() and of the repulsion term.
    double offset_term_weight(const int piece = -1) const
    {
        const double f = front_conv_frac_of(piece);
        return 1. / (f * f);
    }

    /**
     * @brief Place a vertex, keeping its exact and rounded coordinates in step.
     *
     * The offset works in doubles throughout, so every vertex it places is rounded: its exact
     * position is its double one (set_pos_to_posf). The shared split's exact-midpoint fallback
     * and the exact tests around an unrounded neighbour read it through pos().
     */
    void set_vertex_position(const size_t vid, const Vector3d& p)
    {
        m_vertex_attribute[vid].m_posf = p;
        m_vertex_attribute[vid].set_pos_to_posf();
        m_vertex_attribute[vid].m_is_rounded = true;
    }
    /// An exact position an earlier run could not round (its V_rational, InputData::V_input_r):
    /// rounded at once when its double is it, else kept exact, m_posf its rounding.
    void set_exact_vertex_position(const size_t vid, const Vector3r& p)
    {
        auto& va = m_vertex_attribute[vid];
        va.m_posf = to_double(p);
        va.m_is_rounded = to_rational(va.m_posf) == p;
        if (va.m_is_rounded) {
            va.set_pos_to_posf();
        } else {
            va.set_pos(p);
            m_all_rounded.store(false, std::memory_order_relaxed);
        }
    }

    /// Whether face `fid` is on the offset surface / bounds a region -- any tracked face that is
    /// not the offset surface. The input complex is included, and deliberately: both are held by
    /// the same per-tag envelopes and neither is what the optimization moves.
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

    /**
     * @brief A face's shared surface tags together with the offset's own label.
     *
     * The marching-tets splits snapshot a face and write it back onto the pieces it became,
     * and both halves have to travel together.
     */
    struct FaceSnapshot
    {
        FaceAttributes tags;
        FaceExtra extra;
    };
    FaceSnapshot face_snapshot(const size_t fid) const
    {
        return FaceSnapshot{m_face_attribute[fid], m_face_extra[fid]};
    }
    void restore_face(const size_t fid, const FaceSnapshot& s)
    {
        m_face_attribute[fid] = s.tags;
        m_face_extra[fid] = s.extra;
    }

    /**
     * @brief Tag the two tracked surfaces for the optimization phase.
     *
     * The offset surface is the faces across which the incident tet labels differ, so it falls
     * out of the labelling and is recomputed here once. The 2D twin is
     * TopoOffsetTriMesh::label_offset_boundary().
     */
    void label_offset_boundary();

    /// Whether tet `tid` belongs to the closed offset region, read from its label: the band
    /// (label 2) plus the input complex it wraps (label 1). Every operation carries the label
    /// onto the cells it creates, so this is exact; tags cannot express the distinction.
    bool cell_in_region(const size_t tid) const
    {
        const int l = m_tet_attribute[tid].label;
        return l == 1 || l == 2;
    }
    /// Whether tet `tid` is part of the INPUT complex the band wraps.
    bool cell_is_input_complex(const size_t tid) const { return m_tet_attribute[tid].label == 1; }
    /// Whether all three corners of a face are on the input complex (VertexExtra::m_is_on_input):
    /// after the simplicial embedding, a face of the complex. The band's inner interface for an
    /// In entry, whose complex is its selection's boundary and has no cell.
    bool face_on_input_complex(const std::array<size_t, 3>& vids) const
    {
        return m_vertex_extra[vids[0]].m_is_on_input && m_vertex_extra[vids[1]].m_is_on_input &&
               m_vertex_extra[vids[2]].m_is_on_input;
    }
    /// Whether the face `vids` between band cell `band` and non-band cell `other` (size_t(-1):
    /// the outside of the mesh) is on an In entry's complex, the boundary of its selection: the
    /// band cell's entry (band_cell_entry()) is In and `other` is outside its selection. Three
    /// corners on the complex are necessary (labels are closed downward), not sufficient: where
    /// In entries touch, or after an operation, a front face can have all three corners on the
    /// complex. Out: the complex is cells, read off their label; Both: the band covers both
    /// sides of the complex. MEASURED before (corners alone, scan_1 frame 0, 48 touching In
    /// entries, 2026-11-17): front faces read as held, and the first swap pass threw "a tracked
    /// simplex has an empty input set" (a front face has no labels).
    bool band_face_on_in_complex(
        const size_t band,
        const size_t other,
        const std::array<size_t, 3>& vids) const;
    /// Whether cell tid, off the band, lies off the side its piece's entry grows on: outside the
    /// selection of an In entry (`piece` as place_piece() gives it; the entry of a piece is
    /// m_region_offset's, entry 0 with one). The label clean-up's side test reads an unsigned
    /// bound of the distance to the complex, the selection's boundary for In, so such a cell
    /// within the target of it would read as inside the level set: flipped into the band, or,
    /// held out by the complex, the level set out of reach. Out: the cells inside its solid are
    /// the complex (label 1), which the clean-up never flips; Both: either side.
    bool cell_off_offset_side(const size_t tid, const int piece) const
    {
        if (m_offset_params.offsets.empty()) return false;
        size_t k = 0;
        if (m_offset_params.offsets.size() > 1) {
            if (piece < 0 || size_t(piece) >= m_region_offset.size()) return false;
            k = size_t(m_region_offset[size_t(piece)]);
        }
        return m_offset_params.direction(k) == Parameters::Offset::Direction::In &&
               !cell_in_selection(k, tid);
    }
    /// Whether tet `tid` is part of the offset BAND (as opposed to the input complex).
    bool cell_is_offset_band(const size_t tid) const { return m_tet_attribute[tid].label == 2; }

    // ------- the plastic medium (use_rest_pose) -------

    /// Set while the loop runs under use_rest_pose (not in the final pass, which is TetWild's
    /// regular-tet AMIPS).
    bool m_plastic_active = false;
    /// Every cell outside the offset band and the input complex (cell_in_region() false), while
    /// the plastic medium is active: its AMIPS term in tet_energy() and in the smoother is
    /// against its stamped rest shape (TetAttributes::rest_pos) instead of the regular tet. The
    /// band and the complex are elastic.
    bool cell_is_plastic(const size_t tid) const
    {
        return m_plastic_active && !cell_in_region(tid);
    }
    /// The rest edge matrix of a plastic cell with a valid rest, columns rest_pos[k] -
    /// rest_pos[0] in the oriented order; false when the cell is not plastic, has no rest, or the
    /// rest holds no shape (det <= 0) -- the cell is then measured against the regular tet.
    bool plastic_rest(const size_t tid, Eigen::Matrix3d& R) const;
    /// Stamp rest := current for every plastic cell; called when the loop starts and after every
    /// smoothing pass (smoothing_pass_done()). A no-op while the plastic medium is off.
    void stamp_plastic_rests();
    /// Stamp one cell's rest := its current corners (oriented order). For the cells a split or a
    /// swap creates and a collapse changes, before the operation's energy rule; a no-op unless
    /// the cell is plastic.
    void stamp_rest_cell(size_t tid);
    /// Whether every cell of `tids` is plastic (cell_is_plastic()). False for an empty set.
    bool all_plastic(const std::vector<size_t>& tids) const;
    /**
     * @brief THE PLASTIC TIE: whether an operation's energy is exactly the same before and after.
     * `before` are the cells it replaces (live, read in its before-hook), `after_labels` the
     * labels of the cells it will make or change. True when the plastic medium is on, every
     * before cell is plastic (all_plastic()) and every after cell is plastic (a label other than
     * 1 and 2: no band cell, no input-complex cell). The rests are up to date at every rule --
     * restamped after every smoothing pass and, in the operations, on every cell made or changed
     * -- so the before cells are at their rests and the after cells are stamped before any rule
     * reads them.
     *
     * Then every cell on both sides has A = 3 and an AMIPS term of (w / s^3) 27 vol, no band term,
     * and the operation retriangulates one region of one total volume: the two sums of
     * tet_energy() are EQUAL in exact arithmetic. Floating point does not reproduce it --
     * measured on 2000 perturbed all-plastic collapses with VolAMIPSEnergy3D::value_of()'s
     * arithmetic, the relative difference had median 3.5e-16 and max 3.1e-15, after > before in
     * 876, after < before in 858, an exact tie in 266 -- so the rules take the equality instead
     * of comparing: a swap is refused outright (its rule is strict), a collapse is not gated by
     * the energy (a tie passes) and answers only to the length gate, the inversion test and the
     * other refusals.
     */
    bool plastic_tie(const std::vector<size_t>& before, const std::vector<int>& after_labels) const;

    /// The 3D optimization phase: split / collapse / swap / smooth on the shared driver.
    void optimize_offset(const std::filesystem::path& output_file);

    /**
     * @brief How far the offset surface is from where it should be: {max, avg} over vertices.
     *
     * The absolute error |dist(v, input complex) - target_distance| over the offset-surface
     * vertices only, pinned ones included. Mirrors TopoOffsetTriMesh::compute_distance_deviation().
     */
    std::pair<double, double> compute_distance_deviation() const;

    /// The vertex compute_distance_deviation() last found the max at, and a dump of everything
    /// that could be stopping it from moving. Diagnostic only.
    mutable size_t m_worst_dist_vid = static_cast<size_t>(-1);
    void log_worst_dist_vertex() const;

    /**
     * @brief The band's outer surface, recomputed live rather than read from the cached class.
     *
     * A band cell meeting a cell that is neither band nor input complex. Must be live: the
     * operations that ask run between one labelling pass and the next. Returns true for a band
     * face on the domain boundary, whose vertices are pinned and must be measured, not hidden.
     * The 2D twin is edge_is_offset_surface_live().
     */
    bool face_is_offset_surface_live(const Tuple& f) const;
    /// The normal of live offset face f, unit, pointing out of the band; false when f has no band
    /// cell or no area.
    bool offset_face_normal_out_of_band(const Tuple& f, Vector3d& n) const;
    /// The fold predicate, the one test of what a fold is (2026-11-02). An edge of the offset
    /// surface with exactly two offset faces, their normals out of the band n0 and n1, is a fold
    /// when the normals are within `angle` (foldover_angle) of opposite -- the edge of a
    /// zero-volume sheet, Lemma 5 of the case table (2026-10-24) -- and at least one of the two
    /// faces is turned from the field: its angle to the field's normal, field_angle(0) or
    /// field_angle(1) (front_face_field_angle()), over `angle`, or not measurable (NaN), so that
    /// nothing unmeasured passes for no fold. Two opposite faces that both follow the field are no
    /// fold but a ridge edge: the front following a ridge of the level set sharper than `angle`,
    /// which is where it belongs. MEASURED (piece17 inward at 0.5 delta_1, 10%, 8 threads,
    /// 2026-11-01): 12 ridge edges at the exit, every face within 1.03 degrees of the field.
    /// field_angle is asked only of an opposite pair: it costs a nearest-primitive query.
    /// EXPERIMENTAL_exit_no_folds, the [exit folds] count and the debug frames' offset_foldover
    /// read this predicate, through count_folds(). Until 2026-11-02 the logs and this component's
    /// notes called every edge with two opposite offset faces a "real fold", ridge edges included,
    /// with the opposite test fixed at 30 degrees.
    enum class FoldTest { none, ridge_edge, fold };
    template <typename FieldAngle>
    static FoldTest fold_test(
        const Vector3d& n0,
        const Vector3d& n1,
        const FieldAngle& field_angle,
        const double angle)
    {
        if (!(n0.dot(n1) < -std::cos(angle * M_PI / 180.))) return FoldTest::none;
        const double a0 = field_angle(0), a1 = field_angle(1);
        return !(a0 <= angle) || !(a1 <= angle) ? FoldTest::fold : FoldTest::ridge_edge;
    }
    /// The edges of the offset surface with exactly two offset faces, sorted by fold_test(): the
    /// folds, and the ridge edges with the largest field angle among their faces. `fold_faces`,
    /// when given, receives the two faces of every fold as sorted vertex triples.
    struct FoldCount
    {
        size_t folds = 0, ridge_edges = 0;
        double ridge_max_angle = 0.;
    };
    FoldCount count_folds(std::vector<std::array<size_t, 3>>* fold_faces = nullptr) const;
    /// Whether edge (a, b) lies on the band's outer surface: some incident face does.
    bool edge_is_offset_surface_live(size_t a, size_t b) const;
    /// Every live offset-surface face as a sorted vertex triple.
    std::vector<std::array<size_t, 3>> offset_surface_faces() const;
    /// The live offset-surface faces incident to vid.
    std::vector<Tuple> offset_surface_faces_live_at(size_t vid) const;
    /// Whether ANY live offset-surface face is incident to vid. The same question
    /// offset_surface_faces_live_at() answers, without building the list: this one runs in the
    /// operation hooks, where the list would be allocated and thrown away.
    bool vertex_has_live_offset_face(size_t vid) const;
    /// Whether ANY tracked face (m_is_surface_fs: a region boundary or the offset surface) is
    /// incident to vid: what the base's m_is_on_surface says, exactly. The label clean-up and
    /// untrack_covered_boundaries() re-derive the flag from it for the corners whose faces they
    /// untrack, and check_offset_membership() compares the two.
    bool vertex_has_tracked_face(size_t vid) const;
    /// Every live offset face through vid, from vid's own tet list alone (see
    /// vertex_has_live_offset_face()): fn(sorted vertex triple, its band cell) for each, until fn
    /// returns true; returns whether one did. A band face on the domain boundary counts.
    template <typename F>
    bool for_each_live_offset_face_at(size_t vid, F&& fn) const;
    /**
     * @brief Re-derive m_is_on_offset for one vertex from the cell labels, exactly.
     *
     * THE definition of the flag, and the only thing that writes it after
     * label_offset_boundary(): a vertex is on the offset surface iff some incident face has the
     * band on one side and a non-complex cell on the other. Called from the three hooks where an
     * operation can change the answer -- see the note above m_collapse_edge_link.
     *
     * Reads labels, never the flag it is writing and never the cached face class, so a wrong
     * value cannot propagate and any vertex an operation touches is corrected whatever it carried
     * before.
     *
     * It deliberately does NOT touch m_vertex_attribute[vid].m_is_on_surface, which is the base's
     * union over every tracked surface (input, region, offset); clearing that from here would
     * unhold a vertex that is still on a region boundary. See the CLAUDE.md note.
     */
    void refresh_offset_membership(size_t vid);
    /// perform_sanity_checks: how many vertices carry m_is_on_offset without a live offset face,
    /// and how many are the other way round. Whole-mesh, O(V x ring); zero is the invariant.
    std::pair<size_t, size_t> offset_membership_mismatches() const;
    /// Log offset_membership_mismatches() and throw when it is not {0, 0}. perform_sanity_checks
    /// only.
    void check_offset_membership(const char* when) const;

    /**
     * @brief Faces that offset_surface_faces_live_at() asked for and the connectivity did not
     * have.
     *
     * It walks a vertex's one-ring of tets and then steps across each face to the tet on the
     * other side, so it reads two and three hops out from the seed. (vertex_has_live_offset_face()
     * walked the same way until 2026-09-30; it now pairs the faces within the vertex's own tets
     * and reads nothing the lock does not hold.) The collapse and swap passes
     * guarantee only `{v1, v2} u N(v1) u N(v2)` -- see "Ring lockers -- NOT balls" in TetMesh.h --
     * so at num_threads > 0 a neighbouring thread can be shrinking a vertex fan these walks are
     * reading, and the face lookup misses. A miss is taken as "not a live offset face", which is
     * what TetMesh.h's try_tuple_from_face doc calls the legitimate answer.
     *
     * Counted because a miss means the m_is_on_offset just written was derived from a stale read
     * and may be wrong. Zero is the expected value. Non-zero says the walks are racing the pass,
     * and the remedy is to widen the collapse pass's lock (collapse_all_edges_impl's
     * exact_ball_lock), which is shared code and not an offsets-side change.
     *
     * History: before 2026-09-18 neither walk checked for a miss. The asserting tuple_from_face
     * returns a default Tuple under NDEBUG, whose m_global_tid is size_t(-1), and
     * switch_tetrahedron() indexed m_tet_connectivity with it -- one element below the vector's
     * base. That was the SIGSEGV on the cube at target_distance_rel 1e-3.
     */
    mutable std::atomic<long long> m_offset_face_lookup_misses{0};
    /// face_is_offset_surface_live() calls handed an invalid Tuple (m_global_tid == size_t(-1)).
    /// Defence in depth behind the two walks above: with both of them checking their lookups this
    /// should stay 0, and a future caller that forgets gets `false` instead of a wild read.
    mutable std::atomic<long long> m_offset_face_invalid_tuple{0};
    /// Log the two counters above, run totals, and only when either is non-zero -- a clean run
    /// prints nothing. Not gated on perform_sanity_checks: these are free unless they fire.
    void report_offset_face_lookup_misses(const char* when) const;

    /**
     * @brief The field angle of front face (a, b, c): the angle, in degrees, between its
     * unit normal, oriented out of its band cell (front_face_band_cell(); away from the cell's
     * fourth corner), and the field's unit normal at its centroid, the gradient of the distance
     * d to the input complex (m_input_complex_envelope's nearest primitive). 0 where the face
     * faces along the field, 180 where it faces back toward the input. NaN where it cannot be
     * measured: no band cell, a degenerate face, no input envelope yet, or a zero gradient.
     * The face is turned from the field when the angle exceeds foldover_angle
     * (front_face_turned()); a fold needs such a face (fold_test()). Debug frames write both per
     * face on the _off file; the end of optimize_offset() counts the turned faces. The 2D code
     * still labels vertices (TopoOffsetTriMesh).
     */
    double front_face_field_angle(size_t a, size_t b, size_t c) const;
    /// Front face (a, b, c)'s area normal (b - a) x (c - a) in `n`, turned out of its band cell
    /// (away from front_face_band_cell()'s fourth corner). False, `n` unusable, where it cannot be
    /// measured: a degenerate face, or no band cell. front_face_field_angle()'s normal.
    bool front_face_out_normal(size_t a, size_t b, size_t c, Vector3d& n) const;
    /// front_face_out_normal() with the face's band cell given: `band_tid`, a band cell holding
    /// the face (no lookup, so it reads that cell alone).
    bool front_face_out_normal_in(size_t a, size_t b, size_t c, size_t band_tid, Vector3d& n) const;
    /// front_face_field_angle() with the face's band cell given (front_face_out_normal_in()).
    double front_face_field_angle_in(size_t a, size_t b, size_t c, size_t band_tid) const;
    /// The angle front_face_field_angle() reports, for face (a, b, c) with normal `n` out of the
    /// band: against grad d at the centroid; NaN without an input envelope or a gradient.
    double front_face_angle_to_field(size_t a, size_t b, size_t c, const Vector3d& n) const;
    /// The dihedral angle in degrees, in [0, 360), across an offset-surface edge between two faces
    /// with unit normals n1, n2 out of the band, measured on the band side: 180 flat, below 180
    /// where the front bends away from the band (convex seen from the offset side), toward 0 or
    /// toward 360 as the two faces fold flat onto each other one way or the other. `t` is the
    /// edge's unit direction as the first face runs it, its corners counterclockwise seen from the
    /// side n1 points to.
    static double band_side_dihedral(const Vector3d& n1, const Vector3d& n2, const Vector3d& t)
    {
        return 180. - std::atan2(n1.cross(n2).dot(t), n1.dot(n2)) * 180. / M_PI;
    }
    /// A front face turned from the field: front_face_field_angle() > foldover_angle; an
    /// unmeasurable face is not one. A property of one face, not a fold (fold_test(), which takes
    /// an unmeasurable face as turned).
    bool front_face_turned(size_t a, size_t b, size_t c) const
    {
        return front_face_field_angle(a, b, c) > m_offset_params.foldover_angle;
    }
    /// The offset surface's faces turned from the field: over offset_surface_faces(), the faces
    /// whose front_face_field_angle() exceeds foldover_angle, the unmeasurable ones (NaN, not
    /// counted as turned), and the worst angle with its face's centroid. The end-of-run
    /// [turned faces] warning and growth_mode "smart"'s test read it.
    struct TurnedFaceCensus
    {
        size_t n_turned = 0, n_faces = 0, n_unmeasured = 0;
        double worst = 0.;
        Vector3d worst_at = Vector3d::Zero();
    };
    TurnedFaceCensus turned_face_census() const;
    /// growth_mode "individual_op_reject": a collapse, a flip of the offset surface or a smoothing
    /// move that raises the number of offset faces turned from the field (front_face_turned()) among
    /// the faces it changes is refused. In the loops only: not in a TetWild pass (the
    /// optimize_construction pass, the final pass), nor before the march.
    bool turned_reject_active() const
    {
        return m_offset_params.growth_mode == "individual_op_reject" && !m_tetwild_pass &&
               !m_repulsion_potential;
    }
    /// The live offset faces through vid turned from the field (front_face_field_angle() >
    /// foldover_angle), as
    /// sorted vertex triples, added to `out`. Reads vid's own tet list and its cells only, as
    /// vertex_has_live_offset_face() does (for_each_live_offset_face_at()), so the operation hooks
    /// may ask it: the passes' locks always claim vid's list.
    void turned_front_faces_at(size_t vid, std::set<std::array<size_t, 3>>& out) const;
    /// Whether face (a, b, c) is turned from the field, its band cell looked for among `cells` (a band cell
    /// holding it); false when none is.
    bool face_turned_in(size_t a, size_t b, size_t c, const std::vector<size_t>& cells) const;
    /// growth_mode "individual_op_reject": the turned faces the collapse / offset-surface flip in
    /// flight saw before it (turned_front_faces_at(), face_turned_in()), per thread; -1 for no
    /// rule.
    mutable wmtk::threading::enumerable_thread_specific<int> m_collapse_turned_before{-1},
        m_swap_turned_before{-1};
    /// Operations refused for raising the turned faces (turned_reject_active()), per operation
    /// group; logged as [op reject].
    mutable std::atomic<int> m_turned_reject_collapse{0}, m_turned_reject_swap{0},
        m_turned_reject_smooth{0};

    /// {max_dist_err, avg_dist_err, max_phi_residual, avg_phi_residual, max_grad, avg_grad,
    /// max_grad_at_vertex, max_grad_in_face}. One entry for the whole run, as in 2D.
    std::vector<std::array<double, 8>> optimization_metrics;
    /// The turn the run is in, 1-based; 0 before the loop starts. Read only by
    /// write_optimization_debug_output(), to tag each frame with the turn it belongs to.
    int m_round = 0;
    /// The turns the last optimize_offset_loop() ran: 0 when the mesh passed the exit test at the
    /// loop's entry. Read by the report ("loop_turns"). Not m_iterations_used, which the loop sets
    /// too: the final pass's mesh_improvement() resets that one and counts its own iterations.
    int m_loop_turns = 0;
    /// Monotonic frame counter for the debug timeline.
    mutable size_t m_debug_seq = 0;
    /// DEBUG_output: the label of each debug frame, indexed by its sequence number, and, per
    /// companion suffix, the frame indices that actually produced one. Both exist only to write
    /// the ParaView collections -- see write_debug_pvd(). Same in 2D, where they are two plain
    /// members; one struct here because the frame writer takes them over while a frame's files
    /// are in flight (m_debug_frame_write).
    struct DebugTimeline
    {
        std::vector<std::string> labels;
        std::map<std::string, std::vector<size_t>> pvd_series;
    };
    DebugTimeline m_debug_timeline;
    /// DEBUG_output: the frame whose files a background thread is encoding and writing, if any
    /// (write_debug_frame()). Moved into it, m_debug_timeline belongs to that thread until
    /// wait_debug_frame_write() takes it back, so the two threads never share it; the frame's
    /// arrays are its own snapshot. A std::async future, so destroying it waits for the write: a
    /// run that throws still finishes the frame in flight.
    std::future<DebugTimeline> m_debug_frame_write;
    /// DEBUG_output: rewrite <out>{_main,_off,_surf,_edge,_front,_stencil}.pvd, a ParaView time
    /// series over the debug frames. Needed because ParaView only groups a file series when the
    /// index is immediately before the extension, which is false for every companion
    /// (<output>_NNNNN_off.vtu). Called after every frame, so a killed run still opens. Static:
    /// it runs on the frame writer's thread and reads only what it is given.
    static void write_debug_pvd(const std::string& out, const DebugTimeline& timeline);
    /// DEBUG_output: wait for the frame in flight, if any, and take m_debug_timeline back;
    /// rethrows what the writer threw. Called before the next frame is handed over, and once the
    /// run writes no more frames
    /// (topological_offset.cpp), so every frame is complete on disk before anything reads it.
    void wait_debug_frame_write();
    /// Pass index within the current turn, and the (turn, loop-or-final-pass tag) it belongs to --
    /// when those change the index restarts. All three exist only to name frames.
    mutable int m_debug_pass = 0;
    mutable int m_debug_last_round = -1;
    mutable char m_debug_last_tag = '?';
    mutable std::string m_debug_last_prefix = "?";
    /// The run's verdict: the front resolved (EnergyCriterion::converged(): every offset face's
    /// measure within the bar, nothing unmeasurable) AND the final quality under stop_energy.
    /// Read by the report and by throw_on_nonconvergence.
    bool m_converged = false;
    /// The finishing-pass half of the verdict: max AMIPS < stop_energy once the front is resolved,
    /// after the final pass when one ran. True when no pass was needed; false when the pass ended
    /// still over. m_quality_max_amips is the value it was judged on.
    bool m_quality_converged = true;
    double m_quality_max_amips = 0.;

    std::atomic<int> iter_cnt_split = 0, iter_cnt_collapse = 0, iter_cnt_swap = 0;
    std::atomic<int> iter_cnt_collapse_offset_removed{0};
    /// Operations refused because they would have left an offset-surface face over tolerance.
    std::atomic<int> iter_cnt_collapse_offset_reject{0};
    std::atomic<int> iter_cnt_swap_offset_reject{0};
    /// perform_sanity_checks: swaps whose cells the case search or the face gate scored before
    /// they existed (SwapRecord::scored_energy), compared in swap_after_cells() against the same
    /// cells read on the mesh, and those that read differently (a warning each, the first 8 per
    /// turn). Reported and reset once a turn as [swap scoring].
    std::atomic<long long> m_swap_scoring_checked{0};
    std::atomic<long long> m_swap_scoring_mismatch{0};

    /**
     * @brief [flip funnel]: of the flips of the offset surface, how many survive each stage.
     * Reset per turn and reported next to [swap reject].
     *
     * [swap reject] counts every refusal of every surface flip, most of which SHOULD be refused.
     * This follows only the flips of the offset surface -- both replaced faces offset surface --
     * through the base's case search and then swap_after_cells(), which captures the new cells'
     * sides and then applies the energy rule (see tet_energy()).
     *
     * Reading it. `offset-surface flips` is counted in swap_before_surface(), which is the app's
     * first sight of a candidate; anything the base turned down earlier (valence, bbox,
     * connectivity) never reaches it and is in [swap reject] instead. For a 4-4 or 5-6, what does
     * not reach swap_after_cells() is lost in the base's case search, which scores on the per-tet
     * energy (swap_edge_44_energy()): no retetrahedralization that makes the (c,d) diagonal was
     * found, or none scored strictly below the current cells (the `cases` split). A 3-2 reaches
     * swap_after_cells() unless a new cell inverts: swap_quality_allowed() admits every swap.
     * after_cells - energy is swap_after_cells() refusing on the side/label capture, energy -
     * committed the energy rule refusing. What the envelope check then refuses is past this hook
     * and shows as after_envelope in [swap reject].
     *
     * The funnel counts real attempts only. In a screened pass (a parallel pass, see
     * ExecutePass::screen_before_commit) every candidate is first dry-run, and that dry run
     * counts nothing here; [swap reject] does count the refusals of the dry runs, so there
     * offered - cases is what flip_wrong_case threw away in the real attempts.
     */
    mutable std::atomic<long long> funnel_offered{0};
    /// offered, split by swap kind: [0] = 3-2, [1] = 4-4, [2] = 5-6.
    mutable std::array<std::atomic<long long>, 3> funnel_kind{};
    /// of the 4-4 and 5-6 ones, those for which at least one case survived accept_case and was
    /// scored. offered(4-4 + 5-6) - this is exactly what flip_wrong_case threw away.
    mutable std::atomic<long long> funnel_cases{0};
    /// The scored CASES of those flips, by what the case search's energy (the per-tet energy)
    /// said about them against the current cells (SwapSurfaceSides::case0_energy). An inverted
    /// case is one whose retetrahedralization inverts a cell -- swap_edge_*_energy returns
    /// double::max() for that -- which is a geometric refusal, not a quality one. Only a better
    /// case passes the base's `energy < min_energy` test, so case_better is what can still become
    /// a swap.
    mutable std::atomic<long long> funnel_case_inverted{0};
    mutable std::atomic<long long> funnel_case_not_better{0};
    mutable std::atomic<long long> funnel_case_better{0};
    mutable std::atomic<long long> funnel_after_cells{0};
    mutable std::atomic<long long> funnel_energy{0};
    mutable std::atomic<long long> funnel_committed{0};
    /// Flips of the input complex that swap_after_cells() let through (a later refusal by the
    /// engine's envelope check can still roll one back).
    mutable std::atomic<long long> m_complex_flips{0};
    std::string flip_funnel_report() const;
    void flip_funnel_reset();
    /// Splits of an offset-surface edge: offered, accepted. Real attempts only: a screened pass's
    /// dry runs are not counted.
    std::atomic<int> iter_cnt_split_offset_before{0};
    std::atomic<int> iter_cnt_split_offset{0};
    /// Longest-edge order in the optimization split (see split_edge_before()), counted per turn:
    /// splits that waited for a strictly longer edge of an incident tet that was over the split
    /// gate, and committed splits whose edge was not the longest edge of every incident tet.
    std::atomic<long> m_split_order_waits{0};
    mutable std::atomic<long> m_split_off_longest{0};
    /// Whether the split running on this thread is off the longest edge of an incident tet. Set
    /// by split_edge_before(), counted by op_event() when that split commits.
    static bool& split_off_longest()
    {
        static thread_local bool off = false;
        return off;
    }
    void op_event(OpKind k, OpEvent e) const override;
    /// The shared split pass's gate: TetOptimizerMesh::split_all_edges's is_weight_up_to_date
    /// without its staleness test.
    bool split_edge_is_due(const Tuple& e) const;

    /// What the shared split has to carry across for the offset: the region tag of each parent
    /// tet, keyed by the edge opposite the split one, and which surfaces the edge was on.
    struct OptSplitCache
    {
        bool is_edge_on_region = false;
        bool is_edge_on_offset = false;
        std::map<simplex::Edge, TetAttributes> tets;
        /// Diagnostic: the parents' worst AMIPS before the split, so split_after_vertex() can
        /// say whether a needle child came from a healthy parent or an already unscoreable one.
        double parent_q_max = -1.;
        /// Same question in the scale-invariant measure, which keeps resolving after AMIPS has
        /// saturated at MAX_ENERGY. Min over the parents: the flattest thing the split inherited.
        double parent_flatness = 1.;
    };
    wmtk::threading::enumerable_thread_specific<OptSplitCache> m_opt_split_cache;

    bool marching_split_edge_before(const Tuple& t);
    bool marching_split_edge_after(const Tuple& t);
    /**
     * @brief Construction placement in the marching: sphere tracing along the edge from p_in (the
     * endpoint in the input complex, label != 0) towards p_out (the background endpoint) for the
     * point where d(x) = D, D = m_construction_distance and d(x) the distance to the input
     * complex, input_complex_distance(). From t = 0 the trace evaluates d at the current
     * point and steps forward by D - d, the largest step that cannot cross the level set (d is
     * 1-Lipschitz); it stops when |d - D| <= sphere_trace_target_rel_tol x D and returns true
     * with p_new there, and in `fraction` the point's parameter t / L along the edge from p_in
     * (the exact point the march falls back on, place_split_vertex_at()). It returns
     * false, p_new and `fraction` untouched, as soon as the current point reaches or passes p_out
     * (t >= L: the level set is not on the edge) or would move behind p_in (d(p_in) already beyond
     * the target); the caller then places the plain midpoint. Every step taken is longer than the
     * tolerance, so
     * the trace ends within L / (tol x D) steps; `steps` returns how many it took.
     * No snapping away from the endpoints: a point found arbitrarily close to p_out is used as is.
     */
    bool edge_split_sphere_trace(
        size_t k,
        const Vector3d& p_in,
        const Vector3d& p_out,
        Vector3d& p_new,
        size_t& steps,
        Rational& fraction) const;
    /// THE SPHERE TRACE itself, for the march (edge_split_sphere_trace(), entry k's distance and
    /// traced distance) and label growth's splits (growth_splits(), the band's distance and the
    /// piece's target): the same rule, steps, stop and `fraction` as described above, on `dist`
    /// to D.
    bool sphere_trace_on_edge(
        const std::function<double(const Vector3d&)>& dist,
        double D,
        const Vector3d& p_in,
        const Vector3d& p_out,
        Vector3d& p_new,
        size_t& steps,
        Rational& fraction) const;
    /// The trace's tolerance at D: sphere_trace_target_rel_tol x D.
    double sphere_trace_tol(const double D) const
    {
        return std::clamp(m_offset_params.sphere_trace_target_rel_tol, 0., 1.) * D;
    }
    /// marching_tets() tallies for the construction log: edges placed on the level set / at the
    /// midpoint because the trace left the edge, and the trace steps (total, max). Reset at the
    /// start of marching_tets().
    size_t m_marching_root_splits = 0, m_marching_midpoint_splits = 0;
    size_t m_marching_trace_steps = 0, m_marching_trace_steps_max = 0;
    /// The distance the marching's sphere trace aims for, per entry of Parameters::offsets: its
    /// target_distance, or half its maximum marchable distance under construction_mode
    /// "max_marchable_fallback" (see the marching). m_construction_traced[k] false: the entry's
    /// marched edges are split at their midpoints instead. m_construction_distance is the
    /// smallest, what the run-level readers take (optimize_construction_pass(), growth_mode).
    std::vector<double> m_construction_distances;
    std::vector<bool> m_construction_traced;
    double m_construction_distance = 0.;
    /// growth_mode "linear" / "smart": d_0, the distance the march traced the front to when that
    /// is below target_distance (m_construction_distance, half the maximum marchable distance).
    /// Set by marching_tets() with growth on and optimize_offset true; 0 otherwise, and
    /// optimize_offset() then runs the loop once, at target_distance.
    double m_growth_start = 0.;

    /**
     * @brief Reject any collapse that violates the substructure link condition, remember the
     * survivor's sizing for sizing_collapse_min = true, and cache the energy rule's before-half.
     *
     * The base applies the link condition only when both endpoints already sit on a tracked
     * surface or the bbox; the offset region is a thin shell, so a collapse with one endpoint in
     * the interior can still pinch its two sides together. The offset asks unconditionally.
     */
    bool collapse_edge_before(const Tuple& t) override;
    /// The coarsening bar, the sizing restore and the rest re-stamp, after the base accepted.
    bool collapse_edge_after(const Tuple& t) override;
    bool collapse_before_vertex(size_t v1, size_t v2, double edge_length) override;
    /// The collapse's energy rule (see tet_energy() and the definition), and in coarsening the
    /// absolute offset bar.
    bool collapse_after_connectivity(
        size_t v1,
        size_t v2,
        const std::vector<std::array<size_t, 2>>& boundary_edges) override;
    bool collapse_is_order_2_edge(const std::array<size_t, 2>& e) override
    {
        return is_order_2_edge(e);
    }
    void collapse_after_vertex(size_t v1, size_t v2) override;

    /**
     * @brief Which tag the tets a swap creates should carry, and the topology half of the
     * surface-flip refusal (class match, same boundary). The geometric half is the shared swap's
     * containment check. Both also take the energy rule's before-half (m_swap_energy_before) and
     * fill the record candidate cells take their labels from (SwapRecord). See Optimize3d.cpp.
     */
    bool swap_before_interior(const std::vector<size_t>& tids) override;
    bool swap_before_surface(
        const std::vector<size_t>& tids,
        size_t a,
        size_t b,
        size_t c,
        size_t d) override;
    bool swap_after_cells(const std::vector<size_t>& tids, bool is_surface_flip) override;

    /**
     * @brief Split policy that is the offset's own: which region tag the two child tets inherit,
     * and which of the two tracked surfaces the new vertex joined. See EdgeSplittingTet.cpp.
     */
    bool split_before_cells(const Tuple& edge, const std::vector<Tuple>& parents) override;
    bool split_after_cells(size_t v1, size_t v2, size_t v_new, const std::vector<Tuple>& children)
        override;
    bool split_adjust_position(size_t v_new, const std::vector<Tuple>& children) override;
    void split_after_vertex(size_t v_new, bool is_edge_open_boundary) override;

    /// The offset's surface can end on a non-manifold or boundary edge of the input complex,
    /// which the base must not flip or split across.
    bool is_open_boundary_edge(const Tuple& e) override { return is_order_2_edge(e); }

    bool smooth_before(const Tuple& t) override;
    bool smooth_after(const Tuple& t) override;

    /**
     * @brief Identification only -- no operation refuses the domain wall through these.
     *
     * The wall is no tracked face (face_is_tag_boundary()): the box rule holds it, as in tetwild
     * and simwild -- a vertex on it is not smoothed (smooth_before()), collapses only along its
     * planes, and a split of an edge on it stays on the planes both ends share.
     */
    bool vertex_is_on_domain_boundary(const size_t vid) const
    {
        return !m_vertex_attribute[vid].on_bbox_faces.empty();
    }

    /**
     * @brief Classify every region boundary and flag the domain wall -- once, from the input mesh,
     * before offset construction runs. A region boundary is a face whose two incident tets carry
     * different tag sets, a sheet-group face, or a face with a face tag; each becomes a tracked
     * face (m_is_surface_fs). Which of them an envelope holds is face_is_held()'s, and the envelope
     * is build_envelopes()'s. The wall's faces, in the box's planes, get m_is_bbox_fs and their
     * vertices on_bbox_faces, the box rule's flags; they are not tracked.
     */
    void init_surfaces_and_boundaries();
    /// The tracking rule, asked of the mesh as it stands: a face whose two tets carry different
    /// tag sets, a face on the sheet group (on_sheet), or a face with a face tag (an input-set bit
    /// of the face tags'). A wall face (no opposite tet) bounds no second region, so only a face
    /// tag or the sheet tracks it -- a filtered mesh's boundary, which the driver refuses
    /// (require_box_boundary()). Until 2026-11-05 every wall face was tracked, and face_is_held()
    /// exempted it from the envelopes. init_surfaces_and_boundaries() tracks the faces it holds
    /// of at load; untrack_covered_boundaries() asks it again after the band's retagging.
    bool face_is_tag_boundary(const Tuple& f) const;

    /// Whether edge `loc` lies on a region boundary / on the offset surface, by the cached face
    /// classes.
    bool is_edge_on_region(const Tuple& loc);
    bool is_edge_on_offset(const Tuple& loc);

    /// Set VertexExtra::m_is_on_input from the construction labels, once label_input_complex()
    /// has evaluated the selection. The 2D twin has the same name.
    void mark_input_complex_vertices();

    /**
     * @brief Warn if the offset band has grown into the domain boundary.
     *
     * When target_distance exceeds the clearance between the input complex and the bounding box,
     * construction runs out of room and the band's outer surface becomes the box itself; those
     * vertices are pinned and the target distance is unreachable there.
     */
    void warn_if_offset_reaches_domain_boundary() const;

    /**
     * @brief What smoothing did with each class of vertex, per pass. Same fields as 2D.
     */
    struct SmoothTrace
    {
        std::atomic<int> attempted{0}; ///< smooth_before() entered
        std::atomic<int> before_bbox{0}; ///< base smooth_before said no: on the bounding box
        std::atomic<int> before_unrounded{0}; ///< base smooth_before said no: could not round
        std::atomic<int> offset_attempted{0}; ///< reached the smoother with the offset term
        std::atomic<int> offset_accepted{0}; ///< ... and the smoother kept the new position
        std::atomic<int> interior_attempted{0}; ///< reached it without one
        std::atomic<int> region_attempted{0}; ///< ... of which sat on another region's boundary

        void reset()
        {
            for (std::atomic<int>* c :
                 {&attempted,
                  &before_bbox,
                  &before_unrounded,
                  &offset_attempted,
                  &offset_accepted,
                  &interior_attempted,
                  &region_attempted}) {
                c->store(0);
            }
        }
    };
    SmoothTrace m_smooth_trace;

    /// How the solves this class makes itself ended, per smoothing pass, beside the base's
    /// m_newton (the background, through TetOptimizerMesh::smooth_after()). Front: every front
    /// placement -- the 1-D solve along the field normal and the 3-D
    /// solve it falls back to. Logged and reset by log_smoothing_pass_accounting().
    optimization::NewtonCounters m_newton_front;
    /**
     * @brief DEBUG_output only: every front solve since the last debug frame, so the frames
     * show per vertex what m_newton_front counts per pass (frame fields front_newton_iters and
     * front_newton_status, see write_vtu()).
     *
     * Appended by smooth_vertex_under_energy() at a front vertex, emptied by write_debug_frame()
     * once the frame is written. The engine writes a frame after every pass and smooths a vertex at
     * most once per pass, so a smoothing pass's frame shows each front vertex's solve of that pass
     * and an operation pass's frame shows none. Not in m_vertex_extra: a refused move rolls the
     * vertex attributes back (TetMesh::smooth_vertex()), and the refused solves are the ones to
     * see. Added 2026-10-01 for Thingi10K 100026 at target_distance_rel 5e-3, where front solves
     * end at the 10-iteration cap ever more often inside the model's two slots and the per-pass
     * counts cannot say where.
     */
    struct FrontSolveRecord
    {
        size_t vid;
        int iterations;
        int status; ///< polysolve's stop status + 1: NewtonCounters::status_name()'s numbering
    };
    std::vector<FrontSolveRecord> m_front_solve_log;
    std::mutex m_front_solve_log_mutex;
    /**
     * @brief The Newton stopping rule every smoother of this component runs with, set on the
     * thread's shared solver (the engine's m_solver slot) by smoothing_solver() at the start of
     * every visit -- front and interior alike, so the settings do not depend on
     * which path first ran on a thread.
     *
     * Relative gradient tolerance 1e-6, beside the engine's absolute 1e-10 (which stays). The
     * front objective is in tolerance units, 1e4 times the old front objective, and its
     * gradient's round-off floor sits at 1e-11..1e-9: measured 2026-09-28 on the cube (target
     * 1e-2, tolerance 1e-4), 65% of front solves ran to the 10-iteration cap converged to
     * machine precision (|grad|/|grad_0| at 1e-14..1e-11), unable to meet the absolute 1e-10.
     * With the relative rule: mean 2.8 iterations (exact Hessian) instead of 9.7, 98% stopped on
     * it. Interior solves, which met the absolute rule in 3.8 iterations, stop a little earlier.
     */
    static constexpr double kSmoothRelGradNormTol = 1e-6;
    /// The thread's shared solver, created with the engine's parameters if needed, with
    /// kSmoothRelGradNormTol applied. Every smoothing path of this component takes it from here.
    polysolve::nonlinear::Solver& smoothing_solver();
    /// The front veto (smooth_vertex_under_energy() at a front vertex): moves whose Newton solve
    /// succeeded and reached the veto, and how many it refused for raising the ring's sum of
    /// tet_energy(). Reported and reset per pass beside the Newton counters. Kept apart from
    /// m_smooth_rejects.quality, which the non-front veto also counts.
    std::atomic<size_t> m_front_veto_asked{0}, m_front_veto_fired{0};
    /// EXPERIMENTAL_damping, per pass: smoothing moves accepted, and how many of them ended on the
    /// bound (count_damped_move()). Reported and reset beside the Newton counters.
    std::atomic<size_t> m_damping_moves{0}, m_damping_bounded{0};
    /// The repulsion passes and rounds (repulsion_smoothing()), set only while they run: the
    /// Euclidean field at level 2 x target_distance. Null otherwise, so every other path is
    /// untouched.
    std::shared_ptr<const OffsetPotential3D> m_repulsion_potential;
    /// Per repulsion pass or round, as m_newton_front and the front veto counters are per loop
    /// pass.
    optimization::NewtonCounters m_newton_repulsion;
    std::atomic<size_t> m_repulsion_veto_asked{0}, m_repulsion_veto_fired{0};
    /// The edges marching_tets() splits: exactly one end in the input complex (label != 0), and
    /// leading to its entry's side (on_offset_side()).
    bool is_marched_edge(const size_t a, const size_t b) const
    {
        const bool a_in = m_vertex_extra[a].label != 0, b_in = m_vertex_extra[b].label != 0;
        if (a_in == b_in) return false;
        return a_in ? on_offset_side(a, b) : on_offset_side(b, a);
    }
    /// While the repulsion runs: an outer end of a marched edge -- off the complex, with a
    /// neighbour on it -- that no envelope holds. Asked of the mesh every time, so it follows the
    /// repulsion rounds' operations.
    bool is_repulsion_vertex(const size_t vid) const
    {
        if (!m_repulsion_potential || m_vertex_extra[vid].label != 0 || vertex_is_held(vid)) {
            return false;
        }
        for (const size_t u : get_one_ring_vids_for_vertex(vid)) {
            if (is_marched_edge(u, vid)) return true;
        }
        return false;
    }
    /// O(v) = (max(0, 2 delta - d(v)) / front_conv)^2: the Euclidean residual against level
    /// 2 delta is (d - 2 delta) / (2 delta), so the weight (2 delta / front_conv)^2 =
    /// 4 offset_term_weight() puts it in units of the tolerance, as the front's terms are. One
    /// object for the whole repulsion (value() changes nothing in it, so threads share it); set
    /// with m_repulsion_potential.
    std::shared_ptr<OffsetEnergy3D> m_repulsion_term;
    double repulsion_term_at(const size_t vid) const
    {
        Eigen::VectorXd x = m_vertex_attribute[vid].m_posf;
        return m_repulsion_term->value(x);
    }
    /// THE REPULSION PART OF THE PER-TET ENERGY, before the march (tet_energy(), candidate_energy()):
    /// a cell carries O(v) of each of its corners v that is an outer end within it -- off the
    /// complex, held by no envelope, in a cell that has a complex vertex, i.e. joined to the
    /// complex by a marched edge of this cell. These cells are the band the march will make, so
    /// this is the counterpart of a band cell carrying its front face's term. Reads the cell's
    /// own four vertices only. 0 while the repulsion does not run.
    double repulsion_cell_term(const std::array<size_t, 4>& vids) const
    {
        if (!m_repulsion_potential) return 0.;
        bool has_complex = false;
        for (const size_t v : vids) has_complex = has_complex || m_vertex_extra[v].label != 0;
        if (!has_complex) return 0.;
        double e = 0.;
        for (const size_t v : vids) {
            if (m_vertex_extra[v].label == 0 && !vertex_is_held(v)) {
                e += repulsion_term_at(v);
            }
        }
        return e;
    }
    /// How many cells of vid's ring carry its term (repulsion_cell_term()): the smoother's
    /// objective is the ring's sum of the per-tet energy, so it charges O(v) that many times.
    size_t repulsion_cells_at(const size_t vid) const
    {
        size_t n = 0;
        for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
            for (const size_t u : oriented_tet_vids(tid)) {
                if (m_vertex_extra[u].label != 0) {
                    ++n;
                    break;
                }
            }
        }
        return n;
    }
    /// O(v) for vid's smoothing objective, charged once per carrying cell.
    std::shared_ptr<OffsetEnergy3D> repulsion_energy(const size_t vid) const
    {
        return std::make_shared<OffsetEnergy3D>(
            m_repulsion_potential,
            double(repulsion_cells_at(vid)) * 4. * offset_term_weight(),
            true,
            true,
            /*one_sided=*/true);
    }
    /// repulsion_rounds: whether the complex is still simplicially embedded around the cells
    /// `tids` an operation just made -- no cell off the complex has complex vertices spanning a
    /// simplex off the complex (tet_is_simp_emb()'s test, decided from the cells' labels, which
    /// the operations carry, instead of the edge and face labels, which they do not). A collapse
    /// or a swap that breaks it is refused. Defined in TopoOffsetTetMesh.cpp.
    bool repulsion_embedding_kept(const std::vector<size_t>& tids) const;
    /// Whether the simplex on the vertices `c` (2 or 3 of them) is in the input complex, from the
    /// cells: for Out in a cell of the complex (label), for In on the body's boundary (between a
    /// body cell and another, or on a domain-boundary face of a body cell; the body by its tags).
    /// A single tet tag offset inward or outward only, which repulsion_smoothing() checks.
    bool simplex_in_input_complex(const std::vector<size_t>& c) const;
    std::atomic<size_t> m_repulsion_embed_refused{0};
    /// Diagnostic (2026-09-28, Uday): where the front solves stop. Per pass, histograms of the
    /// final gradient norm of each front solve (log10 bins, -14..+7) and of its ratio to the
    /// solve's first gradient norm (log10 bins, -14..+1), read from polysolve's Criteria after
    /// the solve. Asked because 96% of front solves hit the 10-iteration cap under the
    /// tolerance-unit objective while the interior solves stop on the same absolute tolerance.
    static constexpr int kGradBins = 22;
    std::array<std::atomic<size_t>, kGradBins> m_front_grad_abs{}, m_front_grad_rel{};
    void log_smoothing_pass_accounting() override;
    /**
     * @brief The engine's end-of-pass hook (TetOptimizerMesh::smooth_all_vertices() calls it after
     * EVERY smoothing pass, in every path: a group's passes and pre_smooth): use_rest_pose
     * restamps the plastic rests here -- between passes and after the last, never before the
     * first. With the operations stamping the cells they make or change, every rule reads rests
     * that are up to date. A no-op while the plastic medium is off (the final pass, coarsening,
     * the repulsion passes).
     *
     * Inside a turn's operation group it also logs the pass's [energy step] line
     * (log_energy_step()), before the restamp, and a "stamp" line after it when the plastic
     * medium is on: a restamp changes the plastic cells' energy without moving anything.
     */
    void smoothing_pass_done() override
    {
        if (m_energy_step_turn > 0) {
            log_energy_step(m_energy_step_first ? m_energy_step_group : "smooth");
            m_energy_step_first = false;
        }
        stamp_plastic_rests();
        if (m_energy_step_turn > 0 && m_plastic_active) log_energy_step("stamp");
    }
    /**
     * @brief Log-only: "[energy step] turn N <step>: E | AMIPS term | band term", E = the sum of
     * tet_energy() over the live cells (global_energy()), split into its AMIPS part and the band
     * cells' band_cell_term(). What ~/Developer/wmtk_outputs/plot_energy.py plots per pass.
     *
     * Steps: "start" (a group's E before its operation pass: a baseline, not a step), then one per
     * smoothing pass. There is no engine hook after an operation pass, so the group's FIRST
     * smoothing line carries the group's name ("split", "collapse", "swap") and its change from
     * "start" is the operation pass and that smoothing pass together; every later one is "smooth".
     */
    void log_energy_step(const char* step) const;
    /// log_energy_step()'s two sums over the live cells: {the AMIPS term, the band term}; E is
    /// their sum. Each cell is evaluated on the mesh's threads (diagnostic_parallel_for()), the
    /// sums are taken in get_tets() order on the calling thread: the same additions in the same
    /// order whatever the thread count.
    std::pair<double, double> energy_parts() const;
    /// Run fn(begin, end) over [0, n) in chunks of `chunk` items handed out on demand
    /// (wmtk::threading::dynamic_parallel_for) on the mesh's NUM_THREADS threads; a serial run
    /// (NUM_THREADS <= 1) runs fn(0, n) on the calling thread. For the read-only diagnostics
    /// (energy_parts(), gather_vtu_frame()), called between passes: every item must read the mesh
    /// only and write its own slots, so what they compute does not depend on the thread count.
    template <typename F>
    void diagnostic_parallel_for(const size_t n, const size_t chunk, F&& fn) const
    {
        wmtk::threading::dynamic_parallel_for(n, std::max(1, NUM_THREADS), chunk, fn);
    }
    /// diagnostic_parallel_for()'s chunk for per-cell, per-vertex and per-face items, whose cost
    /// varies a lot (a band cell's exact integral against an AMIPS term alone).
    static constexpr size_t kDiagnosticChunk = 64;
    /// The turn (1-based) whose operation group is running, 0 outside one: smoothing_pass_done()
    /// logs only inside a group, so pre_smooth, the final pass and coarsening log nothing.
    int m_energy_step_turn = 0;
    /// The running group's name, and whether its first smoothing pass is still to come.
    const char* m_energy_step_group = "";
    bool m_energy_step_first = false;

    /// DEBUG_crossings (log-only). The ring measure of every front vertex as the last pass left
    /// it (NaN where a vertex has none), the positions it was taken at, and whether it is current
    /// (consolidation renumbers vertices, so the loop clears it). A pass's line counts the front
    /// vertices whose ring measure went from <= 1 to > 1 (up), back (down), new vertices already
    /// over (a split's, or an old id at a new position after a storage retry), and vertices over
    /// the bar that the pass removed.
    std::vector<double> m_cross_ring;
    std::vector<Vector3d> m_cross_pos;
    bool m_cross_valid = false;
    /// Per smoothing pass: accepted front moves that took the moved vertex itself (own), or one of
    /// its front neighbours (neighbour), from a ring measure <= 1 to > 1.
    std::atomic<size_t> m_cross_own{0}, m_cross_neighbour{0};
    /// The exit test's ring measure of every vertex (energy_criterion()), face for face.
    std::vector<double> front_ring_measures() const;
    /// One vertex's ring measure, from its own live offset faces (NaN if it has none).
    double ring_measure_at(size_t vid) const;
    /// Take the snapshot; with `compare`, log the crossings against the previous one first.
    /// `match_positions`: an id counts as the same vertex only at the same position (operation
    /// passes, which move no vertex; a storage retry inside one renumbers).
    void crossing_snapshot(const std::string& pass, bool compare, bool match_positions);
    /// The engine calls this at the start of local_operations() and after each operation pass
    /// that ran; DEBUG_crossings hooks the operation passes here. Log-only.
    void update_attributes() override;

    /**
     * @brief Why smoothing does not repair a sliver in its one-ring. Same counters as 2D:
     * offered / reached / fixed / stationary. See TopoOffsetTriMesh::m_needle_pre.
     */
    mutable wmtk::threading::enumerable_thread_specific<std::pair<double, Vector3d>> m_needle_pre;
    mutable std::atomic<size_t> m_needle_smooth_offered{0};
    mutable std::atomic<size_t> m_needle_smooth_reached{0};
    mutable std::atomic<size_t> m_needle_smooth_fixed{0};
    mutable std::atomic<size_t> m_needle_smooth_stationary{0};
    mutable std::atomic<size_t> m_needle_smooth_reports{0};

    /// Max AMIPS (the cube root of the stored cell quality) over the tets incident to `vid`.
    /// -1 if it has none.
    double ring_max_quality(size_t vid) const;
    /// AMIPS of one tet, the cube root of cell_quality(); the number every log line reports.
    double tet_amips(const size_t tid) const { return std::cbrt(cell_quality(tid)); }

    /**
     * @brief Scale-invariant flatness: 6 * volume / longest_edge^3.
     *
     * ~0.118 for a regular tet, -> 0 as the four vertices become coplanar, and independent of
     * size. AMIPS saturates at the MAX_ENERGY sentinel while this keeps resolving. The 2D twin
     * is face_flatness().
     */
    double tet_flatness(size_t tid) const;

    /// The full post-mortem on why nothing removes the flat cells; see the 2D twin.
    void needle_forensics() const;

    /// Genesis: flatness transitions recorded at the operation hooks. {op, parent, child}.
    void record_flatness(const char* op, double parent_flat, size_t child_tid) const;
    mutable std::atomic<size_t> m_flat_created_split{0};
    mutable std::atomic<size_t> m_flat_created_collapse{0};
    mutable std::atomic<size_t> m_flat_worsened_split{0};
    mutable std::atomic<size_t> m_flat_genesis_reports{0};
    static constexpr double kFlatThreshold = 1e-3;
    /// The flattest tet in the collapse's ring before it ran, for record_flatness().
    mutable wmtk::threading::enumerable_thread_specific<double> m_collapse_parent_flatness;
    /// The collapse survivor's sizing scalar when sizing_collapse_min is true (the smaller of the
    /// two), recorded in collapse_edge_before() and written in collapse_edge_after(); see that key.
    mutable wmtk::threading::enumerable_thread_specific<double> m_collapse_survivor_sizing;
    /// The collapse energy rule's before half (collapse_before_vertex()), compared by
    /// collapse_after_connectivity(). The cells a collapse changes are v1's ring (removed, or
    /// given v2 in place of v1): `before` is tet_energy_sum() over it. v2's other cells keep their
    /// slots, corners and labels and so their energy, and are left out of both sums (`v2_only`,
    /// their sorted tids), so the two sums differ by the changed cells alone, with no summation
    /// noise.
    struct CollapseVolume
    {
        double before = 0.;
        std::vector<size_t> v2_only;
        /// use_rest_pose: plastic_tie() of the collapse -- the rule's two sums are equal in exact
        /// arithmetic, so the energy does not gate it.
        bool tie = false;
        /// band_term_cancels() for v1's ring: both sums leave the band term out.
        bool band_cancels = false;
        /// EXPERIMENTAL_band_volume_rule "surface": the offset faces through v1 or v2 before
        /// (surface_face_term()), against the survivor's after.
        double surface_before = 0.;
        /// "exact_swept": v1's boundary faces of each B_r (band_swept_faces()), the two
        /// positions, and the pieces of v1's band cells (band_cell_pieces()), taken on the mesh
        /// before; the change is integrated in collapse_after_connectivity(),
        /// for the collapses that pass the engine's tests -- MEASURED (on main, mac-mini, the
        /// screw piece 15, turn 1, 2026-10-22): integrated here, before the inversion test that
        /// refuses most attempts, the collapse pass took 35.0 s against "exact"'s 3.6 s.
        std::vector<SweptFacesOfPiece> swept_faces;
        Vector3d swept_x1 = Vector3d::Zero(), swept_x2 = Vector3d::Zero();
        std::vector<std::pair<size_t, int>> swept_pieces;
    };
    mutable wmtk::threading::enumerable_thread_specific<CollapseVolume> m_collapse_volume;
    /**
     * @brief The link of the collapsed edge, captured in collapse_before_vertex().
     *
     * Which vertices a collapse can move off the offset surface, exactly: the faces that DIE are
     * the ones carrying both endpoints, (v1, v2, w) for w in the link, so only v2 and those w can
     * lose their last surface face. A face (v1, a, b) with neither corner on the edge does not
     * die -- it is relabelled onto v2 -- so a and b keep it and are unaffected. Nothing but v2
     * can gain, since faces only ever move from v1 to v2.
     *
     * Captured before the collapse because the edge is gone by collapse_after_vertex(), which is
     * where the refresh runs.
     */
    mutable wmtk::threading::enumerable_thread_specific<std::vector<size_t>> m_collapse_edge_link;
    void log_smooth_trace() const;

    /// Which held faces are outside m_envelope, and by how much. Diagnostic only.
    void audit_surface_containment(const std::string& when) const;

    ////// wmtk::TetOptimizerMesh hooks

    /// Is this vertex on a region boundary -- a tag boundary, or the domain wall. Derived, not
    /// stored, exactly as in 2D.
    bool vertex_is_on_region(const size_t vid) const
    {
        return m_vertex_extra[vid].m_is_on_region || !m_vertex_attribute[vid].on_bbox_faces.empty();
    }

    /**
     * @brief The containment of a tracked face an operation has just made (the base asks only
     * after the fact). The offset surface: nothing in the loop, m_offset_envelope in a TetWild
     * pass. A held face (face_is_held()): the base's rule, the envelopes of its labels. Any other
     * tracked face: nothing.
     */
    std::shared_ptr<Envelope> surface_envelope_for_face(
        const std::array<size_t, 3>& vids,
        const FaceAttributes& attr) const override
    {
        const auto found = try_tuple_from_face(vids);
        if (!found) return m_envelope; // not reached: every caller asks about an existing face
        const Tuple& f = std::get<0>(*found);
        if (f.switch_tetrahedron(*this) && face_is_offset_surface_live(f)) {
            return m_tetwild_pass ? m_offset_envelope : nullptr;
        }
        return face_is_held(f) ? TetOptimizerMesh::surface_envelope_for_face(vids, attr) : nullptr;
    }

    /// The collapsing edge's own test (TetOptimizerMesh::collapsing_edge_envelope()) where both
    /// ends are on the held surfaces: the union of the held faces, m_envelope, so a vertex cannot
    /// cross a solid of the input onto another of its surfaces. Not where an end is on the front,
    /// which moves by design and lies outside m_envelope; an edge from the input complex to the
    /// front is refused anyway (CollapseReject::app_both_surfaces).
    std::shared_ptr<Envelope> collapsing_edge_envelope(size_t v1, size_t v2) const override
    {
        if (m_vertex_extra[v1].m_is_on_offset || m_vertex_extra[v2].m_is_on_offset) return nullptr;
        return vertex_is_held(v1) && vertex_is_held(v2) ? m_envelope : nullptr;
    }

    /// Surface edges may be flipped, as a topology-preserving diagonal flip. Both tracked
    /// surfaces need it: the offset surface is re-triangulated constantly.
    bool allow_surface_swap() const override { return true; }

    /**
     * @brief In the loop (m_op_rules Loop) admits every swap; under TetWild's rules, the base's.
     * The loop's case: switches off the engine's own AMIPS^3 swap rule (`after` is the
     * largest AMIPS^3 over the new cells, `before` that of the old cells), so the energy decides
     * in its place -- on the sum of tet_energy() over the cells the swap changes, in the 4-4 / 5-6
     * case search (swap_edge_44_energy(), swap_edge_56_energy()), the face swap's gate
     * (swap_face_before()) and swap_after_cells(). The AMIPS^3 bound cannot refuse early: the
     * energy is a sum, and a new cell's AMIPS term can rise while the sum falls.
     */
    bool swap_quality_allowed(double after, double before, bool is_surface_flip) const override
    {
        // TetWild's rules (m_op_rules): the base's, after < before.
        return !tetwild_rules() ||
               TetOptimizerMesh::swap_quality_allowed(after, before, is_surface_flip);
    }
    /**
     * @brief The 4-4 / 5-6 case search's score, on the energy (under TetWild's rules, m_op_rules,
     * the base's: the max of AMIPS^3): for op_case 0 (the current cells)
     * the sum of tet_energy() over the ring that swap_before_interior() / swap_before_surface()
     * took, the same cells the engine passes here; for a candidate (op_case >= 1) the sum of
     * candidate_energy() over `tets`; std::numeric_limits<double>::max() as soon as a cell is
     * inverted, as the base does.
     *
     * TetMesh::swap_edge_44() and ::swap_edge_56() pick their retetrahedralization by seeding
     * `min_energy` with the score of DOING NOTHING (op_case 0) and taking a case only when it
     * scores strictly lower, before any after-hook runs. With this score that test IS the swap
     * rule of swap_after_cells() for these swaps, applied to cells that do not exist yet (see
     * tet_energy(), CANDIDATE CELLS); the after-hook applies it again on the real cells. Until
     * 2026-09-28 the search scored AMIPS^3 (the base's max over the cells), so a case that lowers
     * the energy while raising AMIPS never reached the rule.
     *
     * Also counts the scored cases of a flip of the offset surface for [flip funnel]
     * (SwapSurfaceSides::case0_energy: inverted, not better, better), and records the lowest
     * candidate score for the sanity check (SwapRecord::scored_energy).
     *
     * Until 2026-09-25 these overrides reported stop_energy for op_case 0, which turned the
     * base's test into "the new cells are under stop_energy" for flips of the offset surface
     * (the absolute bar; see swap_before_surface() for why it existed and why it went).
     */
    double swap_edge_44_energy(const std::vector<std::array<size_t, 4>>& tets, const int op_case)
        override;
    double swap_edge_56_energy(const std::vector<std::array<size_t, 4>>& tets, const int op_case)
        override;
    /**
     * @brief The face (2-3) swap's before-hook: TetOptimizerMesh::swap_face_before() with its
     * AMIPS^3 gate replaced by the energy -- in the loop; under TetWild's rules (m_op_rules) the
     * base itself.
     *
     * The base gates the three new cells, each by AMIPS^3 against the max of the two cells' stored
     * AMIPS^3, and only then calls swap_before_interior(). Here the sum of candidate_energy() over
     * the three new cells must be strictly below the sum of tet_energy() over the two old ones,
     * which swap_before_interior() takes -- so it runs BEFORE the gate. The rest of the base's
     * steps are duplicated in order, reject kinds included (the engine has no energy hook for this
     * gate; one is a planned follow-up, after which this override goes).
     */
    bool swap_face_before(const Tuple& t) override;
    bool check_surface_topology() const override { return m_offset_params.perform_sanity_checks; }

    /// A vertex on a feature-tagged edge (the input complex's own curves) is pulled toward
    /// their tube, and a held vertex by the base's rule, toward the labels of its faces (the
    /// member it is farthest from), as in tetwild and simwild. In a TetWild pass a front vertex no other
    /// envelope holds is pulled to the front's own envelope, m_offset_envelope. Any other vertex,
    /// and the front in the loop, is pulled by nothing. Until 2026-11 a held vertex was pulled to
    /// the one union envelope, so onto another label's surface as readily as its own.
    std::shared_ptr<Envelope> smoothing_energy_envelope(const size_t vid) const override
    {
        // A vertex on the input complex's own curves (hold_curves_and_points()) is pulled toward
        // their tube by the base's rule (tagged_edge_pull_envelope(), the feature kind first),
        // whether or not a held face reaches it: a curve offset's input has no face at all.
        if (vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::feature)) {
            return tagged_edge_pull_envelope(vid);
        }
        if (vertex_is_held(vid)) return TetOptimizerMesh::smoothing_energy_envelope(vid);
        if (m_tetwild_pass && m_vertex_extra[vid].m_is_on_offset) return m_offset_envelope;
        return nullptr;
    }
    /// Whether anything holds this vertex: what FrontSmooth3d asks before reading its faces.
    std::shared_ptr<Envelope> smoothing_containment_envelope(const size_t vid) const
    {
        if (vertex_is_held(vid)) return m_envelope;
        if (m_tetwild_pass && m_vertex_extra[vid].m_is_on_offset) return m_offset_envelope;
        return nullptr;
    }
    /// The smoother holds each tracked face at a vertex to its own containment, the base's
    /// per-face answer (surface_envelope_for_face() above), as in tetwild and simwild. Until
    /// 2026-11 every tracked face at a held vertex was held to the one union envelope.
    std::shared_ptr<Envelope> smoothing_containment_envelope(
        const size_t /*vid*/,
        const std::array<size_t, 3>& face,
        const FaceAttributes& attr) const override
    {
        return surface_envelope_for_face(face, attr);
    }

    /**
     * @brief A repulsion vertex in the passes and rounds before the march (repulsion_smoothing()):
     * the shared smoother at the front's options, against the sum of the per-tet energy over its
     * ring -- the AMIPS term, and O(v) once for every ring cell that carries it
     * (repulsion_energy(), repulsion_cell_term()); the sum of tet_energy() over its ring may not
     * rise. See FrontSmooth3d.cpp.
     */
    bool smooth_repulsion_vertex(const Tuple& t);
    /**
     * @brief Every vertex the loop smooths outside TetWild's rules, front or not (front): the
     * shared smoother with TetWild's options (TetOptimizerMesh::smooth_after()), except that it
     * minimises the vertex's part of the energy (smoothing_extra_energy(); the smoother adds no
     * AMIPS term of its own) and the engine's AMIPS^3 veto is replaced by the energy's: the sum of
     * tet_energy() over the ring may not rise. See Optimize3d.cpp.
     */
    bool smooth_vertex_under_energy(const Tuple& t, bool front);
    /// EXPERIMENTAL_damping: the longest move one smoothing solve may make at vid,
    /// EXPERIMENTAL_damping_factor (default 0.5) times the shortest edge from vid to a vertex of its
    /// one-ring, at the positions before the solve; the three smoothers above pass it as
    /// SmoothVertexOptions::max_step. Infinity when damping is off or not active
    /// (damping_active()).
    double damping_step(size_t vid) const;
    /// EXPERIMENTAL_damping acts in the loop's smoothing passes only: never in a TetWild pass
    /// (m_tetwild_pass: optimize_construction's, the final pass) nor in the repulsion passes
    /// before the march (m_repulsion_potential).
    bool damping_active() const
    {
        return m_offset_params.damping && !m_tetwild_pass && !m_repulsion_potential;
    }
    /// EXPERIMENTAL_damping: counts an accepted move from x0 in m_damping_moves, and in
    /// m_damping_bounded when it ended on the bound (within a relative 1e-9 of max_step).
    void count_damped_move(size_t vid, const Vector3d& x0, double max_step);
    /// The energy's AMIPS term over vid's one-ring, (w / s^3) sum vol AMIPS^3 (band_amips_weight(),
    /// vol_amips3()), in the smoother's form (CubedAMIPSEnergy3D).
    std::shared_ptr<polysolve::nonlinear::Problem> amips3_energy(size_t vid) const;
    /// ||grad F|| at front vertex vid along its move direction, F the objective
    /// smooth_vertex_under_energy() minimises at a front vertex. +inf if unmeasurable.
    double front_vertex_normal_gradient(size_t vid) const;
    /// The line a front vertex is placed along: the field normal, or that normal projected into
    /// the boundary surface (onto its crease) where an input envelope holds it.
    Vector3d front_vertex_move_direction(size_t vid) const;
    /// |cos| between front_vertex_move_direction() and the field normal: 1 means the convergence
    /// test's 1-D step is the step toward the level set, 0 means it measures a direction that
    /// cannot reduce the distance. Debug-frame diagnostic; see write_vtu().
    double front_move_alignment(size_t vid) const;
    /// The vertex measure over the one bar: |relative_residual(x)| / front_conv_frac(), the
    /// face term's order-0 stencil at one corner. Infinite when unmeasurable. As in 2D.
    double front_vertex_conv_ratio(size_t vid) const;
    /// Counts the loop's operation groups (each split, collapse or swap pass with the smoothing
    /// passes that follow it); the debug frames show a vertex's VertexExtra::m_front_change only
    /// when it was recorded in the latest group.
    int m_smooth_group = 0;
    /**
     * @brief THE definition of "placed" for a vertex on the offset surface, applied to its
     * already-measured front_vertex_conv_ratio(): finite and within the one bar. Every caller that
     * asks "is the placement of this front vertex done" -- energy_criterion()'s vertex count and
     * the placed split of the faces over the bar -- goes through here. Unmeasurable (a non-finite
     * ratio) is NOT placed.
     */
    bool front_placed_by_ratio(const double ratio) const
    {
        return std::isfinite(ratio) && ratio <= 1.;
    }
    /**
     * @brief THE ONE FACE FUNCTION: the mean over the face's stencil of r^2, r =
     * relative_residual(q) / front_conv_frac() -- the squared face measure, in units of the
     * tolerance, 1 at the bar.
     *
     * Every reader of the face measure goes through it: the logs print its root,
     * energy_criterion()'s exit, refinement and ring measures, and the debug frames'
     * front_err_ratio and front_ring_ratio. It is not part of the energy (tet_energy()). -1 when
     * unmeasurable (a sample whose relative_residual() is not finite, which the euclidean field
     * never has), +inf when the bar is not positive.
     *
     * The (a, b, c) form reads the field of the face's edge (a, b) (potential_for_edge()), as the
     * face measure always has.
     */
    double face_offset_term(size_t a, size_t b, size_t c) const;
    /// `piece`: the face's (place_piece()), whose bar the measure is in; -1, the run's.
    double face_offset_term(
        const OffsetPotential3D& pot,
        const Vector3d& pa,
        const Vector3d& pb,
        const Vector3d& pc,
        int piece = -1) const;
    /// The field's unit direction at front vertex vid (zero where grad Phi vanishes).
    Vector3d front_vertex_normal(size_t vid) const;
    /// The objective of front vertex vid, as the smoother assembles it for a front vertex it
    /// places against the offset term (smoothing_extra_energy()): the AMIPS term over the one-ring
    /// (amips3_energy()) and front_energy(). What front_vertex_normal_gradient() differentiates.
    std::shared_ptr<polysolve::nonlinear::Problem> front_objective(size_t vid) const;
    /// Whether vid is held on the input complex. There d = 0 and has a kink, so the band term is
    /// left out of vid's objective (smoothing_extra_energy()) and a front vertex there cannot be
    /// placed at target_distance. A vertex held only by another region's boundary has neither:
    /// d is smooth there, so it carries the term and slides along that boundary to the level set.
    /// Until 2026-11-04 the loop held only the input complex's boundary, so "held" meant this;
    /// with every region boundary held, a front vertex where the front meets another region lost
    /// its term and the front could not settle there (double_sphere, offset tag_0: no
    /// convergence in 5 turns, against main's in 63 s).
    bool vertex_is_held_on_input(const size_t vid) const
    {
        return m_vertex_extra[vid].m_is_on_input && vertex_is_held(vid);
    }
    /// Whether the smoother places vid against the offset term: a front vertex, outside a
    /// TetWild pass, not held on the input complex (vertex_is_held_on_input()).
    bool vertex_carries_offset_term(const size_t vid) const
    {
        return !m_tetwild_pass && m_offset_potential && m_vertex_extra[vid].m_is_on_offset &&
               !vertex_is_held_on_input(vid);
    }
    /// THE smoothing objective at vid, for every vertex the shared smoother places: vid's part of
    /// the energy E, the sum of tet_energy() over vid's ring up to the terms that do not move with
    /// vid. The AMIPS term over the ring (amips3_energy()) for every vertex -- the smoother adds no
    /// AMIPS term of its own, every caller passing opts.w_amips 0 -- plus the band term of the
    /// ring's band cells (band_volume_energy_at(); through front_energy() for a front vertex the
    /// loop places) unless an input envelope holds vid or, under "exact", the term cancels over
    /// the ring (band_term_cancels(): it does not move with vid), or, in the passes before the march, a
    /// repulsion vertex's term once per ring cell that carries it (repulsion_energy(),
    /// repulsion_cell_term()). Under TetWild's rules (m_op_rules) none: null, so the engine's
    /// smoother minimises the raw sum of AMIPS over the ring.
    std::shared_ptr<polysolve::nonlinear::Problem> smoothing_extra_energy(
        const size_t vid) const override
    {
        // TetWild's rules (m_op_rules): no extra energy, so the engine's smoother minimises the
        // raw sum of AMIPS over the one-ring (AMIPSEnergy3D), as TetWild's does.
        if (tetwild_rules()) return nullptr;
        auto sum = std::make_shared<optimization::EnergySum>();
        sum->add_energy(amips3_energy(vid));
        // Before the march (repulsion_smoothing()) there is no front.
        if (is_repulsion_vertex(vid)) {
            sum->add_energy(repulsion_energy(vid));
            return sum;
        }
        if (vertex_carries_offset_term(vid)) {
            sum->add_energy(front_energy(vid));
        } else if (!vertex_is_held_on_input(vid)) {
            // E's band term moves with this vertex too -- except a vertex held on the input.
            // There d = 0 at the vertex and d has a kink: the term's slope along the input's
            // normal jumps across the surface, and its curvature there is 0 (or ~1e10 near an
            // input edge), so the Newton step along the normal is set by AMIPS alone and lands
            // far off; the projected step then discards the normal motion anyway. MEASURED
            // 2026-10-09, cube, serial, 3 turns: with the term these solves took 24.6 Newton
            // iterations and ~20 line-search trials per iteration (72% of the smoother's value
            // calls), without it 3.9 and 1; 19.3 s -> 11.3 s. E still guards the move:
            // smooth_vertex_under_energy() vetoes on the ring's sum of tet_energy().
            // Under "exact", not where it cancels (BAND TERM THAT CANCELS, tet_energy()): a ring
            // of band cells clear of the input's bisectors tiles the star of vid, so the term is a
            // constant, and its cells' exact integrals would add only work and their rounding to
            // every Newton step. The veto's own test (cancels_before in
            // smooth_vertex_under_energy()). Constant wherever the move can end, not only here: vid
            // is smoothed, so not on the domain wall (smooth_before()), and its ring closes around
            // it; the engine keeps no position that inverts a ring cell, so vid stays inside the
            // convex hull of its link; and the test reads the points only through their box, their
            // least side of each bisector polytope's planes, and min_P max d_P (d_P convex), none
            // of which a point inside that hull changes. So the test here certifies every position
            // the smoother can keep. "front_flux" and "exact_swept" leave the constant out by their
            // own forms
            // (band_volume_energy_at()). MEASURED (cube 1e-2 / 1e-4, 15 rounds, serial, two runs
            // each): 659 of 46,594 non-front solves had such a ring; at every one's end the
            // veto's test found it clear again, and every one was accepted; smoothing 7.7-7.9 s ->
            // 7.4-7.5 s.
            if (m_offset_params.band_volume_rule == "exact" &&
                band_term_cancels(get_one_ring_tids_for_vertex(vid)))
                return sum;
            if (const auto bv = band_volume_energy_at(vid)) sum->add_energy(bv);
        }
        return sum;
    }

    /// The offset term for a front vertex: the band term of its band cells
    /// (band_volume_energy_at()), in an EnergySum, empty when it has none. Defined in
    /// FrontSmooth3d.cpp.
    std::shared_ptr<polysolve::nonlinear::Problem> front_energy(size_t vid) const;
    /// The band term (band_cell_term()) of vid's band cells with vid moving (BandVolumeEnergy3D),
    /// null when vid has none. Defined in FrontSmooth3d.cpp.
    std::shared_ptr<polysolve::nonlinear::Problem> band_volume_energy_at(size_t vid) const;


    /// Samples per offset face; see offset_face_samples().
    int stencil_order() const { return m_offset_params.stencil_order; }
    /// THE face stencil at the configured stencil_order, as EXPERIMENTAL_stencil_type picks:
    /// subdivision_face_stencil() under "subdivision" (the default), interior_face_stencil() under
    /// "interior", fem_face_stencil() under "fem". Every 3D reader of the face stencil goes
    /// through it.
    const std::vector<std::array<double, 3>>& face_stencil() const
    {
        const std::string& type = m_offset_params.stencil_type;
        const int k = m_offset_params.stencil_order;
        return type == "fem"        ? fem_face_stencil(k)
               : type == "interior" ? interior_face_stencil(k)
                                    : subdivision_face_stencil(k);
    }
    /// The points' area weights beside face_stencil(), in its order, as fractions of the face's
    /// area: fem_face_stencil_weights() (lumped, the composite trapezoid rule) under "fem"; null
    /// under "subdivision" and "interior", whose readers take the plain mean (the arithmetic they
    /// always had).
    const std::vector<double>* face_stencil_weights() const
    {
        return m_offset_params.stencil_type == "fem"
                   ? &fem_face_stencil_weights(m_offset_params.stencil_order)
                   : nullptr;
    }
    /// How many points for_each_face_sample() visits at the configured order k: under
    /// "subdivision" 3 at order 0, else (n + 1) (n + 2) / 2 + n^2 with n = 2^(k-1) (4, 10, 31, 109
    /// for k = 1..4); k (k + 1) / 2 under "interior", the interior lattice of
    /// interior_face_stencil() (1, 3, 6, 10, 15 for k = 1..5); (k + 1) (k + 2) / 2 under "fem" (3,
    /// 6, 10, 15, 21); 0 below order 1 under those two. Kept in step with for_each_face_sample()
    /// by the unit tests `stencil-order-point-counts` and `fem-face-stencil`.
    int stencil_points_per_face() const
    {
        const int k = m_offset_params.stencil_order;
        if (m_offset_params.stencil_type == "subdivision") {
            if (k < 0) return 0;
            if (k == 0) return 3;
            const int n = 1 << (k - 1);
            return (n + 1) * (n + 2) / 2 + n * n;
        }
        if (k < 1) return 0;
        if (m_offset_params.stencil_type == "fem") return (k + 1) * (k + 2) / 2;
        return k * (k + 1) / 2;
    }

    /// Stop the run if any reachable band vertex has left the potential's support. Called once
    /// per turn and once on the band as constructed.
    void check_offset_within_support(const char* when) const;

    /// The band's distance error, split by whether the optimizer can do anything about it.
    /// Same struct as 2D, face samples in place of edge samples.
    struct DistanceSplit
    {
        double max_reachable = 0., avg_reachable = 0.;
        double max_pinned = 0.;
        size_t n_reachable = 0, n_pinned = 0;
        double max_at_vertex = 0., max_in_face = 0.;
        size_t n_outside_support = 0;
        size_t worst_outside_vid = static_cast<size_t>(-1);
        double worst_outside_dist = 0.;
    };
    DistanceSplit distance_deviation_split() const;

    /// The same split over the quantity the loop converges on: the Phi residual, as a length.
    DistanceSplit residual_split() const;
    /// Which vertices lie on the band's outer surface. Shared by every measurement.
    std::vector<bool> band_vertex_mask() const;

    /// The furthest any offset-surface vertex sits from the input complex, by BVH. 0 when no
    /// offset exists yet. Sizes dhat in init_offset_potential().
    double max_band_vertex_distance() const;
    /// |dist(vid, input complex) - target_distance|. Diagnostic: the Euclidean offset.
    double band_vertex_distance_error(const size_t vid) const;

    /// How far vid is from the level set Phi = c, as a length.
    double band_vertex_residual(const size_t vid) const;

    /// A quantity sampled at the stencil points of an offset-surface face, all interior
    /// (for_each_face_sample()).
    struct FaceSamples
    {
        double max = 0.;
        double sum = 0.;
        size_t n = 0;
    };

    /**
     * @brief The stencil_order stencil a triangle is sampled on, handed to `visit` one point at
     * a time as (point, wa, wb, wc) with the barycentric weights that built it: face_stencil(),
     * as EXPERIMENTAL_stencil_type picks. "subdivision" (the default): order 0 the corners alone,
     * order k the vertices of the face subdivided k-1 times plus the sub-triangles' centroids, so
     * the face measure (face_offset_term()) reads each corner's own placement error. "interior"
     * (2026-10-27, Spencer: the surface integral's stencil, "all stencil points must be internal
     * to each face"): the interior lattice (i, j, l) / (k + 2), i, j, l >= 1, no point on an edge
     * or a corner. "fem" (2026-10-28): the degree-k Lagrange nodes, corners and edge points
     * included.
     *
     * Takes positions rather than a Tuple, so a face can be read at any positions. The 2D twin is
     * for_each_offset_edge_sample(), which keeps its own lattice.
     */
    template <typename Visit>
    void for_each_face_sample(
        const Vector3d& p0,
        const Vector3d& p1,
        const Vector3d& p2,
        Visit&& visit) const
    {
        for (const auto& w : face_stencil()) {
            const Vector3d q(w[0] * p0 + w[1] * p1 + w[2] * p2);
            visit(q, w[0], w[1], w[2]);
        }
    }

    /// The same lattice over a face the mesh carries. Visitor signature as above.
    template <typename Visit>
    void for_each_offset_face_sample(const Tuple& f, Visit&& visit) const
    {
        const auto vs = get_face_vids(f);
        for_each_face_sample(
            m_vertex_attribute[vs[0]].m_posf,
            m_vertex_attribute[vs[1]].m_posf,
            m_vertex_attribute[vs[2]].m_posf,
            std::forward<Visit>(visit));
    }

    /// The Phi residual at the `stencil_order` stencil's points of offset face `f`.
    /// Returns nothing for a face with an unreachable corner. The 2D twin is
    /// offset_edge_samples().
    FaceSamples offset_face_samples(const Tuple& f) const;

    /**
     * @brief The convergence criterion's own split: ||grad (Phi - c)^2|| at band vertices plus
     * the face-interior chord diagnostic. Same fields as the 2D GradientSplit, face samples in
     * place of edge samples.
     */
    struct GradientSplit
    {
        double max_reachable = 0., avg_reachable = 0.;
        double max_pinned = 0.;
        size_t n_reachable = 0, n_pinned = 0;
        double max_at_vertex = 0., max_in_face = 0.;
        size_t n_face_samples = 0;
        size_t n_skipped_inverted = 0, n_skipped_unrounded = 0;
    };
    /// @param include_face_samples false skips the face-interior half (the expensive one).
    GradientSplit gradient_split(bool include_face_samples = true) const;

    /**
     * @brief The "energy_gradient" criterion: the front's Newton-step ratios and the refinable
     * faces. The 3D twin of TopoOffsetTriMesh::EnergyCriterion.
     */
    struct EnergyCriterion
    {
        double max_vertex = 0., max_face = 0.; ///< ratios to the bar (1 = bar)
        /// Running sums of the SAME ratios, over the same measurable simplices the maxima are
        /// taken over, so avg_vertex() / avg_face() below are the plain means of what max_vertex
        /// / max_face report the largest of. Reported only; nothing tests them.
        double sum_vertex = 0., sum_face = 0.;
        double bar = 1.;
        size_t n_vertices = 0, n_faces = 0, n_unmeasurable = 0;
        size_t worst_vid = static_cast<size_t>(-1);
        /// Reported only: the faces over the bar, split by whether all three corners are PLACED
        /// (front_placed_by_ratio(), the one notion). A face whose corners are placed and whose
        /// centroid still misses the level set is under-resolved -- the state the vertex test
        /// cannot see, and the only one the sag rule may act on: refining a face whose corners
        /// are still moving would chase the front rather than resolve it.
        size_t n_faces_over = 0, n_faces_over_placed = 0;
        double max_face_placed = 0.;
        Vector3d worst_placed_centroid = Vector3d::Zero();
        double bar_length = 0.; ///< the bar (front_conv) as a length
        /// Faces over the bar that the refinement does not take: no chord target below the
        /// largest sizing scalar at their corners. Like every face over the bar they block the
        /// exit. Two states share this count (see energy_criterion()): corners at the sizing
        /// floor, which nothing can refine, and a longest edge still at least twice the target
        /// length at the corners, which the split pass shortens. The first is n_corners_at_floor.
        size_t n_at_floor = 0;
        double max_face_at_floor = 0.; ///< the worst of them, as a ratio to the bar
        Vector3d worst_at_floor_centroid = Vector3d::Zero();
        double worst_at_floor_scalar = 0.; ///< the largest sizing scalar at the worst one's corners
        /// Of n_at_floor, the faces whose largest corner scalar IS the floor: they cannot be
        /// refined, so a run keeping them cannot converge. The loop warns with them every turn
        /// they exist, and the verdict and the throw_on_nonconvergence message quote the same
        /// sentence, sizing_floor_fact().
        size_t n_corners_at_floor = 0;
        double max_face_corners_at_floor = 0.; ///< the worst of them, as a ratio to the bar
        Vector3d worst_corners_at_floor_centroid = Vector3d::Zero();
        /// The floor, max(min_sizing_scalar, min_edge_length / l), and which of the two it is.
        double floor_scalar = 0.;
        bool floor_from_min_edge_length = false;
        size_t n_unplaced = 0; ///< measurable front vertices that front_placed_by_ratio() refuses
        /// A face over the bar with all three corners placed: a, b are the ends of its LONGEST
        /// edge (the chord the target is derived from), c the third corner; len the longest
        /// edge's length.
        ///
        /// `measure` is the face's MEAN sag as a LENGTH (the ratio times bar_length). Nothing
        /// reads it today -- refinement is the halving, which needs the face's corners alone --
        /// and it is kept because the sag condition is still being reworked.
        struct Refinable
        {
            size_t a, b, c;
            double measure, len;
        };
        std::vector<Refinable> refinable;
        /// THE RING MEASURE, filled only under front_measure "vertex_ring". At a front vertex v,
        /// over the offset faces incident to v that the face loop measured (three front corners):
        ///
        ///     r_v = sqrt( (1/n_v) sum_f O(f) ),   O(f) = face_offset_term()
        ///
        /// over the n_v such faces, every face weighted equally.
        /// Built from the very face_offset_term() calls the face loop makes, so both modes judge
        /// identical face numbers. A vertex with any unmeasurable incident face has no ring
        /// measure (n_rings_unmeasurable; the face itself is already in n_unmeasurable). Why it
        /// exists:
        /// the face exit and refinement are per face, the smoother minimises per vertex ring, and
        /// the two disagree at the margin -- on the deliverable cube at target_distance_rel 1e-3 /
        /// front_conv_rel 1e-5 the face exit never fired, turns 12-15 each ending with a handful
        /// of faces at 1.00x to 1.19x the bar, the smoothing having nudged faces from 0.99x to
        /// just over the bar while lowering the ring they belong to.
        bool ring_exit = false; ///< front_measure "vertex_ring"
        static const char* ring_name() { return "ring measure"; }
        double max_ring = 0., sum_ring = 0.; ///< ratios to the bar (1 = bar)
        size_t n_rings = 0, n_rings_unmeasurable = 0;
        size_t worst_ring_vid = static_cast<size_t>(-1);
        size_t n_rings_over = 0; ///< vertices whose ring measure is over the bar
        /// The ring-mode refinement: every vertex over the bar whose sizing scalar the halving can
        /// still lower, handed to refine_front_by_halving() as the vertex alone.
        std::vector<size_t> refinable_vertices;
        /// Vertices over the bar whose sizing scalar is already at the floor: nothing can refine
        /// them, so they block the exit for good. sizing_floor_fact() names them in ring mode.
        size_t n_rings_at_floor = 0;
        double max_ring_at_floor = 0.; ///< the worst of them, as a ratio to the bar
        Vector3d worst_ring_at_floor_pos = Vector3d::Zero();
        bool rings_ok() const { return max_ring <= bar; }
        double avg_ring() const { return n_rings ? sum_ring / double(n_rings) : 0.; }
        /// Every front vertex placed: the VERTEX measure, a DIAGNOSTIC only. Counted through
        /// front_placed_by_ratio() rather than re-derived from max_vertex, so the reported count
        /// and the per-vertex notion cannot drift apart. Nothing in the exit or the verdict tests
        /// it since 2026-09-25; see converged().
        bool vertices_ok() const { return n_unplaced == 0; }
        bool faces_ok() const { return max_face <= bar; }
        /// THE exit test, and the front half of the run's verdict: every offset face's measure
        /// within the bar AND nothing unmeasurable. One quantity, the FACE measure
        /// (the root of face_offset_term()), decides refinement (which faces enter `refinable`)
        /// and termination -- the decision of 2026-09-25. The vertex measure left the exit then and
        /// is reported only.
        /// The stencil contains the corners, so a face within the bar bounds its corners' error
        /// in the RMS sense over the stencil, not each corner separately.
        ///
        /// No refinable.empty() term: a refinable face is over the bar, so faces_ok() already
        /// implies that nothing is refinable. Against the old exit (every vertex placed, nothing
        /// unmeasurable, nothing refinable) two things change: a face over the bar that the
        /// refinement does not take (n_at_floor) used to let the run end "converged" and now
        /// blocks the exit, the loop warning when its corners are at the sizing floor; and a
        /// front vertex over the bar no longer blocks it once every face it is a corner of is
        /// within the bar.
        ///
        /// Under front_measure "vertex_ring" the ring measure takes the face measure's place here:
        /// every front vertex's ring measure within the bar AND nothing unmeasurable, the face
        /// measure then reported only. An unmeasurable ring has an unmeasurable face in it, which
        /// n_unmeasurable counts, so the second half is the same test in both modes. In one
        /// statement for both: max over front vertices v of the VERTEX measure
        /// V(v) within the bar, nothing unmeasurable -- under "face" V(v) is the max of the face
        /// measure over v's offset faces with three front corners, so the max over vertices is
        /// the max over those faces, faces_ok(); under "vertex_ring" V(v) is the ring measure,
        /// rings_ok().
        bool converged() const
        {
            return (ring_exit ? rings_ok() : faces_ok()) && n_unmeasurable == 0;
        }
        /// The n_at_floor faces as one sentence, for the turn's line (a warning when some have
        /// their corners at the sizing floor), the verdict and the throw_on_nonconvergence
        /// message alike, so all three state the same fact. Empty when n_at_floor is 0. Under
        /// front_measure "vertex_ring" the same three places get the n_rings_at_floor vertices
        /// instead, empty when there are none.
        std::string sizing_floor_fact() const;
        double ratio() const { return bar > 0. ? std::max(max_vertex, max_face) / bar : 0.; }
        /// Means over the measurable front vertices / offset faces; 0 when there are none.
        double avg_vertex() const { return n_vertices ? sum_vertex / double(n_vertices) : 0.; }
        double avg_face() const { return n_faces ? sum_face / double(n_faces) : 0.; }
    };
    EnergyCriterion energy_criterion();
    /// The edge length that would bring a front chord's sag under the bar (front_conv): 3/4 L
    /// (bar / sag)^(1/p) capped at L/2, with the exponent p measured from how the level set
    /// turns across the chord. Same formula as 2D.
    ///
    /// Reached from ONE place now: the refinable / at-floor test in energy_criterion(), which
    /// asks whether there is any target left below what the face's corners already carry.
    double front_chord_target(size_t va, size_t vb, double len, double sag, double bar) const;

    /// THE refinement: halve the sizing scalar at the corners of every refinable face, once per
    /// vertex per call, floored at max(min_sizing_scalar, min_edge_length / l), then graded
    /// outward. Returns the number of vertices lowered.
    size_t refine_front_by_halving(const std::vector<EnergyCriterion::Refinable>& faces);
    /// The same halving at the listed vertices themselves: each lowered once per call, floored,
    /// then graded. The face form above is this on its faces' corners, in the order given;
    /// front_measure "vertex_ring" calls it directly with the vertices whose ring measure is over
    /// the bar.
    size_t refine_front_by_halving(const std::vector<size_t>& vertices);
    /// EXPERIMENTAL_settle_refinement, one turn, after energy_criterion(): settled when the offset
    /// energy (offset_energy(), no AMIPS) fell by less than the bar energy
    /// b = front_conv^2 A / (2 target_distance) since `e_prev` (the offset energy at the end of
    /// the previous turn, turn 1: before its first group; NaN: no turn behind the test, the exit
    /// test at the loop's entry, a turn of length zero; set to the offset energy now). Only a
    /// settled turn tests the front faces (min_triangle_distance()
    /// and, settle_mark "max", ExactBandIntegral::max_distance()) and halves the corners of those
    /// more than front_conv from the level set, when `refine_now`. Logs the turn's [settle] line.
    /// Returns settled and no face marked: the loop's exit. See the spec doc.
    bool settle_refinement_turn(int turn, double& e_prev, bool refine_now);

    /// Spread the refinement just made at `seeds` to the vertices around them, the way
    /// sizing_gradation_mode says: "ring" is the base gradation_smooth_sizing(grade, seeds),
    /// "distance" is grade_sizing_by_distance(seeds) and ignores `grade`. Every place the
    /// offset lowers the field goes through here.
    void grade_sizing(double grade, const std::vector<size_t>& seeds);
    /// TetWild's gradation, ported from tetwild::TetWild::adjust_sizing_field: a breadth-first
    /// walk out of the seeds over mesh neighbours; every vertex reached within R = 1.8 l of its
    /// nearest seed has its scalar multiplied by 0.5 + 0.5 dist / R, the walk stops at vertices
    /// farther than R, and the result is floored at the sizing floor. The seeds themselves keep
    /// the scalar the caller gave them. Returns the number of vertices lowered.
    size_t grade_sizing_by_distance(const std::vector<size_t>& seeds);

    /// The energy criterion as measured when the loop converged; the final pass runs after
    /// it and the verdict must not be re-measured on that mesh.
    std::optional<EnergyCriterion> m_energy_verdict;

    /// Turn a residual_split()'s outside-support tally into the hard error.
    void report_outside_support(const char* when, const DistanceSplit& s) const;
    /// Whether vid is a band vertex the optimizer could still place at target_distance. An
    /// offset vertex held on the input complex is pinned (vertex_is_held_on_input()), as is one
    /// on the domain boundary; one held by another region's boundary slides along it. 2D still
    /// pins every held one.
    bool band_vertex_is_reachable(const size_t vid) const
    {
        if (m_vertex_extra[vid].m_is_on_offset && vertex_is_held_on_input(vid)) return false;
        return !vertex_is_on_domain_boundary(vid);
    }

    /// TetWild's stall-driven sizing refinement, verbatim; final pass only. See the 2D twin.
    size_t refine_sizing_around_worst(double max_metric) override;

    /// Why the final pass is stuck: a census of the tets stuck-refine is about to chase. The 3D
    /// twin of log_stuck_refine_census().
    void log_stuck_refine_census(double max_metric, double filter_energy);

    /// For every element above `filter_energy`, why its edges cannot be split: short / valence /
    /// contain / free. The 3D twin of log_refine_block_census().
    void log_refine_block_census(const std::string& when, double filter_energy) const;

    /**
     * @brief In the loop (m_op_rules Loop) admits every collapse; under TetWild's rules, the
     * base's. The loop's case: switches off the engine's own AMIPS^3 collapse rule (`q` the
     * AMIPS^3 of a reshaped cell, `ring_max` that of v1's ring), so the energy decides in its
     * place -- the sum of tet_energy() over the cells the collapse changes, before
     * (collapse_before_vertex()) against after (collapse_after_connectivity()). The AMIPS^3 bound
     * cannot refuse early: the energy is a sum, and a cell's AMIPS term can rise while the sum
     * falls.
     */
    bool collapse_quality_allowed(size_t v1, double q, double ring_max) const override
    {
        // TetWild's rules (m_op_rules): the base's, q <= ring_max for a rounded v1.
        return !tetwild_rules() || TetOptimizerMesh::collapse_quality_allowed(v1, q, ring_max);
    }

    mutable std::atomic<size_t> m_deg_split_created{0};
    size_t m_deg_prev_split_created = 0;

    /// Where the first needles come from -- a tripwire, capped at kNeedleReports.
    void report_needle(const char* op, size_t tid, double parent_q) const;
    static constexpr size_t kNeedleReports = 12;
    /// What counts as a needle for the tripwire, in AMIPS -- deliberately far below MAX_ENERGY.
    static constexpr double kNeedleQuality = 1e6;
    mutable std::atomic<size_t> m_needle_reports{0};

    /// Population scan at a named moment. Reports the count and the worst few.
    void needle_scan(const char* when) const;

    /// Quantised centroids of the MAX_ENERGY tets at the previous stuck-refine, for the overlap
    /// line. Diagnostic only.
    std::set<std::tuple<long, long, long>> m_stuck_prev_cells;
    size_t m_stuck_calls = 0;

    /// TetWild's bare coarsening passes (collapse + swap with no length gate, before the first
    /// iteration of mesh_improvement() and after the last): on under TetWild's rules (m_op_rules),
    /// as in TetWild -- mesh_improvement() runs only in tetwild_pass(), so in every TetWild pass
    /// (since 2026-10-20). Off otherwise: in the loop, with no length gate, the quality test alone
    /// demolished the band, and the sizing field cannot refuse a collapse.
    bool optimization_bare_coarsen_passes() const override { return tetwild_rules(); }

    /// EXPERIMENTAL_coarsen_guard "no_rise" (2026-10-28): coarsening judged by
    /// collapse_after_connectivity()'s no-rise guard, and run only for the final target (see the
    /// spec). "bar" (the default): face_criterion_rel() <= 1 on the survivor's offset faces.
    bool coarsen_no_rise() const { return m_offset_params.coarsen_guard == "no_rise"; }

    /// Max of the two normalized criteria on this face: AMIPS over stop_energy for the cells it
    /// separates, and on a live offset face the root of face_offset_term() (the face's RMS
    /// relative error over its stencil in units of the bar; +inf if unmeasurable). > 1 means it
    /// fails at least one. The coarsen-mode collapse accept reads it (EXPERIMENTAL_coarsen_guard
    /// "bar").
    double face_criterion_rel(const Tuple& f) const;
    /// AMIPS of a cell over stop_energy -- the 3D twin of TriOptimizerMesh::quality_rel().
    double cell_quality_rel(const size_t tid) const;
    /// ... and the worst of the (up to two) cells a face separates.
    double amips_rel_at_face(const Tuple& f) const;

    /// The engine's coarsening region test (the region's max quality_rel() may not rise).
    /// EXPERIMENTAL_coarsen_guard "no_rise": on a clamped scale, AMIPS over stop_energy but never
    /// below 1, so every cell under stop_energy reads the same 1. collapse_after_connectivity()'s
    /// coarsening guard (the max AMIPS over the cells a collapse changes may not rise) decides;
    /// with no smoothing inside a collapse (coarsen_local_smoothing_passes 0, the default) the
    /// region's max cannot rise after a collapse the guard keeps, so this test never refuses one.
    /// "bar": the engine's own. In 3D only the coarsening reads quality_rel().
    double quality_rel(const size_t tid) const override
    {
        if (!coarsen_no_rise()) return TetOptimizerMesh::quality_rel(tid);
        return std::max(1., std::cbrt(cell_quality(tid)) / m_params.stop_energy);
    }
    /// The coarsening guard's refusals in the running TetWild pass (collapse_after_connectivity()):
    /// the max AMIPS over the changed cells rose; the offset face term over the changed faces rose
    /// (under EXPERIMENTAL_settle_mark "stencil": a stencil point of the new faces at or beyond
    /// front_conv, their max above the removed faces').
    std::atomic<size_t> m_coarsen_reject_amips{0}, m_coarsen_reject_offset{0};
    /// The coarsening guard's before-half (collapse_before_vertex(), coarsen_mesh()'s collapses
    /// only), read back by collapse_after_connectivity(): the largest get_quality() (AMIPS^3) over
    /// v1's ring, the cells the collapse reshapes or removes; v2's cells outside that ring, which
    /// it leaves as they are; and the live offset faces through v1 or v2 (sorted vertex triples,
    /// sorted), every face the collapse can change.
    struct CoarsenCollapse
    {
        double amips3_before = 0.;
        std::vector<size_t> v2_only;
        std::vector<std::array<size_t, 3>> faces_before;
    };
    mutable wmtk::threading::enumerable_thread_specific<CoarsenCollapse> m_coarsen_collapse;

    /**
     * @brief Put the optimization's frames on the run's single debug timeline (see
     * write_debug_frame()), labelled "r<turn><tag><pass>_<op>" / "r<turn><tag>_end", tag S in
     * the loop and F in the final pass; led by m_frame_prefix (i during
     * init_optimize).
     */
    void write_optimization_debug_output(const std::string& path) override
    {
        // DEBUG_remote_output: no per-operation or per-smoothing-pass frame (remote_frames()).
        if (remote_frames() && path.rfind("debug_", 0) == 0) return;
        const char ph = m_tetwild_pass ? 'F' : 'S'; // a TetWild pass, or the loop
        if (m_round != m_debug_last_round || ph != m_debug_last_tag ||
            m_frame_prefix != m_debug_last_prefix) {
            m_debug_last_round = m_round;
            m_debug_last_tag = ph;
            m_debug_last_prefix = m_frame_prefix;
            m_debug_pass = 0;
        }
        std::string label = path;
        // The prefix leads, since the loop after the init_optimize loop restarts at turn 1.
        const std::string& g = m_frame_prefix;
        if (path.rfind("debug_", 0) == 0) {
            label = fmt::format(
                "{}r{}{}{}{}",
                g,
                m_round,
                ph,
                ++m_debug_pass,
                m_debug_pass_name.empty() ? std::string() : "_" + m_debug_pass_name);
        } else if (path.rfind("end_", 0) == 0) {
            label = fmt::format("{}r{}{}_end", g, m_round, ph);
        }
        write_debug_frame(label);
    }
    /// DEBUG_remote_output: the sparse frame schedule (see the spec doc) instead of DEBUG_output's.
    bool remote_frames() const { return m_offset_params.debug_remote_output; }
    /// The construction stages' frames (input, simplicial embedding, march, tagging, repulsion):
    /// DEBUG_output's, none under DEBUG_remote_output.
    bool stage_frames() const { return m_offset_params.debug_output && !remote_frames(); }
    /// DEBUG_remote_output: a frame after every iteration of a TetWild pass (mesh_improvement()
    /// runs only in tetwild_pass()), labelled "<prefix>r<turn>F_it<k>".
    void optimization_iteration_done(const int it) override
    {
        if (remote_frames()) {
            write_debug_frame(fmt::format("{}r{}F_it{}", m_frame_prefix, m_round, it + 1));
        }
    }
    /// One line of <output>_frames.txt; truncates the file on the first frame.
    void append_frame_label(size_t idx, const std::string& label) const;
    /**
     * @brief One frame of the run's single debug timeline: <output>_NNNNN.vtu with the next
     * sequence number, and one "NNNNN<tab>label" line in <output>_frames.txt. Every debug
     * frame the run writes -- the input as loaded, the construction stages, and the
     * optimization's own frames through write_optimization_debug_output() -- goes through
     * this sequence, so the numbers are consecutive and the .txt says what each
     * one is. The only debug files outside it are the ones that are not this mesh:
     * <output>_input_complex.vtu and the phi grid.
     */
    void write_debug_frame(const std::string& label);

    /**
     * @brief initialize TetMesh from vertex, tet, and tag data
     * @param V: #V by 3 vertex matrix
     * @param T: #T by 4 tet matrix
     * @param T_tags: #T by #tags tag matrix
     * @param V_env: #V_env by 3 EnvelopeSurface vertices
     * @param F_env: #F_env by 3 EnvelopeSurface faces
     */
    void init_from_image(
        const MatrixXd& V,
        const MatrixXi& T,
        const MatrixSi& T_tags,
        const MatrixXd& V_env,
        const MatrixXi F_env,
        const std::vector<std::string>& tag_names,
        const std::string& sheet_name = "",
        const MatrixXi& F_tagged = MatrixXi(),
        const MatrixSi& F_tags = MatrixSi(),
        const std::vector<std::string>& face_tag_names = {},
        const MatrixSi& F_orientation = MatrixSi(),
        const std::vector<std::string>& edge_tag_names = {},
        const utils::FeatureInputs* features = nullptr,
        const utils::EmbedFeaturesResult* features_placed = nullptr,
        const MatrixXr& V_exact = MatrixXr());

    /// check that the ambient tag does not overlap with any other tags
    bool ambient_assert();
    /// Whether the tags hold a body: a tag but ambient (0) and the overlays.
    bool has_body(const CellTag& tag) const;
    /// m_overlay_tag_ids from m_overlay_tag_names, and each entry's output tags checked against
    /// them: the background or bodies, never both nor neither. In init_from_image(), once the tag
    /// maps hold the output tags.
    void init_overlays();

    /// Label the input complex: the union of the complexes of Parameters::offsets, each entry's
    /// vertices carrying its index (VertexExtra::offset). An entry's complex is its selection S
    /// (label_offset()) for Out, and S's boundary (boundary_of_labels()) for In and Both. Drops an
    /// In entry whose S has no cells, with a warning; then refuses two selections that share a
    /// cell, or a vertex inside an In or Both selection; entries that share a vertex touch
    /// (m_shared_vertex_entries, m_entry_complex, m_open_touch).
    void label_input_complex();
    /// Label entry k's selection alone (label 1) on cleared labels: the closure of the simplices
    /// its expression holds for, each simplex read with its own tags and those of the simplices
    /// containing it. Sets m_singlebody and m_single_tag for that entry.
    void label_offset(size_t k);
    /// The boundary of the labelled complex K (label != 0), by current ids: K's faces between a
    /// cell of K and one outside it or the outside of the mesh, K's faces, edges and vertices in
    /// no larger simplex of K, and the edges and vertices of those faces and edges. Sized to the
    /// capacities.
    struct BoundaryFlags
    {
        std::vector<char> face, edge, vertex;
    };
    BoundaryFlags boundary_of_labels() const;

    /// check if the input complex is empty. Only valid after calling init_from_image(...).
    bool empty_input_complex();

    /**
     * @brief Build the input complex's BVH and keep the extraction the potential needs, and
     * number the complex's connected pieces; for offset_field "euclidean", build
     * m_input_complex_envelope from the extraction. Must be called after init_from_image(...) and
     * label_input_complex().
     */
    void init_input_complex_bvh();

    /// Build the smooth offset potential from the extraction init_input_complex_bvh() kept.
    void init_offset_potential();

    /// The exact band integral, m_band_exact, on the input triangles (m_phi_V, m_phi_F,
    /// m_phi_F_inner, m_input_complex_envelope), built only where something reads it: the band
    /// rules "exact", "front_flux" and "exact_swept" (with its value table and the bisector
    /// search), "surface" with a label clean-up, settle_mark "max", DEBUG_output.
    /// init_offset_potential() calls it.
    void init_band_exact();

    /// The input complex as Phi's primitives: the BOUNDARY triangles of the label-1 tet region
    /// plus the complex's isolated triangles, every edge of those triangles plus the complex's
    /// wires, and its isolated points. Filled by init_input_complex_bvh().
    MatrixXd m_phi_V;
    MatrixXi m_phi_E;
    MatrixXi m_phi_F;
    /// Per row of m_phi_F: the sign of orient3d(a, b, c, x) for x in the input solid it bounds (+1:
    /// the row's normal (b - a) x (c - a) points out of the solid): the label-1 cells for an Out
    /// entry, the selection's cells for an In entry, whose complex is their boundary; 0 for a
    /// triangle that bounds no solid (a sheet, a Both entry). The exact rule's offset side
    /// (ExactBandIntegral) and the inside test of the distance read it.
    std::vector<int8_t> m_phi_F_inner;
    std::vector<int> m_phi_P;

    /// label connected simplicial complex components (simplices labelled 1 or 2)
    size_t flood_fill();

    //// overriden splits/invariants
    bool split_edge_before(const Tuple& t) override;
    bool split_edge_after(const Tuple& t) override;
    bool split_face_before(const Tuple& t) override;
    bool split_face_after(const Tuple& t) override;
    bool split_tet_before(const Tuple& t) override;
    bool split_tet_after(const Tuple& t) override;
    bool invariants(const std::vector<Tuple>& tets) override;
    //// overriden splits/invariants

    /// Construction, start to finish, on the input mesh as given: the simplicial embedding,
    /// marching_tets(), the re-embedding and the offset tagging. The optimization is
    /// optimize_offset(), which the driver calls afterwards.
    void construct_offset(const std::filesystem::path& output_file);

    /// Marching tets: every edge with one endpoint in the input complex (label 1/2) and the
    /// other in the background (label 0) is split -- where d(x) = target_distance along the edge,
    /// or under construction_mode's fallback at half the maximum marchable distance or at the
    /// midpoint (see edge_split_sphere_trace()) -- and afterwards every background tet
    /// still touching a complex frontier vertex (the split-off halves) becomes the band
    /// (label 2).
    void marching_tets();

    /// repulsion_smoothing_passes and repulsion_rounds (see the spec): between the simplicial
    /// embedding and marching_tets(), smoothing passes and then rounds of the loop's operations
    /// that push the outer ends of the marched edges out to 2 x target_distance, stopping once
    /// every outer end is beyond target_distance + front_conv.
    void repulsion_smoothing();
    /// Every construction label (vertex, edge, face, tet) back to 0, then label_input_complex():
    /// the input complex from the region tags, which the operations carry.
    void relabel_input_complex();

    //// simplicial embedding stuff
    bool is_simplicially_embedded() const;
    bool tet_is_simp_emb(const Tuple& t) const;
    void simplicial_embedding();
    //// simplicial embedding stuff

    /// update 'tags' data for tets in the offset region (tets labelled 2), and on the faces it
    /// covers (both tets band, the input complex's own faces excepted) the face tags and the sheet
    /// group, by the same rule: each gives way unless the face is protected (its own tags satisfy
    /// protected_tags) and the expression names it.
    void set_offset_tet_tags();
    /**
     * @brief After set_offset_tet_tags(): a tracked face stays tracked iff it still passes the
     * load-time rule (face_is_tag_boundary()) or is the input complex's (below); any other is
     * untracked as a face that never was (SurfaceTagAttributes::reset()): no flag, and none of
     * the labels assign_face_labels() gave it, which a collapse would unite into the tracked face
     * it merges it with (SurfaceTagAttributes::merge() takes the union, tracked or not).
     *
     * The retagging writes tags, not tracking flags, so a region boundary the band covers --
     * another region's surface with band cells on both sides, one tag set now, as tag_1's surface
     * next to the complex where the band takes tag_1's cells, or a face-tagged surface whose tag
     * gave way there -- kept its flag: a surface inside the band that bounds nothing, which the
     * operations would keep and the loop would hold where it was, every tracked face being held
     * (face_is_held()). A protected cell is never the band's (marching_tets()); a protected face
     * the band covers keeps the face tags or sheet group protected_tags names, so such a boundary
     * still carries its input and stays tracked. A face of the input complex (label 1) is never
     * untracked, as set_offset_tet_tags() never clears one: with output_tags naming the
     * selection's own tag the complex and the band carry one tag set, and the complex's boundary
     * stays tracked and held.
     *
     * Only clears: the faces' flags and labels, and m_is_on_region of a corner left on no tracked
     * face (a vertex of a curve complex the band surrounds). The front, whose two sides can carry
     * one tag set (output_tags naming a tag already beyond it, or none), is tracked again
     * from the cell labels by label_offset_boundary(). The envelopes built before the march
     * (build_envelopes()) still hold the untracked faces' geometry, which does no harm: an envelope
     * refuses only what leaves it, so the extra triangles only let a held face of those labels
     * within eps of where the covered part was. The 2D twin has no such step: its final pass
     * rebuilds its tubes from the tags (build_boundary_envelopes()).
     */
    void untrack_covered_boundaries();
    /// Whether held face `f` still bounds two regions: the regions of its two cells differ -- a
    /// cell's regions are its tags, a band cell's its protected tags alone, the band's own tags
    /// having replaced the rest -- or it carries a sheet or a face tag. The wall bounds none.
    /// untrack_covered_boundaries()' rule for region faces; at load (no band) it is
    /// face_is_tag_boundary()'s.
    bool face_bounds_regions(const Tuple& f) const;
    /// Untracks the region faces among `faces` that no longer bound two regions
    /// (face_bounds_regions()), the input complex's excepted, and refreshes their corners' region
    /// and surface flags and their edges' order-2 tags; returns how many. Over every face after a
    /// flip pass (untrack_covered_boundaries()), and over each flipped cell's faces at the flip
    /// (label_cleanup()), so a held face is never stale between the two.
    size_t untrack_unbounding(
        const std::vector<Tuple>& faces,
        size_t* n_off = nullptr,
        size_t* n_order2 = nullptr);
    /// The faces the band covers (band cells on both sides), not of the input complex: their face
    /// tags and the sheet group give way unless protected_tags keeps them. set_offset_tet_tags()'s
    /// rule, also run by label growth after each flip pass, before untrack_covered_boundaries(),
    /// since a flip covers faces as the construction does.
    void release_covered_face_tags();

    /// Whether the front is a manifold surface: the boundary of the closed offset region (cells
    /// labelled 1 or 2) less its faces on the input complex, which may be non-manifold (see the
    /// definition).
    bool offset_is_manifold();

    //// output stuff
    /// Sample the potential on the plane through the box centre normal to its shortest extent
    /// and write it as <path>_phi.vtu, n x n samples. See phi_grid_resolution; 0 disables.
    void write_phi_grid(const std::string& path, int n) const;

    void write_input_complex(const std::string& path);
    /// <path>{,_surf,_off,_edge}.vtu, now: write_vtu_frame(gather_vtu_frame(path)). `result`:
    /// the final mesh, its annotations trimmed (write_vtu_frame()); otherwise a debug frame.
    void write_vtu(const std::string& path, MeshMap* output = nullptr, bool result = false);
    /**
     * @brief Everything write_vtu() writes, as arrays: the mesh is read once, by
     * gather_vtu_frame(), and write_vtu_frame() reads this and nothing else -- so a debug frame's
     * encoding and writing can run on another thread while the loop goes on (write_debug_frame()).
     * Point arrays are vert_capacity() rows, indexed by vid; see gather_vtu_frame() for what
     * each field is. tags[i] is named tag_names[i]; the last entry of tags is offset_tag.
     */
    /// Labels already named in the log's [frames] legend (held_by).
    mutable std::set<size_t> m_frame_label_bits_logged;
    struct VtuFrame
    {
        std::string path;
        MatrixXd V;
        MatrixXi T, F_in, F_off, E;
        // per held (_surf) face: the sum of 2^label over its labels, the envelope that holds it
        VectorXd held_by;
        // per cell
        VectorXd amips, tet_e, amips_term, band_term, band_gap, plastic;
        std::vector<MatrixXd> tags;
        std::vector<std::string> tag_names;
        // per vertex
        VectorXd labels, order, vid, sizing;
        VectorXd in_dist, dist_ratio, front_err, front_change;
        // the _off file's: per offset face, and the ring measure per vertex
        VectorXd f_err, f_len, f_inside, f_outside, f_fold, f_field_turned, f_field_angle,
            f_dihedral, ring;
        // the _stencil file's: one point per stencil point of every offset face (S, a vertex
        // cell each in S_cells), and its fields
        MatrixXd S;
        MatrixXi S_cells;
        VectorXd s_err, s_over, s_signed, s_dist_ratio, s_sq, s_face, s_point;
    };
    /// The mesh's part of write_vtu(): every array of the four files. Does not change the mesh
    /// (the band-region map it re-derives is put back).
    VtuFrame gather_vtu_frame(const std::string& path);
    /// The files' part: paraviewo encodes and writes `frame`, nothing else is read. A debug
    /// frame carries every field; a `result` only the tags, the data fields and two annotations.
    /// Logs each file once written (for a debug frame, on the writer thread); none into `output`.
    static void
    write_vtu_frame(const VtuFrame& frame, MeshMap* output = nullptr, bool result = false);
    //// output stuff

private:
    /**
     * @note for all split caches, simplex attributes are inherited from the simplex (of same or
     * higher order) they are 'borne' out of
     */

    struct EdgeSplitCache
    {
        size_t v1_id;
        size_t v2_id;
        Vector3d new_v_pos;
        VertexExtra new_v_extra;
        // Where on the edge: `split_fraction` of the way from `split_from` (an end) to the other
        // end, exactly; new_v_pos is the double the march computed for it.
        size_t split_from;
        Rational split_fraction;

        bool is_edge_on_region = false;
        bool is_edge_on_offset = false;
        bool is_edge_open_boundary = false;

        std::vector<std::pair<FaceAttributes, std::array<size_t, 3>>> changed_faces;

        // cache edge attributes
        EdgeAttributes split_e;
        std::map<size_t, EdgeAttributes> internal_e;
        std::map<simplex::Edge, EdgeAttributes> external_e; // edge is boundary edge (not link)
        std::map<simplex::Edge, EdgeAttributes> link_e; // link edge around splitted edge

        // cache face attributes
        std::map<size_t, FaceSnapshot> split_f; // splitted faces
        std::map<simplex::Edge, FaceSnapshot> internal_f; // new faces created by split
        std::map<std::pair<simplex::Edge, size_t>, FaceSnapshot>
            external_f; // closed star boundary faces of splitted edge

        // cache tet attributes
        std::map<simplex::Edge, TetAttributes> tets;

        // the feature and order-2 edge tags (marching_split_edge_before())
        std::map<std::array<size_t, 2>, FeatureEdgeAttributes> feature_edges;
        FeatureEdgeAttributes split_edge_tags;
    };
    wmtk::threading::enumerable_thread_specific<EdgeSplitCache> edge_split_cache;

    struct FaceSplitCache
    {
        size_t v1_id;
        size_t v2_id;
        size_t v3_id;
        std::map<simplex::Edge, EdgeAttributes> existing_e;
        std::map<simplex::Face, FaceSnapshot> existing_f;
        int splitf_label;
        FaceSnapshot split_f; ///< the split face, for its three pieces
        bool splitf_on_region = false; ///< face_is_region() of the split face
        std::map<size_t, TetAttributes> tets;
    };
    wmtk::threading::enumerable_thread_specific<FaceSplitCache> face_split_cache;

    struct TetSplitCache
    {
        std::array<size_t, 4> v_ids;
        std::map<simplex::Edge, EdgeAttributes> existing_e;
        std::map<simplex::Face, FaceSnapshot> existing_f;
        TetAttributes tet;
    };
    wmtk::threading::enumerable_thread_specific<TetSplitCache> tet_split_cache;

    /// INTERIOR swaps only: the ring must be homogeneous in tag and in construction label, and
    /// the single value of each is captured for swap_after_cells() to stamp on the new cells. A
    /// ring that is not homogeneous has a region boundary or the offset surface running through
    /// it, and an interior swap would move that boundary.
    ///
    /// DO NOT call this on the surface path. A face is on the offset surface exactly when one
    /// incident cell is band and the other is not (cell_is_offset_band: label == 2), so the ring
    /// around a surface-flip edge ALWAYS spans two labels and this always refuses -- which is
    /// what made every offset-surface flip impossible until 2026-09-17. The surface path uses
    /// swap_capture_surface_sides() instead.
    bool swap_capture_tag(const std::vector<size_t>& tids);
    /// The tag swap_after_cells writes onto the tets an INTERIOR swap created, chosen in `before`.
    wmtk::threading::enumerable_thread_specific<CellTag> m_swap_tag;
    /// The construction label shared by every cell of an interior swap's ring, captured alongside.
    wmtk::threading::enumerable_thread_specific<int> m_swap_label;

    /// SURFACE flips: the two old surface faces split the edge ring into two arcs, each
    /// homogeneous in tag and label, and the flip keeps both -- it only moves the diagonal
    /// between them. A ring vertex strictly inside an arc identifies that arc's side; the flip's
    /// four named vertices a, b, c, d do not, because a and b are the flipped edge and c and d
    /// sit on the interface between the arcs. So each remaining ring vertex is mapped to the
    /// (tag, label) of the cells it belongs to, and swap_after_cells() stamps each new cell from
    /// a ring vertex it contains. Mirrors SimWildMesh::swap_before_surface(), which solves the
    /// same problem for its tags; the offsets carry a construction label too, so both travel.
    ///
    /// Refuses only when one ring vertex is seen with two different sides, which is a genuinely
    /// inconsistent neighbourhood rather than the ordinary two-sided ring.
    struct SwapSurfaceSides
    {
        std::map<size_t, std::pair<CellTag, int>> by_vertex;
        /// a, b, c, d as prepare_surface_flip named them. The flip's net surface change is
        /// -(a,b,c) -(a,b,d) +(a,c,d) +(b,c,d), so these four are exactly the vertices whose
        /// membership it can change, and swap_after_cells() refreshes them.
        std::array<size_t, 4> abcd{};
        /// [flip funnel]: this flip is a flip of the offset surface. Read at each later stage to
        /// follow the flip through. Cleared at the top of swap_before_surface() and of
        /// swap_before_interior(), so none of these fields outlives its flip.
        bool worthwhile = false;
        /// [flip funnel]: the case search's score of the current cells (op_case 0), which every
        /// scored case of this flip has to beat. Written by swap_edge_44_energy() /
        /// swap_edge_56_energy().
        double case0_energy = 0.0;
        /// [flip funnel]: set the first time swap_edge_44_energy() / swap_edge_56_energy() is
        /// asked to score a CANDIDATE case (op_case >= 1) for this flip, so the funnel counts
        /// flips for which the base found at least one retetrahedralization that survives
        /// swap_edge_*_accept_case(), not cases. Never set for a 3-2, which has no case search.
        bool saw_case = false;
        /// tids.size() as swap_before_surface() saw it: 3, 4 or 5, i.e. which swap this is.
        int kind = 0;
        /// The two faces the flip replaces are faces of the input complex (label 1), and whether
        /// either lies on the envelope surface group (FaceExtra::on_sheet): what
        /// swap_after_cells() gives the two new faces, which face_extra_assign() resets. Set by
        /// swap_before_surface().
        bool on_complex = false;
        bool on_sheet = false;
    };
    bool swap_capture_surface_sides(
        const std::vector<size_t>& tids,
        size_t a,
        size_t b,
        size_t c,
        size_t d);
    wmtk::threading::enumerable_thread_specific<SwapSurfaceSides> m_swap_sides;
    /**
     * @brief The swap energy rule's before half, per thread: the sum of tet_energy() over the
     * cells the swap replaces. swap_before_interior() and swap_before_surface() take it,
     * swap_after_cells(), the case search (swap_edge_44_energy()) and the face swap's gate
     * (swap_face_before()) compare against it. The cells outside the ring keep their corners and
     * labels, so their energy, and are in neither sum.
     */
    mutable wmtk::threading::enumerable_thread_specific<double> m_swap_energy_before;
    /// use_rest_pose: operations decided by plastic_tie() -- swaps refused outright, collapses
    /// passed by the energy rule. Per group, for the [band volume energy] line.
    mutable std::atomic<int> m_plastic_tie_swap{0}, m_plastic_tie_collapse{0};
    /**
     * @brief The swap in flight on this thread, as candidate_energy() and the sanity check read it
     * (see tet_energy(), CANDIDATE CELLS). Filled by swap_record_fill(), which
     * swap_before_interior() and swap_before_surface() call once they have accepted the ring -- in
     * the engine's swap_edge_before(), swap_edge_44_before() and swap_edge_56_before(), all of
     * which run before the connectivity changes and so before the 4-4 / 5-6 case search, and in
     * swap_face_before() before its gate. Cleared at the top of both hooks, so no record outlives
     * its swap into the next one on the thread. A 3-2 has no case search and no gate and gets no
     * record.
     */
    struct SwapRecord
    {
        /// perform_sanity_checks: the score the case search or the face gate gave the
        /// configuration the engine commits -- for a 4-4 / 5-6 the lowest candidate score, since
        /// the engine takes the strictly lowest and does not say which; for a face swap the sum
        /// over its three cells. swap_after_cells() compares it with the sum of tet_energy() over
        /// the cells it gets. Not set for a 3-2, which scores nothing before it exists.
        bool scored = false;
        double scored_energy = std::numeric_limits<double>::max();
        /// Whether the swap is a surface flip: a candidate's label is the ring's for an interior
        /// swap and a side of the flip for a flip (candidate_energy()).
        bool flip = false;
        /// The swap's band term cancels (band_term_cancels(), every swap kind): the before-sum,
        /// the candidates and the after-sum leave it out.
        bool band_cancels = false;
        /// "exact_swept": the band cells the swap replaces and their pieces (place_piece()), read
        /// before it (swap_swept_change()).
        std::vector<std::array<size_t, 4>> old_band;
        std::vector<int> old_piece;
        void clear()
        {
            flip = false;
            band_cancels = false;
            old_band.clear();
            old_piece.clear();
            scored = false;
            scored_energy = std::numeric_limits<double>::max();
        }
    };
    mutable wmtk::threading::enumerable_thread_specific<SwapRecord> m_swap_record;
    /// A fresh record for the swap in flight; `flip` for a surface flip, whose sides
    /// swap_capture_surface_sides() has captured first. See SwapRecord.
    void swap_record_fill(bool flip);
    /// perform_sanity_checks, from swap_after_cells() once the new cells are labelled: the
    /// record's scored_energy against tet_energy_sum(tids), counted in m_swap_scoring_*.
    void swap_scoring_check(const std::vector<size_t>& tids, double after);

public:
    // substructure functions

    bool is_order_2_edge(const Tuple& e) const;
    bool is_order_2_edge(const std::array<size_t, 2>& e) const;

    bool vertex_is_on_surface(const size_t vid) const override;

    bool face_is_on_surface(const size_t fid) const override;

    size_t get_order_of_vertex(const size_t vid) const override;
    /// Compute the vertex order for every vertex.
    void init_vertex_order();

private: // helpers
    /// sort edge simplices in place by decreasing edge length
    void sort_edges_by_length(std::vector<simplex::Edge>& edges)
    {
        std::sort(
            edges.begin(),
            edges.end(),
            [this](const simplex::Edge& e1, const simplex::Edge& e2) {
                double len1 = (m_vertex_attribute[e1.vertices()[0]].m_posf -
                               m_vertex_attribute[e1.vertices()[1]].m_posf)
                                  .norm();
                double len2 = (m_vertex_attribute[e2.vertices()[0]].m_posf -
                               m_vertex_attribute[e2.vertices()[1]].m_posf)
                                  .norm();
                return len1 > len2;
            });
    }

public: // helpers
    /// all one-ring vertices through input simplices (labelled 1 or 2)
    std::vector<size_t> connected_components_helper(const size_t& v_id)
    {
        auto onering_v_ids = get_one_ring_vids_for_vertex(v_id);
        std::vector<size_t> ret_v_ids;
        for (const size_t& other_v_id : onering_v_ids) {
            size_t e_id = tuple_from_edge({{v_id, other_v_id}}).eid(*this);
            if (m_edge_attribute[e_id].label != 0) { // edge labelled 1 or 2
                ret_v_ids.push_back(other_v_id);
            }
        }
        return ret_v_ids;
    }
};


} // namespace wmtk::components::topological_offset
