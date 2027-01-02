#pragma once

#include <wmtk/OptimizerParameters.h>
#include <wmtk/RationalPositions.h>
#include <wmtk/SurfaceTagAttributes.h>
#include <wmtk/TriMesh.h>
#include <wmtk/ExactPosition.hpp>
#include <wmtk/Types.hpp>
#include <wmtk/envelope/CompositeEnvelopes.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/optimization/SmoothVertex.hpp>
#include <wmtk/optimization/solver.hpp>
#include <wmtk/threading/enumerable_thread_specific.hpp>
#include <wmtk/utils/InputCover.hpp>
#include <wmtk/utils/SizingMesh.hpp>

#include <spdlog/fmt/bundled/format.h>
#include <polysolve/nonlinear/Problem.hpp>

#include <atomic>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <vector>

namespace wmtk {

/**
 * @brief What triwild and simwild's 2D mesh share.
 *
 * Seeded by MOVING triwild's implementation here, not by designing an abstraction: triwild is
 * the more heavily measured of the two, so the move leaves it byte-identical and confines any
 * output change to the commit where simwild adopts the base.
 *
 * The 3D counterpart is wmtk::TetOptimizerMesh. The two are deliberately NOT unified with each
 * other: the same algorithms at two dimensions, but written against different primitives, and
 * one shared copy would need the quality convention (2D stores AMIPS2D, 3D stores AMIPS^3) and
 * the stop condition (absolute energy vs per-cell relative quality) abstracted first. Two
 * readable copies beat one over-parameterized one.
 */
class TriOptimizerMesh : public wmtk::TriMesh, public wmtk::RationalPositions
{
public:
    struct VertexAttributes
    {
        Vector2d m_posf; // position as double
        /**
         * If a vertex cannot be rounded without inverting an incident face, the exact position
         * must be used. Once the vertex can be rounded to double precision, the rational
         * representation is obsolete.
         */
        bool m_is_rounded = false;

        bool m_is_on_surface = false;
        std::vector<int> on_bbox_faces;

        double m_sizing_scalar = 1;

        size_t partition_id = 0;

        /**
         * @name Exact position
         *
         * Stored only while it differs from m_posf; see ExactPosition. Read it with pos() (or
         * pos_coord_equals() for one coordinate); set it with set_pos() when it is a genuinely
         * exact value, or set_pos_to_posf() when it is m_posf -- a rounded vertex, or one
         * placed at a double position.
         * @{
         */
        Vector2r pos() const { return m_exact.value(m_posf); }
        bool pos_coord_equals(int k, const Rational& r) const
        {
            return m_exact.coord_equals(k, m_posf, r);
        }
        void set_pos(const Vector2r& p) { m_exact.store(p); }
        void set_pos_to_posf() { m_exact.clear(); }
        ExactPosition<Vector2r, Vector2d> m_exact;
        /** @} */

        VertexAttributes() {}
        VertexAttributes(const Vector2d& p)
            : m_posf(p)
            , m_is_rounded(true)
        {}
        VertexAttributes(const Vector2r& p)
            : m_posf(to_double(p))
        {
            set_pos(p);
        }
    };

    using EdgeAttributes = wmtk::SurfaceTagAttributes;

    struct FaceAttributes
    {
        double m_quality;
        double m_winding_number = 0;
        std::set<int64_t> tags;
        int part_id = -1;
    };

    using VertAttCol = AttributeCollection<VertexAttributes>;
    using EdgeAttCol = AttributeCollection<EdgeAttributes>;
    using FaceAttCol = AttributeCollection<FaceAttributes>;

    VertAttCol m_vertex_attribute;
    EdgeAttCol m_edge_attribute;

    /**
     * @brief The application set EdgeAttributes::m_orientation at insertion, so the tracked
     * curves carry the input's direction and the operations keep it. See
     * TetOptimizerMesh::m_tracks_orientation; this is the same thing one dimension down.
     */
    bool m_tracks_orientation = false;

    /// The tracked curves as oriented segments, each edge |m_orientation| times, in the input's
    /// direction. Edges whose segments cancel are left out.
    std::vector<std::array<size_t, 2>> oriented_tracked_edges() const;

    /**
     * @brief Vertices where the oriented tracked curves have a boundary (in minus out != 0),
     * each with that sum. Empty for closed input curves; the operations preserve it.
     */
    std::vector<std::pair<size_t, int>> tracked_curve_boundary() const;
    FaceAttCol m_face_attribute;

    /**
     * @brief What p_vertex_attrs points at, so a derived class can register more.
     *
     * VertexAttributes holds only what both 2D applications need. The feature-point ids are
     * registered through here only when there are feature points to anchor (see
     * enable_feature_point_tracking() and anchor_feature_points()), so a run without any
     * does not carry the field.
     */
    AttributeContainerGroup m_vertex_attr_group;

    /**
     * @brief What p_edge_attrs points at, so a derived class can register more.
     *
     * The 2D counterpart of wmtk::TetOptimizerMesh::m_face_attr_group. An application whose
     * edges carry data the shared operations know nothing about -- topological_offset labels
     * each edge by which part of the construction produced it -- registers a second collection
     * here, and it is resized, protected and rolled back with the shared one.
     *
     * Note what this does NOT do: the shared operations propagate edge data by copying
     * SurfaceTagAttributes values around (the split and collapse caches, the swap cache), and
     * they only ever see their own collection. Anything registered here survives the mesh
     * changing shape, but its values are the registering application's to maintain.
     */
    AttributeContainerGroup m_edge_attr_group;

    /**
     * @brief What p_face_attrs points at, so a derived class can register more.
     *
     * Unlike the 3D mesh, whose cell attributes are per-application, the 2D base owns a
     * concrete FaceAttributes -- so a derived class that needs an extra per-face field cannot
     * add it there and registers a second collection here instead. Same caveat as the edge
     * group: the shared operations propagate face data by copying FaceAttributes values
     * around and never see this, so its values are the registering application's to maintain.
     */
    AttributeContainerGroup m_face_attr_group;

    /**
     * @brief The sentinel get_quality returns for a face AMIPS2D cannot score.
     *
     * Not an energy: a positively oriented triangle whose area is too small for AMIPS, or one
     * that produces inf/nan, gets this instead. Unlike the 3D mesh this stores AMIPS2D
     * directly, so it surfaces in the logs verbatim as 1e+50. 1e50 rather than double::max
     * because every downstream ratio must stay finite.
     */
    static constexpr double MAX_ENERGY = 1e50;

    /// Only the fields shared by all three applications; each derived class keeps a typed
    /// reference to its own Parameters for the rest.
    OptimizerParameters& m_params;

    std::shared_ptr<Envelope> m_envelope;
    double m_envelope_eps = -1;

    /**
     * @brief One envelope per input, and each tracked segment held to those of its input set
     * (EdgeAttributes::labels()); m_envelope stays their union. The 2D twin of the per-input
     * envelopes of tetwild and simwild 3D.
     *
     * What an input is, is the application's: triwild's are its input curve files, simwild's its
     * labels (an input kept as a curve, and the region of each triangle tag). Built by
     * init_input_envelopes(). Empty by default, and then every segment is held to m_envelope, as
     * it was before triwild moved these here.
     */
    wmtk::InputEnvelopes m_input_envelopes;

    /**
     * @brief (Re)build m_input_envelopes, at `eps` and with predicate `exact`: member i around
     * the rows of the curves (V, E) whose E_sets entry has bit i, else -- for an input no row
     * carries, or for every input when E_sets is not one entry per row of E -- around the
     * tracked segments carrying bit i. Null for an input neither has.
     *
     * Each member keeps only its own vertices, numbered in first use along the rows: an
     * envelope keeps a copy of the vertices it is given. That is triwild's builder, moved here
     * unchanged; the fallback to the tracked segments is simwild 3D's (SimWildMesh's label
     * envelopes), for a label whose input curves are not known, as when the envelope was
     * given or rebuilt from the mesh.
     */
    void init_input_envelopes(
        const std::vector<Vector2d>& V,
        const std::vector<Vector2i>& E,
        const std::vector<LabelIds>& E_sets,
        double eps,
        bool exact);

    /**
     * @brief Throws unless the mesh fills its box: every boundary edge (no triangle across) an
     * edge of the box (m_is_bbox_fs >= 0) and untracked, naming the count of each kind found
     * otherwise. `who` names the run in the message. Call after init, with the tracked edges and
     * the box flags set.
     *
     * The 2D twin of TetOptimizerMesh::require_box_boundary(), which states the rule. Measured
     * here on two filtered unit squares held by their envelopes: a collapse left an edge 0.5 off
     * its square (collapse_edge_before() checks a merged tracked edge in the triangle beyond it,
     * and a boundary edge has none). Until 2026-11 triwild's tagged route kept its own copy.
     */
    void require_box_boundary(const std::string& who) const;

    /**
     * @name A reference held to
     *
     * The 2D twin of TetOptimizerMesh's, which states the guarantee: an `envelope` input that is
     * a labelled reference, the first component's input, held to by the run it is given to,
     * simwild's and triwild's tagged routes alike -- m_envelope and m_input_envelopes built around
     * its segments of this mesh's labels (io::held_rows()), the curve-end anchors around its
     * curve points (set_input_curve_points()), never around the mesh received. Moved here from
     * SimWildMeshTri (2026-11) for triwild's tagged route, unchanged.
     * @{
     */
    /// Set by the application before init, with the envelopes built around the reference.
    bool m_has_reference = false;
    /// The reference's input points, each with the labels of this mesh's input points it carries
    /// (bit j: m_point_names[j]): the 2D twin of TetOptimizerMesh::ReferencePoints, which says
    /// what anchor_feature_points() does with them. Set by the application before init, by
    /// set_reference_points().
    struct ReferencePoints
    {
        std::vector<Vector2d> V;
        std::vector<LabelIds> labels;
    };
    std::optional<ReferencePoints> m_reference_points;
    /// Set m_reference_points from the reference's points `P` (rows, x y) and their labels.
    void set_reference_points(const MatrixXd& P, const std::vector<LabelIds>& labels);
    /// The label of bit `bit` of an edge's input set, as the output names it; the application's,
    /// for the reference checks to name a label by.
    virtual std::string label_name(size_t bit) const;
    /// Throws for the labels the held edges carry that none of `reference_labels` (one per
    /// segment of the reference held to) has, naming them.
    void require_reference_edge_labels(const std::vector<LabelIds>& reference_labels) const;
    /// Before an optimization: throws unless every held edge lies in the envelopes of its labels,
    /// naming each label with edges outside, their number, and the eps (m_envelope_eps).
    void check_reference_containment() const;
    /** @} */

    /// Scale factors putting AMIPS (dimensionless) and the envelope energy (a squared
    /// distance) on a comparable footing.
    double m_s_amips = -1;
    double m_s_envelope = -1;

    wmtk::threading::enumerable_thread_specific<std::unique_ptr<polysolve::nonlinear::Solver>>
        m_solver;

    /// Why smoothing attempts were refused, reported once per pass.
    optimization::SmoothRejectCounters m_smooth_rejects;

    bool m_collapse_limit_length = true;
    int m_debug_print_counter = 0;
    /// WHICH PASS THE NEXT DEBUG FRAME BELONGS TO, e.g. "split", "smooth", "collapse-skipped"
    /// (a group whose op count was 0 still writes its checkpoint frame). Set by every writer
    /// before it writes, so an application that renames frames (the 2D offset) can carry the
    /// pass name into the file name; the base's own "debug_<N>" names are unchanged.
    std::string m_debug_pass_name;

    size_t m_tags_count = 0;
    std::map<int64_t, std::string> m_tag_id_to_name;
    std::map<std::string, int64_t> m_tag_name_to_id;
    /// The tags that are overlays (simwild's overlay_tags): laid over the background or a body,
    /// so that a cell with no tag but overlays is the background.
    std::set<int64_t> m_overlay_tag_ids;

    /**
     * @name Feature-point anchors
     *
     * A feature point is a 0-dimensional feature of the tracked curves: an open polyline's
     * endpoint, a junction, or an input free point, as the application decides. Each anchor
     * vertex names WHICH feature it stands for, not merely that it stands for one -- the
     * deliberate difference from tetwild's open-boundary vertex flag (now its order2 edge tags).
     *
     * That difference is the whole point. tetwild asks "is the survivor inside the envelope of
     * the boundary?", a containment question, and in 3D a boundary is a curve with many edges
     * so collapsing one shortens it rather than deleting it. In 2D the feature is a single
     * point, and a containment test passes trivially when one endpoint is collapsed onto
     * another -- the target IS a feature point, distance zero -- while the first endpoint
     * quietly stops being represented. Preserving features is a COVERAGE property, so the
     * constraint has to bind a vertex to a specific point.
     *
     * Opt-in: enable_feature_point_tracking() registers the per-vertex ids and has the shared
     * operations maintain and enforce them. A split vertex stands for no feature, and a collapse
     * survivor that stands for none takes over the collapsed vertex's; a collapse that would
     * leave a feature further than its radius from every vertex is refused
     * (collapse_breaks_feature_point(), counted in m_feature_rejects), and smoothing may move an
     * anchor vertex only inside its ball (the default smoothing_position_is_allowed()). No
     * switch turns the holding off, as none does for the curves; until 2026-10 triwild had one,
     * preserve_feature_points, kept to reproduce the behaviour before the anchors.
     *
     * Which vertices are anchored is read off the tracked curves, by anchor_feature_points();
     * the application adds only its input points, which no curve marks. Lifted from triwild;
     * the 3D twin is TetOptimizerMesh's block of the same name.
     * @{
     */
    /// A vertex that stands for no feature point. See FeaturePointAttributes.
    static constexpr size_t NO_FEATURE_POINT = std::numeric_limits<size_t>::max();
    struct FeaturePointAttributes
    {
        /// Index into m_feature_points, or NO_FEATURE_POINT.
        size_t m_feature_point_id = NO_FEATURE_POINT;
    };
    using FeaturePointAttCol = AttributeCollection<FeaturePointAttributes>;
    /// Registered with m_vertex_attr_group only once enable_feature_point_tracking() ran.
    FeaturePointAttCol m_feature_point_attribute;
    /**
     * Anchor positions, indexed by FeaturePointAttributes::m_feature_point_id. A vertex
     * carrying feature f may never end up further than m_feature_point_radius[f] from
     * m_feature_points[f].
     * Since the anchor never moves, no spatial index is required: the id is a direct lookup.
     */
    std::vector<Vector2d> m_feature_points;
    /**
     * Radius of each anchor's ball, beside m_feature_points: per anchor, because each kind of
     * feature has its own radius (see anchor_feature_points()).
     *
     * A separate quantity from m_envelope_eps, though both apps' defaults make them equal: the
     * envelope bounds how far the CURVE may deviate, this bounds how far a SURVIVOR VERTEX may
     * sit from an anchor, so tying them means a tighter envelope silently tightens feature
     * retention by the same factor. Measured on triwild20k 189017 at eps_rel 1e-4, a 10x
     * wider ball cut collapse refusals 75270 -> 61666 and delayed the mesh blow-up by two
     * iterations. That was not enough to fix that model on its own -- the collapse length
     * gate was the real cause.
     */
    std::vector<double> m_feature_point_radius;
    /// The input points' labels: the 2D twin of TetOptimizerMesh::m_point_names,
    /// m_input_point_labels and m_feature_point_inputs.
    std::vector<std::string> m_point_names;
    std::vector<int> m_input_point_labels;
    std::vector<LabelIds> m_feature_point_inputs;
    /// Whether the shared operations maintain and enforce the anchors
    /// (enable_feature_point_tracking()).
    bool m_track_feature_points = false;
    /// Collapses refused because they would drop or displace a feature point, in the current
    /// collapse pass. Diagnostic; reported at the end of the pass when nonzero.
    std::atomic<size_t> m_feature_rejects = 0;
    /// Collapses refused under preserve_topology because they would move a vertex of a tracked
    /// curve off it (collapse_edge_before()), in the current collapse pass. Diagnostic, as
    /// m_feature_rejects.
    std::atomic<size_t> m_off_curve_rejects = 0;

    /**
     * @brief True while a pass of the shared operations runs.
     *
     * Set, and restored on exit or throw, by the two drivers every such pass goes through:
     * run_pass() (utils/RunPass.cpp) and the colored smoothing sweep
     * (utils::smooth_classes_checked). No existing state says this: the attribute collections'
     * protect flag is per thread and per operation, so it is false between two operations of a
     * pass and on every thread not running one. Only the calls that register a collection read
     * it; see throw_if_in_operation_pass().
     */
    bool m_in_operation_pass = false;
    /**
     * Registering a collection resizes it, which reallocates the storage under the pass's
     * readers, and an operation already in flight has not protected it -- nothing fails at the
     * call, the corruption shows up later. Thrown, not asserted: release builds compile
     * asserts out.
     */
    void throw_if_in_operation_pass(const char* call) const
    {
        if (m_in_operation_pass) {
            log_and_throw_error(
                "{}() called while an operation pass runs; call it before or after the pass.",
                call);
        }
    }
    /**
     * @brief Turn on feature-point tracking.
     *
     * Valid before or after init(), not during an operation pass (it throws then; see
     * throw_if_in_operation_pass()). Before init() the storage is empty and the resize is a no-op;
     * init() sizes the ids with the rest of m_vertex_attr_group. After init() the resize brings
     * them to what init() and every capacity growth size vertex collections to,
     * vert_storage_capacity(), with every vertex NO_FEATURE_POINT; the application then anchors
     * what it needs. Late enabling is supported because an application may learn only from the
     * built mesh whether its input has feature points, and enabling it for every input would make
     * every operation cache and restore anchors it does not have. Idempotent.
     */
    void enable_feature_point_tracking()
    {
        throw_if_in_operation_pass("enable_feature_point_tracking");
        if (!m_track_feature_points) {
            m_vertex_attr_group.add(&m_feature_point_attribute);
            m_feature_point_attribute.resize(vert_storage_capacity());
        }
        m_track_feature_points = true;
    }

    /**
     * @brief Does the application anchor a vertex with `n_segments` tracked segments?
     *
     * The 2D twin of TetOptimizerMesh::holds_order2_edge(): a vertex with 1 tracked segment
     * (where a curve ends) or 3 and more (where three or more meet) is an order-2 vertex, and
     * anchor_feature_points() anchors those this rule holds. The default holds both; simwild
     * keeps it, its junctions being where the regions it was given meet. triwild holds the
     * ends only, and its override says why.
     *
     * The count alone. Every application also anchors a vertex where one input's curve ends,
     * whatever the count: some label on exactly one of its tracked segments
     * (some_label_on_one()). With 2 segments, where their labels differ -- an edge tag lying in a
     * region interface ends at a vertex with two tracked segments, as every vertex inside the
     * interface has, and until 2026-12 was free there.
     */
    virtual bool holds_order2_vertex(const size_t n_segments) const
    {
        return n_segments == 1 || n_segments >= 3;
    }

    /**
     * @brief Where the input's own curves end or three or more meet, as holds_order2_vertex()
     * holds them, or one input's curve ends (anchor_feature_points()): set when the envelopes are
     * built around the input (envelope_reference "input") and the curves inserted are not the input
     * -- a simplification ran, and without preserve_topology it merges junctions and curves passing
     * within its envelope.
     *
     * The 2D twin of TetOptimizerMesh::InputCurves, which says why. Set, anchor_feature_points()
     * centres the ball of an order-2 vertex on the nearest of these when one lies in it, and at
     * the vertex otherwise: a curve end the simplification made still erodes its curve, and the
     * input on it, if left free. Unset, the order-2 vertices as the insertion leaves them are
     * the input's. Set by the application before init, by set_input_curve_points().
     */
    std::optional<std::vector<Vector2d>> m_input_curve_points;
    /// Set m_input_curve_points from the input curves `V`, `E`, coincident vertices merged, each
    /// segment with its labels (`E_labels`, one per row of E; empty: none).
    void set_input_curve_points(
        const MatrixXd& V,
        const MatrixXi& E,
        const std::vector<LabelIds>& E_labels);

    /**
     * @brief Anchor vertex `vid` at its current position, in a ball of `radius`. A vertex
     * already anchored keeps its anchor, whose radius becomes the smaller of the two. Returns
     * whether a new anchor was made. Feature-point tracking must be on.
     */
    bool anchor_feature_point(size_t vid, double radius);
    /// The same, with the ball centred at `centre` rather than at the vertex.
    bool anchor_feature_point(size_t vid, double radius, const Vector2d& centre);

    /**
     * @brief Anchor the 0-dimensional features, after the tracked curves are final: every
     * order-2 vertex holds_order2_vertex() holds and every vertex where one input's curve ends
     * (some label on exactly one of its tracked segments), in a ball of `order2_radius`, and every
     * vertex of `input_point_vids`, in a ball of `feature_radius` (the smaller one for a vertex
     * that is both). Turns feature-point tracking on when there is something to anchor, so a
     * run without any pays no per-operation cost. At init only, as in 3D, whose
     * anchor_feature_points() says why an end a collapse makes needs no anchor. Returns the number
     * of anchors made.
     *
     * With m_input_curve_points set, an order-2 vertex is anchored only if one of the input's
     * own curve points lies in its ball, and the ball is centred on the nearest one. With
     * m_reference_points set, an input point's ball is centred on the nearest of the reference's
     * points of its label in it, and a point with none throws, as in 3D.
     */
    size_t anchor_feature_points(
        const std::vector<size_t>& input_point_vids,
        double order2_radius,
        double feature_radius);
    /// The 2D twin of TetOptimizerMesh::label_feature_points().
    void label_feature_points(const std::vector<size_t>& input_point_vids);

    /// True iff collapsing v1 into v2 would drop or displace a feature point. False when
    /// tracking is off.
    bool collapse_breaks_feature_point(const size_t v1_id, const size_t v2_id) const;

    /**
     * @brief May vertex `vid` sit at `p` as far as its anchor goes?
     *
     * False only when the vertex stands for a feature point and `p` is more than its radius
     * away from it. Smoothing is free to move a feature vertex inside that
     * ball -- it is a containment test, not a freeze, so the optimizer keeps the quality it
     * can get near features.
     */
    bool feature_point_ball_contains(const size_t vid, const Vector2d& p) const;

    /**
     * @brief {feature points still represented within their radius, total feature points}.
     *
     * The invariant the policy maintains, measured on the finished mesh rather than assumed
     * from the per-operation checks.
     */
    std::pair<size_t, size_t> feature_retention(double* worst_ratio = nullptr) const;
    /** @} */

    /**
     * @name The input held near the output (OptimizerParameters::two_sided_envelope).
     *
     * Every stretch of the input is held by one tracked segment of its input within eps of all of
     * it (utils::InputCover). An operation that moves or removes segments hands what they hold to
     * the ones it leaves at the vertex, and is refused if a part is farther than eps from all of
     * them. Registered, and paid for, only once cover_input() ran.
     * @{
     */
    /// Hold the curves (V, E), each segment once per label (`E_labels`, as many as E or none) and
    /// by tracked segments of that label; one without a label by any. A part already farther than
    /// eps from all of those is not held. What an earlier call held is dropped. Returns the lengths
    /// {held, not held}.
    std::pair<double, double> cover_input(
        const std::vector<Vector2d>& V,
        const std::vector<Vector2i>& E,
        const std::vector<LabelIds>& E_labels,
        double eps);
    /// {the length of the input held, how far the worst of it is from the segment that holds it, in
    /// eps}: what the operations keep, measured on the mesh as it is.
    std::pair<double, double> covered_input() const;
    /// Log covered_input(), as a warning if some of what cover_input() held is not any more.
    void report_covered_input() const;
    /// Whether the tracked segments at `vid`, where they are now, hold what they held; what one no
    /// longer does goes to another of them. Smoothing asks after a move. They hold what they did
    /// when it answers false.
    bool smoothing_covers_input(size_t vid);
    /** @} */

    explicit TriOptimizerMesh(OptimizerParameters& params)
        : m_params(params)
    {
        m_vertex_attr_group.add(&m_vertex_attribute);
        p_vertex_attrs = &m_vertex_attr_group;
        m_edge_attr_group.add(&m_edge_attribute);
        p_edge_attrs = &m_edge_attr_group;
        m_face_attr_group.add(&m_face_attribute);
        p_face_attrs = &m_face_attr_group;

        m_s_amips = 1.;
        /**
         * eps makes it such that the energy is relative to the envelope thickness. As it's a
         * squared energy, we need eps^2.
         */
        m_s_envelope = 1. / (m_params.eps * m_params.eps);
    }
    ~TriOptimizerMesh() override = default;

    size_t get_partition_id(const Tuple& loc) const
    {
        return m_vertex_attribute[loc.vid(*this)].partition_id;
    }
    void partition_mesh();
    void partition_mesh_morton();

    double get_length2(const Tuple& l) const;

    /**
     * @brief Orientation check, exact for the coordinates the vertices actually carry.
     *
     * Takes the floating path when all three vertices are rounded --
     * wmtk::utils::predicates::orient2d is exact for the doubles it is handed -- and the Rational
     * cross product otherwise. The rational branch exists because for an un-rounded vertex the
     * double is the wrong number, not because orient2d is imprecise.
     */
    bool is_inverted(const std::array<size_t, 3>& vs) const;
    bool is_inverted(const Tuple& loc) const;
    bool is_inverted(const size_t fid) const;
    /// Inversion check using only the double positions.
    bool is_inverted_f(const Tuple& loc) const;
    bool is_inverted_f(const size_t fid) const;

    double get_quality(const std::array<size_t, 3>& vs) const;
    double get_quality(const Tuple& loc) const;
    double get_quality(const size_t fid) const;

    std::tuple<double, double> get_max_avg_energy();

    /**
     * @brief Update the attributes of the mesh after an iteration of operations.
     *
     * This is necessary in SimWild to update the surface flags of edges and vertices as
     * operations might have collapsed away regions that are now no longer on the surface. In
     * TriWild, this is a no-op.
     */
    virtual void update_attributes() {}

    /**
     * @brief A target edge length that varies over the plane (a component's sizing_mesh), or
     * none. Set it with set_sizing_mesh(). Without one, nothing below runs.
     */
    std::shared_ptr<const SizingMesh> m_sizing_mesh;
    /// The sizing mesh's length at `p`: positive where it covers `p`, -1 where it does not or
    /// without one.
    double sizing_mesh_length(const Vector2d& p) const
    {
        return m_sizing_mesh ? (*m_sizing_mesh)(p) : -1;
    }
    /**
     * @brief Takes `sizing` (a Planar SizingMesh) and sets the sizing scalar of the vertices it
     * covers from it: apply_sizing_mesh(true). Before mesh_improvement().
     */
    void set_sizing_mesh(std::shared_ptr<const SizingMesh> sizing);
    /**
     * @brief The sizing scalar of each vertex the sizing mesh covers, length / l: `overwrite`
     * replaces it (set_sizing_mesh()); otherwise it may only lower it, which local_operations()
     * does after every pass, so the vertices a pass made (a split's midpoint takes the mean of its
     * ends') follow the field and a stuck refinement is kept. Vertices it does not cover keep
     * theirs. Virtual, so an application can combine the field with sizing of its own (simwild's
     * regions).
     */
    virtual void apply_sizing_mesh(bool overwrite);
    /// The length the coarsening pass holds at vertex `v` when bounded (coarsen_unbounded off):
    /// the sizing mesh's there, else `l`. Not the sizing scalar, the refinement the pass undoes.
    double coarsen_target_length(size_t v) const;
    /**
     * @brief OptimizerParameters::limit_collapse_length: whether collapsing v1 into v2 leaves an
     * edge longer than 4/3 of its target, the mean of its ends' (the sizing at v2 being the
     * smaller of the two, as collapse_edge_after() sets it). In the coarsening pass the target
     * is coarsen_target_length().
     */
    bool collapse_leaves_long_edge(size_t v1_id, size_t v2_id) const;
    /// The share of the edges longer than 4/3 of their target: the split pass's test, l times
    /// the mean sizing of the ends. 0 without edges.
    double long_edge_fraction() const;
    /**
     * @brief Whether the sizing mesh lets mesh_improvement() stop: without one, always; with one,
     * when the share of long edges (long_edge_fraction()) is within
     * OptimizerParameters::sizing_mesh_long_edge_tolerance, or no longer drops by a tenth from
     * the previous call. Called once per iteration that reached the energy target.
     */
    bool sizing_mesh_allows_stop();
    double m_prev_long_edge_fraction = std::numeric_limits<double>::infinity();

    /// Shared TriWild/SimWild outer optimization schedule.
    int m_iterations_used = 0;
    /// Whether a stuck refinement has already warned that its region sat at the sizing floor
    /// (utils::warn_if_sizing_at_floor()): once per run.
    bool m_warned_sizing_floor = false;
    void mesh_improvement(int max_its = 80);
    std::tuple<double, double> local_operations(
        const std::array<int, 4>& ops,
        bool collapse_limit_length = true);

    std::set<simplex::Edge> m_force_split_edges;
    size_t m_force_split_count = 0;
    std::unique_ptr<std::atomic<int>[]> m_high_valence_claim;
    size_t m_high_valence_claim_size = 0;
    std::atomic<size_t> m_high_valence_rejects = 0;

    /// Every pass grows the storage at its serial points -- between operations when serial,
    /// between rounds when parallel (see ExecutePass) -- so the optimizer only keeps a small
    /// slack instead of the preallocation factor.
    bool storage_grows_on_demand() const override { return true; }

protected:
    /// The high-valence claims are indexed by vertex id and sized to the storage at the start
    /// of a split pass; a split pass that grows the storage has to grow them with it, or the
    /// vertices it creates would fall outside the gate. Existing claims are kept.
    void on_slot_storage_grown() override
    {
        if (!m_high_valence_claim) return;
        const size_t n = std::max(vert_capacity(), m_vertex_attribute.size());
        if (n <= m_high_valence_claim_size) return;
        auto grown = std::make_unique<std::atomic<int>[]>(n);
        for (size_t i = 0; i < m_high_valence_claim_size; ++i) {
            grown[i].store(m_high_valence_claim[i].load(std::memory_order_relaxed));
        }
        m_high_valence_claim = std::move(grown);
        m_high_valence_claim_size = n;
    }

public:
    /// split_all_edges's gate: length^2 >= splitting_l2 * s^2, s the mean of the endpoints'
    /// sizing scalars, or a force-split edge.
    bool split_edge_is_due(const Tuple& e) const;
    /// The current split pass's ExecutePass::waits() and wait_defects().
    size_t m_split_order_waits = 0;
    size_t m_split_order_wait_defects = 0;

    bool is_force_split_edge(const size_t v1, const size_t v2) const
    {
        return m_force_split_edges.find(simplex::Edge(v1, v2)) != m_force_split_edges.end();
    }

    void split_all_edges();
    bool split_edge_before(const Tuple& t) override;
    bool split_edge_after(const Tuple& loc) override;

    void collapse_all_edges(bool is_limit_length = true);
    bool collapse_edge_before(const Tuple& t) override;
    bool collapse_edge_after(const Tuple& t) override;

    /**
     * @brief Coarsen the mesh without letting the max energy rise.
     *
     * Alternates coarsening-collapse passes with ordinary smoothing passes, as the main
     * optimization does, for at most m_params.coarsen_max_rounds rounds or until a round
     * accepts nothing. See OptimizerParameters::coarsen_pass for what makes the collapse in
     * this pass different, and collapse_edge_after for how it is undone when it does not pay
     * off. A no-op when m_params.coarsen_pass is false.
     *
     * @return the number of collapses accepted across all rounds.
     */
    size_t coarsen_mesh();

    /**
     * @brief One collapse under the coarsening rules, outside a coarsening pass.
     *
     * The pass sets the mode once and leaves it set for its whole duration, because every
     * worker reads it; this is the single-operation form, for callers that want one and are
     * not sharing the mesh with other threads.
     */
    bool coarsen_collapse_edge(const Tuple& e, std::vector<Tuple>& new_tris);

    /// What coarsen_mesh() achieved, for the run report. Zeroed when the pass is off.
    struct CoarsenStats
    {
        size_t accepted = 0;
        size_t cells_before = 0;
        size_t cells_after = 0;
        double max_energy_before = 0.;
        double max_energy_after = 0.;
    };
    CoarsenStats m_coarsen_stats;

    /**
     * @brief Run TriWild's quality-improving interior edge-flip pass.
     *
     * This operation is shared verbatim by TriWild and SimWild. Face tags are copied from
     * the old pair to the new pair, so a tag-homogeneous SimWild mesh follows exactly the
     * same path as TriWild.
     */
    size_t swap_all_edges();
    bool swap_edge_before(const Tuple& t) override;
    bool swap_edge_after(const Tuple& t) override;

    /**
     * @brief Run TriWild's vertex-smoothing pass.
     *
     * TriWild is the behavioral source of truth. SimWild shares the pass verbatim, including
     * the envelopes used for smoothing energy and containment (m_envelope, or the per-input
     * envelopes; see smoothing_energy_envelope()), the surface quality veto, and
     * skip_good_regions selection.
     */
    void smooth_all_vertices(size_t n_iters = 1);
    /// Whether this pass smooths by color class (see OptimizerParameters::colored_smoothing).
    bool use_colored_smoothing() const;
    /// One smoothing sweep over `ops` (all "vertex_smooth"), one color class at a time.
    void smooth_vertices_colored(const std::vector<std::pair<std::string, Tuple>>& ops);
    /**
     * @brief The smoothing hooks. A derived class overriding them -- or invariants(), which a
     * smooth also runs -- must read every attribute outside the smoothed vertex's star (other
     * vertices, and the edges and triangles not incident to the vertex) through const access, e.g.
     * `std::as_const(m_vertex_attribute)[u]`.
     *
     * Parallel smoothing runs non-adjacent vertices concurrently without locks (see
     * OptimizerParameters::colored_smoothing). Two of them can share a neighbour, and a
     * non-const access inside the smooth records the entry, which a rejected smooth writes
     * back: two threads would write the same neighbour at once. Every smooth of that pass checks
     * this (TetMesh/TriMesh::m_check_smoothing_stays_in_star) and throws on the first offence.
     */
    bool smooth_before(const Tuple& t) override;
    bool smooth_after(const Tuple& t) override;

    Vector2d smoothing_position(size_t vid) const;
    void set_smoothing_position(size_t vid, const Vector2d& p);
    /// Per-vertex positional constraint, on top of the envelope. The default is the
    /// feature-point ball, which answers true when the anchors are off; an application
    /// overriding this while anchoring feature points must AND its own answer with
    /// feature_point_ball_contains(). The 3D twin is TetOptimizerMesh's hook of the same name.
    virtual bool smoothing_position_is_allowed(const size_t vid, const Vector2d& p) const
    {
        return feature_point_ball_contains(vid, p);
    }

    /**
     * @brief The envelope this vertex is PULLED TOWARD while smoothing, and the one it is
     * CONTAINED BY afterwards. Split, as in wmtk::TetOptimizerMesh.
     *
     * Null means "no envelope for this vertex", which the smoother handles by minimising AMIPS
     * (plus whatever smoothing_extra_energy() adds) with no pull and no containment check.
     *
     * The default of both is what TriWild and SimWild do -- one envelope, applied to every
     * vertex on the tracked surface, or with m_input_envelopes built, the envelopes of each
     * segment's input set (surface_envelope_for_edge()) and the pull below.
     * An application tracking more than one surface overrides them: topological_offset returns
     * null for a vertex that is ONLY on the offset boundary, because that is the surface the
     * optimization exists to move, and a tube around its initial position caps how far it can
     * ever travel.
     *
     * WHY TWO HOOKS AND NOT ONE. The pull calls the NON-virtual Envelope queries --
     * nearest_point and the ExactDistanceEnergy2D trio -- so whatever it returns must be a real
     * envelope with a built BVH. Containment asks only is_outside(), which is virtual, so it
     * may be answered by a composite over several envelopes (topological_offset holds a
     * junction simplex in the INTERSECTION of its tags' tubes). Answering both from one hook
     * would statically bind a composite's null BVH the moment a junction vertex was pulled.
     */
    ///
    /// With m_input_envelopes built, the pull is toward the inputs of the vertex's own segments,
    /// one real envelope at a time: the member of their union of input sets the vertex is
    /// farthest from (InputEnvelopes::pull()). The containment check then holds every segment
    /// to its own set. A vertex whose segments carry no input keeps m_envelope's pull.
    virtual std::shared_ptr<Envelope> smoothing_energy_envelope(const size_t vid) const;
    /**
     * The containment is asked per tracked segment `edge` (attributes `attr`) at the moved
     * vertex: by default the segment's own, surface_envelope_for_edge() -- what every
     * operation's check takes. The 2D twin of TetOptimizerMesh::smoothing_containment_envelope,
     * and per segment for the same reason: segments at one vertex can belong to different
     * inputs. Null skips the segment.
     */
    virtual std::shared_ptr<Envelope> smoothing_containment_envelope(
        const size_t /*vid*/,
        const std::array<size_t, 2>& edge,
        const EdgeAttributes& attr) const
    {
        return surface_envelope_for_edge(edge, attr);
    }

    /**
     * @brief An extra term the application adds to this vertex's smoothing objective, or null.
     *
     * The extension point that lets an application place a vertex by MINIMISING something
     * rather than by computing a position and then defending it. topological_offset uses it for
     * the offset boundary: the term is w (Phi - c)^2, whose minimum is the offset itself, so an
     * offset-boundary vertex goes through this same smoother -- the same line search, the same
     * inversion test, the same quality veto -- as every other vertex, instead of through a
     * hand-rolled projection that bypassed all three.
     *
     * Null by default, so TriWild and SimWild compose exactly the energy they composed before.
     */
    virtual std::shared_ptr<polysolve::nonlinear::Problem> smoothing_extra_energy(
        const size_t vid) const
    {
        return nullptr;
    }

    /**
     * @brief The number the shared smoother compares for one face, given the face's quality at
     * the position being tested: the quality veto takes the max of this over the ring, and the
     * default smoothing_ring_energy() is the same max. The quality itself by default, so TriWild
     * and SimWild compare exactly what they compared before. The 3D twin is
     * TetOptimizerMesh::smoothing_cell_energy.
     */
    virtual double smoothing_cell_energy(const size_t /*fid*/, const double quality) const
    {
        return quality;
    }

    /**
     * @brief The number the shared smoother's projected step compares for a whole one-ring: a
     * vertex held on a curve takes the first projected candidate whose value is strictly below
     * the value before the move.
     *
     * `stored` true: the ring before the move, read from the stored face qualities; it is asked
     * before the solve moves the vertex, so the mesh as it is is that ring too. `stored` false: the
     * ring at the candidate position, every face of it already tested for inversion.
     *
     * By default the max over the ring of smoothing_cell_energy() -- what the projected step
     * compared before this hook existed -- so TriWild and SimWild are unchanged. An application
     * whose rules compare a sum of a per-face energy over the faces a move changes overrides it
     * with that sum, so that the projected step picks its candidate by the same rule. The 3D twin
     * is TetOptimizerMesh::smoothing_ring_energy (since 2026-10-12); 2D since 2026-11-12.
     */
    virtual double smoothing_ring_energy(const std::vector<size_t>& ring, const bool stored) const
    {
        double m = 0.;
        for (const size_t fid : ring) {
            m = std::max(
                m,
                smoothing_cell_energy(
                    fid,
                    stored ? m_face_attribute[fid].m_quality : get_quality(fid)));
        }
        return m;
    }

    double active_quality_threshold() const
    {
        return m_params.skip_good_regions_margin * m_params.stop_energy;
    }
    virtual std::vector<size_t> active_vertices() const;

    /**
     * @brief A face's quality relative to the quality it is required to reach; <= 1 means it
     * meets it.
     *
     * The only quality that is comparable ACROSS faces. Raw m_quality is not, once an
     * application gives different regions different targets: the loose region's raw ceiling
     * then hides degradation in the strict one, because a strict face may get much worse and
     * still sit below a number set somewhere it has nothing to do with. Shared code that
     * compares one face's quality against another's must go through here.
     *
     * TriWild's target is uniform, so this is the raw quality over a constant -- which cancels
     * out of any before/after comparison and leaves its behaviour unchanged.
     */
    virtual double quality_rel(const size_t fid) const
    {
        return m_face_attribute.at(fid).m_quality / m_params.stop_energy;
    }

    /**
     * @brief Round a vertex position to floating point, if that inverts no incident face.
     * @return True if successful or already rounded, false otherwise.
     */
    bool round(const Tuple& v);

protected:
    /// Quality metric used by the driver. TriWild uses absolute AMIPS; SimWild overrides
    /// this with quality normalized by each face's tag-dependent target.
    virtual std::tuple<double, double> optimization_quality_stats();
    virtual double optimization_stop_metric() const { return m_params.stop_energy; }
    virtual size_t refine_sizing_around_worst(double max_metric) = 0;

    /**
     * @brief Whether the loop opens and closes with BARE collapse passes.
     *
     * mesh_improvement() brackets the loop with local_operations({{0,1,1,0}}) -- collapse, then
     * swap, not interleaved with splits or smoothing, and the opening one with
     * collapse_limit_length FALSE so no length gate applies at all. For TriWild and SimWild that is
     * right: it strips the redundancy left by insertion, and their tracked surface is held by an
     * envelope.
     *
     * It is wrong for an application whose tracked surface is what the optimization exists to
     * PLACE, and which therefore has no envelope holding it. See the 3D twin,
     * TetOptimizerMesh::optimization_bare_coarsen_passes, for the measurement that found it.
     */
    virtual bool optimization_bare_coarsen_passes() const { return true; }
    /// CHURN INSTRUMENTATION. Bumped at the start of every split pass in local_operations(), so
    /// the pass a vertex was born in can be compared against the pass a collapse removes it in.
    /// Zero until the first split pass runs, which is what lets a construction-era vertex be
    /// told apart from an optimization-split one. Never reset -- only differences mean anything.
    /// The 3D twin is wmtk::TetOptimizerMesh::m_op_epoch.
    uint32_t m_op_epoch = 0;
    virtual bool optimization_stop_at_float() const { return false; }

    /**
     * @brief Whether an iteration that moved the metric from @p prev to @p cur is stalled, and
     * the sizing refinement should therefore fire.
     *
     * Exactly the expression mesh_improvement() used inline: the improvement is small next to
     * the distance the metric still has to cover, i.e. the mesh is not on course to reach the
     * target within about 1/stall_eps more iterations.
     *
     * It is a virtual because the scalar the driver has is a MAX over criteria, and for an
     * application with more than one criterion that max only ever reports on whichever is
     * currently worst -- so a run whose worst criterion is stuck refines every iteration even
     * while the others are improving. An application that knows its criteria apart overrides
     * this to ask the question of each of them.
     */
    virtual bool optimization_stalled(double prev, double cur)
    {
        return (prev - cur) <= m_params.stuck_refine_stall_eps * (cur - optimization_stop_metric());
    }

    /**
     * @brief Called at every pass boundary, whether or not debug output is on.
     *
     * The default writes a debug frame when m_params.debug_output is set and does nothing
     * otherwise, and NOTHING AN OVERRIDE DOES HERE MAY CHANGE THE MESH. Debug output has to be
     * observational: if writing a frame renumbers or compacts anything, then turning
     * DEBUG_output on changes the run it is supposed to be showing you, and under kPartition it
     * changes it substantively, since get_partition_id() is keyed on vertex id and renumbering
     * moves vertices between threads.
     *
     * topological_offset used to override this to call consolidate_mesh() unconditionally --
     * paying that cost on every pass whether or not debug output was on -- because its
     * write_vtu() consolidated. write_vtu() now packs its output locally instead and mutates
     * nothing, so the override is gone. If a writer ever needs the mesh compacted, compact it
     * in the optimization itself, not on the way to a file.
     */
    virtual void optimization_debug_checkpoint()
    {
        if (m_params.debug_output) {
            write_smoothing_debug_output(fmt::format("debug_{}", m_debug_print_counter++));
        }
    }

    virtual void collapse_pass_begin() {}
    virtual void collapse_pass_end(size_t) {}
    virtual bool collapse_before_vertex(size_t, size_t) { return true; }
    virtual bool collapse_quality_allowed(size_t v1, size_t, double q, double ring_max) const
    {
        return !m_vertex_attribute.at(v1).m_is_rounded || q <= m_params.stop_energy ||
               q <= ring_max;
    }
    virtual void collapse_after_vertex(size_t, size_t) {}

    /// Whether a swap's quality outcome is acceptable, given the max face energy over the faces
    /// it creates and over the faces it destroyed. The default is STRICT improvement, which is
    /// what the swap required before this hook existed, so a subclass that does not override it
    /// sees no change. The twin on the collapse side is collapse_quality_allowed().
    ///
    /// `is_surface_flip` is the 3D twin's parameter and is ALWAYS false here: 2D has no surface
    /// flip. swap_edge_before() refuses any edge on a tracked surface outright
    /// (is_edge_on_surface), so a surface edge never reaches this hook. The parameter is kept so
    /// the two dimensions carry the same signature.
    virtual bool swap_quality_allowed(double after, double before, bool /*is_surface_flip*/) const
    {
        return after < before;
    }

    virtual bool split_adjust_position(size_t, const std::vector<Tuple>&) { return true; }
    virtual void split_after_vertex(size_t) {}

    /// Where split_edge() puts the new vertex in place of the midpoint: `fraction` of the way
    /// from the end `from` to the other, exactly. Rounded if that rounding inverts no child, else
    /// kept exact and un-rounded (place_split_vertex_at()).
    struct EdgeSplitAt
    {
        size_t from;
        Rational fraction;
    };
    /// Per thread: set on the thread that calls split_edge(), right before it, and cleared
    /// after; a split on any other thread does not see it. Unset: the midpoint.
    wmtk::threading::enumerable_thread_specific<std::optional<EdgeSplitAt>> m_edge_split_at;
    /// Places split vertex v_id at the point `exact` of the cell it splits: at `posf` -- by
    /// default the rounding of `exact` -- if that inverts no child (is_inverted(): exact whenever
    /// a corner is un-rounded), else at `exact`, un-rounded, m_posf its rounding. A point of the
    /// split simplex (an edge's, a face's, a cell's interior) inverts no child of a parent that
    /// was not inverted already; if `exact` does, this throws. `held`: the point lies on a simplex
    /// the input holds, and with zero_width_envelope its double is kept only if it IS `exact` --
    /// any other double may be off the input, and an un-rounded vertex the rounding sweep can
    /// round later, once its segments are written and held_at_vertex() can tell.
    void place_split_vertex(
        size_t v_id,
        const Vector2r& exact,
        const std::vector<Tuple>& children,
        const Vector2d* posf = nullptr,
        bool held = false);
    /// place_split_vertex() at `fraction` of the way from vertex `from` to vertex `to` (the split
    /// edge's ends). split_edge_after() calls it when m_edge_split_at is set; a split that does
    /// not go through split_edge_after() (topological_offset's march) calls it itself. Held, for
    /// place_split_vertex(), when both ends are on the surface.
    void place_split_vertex_at(
        size_t v_id,
        size_t from,
        size_t to,
        const Rational& fraction,
        const std::vector<Tuple>& children,
        const Vector2d* posf = nullptr);

    virtual void write_smoothing_debug_output(const std::string& path) const = 0;

    // RationalPositions supplies round_all_vertices() and round_and_check_all_rounded() on
    // top of these three.
    std::vector<size_t> all_vertex_ids() const override;
    bool vertex_is_rounded(const size_t vid) const override
    {
        return m_vertex_attribute.at(vid).m_is_rounded;
    }
    // Equivalent to round() on the tuple get_vertices() would have yielded: round() reads only
    // the vid and the one-ring, and the one-ring query is answered from
    // m_vertex_connectivity[vid] regardless of which cell the tuple names.
    bool round_vertex(const size_t vid) override { return round(tuple_from_vertex(vid)); }
    /// With zero_width_envelope, a vertex not rounded whose rounding would leave the input
    /// (held_at_vertex() at its double position): kept exact on purpose.
    bool vertex_kept_exact(const size_t vid) override;
    void rounded_outside_operations(const std::vector<size_t>& vids) override
    {
        history_record_moves(vids);
    }

public:
    bool is_edge_on_surface(const Tuple& loc) const;
    /// For a curve history (TriMesh::start_curve_history): the tracked curves are the surface
    /// edges, and their feature points the vertices that carry one (enable_feature_point_tracking).
    bool is_tracked_edge(const Tuple& e) const override { return is_edge_on_surface(e); }
    std::vector<size_t> tracked_feature_points() const override;

    /// The input segments a tracked edge lies on, by the edge's vertices (smaller first): what an
    /// insertion gives, for a curve history to start from the input.
    using CurveSources = std::map<std::array<size_t, 2>, std::vector<uint64_t>>;
    /// Start recording the tracked curves (TriMesh::start_curve_history), at m_posf, with
    /// `metadata` (the application's parameters, say) saved along, and where each tracked edge
    /// lies on the input.
    void record_curve_history(const std::string& metadata, const CurveSources& sources = {});
    /**
     * @brief Check the recorded curves against the tracked edges, stop recording, log what the
     * history holds and return it, for the application to save (io::ComponentIO::save_history).
     * None if not recording.
     *
     * With `input`, the history of the input the mesh was made from (read, welded, simplified):
     * the history returned is that, then the insertion -- each tracked edge on the input segments
     * it lies on, from record_curve_history's sources -- then the recorded one, so it maps the
     * input files to the output. The output names a point on the curves by two of its vertices,
     * numbered as they are now: the mesh must be written as it is here, consolidated -- which
     * this checks, throwing otherwise.
     */
    std::optional<history::CurveHistory> finish_curve_history(
        const history::CurveHistory* input = nullptr);

private:
    std::shared_ptr<history::TrackedCurveRecorder> m_recorded_curves;
    std::vector<std::vector<uint64_t>> m_recorded_curve_sources;

public:
    bool is_edge_on_surface(const std::array<size_t, 2>& vids) const;
    bool is_edge_on_bbox(const Tuple& loc) const;
    bool is_edge_on_bbox(const std::array<size_t, 2>& vids) const;

    bool vertex_is_on_surface(const size_t vid) const override
    {
        return m_vertex_attribute.at(vid).m_is_on_surface ||
               !m_vertex_attribute.at(vid).on_bbox_faces.empty();
    }
    /// For the link condition (preserve_topology): an anchor is a point (order 2), on a curve or
    /// not, as in 3D (TetOptimizerMesh::substructure_order_of_vertex()); any other vertex has
    /// get_order_of_vertex()'s order.
    size_t substructure_order_of_vertex(const size_t vid) const override;
    bool edge_is_on_surface(const std::array<size_t, 2>& vids) const override
    {
        if (!vertex_is_on_surface(vids[0]) || !vertex_is_on_surface(vids[1])) {
            return false;
        }

        const auto [_, eid] = tuple_from_edge(vids);
        bool on_surface = m_edge_attribute.at(eid).m_is_surface_fs;
        bool on_bbox = m_edge_attribute.at(eid).m_is_bbox_fs >= 0;
        return on_surface || on_bbox;
    }

    /**
     * @brief Envelope the tracked-surface segment `vids` must stay inside, given the attributes
     * `attr` it carries -- or, for a segment an operation is creating, the ones the operation is
     * about to write there.
     *
     * The 2D counterpart of wmtk::TetOptimizerMesh::surface_envelope_for_face. Null means this
     * segment carries no containment requirement, and every containment check on it is skipped.
     * The default answers with the one envelope, or with m_input_envelopes built, a tracked
     * segment with the envelopes of its labels (SurfaceTagAttributes::labels()); an
     * application tracking more than one surface (see SurfaceTagAttributes::m_surface_class)
     * answers per class.
     *
     * A segment that is not tracked covers no input -- the collapse's test of the collapsing
     * edge asks about one (TriOptimizerMesh::collapse_edge_before()) -- and is held to the union,
     * m_envelope. A tracked segment with an empty input set throws (InputEnvelopes): it is an
     * insertion or propagation defect.
     *
     * Keyed on the vertex ids rather than the eid because every caller is a topological
     * operation asking about segments it is ABOUT to create or has just created; the attributes
     * come from the caller for the same reason (see the 3D twin).
     */
    virtual std::shared_ptr<Envelope> surface_envelope_for_edge(
        const std::array<size_t, 2>& vids,
        const EdgeAttributes& attr) const
    {
        if (m_input_envelopes.empty() || !attr.m_is_surface_fs) return m_envelope;
        return m_input_envelopes.containment(attr.labels());
    }

    /// A new envelope around the input (a per-input segment envelope), of the width the
    /// parameters ask: zero-width with zero_width_envelope (its eps then ignored), else exact as
    /// `exact`. Every envelope the engine builds around the input comes from here, and an
    /// application's should too. The 3D twin is TetOptimizerMesh's of the same name.
    std::shared_ptr<Envelope> make_input_envelope(bool exact) const;
    /// Whether the mesh segment or vertex `vids`, where it lies now, is outside `env`: at the
    /// vertices' exact positions when `env` is zero-width and one of them is not rounded -- its
    /// double position is then not where it is, and width zero sees the difference -- at their
    /// doubles otherwise, as every envelope test asked before zero width.
    bool vertices_outside(const Envelope& env, const std::array<size_t, 2>& vids) const;
    bool vertices_outside(const Envelope& env, size_t vid) const;
    /// With zero_width_envelope: do the held objects at `vid` hold it where it is -- each tracked
    /// segment at it in its envelope, its anchor's ball? The test rounding asks before it moves
    /// a vertex, and smoothing after it does.
    bool held_at_vertex(size_t vid) const;

    using CoverList = std::vector<utils::InputCover<2>::Piece>;
    bool m_cover_input = false;
    utils::InputCover<2> m_input_cover;
    std::vector<int> m_cover_labels; // per input segment, its label; -1: any segment may hold it
    /// Whether tracked edge `e` is one of input `label` (-1: of any), and can hold it. simwild asks
    /// the tags too: an edge can keep the label of a region it no longer bounds.
    virtual bool edge_holds(const Tuple& e, int label) const;
    double m_cover_length = 0; // what cover_input() held
    /// Per tracked segment, what it holds of the input.
    AttributeCollection<CoverList> m_edge_cover;
    /// Write what a segment holds, without recording a write that changes nothing.
    void set_edge_cover(const size_t eid, const CoverList& pieces)
    {
        if (!pieces.empty() || !m_edge_cover.at(eid).empty()) m_edge_cover[eid] = pieces;
    }
    /// Hand `pieces` to the tracked segments at `vid`: false, and nothing written, if a part is
    /// farther than eps from all of them. `kept`: {segment, what it holds from now on}, written
    /// first. Not `refuse`: such a part is held no more, and the rest is handed over.
    bool hand_over_cover(
        size_t vid,
        CoverList& pieces,
        std::vector<std::pair<size_t, CoverList>>* kept = nullptr,
        bool refuse = true);

    /// Whether the tracked-surface segment (a,b) with attributes `attr` (see
    /// surface_envelope_for_edge()) is outside its containment envelope. False when it has none.
    /// Every surface containment check in the operations goes through here.
    bool surface_segment_is_outside(const size_t a, const size_t b, const EdgeAttributes& attr)
        const
    {
        const std::shared_ptr<Envelope> env = surface_envelope_for_edge({{a, b}}, attr);
        if (!env) return false;
        return vertices_outside(*env, std::array<size_t, 2>{{a, b}});
    }

    std::vector<std::array<size_t, 2>> get_edges_by_condition(
        std::function<bool(const EdgeAttributes&)> cond) const;

    /**
     * @brief Monotone (only-decreasing) gradation smoothing of the sizing field.
     *
     * Enforces m_sizing_scalar[v] <= grade * m_sizing_scalar[u] for every edge (u,v),
     * propagating outward from `seeds` with a min-relaxation. It never raises a sizing value,
     * so it only ever spreads more refinement into the halo around already-refined vertices,
     * avoiding sharp resolution jumps.
     */
    void gradation_smooth_sizing(double grade, const std::vector<size_t>& seeds);

protected:
    struct SplitInfoCache
    {
        size_t v1_id = 0;
        size_t v2_id = 0;
        EdgeAttributes old_e_attrs;
        std::map<simplex::Edge, EdgeAttributes> changed_edges;
        std::map<size_t, FaceAttributes> faces;
        /// With two_sided_envelope: what the split edge holds, and the edges around it.
        CoverList cover;
        std::vector<std::pair<simplex::Edge, CoverList>> changed_covers;
    };
    wmtk::threading::enumerable_thread_specific<SplitInfoCache> split_cache;

    struct CollapseInfoCache
    {
        size_t v1_id = 0;
        size_t v2_id = 0;
        double max_energy = 0.;
        double edge_length = 0.;
        /// The collapse moves v1 onto a different point, so containment is asked. edge_length > 0
        /// says so, except at width zero: two exact positions an ulp apart can share a double,
        /// and width zero sees the move (collapse_edge_before()).
        bool moves = false;
        std::vector<std::pair<EdgeAttributes, std::array<size_t, 2>>> changed_edges;
        /// The tracked edges (v1,x) the collapse moves, as (v2,x), each with the attributes it
        /// will carry -- its own, or the merged ones of changed_edges where it becomes one edge
        /// with (v2,x) -- for the containment check, which runs before they are written.
        std::vector<std::pair<std::array<size_t, 2>, EdgeAttributes>> surface_edges;
        /// Oriented edges (v1,y) the collapse renames in place to (v2,y), as {v2,y} with the
        /// orientation measured along that order -- see the 3D counterpart.
        std::vector<std::pair<std::array<size_t, 2>, EdgeAttributes>> renamed_orientations;
        std::vector<size_t> changed_fids;
        std::vector<double> changed_energies;
        /// With two_sided_envelope: what every tracked segment holds that the collapse moves,
        /// merges or removes, and the far ends of those it leaves at v2.
        CoverList cover;
        std::vector<size_t> cover_ends;
        /// Coarsening pass only: the worst relative quality in the region the composite may
        /// disturb, measured before the collapse. See collapse_edge_after.
        double region_max_rel_before = 0.;
    };
    wmtk::threading::enumerable_thread_specific<CollapseInfoCache> collapse_cache;

    /// Set for the duration of coarsen_mesh(); read-only while a pass is running.
    bool m_coarsen_mode = false;

private:
    struct SwapInfoCache
    {
        double max_energy;
        std::map<simplex::Edge, EdgeAttributes> changed_edges;
        std::vector<std::pair<simplex::Edge, CoverList>> changed_covers;
        std::set<int64_t> face_tags;
    };
    wmtk::threading::enumerable_thread_specific<SwapInfoCache> swap_cache;

    /**
     * @brief Per-thread buffers for the coarsening composite, so it allocates nothing.
     *
     * `saved` holds one vertex's attributes and the quality of its incident faces, which is
     * everything an individual smooth writes -- smooth_vertex_2d returns false only after
     * having written both, deliberately (see its contract), so a rejected smooth has to be
     * undone by its caller.
     */
    struct CoarsenScratch
    {
        std::vector<size_t> ring; // vertices to re-smooth, BFS order
        std::vector<size_t> frontier;
        std::vector<size_t> next;
        std::vector<size_t> one_ring;
        std::vector<uint32_t> stamp;
        uint32_t epoch = 0;
        VertexAttributes saved_vertex;
        std::vector<std::pair<size_t, double>> saved_qualities;
    };
    wmtk::threading::enumerable_thread_specific<CoarsenScratch> coarsen_scratch;

    /// Vertices within @p n edges of @p seeds, in BFS order. Uses coarsen_scratch.
    const std::vector<size_t>&
    collect_vertex_ball(const size_t* seeds, size_t n_seeds, int n, CoarsenScratch& scr) const;

    /// Worst relative quality (quality_rel) over the faces incident to any vertex of
    /// @p vids.
    double region_max_quality_rel(const std::vector<size_t>& vids) const;

    /// One smoothing attempt on @p vid, restoring everything it wrote if it is rejected.
    bool smooth_vertex_reversible(size_t vid, CoarsenScratch& scr);

    size_t collapse_all_edges_impl(bool is_limit_length, int lock_ring, size_t max_passes = 0);
};

} // namespace wmtk
