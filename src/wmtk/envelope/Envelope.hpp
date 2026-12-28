#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include <wmtk/Types.hpp>

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <fastenvelope/FastEnvelope.h>
#include <fastenvelope/FastEnvelope2D.h>
#include <SimpleBVH/BVH.hpp>
#include <wmtk/utils/EnableWarnings.hpp>
// clang-format on

namespace wmtk {
/**
 * @brief Appends samples of the triangle `vs` to `ps` such that every point of the triangle is
 * within sampling_dist / sqrt(3) of a sample: its vertices, and an equilateral lattice of spacing
 * sampling_dist along its longest edge projected onto it (just the vertices when they already
 * cover it). About area / sampling_dist^2 + perimeter / sampling_dist samples. The sampled
 * triangle envelope's per-sample radius, eps2, is eps shrunk by exactly that covering radius.
 * Throws unless sampling_dist > 0.
 */
void sampleTriangle(
    const std::array<Eigen::Vector3d, 3>& vs,
    std::vector<Eigen::Vector3d>& ps,
    const double sampling_dist);

class Envelope
{
public:
    /**
     * Which of the three init() overloads built this envelope.
     *
     * The sampled path does not need it -- every overload ends up in the same BVH, and a 2D
     * query is answered by lifting to z = 0. The exact path does: a triangle-built and an
     * edge-built FastEnvelope are different objects, a 2D envelope is a different class
     * again, and only init() knows which one was filled in. Without this, is_outside(Vector2d)
     * would lift to 3D and query a FastEnvelope that was never initialized, which answers
     * "outside" for everything rather than failing.
     */
    enum class Kind { Uninitialized, Triangles3d, Edges3d, Edges2d };

    /**
     * Exact by default. The sampled predicate tests points laid along the query against a
     * shrunk radius and still cannot see between two samples; the exact one decides
     * containment in the full eps-neighbourhood. A caller that wants the cheaper sampled test
     * asks for it with exact = false.
     */
    Envelope(bool exact = true)
        : use_exact(exact) {};
    virtual ~Envelope() = default;
    /**
     * Per-sample acceptance radius, squared, for POINT and TRIANGLE queries.
     *
     * eps shrunk by the covering radius of sampleTriangle's samples, sampling_dist/sqrt(3).
     * A point query needs no shrink at all and is therefore merely conservative here; it is
     * left as it is because every 3D operation goes through it and widening it would change
     * tetwild's behaviour everywhere, which belongs in its own change.
     */
    double eps2 = 1e-6;
    /**
     * The same, for EDGE queries, where the covering radius is different.
     *
     * is_outside(edge) samples the segment at N+1 evenly spaced points with
     * N = floor(L/sampling_dist) + 1 > L/sampling_dist, so the spacing is L/N < sampling_dist
     * and every point of the segment lies within sampling_dist/2 of a sample. Distance to a
     * set is 1-Lipschitz, so "every sample within r" implies "every point within
     * r + sampling_dist/2"; for that to imply containment in eps,
     *
     *     r = eps - sampling_dist / 2      (= eps/2, since sampling_dist = eps)
     *
     * The triangle constant eps - sampling_dist/sqrt(3) belongs to sampleTriangle and is
     * simply the wrong figure here: it is 0.4226*eps against the correct 0.5*eps, so using
     * it made the edge test 18% stricter than the geometry requires. That is safe on its own
     * -- but it also made the simplification's own guarantee (r_s + sampling_dist_s/2 = eps_s)
     * exceed the acceptance threshold of the coarser envelope the optimizer checks against,
     * so a correctly simplified input could be rejected by the init sanity check. It was,
     * once in 15665 models.
     */
    double eps2_edge = 1e-6;
    double sampling_dist = 1e-3;
    /// The eps the envelope was built with: what every query guarantees, sampled or exact --
    /// everything it accepts is within it. eps2 and eps2_edge are the sampled path's shrunk
    /// acceptance radii, 0.42 and 0.5 of it, not the envelope's radius.
    double eps() const { return sampling_dist; }

    /**
     * @brief How many threads one triangle query may use. 1, the default: every sample is
     * checked on the calling thread.
     *
     * A triangle many times longer than eps samples to thousands of points, and its query costs
     * milliseconds. Above n = 1, such a query splits its samples among idle workers of the
     * thread pool, up to n threads in all, counting the caller. It takes only workers that are
     * idle at that moment and waits for none, so in a parallel pass that keeps every thread
     * busy nothing changes; the queries left running at the end get the threads that ran out
     * of work. The answer is the same either way.
     */
    void set_max_threads(int n) { m_max_threads = n < 1 ? 1 : n; }
    bool use_exact = true;
    /**
     * @brief Width zero: a query is inside when it lies ON the input, not within eps of it.
     *
     * Decided by exact orientation signs and exact comparisons, never by a distance. A triangle
     * is inside when it is coplanar with an input triangle, no boundary edge of that plane's
     * input patch meets its open interior, and its open interior meets an input triangle of the
     * patch; a segment, when the input primitives whose plane or line contains it cover it; a
     * point, when it lies on an input primitive. A patch's boundary edge is an edge of an input
     * triangle with no coplanar input triangle across it, on its other side. So nothing off the
     * input is ever accepted, and on an input that does not conform (a T-junction, overlapping
     * triangles) something on it may be refused, at such an edge.
     *
     * For tracked features held exactly (OptimizerParameters::zero_width_envelope): within an
     * eps envelope a tracked vertex may drift anywhere within eps of the input, and the input's
     * own surface and curves are kept only to eps.
     *
     * Set before init(), with use_exact. init() then ignores the eps it is given, builds no
     * FastEnvelope -- there is no zero-width one, see init_exact_edges() -- and eps() is 0. An
     * exact envelope given eps 0 without this flag still serves nearest queries only and refuses
     * containment.
     */
    bool zero_width = false;

    /**
     * Debug escape hatch: when set, every is_outside() answers "inside".
     *
     * The envelope is the only thing that can reject an operation for geometric rather
     * than combinatorial reasons, so turning it off tells you whether a stalled
     * optimization is blocked by the envelope or by the mesh itself. It removes the
     * containment guarantee entirely -- the output is not usable, only diagnostic.
     *
     * Note nearest_point() is unaffected, so EnvelopeEnergy still pulls surface vertices
     * toward the input while smoothing. Only the veto goes away, which is the point: it
     * separates "the optimizer cannot move because the envelope forbids it" from "the
     * optimizer cannot move at all".
     */
    bool disabled = false;
    /**
     * @brief No primitives: init() was given none -- simwild with nothing tracked, a tagged mesh
     * of one region and no envelope given. Such an envelope contains nothing, so every
     * is_outside() answers true, and it has no nearest point, which the nearest-point and
     * distance queries refuse. Until 2026-11-05 init() crashed on it (SimpleBVH::BVH::init).
     */
    bool empty() const
    {
        return m_kind == Kind::Triangles3d ? m_f3.empty()
               : m_kind == Kind::Edges3d   ? m_e3.empty()
               : m_kind == Kind::Edges2d   ? m_e2.empty()
                                           : false;
    }
    virtual void init(
        const std::vector<Eigen::Vector3d>& m_ver,
        const std::vector<Eigen::Vector3i>& m_faces,
        const double);
    void init(
        const std::vector<Eigen::Vector3d>& m_ver,
        const std::vector<Eigen::Vector2i>& m_edges,
        const double);
    void init(
        const std::vector<Eigen::Vector2d>& m_ver,
        const std::vector<Eigen::Vector2i>& m_edges,
        const double);

    /**
     * @brief Same, from Eigen matrices, dispatching on the column counts.
     *
     *   V Nx3, F Mx3 -> a 3D triangle envelope
     *   V Nx3, F Mx2 -> a 3D edge envelope
     *   V Nx2, F Mx2 -> a 2D edge envelope
     *
     * Marshals into the vector form above. Most callers already hold matrices and were each
     * writing the same ten-line copy loop; this is that loop, once.
     */
    void init(const Eigen::MatrixXd& V, const Eigen::MatrixXi& F, const double eps);
    /**
     * Four containment queries are VIRTUAL -- the 3D triangle, the 3D point, the 2D segment and
     * the 2D point -- so a containment-only composite over several envelopes can answer them.
     * They are exactly what the 3D and the 2D containment paths ask. The 3D segment query is
     * not virtual. See the composites in wmtk/envelope/CompositeEnvelopes.hpp, and the
     * invariant stated there: a composite must never reach the NON-virtual queries,
     * whose BVH it does not have.
     */
    virtual bool is_outside(const std::array<Eigen::Vector3d, 3>& tris) const;
    bool is_outside(const std::array<Eigen::Vector3d, 2>& edge) const;
    virtual bool is_outside(const std::array<Eigen::Vector2d, 2>& edge) const;
    virtual bool is_outside(const Eigen::Vector3d& pts) const;
    virtual bool is_outside(const Eigen::Vector2d& pts) const;
    /**
     * The same queries at exact positions, for a mesh vertex kept in rationals because no double
     * lies where it is. A zero-width envelope answers them exactly. Any other rounds them and
     * asks the double query, which is what its callers asked, with the vertex's double position,
     * before these existed. Virtual where their double twins are, for the composites.
     */
    virtual bool is_outside_exact(const std::array<Vector3r, 3>& tri) const;
    bool is_outside_exact(const std::array<Vector3r, 2>& edge) const;
    virtual bool is_outside_exact(const std::array<Vector2r, 2>& edge) const;
    virtual bool is_outside_exact(const Vector3r& p) const;
    virtual bool is_outside_exact(const Vector2r& p) const;
    /**
     * @brief The point of the input nearest p, exactly: p projected orthogonally, in rationals,
     * onto the plane, line or point of the feature nearest_point_feature() finds nearest -- a
     * triangle's interior, an edge, a vertex. For smoothing at width zero, whose candidate has to
     * lie exactly on the input. Which feature is nearest is decided in doubles; the exact
     * containment test then decides whether the foot is on the input.
     */
    Vector3r exact_foot(const Eigen::Vector3d& p) const;
    Vector2r exact_foot(const Eigen::Vector2d& p) const;

    /// One containment question of an operation: is this triangle outside this envelope?
    using TriangleQuery = std::pair<const Envelope*, std::array<Eigen::Vector3d, 3>>;
    /**
     * Whether the triangle of any of `queries` is outside its envelope: the answer of asking
     * is_outside of each in turn, found with less work when it is "yes". A refused operation
     * pays for every inside triangle it asks before the outside one, so
     *  - on a sampled envelope, each triangle's first sample -- the one is_outside starts from --
     *    is checked before any full query;
     *  - on an exact one, the triangles are asked in decreasing distance of their centroid from
     *    the input (one nearest-facet query each): a triangle far out is the likely one to leave.
     * Only the order of pure queries changes, so the answer, and with it the operation, does not.
     * Reorders `queries`.
     */
    static bool any_outside(std::vector<TriangleQuery>& queries);

    double nearest_point(const Eigen::Vector3d& pts, Eigen::Vector3d& result) const;
    double nearest_point(const Eigen::Vector2d& pts, Eigen::Vector2d& result) const;

    /**
     * Nearest point plus which feature of the input carries it, for the TRUE Hessian of the
     * squared distance: within each closest-feature region the distance to a piecewise-
     * linear input is exactly quadratic, and the region's kind decides the Hessian's rank.
     *
     * 2D polylines: on_corner reports a polyline-vertex foot; seg_normal is the segment's
     * unit normal (valid when !on_corner, sign arbitrary); feature_id is the polyline vertex
     * index or the segment index -- canonical, so two queries compare as "did the closest
     * feature change".
     */
    double nearest_point_feature(
        const Eigen::Vector2d& p,
        Eigen::Vector2d& result,
        bool& on_corner,
        Eigen::Vector2d& seg_normal,
        int& feature_id) const;

    /**
     * 3D counterpart, for triangle envelopes AND edge (curve) envelopes. feature_dim: 2 =
     * face interior, 1 = edge/segment interior, 0 = vertex. dir is the face normal (dim 2)
     * or the edge direction (dim 1), unit length, sign arbitrary. feature_id is canonical
     * across adjacent primitives (face index / sorted vertex pair packed as
     * min * n_vertices + max / vertex index).
     */
    double nearest_point_feature(
        const Eigen::Vector3d& p,
        Eigen::Vector3d& result,
        int& feature_dim,
        Eigen::Vector3d& dir,
        long long& feature_id) const;
    bool initialized() { return m_bvh != nullptr; };

    Kind kind() const { return m_kind; }

    double squared_distance(const Eigen::Vector3d& p) const;
    double squared_distance(const Eigen::Vector2d& p) const;

    // Per-primitive queries, for a caller that needs the distance d_i to each input primitive i
    // on its own rather than to their union: each d_i is convex (the distance to a convex set),
    // and the min over i is not, so a bound that rests on convexity needs the pieces.
    //
    // A primitive is one entry of the list given to init(), and its id is its index in that
    // list: a triangle for Triangles3d, a segment for Edges3d and Edges2d -- including the
    // degenerate (i, i) entries that stand for isolated points. squared_distance(), and
    // nearest_point(), which returns the same squared distance, is the square of the min over
    // all primitives of primitive_distance(), up to rounding: the BVH computes its own foot point
    // with different arithmetic.
    //
    // Each query comes in the dimension of the init() that built the envelope: the 3D ones on
    // Triangles3d and Edges3d, the 2D ones on Edges2d. Either asked of the other kind, or of an
    // envelope no init() has filled in, throws rather than answering against the wrong copy of
    // the input or dereferencing an empty BVH.

    /**
     * @brief The ids of every primitive whose bounding box meets the closed box [lo, hi],
     * ascending, each once.
     *
     * A wrapper of SimpleBVH::BVH::intersect_box, which already maps its leaves back to input ids
     * (nearest_facet does not -- see nearest_point_feature()) and visits each leaf once, so the
     * result has no duplicates; but it lists them in the BVH's own Morton order, so they are
     * sorted here. The boxes are the primitives' exact bounding boxes (the BVH is built with zero
     * padding), compared closed: a box that only touches [lo, hi] counts. A caller that needs
     * every primitive within r of a point passes the point's box grown by r, padded by its own
     * rounding allowance.
     */
    void primitives_in_box(
        const Eigen::Vector3d& lo,
        const Eigen::Vector3d& hi,
        std::vector<int64_t>& ids) const;
    /// The 2D counterpart, for Edges2d: the same tree, which holds the 2D input lifted to z = 0.
    void primitives_in_box(
        const Eigen::Vector2d& lo,
        const Eigen::Vector2d& hi,
        std::vector<int64_t>& ids) const;

    /**
     * @brief The distance d from p to primitive `id` alone, with its gradient and Hessian when
     * asked for (nullptr = not wanted).
     *
     * The derivatives are those of the distance to the feature the foot point lies on: gradient
     * u = (p - foot)/d; Hessian 0 when the foot is inside a triangle, (I - u u^T - e e^T)/d when
     * it is on a triangle's edge or inside a segment (e the unit edge direction), (I - u u^T)/d
     * at a triangle's vertex, a segment's endpoint or a point primitive. At d = 0 both are
     * reported as 0.
     *
     * The triangle foot is Ericson's (Real-Time Collision Detection 5.1.5). The same arithmetic
     * compiled with EIGEN_DONT_VECTORIZE agrees with it only to rounding, because it sums the
     * dot products in another order (see Envelope.cpp). The segment foot is
     * nearest_point_feature()'s, clamped at both ends.
     */
    double primitive_distance(
        int64_t id,
        const Eigen::Vector3d& p,
        Eigen::Vector3d* grad = nullptr,
        Eigen::Matrix3d* hess = nullptr) const;
    /**
     * The 2D counterpart, for Edges2d: the same segment foot and the same derivatives in 2D, where
     * a segment's interior has Hessian 0 -- d is affine there, I - u u^T - e e^T vanishing with
     * u and e orthonormal -- as EuclideanOffsetPotential<2>::hessian() has it; (I - u u^T)/d at an
     * endpoint or a point.
     */
    double primitive_distance(
        int64_t id,
        const Eigen::Vector2d& p,
        Eigen::Vector2d* grad = nullptr,
        Eigen::Matrix2d* hess = nullptr) const;

    /**
     * @brief The distance between the triangle `tri` and primitive `id` alone.
     *
     * 0 when an edge of one crosses the other (a segment primitive: when it crosses tri) -- its
     * endpoints strictly on the two sides of the other's plane, by exact orientation signs.
     * Otherwise, against a triangle primitive, the min of the 6 corner-to-other-triangle
     * distances and the 9 edge-edge distances (Ericson 5.1.9); against a segment, the min of its
     * 2 endpoint-to-tri distances and its 3 distances to the edges of tri; against a point, its
     * distance to tri. Two disjoint convex primitives' closest pair has a corner of one, or a
     * point on an edge of each; two that meet without such a crossing (a corner on the other's
     * plane, or coplanar) have one of those at 0.
     *
     * The same arithmetic compiled with EIGEN_DONT_VECTORIZE agrees only to rounding, as above.
     */
    double primitive_triangle_distance(int64_t id, const std::array<Eigen::Vector3d, 3>& tri) const;

    /**
     * @brief The 2D counterpart, for Edges2d: the distance between the segment `seg` and
     * primitive `id` alone -- a 2D front edge where the 3D query takes a front face.
     *
     * 0 when the two cross, each one's endpoints strictly on the two sides of the other's line, by
     * exact orientation signs as in 3D. Otherwise the segment-segment distance (Ericson 5.1.9),
     * whose closest pair for disjoint segments has an endpoint of one; a contact without a
     * crossing (an endpoint on the other segment, or collinear overlap) is such an endpoint at 0.
     * A point primitive gives its distance to seg.
     */
    double primitive_segment_distance(int64_t id, const std::array<Eigen::Vector2d, 2>& seg) const;

private:
    /// The checks of the per-primitive queries: an initialized envelope of dimension `dim`, and
    /// for the second an id in range.
    void require_primitives(const char* query) const;
    void require_primitive_query(int dim, const char* query) const;
    void require_primitive(int64_t id, int dim, const char* query) const;
    void require_exact_kind(Kind expected, const char* query) const;
    void require_exact_3d(const char* query) const;
    void require_exact_built(const char* query) const;

    template <typename VertexList>
    void
    init_exact_edges(const VertexList& V, const std::vector<Eigen::Vector2i>& F, const double _eps);

    std::vector<int> geo_vertex_ind;
    std::vector<int> geo_face_ind;
    /// Input copies backing nearest_point_feature (filled by the matching init only).
    std::vector<Eigen::Vector2d> m_v2;
    std::vector<Eigen::Vector2i> m_e2;
    std::vector<Eigen::Vector3d> m_v3;
    std::vector<Eigen::Vector3i> m_f3;
    std::vector<Eigen::Vector2i> m_e3;
    std::shared_ptr<SimpleBVH::BVH> m_bvh;

    /// Zero width, Triangles3d: per input triangle, bit k (k < 3) when its edge from vertex k to
    /// vertex k+1 bounds its plane's patch (see zero_width); bit 3 when it is degenerate, with no
    /// plane, and holds nothing; bits 4-5 the coordinate dropped to project its plane, one along
    /// which it does not collapse.
    std::vector<uint8_t> m_zw_bits;
    /// With zero_width: refuse an init() it cannot honour (no use_exact) and fill m_zw_bits
    /// (Triangles3d; the edge kinds' queries need no table). Nothing without it.
    void init_zero_width();
    /// The zero-width answers, at double and at exact positions; ZeroWidthEnvelope.cpp.
    bool zw_outside(const std::array<Eigen::Vector3d, 3>& tri) const;
    bool zw_outside(const std::array<Vector3r, 3>& tri) const;
    bool zw_outside(const std::array<Eigen::Vector3d, 2>& edge) const;
    bool zw_outside(const std::array<Vector3r, 2>& edge) const;
    bool zw_outside(const std::array<Eigen::Vector2d, 2>& edge) const;
    bool zw_outside(const std::array<Vector2r, 2>& edge) const;
    bool zw_outside(const Eigen::Vector3d& p) const;
    bool zw_outside(const Vector3r& p) const;
    bool zw_outside(const Eigen::Vector2d& p) const;
    bool zw_outside(const Vector2r& p) const;

private:
    /// Serves both Triangles3d and Edges3d: FastEnvelope has an init() for each.
    fastEnvelope::FastEnvelope exact_envelope;
    /// Edges2d only. A separate class upstream, not an overload.
    fastEnvelope::FastEnvelope2D exact_envelope_2d;
    Kind m_kind = Kind::Uninitialized;
    /// Whether the edge/2D exact structure was actually built. Always false for Triangles3d,
    /// which builds its exact envelope unconditionally and is checked by kind alone.
    bool m_exact_built = false;

    int m_max_threads = 1; ///< see set_max_threads()
    /// Whether, on a sampled envelope, the first sample is_outside(tri) checks is outside (and so
    /// is the triangle). False on an exact envelope.
    bool first_sample_outside(const std::array<Eigen::Vector3d, 3>& tri) const;
    /// The sampled triangle query's loop over @p ps, split among idle workers.
    bool samples_outside_parallel(const std::vector<Eigen::Vector3d>& ps) const;
};
} // namespace wmtk