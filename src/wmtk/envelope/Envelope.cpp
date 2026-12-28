#include "Envelope.hpp"

#include <limits>
#include <vector>

#include <wmtk/Types.hpp>
#include <wmtk/threading/task_group.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/predicates.hpp>

#include <algorithm>
#include <atomic>

namespace wmtk {

namespace {
// A sampled triangle query splits its samples among idle workers (Envelope::
// set_max_threads) from this many samples on, in chunks of kParallelChunk consecutive ones, so
// that the hinted BVH walk keeps its locality within a chunk. Swept on tetwild's input
// simplification of a 10-cell EMI surface set at 16 threads: 2048/512 was the best of 1024,
// 2048 and 4096 against 256 and 512, with 4096 clearly worse. Below 2048 samples a query takes
// about 0.3 ms, not enough to be worth waking a thread for.
constexpr size_t kParallelSamples = 2048;
constexpr size_t kParallelChunk = 512;

// The sample buffers of the sampled envelope queries below are per thread, to save an allocation
// per query, and a buffer grows to the largest primitive its thread has sampled. The optimizers'
// threads persist for the whole run (wmtk::threading::task_group runs on a pool), so a few large
// triangles sampled once -- while the input surface is simplified -- left about 2 MB on every
// worker until the process ended: 30 MB of tetwild's peak footprint on Thingi10K 104187 at 16
// threads. Keep a buffer only while it is small; one that needed more is freed after its query.
// That costs an allocation per query on primitives that large, next to the thousands of
// distance queries their samples take.
constexpr size_t kKeptSamples = size_t(1) << 13; // 192 KB of Vector3d

struct ReleaseIfLarge
{
    std::vector<Vector3d>& buffer;
    ~ReleaseIfLarge()
    {
        if (buffer.capacity() > kKeptSamples) std::vector<Vector3d>().swap(buffer);
    }
};
} // namespace

// Samples a triangle so that every point of it is within sampling_dist / sqrt(3) of a sample --
// the covering radius the sampled envelope's shrunk radius (eps2) is built on.
//
// The samples are an equilateral lattice of spacing sampling_dist in the triangle's plane, laid
// along its longest edge, projected onto the triangle. The lattice's covering radius is
// r = sampling_dist / sqrt(3): every point p of the triangle T has a lattice point q with
// |p - q| <= r, and q is within r of T, so it is among the points kept (those within r of T).
// Projecting q onto T, a convex set, moves it no farther from p, which T's projection leaves in
// place: |proj(q) - p| <= |q - p| <= r. A triangle already covered by its vertices within r is
// just them.
//
// The count is about T's area over the lattice's cell area plus a band along its perimeter, so a
// sliver takes a number of samples linear in its length, as TetWild's lattice sampler did. That
// sampler did not have the covering radius the shrink assumed: it left gaps of up to 0.92
// sampling_dist (in thin triangles, where it returned before sampling the short edges) and 0.71
// sampling_dist elsewhere, so a triangle passing every sample could reach about 1.34 eps from the
// input. A barycentric grid (the triangle scaled by 1/n) has the radius too, but takes a number
// of samples quadratic in the longest edge, however thin the triangle.
//
// The three vertices come first, exactly; then the lattice row by row, every other row reversed,
// so consecutive samples are neighbours (is_outside's BVH walk is hinted by the previous one) and
// the middle one, where is_outside and first_sample_outside start, lies in a middle row.
void sampleTriangle(
    const std::array<Vector3d, 3>& vs,
    std::vector<Vector3d>& ps,
    const double sampling_dist)
{
    if (!(sampling_dist > 0)) {
        log_and_throw_error(
            "sampleTriangle: sampling_dist must be positive, got {}",
            sampling_dist);
    }
    for (int i = 0; i < 3; i++) ps.push_back(vs[i]);

    // The triangle in its plane: A = (0, 0), B = (L, 0), C = (cx, h), AB its longest edge, so C's
    // foot lies on it (0 <= cx <= L) and the angles at A and B are not obtuse.
    int k = 0;
    double longest = -1;
    for (int i = 0; i < 3; i++) {
        const double l = (vs[(i + 1) % 3] - vs[i]).squaredNorm();
        if (l > longest) {
            longest = l;
            k = i;
        }
    }
    const Vector3d& A = vs[k];
    const Vector3d& B = vs[(k + 1) % 3];
    const Vector3d& C = vs[(k + 2) % 3];
    const double L = std::sqrt(longest);
    if (!(L > 0)) return; // a point (or NaN coordinates): its vertices
    const Vector3d ex = (B - A) / L;
    const double cx = std::clamp((C - A).dot(ex), 0.0, L);
    const Vector3d wy = (C - A) - (C - A).dot(ex) * ex;
    const double h = wy.norm();
    const Vector3d ey = h > 0 ? Vector3d(wy / h) : Vector3d::Zero();

    // The covering radius by the vertices: the circumradius if the angle at C is acute (its
    // centre (L/2, yc) is then inside), else at most L/2 (the farthest points lie on AB).
    const double r = sampling_dist / std::sqrt(3.0);
    const double acute = cx * (cx - L) + h * h; // > 0 iff (A - C).(B - C) > 0
    const double cover = acute > 0 ? std::hypot(L / 2, acute / (2 * h)) : L / 2;
    if (cover * (1 + 1e-12) <= r) return;

    // The lattice, a hair finer than sampling_dist to absorb the rounding of the projection and
    // of the mapping back. Row j at y = j dy holds x = (j odd ? a/2 : 0) + i a.
    const double a = sampling_dist * (1 - 1e-9);
    const double dy = a * std::sqrt(3.0) / 2;
    const double rr = r * r;
    const int j0 = int(std::floor(-r / dy));
    const int j1 = int(std::ceil((h + r) / dy));

    // The point of T nearest to (x, y), on the segment from (px, py) to (qx, qy).
    const auto nearest_on = [](double x, double y, double px, double py, double qx, double qy) {
        const double ux = qx - px, uy = qy - py;
        const double uu = ux * ux + uy * uy;
        const double t = uu > 0 ? std::clamp(((x - px) * ux + (y - py) * uy) / uu, 0.0, 1.0) : 0;
        return std::array<double, 2>{{px + t * ux, py + t * uy}};
    };

    for (int j = j0; j <= j1; ++j) {
        const double y = j * dy;
        // Where T's points within r of this row can be: its rows from y - r up, whose x-range
        // only shrinks with height (cx in [0, L]).
        const double y0 = std::clamp(y - r, 0.0, h);
        const double lo = (h > 0 ? cx * y0 / h : 0) - r;
        const double hi = (h > 0 ? L - (L - cx) * y0 / h : L) + r;
        const double offset = (j & 1) ? a / 2 : 0;
        const int i0 = int(std::ceil((lo - offset) / a));
        const int i1 = int(std::floor((hi - offset) / a));
        const bool reversed = ((j - j0) & 1) != 0;
        for (int ii = i0; ii <= i1; ++ii) {
            const int i = reversed ? i0 + i1 - ii : ii;
            const double x = offset + i * a;
            // Inside T (counterclockwise A, B, C when h > 0), or its nearest point on an edge.
            double px = x, py = y;
            const bool inside = h > 0 && y >= 0 && // left of A -> B,
                                (cx - L) * y - h * (x - L) >= 0 && // of B -> C
                                h * (x - cx) - cx * (y - h) >= 0; // and of C -> A
            if (!inside) {
                std::array<double, 2> best = nearest_on(x, y, 0, 0, L, 0);
                double bd = (best[0] - x) * (best[0] - x) + (best[1] - y) * (best[1] - y);
                if (h > 0) {
                    for (const auto& cand :
                         {nearest_on(x, y, L, 0, cx, h), nearest_on(x, y, cx, h, 0, 0)}) {
                        const double d =
                            (cand[0] - x) * (cand[0] - x) + (cand[1] - y) * (cand[1] - y);
                        if (d < bd) {
                            bd = d;
                            best = cand;
                        }
                    }
                }
                if (bd > rr) continue; // farther than r from T: no point of T needs it
                px = best[0];
                py = best[1];
            }
            ps.push_back(A + px * ex + py * ey);
        }
    }
}

/**
 * Build the exact edge envelope, when there is one to build and anything will ask for it.
 *
 * Unlike the triangle overload, this is conditional on use_exact. The triangle envelope has to
 * carry both structures because callers flip the flag on an already-initialized envelope --
 * tetwild does that around its simplification, simwild around its insertion -- but every one
 * of those toggles is on a triangle envelope. Building the hexahedra or rectangles for a
 * sampled edge envelope is pure cost: it added ~12% to the integration suite when this was
 * unconditional. A toggle that arrives afterwards anyway is caught by m_exact_built rather
 * than silently answering "outside" against an empty structure.
 *
 * The rule for eps <= 0 is the triangle overload's: such an envelope serves nearest queries
 * only, and a containment query against it refuses, through require_exact_built(). A zero
 * epsilon is a legitimate way to ask for an envelope that will only ever be used for
 * nearest_point() -- triwild's Delaunay seeding does it, to reject grid points that fall too
 * close to the input curves -- and with use_exact the default, that request arrives here in
 * exact mode. There is no such thing as a zero-width exact envelope: the 2D construction
 * asserts on it, and a containment query against one would answer "outside" for everything
 * not exactly on the input. So skip the build rather than throw at init, which refused the
 * nearest-only use too, and let a containment query fail rather than quietly reject
 * everything.
 */
template <typename VertexList>
void Envelope::init_exact_edges(
    const VertexList& V,
    const std::vector<Eigen::Vector2i>& F,
    const double _eps)
{
    m_exact_built = false;
    if (!use_exact || zero_width || F.empty()) {
        return;
    }
    if (!(_eps > 0)) {
        return;
    }

    if constexpr (std::is_same_v<VertexList, std::vector<Eigen::Vector2d>>) {
        exact_envelope_2d.init(V, F, _eps);
    } else {
        exact_envelope.init(V, F, _eps);
    }
    m_exact_built = true;
}

void Envelope::init(
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<Eigen::Vector3i>& F,
    const double eps_given)
{
    // Zero width ignores the eps given: its width is zero (see zero_width).
    const double _eps = zero_width ? 0. : eps_given;
    if (!use_exact) {
        logger().info("Using sample envelope.");
    }
    m_kind = Kind::Triangles3d;
    m_v3 = V;
    m_f3 = F;
    // THE SAME ZERO-WIDTH TRAP init_exact_edges REFUSES, reached the other way. This overload
    // builds the exact structure unconditionally, so it cannot lean on use_exact to skip a
    // meaningless build the way the edge overloads do -- and a caller asking for a triangle
    // envelope with eps <= 0 wants the BVH, not containment (isotropic_remeshing does exactly
    // that, with use_exact true and m_has_envelope false). Building it anyway would leave a
    // zero-width FastEnvelope that answers "outside" for every point not exactly on the input:
    // not a crash, just an optimization that silently cannot move. So skip the build and let
    // m_exact_built refuse the query instead.
    m_exact_built = false;
    init_zero_width();
    if (!zero_width && _eps > 0 && !F.empty()) {
        exact_envelope.init(V, F, _eps);
        m_exact_built = true;
    }

    // sampleTriangle places its samples so that every point of the triangle is within
    // sampling_dist / sqrt(3) of one (their covering radius). So for "every sample is inside" to
    // imply "the whole triangle is inside the true eps-envelope", the per-sample test has to use
    // the shrunk radius
    //
    //     real_envelope = _eps - sampling_dist / sqrt(3)
    //
    // Testing against the unshrunk _eps made this anti-conservative: a triangle straying up
    // to _eps * (1 + 1/sqrt(3)) ~= 1.577 * _eps outside the input could still pass every
    // sample and be accepted.
    //
    // This is what both reference implementations do. TetWild, src/tetwild/State.cpp:
    //     sampling_dist = eps_input / args.stage;
    //     eps = eps_input - sampling_dist / std::sqrt(3) * (args.stage + 1 - sub_stage);
    // and fTetWild, src/Parameters.h, on the sampled (non-NEW_ENVELOPE) path:
    //     dd = eps_input / 1.5;
    //     eps_usable = eps_input - dd / std::sqrt(3);
    // Neither shrinks on its exact-envelope path, because the shrink exists purely to pay
    // for the sampling. The two edge overloads below already did this; only the triangle
    // one did not.
    sampling_dist = _eps;
    const double real_envelope = _eps - _eps / std::sqrt(3);
    eps2 = real_envelope * real_envelope;
    // Edge queries sample a line, not a lattice; see eps2_edge in the header.
    const double real_envelope_edge = _eps - _eps / 2;
    eps2_edge = real_envelope_edge * real_envelope_edge;

    MatrixXd VV;
    VV.resize(V.size(), 3);
    for (size_t i = 0; i < V.size(); ++i) {
        VV.row(i) = V[i];
    }
    MatrixXi FF;
    FF.resize(F.size(), 3);
    for (size_t i = 0; i < F.size(); ++i) {
        FF.row(i) = F[i];
    }

    m_bvh.reset();
    if (F.empty()) return; // empty(): SimpleBVH::BVH::init crashes on no primitives
    m_bvh = std::make_shared<SimpleBVH::BVH>();
    m_bvh->init(VV, FF, 0);
}

void Envelope::init(
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<Eigen::Vector2i>& F,
    const double eps_given)
{
    // Zero width ignores the eps given: its width is zero (see zero_width).
    const double _eps = zero_width ? 0. : eps_given;
    m_kind = Kind::Edges3d;
    m_v3 = V;
    m_e3 = F;
    init_zero_width();
    // The raw _eps, not the shrunk one below: the shrink pays for the sampling lattice and
    // the exact envelope has no lattice. fast-envelope builds a hexahedron of half-width
    // eps/sqrt(3) around each segment, so its corners sit at exactly eps.
    init_exact_edges(V, F, _eps);

    sampling_dist = _eps;
    // eps2 keeps the lattice constant for point queries; eps2_edge carries the one derived
    // for a sampled segment. See the header.
    const double real_envelope = _eps - _eps / sqrt(3);
    eps2 = real_envelope * real_envelope;
    const double real_envelope_edge = _eps - _eps / 2;
    eps2_edge = real_envelope_edge * real_envelope_edge;

    MatrixXd VV;
    VV.resize(V.size(), 3);
    for (size_t i = 0; i < V.size(); ++i) {
        VV.row(i) = V[i];
    }
    MatrixXi FF;
    FF.resize(F.size(), 2);
    for (size_t i = 0; i < F.size(); ++i) {
        FF.row(i) = F[i];
    }

    m_bvh.reset();
    if (F.empty()) return; // empty(): SimpleBVH::BVH::init crashes on no primitives
    m_bvh = std::make_shared<SimpleBVH::BVH>();
    m_bvh->init(VV, FF, 0);
}
void Envelope::init(
    const std::vector<Eigen::Vector2d>& V,
    const std::vector<Eigen::Vector2i>& F,
    const double eps_given)
{
    // Zero width ignores the eps given: its width is zero (see zero_width).
    const double _eps = zero_width ? 0. : eps_given;
    m_kind = Kind::Edges2d;
    m_v2 = V;
    m_e2 = F;
    init_zero_width();
    // Raw _eps again; see the 3D edge overload. In 2D the conservative shape is a rectangle
    // of half-width eps/sqrt(2) around each segment, extended by the same amount past both
    // ends, so its corners sit at exactly eps.
    init_exact_edges(V, F, _eps);

    sampling_dist = _eps;
    // eps2 keeps the lattice constant for point queries; eps2_edge carries the one derived
    // for a sampled segment. See the header.
    const double real_envelope = _eps - _eps / sqrt(3);
    eps2 = real_envelope * real_envelope;
    const double real_envelope_edge = _eps - _eps / 2;
    eps2_edge = real_envelope_edge * real_envelope_edge;

    MatrixXd VV;
    VV.resize(V.size(), 2);
    for (size_t i = 0; i < V.size(); ++i) {
        VV.row(i) = V[i];
    }
    MatrixXi FF;
    FF.resize(F.size(), 2);
    for (size_t i = 0; i < F.size(); ++i) {
        FF.row(i) = F[i];
    }

    m_bvh.reset();
    if (F.empty()) return; // empty(): SimpleBVH::BVH::init crashes on no primitives
    m_bvh = std::make_shared<SimpleBVH::BVH>();
    m_bvh->init(VV, FF, 0);
}

/**
 * An exact query must be answered by the structure the matching init() built.
 *
 * Getting this wrong is silent and dangerous rather than noisy: a default-constructed
 * FastEnvelope has no prisms, and a query against no prisms answers "outside" for every
 * point -- so a mismatched envelope does not crash, it just vetoes every operation and
 * looks like an optimization that cannot move.
 */
void Envelope::require_exact_kind(Kind expected, const char* query) const
{
    if (m_kind != expected) {
        log_and_throw_error(
            "Exact {} query against an envelope built by a different init() (kind {}, need {}).",
            query,
            static_cast<int>(m_kind),
            static_cast<int>(expected));
    }
    require_exact_built(query);
}

/**
 * The 3D point and segment queries work against either 3D envelope, so they check only that
 * this is not the 2D one -- and that its exact structure actually exists.
 */
void Envelope::require_exact_3d(const char* query) const
{
    if (m_kind != Kind::Triangles3d && m_kind != Kind::Edges3d) {
        log_and_throw_error(
            "Exact {} query against an envelope built by a different init() (kind {}).",
            query,
            static_cast<int>(m_kind));
    }
    require_exact_built(query);
}

void Envelope::require_exact_built(const char* query) const
{
    // Two ways to arrive with no exact structure, both silent without this check. The edge and
    // 2D overloads only build theirs when use_exact was already set at init time, so a flag
    // flipped afterwards would query an empty envelope; and any overload given eps <= 0 skips
    // the build, because a zero-width exact envelope rejects everything. Triangles3d used to be
    // exempt here -- it builds unconditionally -- but that exemption stopped being true once the
    // eps guard applied to it too.
    if (!m_exact_built) {
        log_and_throw_error(
            "Exact {} query against an envelope with no exact structure: init() was given a "
            "non-positive epsilon, or use_exact was set after an init() that built only the "
            "sampled envelope. Re-init with a positive epsilon and the flag already set.",
            query);
    }
}

bool Envelope::is_outside(const Eigen::Vector3d& pts) const
{
    if (disabled) return false;
    if (empty()) return true;
    if (zero_width) return zw_outside(pts);
    if (use_exact) {
        // Points work against either 3D envelope, so both kinds are accepted here; only a 2D
        // one is wrong, and that is what the check catches.
        require_exact_3d("3D point");
        return exact_envelope.is_outside(pts);
    }
    double dist2 = squared_distance(pts);

    return (dist2 > eps2);
}

bool Envelope::is_outside(const Eigen::Vector2d& pts) const
{
    if (!disabled && empty()) return true;
    if (!disabled && zero_width) return zw_outside(pts);
    // The 2D exact envelope is its own object, so this cannot go through the 3D overload the
    // way the sampled path does -- that would consult an exact_envelope no 2D init ever
    // filled in, and an empty FastEnvelope answers "outside" for every query.
    if (!disabled && use_exact && m_kind == Kind::Edges2d) {
        require_exact_built("2D point");
        return exact_envelope_2d.is_outside(pts);
    }
    return is_outside(Vector3d(pts[0], pts[1], 0));
}

bool Envelope::samples_outside_parallel(const std::vector<Vector3d>& ps) const
{
    // The serial loop below visits the samples from the middle on, wrapping around, so that a
    // triangle that leaves the envelope tends to be caught early; chunks follow the same order.
    const size_t n = ps.size();
    const size_t start = n / 2;
    std::atomic<bool> outside{false};
    std::atomic<size_t> next{0};
    const auto work = [&]() {
        for (;;) {
            const size_t begin = next.fetch_add(kParallelChunk, std::memory_order_relaxed);
            if (begin >= n) return;
            const size_t end = std::min(n, begin + kParallelChunk);
            // The serial loop's hinted walk, restarted for each chunk.
            double sq_dist = std::numeric_limits<double>::max();
            Vector3d nearest;
            int prev_facet = -1;
            for (size_t j = begin; j < end; ++j) {
                if (outside.load(std::memory_order_relaxed)) return;
                const Vector3d& p = ps[(start + j) % n];
                if (prev_facet != -1) {
                    m_bvh->point_facet_distance(p, prev_facet, nearest, sq_dist);
                }
                if (sq_dist > eps2) {
                    m_bvh->facet_in_envelope_with_hint(p, eps2, prev_facet, nearest, sq_dist);
                }
                if (sq_dist > eps2) {
                    outside.store(true, std::memory_order_relaxed);
                    return;
                }
            }
        }
    };
    threading::task_group tg;
    const size_t n_chunks = (n + kParallelChunk - 1) / kParallelChunk;
    for (size_t helpers = 1; helpers < size_t(m_max_threads) && helpers < n_chunks; ++helpers) {
        if (!tg.try_run(work)) break; // no idle worker left: the rest is this thread's
    }
    work();
    tg.wait();
    return outside.load(std::memory_order_relaxed);
}

bool Envelope::is_outside(const std::array<Eigen::Vector3d, 3>& tri) const
{
    if (disabled) return false;
    if (empty()) return true;
    if (zero_width) return zw_outside(tri);
    if (use_exact) {
        require_exact_kind(Kind::Triangles3d, "triangle");
        return exact_envelope.is_outside(tri);
    }
    std::array<Vector3d, 3> vs = {
        {Vector3d(tri[0][0], tri[0][1], tri[0][2]),
         Vector3d(tri[1][0], tri[1][1], tri[1][2]),
         Vector3d(tri[2][0], tri[2][1], tri[2][2])}};
    static thread_local std::vector<Vector3d> ps;
    const ReleaseIfLarge release{ps};
    ps.clear();


    sampleTriangle(vs, ps, sampling_dist);

    // Large triangles are few, but each is thousands of BVH queries. In tetwild's input
    // simplification of a set of EMI cell surfaces, the 2% of queries with 512 or more samples
    // took almost 40% of the envelope time, and the largest came nearly all from coarsening one
    // cell's flat faces -- so from two or three partitions, with every other thread done.
    if (m_max_threads > 1 && ps.size() >= kParallelSamples) return samples_outside_parallel(ps);

    size_t num_queries = 0;
    size_t num_samples = ps.size();

    double bvh_sq_dist = std::numeric_limits<double>::max();
    Vector3d bvh_nearest_point;
    int bvh_prev_facet = -1;

    size_t cnt = 0;
    const size_t ps_size = ps.size();
    for (size_t i = ps_size / 2; i < ps.size(); i = (i + 1) % ps_size) { // check from the middle

        const Vector3d& bvh_p = ps[i];
        if (bvh_prev_facet != -1) {
            m_bvh->point_facet_distance(bvh_p, bvh_prev_facet, bvh_nearest_point, bvh_sq_dist);
        }
        if (bvh_sq_dist > eps2) {
            m_bvh->facet_in_envelope_with_hint(
                bvh_p,
                eps2,
                bvh_prev_facet,
                bvh_nearest_point,
                bvh_sq_dist);
        }

        ++num_queries;

        if (bvh_sq_dist > eps2) {
            wmtk::logger().trace("num_queries {} / {}", num_queries, num_samples);
            return true;
        }
        cnt++;
        if (cnt >= ps_size) {
            break;
        }
    }


    wmtk::logger().trace("num_queries {} / {}", num_queries, num_samples);
    return false;
}

bool Envelope::is_outside(const std::array<Vector3d, 2>& edge) const
{
    if (disabled) return false;
    if (empty()) return true;
    if (zero_width) return zw_outside(edge);
    if (use_exact) {
        // Exact for both 3D envelope kinds: a segment is inside when it is covered by the
        // union of the prisms (Triangles3d) or the hexahedra (Edges3d), which fast-envelope
        // decides without sampling. The sampled path below can only test finitely many points
        // on the segment, so it pays for that with the eps/2 shrink in eps2_edge; this does not.
        require_exact_3d("3D segment");
        return exact_envelope.is_outside(edge[0], edge[1]);
    }
    static thread_local std::vector<Vector3d> pts;
    const ReleaseIfLarge release{pts};
    pts.clear();

    // N > L / sampling_dist, so the spacing L/N is strictly below sampling_dist and every
    // point of the segment is within sampling_dist/2 of a sample. eps2_edge is the radius
    // that turns "every sample inside" into "the whole segment inside eps"; see the header.
    const int N = (edge[0] - edge[1]).norm() / sampling_dist + 1;
    pts.reserve(N);

    for (int n = 0; n <= N; n++) {
        Vector3d tmp = edge[0] * (double(n) / N) + edge[1] * (double(N - n) / N);
        pts.push_back(tmp);
    }

    double sq_dist;
    Vector3d nearest_point;
    for (size_t i = 0; i < pts.size(); ++i) {
        m_bvh->nearest_facet(pts[i], nearest_point, sq_dist);
        if (sq_dist > eps2_edge) {
            wmtk::logger().trace("fail envelope check 5");
            return true;
        }
    }

    return false;
}

bool Envelope::is_outside(const std::array<Vector2d, 2>& edge) const
{
    if (!disabled && empty()) return true;
    if (!disabled && zero_width) return zw_outside(edge);
    if (!disabled && use_exact && m_kind == Kind::Edges2d) {
        require_exact_built("2D segment");
        return exact_envelope_2d.is_outside(edge[0], edge[1]);
    }
    std::array<Vector3d, 2> e;
    for (size_t i = 0; i < edge.size(); ++i) {
        e[i] = Vector3d(edge[i][0], edge[i][1], 0);
    }
    return is_outside(e);
}


double Envelope::nearest_point(const Eigen::Vector3d& pts, Eigen::Vector3d& result) const
{
    require_primitives("nearest point");
    double dist;
    m_bvh->nearest_facet(pts, result, dist);
    return dist;
}
double Envelope::nearest_point(const Eigen::Vector2d& pts, Eigen::Vector2d& result) const
{
    require_primitives("nearest point");
    double dist;
    m_bvh->nearest_facet(pts, result, dist);
    return dist;
}

double Envelope::nearest_point_feature(
    const Eigen::Vector2d& p,
    Eigen::Vector2d& result,
    bool& on_corner,
    Eigen::Vector2d& seg_normal,
    int& feature_id) const
{
    assert(!m_v2.empty() && !m_e2.empty());
    require_primitives("nearest feature point");
    // nearest_facet returns SimpleBVH's INTERNAL primitive index (only intersect_box maps
    // back to input ids), so the id cannot index the input arrays. Box-query the foot point
    // (intersect_box does map) and classify against the candidates, keeping the closest.
    Eigen::Vector2d nearest;
    double sq_dist;
    m_bvh->nearest_facet(p, nearest, sq_dist);

    std::vector<unsigned int> candidates;
    const double pad = 1e-9 + 1e-9 * std::sqrt(sq_dist);
    // The BVH stores 2D data lifted to z = 0; query with a 3D box spanning it.
    const Eigen::Vector3d lo(nearest[0] - pad, nearest[1] - pad, -pad);
    const Eigen::Vector3d hi(nearest[0] + pad, nearest[1] + pad, pad);
    m_bvh->intersect_box(lo, hi, candidates);
    assert(!candidates.empty());

    double best = std::numeric_limits<double>::max();
    for (const unsigned int fid : candidates) {
        if (fid >= m_e2.size()) {
            log_and_throw_error("nearest_point_feature: candidate id {} out of range", fid);
        }
        const Eigen::Vector2d a = m_v2[m_e2[fid][0]];
        const Eigen::Vector2d b = m_v2[m_e2[fid][1]];
        const Eigen::Vector2d ab = b - a;
        const double len2 = ab.squaredNorm();
        // Recompute the foot on the candidate so classification and the returned point come
        // from the same arithmetic (the BVH's own foot can differ in the last ulp).
        const double t = len2 > 0 ? (p - a).dot(ab) / len2 : 0.0;
        Eigen::Vector2d foot;
        bool corner;
        int id;
        if (len2 <= 0 || t <= 0) {
            foot = a;
            corner = true;
            id = m_e2[fid][0]; // polyline vertex index: canonical across both segments
        } else if (t >= 1) {
            foot = b;
            corner = true;
            id = m_e2[fid][1];
        } else {
            foot = a + t * ab;
            corner = false;
            id = int(fid);
        }
        const double d2 = (p - foot).squaredNorm();
        if (d2 < best) {
            best = d2;
            result = foot;
            on_corner = corner;
            feature_id = id;
            if (!corner) {
                seg_normal = Eigen::Vector2d(-ab[1], ab[0]) / std::sqrt(len2);
            }
        }
    }
    return best;
}

double Envelope::nearest_point_feature(
    const Eigen::Vector3d& p,
    Eigen::Vector3d& result,
    int& feature_dim,
    Eigen::Vector3d& dir,
    long long& feature_id) const
{
    assert(!m_v3.empty());
    require_primitives("nearest feature point");
    Eigen::Vector3d nearest;
    double sq_dist;
    m_bvh->nearest_facet(p, nearest, sq_dist);

    std::vector<unsigned int> candidates;
    const double pad = 1e-9 + 1e-9 * std::sqrt(sq_dist);
    const Eigen::Vector3d lo = nearest.array() - pad;
    const Eigen::Vector3d hi = nearest.array() + pad;
    m_bvh->intersect_box(lo, hi, candidates);
    assert(!candidates.empty());

    const long long nv = (long long)m_v3.size();
    double best = std::numeric_limits<double>::max();

    if (m_kind == Kind::Edges3d) {
        // Curve envelope: segment interiors are rank-two regions (free along the segment
        // only), endpoints isotropic.
        for (const unsigned int fid : candidates) {
            if (fid >= m_e3.size()) {
                log_and_throw_error("nearest_point_feature: candidate id {} out of range", fid);
            }
            const Eigen::Vector3d a = m_v3[m_e3[fid][0]];
            const Eigen::Vector3d b = m_v3[m_e3[fid][1]];
            const Eigen::Vector3d ab = b - a;
            const double len2 = ab.squaredNorm();
            const double t = len2 > 0 ? (p - a).dot(ab) / len2 : 0.0;
            Eigen::Vector3d foot, fdir(0, 0, 0);
            int fdim = 0;
            long long id;
            if (len2 <= 0 || t <= 0) {
                foot = a;
                id = m_e3[fid][0];
            } else if (t >= 1) {
                foot = b;
                id = m_e3[fid][1];
            } else {
                foot = a + t * ab;
                fdim = 1;
                fdir = ab / std::sqrt(len2);
                id = (long long)fid + nv; // segment ids after vertex ids: distinct spaces
            }
            const double d2 = (p - foot).squaredNorm();
            if (d2 < best) {
                best = d2;
                result = foot;
                feature_dim = fdim;
                dir = fdir;
                feature_id = id;
            }
        }
        return best;
    }

    assert(!m_f3.empty());
    for (const unsigned int fid : candidates) {
        if (fid >= m_f3.size()) {
            log_and_throw_error("nearest_point_feature: candidate id {} out of range", fid);
        }
        const Eigen::Vector3i& tri = m_f3[fid];
        const Eigen::Vector3d a = m_v3[tri[0]];
        const Eigen::Vector3d b = m_v3[tri[1]];
        const Eigen::Vector3d c = m_v3[tri[2]];

        Eigen::Vector3d foot, fdir(0, 0, 0);
        int fdim = 0;
        long long id = tri[0];

        // Ericson, "Real-Time Collision Detection": closest point on triangle, by region.
        const Eigen::Vector3d ab = b - a, ac = c - a, ap = p - a;
        const double d1 = ab.dot(ap), d2v = ac.dot(ap);
        const Eigen::Vector3d bp = p - b;
        const double d3 = ab.dot(bp), d4 = ac.dot(bp);
        const Eigen::Vector3d cp = p - c;
        const double d5 = ab.dot(cp), d6 = ac.dot(cp);
        const double vc = d1 * d4 - d3 * d2v;
        const double vb = d5 * d2v - d1 * d6;
        const double va = d3 * d6 - d5 * d4;

        auto vertex_case = [&](int local) {
            foot = m_v3[tri[local]];
            fdim = 0;
            id = tri[local];
        };
        auto edge_case = [&](int l0, int l1, double t) {
            const Eigen::Vector3d e0 = m_v3[tri[l0]];
            const Eigen::Vector3d e1 = m_v3[tri[l1]];
            foot = e0 + t * (e1 - e0);
            fdim = 1;
            fdir = (e1 - e0).normalized();
            const long long l = std::min(tri[l0], tri[l1]);
            const long long h = std::max(tri[l0], tri[l1]);
            id = l * nv + h;
        };

        if (d1 <= 0 && d2v <= 0) {
            vertex_case(0);
        } else if (d3 >= 0 && d4 <= d3) {
            vertex_case(1);
        } else if (vc <= 0 && d1 >= 0 && d3 <= 0) {
            edge_case(0, 1, d1 / (d1 - d3));
        } else if (d6 >= 0 && d5 <= d6) {
            vertex_case(2);
        } else if (vb <= 0 && d2v >= 0 && d6 <= 0) {
            edge_case(0, 2, d2v / (d2v - d6));
        } else if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
            edge_case(1, 2, (d4 - d3) / ((d4 - d3) + (d5 - d6)));
        } else {
            const double denom = 1.0 / (va + vb + vc);
            const Eigen::Vector3d n = ab.cross(ac);
            const double nn = n.norm();
            if (nn <= 0) {
                vertex_case(0); // degenerate triangle: no face region exists
            } else {
                foot = a + ab * (vb * denom) + ac * (vc * denom);
                fdim = 2;
                fdir = n / nn;
                id = fid;
            }
        }

        const double d2foot = (p - foot).squaredNorm();
        if (d2foot < best) {
            best = d2foot;
            result = foot;
            feature_dim = fdim;
            dir = fdir;
            feature_id = fdim == 2 ? (long long)fid : id;
        }
    }
    return best;
}

double Envelope::squared_distance(const Eigen::Vector3d& p) const
{
    require_primitives("nearest point");
    double d2;
    SimpleBVH::Vector3d out;
    m_bvh->nearest_facet(p, out, d2);
    return d2;
}

double Envelope::squared_distance(const Eigen::Vector2d& p) const
{
    require_primitives("nearest point");
    double d2;
    SimpleBVH::Vector2d out;
    m_bvh->nearest_facet(p, out, d2);
    return d2;
}

namespace {

// The per-primitive queries' arithmetic: the closest point on a triangle and the distance
// between two segments (Ericson, Real-Time Collision Detection 5.1.5 and 5.1.9), and an exact
// crossing test of a segment against a triangle or, in 2D, another segment.
//
// The same arithmetic does not give the same bits under every Eigen configuration. A unit compiled
// with EIGEN_DONT_VECTORIZE -- which ipc-toolkit exports PUBLIC when its SIMD is on, as
// cmake/recipes/ipc_toolkit.cmake no longer has it -- sums a 3-vector dot product as
// x0 y0 + (x1 y1 + x2 y2), and this file, vectorized, as (x0 y0 + x1 y1) + x2 y2. MEASURED on
// arm64: the two dot() differ in 31% of random pairs, norm() in 12%. Nothing here depends on
// either order; a caller that compares these results with a copy of the arithmetic built there
// must allow for rounding.

/// The point of triangle abc closest to p and the feature it lies on (Ericson, Real-Time
/// Collision Detection 5.1.5): kind 0 a vertex, 1 an edge of direction `edge`, 2 the interior.
Eigen::Vector3d triangle_foot(
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& p,
    int& kind,
    Eigen::Vector3d& edge)
{
    const Eigen::Vector3d ab = b - a, ac = c - a, ap = p - a;
    Eigen::Vector3d foot;
    kind = 2;
    edge = Eigen::Vector3d::Zero();
    const double d1 = ab.dot(ap), d2 = ac.dot(ap);
    const Eigen::Vector3d bp = p - b;
    const double d3 = ab.dot(bp), d4 = ac.dot(bp);
    const Eigen::Vector3d cp = p - c;
    const double d5 = ab.dot(cp), d6 = ac.dot(cp);
    const double vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6, va = d3 * d6 - d5 * d4;
    if (d1 <= 0. && d2 <= 0.) {
        foot = a, kind = 0;
    } else if (d3 >= 0. && d4 <= d3) {
        foot = b, kind = 0;
    } else if (vc <= 0. && d1 >= 0. && d3 <= 0.) {
        foot = a + d1 / (d1 - d3) * ab, kind = 1, edge = ab;
    } else if (d6 >= 0. && d5 <= d6) {
        foot = c, kind = 0;
    } else if (vb <= 0. && d2 >= 0. && d6 <= 0.) {
        foot = a + d2 / (d2 - d6) * ac, kind = 1, edge = ac;
    } else if (va <= 0. && (d4 - d3) >= 0. && (d5 - d6) >= 0.) {
        foot = b + (d4 - d3) / ((d4 - d3) + (d5 - d6)) * (c - b), kind = 1, edge = c - b;
    } else {
        const double den = 1. / (va + vb + vc);
        foot = a + ab * (vb * den) + ac * (vc * den);
    }
    return foot;
}

/// The point of segment ab closest to p, by nearest_point_feature()'s arithmetic (either
/// dimension): kind 0 an endpoint (or the point, when a = b), 1 the interior, of direction `edge`.
template <typename Vec>
Vec segment_foot(const Vec& a, const Vec& b, const Vec& p, int& kind, Vec& edge)
{
    const Vec ab = b - a;
    const double len2 = ab.squaredNorm();
    const double t = len2 > 0 ? (p - a).dot(ab) / len2 : 0.0;
    kind = 0;
    edge = Vec::Zero();
    if (len2 <= 0 || t <= 0) return a;
    if (t >= 1) return b;
    kind = 1;
    edge = ab;
    return a + t * ab;
}

/// The distance from p to its foot on a feature of kind `kind` (its dimension; direction `edge`
/// when 1), with the derivatives of the distance to that feature in DIM dimensions: gradient
/// u = (p - foot)/d; Hessian 0 on a feature of dimension DIM - 1 (a triangle's interior in 3D, a
/// segment's interior in 2D: d is affine there), (I - u u^T - e e^T)/d on a 3D edge or segment,
/// (I - u u^T)/d at a vertex, an endpoint or a point. Both 0 at d = 0. In 2D the interior case
/// is the zero matrix exactly, as EuclideanOffsetPotential<2>::hessian() returns it, rather
/// than I - u u^T - e e^T, which is 0 only up to rounding.
template <int DIM>
double feature_distance(
    const Eigen::Matrix<double, DIM, 1>& p,
    const Eigen::Matrix<double, DIM, 1>& foot,
    const int kind,
    const Eigen::Matrix<double, DIM, 1>& edge,
    Eigen::Matrix<double, DIM, 1>* grad,
    Eigen::Matrix<double, DIM, DIM>* hess)
{
    using Vec = Eigen::Matrix<double, DIM, 1>;
    using Mat = Eigen::Matrix<double, DIM, DIM>;
    const double d = (p - foot).norm();
    if (grad) *grad = d > 0. ? Vec((p - foot) / d) : Vec::Zero();
    if (hess) {
        hess->setZero();
        if (d > 0. && kind < DIM - 1) {
            const Vec u = (p - foot) / d;
            *hess = Mat::Identity() - u * u.transpose();
            if (kind == 1) {
                const Vec e = edge.normalized();
                *hess -= e * e.transpose();
            }
            *hess /= d;
        }
    }
    return d;
}

/// The distance between segments p1 q1 and p2 q2, in either dimension: the closest pair of their
/// lines clamped to both segments (Ericson, Real-Time Collision Detection 5.1.9). A zero-length
/// segment is its point; parallel segments (a e - b^2 = 0, or below 0 by rounding) start from
/// s = 0, and the clamping then finds the pair at an endpoint, where parallel segments attain
/// their distance.
template <typename Vec>
double segment_distance(const Vec& p1, const Vec& q1, const Vec& p2, const Vec& q2)
{
    const Vec d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    const double a = d1.squaredNorm(), e = d2.squaredNorm(), f = d2.dot(r);
    if (a == 0. && e == 0.) return r.norm();
    double s = 0., t = 0.;
    if (a == 0.) {
        t = std::clamp(f / e, 0., 1.);
    } else {
        const double c = d1.dot(r);
        if (e == 0.) {
            s = std::clamp(-c / a, 0., 1.);
        } else {
            const double b = d1.dot(d2), denom = a * e - b * b;
            if (denom > 0.) s = std::clamp((b * f - c * e) / denom, 0., 1.);
            t = (b * s + f) / e;
            if (t < 0.) {
                t = 0.;
                s = std::clamp(-c / a, 0., 1.);
            } else if (t > 1.) {
                t = 1.;
                s = std::clamp((b - c) / a, 0., 1.);
            }
        }
    }
    return ((p1 + s * d1) - (p2 + t * d2)).norm();
}

/// Whether segment pq crosses triangle abc: p and q strictly on opposite sides of its plane, and
/// the line pq through the closed triangle (the three orientations of pq against its edges of
/// one sign or 0). Exact signs: a crossing is never decided on rounding. A contact with p or q on
/// the plane is not a crossing here; it is a corner-to-triangle distance at 0.
bool segment_crosses_triangle(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& q,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c)
{
    using wmtk::utils::predicates::orient3d;
    const int sp = int(orient3d(a, b, c, p)), sq = int(orient3d(a, b, c, q));
    if (sp * sq >= 0) return false;
    const int s1 = int(orient3d(p, q, a, b)), s2 = int(orient3d(p, q, b, c)),
              s3 = int(orient3d(p, q, c, a));
    return (s1 >= 0 && s2 >= 0 && s3 >= 0) || (s1 <= 0 && s2 <= 0 && s3 <= 0);
}

/// The 2D counterpart: whether segments pq and ab cross, each one's endpoints strictly on the
/// two sides of the other's line. Exact signs, as above. A contact with an endpoint on the other
/// segment (touching, or collinear overlap) is not a crossing here; it is an endpoint distance at
/// 0, which segment_distance() finds.
bool segments_cross(
    const Eigen::Vector2d& p,
    const Eigen::Vector2d& q,
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b)
{
    using wmtk::utils::predicates::orient2d;
    const int sa = int(orient2d(p, q, a)), sb = int(orient2d(p, q, b));
    if (sa * sb >= 0) return false;
    const int sp = int(orient2d(a, b, p)), sq = int(orient2d(a, b, q));
    return sp * sq < 0;
}

} // namespace

void Envelope::require_primitives(const char* query) const
{
    if (!m_bvh) {
        log_and_throw_error(
            "{} query on an envelope with no primitives: init() was given none, or not called.",
            query);
    }
}

void Envelope::require_primitive_query(const int dim, const char* query) const
{
    require_primitives(query);
    const bool built_2d = m_kind == Kind::Edges2d;
    if (dim == 3 && built_2d) {
        log_and_throw_error(
            "{} is a 3D query, and this envelope was built from 2D segments; use the 2D one.",
            query);
    }
    if (dim == 2 && !built_2d) {
        log_and_throw_error(
            "{} is a 2D query, and this envelope was built from 3D primitives; use the 3D one.",
            query);
    }
}

void Envelope::require_primitive(const int64_t id, const int dim, const char* query) const
{
    require_primitive_query(dim, query);
    const size_t n = m_kind == Kind::Triangles3d ? m_f3.size()
                     : m_kind == Kind::Edges3d   ? m_e3.size()
                                                 : m_e2.size();
    if (id < 0 || size_t(id) >= n) {
        log_and_throw_error("{}: primitive id {} out of range [0, {}).", query, id, n);
    }
}

void Envelope::primitives_in_box(
    const Eigen::Vector3d& lo,
    const Eigen::Vector3d& hi,
    std::vector<int64_t>& ids) const
{
    require_primitive_query(3, "primitives_in_box (3D)");
    std::vector<unsigned int> list;
    m_bvh->intersect_box(lo, hi, list);
    ids.assign(list.begin(), list.end());
    std::sort(ids.begin(), ids.end());
}

void Envelope::primitives_in_box(
    const Eigen::Vector2d& lo,
    const Eigen::Vector2d& hi,
    std::vector<int64_t>& ids) const
{
    require_primitive_query(2, "primitives_in_box (2D)");
    // The tree holds the 2D input lifted to z = 0, with boxes of zero thickness there, so the
    // query box is lifted the same way; the closed comparison keeps z in [0, 0] meeting them.
    std::vector<unsigned int> list;
    m_bvh->intersect_box(Eigen::Vector3d(lo[0], lo[1], 0), Eigen::Vector3d(hi[0], hi[1], 0), list);
    ids.assign(list.begin(), list.end());
    std::sort(ids.begin(), ids.end());
}

double Envelope::primitive_distance(
    const int64_t id,
    const Eigen::Vector3d& p,
    Eigen::Vector3d* grad,
    Eigen::Matrix3d* hess) const
{
    require_primitive(id, 3, "primitive_distance (3D)");
    int kind = 2; // 0 vertex, 1 edge (direction `edge`), 2 interior
    Eigen::Vector3d edge;
    Eigen::Vector3d foot;
    if (m_kind == Kind::Triangles3d) {
        const Eigen::Vector3i& f = m_f3[size_t(id)];
        foot = triangle_foot(m_v3[f[0]], m_v3[f[1]], m_v3[f[2]], p, kind, edge);
    } else {
        const Eigen::Vector2i& e = m_e3[size_t(id)];
        foot = segment_foot(m_v3[e[0]], m_v3[e[1]], p, kind, edge);
    }
    return feature_distance<3>(p, foot, kind, edge, grad, hess);
}

double Envelope::primitive_distance(
    const int64_t id,
    const Eigen::Vector2d& p,
    Eigen::Vector2d* grad,
    Eigen::Matrix2d* hess) const
{
    require_primitive(id, 2, "primitive_distance (2D)");
    int kind = 0; // 0 endpoint or point, 1 interior (direction `edge`)
    Eigen::Vector2d edge;
    const Eigen::Vector2i& e = m_e2[size_t(id)];
    const Eigen::Vector2d foot = segment_foot(m_v2[e[0]], m_v2[e[1]], p, kind, edge);
    return feature_distance<2>(p, foot, kind, edge, grad, hess);
}

double Envelope::primitive_triangle_distance(
    const int64_t id,
    const std::array<Eigen::Vector3d, 3>& tri) const
{
    require_primitive(id, 3, "primitive_triangle_distance");
    const Eigen::Vector3d &a = tri[0], &b = tri[1], &c = tri[2];
    int kind = 2;
    Eigen::Vector3d edge;
    if (m_kind == Kind::Edges3d) {
        const Eigen::Vector2i& e = m_e3[size_t(id)];
        const Eigen::Vector3d& s0 = m_v3[e[0]];
        const Eigen::Vector3d& s1 = m_v3[e[1]];
        // A point primitive: its distance to tri, and nothing else. The segment terms below
        // would reduce to point-to-edge distances, never smaller than this one but for rounding.
        if (e[0] == e[1]) return (s0 - triangle_foot(a, b, c, s0, kind, edge)).norm();
        if (segment_crosses_triangle(s0, s1, a, b, c)) return 0.;
        double m = std::numeric_limits<double>::infinity();
        m = std::min(m, (s0 - triangle_foot(a, b, c, s0, kind, edge)).norm());
        m = std::min(m, (s1 - triangle_foot(a, b, c, s1, kind, edge)).norm());
        for (int k = 0; k < 3; ++k) {
            m = std::min(m, segment_distance(s0, s1, tri[size_t(k)], tri[size_t((k + 1) % 3)]));
        }
        return m;
    }
    // A the primitive, B the query triangle: an exact crossing of an edge of either through the
    // other gives 0; otherwise the min of the 6 corner-to-triangle and 9 edge-edge distances.
    const Eigen::Vector3i& f = m_f3[size_t(id)];
    const std::array<Eigen::Vector3d, 3> A = {{m_v3[f[0]], m_v3[f[1]], m_v3[f[2]]}};
    const std::array<Eigen::Vector3d, 3>& B = tri;
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        if (segment_crosses_triangle(A[size_t(i)], A[size_t(j)], a, b, c) ||
            segment_crosses_triangle(B[size_t(i)], B[size_t(j)], A[0], A[1], A[2])) {
            return 0.;
        }
    }
    double m = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        m = std::min(m, primitive_distance(id, B[size_t(i)]));
        m = std::min(m, (A[size_t(i)] - triangle_foot(a, b, c, A[size_t(i)], kind, edge)).norm());
        for (int k = 0; k < 3; ++k) {
            m = std::min(
                m,
                segment_distance(
                    A[size_t(i)],
                    A[size_t((i + 1) % 3)],
                    B[size_t(k)],
                    B[size_t((k + 1) % 3)]));
        }
    }
    return m;
}

double Envelope::primitive_segment_distance(
    const int64_t id,
    const std::array<Eigen::Vector2d, 2>& seg) const
{
    require_primitive(id, 2, "primitive_segment_distance");
    // The 2D counterpart of primitive_triangle_distance(): 0 on an exact crossing, else the
    // distance between the two segments, which for disjoint segments has an endpoint of one in
    // its closest pair -- and a contact without a crossing is such an endpoint at 0. A point
    // primitive is a zero-length segment, which segment_distance() takes as its point.
    const Eigen::Vector2i& e = m_e2[size_t(id)];
    const Eigen::Vector2d& s0 = m_v2[e[0]];
    const Eigen::Vector2d& s1 = m_v2[e[1]];
    if (segments_cross(s0, s1, seg[0], seg[1])) return 0.;
    return segment_distance(s0, s1, seg[0], seg[1]);
}


void Envelope::init(const Eigen::MatrixXd& V, const Eigen::MatrixXi& F, const double eps)
{
    if (V.cols() == 3 && F.cols() == 3) {
        std::vector<Eigen::Vector3d> v(V.rows());
        std::vector<Eigen::Vector3i> f(F.rows());
        for (int i = 0; i < V.rows(); ++i) v[i] = V.row(i);
        for (int i = 0; i < F.rows(); ++i) f[i] = F.row(i);
        init(v, f, eps);
    } else if (V.cols() == 3 && F.cols() == 2) {
        std::vector<Eigen::Vector3d> v(V.rows());
        std::vector<Eigen::Vector2i> e(F.rows());
        for (int i = 0; i < V.rows(); ++i) v[i] = V.row(i);
        for (int i = 0; i < F.rows(); ++i) e[i] = F.row(i);
        init(v, e, eps);
    } else if (V.cols() == 2 && F.cols() == 2) {
        std::vector<Eigen::Vector2d> v(V.rows());
        std::vector<Eigen::Vector2i> e(F.rows());
        for (int i = 0; i < V.rows(); ++i) v[i] = V.row(i);
        for (int i = 0; i < F.rows(); ++i) e[i] = F.row(i);
        init(v, e, eps);
    } else {
        log_and_throw_error(
            "Envelope::init: unsupported shape V {}x{}, F {}x{}",
            V.rows(),
            V.cols(),
            F.rows(),
            F.cols());
    }
}

bool Envelope::first_sample_outside(const std::array<Eigen::Vector3d, 3>& tri) const
{
    if (disabled || use_exact || empty() || !m_bvh) return false;
    static thread_local std::vector<Vector3d> ps;
    const ReleaseIfLarge release{ps};
    ps.clear();
    sampleTriangle(tri, ps, sampling_dist);
    if (ps.empty()) return false;
    // The same first step as is_outside's loop: the middle sample, without a hint.
    double sq_dist = std::numeric_limits<double>::max();
    Vector3d nearest;
    int prev_facet = -1;
    m_bvh->facet_in_envelope_with_hint(ps[ps.size() / 2], eps2, prev_facet, nearest, sq_dist);
    return sq_dist > eps2;
}

bool Envelope::any_outside(std::vector<TriangleQuery>& queries)
{
    if (queries.size() > 1) {
        for (const auto& [env, tri] : queries) {
            if (env->first_sample_outside(tri)) return true;
        }
        // Farthest centroid first, on the exact envelopes; the others keep their place (key 0),
        // as stable_sort leaves equal keys in order.
        thread_local std::vector<std::pair<double, size_t>> keys;
        keys.clear();
        for (size_t i = 0; i < queries.size(); ++i) {
            const auto& [env, tri] = queries[i];
            const bool exact = env->use_exact && !env->disabled && !env->empty() && env->m_bvh &&
                               env->m_kind == Kind::Triangles3d;
            keys.emplace_back(
                exact ? env->squared_distance(Eigen::Vector3d((tri[0] + tri[1] + tri[2]) / 3.0))
                      : 0.0,
                i);
        }
        std::stable_sort(keys.begin(), keys.end(), [](const auto& a, const auto& b) {
            return a.first > b.first;
        });
        for (const auto& [key, i] : keys) {
            if (queries[i].first->is_outside(queries[i].second)) return true;
        }
        return false;
    }
    for (const auto& [env, tri] : queries) {
        if (env->is_outside(tri)) return true;
    }
    return false;
}

} // namespace wmtk