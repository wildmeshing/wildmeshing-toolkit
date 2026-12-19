// Envelope's zero-width mode (Envelope::zero_width): inside means lying ON the input, decided by
// exact orientation signs and exact comparisons. Queries come at double positions, answered with
// the exact double predicates, and at rational ones (a mesh vertex no double can hold), answered in
// rational arithmetic; the input is doubles either way.
#include "Envelope.hpp"

#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/predicates.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <utility>

namespace wmtk {
namespace {

template <class S, int N>
using Vec = Eigen::Matrix<S, N, 1>;

/// The input's coordinates in the query's arithmetic.
template <class S, int N>
Vec<S, N> lift(const Vec<double, N>& v)
{
    if constexpr (std::is_same_v<S, double>) {
        return v;
    } else {
        Vec<S, N> r;
        for (int i = 0; i < N; ++i) r[i] = Rational(v[i]);
        return r;
    }
}

Rational
orient2_value(const Vec<Rational, 2>& a, const Vec<Rational, 2>& b, const Vec<Rational, 2>& c)
{
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

int orient2(const Vec<double, 2>& a, const Vec<double, 2>& b, const Vec<double, 2>& c)
{
    return utils::predicates::detail::orient2d_sign(a[0], a[1], b[0], b[1], c[0], c[1]);
}
int orient2(const Vec<Rational, 2>& a, const Vec<Rational, 2>& b, const Vec<Rational, 2>& c)
{
    return orient2_value(a, b, c).get_sign();
}

int orient3(
    const Vec<double, 3>& a,
    const Vec<double, 3>& b,
    const Vec<double, 3>& c,
    const Vec<double, 3>& d)
{
    return utils::predicates::detail::orient3d_sign(
        a[0],
        a[1],
        a[2],
        b[0],
        b[1],
        b[2],
        c[0],
        c[1],
        c[2],
        d[0],
        d[1],
        d[2]);
}
int orient3(
    const Vec<Rational, 3>& a,
    const Vec<Rational, 3>& b,
    const Vec<Rational, 3>& c,
    const Vec<Rational, 3>& d)
{
    const Vec<Rational, 3> u = b - a, v = c - a, w = d - a;
    const Rational det = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) +
                         u[2] * (v[0] * w[1] - v[1] * w[0]);
    return det.get_sign();
}

/// p with coordinate d dropped, the other two in cyclic order: every plane that does not contain
/// axis d projects one-to-one, and keeps one orientation for all its triangles.
template <class S>
Vec<S, 2> drop(const Vec<S, 3>& p, const int d)
{
    return Vec<S, 2>(p[(d + 1) % 3], p[(d + 2) % 3]);
}

/// The first coordinate whose dropping keeps the triangle (a, b, c) from collapsing, and the sign
/// of its orientation there; {-1, 0} when it is degenerate (its three projections are).
template <class S>
std::pair<int, int> plane_axis(const Vec<S, 3>& a, const Vec<S, 3>& b, const Vec<S, 3>& c)
{
    for (int d = 0; d < 3; ++d) {
        const int s = orient2(drop(a, d), drop(b, d), drop(c, d));
        if (s != 0) return {d, s};
    }
    return {-1, 0};
}

/// Are a, b, c on one line? In 3D: when all three coordinate projections are, the cross product's
/// three components being those orientations.
template <class S>
bool collinear(const Vec<S, 2>& a, const Vec<S, 2>& b, const Vec<S, 2>& c)
{
    return orient2(a, b, c) == 0;
}
template <class S>
bool collinear(const Vec<S, 3>& a, const Vec<S, 3>& b, const Vec<S, 3>& c)
{
    for (int d = 0; d < 3; ++d) {
        if (orient2(drop(a, d), drop(b, d), drop(c, d)) != 0) return false;
    }
    return true;
}

/// A query coordinate's box bound, outward: a rational coordinate's nearest double may lie on
/// either side of it.
double lower(const double x)
{
    return x;
}
double upper(const double x)
{
    return x;
}
double lower(const Rational& x)
{
    return std::nextafter(x.to_double(), -std::numeric_limits<double>::infinity());
}
double upper(const Rational& x)
{
    return std::nextafter(x.to_double(), std::numeric_limits<double>::infinity());
}

/// Does the closed segment (p, q) meet the open triangle t, counter-clockwise? By separating
/// lines: a closed convex set and an open one are disjoint exactly when a line has the first in
/// one closed half-plane and the second's closure in the other, and for two polygons one of their
/// edge lines does -- here one of t's (p and q both on or outside it) or the segment's own (t's
/// corners all on one side, or on it).
template <class S>
bool segment_meets_open_triangle(
    const Vec<S, 2>& p,
    const Vec<S, 2>& q,
    const std::array<Vec<S, 2>, 3>& t)
{
    for (int k = 0; k < 3; ++k) {
        const auto& a = t[k];
        const auto& b = t[(k + 1) % 3];
        if (orient2(a, b, p) <= 0 && orient2(a, b, q) <= 0) return false;
    }
    if (p != q) {
        int pos = 0, neg = 0;
        for (const auto& c : t) {
            const int s = orient2(p, q, c);
            pos += s > 0;
            neg += s < 0;
        }
        if (pos == 0 || neg == 0) return false;
    }
    return true;
}

/// Do the open triangles t and g, both counter-clockwise, meet? Separating lines again: they are
/// disjoint exactly when an edge line of one has all of the other on or outside it.
template <class S>
bool open_triangles_meet(const std::array<Vec<S, 2>, 3>& t, const std::array<Vec<S, 2>, 3>& g)
{
    const auto separates = [](const std::array<Vec<S, 2>, 3>& a,
                              const std::array<Vec<S, 2>, 3>& b) {
        for (int k = 0; k < 3; ++k) {
            bool out = true;
            for (int j = 0; j < 3 && out; ++j) out = orient2(a[k], a[(k + 1) % 3], b[j]) <= 0;
            if (out) return true;
        }
        return false;
    };
    return !separates(t, g) && !separates(g, t);
}

/// Do the closed intervals `cover` cover [lo, hi]? Sorts `cover`.
template <class S>
bool covers(std::vector<std::pair<S, S>>& cover, const S& lo, const S& hi)
{
    std::sort(cover.begin(), cover.end(), [](const auto& a, const auto& b) {
        return a.first < b.first;
    });
    S reached = lo;
    for (const auto& [a, b] : cover) {
        if (b < reached) continue;
        if (a > reached) return false; // (reached, a) is covered by none
        reached = b;
        if (!(reached < hi)) return true;
    }
    return !(reached < hi);
}

/// What the zero-width queries read of an envelope, which they may not reach themselves.
struct ZeroWidthInput
{
    const Envelope& env;
    const std::vector<Eigen::Vector3d>& v3;
    const std::vector<Eigen::Vector3i>& f3;
    const std::vector<Eigen::Vector2i>& e3;
    const std::vector<Eigen::Vector2d>& v2;
    const std::vector<Eigen::Vector2i>& e2;
    const std::vector<uint8_t>& bits;

    template <int N>
    const std::vector<Vec<double, N>>& vertices() const
    {
        if constexpr (N == 3) {
            return v3;
        } else {
            return v2;
        }
    }
    template <int N>
    const std::vector<Eigen::Vector2i>& segments() const
    {
        if constexpr (N == 3) {
            return e3;
        } else {
            return e2;
        }
    }

    /// The primitives whose boxes meet the box of `ps`.
    template <class S, int N, size_t M>
    void in_box(const std::array<Vec<S, N>, M>& ps, std::vector<int64_t>& ids) const
    {
        Vec<double, N> lo, hi;
        for (int i = 0; i < N; ++i) {
            lo[i] = lower(ps[0][i]);
            hi[i] = upper(ps[0][i]);
            for (size_t j = 1; j < M; ++j) {
                lo[i] = std::min(lo[i], lower(ps[j][i]));
                hi[i] = std::max(hi[i], upper(ps[j][i]));
            }
        }
        env.primitives_in_box(lo, hi, ids);
    }

    int axis(const int64_t f) const { return (bits[f] >> 4) & 3; }
    bool degenerate(const int64_t f) const { return bits[f] & 8; }
    bool bounds_patch(const int64_t f, const int k) const { return bits[f] & (1 << k); }

    /// Input triangle f in the query's arithmetic, projected along its axis, counter-clockwise.
    template <class S>
    std::array<Vec<S, 2>, 3> projected(const int64_t f, const int d) const
    {
        std::array<Vec<S, 2>, 3> g;
        for (int k = 0; k < 3; ++k) g[k] = drop(lift<S, 3>(v3[f3[f][k]]), d);
        if (orient2(g[0], g[1], g[2]) < 0) std::swap(g[1], g[2]);
        return g;
    }

    /// The triangle t lies on the input surface (see Envelope::zero_width).
    template <class S>
    bool triangle_outside(const std::array<Vec<S, 3>, 3>& t) const
    {
        // A degenerate triangle lies on no plane. A valid mesh has none, and an operation making
        // one is refused by its inversion test anyway.
        const auto [d, st] = plane_axis(t[0], t[1], t[2]);
        if (d < 0) return true;
        thread_local std::vector<int64_t> ids, coplanar;
        in_box(t, ids);
        coplanar.clear();
        for (const int64_t f : ids) {
            if (degenerate(f)) continue;
            bool on = true;
            for (int k = 0; k < 3 && on; ++k) {
                on = orient3(t[0], t[1], t[2], lift<S, 3>(v3[f3[f][k]])) == 0;
            }
            if (on) coplanar.push_back(f);
        }
        if (coplanar.empty()) return true;
        // In t's plane, projected along its axis: t is inside when no patch boundary meets its
        // open interior -- which is then all inside the patch or all outside it -- and some input
        // triangle of the plane meets that interior.
        std::array<Vec<S, 2>, 3> T = {{drop(t[0], d), drop(t[1], d), drop(t[2], d)}};
        if (st < 0) std::swap(T[1], T[2]);
        for (const int64_t f : coplanar) {
            for (int k = 0; k < 3; ++k) {
                if (!bounds_patch(f, k)) continue;
                const Vec<S, 2> p = drop(lift<S, 3>(v3[f3[f][k]]), d);
                const Vec<S, 2> q = drop(lift<S, 3>(v3[f3[f][(k + 1) % 3]]), d);
                if (segment_meets_open_triangle(p, q, T)) return true;
            }
        }
        for (const int64_t f : coplanar) {
            if (open_triangles_meet(T, projected<S>(f, d))) return false;
        }
        return true;
    }

    /// The point p lies on an input triangle.
    template <class S>
    bool point_on_triangles_outside(const Vec<S, 3>& p) const
    {
        thread_local std::vector<int64_t> ids;
        in_box(std::array<Vec<S, 3>, 1>{{p}}, ids);
        for (const int64_t f : ids) {
            if (degenerate(f)) continue;
            const auto& tri = f3[f];
            if (orient3(
                    lift<S, 3>(v3[tri[0]]),
                    lift<S, 3>(v3[tri[1]]),
                    lift<S, 3>(v3[tri[2]]),
                    p) != 0) {
                continue;
            }
            const int d = axis(f);
            const auto g = projected<S>(f, d);
            const Vec<S, 2> P = drop(p, d);
            bool in = true;
            for (int k = 0; k < 3 && in; ++k) in = orient2(g[k], g[(k + 1) % 3], P) >= 0;
            if (in) return false;
        }
        return true;
    }

    /// The segment e lies on the input surface: the input triangles whose planes contain it cover
    /// it. Rational, since where it enters and leaves a triangle is a ratio of orientations.
    bool segment_on_triangles_outside(const std::array<Vec<Rational, 3>, 2>& e) const
    {
        if (e[0] == e[1]) return point_on_triangles_outside(e[0]);
        thread_local std::vector<int64_t> ids;
        in_box(e, ids);
        std::vector<std::pair<Rational, Rational>> cover;
        for (const int64_t f : ids) {
            if (degenerate(f)) continue;
            const auto& tri = f3[f];
            const Vec<Rational, 3> a = lift<Rational, 3>(v3[tri[0]]);
            const Vec<Rational, 3> b = lift<Rational, 3>(v3[tri[1]]);
            const Vec<Rational, 3> c = lift<Rational, 3>(v3[tri[2]]);
            if (orient3(a, b, c, e[0]) != 0 || orient3(a, b, c, e[1]) != 0) continue;
            const int d = axis(f);
            const auto g = projected<Rational>(f, d);
            const Vec<Rational, 2> A = drop(e[0], d), B = drop(e[1], d);
            // The parameters s of A + s (B - A) inside g: each edge's orientation is affine in s,
            // and must not be negative.
            Rational lo(0), hi(1);
            bool empty = false;
            for (int k = 0; k < 3 && !empty; ++k) {
                const Rational oa = orient2_value(g[k], g[(k + 1) % 3], A);
                const Rational ob = orient2_value(g[k], g[(k + 1) % 3], B);
                if (oa == ob) {
                    empty = oa.get_sign() < 0;
                    continue;
                }
                const Rational s = oa / (oa - ob);
                if (ob > oa) {
                    if (s > lo) lo = s;
                } else {
                    if (s < hi) hi = s;
                }
            }
            if (!empty && lo <= hi) cover.emplace_back(lo, hi);
        }
        return !covers(cover, Rational(0), Rational(1));
    }

    /// The point p lies on an input segment, or is an input point (a degenerate segment).
    template <class S, int N>
    bool point_on_segments_outside(const Vec<S, N>& p) const
    {
        thread_local std::vector<int64_t> ids;
        in_box(std::array<Vec<S, N>, 1>{{p}}, ids);
        for (const int64_t i : ids) {
            const auto& seg = segments<N>()[i];
            const Vec<S, N> u = lift<S, N>(vertices<N>()[seg[0]]);
            const Vec<S, N> w = lift<S, N>(vertices<N>()[seg[1]]);
            if (u == w) {
                if (p == u) return false;
                continue;
            }
            if (!collinear(u, w, p)) continue;
            // On the line: within the segment's box is within the segment.
            bool within = true;
            for (int j = 0; j < N && within; ++j) {
                within = std::min(u[j], w[j]) <= p[j] && p[j] <= std::max(u[j], w[j]);
            }
            if (within) return false;
        }
        return true;
    }

    /// The segment e lies on the input curves: the input segments on its line cover it.
    template <class S, int N>
    bool segment_on_segments_outside(const std::array<Vec<S, N>, 2>& e) const
    {
        if (e[0] == e[1]) return point_on_segments_outside<S, N>(e[0]);
        // A coordinate along which e is not constant orders every point of its line.
        int i = 0;
        while (e[0][i] == e[1][i]) ++i;
        thread_local std::vector<int64_t> ids;
        in_box(e, ids);
        std::vector<std::pair<S, S>> cover;
        for (const int64_t k : ids) {
            const auto& seg = segments<N>()[k];
            const Vec<S, N> u = lift<S, N>(vertices<N>()[seg[0]]);
            const Vec<S, N> w = lift<S, N>(vertices<N>()[seg[1]]);
            if (u == w || !collinear(e[0], e[1], u) || !collinear(e[0], e[1], w)) continue;
            cover.emplace_back(std::min(u[i], w[i]), std::max(u[i], w[i]));
        }
        return !covers(cover, std::min(e[0][i], e[1][i]), std::max(e[0][i], e[1][i]));
    }
};

template <int N>
std::array<Vec<Rational, N>, 2> to_rational(const std::array<Vec<double, N>, 2>& e)
{
    return {{lift<Rational, N>(e[0]), lift<Rational, N>(e[1])}};
}

} // namespace

void Envelope::init_zero_width()
{
    m_zw_bits.clear();
    if (!zero_width) return;
    if (!use_exact) {
        log_and_throw_error("Envelope: zero_width is an exact test and needs use_exact.");
    }
    if (m_kind != Kind::Triangles3d) return;

    const auto V = [&](const int i) -> const Eigen::Vector3d& { return m_v3[i]; };
    m_zw_bits.assign(m_f3.size(), 0);
    for (size_t f = 0; f < m_f3.size(); ++f) {
        const auto [d, s] = plane_axis(V(m_f3[f][0]), V(m_f3[f][1]), V(m_f3[f][2]));
        m_zw_bits[f] = d < 0 ? uint8_t(8) : uint8_t(d << 4);
    }
    // Edges by their end positions, not their indices: a soup's copies of one point share its
    // edges.
    std::map<std::array<double, 3>, size_t> at;
    std::vector<size_t> point(m_v3.size());
    for (size_t i = 0; i < m_v3.size(); ++i) {
        point[i] =
            at.emplace(std::array<double, 3>{{m_v3[i][0], m_v3[i][1], m_v3[i][2]}}, at.size())
                .first->second;
    }
    std::map<std::pair<size_t, size_t>, std::vector<std::pair<size_t, int>>> edges;
    for (size_t f = 0; f < m_f3.size(); ++f) {
        if (m_zw_bits[f] & 8) continue;
        for (int k = 0; k < 3; ++k) {
            const size_t u = point[m_f3[f][k]], w = point[m_f3[f][(k + 1) % 3]];
            edges[{std::min(u, w), std::max(u, w)}].emplace_back(f, k);
        }
    }
    // An edge of f bounds f's patch unless a triangle on it lies in f's plane on its other side.
    for (const auto& [key, at_edge] : edges) {
        for (const auto& [f, k] : at_edge) {
            const auto& tri = m_f3[f];
            const int d = (m_zw_bits[f] >> 4) & 3;
            const Eigen::Vector2d a = drop(V(tri[k]), d), b = drop(V(tri[(k + 1) % 3]), d);
            const int side = orient2(a, b, Eigen::Vector2d(drop(V(tri[(k + 2) % 3]), d)));
            bool across = false;
            for (const auto& [g, j] : at_edge) {
                if (g == f) continue;
                const Eigen::Vector3d& c = V(m_f3[g][(j + 2) % 3]);
                if (orient3(V(tri[0]), V(tri[1]), V(tri[2]), c) != 0) continue;
                if (orient2(a, b, Eigen::Vector2d(drop(c, d))) * side < 0) {
                    across = true;
                    break;
                }
            }
            if (!across) m_zw_bits[f] |= uint8_t(1 << k);
        }
    }
}

namespace {
[[noreturn]] void zero_width_kind_error(const char* query, const int kind)
{
    log_and_throw_error("Zero-width {} query against an envelope of kind {}.", query, kind);
}
} // namespace

#define WMTK_ZW_INPUT                                  \
    ZeroWidthInput                                     \
    {                                                  \
        *this, m_v3, m_f3, m_e3, m_v2, m_e2, m_zw_bits \
    }

bool Envelope::zw_outside(const std::array<Eigen::Vector3d, 3>& tri) const
{
    if (m_kind != Kind::Triangles3d) zero_width_kind_error("triangle", int(m_kind));
    return WMTK_ZW_INPUT.triangle_outside<double>(tri);
}
bool Envelope::zw_outside(const std::array<Vector3r, 3>& tri) const
{
    if (m_kind != Kind::Triangles3d) zero_width_kind_error("triangle", int(m_kind));
    return WMTK_ZW_INPUT.triangle_outside<Rational>(tri);
}
bool Envelope::zw_outside(const std::array<Eigen::Vector3d, 2>& edge) const
{
    if (m_kind == Kind::Triangles3d) {
        return WMTK_ZW_INPUT.segment_on_triangles_outside(to_rational<3>(edge));
    }
    if (m_kind != Kind::Edges3d) zero_width_kind_error("3D segment", int(m_kind));
    return WMTK_ZW_INPUT.segment_on_segments_outside<double, 3>(edge);
}
bool Envelope::zw_outside(const std::array<Vector3r, 2>& edge) const
{
    if (m_kind == Kind::Triangles3d) return WMTK_ZW_INPUT.segment_on_triangles_outside(edge);
    if (m_kind != Kind::Edges3d) zero_width_kind_error("3D segment", int(m_kind));
    return WMTK_ZW_INPUT.segment_on_segments_outside<Rational, 3>(edge);
}
bool Envelope::zw_outside(const std::array<Eigen::Vector2d, 2>& edge) const
{
    if (m_kind != Kind::Edges2d) zero_width_kind_error("2D segment", int(m_kind));
    return WMTK_ZW_INPUT.segment_on_segments_outside<double, 2>(edge);
}
bool Envelope::zw_outside(const std::array<Vector2r, 2>& edge) const
{
    if (m_kind != Kind::Edges2d) zero_width_kind_error("2D segment", int(m_kind));
    return WMTK_ZW_INPUT.segment_on_segments_outside<Rational, 2>(edge);
}
bool Envelope::zw_outside(const Eigen::Vector3d& p) const
{
    if (m_kind == Kind::Triangles3d) return WMTK_ZW_INPUT.point_on_triangles_outside<double>(p);
    if (m_kind != Kind::Edges3d) zero_width_kind_error("3D point", int(m_kind));
    return WMTK_ZW_INPUT.point_on_segments_outside<double, 3>(p);
}
bool Envelope::zw_outside(const Vector3r& p) const
{
    if (m_kind == Kind::Triangles3d) return WMTK_ZW_INPUT.point_on_triangles_outside<Rational>(p);
    if (m_kind != Kind::Edges3d) zero_width_kind_error("3D point", int(m_kind));
    return WMTK_ZW_INPUT.point_on_segments_outside<Rational, 3>(p);
}
bool Envelope::zw_outside(const Eigen::Vector2d& p) const
{
    if (m_kind != Kind::Edges2d) zero_width_kind_error("2D point", int(m_kind));
    return WMTK_ZW_INPUT.point_on_segments_outside<double, 2>(p);
}
bool Envelope::zw_outside(const Vector2r& p) const
{
    if (m_kind != Kind::Edges2d) zero_width_kind_error("2D point", int(m_kind));
    return WMTK_ZW_INPUT.point_on_segments_outside<Rational, 2>(p);
}

#undef WMTK_ZW_INPUT

// The exact-position queries. Without zero_width they round and ask the double query, as their
// callers did before they existed.
bool Envelope::is_outside_exact(const std::array<Vector3r, 3>& tri) const
{
    if (!zero_width) {
        return is_outside(
            std::array<Eigen::Vector3d, 3>{
                {to_double(tri[0]), to_double(tri[1]), to_double(tri[2])}});
    }
    if (disabled) return false;
    if (empty()) return true;
    return zw_outside(tri);
}
bool Envelope::is_outside_exact(const std::array<Vector3r, 2>& edge) const
{
    if (!zero_width) {
        return is_outside(std::array<Eigen::Vector3d, 2>{{to_double(edge[0]), to_double(edge[1])}});
    }
    if (disabled) return false;
    if (empty()) return true;
    return zw_outside(edge);
}
bool Envelope::is_outside_exact(const std::array<Vector2r, 2>& edge) const
{
    if (!zero_width) {
        return is_outside(std::array<Eigen::Vector2d, 2>{{to_double(edge[0]), to_double(edge[1])}});
    }
    if (disabled) return false;
    if (empty()) return true;
    return zw_outside(edge);
}
bool Envelope::is_outside_exact(const Vector3r& p) const
{
    if (!zero_width) return is_outside(to_double(p));
    if (disabled) return false;
    if (empty()) return true;
    return zw_outside(p);
}
bool Envelope::is_outside_exact(const Vector2r& p) const
{
    if (!zero_width) return is_outside(to_double(p));
    if (disabled) return false;
    if (empty()) return true;
    return zw_outside(p);
}

namespace {
template <int N>
Vec<Rational, N>
onto_line(const Vec<Rational, N>& p, const Vec<Rational, N>& a, const Vec<Rational, N>& b)
{
    const Vec<Rational, N> d = b - a;
    Rational dd(0), pd(0);
    for (int i = 0; i < N; ++i) {
        dd = dd + d[i] * d[i];
        pd = pd + (p[i] - a[i]) * d[i];
    }
    const Rational t = pd / dd;
    Vec<Rational, N> q;
    for (int i = 0; i < N; ++i) q[i] = a[i] + t * d[i];
    return q;
}
} // namespace

Vector3r Envelope::exact_foot(const Eigen::Vector3d& p) const
{
    Eigen::Vector3d nearest, dir;
    int dim = 0;
    long long id = 0;
    nearest_point_feature(p, nearest, dim, dir, id);
    const Vector3r P = lift<Rational, 3>(p);
    const auto V = [&](const long long i) { return lift<Rational, 3>(m_v3[size_t(i)]); };
    const long long nv = (long long)m_v3.size();
    if (dim == 0) return V(id);
    if (dim == 1) {
        // An edge: a triangle's as its sorted vertex pair packed min * nv + max, a segment by its
        // index after the vertex ids (nearest_point_feature()).
        if (m_kind == Kind::Edges3d) {
            const auto& e = m_e3[size_t(id - nv)];
            return onto_line<3>(P, V(e[0]), V(e[1]));
        }
        return onto_line<3>(P, V(id / nv), V(id % nv));
    }
    const auto& tri = m_f3[size_t(id)];
    const Vector3r a = V(tri[0]), b = V(tri[1]), c = V(tri[2]);
    const Vector3r u = b - a, w = c - a;
    const Vector3r n(
        u[1] * w[2] - u[2] * w[1],
        u[2] * w[0] - u[0] * w[2],
        u[0] * w[1] - u[1] * w[0]);
    const Rational t = ((P[0] - a[0]) * n[0] + (P[1] - a[1]) * n[1] + (P[2] - a[2]) * n[2]) /
                       (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    return Vector3r(P[0] - t * n[0], P[1] - t * n[1], P[2] - t * n[2]);
}

Vector2r Envelope::exact_foot(const Eigen::Vector2d& p) const
{
    Eigen::Vector2d nearest, normal;
    bool corner = false;
    int id = 0;
    nearest_point_feature(p, nearest, corner, normal, id);
    if (corner) return lift<Rational, 2>(m_v2[size_t(id)]);
    const auto& e = m_e2[size_t(id)];
    return onto_line<2>(
        lift<Rational, 2>(p),
        lift<Rational, 2>(m_v2[e[0]]),
        lift<Rational, 2>(m_v2[e[1]]));
}

} // namespace wmtk
