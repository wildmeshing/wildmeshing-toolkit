#include "TOpsGrowExact.hpp"

#include <Eigen/Geometry>
#include <SimpleBVH/BVH.hpp>

#include <gmp.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace wmtk::components::topological_offset::grow_exact {

// ============================================================================================
// f^2 at a point, the side of a vertex, the queue order.
// ============================================================================================

namespace {

int sgn(const Rational& r)
{
    return r.get_sign();
}

Rational dot(const Vector3r& a, const Vector3r& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

Vector3r sub(const Vector3r& a, const Vector3r& b)
{
    return Vector3r(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

Vector3r cross(const Vector3r& a, const Vector3r& b)
{
    return Vector3r(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]);
}

/// p0 + x u + y v
Vector3r affine(
    const Vector3r& p0,
    const Vector3r& u,
    const Vector3r& v,
    const Rational& x,
    const Rational& y)
{
    return Vector3r(
        p0[0] + x * u[0] + y * v[0],
        p0[1] + x * u[1] + y * v[1],
        p0[2] + x * u[2] + y * v[2]);
}

// Certified bounds in double: a rational r lies in [down(r), up(r)] (mpq_get_d truncates, so its
// error is below one unit in the last place), and each operation below is rounded outward by one
// step, which bounds its rounding error.
constexpr double kInf = std::numeric_limits<double>::infinity();
double dn(double x)
{
    return std::nextafter(x, -kInf);
}
double up(double x)
{
    return std::nextafter(x, kInf);
}

/// The box of some points, rounded outward.
std::pair<std::array<double, 3>, std::array<double, 3>> hull_box(const std::vector<Vector3r>& pts)
{
    std::array<double, 3> lo{{kInf, kInf, kInf}}, hi{{-kInf, -kInf, -kInf}};
    for (const auto& p : pts) {
        for (int k = 0; k < 3; ++k) {
            const double d = p[k].to_double();
            lo[k] = std::min(lo[k], dn(d));
            hi[k] = std::max(hi[k], up(d));
        }
    }
    return {lo, hi};
}

using Eigen::Vector3d;

Vector3d to_d(const Vector3r& p)
{
    return Vector3d(p[0].to_double(), p[1].to_double(), p[2].to_double());
}

/// A simplex in doubles: the corners v[0 .. n - 1] of a face of I_0, each coordinate truncated.
struct SimplexD
{
    int n = 0;
    std::array<Vector3d, 4> v;
};

/// Weights >= 0 of a point of the simplex v[0 .. n - 1]: the point nearest to x, up to rounding.
/// The bounds below hold for any weights; near ones make them tight.
std::array<double, 4> near_weights(const Vector3d& x, const Vector3d* v, int n)
{
    std::array<double, 4> w{{0, 0, 0, 0}};
    if (n == 1) {
        w[0] = 1;
    } else if (n == 2) {
        const Vector3d e = v[1] - v[0];
        w[1] = std::clamp((x - v[0]).dot(e) / e.squaredNorm(), 0., 1.);
        w[0] = 1 - w[1];
    } else if (n == 3) { // by the regions of the triangle's vertices, edges and inside
        const Vector3d ab = v[1] - v[0], ac = v[2] - v[0];
        const Vector3d ap = x - v[0], bp = x - v[1], cp = x - v[2];
        const double d1 = ab.dot(ap), d2 = ac.dot(ap), d3 = ab.dot(bp), d4 = ac.dot(bp),
                     d5 = ab.dot(cp), d6 = ac.dot(cp);
        const double va = d3 * d6 - d5 * d4, vb = d5 * d2 - d1 * d6, vc = d1 * d4 - d3 * d2;
        if (d1 <= 0 && d2 <= 0) {
            w[0] = 1;
        } else if (d3 >= 0 && d4 <= d3) {
            w[1] = 1;
        } else if (d6 >= 0 && d5 <= d6) {
            w[2] = 1;
        } else if (vc <= 0 && d1 >= 0 && d3 <= 0) {
            w[1] = d1 / (d1 - d3);
            w[0] = 1 - w[1];
        } else if (vb <= 0 && d2 >= 0 && d6 <= 0) {
            w[2] = d2 / (d2 - d6);
            w[0] = 1 - w[2];
        } else if (va <= 0 && d4 >= d3 && d5 >= d6) {
            w[2] = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            w[1] = 1 - w[2];
        } else {
            w[1] = vb / (va + vb + vc);
            w[2] = vc / (va + vb + vc);
            w[0] = 1 - w[1] - w[2];
        }
    } else { // a tetrahedron: x if it is inside, else the nearest point of its triangles
        const Vector3d a = v[1] - v[0], b = v[2] - v[0], c = v[3] - v[0], d = x - v[0];
        const double det = a.dot(b.cross(c));
        w[1] = d.dot(b.cross(c)) / det;
        w[2] = d.dot(c.cross(a)) / det;
        w[3] = d.dot(a.cross(b)) / det;
        w[0] = 1 - w[1] - w[2] - w[3];
        if (w[0] >= 0 && w[1] >= 0 && w[2] >= 0 && w[3] >= 0) return w;
        double best = kInf;
        for (int o = 0; o < 4; ++o) {
            std::array<int, 3> id;
            std::array<Vector3d, 3> t;
            for (int i = 0, k = 0; i < 4; ++i)
                if (i != o) id[k] = i, t[k++] = v[i];
            const auto wt = near_weights(x, t.data(), 3);
            const double s = (x - wt[0] * t[0] - wt[1] * t[1] - wt[2] * t[2]).squaredNorm();
            if (!(s < best)) continue;
            best = s;
            w = {{0, 0, 0, 0}};
            for (int k = 0; k < 3; ++k) w[id[k]] = wt[k];
        }
    }
    for (double& c : w) c = std::max(c, 0.);
    return w;
}

Vector3d weighted(const std::array<double, 4>& w, const Vector3d* v, int n)
{
    Vector3d s = Vector3d::Zero();
    double W = 0;
    for (int i = 0; i < n; ++i) s += w[i] * v[i], W += w[i];
    return s / W;
}

/// The error of the two bounds below. All coordinates, truncated to doubles, are at most M in
/// magnitude. With u = 2^-53: a difference of two of them is off by at most 6 u M per coordinate
/// (truncation 4 u M, rounding 2 u M), and is at most 2 sqrt(3) M long. dist_ub: sum w_i (x - v_i)
/// is off by at most 14 u M sum w_i per coordinate, and the norm and the division add at most 8 u
/// relative, 53 u M in all. separation: a product n . (p - v) is off by at most 21 u M |n|, and the
/// norm and the division add 5 u relative, 39 u M in all; n itself, as the difference of a point of
/// each, by at most 32 u M per coordinate, 66 u M with its norm. All are below 128 u M.
double bound_error(double M)
{
    return 0x1p-46 * M + std::numeric_limits<double>::min();
}
double coord_max(const Vector3d* p, int n)
{
    double M = 0;
    for (int i = 0; i < n; ++i) M = std::max(M, p[i].cwiseAbs().maxCoeff());
    return M;
}

/// An upper bound of the distance from x to a simplex: the distance to one of its points, y =
/// sum w_i v_i / sum w_i with w_i >= 0, which is |sum w_i (x - v_i)| / sum w_i.
double dist_ub(const Vector3d& x, const SimplexD& S, double err)
{
    const auto w = near_weights(x, S.v.data(), S.n);
    Vector3d g = Vector3d::Zero();
    double W = 0;
    for (int i = 0; i < S.n; ++i) g += w[i] * (x - S.v[i]), W += w[i];
    const double r = g.norm() / W + err;
    return r < kInf ? r : kInf; // also for a W that is 0 or not finite
}

/// The nearest points of the segments (a, b) and (c, d), up to rounding: their difference.
Vector3d segments_diff(const Vector3d& a, const Vector3d& b, const Vector3d& c, const Vector3d& d)
{
    const Vector3d u = b - a, v = d - c, r = a - c;
    const double uu = u.dot(u), vv = v.dot(v), uv = u.dot(v), ur = u.dot(r), vr = v.dot(r);
    const double den = uu * vv - uv * uv;
    double s = den > 0 ? std::clamp((uv * vr - ur * vv) / den, 0., 1.) : 0.;
    double t = (uv * s + vr) / vv;
    if (t < 0 || t > 1) {
        t = std::clamp(t, 0., 1.);
        s = std::clamp((uv * t - ur) / uu, 0., 1.);
    }
    return r + s * u - t * v;
}

/// A lower and an upper bound of the distance between the convex hull of p[0 .. np - 1] (np <= 3)
/// and a simplex: for any vector n it is at least the smallest n . (p_i - v_j) / |n|, and at most
/// |n| if n is the difference of a point of each. n: that of a nearest pair, up to rounding, which
/// makes the bounds tight; 0 if they meet.
std::pair<double, double> separation(const Vector3d* p, int np, const SimplexD& S, double err)
{
    double best = kInf;
    Vector3d n = Vector3d::Zero();
    const auto take = [&](const Vector3d& d) {
        const double s = d.squaredNorm();
        if (s < best) best = s, n = d;
    };
    for (int i = 0; i < np; ++i)
        take(p[i] - weighted(near_weights(p[i], S.v.data(), S.n), S.v.data(), S.n));
    if (np > 1) {
        for (int j = 0; j < S.n; ++j) take(weighted(near_weights(S.v[j], p, np), p, np) - S.v[j]);
        for (int i = 0; i < np; ++i)
            for (int k = i + 1; k < np; ++k)
                for (int j = 0; j < S.n; ++j)
                    for (int l = j + 1; l < S.n; ++l)
                        take(segments_diff(p[i], p[k], S.v[j], S.v[l]));
    }
    double h = kInf;
    for (int i = 0; i < np; ++i)
        for (int j = 0; j < S.n; ++j) h = std::min(h, n.dot(p[i] - S.v[j]));
    const double r = h / n.norm() - err;
    return {r > 0 ? r : 0, best < kInf ? n.norm() + err : kInf}; // r also for n = 0
}

/// The squared distance from p to the affine hull of a face, and whether its nearest point there
/// lies in the face (the face is active at p).
std::pair<Rational, bool> face_q(const InputComplex::Face& F, const Vector3r& p)
{
    const Vector3r d0 = sub(p, F.o);
    if (F.n == 4) {
        Rational s0(1);
        for (const Vector3r& e : F.e) {
            const Rational l = dot(e, d0);
            if (sgn(l) < 0) return {Rational(0), false};
            s0 = s0 - l;
        }
        return {Rational(0), sgn(s0) >= 0};
    }
    Rational q = dot(d0, d0);
    if (F.n == 1) return {q, true};
    if (F.n == 2) {
        const Rational g0 = dot(F.e[0], d0);
        const Rational l1 = F.Ginv[0][0] * g0;
        q = q - l1 * g0;
        return {q, sgn(l1) >= 0 && sgn(Rational(1) - l1) >= 0};
    }
    const Rational g0 = dot(F.e[0], d0), g1 = dot(F.e[1], d0);
    const Rational l1 = F.Ginv[0][0] * g0 + F.Ginv[0][1] * g1;
    const Rational l2 = F.Ginv[1][0] * g0 + F.Ginv[1][1] * g1;
    q = q - (l1 * g0 + l2 * g1);
    return {q, sgn(l1) >= 0 && sgn(l2) >= 0 && sgn(Rational(1) - l1 - l2) >= 0};
}

} // namespace

bool f_ge(const Rational& f2, const Rational& c)
{
    return sgn(c) <= 0 || f2 >= c * c;
}
bool f_gt(const Rational& f2, const Rational& c)
{
    return sgn(c) < 0 || f2 > c * c;
}
bool f_le(const Rational& f2, const Rational& c)
{
    return sgn(c) >= 0 && f2 <= c * c;
}
bool f_lt(const Rational& f2, const Rational& c)
{
    return sgn(c) > 0 && f2 < c * c;
}

Side side(const Rational& f2, const CutParams& p)
{
    if (f_lt(f2, p.delta - p.tau)) return Side::Inside;
    if (f_gt(f2, p.delta + p.tau)) return Side::Beyond;
    return Side::OnLevelSet;
}

bool f_order_less(const Rational& f2a, int64_t a, const Rational& f2b, int64_t b)
{
    if (f2a != f2b) return f2a < f2b;
    return a < b;
}

/// The faces in doubles, for the certified bounds. A tree of their boxes gives the candidates.
struct InputComplex::Near
{
    std::vector<SimplexD> s; ///< as m_faces
    std::vector<char> maximal; ///< in no other face
    double M = 0; ///< the largest coordinate
    SimpleBVH::BVH tree;
};

InputComplex::InputComplex(
    std::vector<Vector3r> V,
    const std::vector<std::vector<int64_t>>& simplices)
    : m_V(std::move(V))
{
    build(simplices);
}

InputComplex::InputComplex(
    const std::vector<Vector2r>& V,
    const std::vector<std::vector<int64_t>>& simplices)
{
    m_V.reserve(V.size());
    for (const auto& p : V) m_V.push_back(lift(p));
    build(simplices);
}

void InputComplex::build(const std::vector<std::vector<int64_t>>& simplices)
{
    // The closure: every face of every given simplex, once.
    std::set<std::vector<int64_t>> closed;
    for (const auto& s : simplices) {
        if (s.empty() || s.size() > 4) throw std::invalid_argument("grow_exact: I_0 simplex size");
        const int n = int(s.size());
        for (int mask = 1; mask < (1 << n); ++mask) {
            std::vector<int64_t> f;
            for (int i = 0; i < n; ++i)
                if (mask & (1 << i)) f.push_back(s[i]);
            std::sort(f.begin(), f.end());
            if (std::adjacent_find(f.begin(), f.end()) != f.end()) continue;
            closed.insert(f);
        }
    }
    // The faces of the tetrahedra inside |I_0| (see the class comment): in_tets counts, for each
    // face of a tetrahedron, the tetrahedra that hold it; on_boundary holds the faces of the
    // triangles in one of them or none.
    std::map<std::vector<int64_t>, int> in_tets;
    std::set<std::vector<int64_t>> on_boundary;
    const auto each_face = [](const std::vector<int64_t>& s, const auto& fn) {
        for (int mask = 1; mask < (1 << s.size()); ++mask) {
            std::vector<int64_t> f;
            for (size_t i = 0; i < s.size(); ++i)
                if (mask & (1 << i)) f.push_back(s[i]);
            fn(f);
        }
    };
    for (const auto& s : closed)
        if (s.size() == 4) each_face(s, [&](const std::vector<int64_t>& f) { ++in_tets[f]; });
    for (const auto& s : closed) {
        const auto it = in_tets.find(s);
        if (s.size() == 3 && (it == in_tets.end() || it->second == 1))
            each_face(s, [&](const std::vector<int64_t>& f) { on_boundary.insert(f); });
    }
    for (const auto& f : closed) {
        if (f.size() < 4 && in_tets.count(f) && !on_boundary.count(f)) continue;
        Face F;
        F.n = int(f.size());
        for (int i = 0; i < F.n; ++i) F.v[i] = f[i];
        F.o = m_V[f[0]];
        for (int i = 1; i < F.n; ++i) F.e[i - 1] = sub(m_V[f[i]], F.o);
        if (F.n == 4) {
            const std::array<Vector3r, 3> w = F.e;
            const Rational det = dot(w[0], cross(w[1], w[2]));
            if (sgn(det) == 0) continue; // a flat tetrahedron: its triangles cover it
            for (int i = 0; i < 3; ++i) {
                F.e[i] = cross(w[(i + 1) % 3], w[(i + 2) % 3]);
                for (int k = 0; k < 3; ++k) F.e[i][k] = F.e[i][k] / det;
            }
        } else if (F.n == 2) {
            const Rational g = dot(F.e[0], F.e[0]);
            if (sgn(g) == 0) continue; // a zero-length edge: its vertices cover it
            F.Ginv[0][0] = Rational(1) / g;
        } else if (F.n == 3) {
            const Rational a = dot(F.e[0], F.e[0]), b = dot(F.e[0], F.e[1]),
                           c = dot(F.e[1], F.e[1]);
            const Rational det = a * c - b * b;
            if (sgn(det) == 0) continue; // collinear corners: its edges cover it
            F.Ginv[0][0] = c / det;
            F.Ginv[0][1] = -b / det;
            F.Ginv[1][0] = -b / det;
            F.Ginv[1][1] = a / det;
        }
        std::vector<Vector3r> w;
        for (int i = 0; i < F.n; ++i) w.push_back(m_V[f[i]]);
        std::tie(F.box_lo, F.box_hi) = hull_box(w);
        m_faces.push_back(F);
    }
    if (m_faces.empty()) throw std::invalid_argument("grow_exact: I_0 is empty");

    auto N = std::make_shared<Near>();
    std::set<std::vector<int64_t>> in_other;
    for (const auto& F : m_faces) {
        const std::vector<int64_t> f(F.v.begin(), F.v.begin() + F.n);
        each_face(f, [&](const std::vector<int64_t>& g) {
            if (g.size() < f.size()) in_other.insert(g);
        });
    }
    std::vector<std::array<Vector3d, 2>> boxes;
    for (const auto& F : m_faces) {
        SimplexD S;
        S.n = F.n;
        for (int i = 0; i < F.n; ++i) S.v[i] = to_d(m_V[F.v[i]]);
        N->M = std::max(N->M, coord_max(S.v.data(), S.n));
        N->s.push_back(S);
        N->maximal.push_back(!in_other.count({F.v.begin(), F.v.begin() + F.n}));
        boxes.push_back({{Vector3d(F.box_lo.data()), Vector3d(F.box_hi.data())}});
    }
    N->tree.init(boxes);
    // The callbacks read the faces' corners through the address of Near, which copies of this
    // object share.
    const Near* const n = N.get();
    N->tree.set_get_point_callback([n](int i) { return n->s[size_t(i)].v[0]; });
    N->tree.set_leaf_distance_callback([n](const Vector3d& p, int i, Vector3d& q, double& d2) {
        const SimplexD& S = n->s[size_t(i)];
        q = weighted(near_weights(p, S.v.data(), S.n), S.v.data(), S.n);
        d2 = (p - q).squaredNorm();
    });
    m_near = std::move(N);
}

std::vector<int>
InputComplex::faces_within(const std::vector<Vector3r>& pts, double r, const bool nearest) const
{
    // The tree gives the faces whose box meets the box of pts grown by r; then the distance.
    std::array<Vector3d, 3> p;
    const int np = int(pts.size());
    for (int i = 0; i < np; ++i) p[i] = to_d(pts[i]);
    const double err = bound_error(std::max(m_near->M, coord_max(p.data(), np)));
    const auto [lo, hi] = hull_box(pts);
    Vector3d blo, bhi;
    for (int k = 0; k < 3; ++k) {
        blo[k] = dn(lo[k] - r);
        bhi[k] = up(hi[k] + r);
    }
    std::vector<unsigned int> hits;
    m_near->tree.intersect_box(blo, bhi, hits);
    std::vector<std::pair<double, int>> near;
    for (const unsigned int i : hits) {
        const auto [lb, ub] = separation(p.data(), np, m_near->s[i], err);
        if (nearest) r = std::min(r, ub);
        near.emplace_back(lb, int(i));
    }
    std::vector<int> out;
    for (const auto& [lb, i] : near)
        if (lb <= r) out.push_back(i);
    std::sort(out.begin(), out.end());
    return out;
}

void InputComplex::add_forbidden(
    const std::vector<ForbiddenSimplex>& W,
    const std::function<Vector3r(size_t)>& pos,
    const std::function<bool(size_t)>& on_i,
    const double l,
    const CutParams& p)
{
    // the connected parts of W: a union-find on the vertices
    std::map<size_t, size_t> up;
    const auto root = [&](size_t v) {
        while (up[v] != v) v = up[v];
        return v;
    };
    for (const ForbiddenSimplex& s : W)
        for (const size_t v : s.v) up.emplace(v, v), up[root(v)] = root(s.v[0]);
    std::map<size_t, bool> touches, holds; // by root: a vertex of I_0, a simplex of I_0
    for (const ForbiddenSimplex& s : W) {
        const size_t r = root(s.v[0]);
        holds[r] = holds[r] || s.in_i;
        for (const size_t v : s.v) touches[r] = touches[r] || on_i(v);
    }
    std::array<std::vector<Vector3r>, 2> V;
    std::array<std::map<size_t, int64_t>, 2> at;
    std::array<std::vector<std::vector<int64_t>>, 2> S;
    for (const ForbiddenSimplex& s : W) {
        const size_t r = root(s.v[0]), k = touches[r] && !holds[r];
        S[k].emplace_back();
        for (const size_t v : s.v) {
            const auto [it, added] = at[k].emplace(v, int64_t(V[k].size()));
            if (added) V[k].push_back(pos(v));
            S[k].back().push_back(it->second);
        }
    }
    if (!S[0].empty()) m_w = std::make_shared<const InputComplex>(std::move(V[0]), S[0]);
    if (!S[1].empty()) m_w_touch = std::make_shared<const InputComplex>(std::move(V[1]), S[1]);
    m_w_l = l;
    m_w_shift = l + p.delta.to_double();
    m_w_tau = p.tau == Rational(.5 * l) ? 0 : p.tau.to_double();
}

bool InputComplex::on_touching_part(const Vector3r& x) const
{
    return m_w_touch && sgn(m_w_touch->sq_dist(x)) == 0;
}

double InputComplex::g(const double s) const
{
    if (m_w_tau == 0) return s;
    const double x = s - (m_w_shift - m_w_l), h = .5 * m_w_l;
    return m_w_shift - m_w_l +
           (std::abs(x) <= h ? x * m_w_tau / h : std::copysign(std::abs(x) - h + m_w_tau, x));
}

double InputComplex::g_inverse(const double s) const
{
    if (m_w_tau == 0) return s;
    const double y = s - (m_w_shift - m_w_l), h = .5 * m_w_l;
    return m_w_shift - m_w_l +
           (std::abs(y) <= m_w_tau ? y * h / m_w_tau : std::copysign(std::abs(y) - m_w_tau + h, y));
}

double InputComplex::lipschitz() const
{
    return (m_w_touch ? 2. : 1.) * (has_forbidden() ? std::max(1., 2 * m_w_tau / m_w_l) : 1.);
}

double InputComplex::reach_of_forbidden(const double c) const
{
    return m_w_shift - g_inverse(c);
}

Vector3d InputComplex::nearest(const Vector3d& x) const
{
    Vector3d q;
    double d2;
    m_near->tree.nearest_facet(x, q, d2);
    return q;
}

double InputComplex::forbidden_term(const Vector3d& x) const
{
    double w = 0;
    if (m_w) w = g(m_w_shift - (m_w->nearest(x) - x).norm());
    if (m_w_touch) {
        const double f = (nearest(x) - x).norm();
        w = std::max(
            w,
            g(m_w_shift - m_w_l + std::min(m_w_l, f) - (m_w_touch->nearest(x) - x).norm()));
    }
    return w;
}

bool InputComplex::on_crossing(const Vector3d& x, const double delta, const double eps) const
{
    if (!has_forbidden() || std::abs((nearest(x) - x).norm() - delta) > eps) return false;
    double d = kInf;
    if (m_w) d = (m_w->nearest(x) - x).norm();
    if (m_w_touch) d = std::min(d, (m_w_touch->nearest(x) - x).norm());
    return std::abs(d - m_w_l) <= eps;
}

Rational InputComplex::between_tol(const CutParams& p) const
{
    return std::min(p.max_tol, std::max(p.tau, Rational(m_w_l)));
}

bool InputComplex::between_sets(const std::vector<Vector3r>& v, const CutParams& p) const
{
    if (!has_forbidden()) return false;
    const double lo = (p.delta - p.tau).to_double();
    bool of_i = false, of_w = false;
    for (const Vector3r& r : v) {
        const Vector3d x = to_d(r);
        const double f = (nearest(x) - x).norm(), w = forbidden_term(x);
        of_i = of_i || (f >= lo && w < lo);
        of_w = of_w || (w >= lo && f < lo);
    }
    if (!of_i || !of_w) return false;
    for (const Vector3r& r : v)
        if (side(sq_dist(r), p) != Side::OnLevelSet) return false;
    return true;
}

std::optional<std::array<double, 3>>
InputComplex::crossing(const std::array<Vector3d, 3>& t, const double delta, const double eps) const
{
    if (!has_forbidden()) return std::nullopt;
    using B = std::array<double, 3>;
    const auto at = [&](const B& w) -> Vector3d { return w[0] * t[0] + w[1] * t[1] + w[2] * t[2]; };
    const auto mid = [](const B& a, const B& b) {
        return B{{(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2}};
    };
    std::vector<std::array<B, 3>> q{{{B{{1, 0, 0}}, B{{0, 1, 0}}, B{{0, 0, 1}}}}};
    while (!q.empty()) {
        const auto s = q.back();
        q.pop_back();
        const B m{
            {(s[0][0] + s[1][0] + s[2][0]) / 3,
             (s[0][1] + s[1][1] + s[2][1]) / 3,
             (s[0][2] + s[1][2] + s[2][2]) / 3}};
        const Vector3d x = at(m);
        const double r =
            std::max({(at(s[0]) - x).norm(), (at(s[1]) - x).norm(), (at(s[2]) - x).norm()});
        const double f = std::abs((nearest(x) - x).norm() - delta);
        if (f > r + eps) continue;
        double d = kInf;
        if (m_w) d = (m_w->nearest(x) - x).norm();
        if (m_w_touch) d = std::min(d, (m_w_touch->nearest(x) - x).norm());
        d = std::abs(d - m_w_l);
        if (d > r + eps) continue;
        if (f <= eps && d <= eps) return m;
        if (r < .1 * eps) continue;
        const B ab = mid(s[0], s[1]), bc = mid(s[1], s[2]), ca = mid(s[2], s[0]);
        q.push_back({{s[0], ab, ca}}), q.push_back({{ab, s[1], bc}});
        q.push_back({{ca, bc, s[2]}}), q.push_back({{ab, bc, ca}});
    }
    return std::nullopt;
}

double InputComplex::value(const Vector3d& x) const
{
    const double f = (nearest(x) - x).norm();
    double v = m_w ? std::max(f, g(m_w_shift - (m_w->nearest(x) - x).norm())) : f;
    if (m_w_touch)
        v = std::max(
            v,
            g(m_w_shift - m_w_l + std::min(m_w_l, f) - (m_w_touch->nearest(x) - x).norm()));
    return v;
}

void InputComplex::toward_forbidden(const Vector3d& x, Vector3d& dir) const
{
    const Vector3d to_i = nearest(x) - x;
    const double f = to_i.norm();
    double best = f;
    if (m_w) {
        const Vector3d w = m_w->nearest(x) - x;
        if (g(m_w_shift - w.norm()) > best) best = g(m_w_shift - w.norm()), dir = w;
    }
    if (m_w_touch) {
        const Vector3d w = m_w_touch->nearest(x) - x;
        if (g(m_w_shift - m_w_l + std::min(m_w_l, f) - w.norm()) > best) {
            dir = w.normalized();
            if (f < m_w_l && f > 0) dir -= to_i / f;
        }
    }
}

double InputComplex::upper_bound(const Vector3r& x) const
{
    // The tree gives a point of |I_0|, up to rounding, near x; bound_error() covers its rounding.
    const Vector3d p = to_d(x);
    Vector3d q;
    double d2;
    m_near->tree.nearest_facet(p, q, d2);
    const double u = (p - q).norm() + bound_error(std::max(m_near->M, coord_max(&p, 1)));
    // W's term, the rounding of its sum and of g() added
    const double g_err = m_w_tau ? 4e-15 * m_w_shift : 0;
    double w = u;
    if (m_w) w = std::max(w, g(up(m_w_shift - m_w->lower_bound(x)) + 1e-15 * m_w_shift) + g_err);
    if (m_w_touch)
        w = std::max(
            w,
            g(up(m_w_shift - m_w_l + std::min(m_w_l, u) - m_w_touch->lower_bound(x)) +
              2e-15 * m_w_shift) +
                g_err);
    return w;
}

double InputComplex::lower_bound(const Vector3r& x) const
{
    const Vector3d p = to_d(x);
    const double err = bound_error(std::max(m_near->M, coord_max(&p, 1)));
    double lo = kInf;
    for (const int i : faces_within({x}, upper_bound(x), true))
        lo = std::min(lo, separation(&p, 1, m_near->s[i], err).first);
    const double g_err = m_w_tau ? 4e-15 * m_w_shift : 0; // as upper_bound()'s
    double w = lo;
    if (m_w) w = std::max(w, g(dn(m_w_shift - m_w->upper_bound(x)) - 1e-15 * m_w_shift) - g_err);
    if (m_w_touch)
        w = std::max(
            w,
            g(dn(m_w_shift - m_w_l + std::min(m_w_l, lo) - m_w_touch->upper_bound(x)) -
              2e-15 * m_w_shift) -
                g_err);
    return w;
}

bool InputComplex::clear_of_forbidden(
    const Vector3r& x,
    const Vector3d* p,
    const int np,
    const double c) const
{
    double r = 0;
    for (int i = 1; i < np; ++i) r = std::max(r, (p[i] - p[0]).norm());
    for (const auto& w : {m_w, m_w_touch})
        if (w && !(w->lower_bound(x) - r > reach_of_forbidden(c))) return false;
    return true;
}

bool InputComplex::below(const std::vector<Vector3r>& pts, const double c) const
{
    std::array<Vector3d, 3> p;
    const int np = int(pts.size());
    Vector3d mid = Vector3d::Zero();
    for (int i = 0; i < np; ++i) {
        p[i] = to_d(pts[i]);
        mid += p[i] / np;
    }
    if (!clear_of_forbidden(pts[0], p.data(), np, c)) return false;
    const double err = bound_error(std::max(m_near->M, coord_max(p.data(), np)));
    const auto all_below = [&](const auto& ub) {
        for (int i = 0; i < np; ++i)
            if (!(ub(p[i]) < c)) return false;
        return true;
    };
    // The point of |I_0| nearest to the middle, up to rounding; then the faces that hold it.
    Vector3d q;
    double d2;
    m_near->tree.nearest_facet(mid, q, d2);
    if (all_below([&](const Vector3d& x) { return (x - q).norm() + err; })) return true;
    std::vector<unsigned int> hits;
    m_near->tree.intersect_box(q.array() - err, q.array() + err, hits);
    for (const unsigned int f : hits)
        if (m_near->maximal[f] &&
            all_below([&](const Vector3d& x) { return dist_ub(x, m_near->s[f], err); }))
            return true;
    return false;
}

bool InputComplex::below_on_parts(const std::vector<Vector3r>& pts, const double c) const
{
    // The parts' vertices are midpoints taken in doubles. With u and M as at bound_error(): a
    // vertex of pts is off by at most 2 u M per coordinate, and a midpoint 0.5 (a + b) by at most
    // as much as a and b plus u M: the sum is at most 2 M, and halving it is exact up to
    // underflow, which the last term of bound_error() covers. So after k <= 16 halvings a vertex,
    // at most M, is off by (2 + k) u M, the sum in dist_ub() by (14 + k) u M <= 30 u M per
    // coordinate, and the bound by (30 sqrt(3) + 28) u M, below the 128 u M of bound_error(). A
    // part is settled only where dist_ub() < c, so only where this is sure.
    std::array<Vector3d, 3> p;
    for (int i = 0; i < 3; ++i) p[i] = to_d(pts[i]);
    if (!clear_of_forbidden(pts[0], p.data(), 3, c)) return false;
    const double err = bound_error(std::max(m_near->M, coord_max(p.data(), 3)));
    std::vector<int> near;
    for (const int f : faces_within(pts, c))
        if (m_near->maximal[f]) near.push_back(f);
    const auto settled =
        [&](const auto& self, const std::array<Vector3d, 3>& q, const int halvings) -> bool {
        for (int& f : near) {
            const SimplexD& S = m_near->s[f];
            if (!std::all_of(q.begin(), q.end(), [&](const Vector3d& x) {
                    return dist_ub(x, S, err) < c;
                }))
                continue;
            std::swap(f, near[0]); // the next part is likely settled by the same simplex
            return true;
        }
        if (halvings == 0) return false;
        const Vector3d a = 0.5 * (q[0] + q[1]), b = 0.5 * (q[1] + q[2]), d = 0.5 * (q[2] + q[0]);
        return self(self, {{a, b, d}}, halvings - 1) && self(self, {{q[0], a, d}}, halvings - 1) &&
               self(self, {{a, q[1], b}}, halvings - 1) && self(self, {{d, b, q[2]}}, halvings - 1);
    };
    return settled(settled, p, 16);
}

Rational InputComplex::sq_dist(const Vector3r& p) const
{
    bool any = false;
    Rational best;
    for (const int i : faces_within({p}, upper_bound(p), true)) {
        auto [q, active] = face_q(m_faces[i], p);
        if (!active || (any && !(q < best))) continue;
        best = q;
        any = true;
    }
    if (!any) throw std::logic_error("grow_exact: no face of I_0 is active at the point");
    if (!has_forbidden()) return best;
    const Rational f2 = best;
    const auto raise = [&](const double v) { // W's term, in doubles
        if (v > 0 && best < Rational(v) * Rational(v)) best = Rational(v) * Rational(v);
    };
    if (m_w && m_w->lower_bound(p) < m_w_shift)
        raise(g(m_w_shift - std::sqrt(m_w->sq_dist(p).to_double())));
    if (m_w_touch && m_w_touch->lower_bound(p) < m_w_shift)
        raise(
            g(m_w_shift - m_w_l + std::min(m_w_l, std::sqrt(f2.to_double())) -
              std::sqrt(m_w_touch->sq_dist(p).to_double())));
    return best;
}

// ============================================================================================
// The cut rules root, rise and dip on an edge (lem:exact-edge).
// ============================================================================================

namespace {

/// A number a + b sqrt(D), D > 0 rational and not a square.
struct Surd
{
    Rational a, b, D;
};

/// The sign of a + b sqrt(D), D >= 0 (sec:termination's step for one square root).
int sign_surd(const Rational& a, const Rational& b, const Rational& D)
{
    const int sa = sgn(a), sb = sgn(D) == 0 ? 0 : sgn(b);
    if (sb == 0) return sa;
    if (sa == 0) return sb;
    if (sa == sb) return sa;
    return sa * sgn(a * a - b * b * D);
}

/// sqrt(r) if r >= 0 is the square of a rational.
std::optional<Rational> rational_sqrt(const Rational& r)
{
    if (sgn(r) < 0) return std::nullopt;
    if (sgn(r) == 0) return Rational(0);
    if (!mpz_perfect_square_p(mpq_numref(r.value)) || !mpz_perfect_square_p(mpq_denref(r.value)))
        return std::nullopt;
    mpq_t s;
    mpq_init(s);
    mpz_sqrt(mpq_numref(s), mpq_numref(r.value));
    mpz_sqrt(mpq_denref(s), mpq_denref(r.value));
    mpq_canonicalize(s);
    Rational out(s);
    mpq_clear(s);
    return out;
}

/// A face of I_0 along the edge e(t) = a + t (b - a): its active interval [lo, hi] (within
/// [0, 1]; empty when lo > hi) and its piece q(t) = c0 + c1 t + c2 t^2 there.
struct EdgePiece
{
    Rational lo, hi;
    std::array<Rational, 3> c;
    bool empty() const { return lo > hi; }
    Rational at(const Rational& t) const { return c[0] + t * (c[1] + t * c[2]); }
};

/// The barycentric coordinates of the nearest point of a face's affine hull, as affine functions
/// l0 + l1 t of the point a + t u, and the squared distance to the hull as a polynomial in t.
std::pair<std::vector<std::array<Rational, 2>>, std::array<Rational, 3>>
face_along(const InputComplex::Face& F, const Vector3r& a, const Vector3r& u)
{
    const Vector3r d0 = sub(a, F.o);
    std::array<Rational, 3> q{{dot(d0, d0), Rational(2) * dot(d0, u), dot(u, u)}};
    std::vector<std::array<Rational, 2>> lam;
    if (F.n == 4) {
        std::array<Rational, 2> s0{{Rational(1), Rational(0)}};
        for (const Vector3r& e : F.e) {
            lam.push_back({{dot(e, d0), dot(e, u)}});
            for (int k = 0; k < 2; ++k) s0[k] = s0[k] - lam.back()[k];
        }
        lam.push_back(s0);
        return {lam, {{Rational(0), Rational(0), Rational(0)}}};
    }
    if (F.n == 1) return {lam, q};
    std::array<std::array<Rational, 2>, 2> g; // g_i = e_i . (d0 + t u)
    for (int i = 0; i + 1 < F.n; ++i) g[i] = {{dot(F.e[i], d0), dot(F.e[i], u)}};
    const int m = F.n - 1;
    std::array<Rational, 2> s0{{Rational(1), Rational(0)}};
    for (int i = 0; i < m; ++i) {
        std::array<Rational, 2> li{{Rational(0), Rational(0)}};
        for (int j = 0; j < m; ++j) {
            li[0] = li[0] + F.Ginv[i][j] * g[j][0];
            li[1] = li[1] + F.Ginv[i][j] * g[j][1];
        }
        // q -= l_i g_i (the projection's part along e_i).
        q[0] = q[0] - li[0] * g[i][0];
        q[1] = q[1] - (li[0] * g[i][1] + li[1] * g[i][0]);
        q[2] = q[2] - li[1] * g[i][1];
        s0[0] = s0[0] - li[0];
        s0[1] = s0[1] - li[1];
        lam.push_back(li);
    }
    lam.push_back(s0);
    return {lam, q};
}

std::vector<EdgePiece> edge_pieces(
    const InputComplex& I,
    const std::vector<int>& faces,
    const Vector3r& a,
    const Vector3r& b)
{
    const Vector3r u = sub(b, a);
    std::vector<EdgePiece> out;
    for (const int fi : faces) {
        auto [lam, q] = face_along(I.faces()[fi], a, u);
        EdgePiece P;
        P.lo = Rational(0);
        P.hi = Rational(1);
        P.c = q;
        for (const auto& l : lam) { // l[0] + l[1] t >= 0
            if (sgn(l[1]) > 0) {
                const Rational t = -l[0] / l[1];
                if (t > P.lo) P.lo = t;
            } else if (sgn(l[1]) < 0) {
                const Rational t = -l[0] / l[1];
                if (t < P.hi) P.hi = t;
            } else if (sgn(l[0]) < 0) {
                P.lo = Rational(1);
                P.hi = Rational(0);
            }
        }
        if (!P.empty()) out.push_back(P);
    }
    return out;
}

/// f^2 >= c2 at the rational t of the edge: every face active there has q >= c2. A list of the
/// faces within c of the edge decides it, as the others have f > c.
bool f2_ge(const std::vector<EdgePiece>& P, const Rational& t, const Rational& c2)
{
    for (const auto& p : P)
        if (!(t < p.lo || t > p.hi) && p.at(t) < c2) return false;
    return true;
}

/// f^2 >= c2 at the irrational t = s.a + s.b sqrt(s.D): every face active there has q >= c2.
bool f2_ge_surd(const std::vector<EdgePiece>& P, const Surd& s, const Rational& c2)
{
    // t^2 = a^2 + b^2 D + 2 a b sqrt(D)
    const Rational t2a = s.a * s.a + s.b * s.b * s.D, t2b = Rational(2) * s.a * s.b;
    for (const auto& p : P) {
        if (sign_surd(s.a - p.lo, s.b, s.D) < 0) continue;
        if (sign_surd(p.hi - s.a, -s.b, s.D) < 0) continue;
        const Rational A = p.c[0] - c2 + p.c[1] * s.a + p.c[2] * t2a;
        const Rational B = p.c[1] * s.b + p.c[2] * t2b;
        if (sign_surd(A, B, s.D) < 0) return false;
    }
    return true;
}

/// The points of lem:exact-edge's "Deciding" at which max_e f^2 is taken: the ends, the ends of
/// the active intervals, and the points where two pieces that are not the same polynomial are
/// equal, inside both intervals. Rational ones in rat, the others in irr.
void edge_candidates(
    const std::vector<EdgePiece>& P,
    std::vector<Rational>& rat,
    std::vector<Surd>& irr)
{
    rat = {Rational(0), Rational(1)};
    for (const auto& p : P) {
        rat.push_back(p.lo);
        rat.push_back(p.hi);
    }
    for (size_t i = 0; i < P.size(); ++i) {
        for (size_t j = i + 1; j < P.size(); ++j) {
            const Rational lo = std::max(P[i].lo, P[j].lo), hi = std::min(P[i].hi, P[j].hi);
            if (lo > hi) continue;
            const Rational c0 = P[i].c[0] - P[j].c[0], c1 = P[i].c[1] - P[j].c[1],
                           c2 = P[i].c[2] - P[j].c[2];
            auto in = [&](const Rational& t) { return t >= lo && t <= hi; };
            if (sgn(c2) == 0) {
                if (sgn(c1) != 0 && in(-c0 / c1)) rat.push_back(-c0 / c1);
                continue;
            }
            const Rational D = c1 * c1 - Rational(4) * c0 * c2;
            if (sgn(D) < 0) continue;
            const Rational al = -c1 / (Rational(2) * c2), be = Rational(1) / (Rational(2) * c2);
            if (auto r = rational_sqrt(D)) {
                for (const Rational& t : {al + be * *r, al - be * *r})
                    if (in(t)) rat.push_back(t);
                continue;
            }
            for (const Rational& b : {be, -be}) {
                if (sign_surd(al - lo, b, D) >= 0 && sign_surd(hi - al, -b, D) >= 0)
                    irr.push_back({al, b, D});
            }
        }
    }
}

Cut edge_cut(const Vector3r& a, const Vector3r& b, const Rational& t)
{
    return {
        t,
        affine(a, sub(b, a), Vector3r(Rational(0), Rational(0), Rational(0)), t, Rational(0))};
}

/// Rational bounds lo < sqrt(D) < hi, D > 0 not a square, within w of each other.
std::pair<Rational, Rational> sqrt_bracket(const Rational& D)
{
    Rational lo(0), hi = D + Rational(1);
    for (int it = 0; it < 64; ++it) {
        const Rational m = (lo + hi) / Rational(2);
        if (m * m < D)
            lo = m;
        else
            hi = m;
    }
    return {lo, hi};
}

/// lem:exact-edge, "A rational point": at the irrational t* = s with f(t*) >= c, a rational t of
/// the open edge with f(t) >= c, by halving a rational interval around t*. If f(t*) > c the set
/// f > c is open about t*; if f(t*) = c, f = c on one side of t*, near t*.
std::optional<Rational>
rational_near(const std::vector<EdgePiece>& P, const Surd& s, const Rational& c2)
{
    auto [sl, sh] = sqrt_bracket(s.D);
    Rational l = s.a + s.b * (sgn(s.b) > 0 ? sl : sh), r = s.a + s.b * (sgn(s.b) > 0 ? sh : sl);
    const Rational zero(0), one(1);
    for (int it = 0; it < 4000; ++it) {
        for (const Rational& t : {l, r}) {
            if (t > zero && t < one && f2_ge(P, t, c2)) return t;
        }
        const Rational m = (l + r) / Rational(2);
        if (sign_surd(s.a - m, s.b, s.D) > 0)
            l = m;
        else
            r = m;
    }
    return std::nullopt;
}

/// An upper bound of the square root of r >= 0.
double sqrt_ub(const Rational& r)
{
    return up(std::sqrt(up(r.to_double())));
}

/// The largest squared edge length of (a, b, c).
Rational longest_sq(const Vector3r& a, const Vector3r& b, const Vector3r& c)
{
    const Vector3r u = sub(b, a), v = sub(c, b), w = sub(a, c);
    return std::max({dot(u, u), dot(v, v), dot(w, w)});
}

/// Doubles below and above a rational.
std::pair<double, double> bracket(const Rational& r)
{
    const double d = r.to_double();
    return {dn(d), up(d)};
}

/// A part of an edge or a triangle: its corners by their coordinates (x, y) there, the point being
/// a + x u + y v (y = 0 on an edge), and their positions.
struct Part
{
    std::vector<std::array<Rational, 2>> xy;
    std::vector<Vector3r> p;
};

/// Whether exact(part) is true for one of the parts of a simplex on which f >= c may hold
/// somewhere. A part on which f < c by the certified bound below() (c_lo <= c) is dropped, another
/// is halved (a triangle into 4 at its edge midpoints) `depth` times; the parts are closed and
/// cover the simplex.
template <class Exact>
bool on_parts_left(
    const InputComplex& I,
    const Part& T,
    const double c_lo,
    const int depth,
    const Exact& exact)
{
    if (I.below(T.p, c_lo)) return false;
    if (depth == 0) return exact(T);
    const Rational half = Rational(0.5);
    const size_t n = T.p.size();
    Part M; // the midpoint of corners i and i + 1
    for (size_t i = 0; i < (n == 2 ? 1 : n); ++i) {
        const size_t j = (i + 1) % n;
        M.xy.push_back({{(T.xy[i][0] + T.xy[j][0]) * half, (T.xy[i][1] + T.xy[j][1]) * half}});
        Vector3r m;
        for (int k = 0; k < 3; ++k) m[k] = (T.p[i][k] + T.p[j][k]) * half;
        M.p.push_back(m);
    }
    const auto go = [&](const Part& S) { return on_parts_left(I, S, c_lo, depth - 1, exact); };
    if (n == 2)
        return go({{T.xy[0], M.xy[0]}, {T.p[0], M.p[0]}}) ||
               go({{M.xy[0], T.xy[1]}, {M.p[0], T.p[1]}});
    for (size_t i = 0; i < 3; ++i) {
        const size_t h = (i + 2) % 3;
        if (go({{T.xy[i], M.xy[i], M.xy[h]}, {T.p[i], M.p[i], M.p[h]}})) return true;
    }
    return go(M);
}
} // namespace

namespace {

/// Solves the n x n rational system M z = r; nothing if M is singular.
std::optional<std::vector<Rational>> solve(
    std::vector<std::vector<Rational>> M,
    std::vector<Rational> r)
{
    const int n = int(r.size());
    for (int c = 0; c < n; ++c) {
        int piv = -1;
        for (int i = c; i < n; ++i)
            if (sgn(M[i][c]) != 0) {
                piv = i;
                break;
            }
        if (piv < 0) return std::nullopt;
        std::swap(M[c], M[piv]);
        std::swap(r[c], r[piv]);
        for (int i = 0; i < n; ++i) {
            if (i == c || sgn(M[i][c]) == 0) continue;
            const Rational f = M[i][c] / M[c][c];
            for (int j = c; j < n; ++j) M[i][j] = M[i][j] - f * M[c][j];
            r[i] = r[i] - f * r[c];
        }
    }
    std::vector<Rational> z(n);
    for (int i = 0; i < n; ++i) z[i] = r[i] / M[i][i];
    return z;
}

/// The least squared distance from rho to the faces of I_0 listed, and a point of rho where it is
/// taken; nothing if no listed pair holds a unique nearest pair. It is the least over all of I_0
/// when the list holds every face at that distance from rho, as faces_within() with nearest does.
std::optional<std::pair<Rational, Vector3r>>
min_sq_over(const InputComplex& I, const std::vector<int>& faces, const std::vector<Vector3r>& rho)
{
    const int nr = int(rho.size());
    if (nr < 2 || nr > 3)
        throw std::invalid_argument("grow_exact: a simplex rho takes 2 or 3 points");
    bool any = false;
    Rational best;
    Vector3r best_p;
    // Over every face A of rho and every face B of I_0 (the list is closed): the nearest pair of
    // points of their affine hulls, kept if it is unique and lies in A x B. A minimizer of the
    // distance lies in the relative interior of some pair, where it is such a point; if that
    // pair's hulls have no unique nearest pair, the minimizers there reach a smaller face pair.
    // A tetrahedron B of I_0 is read at the vertices of rho alone: if rho meets it and has no
    // vertex in the tetrahedra, rho crosses their boundary, which the triangles cover.
    for (int amask = 1; amask < (1 << nr); ++amask) {
        std::vector<Vector3r> A;
        for (int i = 0; i < nr; ++i)
            if (amask & (1 << i)) A.push_back(rho[i]);
        for (const int fi : faces) {
            const auto& F = I.faces()[fi];
            if (F.n == 4) {
                if (A.size() == 1 && face_q(F, A[0]).second)
                    return std::make_pair(Rational(0), A[0]);
                continue;
            }
            // P(z) = A0 + sum s_i (A_i - A0) - (o + sum t_j e_j)
            std::vector<Vector3r> dirs;
            for (size_t i = 1; i < A.size(); ++i) dirs.push_back(sub(A[i], A[0]));
            for (int j = 0; j + 1 < F.n; ++j)
                dirs.push_back(Vector3r(-F.e[j][0], -F.e[j][1], -F.e[j][2]));
            const Vector3r w = sub(A[0], F.o);
            const int n = int(dirs.size());
            std::vector<Rational> z;
            if (n > 0) {
                std::vector<std::vector<Rational>> M(n, std::vector<Rational>(n));
                std::vector<Rational> r(n);
                for (int i = 0; i < n; ++i) {
                    for (int j = 0; j < n; ++j) M[i][j] = dot(dirs[i], dirs[j]);
                    r[i] = -dot(dirs[i], w);
                }
                auto sol = solve(M, r);
                if (!sol) continue;
                z = *sol;
            }
            // In A and in F: all barycentric coordinates >= 0.
            const int na = int(A.size()) - 1;
            Rational sa(1), sf(1);
            bool inside = true;
            for (int i = 0; i < n && inside; ++i) {
                if (sgn(z[i]) < 0) inside = false;
                if (i < na)
                    sa = sa - z[i];
                else
                    sf = sf - z[i];
            }
            if (!inside || sgn(sa) < 0 || sgn(sf) < 0) continue;
            Vector3r pa = A[0], d = w;
            for (int i = 0; i < n; ++i) {
                for (int k = 0; k < 3; ++k) {
                    d[k] = d[k] + z[i] * dirs[i][k];
                    if (i < na) pa[k] = pa[k] + z[i] * dirs[i][k];
                }
            }
            const Rational v = dot(d, d);
            if (!any || v < best) {
                any = true;
                best = v;
                best_p = pa;
            }
        }
    }
    if (!any) return std::nullopt;
    return std::make_pair(best, best_p);
}

/// simplex_min_sq() if the distance is at most r, else nothing. The bounds in doubles leave out what
/// is surely farther, before anything exact.
std::optional<std::pair<Rational, Vector3r>>
min_sq_within(const InputComplex& I, const std::vector<Vector3r>& rho, const double r)
{
    double u = r * (1 + 1e-12); // the last comparison rounds
    for (const Vector3r& x : rho) u = std::min(u, I.upper_bound(x));
    const auto faces = I.faces_within(rho, u, true);
    if (faces.empty()) return std::nullopt;
    const auto m = min_sq_over(I, faces, rho);
    if (!m || std::sqrt(m->first.to_double()) > r) return std::nullopt;
    return m;
}

} // namespace

bool root_applies(const Rational& f2a, const Rational& f2b, const CutParams& p)
{
    const Side sa = side(f2a, p), sb = side(f2b, p);
    return (sa == Side::Inside && sb == Side::Beyond) || (sa == Side::Beyond && sb == Side::Inside);
}

bool rise_ruled_out(
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p)
{
    const Vector3r u = sub(b, a);
    const double s = up(up(sqrt_ub(f2a) + sqrt_ub(f2b)) + sqrt_ub(dot(u, u)));
    return s < dn((Rational(2) * (p.delta + p.max_tol)).to_double());
}

bool dip_ruled_out(
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p)
{
    const Rational c = p.delta - p.max_tol;
    if (sgn(c) < 0) return true;
    const Rational c2 = c * c;
    if (f2a <= c2 || f2b <= c2) return false;
    const Vector3r u = sub(b, a);
    const Rational L2 = dot(u, u), d = L2 + f2a - f2b;
    // The bound is smallest at t = d / (2 L^2), or at an end if that t is not in (0, 1).
    if (sgn(d) <= 0 || d >= Rational(2) * L2) return true;
    return Rational(4) * L2 * (f2a - c2) > d * d;
}

std::optional<Cut> root_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p,
    const bool nearest)
{
    if (!root_applies(f2a, f2b, p)) return std::nullopt;
    // lo: the end with f < delta, hi: the end with f > delta. At a midpoint the certified bounds of
    // f are read first, f^2 if they do not decide.
    const auto d = bracket(p.delta), d0 = bracket(p.delta - p.tau_p),
               d1 = bracket(p.delta + p.tau_p);
    const auto root = [&](Rational lo, Rational hi) {
        for (int it = 0; it < 4000; ++it) {
            const Rational m = (lo + hi) / Rational(2);
            const Cut x = edge_cut(a, b, m);
            const double fu = I.upper_bound(x.point), fl = I.lower_bound(x.point);
            if (fl >= d0.second && fu <= d1.first) return x;
            bool less = fu < d.first;
            if (!less && !(fl > d.second)) {
                const Rational f2 = I.sq_dist(x.point);
                if (f_ge(f2, p.delta - p.tau_p) && f_le(f2, p.delta + p.tau_p)) return x;
                less = f_lt(f2, p.delta);
            }
            (less ? lo : hi) = m;
        }
        throw std::logic_error("grow_exact: root rule found no point with |f - delta| <= tau'");
    };
    const bool rev = side(f2a, p) == Side::Beyond; // the inside end is b
    const Rational in(rev ? 1 : 0);
    Cut x = root(in, Rational(rev ? 0 : 1));
    if (nearest)
        while (const auto t = edge_reaches(I, rev ? b : a, x.point, p.delta + p.tau))
            x = root(in, in + (x.t - in) * *t);
    return x;
}

// With W (InputComplex::add_forbidden()): the barycentric coordinates of a point of the open
// simplex v (2 or 3 vertices) with f <= c, or with f >= c if high, in doubles. The simplex is
// halved until a part's middle is such a point, or none is on any part, as f is
// lipschitz()-Lipschitz, or the parts are smaller than eps: a point missed is less than lipschitz()
// eps past c. With least, the point is one whose f is the smallest on the simplex up to eps.
static std::optional<std::array<double, 3>> search(
    const InputComplex& I,
    const std::vector<Vector3r>& v,
    double c,
    const double eps,
    const bool high,
    const bool least = false)
{
    std::optional<std::array<double, 3>> found;
    const double lip = I.lipschitz();
    std::array<Vector3d, 3> p;
    for (size_t i = 0; i < v.size(); ++i) p[i] = to_d(v[i]);
    using B = std::array<double, 3>;
    const auto at = [&](const B& w) {
        Vector3d x = Vector3d::Zero();
        for (size_t i = 0; i < v.size(); ++i) x += w[i] * p[i];
        return x;
    };
    const auto mid = [](const B& a, const B& b) {
        return B{{(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2}};
    };
    std::vector<std::array<B, 3>> q{{{B{{1, 0, 0}}, B{{0, 1, 0}}, B{{0, 0, 1}}}}};
    for (size_t k = 0; k < q.size(); ++k) { // breadth first: the large parts before the small
        const auto t = q[k];
        B m{{0, 0, 0}};
        for (size_t i = 0; i < v.size(); ++i)
            for (int j = 0; j < 3; ++j) m[j] += t[i][j] / double(v.size());
        const Vector3d x = at(m);
        double r = 0;
        for (size_t i = 0; i < v.size(); ++i) r = std::max(r, (at(t[i]) - x).norm());
        const double f = I.value(x);
        if (least && f <= c)
            found = m, c = f - eps;
        else if (high ? f >= c : f <= c)
            return m;
        if ((high ? f + lip * r < c : f - lip * r > c) || r < eps) continue;
        if (v.size() == 2) {
            const B h = mid(t[0], t[1]);
            q.push_back({{t[0], h, t[2]}}), q.push_back({{h, t[1], t[2]}});
        } else {
            const B ab = mid(t[0], t[1]), bc = mid(t[1], t[2]), ca = mid(t[2], t[0]);
            q.push_back({{t[0], ab, ca}}), q.push_back({{ab, t[1], bc}});
            q.push_back({{ca, bc, t[2]}}), q.push_back({{ab, bc, ca}});
        }
    }
    return found;
}

std::optional<Cut> root_from_contact(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2b,
    const CutParams& p)
{
    CutParams w = p; // W's level set as that of a complex: distance l, tolerance l / 2
    w.delta = Rational(I.m_w_l);
    if (I.m_w_tau) w.tau = Rational(.5 * I.m_w_l), w.tau_p = std::min(p.tau_p, w.tau / Rational(2));
    const Rational in(0), w2 = I.m_w_touch->sq_dist(b);
    if (!root_applies(in, w2, w)) {
        // b is nearer than l to W too. Why: pocket, the edge from its input point, an end of W, to
        // another vertex of W was not cut, so the claims at the point left it in two fans and the
        // manifold rule refused them.
        const auto m =
            search(I, {a, b}, (p.delta - p.tau).to_double(), .1 * p.tau.to_double(), false, true);
        if (!m || !((*m)[1] > 0 && (*m)[1] < 1)) return std::nullopt;
        const Cut q = edge_cut(a, b, Rational((*m)[1]));
        const Rational f2q = I.sq_dist(q.point);
        if (!root_applies(f2q, f2b, p)) return std::nullopt;
        return edge_cut(
            a,
            b,
            q.t + (Rational(1) - q.t) * root_on_edge(I, q.point, b, f2q, f2b, p, true)->t);
    }
    const Cut x = *root_on_edge(*I.m_w_touch, a, b, in, w2, w, true);
    if (side(I.sq_dist(x.point), p) == Side::Beyond) return std::nullopt;
    const Cut r = *root_on_edge(I, x.point, b, in, f2b, p, true);
    return edge_cut(a, b, x.t + (Rational(1) - x.t) * r.t);
}

std::optional<Rational>
edge_reaches(const InputComplex& I, const Vector3r& a, const Vector3r& b, const Rational& bound)
{
    if (sgn(bound) <= 0) return Rational(0);
    if (const double r = I.reach_of_forbidden(bound.to_double()); I.has_forbidden() && r > 0) {
        if (I.m_w_touch && min_sq_within(*I.m_w_touch, {a, b}, r)) {
            if (const auto w = search(I, {a, b}, bound.to_double(), 1e-3 * I.m_w_l, true))
                return Rational((*w)[1]);
        }
        if (I.m_w) { // the point of the edge nearest to W
            if (const auto m = min_sq_within(*I.m_w, {a, b}, r)) {
                const Vector3r& pt = m->second;
                int k = 0;
                for (int i = 1; i < 3; ++i)
                    if (abs(b[i] - a[i]) > abs(b[k] - a[k])) k = i;
                return (pt[k] - a[k]) / (b[k] - a[k]);
            }
        }
    }
    const auto c = bracket(bound);
    const Rational zero(0), one(1), c2 = bound * bound;
    const auto left = [](const Part&) { return true; };
    if (!on_parts_left(I, Part{{{{zero, zero}}, {{one, zero}}}, {a, b}}, c.first, 6, left))
        return std::nullopt;
    const auto P = edge_pieces(I, I.faces_within({a, b}, c.second), a, b);
    std::vector<Rational> rat;
    std::vector<Surd> irr;
    edge_candidates(P, rat, irr);
    for (const auto& t : rat)
        if (f2_ge(P, t, c2)) return t;
    for (const auto& s : irr) {
        if (!f2_ge_surd(P, s, c2)) continue;
        if (const auto t = rational_near(P, s, c2)) return t;
        throw std::logic_error("grow_exact: rise rule found no rational point with f >= c");
    }
    return std::nullopt;
}

std::optional<Cut> rise_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p)
{
    if (side(f2a, p) == Side::Beyond || side(f2b, p) == Side::Beyond) return std::nullopt;
    if (I.lipschitz() == 1 && rise_ruled_out(a, b, f2a, f2b, p)) return std::nullopt;
    auto t = edge_reaches(I, a, b, p.delta + p.max_tol);
    if (!t) return std::nullopt;
    // A point with f >= c is in the open edge, as the ends are not beyond and max_tol > tau.
    if (!(sgn(*t) > 0 && *t < Rational(1)))
        throw std::logic_error("grow_exact: rise point at an end of the edge");
    return edge_cut(a, b, *t);
}

std::optional<Cut> forbidden_dip_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const CutParams& p)
{
    const double hi = (p.delta + p.tau).to_double();
    if (!(I.forbidden_term(to_d(a)) > hi || I.forbidden_term(to_d(b)) > hi)) return std::nullopt;
    const auto w =
        search(I, {a, b}, (p.delta - p.tau).to_double(), .1 * p.tau.to_double(), false, true);
    if (!w || !((*w)[1] > 0 && (*w)[1] < 1)) return std::nullopt;
    return edge_cut(a, b, Rational((*w)[1]));
}

std::optional<Cut> dip_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p)
{
    if (side(f2a, p) == Side::Inside || side(f2b, p) == Side::Inside) return std::nullopt;
    const bool between = I.between_sets({a, b}, p);
    const Rational c = p.delta - (between ? I.between_tol(p) : p.max_tol);
    if (I.has_forbidden()) {
        const auto w = search(I, {a, b}, c.to_double(), .1 * p.tau.to_double(), false, between);
        if (!w) return std::nullopt;
        return edge_cut(a, b, Rational((*w)[1]));
    }
    if (dip_ruled_out(a, b, f2a, f2b, p)) return std::nullopt;
    const auto m = min_sq_over(I, I.faces_within({a, b}, bracket(c).second, true), {a, b});
    if (!m || !f_le(m->first, c)) return std::nullopt;
    const Vector3r& pt = m->second;
    // pt = a + t (b - a): t from the coordinate where b - a is largest in magnitude.
    const Vector3r u = sub(b, a);
    int k = 0;
    for (int i = 1; i < 3; ++i)
        if (abs(u[i]) > abs(u[k])) k = i;
    const Rational t = (pt[k] - a[k]) / u[k];
    if (!(sgn(t) > 0 && t < Rational(1)))
        throw std::logic_error("grow_exact: dip point at an end of the edge");
    return Cut{t, pt};
}

std::pair<Rational, Vector3r> simplex_min_sq(
    const InputComplex& I,
    const std::vector<Vector3r>& rho)
{
    const auto m = min_sq_within(I, rho, kInf);
    if (!m) throw std::logic_error("grow_exact: simplex_min_sq found no minimizer");
    return *m;
}

// ============================================================================================
// The cut rules on a triangle (d = 3), lem:exact-triangle.
// ============================================================================================

namespace {

// ---- polynomials in one variable with rational coefficients; P[i] is the coefficient of x^i.
using Poly = std::vector<Rational>;

void trim(Poly& p)
{
    while (!p.empty() && sgn(p.back()) == 0) p.pop_back();
}
int deg(const Poly& p)
{
    return int(p.size()) - 1;
}
Poly padd(const Poly& a, const Poly& b)
{
    Poly r(std::max(a.size(), b.size()));
    for (size_t i = 0; i < r.size(); ++i) {
        if (i < a.size()) r[i] = r[i] + a[i];
        if (i < b.size()) r[i] = r[i] + b[i];
    }
    trim(r);
    return r;
}
Poly pscale(const Poly& a, const Rational& s)
{
    Poly r(a.size());
    for (size_t i = 0; i < a.size(); ++i) r[i] = a[i] * s;
    trim(r);
    return r;
}
Poly psub(const Poly& a, const Poly& b)
{
    return padd(a, pscale(b, Rational(-1)));
}
Poly pmul(const Poly& a, const Poly& b)
{
    if (a.empty() || b.empty()) return {};
    Poly r(a.size() + b.size() - 1);
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b.size(); ++j) r[i + j] = r[i + j] + a[i] * b[j];
    trim(r);
    return r;
}
Rational peval(const Poly& p, const Rational& x)
{
    Rational r(0);
    for (int i = deg(p); i >= 0; --i) r = r * x + p[i];
    return r;
}
Poly pderiv(const Poly& p)
{
    Poly r;
    for (int i = 1; i <= deg(p); ++i) r.push_back(p[i] * Rational(double(i)));
    trim(r);
    return r;
}
/// a = q b + r, b != 0.
std::pair<Poly, Poly> pdivmod(Poly a, const Poly& b)
{
    trim(a);
    Poly q(std::max(0, deg(a) - deg(b) + 1));
    while (deg(a) >= deg(b)) {
        const int s = deg(a) - deg(b);
        const Rational f = a.back() / b.back();
        q[s] = f;
        for (int i = 0; i <= deg(b); ++i) a[i + s] = a[i + s] - f * b[i];
        a.pop_back();
        trim(a);
    }
    trim(q);
    return {q, a};
}
/// The monic gcd; zero if both are zero.
Poly pgcd(Poly a, Poly b)
{
    trim(a);
    trim(b);
    while (!b.empty()) {
        Poly r = pdivmod(a, b).second;
        a = b;
        b = r;
    }
    if (!a.empty()) a = pscale(a, Rational(1) / a.back());
    return a;
}
Poly squarefree(const Poly& p)
{
    if (deg(p) <= 0) return p;
    return pdivmod(p, pgcd(p, pderiv(p))).first;
}
std::vector<Poly> sturm(const Poly& p)
{
    std::vector<Poly> s{p, pderiv(p)};
    while (!s.back().empty()) {
        Poly r = pdivmod(s[s.size() - 2], s.back()).second;
        if (r.empty()) break;
        s.push_back(pscale(r, Rational(-1)));
    }
    return s;
}
int sign_changes(const std::vector<Poly>& s, const Rational& x)
{
    int n = 0, last = 0;
    for (const auto& p : s) {
        const int v = sgn(peval(p, x));
        if (v == 0) continue;
        if (last != 0 && v != last) ++n;
        last = v;
    }
    return n;
}
/// The number of distinct real roots in (l, r] (Sturm).
int count_roots(const std::vector<Poly>& s, const Rational& l, const Rational& r)
{
    return sign_changes(s, l) - sign_changes(s, r);
}

/// A real root of a squarefree polynomial S: the rational value, or the only root of S in the
/// open interval (lo, hi), S(lo) and S(hi) not zero.
struct RealRoot
{
    Poly S;
    std::vector<Poly> st;
    bool exact = false;
    Rational value, lo, hi;
    void refine()
    {
        if (exact) return;
        const Rational m = (lo + hi) / Rational(2);
        const int sm = sgn(peval(S, m));
        if (sm == 0) {
            exact = true;
            value = m;
        } else if (sm == sgn(peval(S, lo)))
            lo = m;
        else
            hi = m;
    }
};

std::vector<RealRoot> real_roots(const Poly& S)
{
    std::vector<RealRoot> out;
    if (deg(S) <= 0) return out;
    const auto st = sturm(S);
    // Cauchy's bound: every root is smaller than B in magnitude, so S(-B), S(B) != 0.
    Rational B(0);
    for (int i = 0; i < deg(S); ++i) B = std::max(B, abs(S[i] / S.back()));
    B = B + Rational(1);
    std::vector<std::pair<Rational, Rational>> work{{-B, B}};
    while (!work.empty()) {
        auto [l, r] = work.back();
        work.pop_back();
        const int n = count_roots(st, l, r);
        if (n == 0) continue;
        if (n == 1) {
            RealRoot x;
            x.S = S;
            x.st = st;
            x.lo = l;
            x.hi = r;
            out.push_back(x);
            continue;
        }
        Rational m = (l + r) / Rational(2);
        while (sgn(peval(S, m)) == 0) m = (l + m) / Rational(2);
        work.push_back({m, r});
        work.push_back({l, m});
    }
    return out;
}

/// An interval that holds a number: its ends in doubles, each rounded outward.
struct Interval
{
    double lo, hi;
    int sign() const { return lo > 0 ? 1 : (hi < 0 ? -1 : 0); } ///< 0: not sure
};
Interval operator+(const Interval& a, const Interval& b)
{
    return {dn(a.lo + b.lo), up(a.hi + b.hi)};
}
Interval operator*(const Interval& a, const Interval& b)
{
    const double p = a.lo * b.lo, q = a.lo * b.hi, r = a.hi * b.lo, s = a.hi * b.hi;
    if (!std::isfinite(p + q + r + s)) return {-kInf, kInf};
    return {dn(std::min({p, q, r, s})), up(std::max({p, q, r, s}))};
}
Interval interval(const Rational& r)
{
    const auto [lo, hi] = bracket(r);
    return {lo, hi};
}
/// A polynomial that holds, coefficient by coefficient, a polynomial with rational ones.
using PolyI = std::vector<Interval>;
PolyI intervals(const Poly& p)
{
    PolyI r;
    for (const Rational& c : p) r.push_back(interval(c));
    return r;
}
PolyI operator+(PolyI a, const PolyI& b)
{
    if (a.size() < b.size()) a.resize(b.size(), {0, 0});
    for (size_t i = 0; i < b.size(); ++i) a[i] = a[i] + b[i];
    return a;
}
PolyI operator*(const PolyI& a, const PolyI& b)
{
    if (a.empty() || b.empty()) return {};
    PolyI r(a.size() + b.size() - 1, {0, 0});
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b.size(); ++j) r[i + j] = r[i + j] + a[i] * b[j];
    return r;
}

/// The sign of p on [l, l + w] if it is sure that p has no root there; 0 if it is sure that p has
/// one root there and p(l), p(l + w) != 0; nothing if neither is sure. By Descartes' rule: the
/// roots of p in (l, l + w) are the roots s > 0 of (1 + s)^n p(l + w / (1 + s)), counted with
/// multiplicity at most as many as the sign changes of its coefficients, and the same modulo 2. Its
/// first and last coefficients are p(l + w) and p(l).
std::optional<int> sure_sign_on(PolyI p, const Interval& l, const Interval& w)
{
    const int n = int(p.size()) - 1;
    const auto shift = [&](const Interval& x) { // p(t) becomes p(t + x)
        for (int i = 0; i < n; ++i)
            for (int j = n - 1; j >= i; --j) p[j] = p[j] + x * p[j + 1];
    };
    shift(l);
    Interval wi{1, 1};
    for (int i = 1; i <= n; ++i) {
        wi = wi * w;
        p[i] = p[i] * wi;
    }
    std::reverse(p.begin(), p.end());
    shift({1, 1});
    int changes = 0;
    for (int i = 0; i <= n; ++i) {
        if (p[i].sign() == 0) return std::nullopt;
        if (i > 0 && p[i].sign() != p[i - 1].sign()) ++changes;
    }
    if (changes > 1) return std::nullopt;
    return changes == 1 ? 0 : p[0].sign();
}

/// sign_at() below in doubles with bounded rounding, for a polynomial P whose coefficients p holds
/// and a root x that is not exact: the same halving of x's interval, up to the first part in which P
/// has no root. Each halving is made only if it is sure what the exact tests answer: that P has one
/// root in the part, or none, and on which side of the midpoint x lies. x is then left with the
/// interval that sign_at() leaves it with, which the point of (b) in triangle_reaches() depends on.
/// If one is not sure, nothing is returned and x is as before. Why: the exact test (gcds and
/// Sturm chains of rational polynomials) took 0.5 to 0.7 ms a call and 61 to 85 % of the time of all
/// exact tests of Growth, and more than 98 of 100 common points of two curves lie outside the part
/// (v05_t100033_out, v05_input1_out, screw15_out). This takes 3 to 6 us and settles 97 to 99 of 100
/// calls.
std::optional<int> sure_sign_at(const PolyI& p, RealRoot& x)
{
    if (p.empty()) return std::nullopt;
    const PolyI S = intervals(x.S);
    const Rational w = x.hi - x.lo;
    const Interval l = interval(x.lo), wd = interval(w);
    const auto sign_S = [&](const Interval& t) {
        Interval r = S.back();
        for (int i = deg(x.S) - 1; i >= 0; --i) r = r * t + S[i];
        return r.sign();
    };
    const int s_lo = sign_S(l);
    if (s_lo == 0) return std::nullopt;
    // The part [l + t w, l + (t + h) w], h = 2^-k: t and h are exact in doubles.
    double t = 0, h = 1;
    for (int k = 0; k < 50; ++k) {
        const auto s = sure_sign_on(p, l + Interval{t, t} * wd, Interval{h, h} * wd);
        if (!s) return std::nullopt;
        if (*s != 0) {
            if (k > 0) {
                x.lo = x.lo + Rational(t) * w;
                x.hi = x.lo + Rational(h) * w;
            }
            return s;
        }
        h /= 2;
        const int sm = sign_S(l + Interval{t + h, t + h} * wd);
        if (sm == 0) return std::nullopt;
        if (sm == s_lo) t += h;
    }
    return std::nullopt;
}

/// The sign of P at the root x (lem:exact-triangle, "Deciding": zero exactly when x is a root of
/// gcd(P, S); otherwise by halving the interval until P has no root in it).
int sign_at(const Poly& P0, RealRoot& x)
{
    Poly P = P0;
    trim(P);
    if (P.empty()) return 0;
    if (x.exact) return sgn(peval(P, x.value));
    if (const auto s = sure_sign_at(intervals(P), x)) return *s;
    const Poly g = pgcd(P, x.S);
    if (deg(g) >= 1 && sgn(peval(g, x.lo)) != sgn(peval(g, x.hi))) return 0;
    if (deg(P) == 0) return sgn(P[0]);
    const auto sp = sturm(squarefree(P));
    for (int it = 0; it < 4000; ++it) {
        if (x.exact) return sgn(peval(P, x.value));
        if (sgn(peval(P, x.lo)) != 0 && sgn(peval(P, x.hi)) != 0 &&
            count_roots(sp, x.lo, x.hi) == 0)
            return sgn(peval(P, x.lo));
        x.refine();
    }
    throw std::logic_error("grow_exact: sign at a real root not decided");
}

// ---- polynomials of degree at most 2 in the coordinates (x, y) of the plane of T.
struct Lin
{
    Rational c0, cx, cy;
};
struct Quad
{
    std::array<Rational, 6> c; ///< 1, x, y, x^2, xy, y^2
};
Quad lin_mul(const Lin& a, const Lin& b)
{
    Quad q;
    q.c[0] = a.c0 * b.c0;
    q.c[1] = a.c0 * b.cx + a.cx * b.c0;
    q.c[2] = a.c0 * b.cy + a.cy * b.c0;
    q.c[3] = a.cx * b.cx;
    q.c[4] = a.cx * b.cy + a.cy * b.cx;
    q.c[5] = a.cy * b.cy;
    return q;
}
Quad quad_axpy(const Quad& q, const Rational& s, const Quad& r) // q + s r
{
    Quad o;
    for (int i = 0; i < 6; ++i) o.c[i] = q.c[i] + s * r.c[i];
    return o;
}
Quad lin_as_quad(const Lin& l)
{
    Quad q;
    q.c[0] = l.c0;
    q.c[1] = l.cx;
    q.c[2] = l.cy;
    return q;
}

/// A face of I_0 on the plane P(x, y) = a + x u + y v: its barycentric coordinates (linear) and
/// q (quadratic).
struct PlaneFace
{
    std::vector<Lin> lam;
    Quad q;
    bool curve = false; ///< q is not constant and smaller than c^2 somewhere on the plane
};
PlaneFace
face_on_plane(const InputComplex::Face& F, const Vector3r& a, const Vector3r& u, const Vector3r& v)
{
    const Vector3r d0 = sub(a, F.o);
    PlaneFace out;
    if (F.n == 4) { // q = 0
        Lin s0{Rational(1), Rational(0), Rational(0)};
        for (const Vector3r& e : F.e) {
            const Lin li{dot(e, d0), dot(e, u), dot(e, v)};
            s0.c0 = s0.c0 - li.c0;
            s0.cx = s0.cx - li.cx;
            s0.cy = s0.cy - li.cy;
            out.lam.push_back(li);
        }
        out.lam.push_back(s0);
        return out;
    }
    // |d0 + x u + y v|^2
    out.q.c[0] = dot(d0, d0);
    out.q.c[1] = Rational(2) * dot(d0, u);
    out.q.c[2] = Rational(2) * dot(d0, v);
    out.q.c[3] = dot(u, u);
    out.q.c[4] = Rational(2) * dot(u, v);
    out.q.c[5] = dot(v, v);
    if (F.n == 1) return out;
    const int m = F.n - 1;
    std::array<Lin, 2> g;
    for (int i = 0; i < m; ++i) g[i] = {dot(F.e[i], d0), dot(F.e[i], u), dot(F.e[i], v)};
    Lin s0{Rational(1), Rational(0), Rational(0)};
    for (int i = 0; i < m; ++i) {
        Lin li{Rational(0), Rational(0), Rational(0)};
        for (int j = 0; j < m; ++j) {
            li.c0 = li.c0 + F.Ginv[i][j] * g[j].c0;
            li.cx = li.cx + F.Ginv[i][j] * g[j].cx;
            li.cy = li.cy + F.Ginv[i][j] * g[j].cy;
        }
        out.q = quad_axpy(out.q, Rational(-1), lin_mul(li, g[i]));
        s0.c0 = s0.c0 - li.c0;
        s0.cx = s0.cx - li.cx;
        s0.cy = s0.cy - li.cy;
        out.lam.push_back(li);
    }
    out.lam.push_back(s0);
    return out;
}

/// A quadratic in (x, y) in the coordinates X = x - k y, Y = y, as a polynomial in Y with
/// coefficients in X: [Y^0, Y^1, Y^2].
std::array<Poly, 3> in_XY(const Quad& q, const Rational& k)
{
    // x = X + k Y
    std::array<Poly, 3> r;
    r[0] = Poly{q.c[0], q.c[1], q.c[3]};
    r[1] = Poly{q.c[1] * k + q.c[2], Rational(2) * k * q.c[3] + q.c[4]};
    r[2] = Poly{q.c[3] * k * k + q.c[4] * k + q.c[5]};
    for (auto& p : r) trim(p);
    return r;
}

/// The smallest value of a convex quadratic q >= 0 on the plane; nothing if q is constant.
std::optional<Rational> plane_min(const Quad& q)
{
    const auto& c = q.c;
    if (sgn(c[1]) == 0 && sgn(c[2]) == 0 && sgn(c[3]) == 0 && sgn(c[4]) == 0 && sgn(c[5]) == 0)
        return std::nullopt;
    // grad = 0: [2 c3, c4; c4, 2 c5] (x, y) = -(c1, c2)
    auto val = [&](const Rational& x, const Rational& y) {
        return c[0] + c[1] * x + c[2] * y + c[3] * x * x + c[4] * x * y + c[5] * y * y;
    };
    if (auto z = solve({{Rational(2) * c[3], c[4]}, {c[4], Rational(2) * c[5]}}, {-c[1], -c[2]}))
        return val((*z)[0], (*z)[1]);
    // Rank 1 (a pair of parallel lines): the system is consistent, as q is bounded below.
    Rational x(0), y(0);
    if (sgn(c[3]) != 0)
        x = -c[1] / (Rational(2) * c[3]);
    else if (sgn(c[5]) != 0)
        y = -c[2] / (Rational(2) * c[5]);
    else
        throw std::logic_error("grow_exact: a quadratic bounded below with no square term");
    if (Rational(2) * c[3] * x + c[4] * y != -c[1] || c[4] * x + Rational(2) * c[5] * y != -c[2])
        throw std::logic_error("grow_exact: a convex quadratic with no minimum");
    return val(x, y);
}

/// A common point of two curves: X a real root, Y = N(X) / M(X), M(X) != 0.
struct CommonPoint
{
    RealRoot X;
    Poly N, M;
    /// The sign of a quadratic in (x, y) at the point: G = F0 M^2 + F1 N M + F2 N^2.
    int sign(const Quad& F, const Rational& k)
    {
        auto f = in_XY(F, k);
        if (!X.exact) {
            const PolyI n = intervals(N), m = intervals(M);
            const PolyI g =
                intervals(f[0]) * (m * m) + intervals(f[1]) * (n * m) + intervals(f[2]) * (n * n);
            if (const auto s = sure_sign_at(g, X)) return *s;
        }
        Poly G = padd(padd(pmul(f[0], pmul(M, M)), pmul(f[1], pmul(N, M))), pmul(f[2], pmul(N, N)));
        return sign_at(G, X);
    }
};

/// The common points of {p1 = 0} and {p2 = 0} (in (X, Y) coordinates, both of degree 2 in Y), or
/// nothing if k does not separate them (two real common points with the same X).
std::optional<std::vector<CommonPoint>> common_points(
    const std::array<Poly, 3>& p1,
    const std::array<Poly, 3>& p2)
{
    const Rational A1 = p1[2][0], A2 = p2[2][0];
    const Poly &b1 = p1[1], &c1 = p1[0], &b2 = p2[1], &c2 = p2[0];
    // Res_Y = (A1 c2 - A2 c1)^2 - (A1 b2 - A2 b1)(b1 c2 - b2 c1)
    const Poly u = psub(pscale(c2, A1), pscale(c1, A2));
    const Poly w = psub(pscale(b2, A1), pscale(b1, A2));
    const Poly z = psub(pmul(b1, c2), pmul(b2, c1));
    const Poly res = psub(pmul(u, u), pmul(w, z));
    std::vector<CommonPoint> out;
    if (res.empty()) return out; // a common factor: infinitely many common points
    // Eliminating Y^2: A2 p1 - A1 p2 = L1 Y + L0.
    const Poly L1 = psub(pscale(b1, A2), pscale(b2, A1));
    const Poly L0 = psub(pscale(c1, A2), pscale(c2, A1));
    for (auto& X : real_roots(squarefree(res))) {
        CommonPoint P;
        P.X = X;
        if (sign_at(L1, P.X) != 0) {
            P.N = pscale(L0, Rational(-1));
            P.M = L1;
        } else {
            // p1, p2 proportional at X: both Y-roots are common; k must make them one.
            const Poly disc = psub(pmul(b1, b1), pscale(c1, Rational(4) * A1));
            if (sign_at(disc, P.X) != 0) return std::nullopt;
            P.N = pscale(b1, Rational(-1));
            P.M = Poly{Rational(2) * A1};
        }
        out.push_back(P);
    }
    return out;
}

} // namespace

std::optional<Vector3r> triangle_reaches(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& bound,
    const Rational& tau_p)
{
    const auto cb = bracket(bound);
    const Rational zero(0), one(1);
    const Part T{{{{zero, zero}}, {{one, zero}}, {{zero, one}}}, {a, b, c}};
    // Where below_on_parts() settles T, f < bound on T, so (a) returns nothing, as each point it
    // takes has f >= bound: (a) is not read. Why: 5 halvings settle 99.3 % of the calls
    // (screw15_out, max_tol 5 tau, rounds 1 to 5: all but 4535 of 627709), but the others, only 42
    // of them cuts, took 55.1 of the 59.0 s of all calls. This settles the other 4493 in 0.4 s;
    // with 12 halvings in place of 16, 70 of them stay and take 2.4 s.
    // ONE BEHAVIOUR DIFFERS from reading (a) at once: where (a) would throw, this may return
    // nothing, the right answer, first.
    //  - "sign at a real root not decided" (sign_at(), after 4000 halvings): there is no proof
    //    that (a) cannot throw it on a T settled here. Never seen.
    //  - "no coordinates separate the common points": (a) never throws it. The coefficient of Y^2
    //    of a curve, c3 k^2 + c4 k + c5, is zero for at most 2 values of k: with c3 = c4 = c5 = 0,
    //    q >= 0 is linear, so constant, and has no curve. Two curves with finitely many common
    //    points have at most 4, complex ones included, and two of these have the same X = x - k y
    //    for at most one k. So at most 2 + 2 + 6 = 10 of the 64 values of k fail.
    //  - The throws of plane_min() need a q that is not convex or not bounded below, but q is a
    //    squared distance; those of (b) need a point of T with f >= bound.
    if (!on_parts_left(I, T, cb.first, 5, [](const Part&) { return true; }) ||
        I.below_on_parts(T.p, cb.first))
        return std::nullopt;
    const Vector3r u = sub(b, a), v = sub(c, a);
    const Rational c2 = bound * bound;
    Quad cq;
    cq.c[0] = c2;
    std::map<int, PlaneFace> planes;
    const auto plane = [&](const int f) -> const PlaneFace& {
        const auto [it, made] = planes.try_emplace(f);
        if (made) {
            it->second = face_on_plane(I.faces()[f], a, u, v);
            const auto m = plane_min(it->second.q);
            it->second.curve = m && *m < c2;
        }
        return it->second;
    };
    // The common points of two curves, in coordinates X = x - k y, Y = y that separate them.
    struct Common
    {
        Rational k;
        std::vector<CommonPoint> pts;
    };
    std::map<std::pair<int, int>, Common> commons;
    const auto common = [&](const int f, const int g) -> Common& {
        const auto [it, made] = commons.try_emplace({f, g});
        Common& C = it->second;
        if (!made) return C;
        const Quad q1 = quad_axpy(plane(f).q, Rational(-1), cq);
        const Quad q2 = quad_axpy(plane(g).q, Rational(-1), cq);
        for (int ki = 0; ki < 64; ++ki) {
            C.k = Rational(double(ki % 2 ? (ki + 1) / 2 : -(ki / 2)));
            const auto p1 = in_XY(q1, C.k), p2 = in_XY(q2, C.k);
            if (p1[2].empty() || p2[2].empty()) continue;
            if (auto pts = common_points(p1, p2)) {
                C.pts = std::move(*pts);
                return C;
            }
        }
        throw std::logic_error("grow_exact: no coordinates separate the common points");
    };
    // (a) on a part of T: a point P with f(P) = c that the proof of (a) names lies in a part that
    // is left, on two curves of faces at distance c from P, which the list for that part holds.
    std::optional<Vector3r> out;
    const auto exact = [&](const Part& S) {
        const auto faces = I.faces_within(S.p, cb.second);
        std::array<Lin, 3> in; // the part's barycentric coordinates, times one factor > 0
        for (int i = 0; i < 3; ++i) {
            const auto &p0 = S.xy[i], &p1 = S.xy[(i + 1) % 3], &p2 = S.xy[(i + 2) % 3];
            in[i] = {p1[0] * p2[1] - p2[0] * p1[1], p1[1] - p2[1], p2[0] - p1[0]};
            if (sgn(in[i].c0 + in[i].cx * p0[0] + in[i].cy * p0[1]) < 0)
                in[i] = {-in[i].c0, -in[i].cx, -in[i].cy};
        }
        // The curves that meet the part: q is convex, so q < c^2 at its corners keeps C out of it.
        std::vector<int> R;
        for (const int f : faces) {
            const PlaneFace& F = plane(f);
            if (!F.curve) continue;
            const auto& q = F.q.c;
            for (const auto& [x, y] : S.xy) {
                const Rational qx = q[0] + x * (q[1] + x * q[3] + y * q[4]) + y * (q[2] + y * q[5]);
                if (qx < c2) continue;
                R.push_back(f);
                break;
            }
        }
        for (size_t ii = 0; ii < R.size(); ++ii) {
            for (size_t jj = ii + 1; jj < R.size(); ++jj) {
                Common& C = common(R[ii], R[jj]);
                for (auto& P : C.pts) {
                    bool ok = true;
                    for (const Lin& l : in) ok = ok && P.sign(lin_as_quad(l), C.k) >= 0;
                    // f >= bound: every face active at P has q >= bound^2.
                    for (size_t f = 0; f < faces.size() && ok; ++f) {
                        const PlaneFace& F = plane(faces[f]);
                        bool active = true;
                        for (const auto& l : F.lam)
                            active = active && P.sign(lin_as_quad(l), C.k) >= 0;
                        ok = !active || P.sign(quad_axpy(F.q, Rational(-1), cq), C.k) >= 0;
                    }
                    if (!ok) continue;
                    // (b): rational points that tend to P, until one is in the open triangle T with
                    // f >= bound - tau_p.
                    for (int it = 0; it < 4000; ++it) {
                        const Rational X = P.X.exact ? P.X.value : (P.X.lo + P.X.hi) / Rational(2);
                        const Rational Mx = peval(P.M, X);
                        if (sgn(Mx) != 0) {
                            const Rational Y = peval(P.N, X) / Mx, x = X + C.k * Y;
                            if (sgn(x) > 0 && sgn(Y) > 0 && x + Y < Rational(1)) {
                                const Vector3r pt = affine(a, u, v, x, Y);
                                if (f_ge(I.sq_dist(pt), bound - tau_p)) {
                                    out = pt;
                                    return true;
                                }
                            }
                        }
                        if (P.X.exact)
                            throw std::logic_error(
                                "grow_exact: the rational point of (a) fails (b)");
                        P.X.refine();
                    }
                    throw std::logic_error(
                        "grow_exact: no rational point for lem:exact-triangle(b)");
                }
            }
        }
        return false;
    };
    on_parts_left(I, T, cb.first, 5, exact);
    return out;
}

std::optional<Vector3r> rise_on_triangle(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& f2a,
    const Rational& f2b,
    const Rational& f2c,
    const CutParams& p)
{
    const Rational top = std::max({f2a, f2b, f2c});
    if (side(top, p) == Side::Beyond) return std::nullopt;
    const Rational bound = p.delta + p.max_tol;
    // f is 1-Lipschitz, so at x = sum w_i v_i it is at most sum w_i (f(v_i) + |x - v_i|), and
    // (sum w_i |x - v_i|)^2 <= sum w_i |x - v_i|^2 = sum_{i<j} w_i w_j |v_i - v_j|^2 <= L^2 / 3, L
    // the longest edge.
    if (I.lipschitz() == 1 &&
        up(sqrt_ub(top) + sqrt_ub(longest_sq(a, b, c) / Rational(3))) < bracket(bound).first)
        return std::nullopt;
    // W's term can be that large only at a distance >= 0 from W: where max_tol < l.
    if (I.has_forbidden() && I.reach_of_forbidden(bound.to_double()) > 0) {
        if (const auto w = search(I, {a, b, c}, bound.to_double(), .1 * p.tau.to_double(), true))
            return affine(a, sub(b, a), sub(c, a), Rational((*w)[1]), Rational((*w)[2]));
    }
    return triangle_reaches(I, a, b, c, bound, p.tau_p);
}

std::optional<Vector3r> dip_on_triangle(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& f2a,
    const Rational& f2b,
    const Rational& f2c,
    const CutParams& p)
{
    const Rational low = std::min({f2a, f2b, f2c});
    if (side(low, p) == Side::Inside) return std::nullopt;
    const bool between = I.between_sets({a, b, c}, p);
    const Rational bound = p.delta - (between ? I.between_tol(p) : p.max_tol);
    if (sgn(bound) < 0) return std::nullopt;
    if (I.has_forbidden()) {
        const auto w =
            search(I, {a, b, c}, bound.to_double(), .1 * p.tau.to_double(), false, between);
        if (!w) return std::nullopt;
        return affine(a, sub(b, a), sub(c, a), Rational((*w)[1]), Rational((*w)[2]));
    }
    // f^2 - |x|^2 is concave (dip_ruled_out()), so at x = sum w_i v_i
    //   f(x)^2 >= sum w_i f(v_i)^2 - sum_{i<j} w_i w_j |v_i - v_j|^2 >= min_i f(v_i)^2 - L^2 / 3.
    if (low - longest_sq(a, b, c) / Rational(3) > bound * bound) return std::nullopt;
    const auto m =
        min_sq_over(I, I.faces_within({a, b, c}, bracket(bound).second, true), {a, b, c});
    if (!m || !f_le(m->first, bound)) return std::nullopt;
    // The point is in the open triangle: its barycentric coordinates in the plane of T are
    // positive, as the rule applies to no edge, so the minimum is not taken on the boundary.
    const Vector3r u = sub(b, a), v = sub(c, a), w = sub(m->second, a);
    const Rational uu = dot(u, u), uv = dot(u, v), vv = dot(v, v), det = uu * vv - uv * uv;
    const Rational x = (vv * dot(w, u) - uv * dot(w, v)) / det,
                   y = (uu * dot(w, v) - uv * dot(w, u)) / det;
    if (!(sgn(x) > 0 && sgn(y) > 0 && x + y < Rational(1)))
        throw std::logic_error("grow_exact: dip point on the boundary of the triangle");
    return m->second;
}

// ============================================================================================
// The size of a d-simplex against the guard l (sec:termination).
// ============================================================================================

namespace {

/// An element of Q(sqrt q_0, ..., sqrt q_{k-1}): x[mask] is the coefficient of the product of
/// sqrt q_i over the bits i of mask.
using FieldElt = std::vector<Rational>;

FieldElt fmul(const FieldElt& x, const FieldElt& y, const std::vector<Rational>& q)
{
    FieldElt r(x.size());
    for (size_t m1 = 0; m1 < x.size(); ++m1) {
        if (sgn(x[m1]) == 0) continue;
        for (size_t m2 = 0; m2 < y.size(); ++m2) {
            if (sgn(y[m2]) == 0) continue;
            Rational t = x[m1] * y[m2];
            for (size_t i = 0; i < q.size(); ++i)
                if ((m1 & m2) & (size_t(1) << i)) t = t * q[i];
            r[m1 ^ m2] = r[m1 ^ m2] + t;
        }
    }
    return r;
}

/// The sign of x in Q(sqrt q_0, ..., sqrt q_{k-1}), the last root removed first.
int fsign(const FieldElt& x, const std::vector<Rational>& q, int k)
{
    if (k == 0) return sgn(x[0]);
    const size_t half = size_t(1) << (k - 1);
    FieldElt beta(x.begin(), x.begin() + half), gamma(x.begin() + half, x.begin() + 2 * half);
    const std::vector<Rational> qs(q.begin(), q.begin() + (k - 1));
    const int sb = fsign(beta, qs, k - 1), sg = fsign(gamma, qs, k - 1);
    if (sg == 0 || sgn(q[k - 1]) == 0) return sb;
    if (sb == 0) return sg;
    if (sb == sg) return sb;
    const FieldElt b2 = fmul(beta, beta, qs), g2 = fmul(gamma, gamma, qs);
    FieldElt t(half);
    for (size_t i = 0; i < half; ++i) t[i] = b2[i] - g2[i] * q[k - 1];
    return sb * fsign(t, qs, k - 1);
}

} // namespace

int sign_sum_sqrt(
    const Rational& r0,
    const std::vector<Rational>& r,
    const std::vector<Rational>& q)
{
    if (r.size() != q.size()) throw std::invalid_argument("grow_exact: sign_sum_sqrt sizes");
    for (const auto& x : q)
        if (sgn(x) < 0) throw std::invalid_argument("grow_exact: square root of a negative number");
    const int k = int(q.size());
    FieldElt x(size_t(1) << k);
    x[0] = r0;
    for (int i = 0; i < k; ++i) x[size_t(1) << i] = r[i];
    return fsign(x, q, k);
}

Rational volume(const std::array<Vector2r, 3>& t)
{
    return abs((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) -
               (t[1][1] - t[0][1]) * (t[2][0] - t[0][0])) /
           Rational(2);
}

Rational volume(const std::array<Vector3r, 4>& t)
{
    return abs(dot(sub(t[1], t[0]), cross(sub(t[2], t[0]), sub(t[3], t[0])))) / Rational(6);
}

namespace {

/// The sign of 2 d |sigma| - l S in doubles, for a d-simplex with the N = d + 1 vertices p, where it
/// is certain; else 0, no answer. All coordinates, truncated to doubles, are at most M in magnitude,
/// and u = 2^-53. A coordinate of an edge is off by at most 6 u M and is at most D, which includes
/// that error. So a coordinate of the product of two edges is off by at most 36 u M D, the
/// determinant by at most 72 u M D (d = 2, twice the product) or 200 u M D^2 (d = 3), S by at most
/// 70 u M (d = 2) or 200 u M D (d = 3), and l by 2 u l; all are below 1024 u M D^(d-2) (D + l).
template <size_t N>
int size_sign_certain(const std::array<Vector3d, N>& p, const Rational& l_)
{
    const double M = coord_max(p.data(), int(N)), l = l_.to_double();
    std::array<Vector3d, N - 1> e;
    double D = 0;
    for (size_t i = 0; i + 1 < N; ++i) {
        e[i] = p[i + 1] - p[0];
        D = std::max(D, e[i].cwiseAbs().maxCoeff());
    }
    D = 2 * D + 0x1p-49 * M; // an edge off p[0] is a difference of two of e
    double value, err = 0x1p-43 * M * (D + l);
    if constexpr (N == 3) {
        value =
            2 * e[0].cross(e[1]).norm() - l * (e[0].norm() + e[1].norm() + (e[1] - e[0]).norm());
    } else {
        const Vector3d n01 = e[0].cross(e[1]), n12 = e[1].cross(e[2]), n20 = e[2].cross(e[0]);
        value = std::abs(n01.dot(e[2])) -
                l * 0.5 * (n01.norm() + n12.norm() + n20.norm() + (n01 + n12 + n20).norm());
        err *= D;
    }
    err += std::numeric_limits<double>::min();
    // Not finite: no answer.
    return value > err ? 1 : value < -err ? -1 : 0;
}

} // namespace

int size_sign(const std::array<Vector2r, 3>& t, const Rational& l)
{
    if (const int c =
            size_sign_certain<3>({{to_d(lift(t[0])), to_d(lift(t[1])), to_d(lift(t[2]))}}, l))
        return c;
    // 2 d |sigma| - l (sum of the edge lengths), d = 2.
    std::vector<Rational> r, q;
    for (int i = 0; i < 3; ++i) {
        const Vector3r e = sub(lift(t[(i + 1) % 3]), lift(t[i]));
        q.push_back(dot(e, e));
        r.push_back(-l);
    }
    return sign_sum_sqrt(Rational(4) * volume(t), r, q);
}

int size_sign(const std::array<Vector3r, 4>& t, const Rational& l)
{
    if (const int c = size_sign_certain<4>({{to_d(t[0]), to_d(t[1]), to_d(t[2]), to_d(t[3])}}, l))
        return c;
    // 2 d |sigma| - l (sum of the facet areas), d = 3; area^2 = |cross|^2 / 4.
    std::vector<Rational> r, q;
    for (int i = 0; i < 4; ++i) {
        const Vector3r& p0 = t[(i + 1) % 4];
        const Vector3r n = cross(sub(t[(i + 2) % 4], p0), sub(t[(i + 3) % 4], p0));
        q.push_back(dot(n, n) / Rational(4));
        r.push_back(-l);
    }
    return sign_sum_sqrt(Rational(6) * volume(t), r, q);
}

bool acyclic(std::array<std::vector<std::vector<size_t>>, 4>& x)
{
    std::vector<char> paired(x[3].size(), 0);
    for (size_t d = 3; d > 0; --d) {
        std::vector<long> at(x[d - 1].size(), -1); // the column with that lowest entry
        for (size_t i = 0; i < x[d].size(); ++i) {
            if (paired[i]) continue;
            std::vector<size_t>& c = x[d][i];
            std::sort(c.begin(), c.end());
            while (!c.empty() && at[c.back()] >= 0) {
                const std::vector<size_t>& o = x[d][size_t(at[c.back()])];
                std::vector<size_t> y;
                std::set_symmetric_difference(
                    c.begin(),
                    c.end(),
                    o.begin(),
                    o.end(),
                    std::back_inserter(y));
                c.swap(y);
            }
            if (c.empty()) return false;
            at[c.back()] = long(i);
        }
        paired.assign(at.size(), 0);
        for (size_t i = 0; i < at.size(); ++i) paired[i] = at[i] >= 0;
    }
    return std::all_of(paired.begin(), paired.end(), [](const char c) { return c != 0; });
}

} // namespace wmtk::components::topological_offset::grow_exact
