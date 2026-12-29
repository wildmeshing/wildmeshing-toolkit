#include "GrowthExact.hpp"
#include "LabelChangeTest.hpp"

#include <wmtk/utils/Logger.hpp>

#include <Eigen/Geometry>
#include <SimpleBVH/BVH.hpp>

#include <gmp.h>

#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace wmtk::components::topological_offset::grow_exact {

// ============================================================================================
// f^2 compared with a bound.
// ============================================================================================

bool f_ge(const Rational& f2, const Rational& c)
{
    return c.get_sign() <= 0 || f2 >= c * c;
}
bool f_gt(const Rational& f2, const Rational& c)
{
    return c.get_sign() < 0 || f2 > c * c;
}
bool f_le(const Rational& f2, const Rational& c)
{
    return !f_gt(f2, c);
}
bool f_lt(const Rational& f2, const Rational& c)
{
    return !f_ge(f2, c);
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

// ============================================================================================
// Bounds of distances in doubles.
// ============================================================================================

namespace {

/// The halvings of an interval on an edge or around a root, and of an edge's nearest root. All end
/// long before; at the bound the run throws and writes no mesh.
constexpr int max_halvings = 4000;

// A rational r lies in [dn(r), up(r)]: mpq_get_d truncates, so it is off by less than one unit in
// the last place. An operation on doubles rounded outward by one step holds the exact result.
constexpr double kInf = std::numeric_limits<double>::infinity();
double dn(double x)
{
    return std::nextafter(x, -kInf);
}
double up(double x)
{
    return std::nextafter(x, kInf);
}
std::pair<double, double> bracket(const Rational& r)
{
    const double d = r.to_double();
    return {dn(d), up(d)};
}
/// An upper bound of the square root of r >= 0.
double sqrt_ub(const Rational& r)
{
    return up(std::sqrt(up(r.to_double())));
}

std::vector<Vector3d> in_doubles(const std::vector<Vector3r>& pts)
{
    std::vector<Vector3d> p;
    for (const Vector3r& x : pts) p.push_back(to_double(x));
    return p;
}

/// The box of some points, rounded outward.
std::array<Vector3d, 2> hull_box(const std::vector<Vector3d>& pts)
{
    Eigen::AlignedBox3d box;
    for (const Vector3d& p : pts) box.extend(p);
    return {{box.min().unaryExpr(&dn), box.max().unaryExpr(&up)}};
}

/// A face of I in doubles: its vertices v[0 .. n - 1], each coordinate truncated.
struct SimplexD
{
    int n = 0;
    std::array<Vector3d, 4> v;
    bool maximal = false; ///< in no other face
};

/// near_weights() of a triangle, by the regions of its vertices, its edges and its inside.
std::array<double, 4> triangle_weights(const Vector3d& x, const Vector3d* v)
{
    std::array<double, 4> w{{0, 0, 0, 0}};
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
    for (double& c : w) c = std::max(c, 0.);
    return w;
}

/// near_weights() of a tetrahedron: x if it is inside, else the nearest point of its triangles.
std::array<double, 4> tetrahedron_weights(const Vector3d& x, const Vector3d* v)
{
    std::array<double, 4> w;
    const Vector3d a = v[1] - v[0], b = v[2] - v[0], c = v[3] - v[0], d = x - v[0];
    const double det = a.dot(b.cross(c));
    w[1] = d.dot(b.cross(c)) / det;
    w[2] = d.dot(c.cross(a)) / det;
    w[3] = d.dot(a.cross(b)) / det;
    w[0] = 1 - w[1] - w[2] - w[3];
    if (w[0] >= 0 && w[1] >= 0 && w[2] >= 0 && w[3] >= 0) return w;
    double best = kInf;
    for (int o = 0; o < 4; ++o) {
        const std::array<int, 3> id{{o == 0 ? 1 : 0, o <= 1 ? 2 : 1, o <= 2 ? 3 : 2}};
        const std::array<Vector3d, 3> t{{v[id[0]], v[id[1]], v[id[2]]}};
        const auto wt = triangle_weights(x, t.data());
        const double s = (x - wt[0] * t[0] - wt[1] * t[1] - wt[2] * t[2]).squaredNorm();
        if (!(s < best)) continue;
        best = s;
        w = {{0, 0, 0, 0}};
        for (int k = 0; k < 3; ++k) w[id[k]] = wt[k];
    }
    return w;
}

/// Weights >= 0 of the point of the simplex v[0 .. n - 1] nearest to x, up to rounding. The bounds
/// below hold for any weights; near ones make them tight.
std::array<double, 4> near_weights(const Vector3d& x, const Vector3d* v, int n)
{
    if (n == 1) return {{1, 0, 0, 0}};
    if (n == 3) return triangle_weights(x, v);
    if (n == 4) return tetrahedron_weights(x, v);
    const Vector3d e = v[1] - v[0];
    const double t = std::clamp((x - v[0]).dot(e) / e.squaredNorm(), 0., 1.);
    return {{1 - t, t, 0, 0}};
}
/// The point with these weights.
Vector3d near_point(const Vector3d& x, const Vector3d* v, int n)
{
    const auto w = near_weights(x, v, n);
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
double coord_max(const Vector3d* p, size_t n)
{
    double M = 0;
    for (size_t i = 0; i < n; ++i) M = std::max(M, p[i].cwiseAbs().maxCoeff());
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

/// A lower and an upper bound of the distance between the convex hull of the points p (at most 3)
/// and a simplex: for any vector n it is at least the smallest n . (p_i - v_j) / |n|, and at most
/// |n| if n is the difference of a point of each. n: that of a nearest pair, up to rounding, which
/// makes the bounds tight; 0 if they meet.
std::pair<double, double>
separation(const std::vector<Vector3d>& p, const SimplexD& S, const double err)
{
    double best = kInf;
    Vector3d n = Vector3d::Zero();
    const auto take = [&](const Vector3d& d) {
        const double s = d.squaredNorm();
        if (s < best) best = s, n = d;
    };
    const int np = int(p.size());
    for (const Vector3d& x : p) take(x - near_point(x, S.v.data(), S.n));
    if (np > 1) {
        for (int j = 0; j < S.n; ++j) take(near_point(S.v[j], p.data(), np) - S.v[j]);
        for (int i = 0; i < np; ++i)
            for (int k = i + 1; k < np; ++k)
                for (int j = 0; j < S.n; ++j)
                    for (int l = j + 1; l < S.n; ++l)
                        take(segments_diff(p[i], p[k], S.v[j], S.v[l]));
    }
    double h = kInf;
    for (const Vector3d& x : p)
        for (int j = 0; j < S.n; ++j) h = std::min(h, n.dot(x - S.v[j]));
    const double r = h / n.norm() - err;
    return {r > 0 ? r : 0, best < kInf ? n.norm() + err : kInf}; // r also for n = 0
}

/// The corners of an edge or a triangle (n = 2 or 3) by barycentric coordinates or positions.
using Corners = std::array<Vector3d, 3>;

/// Appends the 2 halves of an edge or the 4 parts of a triangle at the midpoints of its edges.
void halve(const Corners& t, const size_t n, std::vector<Corners>& out)
{
    const Vector3d ab = (t[0] + t[1]) / 2;
    if (n == 2) {
        out.push_back({{t[0], ab, t[2]}}), out.push_back({{ab, t[1], t[2]}});
        return;
    }
    const Vector3d bc = (t[1] + t[2]) / 2, ca = (t[2] + t[0]) / 2;
    out.push_back({{t[0], ab, ca}}), out.push_back({{ab, t[1], bc}});
    out.push_back({{ca, bc, t[2]}}), out.push_back({{ab, bc, ca}});
}
/// The whole simplex in barycentric coordinates, and the point with coordinates w on the simplex p.
const Corners kWhole{{Vector3d::UnitX(), Vector3d::UnitY(), Vector3d::UnitZ()}};
template <typename Points>
Vector3d point_at(const Vector3d& w, const Points& p)
{
    Vector3d x = Vector3d::Zero();
    for (size_t i = 0; i < p.size(); ++i) x += w[i] * p[i];
    return x;
}
/// The largest distance from x to a corner of the part t of p.
template <typename Points>
double radius(const Corners& t, const Points& p, const Vector3d& x)
{
    double r = 0;
    for (size_t i = 0; i < p.size(); ++i) r = std::max(r, (point_at(t[i], p) - x).norm());
    return r;
}

} // namespace

// ============================================================================================
// The input and the forbidden set.
// ============================================================================================

namespace {

/// The faces of a simplex, itself included, its vertices in order.
template <typename T>
std::vector<std::vector<T>> faces_of(const std::vector<T>& s)
{
    std::vector<std::vector<T>> out;
    for (size_t mask = 1; mask < (size_t(1) << s.size()); ++mask) {
        out.emplace_back();
        for (size_t i = 0; i < s.size(); ++i)
            if (mask & (size_t(1) << i)) out.back().push_back(s[i]);
    }
    return out;
}

using Ids = std::vector<int64_t>;

/// The faces of all simplices, each once and sorted, less those of the tetrahedra inside |I|: a
/// triangle in two of them, and an edge or a vertex in one of them and in no triangle that is left.
std::vector<Ids> closure(const std::vector<Ids>& simplices)
{
    std::set<Ids> all, on_boundary;
    for (const Ids& s : simplices) {
        if (s.empty() || s.size() > 4) log_and_throw_error("grow_exact: size of a simplex of I");
        const std::set<int64_t> v(s.begin(), s.end());
        for (const Ids& f : faces_of(Ids(v.begin(), v.end()))) all.insert(f);
    }
    std::map<Ids, int> in_tets; // the tetrahedra at each of their faces
    for (const Ids& s : all)
        if (s.size() == 4)
            for (const Ids& f : faces_of(s)) ++in_tets[f];
    for (const Ids& s : all) {
        const auto it = in_tets.find(s);
        if (s.size() == 3 && (it == in_tets.end() || it->second == 1))
            for (const Ids& f : faces_of(s)) on_boundary.insert(f);
    }
    std::vector<Ids> out;
    for (const Ids& f : all)
        if (f.size() == 4 || !in_tets.count(f) || on_boundary.count(f)) out.push_back(f);
    return out;
}

/// The face with the vertices w; nothing if it is flat.
std::optional<InputComplex::Face> make_face(const std::vector<Vector3r>& w)
{
    InputComplex::Face F;
    F.n = int(w.size());
    F.o = w[0];
    for (int i = 1; i < F.n; ++i) F.e[i - 1] = w[i] - w[0];
    if (F.n == 1) return F;
    if (F.n == 2) {
        const Rational det = F.e[0].squaredNorm();
        if (det.get_sign() == 0) return std::nullopt;
        F.dual[0] = F.e[0] / det;
        return F;
    }
    std::array<Vector3r, 3> e = F.e;
    if (F.n == 3) e[2] = e[0].cross(e[1]);
    const Rational det = e[0].dot(e[1].cross(e[2]));
    if (det.get_sign() == 0) return std::nullopt;
    for (int i = 0; i + 1 < F.n; ++i) F.dual[i] = e[(i + 1) % 3].cross(e[(i + 2) % 3]) / det;
    return F;
}

/// The squared distance from p to the hull of F if the point of the hull nearest to p lies in F.
std::optional<Rational> face_sq_dist(const InputComplex::Face& F, const Vector3r& p)
{
    const Vector3r d = p - F.o;
    std::array<Rational, 3> l; // the barycentric coordinates but that of vertex 0, last
    Rational last(1);
    for (int i = 0; i + 1 < F.n; ++i) {
        l[i] = F.dual[i].dot(d);
        if (l[i].get_sign() < 0) return std::nullopt;
        last = last - l[i];
    }
    if (last.get_sign() < 0) return std::nullopt;
    Rational q = d.squaredNorm();
    for (int i = 0; i + 1 < F.n; ++i) q = q - l[i] * F.e[i].dot(d);
    return q;
}

} // namespace

/// The faces in doubles, as m_faces.
struct InputComplex::Near
{
    std::vector<SimplexD> s;
    double M = 0; ///< the largest coordinate
    SimpleBVH::BVH tree; ///< of the faces' boxes
    /// The simplex that gave parts_near() its last yes, tried first there: the next part is likely
    /// beside it. Not in one_near(): it decides which parts of a triangle are searched for a cut, so
    /// the place of the cut would depend on the triangles asked before.
    mutable std::atomic<int> last{-1};

    /// Whether simplex i is closer than c to each of the n points p, by dist_ub().
    bool near(const int i, const Vector3d* p, const size_t n, const double c, const double err)
        const
    {
        return std::all_of(p, p + n, [&](const Vector3d& x) { return dist_ub(x, s[i], err) < c; });
    }
    /// Whether the points are closer than c to q, the point of |I| nearest to their middle, up to
    /// rounding (-1), or to a maximal simplex that holds q (its number). None decides nothing.
    std::optional<int> one_near(const Vector3d* p, const size_t n, const double c, const double err)
        const
    {
        Vector3d mid = Vector3d::Zero(), q;
        for (size_t i = 0; i < n; ++i) mid += p[i] / double(n);
        double d2;
        tree.nearest_facet(mid, q, d2);
        if (std::all_of(p, p + n, [&](const Vector3d& x) { return (x - q).norm() + err < c; }))
            return -1;
        std::vector<unsigned int> hits;
        tree.intersect_box(q.array() - err, q.array() + err, hits);
        for (const unsigned int i : hits)
            if (s[i].maximal && near(int(i), p, n, c, err)) return int(i);
        return std::nullopt;
    }
    /// Whether each part of the edge or triangle t (n = 2, 3), halved at most so many times, is
    /// closer than c to `last` or by one_near(). False decides nothing.
    bool parts_near(
        const Corners& t,
        const size_t n,
        const double c,
        const double err,
        const int halvings) const
    {
        if (last >= 0 && near(last, t.data(), n, c, err)) return true;
        if (const auto i = one_near(t.data(), n, c, err)) {
            if (*i >= 0) last = *i;
            return true;
        }
        if (halvings == 0) return false;
        std::vector<Corners> parts;
        halve(t, n, parts);
        return std::all_of(parts.rbegin(), parts.rend(), [&](const Corners& q) {
            return parts_near(q, n, c, err, halvings - 1);
        });
    }
};

InputComplex::InputComplex(const std::vector<Vector3r>& V, const std::vector<Ids>& simplices)
{
    const auto N = std::make_shared<Near>();
    std::vector<Ids> ids;
    std::set<Ids> in_other;
    std::vector<std::array<Vector3d, 2>> boxes;
    for (const Ids& f : closure(simplices)) {
        std::vector<Vector3r> w;
        for (const int64_t v : f) w.push_back(V[v]);
        const auto F = make_face(w);
        if (!F) continue;
        m_faces.push_back(*F);
        ids.push_back(f);
        for (const Ids& g : faces_of(f))
            if (g.size() < f.size()) in_other.insert(g);
        const auto p = in_doubles(w);
        N->M = std::max(N->M, coord_max(p.data(), p.size()));
        boxes.push_back(hull_box(p));
        N->s.emplace_back();
        N->s.back().n = F->n;
        std::copy(p.begin(), p.end(), N->s.back().v.begin());
    }
    if (m_faces.empty()) log_and_throw_error("grow_exact: I is empty");
    for (size_t i = 0; i < ids.size(); ++i) N->s[i].maximal = !in_other.count(ids[i]);
    N->tree.init(boxes);
    // The callbacks hold the address of Near, which copies of this object share.
    const Near* const n = N.get();
    N->tree.set_get_point_callback([n](int i) { return n->s[size_t(i)].v[0]; });
    N->tree.set_leaf_distance_callback([n](const Vector3d& p, int i, Vector3d& q, double& d2) {
        q = near_point(p, n->s[size_t(i)].v.data(), n->s[size_t(i)].n);
        d2 = (p - q).squaredNorm();
    });
    m_near = N;
}

namespace {
std::vector<Vector3r> lifted(const std::vector<Vector2r>& V)
{
    std::vector<Vector3r> out;
    for (const Vector2r& p : V) out.push_back(lift(p));
    return out;
}
} // namespace

InputComplex::InputComplex(const std::vector<Vector2r>& V, const std::vector<Ids>& simplices)
    : InputComplex(lifted(V), simplices)
{}

std::vector<int>
InputComplex::faces_within(const std::vector<Vector3r>& pts, double r, const bool nearest) const
{
    // The tree gives the faces whose box meets the box of pts grown by r; then the distance.
    const auto p = in_doubles(pts);
    const double err = bound_error(std::max(m_near->M, coord_max(p.data(), p.size())));
    const auto [lo, hi] = hull_box(p);
    std::vector<unsigned int> hits;
    m_near->tree.intersect_box(
        (lo.array() - r).unaryExpr(&dn),
        (hi.array() + r).unaryExpr(&up),
        hits);
    std::vector<std::pair<double, int>> near;
    for (const unsigned int i : hits) {
        const auto [lb, ub] = separation(p, m_near->s[i], err);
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
    std::map<size_t, int64_t> id; // the vertices of W, numbered as they come
    std::vector<Vector3r> V;
    std::vector<Ids> S;
    for (const ForbiddenSimplex& s : W) {
        S.emplace_back();
        for (const size_t v : s.v) {
            const auto [it, added] = id.emplace(v, int64_t(V.size()));
            if (added) V.push_back(pos(v));
            S.back().push_back(it->second);
        }
    }
    label_change::detail::UnionFind parts(V.size());
    for (const Ids& s : S)
        for (const int64_t v : s) parts.join(v, s[0]);
    std::vector<char> touches(V.size(), 0), holds(V.size(), 0); // a vertex of I, a simplex of I
    for (const auto& [v, i] : id)
        if (on_i(v)) touches[parts.find(i)] = 1;
    for (size_t i = 0; i < W.size(); ++i)
        if (W[i].in_i) holds[parts.find(S[i][0])] = 1;
    std::array<std::vector<Ids>, 2> of; // by whether O may be in contact with the part
    for (const Ids& s : S) {
        const size_t r = parts.find(s[0]);
        of[touches[r] && !holds[r]].push_back(s);
    }
    for (const int k : {0, 1})
        if (!of[k].empty()) m_w[k] = std::make_shared<const InputComplex>(V, of[k]);
    m_w_l = l;
    m_w_shift = l + p.delta.to_double();
    m_w_tau = p.tau == Rational(.5 * l) ? 0 : p.tau.to_double();
}

bool InputComplex::on_touching_part(const Vector3r& x) const
{
    return m_w[1] && m_w[1]->sq_dist(x).get_sign() == 0;
}

double InputComplex::rescaled(const double s, const double from, const double to) const
{
    if (m_w_tau == 0) return s;
    const double x = s - (m_w_shift - m_w_l);
    return m_w_shift - m_w_l +
           (std::abs(x) <= from ? x * to / from : std::copysign(std::abs(x) - from + to, x));
}

double InputComplex::lipschitz() const
{
    return (m_w[1] ? 2. : 1.) * (has_forbidden() ? std::max(1., 2 * m_w_tau / m_w_l) : 1.);
}

double InputComplex::reach_of_forbidden(const double c) const
{
    return m_w_shift - g_inverse(c);
}

double InputComplex::forbidden_level(const int k, const double d, const double f) const
{
    return k ? m_w_shift - m_w_l + std::min(m_w_l, f) - d : m_w_shift - d;
}

Vector3d InputComplex::nearest(const Vector3d& x) const
{
    Vector3d q;
    double d2;
    m_near->tree.nearest_facet(x, q, d2);
    return q;
}

double InputComplex::dist(const Vector3d& x) const
{
    return (nearest(x) - x).norm();
}

double InputComplex::dist_to_forbidden(const Vector3d& x) const
{
    double d = kInf;
    for (const auto& w : m_w)
        if (w) d = std::min(d, w->dist(x));
    return d;
}

double InputComplex::forbidden_term(const Vector3d& x, const double f) const
{
    double v = 0;
    for (const int k : {0, 1})
        if (m_w[k]) v = std::max(v, g(forbidden_level(k, m_w[k]->dist(x), f)));
    return v;
}

double InputComplex::forbidden_term(const Vector3d& x) const
{
    return forbidden_term(x, dist(x));
}

double InputComplex::value(const Vector3d& x) const
{
    const double f = dist(x);
    return std::max(f, forbidden_term(x, f));
}

void InputComplex::toward_forbidden(const Vector3d& x, Vector3d& dir) const
{
    const Vector3d to_i = nearest(x) - x;
    const double f = to_i.norm();
    double best = f;
    for (const int k : {0, 1}) {
        if (!m_w[k]) continue;
        const Vector3d w = m_w[k]->nearest(x) - x;
        const double v = g(forbidden_level(k, w.norm(), f));
        if (!(v > best)) continue;
        best = v;
        dir = k ? w.normalized() : w;
        if (k && f < m_w_l && f > 0) dir -= to_i / f;
    }
}

Vector3d InputComplex::gradient(const Vector3d& x) const
{
    Vector3d g = x - nearest(x);
    toward_forbidden(x, g);
    return g;
}

bool InputComplex::on_crossing(const Vector3d& x, const double delta, const double eps) const
{
    return has_forbidden() && std::abs(dist(x) - delta) <= eps &&
           std::abs(dist_to_forbidden(x) - m_w_l) <= eps;
}

std::optional<Vector3d>
InputComplex::crossing(const std::array<Vector3d, 3>& t, const double delta, const double eps) const
{
    // A part is dropped where one of the two distances, which change by at most the distance,
    // cannot be that of its level set.
    std::vector<Corners> parts;
    if (has_forbidden()) parts.push_back(kWhole);
    while (!parts.empty()) {
        const Corners s = parts.back();
        parts.pop_back();
        const Vector3d m = (s[0] + s[1] + s[2]) / 3, x = point_at(m, t);
        const double r = radius(s, t, x);
        const double f = std::abs(dist(x) - delta);
        if (f > r + eps) continue;
        const double d = std::abs(dist_to_forbidden(x) - m_w_l);
        if (d > r + eps) continue;
        if (f <= eps && d <= eps) return m;
        if (!(r < .1 * eps)) halve(s, 3, parts);
    }
    return std::nullopt;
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
    for (const Vector3d& x : in_doubles(v)) {
        const double f = dist(x), w = forbidden_term(x, f);
        of_i = of_i || (f >= lo && w < lo);
        of_w = of_w || (w >= lo && f < lo);
    }
    return of_i && of_w && std::all_of(v.begin(), v.end(), [&](const Vector3r& x) {
               return side(sq_dist(x), p) == Side::OnLevelSet;
           });
}

double InputComplex::upper_bound(const Vector3r& x) const
{
    // The tree gives a point of |I|, up to rounding, near x; bound_error() covers its rounding.
    const Vector3d p = to_double(x);
    const double u = dist(p) + bound_error(std::max(m_near->M, coord_max(&p, 1)));
    // W's part, the rounding of its sum and of g() added.
    const double g_err = m_w_tau ? 4e-15 * m_w_shift : 0;
    double w = u;
    for (const int k : {0, 1}) {
        if (!m_w[k]) continue;
        const double s = up(forbidden_level(k, m_w[k]->lower_bound(x), u));
        w = std::max(w, g(s + (1 + k) * 1e-15 * m_w_shift) + g_err);
    }
    return w;
}

double InputComplex::lower_bound(const Vector3r& x, const double u) const
{
    const std::vector<Vector3d> p{to_double(x)};
    const double err = bound_error(std::max(m_near->M, coord_max(p.data(), 1)));
    double lo = kInf;
    for (const int i : faces_within({x}, u, true))
        lo = std::min(lo, separation(p, m_near->s[i], err).first);
    const double g_err = m_w_tau ? 4e-15 * m_w_shift : 0; // as upper_bound()'s
    double w = lo;
    for (const int k : {0, 1}) {
        if (!m_w[k]) continue;
        const double s = dn(forbidden_level(k, m_w[k]->upper_bound(x), lo));
        w = std::max(w, g(s - (1 + k) * 1e-15 * m_w_shift) - g_err);
    }
    return w;
}

bool InputComplex::clear_of_forbidden(
    const Vector3r& x,
    const std::vector<Vector3d>& p,
    const double c) const
{
    double r = 0;
    for (const Vector3d& y : p) r = std::max(r, (y - p[0]).norm());
    return std::all_of(m_w.begin(), m_w.end(), [&](const auto& w) {
        return !w || w->lower_bound(x) - r > reach_of_forbidden(c);
    });
}

bool InputComplex::below(const std::vector<Vector3r>& pts, const double c) const
{
    const auto p = in_doubles(pts);
    const double err = bound_error(std::max(m_near->M, coord_max(p.data(), p.size())));
    return clear_of_forbidden(pts[0], p, c) &&
           m_near->one_near(p.data(), p.size(), c, err).has_value();
}

bool InputComplex::below_on_parts(const std::vector<Vector3r>& pts, const double c) const
{
    // The parts' vertices are midpoints taken in doubles. With u and M as at bound_error(): a
    // vertex of pts is off by at most 2 u M per coordinate, and a midpoint (a + b) / 2 by at most
    // as much as a and b plus u M: the sum is at most 2 M, and halving it is exact up to
    // underflow, which the last term of bound_error() covers. So after k <= 16 halvings a vertex,
    // at most M, is off by (2 + k) u M, the sum in dist_ub() by (14 + k) u M <= 30 u M per
    // coordinate, and the bound by (30 sqrt(3) + 28) u M, below the 128 u M of bound_error(). The
    // distance to q, one_near()'s other test, has fewer terms: q is such a mean itself.
    const auto p = in_doubles(pts);
    const double err = bound_error(std::max(m_near->M, coord_max(p.data(), p.size())));
    const int halvings = p.size() == 2 ? 6 : 16;
    return m_near->parts_near({{p[0], p[1], p.back()}}, p.size(), c, err, halvings);
}

Rational InputComplex::sq_dist(const Vector3r& p) const
{
    std::optional<Rational> f2;
    for (const int i : faces_within({p}, upper_bound(p), true)) {
        const auto q = face_sq_dist(m_faces[i], p);
        if (q && (!f2 || *q < *f2)) f2 = q;
    }
    if (!f2) log_and_throw_error("grow_exact: no face of I holds a point nearest to the point");
    Rational best = *f2;
    for (const int k : {0, 1}) { // W's part, in doubles
        if (!m_w[k] || !(m_w[k]->lower_bound(p) < m_w_shift)) continue;
        const double d = std::sqrt(m_w[k]->sq_dist(p).to_double());
        const double v = g(forbidden_level(k, d, std::sqrt(f2->to_double())));
        if (v > 0) best = std::max(best, Rational(v) * Rational(v));
    }
    return best;
}

// ============================================================================================
// The cut rules on an edge.
// ============================================================================================

namespace {

Cut edge_cut(const Vector3r& a, const Vector3r& b, const Rational& t)
{
    return {t, a + t * (b - a)};
}
/// The cut at a t that must be inside the edge.
Cut open_edge_cut(const Vector3r& a, const Vector3r& b, const Rational& t)
{
    if (!(t.get_sign() > 0 && t < Rational(1)))
        log_and_throw_error("grow_exact: a cut at an end of the edge");
    return edge_cut(a, b, t);
}
/// The t of the point x = a + t (b - a).
Rational fraction(const Vector3r& a, const Vector3r& b, const Vector3r& x)
{
    const Vector3r u = b - a;
    return (x - a).dot(u) / u.squaredNorm();
}

/// What search() looks for: a point with f >= c, one with f <= c, or the one with the least f, up to
/// eps, if that is <= c.
enum class Find { High, Low, Lowest };

/// With a forbidden set: the barycentric coordinates of such a point of the open edge or triangle v,
/// in doubles. The simplex is halved until the middle of a part is one, or none is on any part by
/// the bound of lipschitz(), or the parts are smaller than eps: a point missed is less than
/// lipschitz() eps past c.
std::optional<Vector3d> search(
    const InputComplex& I,
    const std::vector<Vector3r>& v,
    double c,
    const double eps,
    const Find what)
{
    std::optional<Vector3d> found;
    const double lip = I.lipschitz();
    const auto p = in_doubles(v);
    std::vector<Corners> parts{kWhole};
    for (size_t k = 0; k < parts.size(); ++k) { // breadth first: the large parts before the small
        const Corners t = parts[k];
        Vector3d m = Vector3d::Zero();
        for (size_t i = 0; i < v.size(); ++i) m += t[i] / double(v.size());
        const Vector3d x = point_at(m, p);
        const double r = radius(t, p, x);
        const double f = I.value(x);
        if (what == Find::Lowest && f <= c)
            found = m, c = f - eps;
        else if (what == Find::High ? f >= c : f <= c)
            return m;
        if ((what == Find::High ? f + lip * r < c : f - lip * r > c) || r < eps) continue;
        halve(t, v.size(), parts);
    }
    return found;
}

/// The deepest point of the edge (a, b), if it is more than tau inside and in the open edge.
std::optional<Cut>
deepest_inside(const InputComplex& I, const Vector3r& a, const Vector3r& b, const CutParams& p)
{
    const double c = (p.delta - p.tau).to_double(), eps = .1 * p.tau.to_double();
    const auto w = search(I, {a, b}, c, eps, Find::Lowest);
    if (!w || !((*w)[1] > 0 && (*w)[1] < 1)) return std::nullopt;
    return edge_cut(a, b, (*w)[1]);
}

/// The solution of M z = r; nothing if M is singular.
std::optional<VectorX<Rational>> solve(const MatrixXr& M, const VectorX<Rational>& r)
{
    const Eigen::Index n = r.size();
    MatrixXr A(n, n + 1);
    A.leftCols(n) = M;
    A.col(n) = r;
    for (Eigen::Index c = 0; c < n; ++c) {
        Eigen::Index p = c;
        while (p < n && A(p, c).get_sign() == 0) ++p;
        if (p == n) return std::nullopt;
        if (p != c) A.row(c).swap(A.row(p));
        for (Eigen::Index i = 0; i < n; ++i) {
            if (i == c || A(i, c).get_sign() == 0) continue;
            const Rational f = A(i, c) / A(c, c);
            A.row(i).tail(n + 1 - c) = A.row(i).tail(n + 1 - c) - f * A.row(c).tail(n + 1 - c);
        }
    }
    return VectorX<Rational>(A.col(n).cwiseQuotient(A.leftCols(n).diagonal()));
}

/// The nearest points of the hulls of a simplex A and of a face F with up to 3 vertices, if there is
/// one pair and it lies in A and F: their squared distance and the one on A.
std::optional<std::pair<Rational, Vector3r>> nearest_pair(
    const std::vector<Vector3r>& A,
    const InputComplex::Face& F)
{
    // The difference of a point of each is w + D z, z its barycentric coordinates in A and in F.
    const Eigen::Index na = Eigen::Index(A.size()) - 1, nf = F.n - 1;
    const Vector3r w = A[0] - F.o;
    Eigen::Matrix<Rational, 3, Eigen::Dynamic> D(3, na + nf);
    for (Eigen::Index i = 0; i < na; ++i) D.col(i) = A[i + 1] - A[0];
    for (Eigen::Index i = 0; i < nf; ++i) D.col(na + i) = -F.e[i];
    const auto z = solve(D.transpose().lazyProduct(D), -D.transpose().lazyProduct(w));
    if (!z || std::any_of(z->begin(), z->end(), [](const Rational& x) { return x.get_sign() < 0; }))
        return std::nullopt;
    if (z->head(na).sum() > Rational(1) || z->tail(nf).sum() > Rational(1)) return std::nullopt;
    const Vector3r d = w + D.lazyProduct(*z);
    return std::pair(d.squaredNorm(), Vector3r(A[0] + D.leftCols(na).lazyProduct(z->head(na))));
}

/// The least squared distance from the edge or triangle rho to the faces listed, and a point of rho
/// where it is taken. It is the least over all of I if the list holds every face at that distance
/// from rho, as faces_within() with nearest does.
std::optional<std::pair<Rational, Vector3r>>
min_sq_over(const InputComplex& I, const std::vector<int>& faces, const std::vector<Vector3r>& rho)
{
    // Over every face of rho and every face listed: one pair of them has its nearest points inside
    // both; if its hulls have more than one nearest pair, a pair of smaller faces is as near. A
    // tetrahedron is read at the vertices of rho alone: if rho meets it and has no vertex in one,
    // it crosses their boundary, which the triangles cover.
    std::optional<std::pair<Rational, Vector3r>> best;
    for (const auto& A : faces_of(rho)) {
        for (const int i : faces) {
            const InputComplex::Face& F = I.faces()[i];
            if (F.n == 4) {
                if (A.size() == 1 && face_sq_dist(F, A[0])) return std::pair(Rational(0), A[0]);
                continue;
            }
            const auto m = nearest_pair(A, F);
            if (m && (!best || m->first < best->first)) best = m;
        }
    }
    return best;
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

/// A face of I on the points z_0 o' + z_1 u + z_2 v, z_0 = 1, of an edge (K = 2) or a plane (K = 3):
/// the barycentric coordinates lam . z of the point of its hull nearest to z (none for a vertex),
/// and the squared distance z . q z to the hull.
template <int K>
struct FaceForm
{
    std::vector<Vector<Rational, K>> lam;
    Eigen::Matrix<Rational, K, K> q;
};
/// D: the columns o', u (, v).
template <int K>
FaceForm<K> face_form(const InputComplex::Face& F, Eigen::Matrix<Rational, 3, K> D)
{
    FaceForm<K> f;
    D.col(0) = D.col(0) - F.o;
    f.q = D.transpose().lazyProduct(D);
    if (F.n == 1) return f;
    Vector<Rational, K> last = Vector<Rational, K>::Unit(0);
    for (int i = 0; i + 1 < F.n; ++i) {
        const Vector<Rational, K> l = D.transpose().lazyProduct(F.dual[i]),
                                  g = D.transpose().lazyProduct(F.e[i]);
        f.lam.push_back(l);
        f.q = f.q - l.lazyProduct(g.transpose());
        last = last - l;
    }
    f.lam.push_back(last);
    return f;
}

/// The part lo <= t <= hi of the edge where the point of a face's hull nearest to a + t (b - a) lies
/// in the face, and the squared distance c[0] + c[1] t + c[2] t^2 to the hull.
struct EdgePiece
{
    Rational lo, hi;
    std::array<Rational, 3> c;
};

std::vector<EdgePiece> edge_pieces(
    const InputComplex& I,
    const std::vector<int>& faces,
    const Vector3r& a,
    const Vector3r& b)
{
    Eigen::Matrix<Rational, 3, 2> D;
    D << a, b - a;
    std::vector<EdgePiece> out;
    for (const int i : faces) {
        const FaceForm<2> f = face_form<2>(I.faces()[i], D);
        EdgePiece P{Rational(0), Rational(1), {{f.q(0, 0), Rational(2) * f.q(0, 1), f.q(1, 1)}}};
        for (const Vector2r& l : f.lam) { // l[0] + l[1] t >= 0
            const int s = l[1].get_sign();
            if (s > 0) P.lo = std::max(P.lo, -l[0] / l[1]);
            if (s < 0) P.hi = std::min(P.hi, -l[0] / l[1]);
            if (s == 0 && l[0].get_sign() < 0) P.hi = Rational(-1); // nowhere
        }
        if (P.lo <= P.hi) out.push_back(P);
    }
    return out;
}

/// The number a + b sqrt(D), D > 0 rational and no square, b not zero.
struct Surd
{
    Rational a, b, D, b2D; ///< b2D = b^2 D
    int compare(const Rational& r) const ///< the sign of it less r
    {
        const Rational c = a - r;
        const int sc = c.get_sign(), sb = b.get_sign();
        return sc == 0 || sc == sb ? sb : sc * (c * c - b2D).get_sign();
    }
};
bool operator<(const Surd& s, const Rational& r)
{
    return s.compare(r) < 0;
}
bool operator>(const Surd& s, const Rational& r)
{
    return s.compare(r) > 0;
}
/// c[0] + c[1] t + c[2] t^2
Rational eval(const std::array<Rational, 3>& c, const Rational& t)
{
    return c[0] + t * (c[1] + t * c[2]);
}
Surd eval(const std::array<Rational, 3>& c, const Surd& t)
{
    const Rational b = t.b * (c[1] + Rational(2) * c[2] * t.a);
    return {c[0] + c[1] * t.a + c[2] * (t.a * t.a + t.b2D), b, t.D, b * b * t.D};
}

/// f^2 >= c2 at t, a Rational or a Surd, by the pieces of the faces within c of the edge: the others
/// have f > c.
template <typename T>
bool f2_ge(const std::vector<EdgePiece>& P, const T& t, const Rational& c2)
{
    return std::none_of(P.begin(), P.end(), [&](const EdgePiece& p) {
        return !(t < p.lo || t > p.hi) && eval(p.c, t) < c2;
    });
}

/// sqrt(r), r >= 0, if it is rational.
std::optional<Rational> rational_sqrt(const Rational& r)
{
    if (!mpz_perfect_square_p(mpq_numref(r.value)) || !mpz_perfect_square_p(mpq_denref(r.value)))
        return std::nullopt;
    Rational s;
    mpz_sqrt(mpq_numref(s.value), mpq_numref(r.value));
    mpz_sqrt(mpq_denref(s.value), mpq_denref(r.value));
    return s;
}

/// The points of both pieces where the two are equal, if they are not the same.
void add_equal(
    const EdgePiece& p,
    const EdgePiece& q,
    std::vector<Rational>& rat,
    std::vector<Surd>& irr)
{
    const Rational lo = std::max(p.lo, q.lo), hi = std::min(p.hi, q.hi);
    if (lo > hi) return;
    const auto add = [&](const auto& t, auto& to) {
        if (!(t < lo || t > hi)) to.push_back(t);
    };
    const Rational c0 = p.c[0] - q.c[0], c1 = p.c[1] - q.c[1], c2 = p.c[2] - q.c[2];
    if (c2.get_sign() == 0) {
        if (c1.get_sign() != 0) add(-c0 / c1, rat);
        return;
    }
    const Rational D = c1 * c1 - Rational(4) * c0 * c2;
    if (D.get_sign() < 0) return;
    const Rational s = Rational(1) / (Rational(2) * c2), m = -c1 * s;
    if (const auto r = rational_sqrt(D)) {
        add(m + s * *r, rat), add(m - s * *r, rat);
    } else {
        const Rational s2D = s * s * D;
        add(Surd{m, s, D, s2D}, irr), add(Surd{m, -s, D, s2D}, irr);
    }
}

/// Rational bounds lo < sqrt(D) <= hi, D > 0.
std::pair<Rational, Rational> sqrt_bracket(const Rational& D)
{
    Rational lo(0), hi = D + Rational(1);
    for (int it = 0; it < 64; ++it) {
        const Rational m = (lo + hi) / Rational(2);
        (m * m < D ? lo : hi) = m;
    }
    return {lo, hi};
}

/// A rational t of the open edge with f(t)^2 >= c2 next to the irrational s with f(s)^2 >= c2, by
/// halving an interval that holds s: f^2 >= c2 at all points on one side of s and near it.
Rational rational_near(const std::vector<EdgePiece>& P, const Surd& s, const Rational& c2)
{
    const auto [sl, sh] = sqrt_bracket(s.D);
    const Rational x = s.a + s.b * sl, y = s.a + s.b * sh;
    Rational l = std::min(x, y), r = std::max(x, y);
    for (int it = 0; it < max_halvings; ++it) {
        for (const Rational& t : {l, r})
            if (t.get_sign() > 0 && t < Rational(1) && f2_ge(P, t, c2)) return t;
        const Rational m = (l + r) / Rational(2);
        (s > m ? l : r) = m;
    }
    log_and_throw_error("grow_exact: no rational point with f >= bound found on an edge");
}

/// The 4 parts of a triangle at the midpoints of its edges.
std::vector<std::vector<Vector3r>> halves(const std::vector<Vector3r>& p)
{
    const auto mid = [&](const size_t i, const size_t j) -> Vector3r {
        return (p[i] + p[j]) * Rational(0.5);
    };
    const Vector3r ab = mid(0, 1), bc = mid(1, 2), ca = mid(2, 0);
    return {{p[0], ab, ca}, {p[1], bc, ab}, {p[2], ca, bc}, {ab, bc, ca}};
}

/// Whether exact(part) is true for one of the parts of a triangle, halved `depth` times, on which
/// InputComplex::below() does not show f < c.
template <typename Exact>
bool on_parts_left(
    const InputComplex& I,
    const std::vector<Vector3r>& pts,
    const double c,
    const int depth,
    const Exact& exact)
{
    if (I.below(pts, c)) return false;
    if (depth == 0) return exact(pts);
    const auto parts = halves(pts);
    return std::any_of(parts.begin(), parts.end(), [&](const std::vector<Vector3r>& S) {
        return on_parts_left(I, S, c, depth - 1, exact);
    });
}

/// The root cut between the fractions lo, where f < delta, and hi, where f > delta, by halving. At a
/// midpoint the bounds of f in doubles are read first, f^2 if they do not decide.
Cut root_between(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    Rational lo,
    Rational hi,
    const CutParams& p)
{
    const auto d = bracket(p.delta), d0 = bracket(p.delta - p.tau_p),
               d1 = bracket(p.delta + p.tau_p);
    for (int it = 0; it < max_halvings; ++it) {
        const Cut x = edge_cut(a, b, (lo + hi) / Rational(2));
        const double fu = I.upper_bound(x.point);
        // fu < delta - tau_p decides alone
        const double fl = fu < std::min(d0.second, d.first) ? -kInf : I.lower_bound(x.point, fu);
        if (fl >= d0.second && fu <= d1.first) return x;
        bool less = fu < d.first;
        if (!less && !(fl > d.second)) {
            const Rational f2 = I.sq_dist(x.point);
            if (f_ge(f2, p.delta - p.tau_p) && f_le(f2, p.delta + p.tau_p)) return x;
            less = f_lt(f2, p.delta);
        }
        (less ? lo : hi) = x.t;
    }
    log_and_throw_error("grow_exact: no point with |f - delta| <= tau_p found on an edge");
}

} // namespace

std::optional<Rational>
InputComplex::forbidden_reaches(const Vector3r& a, const Vector3r& b, const Rational& bound) const
{
    const double c = bound.to_double(), r = reach_of_forbidden(c);
    if (!has_forbidden() || !(r > 0)) return std::nullopt;
    if (m_w[1] && min_sq_within(*m_w[1], {a, b}, r)) {
        const auto w = search(*this, {a, b}, c, 1e-3 * m_w_l, Find::High);
        if (w) return Rational((*w)[1]);
    }
    if (!m_w[0]) return std::nullopt;
    const auto m = min_sq_within(*m_w[0], {a, b}, r); // the point of the edge nearest to W
    if (!m) return std::nullopt;
    return fraction(a, b, m->second);
}

std::optional<Rational>
edge_reaches(const InputComplex& I, const Vector3r& a, const Vector3r& b, const Rational& bound)
{
    if (bound.get_sign() <= 0) return Rational(0);
    if (const auto t = I.forbidden_reaches(a, b, bound)) return t;
    const auto c = bracket(bound);
    if (I.below_on_parts({a, b}, c.first)) return std::nullopt;
    // The faces within the bound of the edge decide: at a point, f >= bound holds if it holds for
    // them.
    const Rational c2 = bound * bound;
    const auto P = edge_pieces(I, I.faces_within({a, b}, c.second), a, b);
    // The points where f can be the largest: the ends of the edge and of the pieces, and the points
    // where two pieces are equal.
    std::vector<Rational> rat{Rational(0), Rational(1)};
    std::vector<Surd> irr;
    for (const EdgePiece& p : P) rat.push_back(p.lo), rat.push_back(p.hi);
    for (size_t i = 0; i < P.size(); ++i)
        for (size_t j = i + 1; j < P.size(); ++j) add_equal(P[i], P[j], rat, irr);
    for (const Rational& t : rat)
        if (f2_ge(P, t, c2)) return t;
    for (const Surd& s : irr)
        if (f2_ge(P, s, c2)) return rational_near(P, s, c2);
    return std::nullopt;
}

bool rise_ruled_out(
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p)
{
    // f <= (f(a) + f(b) + |b - a|) / 2 on the edge; in doubles, each rounded outward.
    const double s = up(up(sqrt_ub(f2a) + sqrt_ub(f2b)) + sqrt_ub((b - a).squaredNorm()));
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
    if (c.get_sign() < 0) return true;
    const Rational c2 = c * c;
    if (f2a <= c2 || f2b <= c2) return false;
    // f^2 - |x|^2 is the least over the points y of |I| of |x - y|^2 - |x|^2, affine in x, so it is
    // concave, and with L = |b - a|
    //   f^2 >= (1 - t) f(a)^2 + t f(b)^2 - t (1 - t) L^2 at a + t (b - a),
    // least at t = d / (2 L^2), or at an end if that t is not in (0, 1).
    const Rational L2 = (b - a).squaredNorm(), d = L2 + f2a - f2b;
    if (d.get_sign() <= 0 || d >= Rational(2) * L2) return true;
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
    const Side sa = side(f2a, p), sb = side(f2b, p);
    const bool from_b = sb == Side::Inside; // the inside end
    if ((from_b ? sb : sa) != Side::Inside || (from_b ? sa : sb) != Side::Beyond)
        return std::nullopt;
    const Rational in(from_b ? 1 : 0), out(from_b ? 0 : 1);
    Cut x = root_between(I, a, b, in, out, p);
    if (!nearest) return x;
    for (int it = 0; it < max_halvings; ++it) {
        const auto t = edge_reaches(I, from_b ? b : a, x.point, p.delta + p.tau);
        if (!t) return x;
        x = root_between(I, a, b, in, in + (x.t - in) * *t, p);
    }
    log_and_throw_error("grow_exact: no nearest root found on an edge");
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
    // Where the search starts, and f^2 there; 0 on W's level set, whose tolerance is not that of f.
    Rational f2(0);
    auto from = root_on_edge(*I.m_w[1], a, b, f2, I.m_w[1]->sq_dist(b), w, true);
    if (from) {
        if (side(I.sq_dist(from->point), p) == Side::Beyond) return std::nullopt;
    } else {
        from = deepest_inside(I, a, b, p);
        if (!from) return std::nullopt;
        f2 = I.sq_dist(from->point);
    }
    const auto r = root_on_edge(I, from->point, b, f2, f2b, p, true);
    if (!r) return std::nullopt;
    return edge_cut(a, b, from->t + (Rational(1) - from->t) * r->t);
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
    const auto t = edge_reaches(I, a, b, p.delta + p.max_tol);
    if (!t) return std::nullopt;
    return open_edge_cut(a, b, *t);
}

std::optional<Cut> forbidden_dip_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const CutParams& p)
{
    const double hi = (p.delta + p.tau).to_double();
    if (!(I.forbidden_term(to_double(a)) > hi || I.forbidden_term(to_double(b)) > hi))
        return std::nullopt;
    return deepest_inside(I, a, b, p);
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
        const Find what = between ? Find::Lowest : Find::Low;
        const auto w = search(I, {a, b}, c.to_double(), .1 * p.tau.to_double(), what);
        if (!w) return std::nullopt;
        return edge_cut(a, b, (*w)[1]);
    }
    if (dip_ruled_out(a, b, f2a, f2b, p)) return std::nullopt;
    const auto m = min_sq_over(I, I.faces_within({a, b}, bracket(c).second, true), {a, b});
    if (!m || !f_le(m->first, c)) return std::nullopt;
    return open_edge_cut(a, b, fraction(a, b, m->second));
}

std::pair<Rational, Vector3r> simplex_min_sq(
    const InputComplex& I,
    const std::vector<Vector3r>& rho)
{
    const auto m = min_sq_within(I, rho, kInf);
    if (!m) log_and_throw_error("grow_exact: no point of a simplex nearest to I found");
    return *m;
}

// ============================================================================================
// Polynomials with rational coefficients and their real roots.
// ============================================================================================

namespace {

/// An interval that holds a number: its ends in doubles, each rounded outward.
struct Interval
{
    double lo = 0, hi = 0;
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

/// P[i] is the coefficient of x^i, the last one not zero; the zero polynomial is empty. A PolyI
/// holds a Poly coefficient by coefficient; which of them are zero is not known.
using Poly = std::vector<Rational>;
using PolyI = std::vector<Interval>;
PolyI intervals(const Poly& p)
{
    PolyI r;
    for (const Rational& c : p) r.push_back(interval(c));
    return r;
}
void trim(Poly& p)
{
    while (!p.empty() && p.back().get_sign() == 0) p.pop_back();
}
void trim(PolyI&) {}

template <typename T>
std::vector<T> operator+(std::vector<T> a, const std::vector<T>& b)
{
    if (a.size() < b.size()) a.resize(b.size());
    for (size_t i = 0; i < b.size(); ++i) a[i] = a[i] + b[i];
    trim(a);
    return a;
}
template <typename T>
std::vector<T> operator*(const std::vector<T>& a, const std::vector<T>& b)
{
    if (a.empty() || b.empty()) return {};
    std::vector<T> r(a.size() + b.size() - 1);
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b.size(); ++j) r[i + j] = r[i + j] + a[i] * b[j];
    trim(r);
    return r;
}
Poly operator-(const Poly& a, const Poly& b)
{
    return a + Poly{Rational(-1)} * b;
}
template <typename T>
T eval(const std::vector<T>& p, const T& x)
{
    T r = p.empty() ? T() : p.back();
    for (size_t i = p.size(); i > 1; --i) r = r * x + p[i - 2];
    return r;
}
Poly derivative(const Poly& p)
{
    Poly r;
    for (size_t i = 1; i < p.size(); ++i) r.push_back(p[i] * Rational(double(i)));
    return r;
}
/// a = q b + r, b not zero.
std::pair<Poly, Poly> divide(Poly a, const Poly& b)
{
    Poly q(a.size() < b.size() ? 0 : a.size() - b.size() + 1);
    while (a.size() >= b.size()) {
        const size_t s = a.size() - b.size();
        q[s] = a.back() / b.back();
        for (size_t i = 0; i < b.size(); ++i) a[i + s] = a[i + s] - q[s] * b[i];
        trim(a);
    }
    return {q, a};
}
/// The monic greatest common divisor of a and b, not both zero.
Poly gcd(Poly a, Poly b)
{
    while (!b.empty()) {
        const Poly r = divide(a, b).second;
        a = b;
        b = r;
    }
    return a * Poly{Rational(1) / a.back()};
}
/// p without its repeated roots.
Poly squarefree(const Poly& p)
{
    if (p.size() <= 1) return p;
    return divide(p, gcd(p, derivative(p))).first;
}

/// The Sturm sequence of a polynomial that is not constant.
std::vector<Poly> sturm(const Poly& p)
{
    std::vector<Poly> s{p, derivative(p)};
    while (true) {
        const Poly r = divide(s[s.size() - 2], s.back()).second;
        if (r.empty()) return s;
        s.push_back(Poly() - r);
    }
}
int sign_changes(const std::vector<Poly>& s, const Rational& x)
{
    int n = 0, last = 0;
    for (const Poly& p : s) {
        const int v = eval(p, x).get_sign();
        if (v == 0) continue;
        if (last != 0 && v != last) ++n;
        last = v;
    }
    return n;
}
/// The number of distinct real roots in (l, r].
int count_roots(const std::vector<Poly>& s, const Rational& l, const Rational& r)
{
    return sign_changes(s, l) - sign_changes(s, r);
}

/// A real root of a squarefree polynomial S: the only one in the open interval (lo, hi), S(lo) and
/// S(hi) not zero, or lo = hi.
struct RealRoot
{
    Poly S;
    Rational lo, hi;
    bool exact() const { return lo == hi; }
    void halve()
    {
        if (exact()) return;
        const Rational m = (lo + hi) / Rational(2);
        const int s = eval(S, m).get_sign();
        if (s == 0)
            lo = hi = m;
        else
            (s == eval(S, lo).get_sign() ? lo : hi) = m;
    }
};

std::vector<RealRoot> real_roots(const Poly& S)
{
    std::vector<RealRoot> out;
    if (S.size() <= 1) return out;
    const auto st = sturm(S);
    // Cauchy's bound: every root is smaller than B in magnitude, so S(-B), S(B) != 0.
    Rational B(0);
    for (size_t i = 0; i + 1 < S.size(); ++i) B = std::max(B, abs(S[i] / S.back()));
    B = B + Rational(1);
    std::vector<std::pair<Rational, Rational>> work{{-B, B}};
    while (!work.empty()) {
        const auto [l, r] = work.back();
        work.pop_back();
        const int n = count_roots(st, l, r);
        if (n == 1) out.push_back({S, l, r});
        if (n <= 1) continue;
        Rational m = (l + r) / Rational(2);
        while (eval(S, m).get_sign() == 0) m = (l + m) / Rational(2);
        work.push_back({m, r});
        work.push_back({l, m});
    }
    return out;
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

/// sign_at() in doubles with bounded rounding, for a polynomial P held by p and a root x that is not
/// exact: the same halvings, each made only if it is sure what the exact tests answer, so x is left
/// with the interval that sign_at() leaves it with. Nothing, and x as before, if one is not sure.
std::optional<int> sure_sign_at(const PolyI& p, RealRoot& x)
{
    if (p.empty()) return std::nullopt;
    const PolyI S = intervals(x.S);
    const Rational w = x.hi - x.lo;
    const Interval l = interval(x.lo), wd = interval(w);
    const int s_lo = eval(S, l).sign();
    if (s_lo == 0) return std::nullopt;
    // The part [l + t w, l + (t + h) w], h = 2^-k: t and h are exact in doubles.
    double t = 0, h = 1;
    for (int k = 0; k < 50; ++k) {
        const auto s = sure_sign_on(p, l + Interval{t, t} * wd, Interval{h, h} * wd);
        if (!s) return std::nullopt;
        if (*s != 0) {
            if (k > 0) x.lo = x.lo + Rational(t) * w, x.hi = x.lo + Rational(h) * w;
            return s;
        }
        h /= 2;
        const int sm = eval(S, l + Interval{t + h, t + h} * wd).sign();
        if (sm == 0) return std::nullopt;
        if (sm == s_lo) t += h;
    }
    return std::nullopt;
}

/// The sign of P at the root x: zero exactly if x is a root of gcd(P, S), else that of P on an
/// interval that holds x and no root of P, by halving that of x.
int sign_at(const Poly& P, RealRoot& x)
{
    if (P.empty()) return 0;
    if (x.exact()) return eval(P, x.lo).get_sign();
    if (const auto s = sure_sign_at(intervals(P), x)) return *s;
    if (P.size() == 1) return P[0].get_sign();
    const Poly g = gcd(P, x.S);
    if (eval(g, x.lo).get_sign() != eval(g, x.hi).get_sign()) return 0;
    const auto st = sturm(squarefree(P));
    for (int it = 0; it < max_halvings; ++it) {
        const int s = eval(P, x.lo).get_sign();
        if (x.exact()) return s;
        if (s != 0 && eval(P, x.hi).get_sign() != 0 && count_roots(st, x.lo, x.hi) == 0) return s;
        x.halve();
    }
    log_and_throw_error("grow_exact: sign at a real root not decided");
}

} // namespace

// ============================================================================================
// The cut rules on a triangle, d = 3.
// ============================================================================================

namespace {

using Matrix3r = Eigen::Matrix<Rational, 3, 3>;

/// z . q z on the plane, z = (1, X + k Y, Y), as a polynomial in Y whose coefficients are
/// polynomials in X.
std::array<Poly, 3> in_XY(const Matrix3r& q, const Rational& k)
{
    const Rational x = q(0, 1) + q(1, 0), y = q(0, 2) + q(2, 0), xy = q(1, 2) + q(2, 1);
    std::array<Poly, 3> p{
        {{q(0, 0), x, q(1, 1)},
         {x * k + y, Rational(2) * k * q(1, 1) + xy},
         {(q(1, 1) * k + xy) * k + q(2, 2)}}};
    for (Poly& c : p) trim(c);
    return p;
}

/// The least value of z . q z on the plane, a squared distance less a constant; nothing if it is
/// constant.
std::optional<Rational> plane_min(const Matrix3r& q)
{
    if (const auto z = solve(q.bottomRightCorner<2, 2>(), -q.col(0).tail<2>()))
        return q(0, 0) + q.col(0).tail<2>().dot(*z);
    for (const int i : {1, 2}) // it changes in one direction alone
        if (q(i, i).get_sign() != 0) return q(0, 0) - q(0, i) * q(0, i) / q(i, i);
    return std::nullopt;
}

/// A common point of two curves of the plane: X = x - k y a real root, Y = y = N(X) / M(X), M(X) not
/// zero.
struct CommonPoint
{
    RealRoot X;
    Poly N, M;
    Rational k;
    /// The sign of z . q z at the point.
    int sign(const Matrix3r& q)
    {
        const auto p = in_XY(q, k);
        if (!X.exact()) {
            const PolyI n = intervals(N), m = intervals(M);
            const PolyI g =
                intervals(p[0]) * (m * m) + intervals(p[1]) * (n * m) + intervals(p[2]) * (n * n);
            if (const auto s = sure_sign_at(g, X)) return *s;
        }
        return sign_at(p[0] * (M * M) + p[1] * (N * M) + p[2] * (N * N), X);
    }
    /// The sign of l . z at the point.
    int sign(const Vector3r& l)
    {
        Matrix3r q = Matrix3r::Zero();
        q.row(0) = l.transpose();
        return sign(q);
    }
};

/// The common points of the curves p1 = 0 and p2 = 0, by in_XY() with this k and of degree 2 in Y;
/// none if there are infinitely many. Nothing if two of them have the same X.
std::optional<std::vector<CommonPoint>>
common_points(const std::array<Poly, 3>& p1, const std::array<Poly, 3>& p2, const Rational& k)
{
    // Without Y^2: p2[2] p1 - p1[2] p2 = L1 Y + L0. The resultant in Y: L0^2 - L1 L2.
    const Poly L0 = p2[2] * p1[0] - p1[2] * p2[0];
    const Poly L1 = p2[2] * p1[1] - p1[2] * p2[1];
    const Poly L2 = p2[1] * p1[0] - p1[1] * p2[0];
    std::vector<CommonPoint> out;
    for (RealRoot& X : real_roots(squarefree(L0 * L0 - L1 * L2))) {
        if (sign_at(L1, X) != 0) {
            out.push_back({X, Poly() - L0, L1, k});
            continue;
        }
        // p1 and p2 are proportional at X: both roots Y are common, so they must be one.
        if (sign_at(p1[1] * p1[1] - Poly{Rational(4)} * p1[0] * p1[2], X) != 0) return std::nullopt;
        out.push_back({X, Poly() - p1[1], Poly{Rational(2)} * p1[2], k});
    }
    return out;
}

/// The exact test of triangle_reaches() on the parts of its triangle T.
class TriangleTest
{
public:
    TriangleTest(
        const InputComplex& I,
        const InputComplex::Face& T,
        const Rational& bound,
        const Rational& tau_p)
        : m_I(I)
        , m_T(T)
        , m_bound(bound)
        , m_tau_p(tau_p)
    {}
    /// The point of triangle_reaches() if f reaches the bound on the part S.
    std::optional<Vector3r> on_part(const std::vector<Vector3r>& S);

private:
    /// A face of I on the plane of T, z = (1, x, y) the point o + x e[0] + y e[1]; q less bound^2.
    struct PlaneFace : FaceForm<3>
    {
        bool curve; ///< q = 0 is a curve: q is not constant and < 0 somewhere
    };
    const PlaneFace& on_plane(int f);
    /// The common points of the curves of two faces.
    std::vector<CommonPoint>& common(int f, int g);
    /// Whether P is in the part, lam . z >= 0 for each lam of `part`, and f >= bound there.
    bool
    reached(CommonPoint& P, const std::array<Vector3r, 3>& part, const std::vector<int>& faces);
    /// A rational point of the open triangle next to P with f >= bound - tau_p.
    Vector3r point_near(CommonPoint P) const;

    const InputComplex& m_I;
    const InputComplex::Face& m_T;
    const Rational m_bound, m_tau_p;
    std::map<int, PlaneFace> m_planes;
    std::map<std::pair<int, int>, std::vector<CommonPoint>> m_common;
};

const TriangleTest::PlaneFace& TriangleTest::on_plane(const int f)
{
    const auto [it, made] = m_planes.try_emplace(f);
    PlaneFace& F = it->second;
    if (!made) return F;
    Matrix3r D;
    D << m_T.o, m_T.e[0], m_T.e[1];
    F = {face_form<3>(m_I.faces()[f], D), false};
    F.q(0, 0) = F.q(0, 0) - m_bound * m_bound;
    const auto least = plane_min(F.q);
    F.curve = least && least->get_sign() < 0;
    return F;
}

std::vector<CommonPoint>& TriangleTest::common(const int f, const int g)
{
    const auto [it, made] = m_common.try_emplace({f, g});
    if (!made) return it->second;
    // Of all k at most 2 give each curve a lower degree in Y, and at most 6 two of the at most 4
    // common points the same X.
    for (int i = 0; i < 64; ++i) {
        const Rational k(double(i % 2 ? (i + 1) / 2 : -(i / 2))); // 0, 1, -1, 2, ...
        const auto p1 = in_XY(on_plane(f).q, k), p2 = in_XY(on_plane(g).q, k);
        if (p1[2].empty() || p2[2].empty()) continue;
        if (auto pts = common_points(p1, p2, k)) return it->second = std::move(*pts);
    }
    log_and_throw_error("grow_exact: no coordinates separate the common points of two curves");
}

bool TriangleTest::reached(
    CommonPoint& P,
    const std::array<Vector3r, 3>& part,
    const std::vector<int>& faces)
{
    const auto inside = [&](const Vector3r& l) { return P.sign(l) >= 0; };
    return std::all_of(part.begin(), part.end(), inside) &&
           std::all_of(faces.begin(), faces.end(), [&](const int f) {
               const PlaneFace& F = on_plane(f);
               return !std::all_of(F.lam.begin(), F.lam.end(), inside) || P.sign(F.q) >= 0;
           });
}

Vector3r TriangleTest::point_near(CommonPoint P) const
{
    for (int it = 0; it < max_halvings; ++it) {
        const Rational X = (P.X.lo + P.X.hi) / Rational(2), M = eval(P.M, X);
        if (M.get_sign() != 0) {
            const Rational y = eval(P.N, X) / M, x = X + P.k * y;
            if (x.get_sign() > 0 && y.get_sign() > 0 && x + y < Rational(1)) {
                const Vector3r pt = m_T.o + x * m_T.e[0] + y * m_T.e[1];
                if (f_ge(m_I.sq_dist(pt), m_bound - m_tau_p)) return pt;
            }
        }
        if (P.X.exact()) break;
        P.X.halve();
    }
    log_and_throw_error(
        "grow_exact: no rational point with f >= bound - tau_p found on a triangle");
}

std::optional<Vector3r> TriangleTest::on_part(const std::vector<Vector3r>& S)
{
    std::array<Vector3r, 3> z, part; // the corners of S, and the lines through two of them
    for (int i = 0; i < 3; ++i) {
        const Vector3r d = S[i] - m_T.o;
        z[i] = Vector3r(Rational(1), m_T.dual[0].dot(d), m_T.dual[1].dot(d));
    }
    for (int i = 0; i < 3; ++i) {
        part[i] = z[(i + 1) % 3].cross(z[(i + 2) % 3]);
        if (part[i].dot(z[i]).get_sign() < 0) part[i] = -part[i];
    }
    const auto faces = m_I.faces_within(S, bracket(m_bound).second);
    // The curves that meet the part: q is convex, so where it is < 0 at the corners, its curve does
    // not.
    std::vector<int> curves;
    for (const int f : faces) {
        const PlaneFace& F = on_plane(f);
        if (F.curve && std::any_of(z.begin(), z.end(), [&](const Vector3r& c) {
                return c.dot(F.q.lazyProduct(c)).get_sign() >= 0;
            }))
            curves.push_back(f);
    }
    for (size_t i = 0; i < curves.size(); ++i)
        for (size_t j = i + 1; j < curves.size(); ++j)
            for (CommonPoint& P : common(curves[i], curves[j]))
                if (reached(P, part, faces)) return point_near(P);
    return std::nullopt;
}

/// The point of the triangle (a, b, c) with the barycentric coordinates w.
Vector3r triangle_point(const Vector3r& a, const Vector3r& b, const Vector3r& c, const Vector3d& w)
{
    return a + Rational(w[1]) * (b - a) + Rational(w[2]) * (c - a);
}
/// L^2 / 3, L the longest edge. On the triangle, x = sum w_i v_i, w_i >= 0 with sum 1, has
/// sum w_i |x - v_i|^2 = sum_{i<j} w_i w_j |v_i - v_j|^2 <= L^2 / 3.
Rational spread(const Vector3r& a, const Vector3r& b, const Vector3r& c)
{
    return std::max({(b - a).squaredNorm(), (c - b).squaredNorm(), (a - c).squaredNorm()}) /
           Rational(3);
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
    const std::vector<Vector3r> pts{a, b, c};
    const double lo = bracket(bound).first;
    if (I.below_on_parts(pts, lo)) return std::nullopt;
    const auto T = make_face(pts);
    if (!T) return std::nullopt; // a flat triangle: its edges cover it
    TriangleTest test(I, *T, bound, tau_p);
    std::optional<Vector3r> x;
    on_parts_left(I, pts, lo, 5, [&](const std::vector<Vector3r>& S) {
        x = test.on_part(S);
        return x.has_value();
    });
    return x;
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
    // f(x) <= sum w_i (f(v_i) + |x - v_i|), and (sum w_i |x - v_i|)^2 <= spread(). Without W
    // triangle_reaches() says no faster.
    if (I.has_forbidden() && I.lipschitz() == 1 &&
        up(sqrt_ub(top) + sqrt_ub(spread(a, b, c))) < bracket(bound).first)
        return std::nullopt;
    // W's part can be that large only at a distance >= 0 from W: where max_tol < l.
    if (I.has_forbidden() && I.reach_of_forbidden(bound.to_double()) > 0) {
        const double eps = .1 * p.tau.to_double();
        if (const auto w = search(I, {a, b, c}, bound.to_double(), eps, Find::High))
            return triangle_point(a, b, c, *w);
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
    const std::vector<Vector3r> T{a, b, c};
    const bool between = I.between_sets(T, p);
    const Rational bound = p.delta - (between ? I.between_tol(p) : p.max_tol);
    if (bound.get_sign() < 0) return std::nullopt;
    if (I.has_forbidden()) {
        const Find what = between ? Find::Lowest : Find::Low;
        const auto w = search(I, T, bound.to_double(), .1 * p.tau.to_double(), what);
        if (!w) return std::nullopt;
        return triangle_point(a, b, c, *w);
    }
    // f^2 - |x|^2 is concave (dip_ruled_out()), so f(x)^2 >= sum w_i (f(v_i)^2 - |x - v_i|^2).
    if (low - spread(a, b, c) > bound * bound) return std::nullopt;
    const auto m = min_sq_over(I, I.faces_within(T, bracket(bound).second, true), T);
    if (!m || !f_le(m->first, bound)) return std::nullopt;
    // The rule applies to no edge, so the least f is taken in the open triangle.
    if (const auto F = make_face(T)) {
        const Vector3r d = m->second - a;
        const Rational x = F->dual[0].dot(d), y = F->dual[1].dot(d);
        if (x.get_sign() > 0 && y.get_sign() > 0 && x + y < Rational(1)) return m->second;
    }
    log_and_throw_error("grow_exact: a dip cut on an edge of the triangle");
}

// ============================================================================================
// The size of a d-simplex.
// ============================================================================================

namespace {

/// An element of Q(sqrt q_0, ..., sqrt q_{k-1}): x[mask] is the coefficient of the product of
/// sqrt q_i over the bits i of mask.
using FieldElt = std::vector<Rational>;

FieldElt fmul(const FieldElt& x, const FieldElt& y, const std::vector<Rational>& q)
{
    FieldElt r(x.size());
    for (size_t m1 = 0; m1 < x.size(); ++m1) {
        if (x[m1].get_sign() == 0) continue;
        for (size_t m2 = 0; m2 < y.size(); ++m2) {
            if (y[m2].get_sign() == 0) continue;
            Rational t = x[m1] * y[m2];
            for (size_t i = 0; i < q.size(); ++i)
                if ((m1 & m2) & (size_t(1) << i)) t = t * q[i];
            r[m1 ^ m2] = r[m1 ^ m2] + t;
        }
    }
    return r;
}

/// The sign of x in Q(sqrt q_0, ..., sqrt q_{k-1}), the last root removed first.
int fsign(const FieldElt& x, std::vector<Rational> q)
{
    if (q.empty()) return x[0].get_sign();
    const Rational last = q.back();
    q.pop_back();
    const size_t half = x.size() / 2;
    const FieldElt beta(x.begin(), x.begin() + half), gamma(x.begin() + half, x.end());
    const int sb = fsign(beta, q), sg = fsign(gamma, q);
    if (sg == 0 || last.get_sign() == 0) return sb;
    if (sb == 0) return sg;
    if (sb == sg) return sb;
    const FieldElt b2 = fmul(beta, beta, q), g2 = fmul(gamma, gamma, q);
    FieldElt t(half);
    for (size_t i = 0; i < half; ++i) t[i] = b2[i] - g2[i] * last;
    return sb * fsign(t, q);
}

} // namespace

int sign_sum_sqrt(
    const Rational& r0,
    const std::vector<Rational>& r,
    const std::vector<Rational>& q)
{
    FieldElt x(size_t(1) << q.size());
    x[0] = r0;
    for (size_t i = 0; i < q.size(); ++i) x[size_t(1) << i] = r[i];
    return fsign(x, q);
}

Rational volume(const std::array<Vector2r, 3>& t)
{
    const Vector2r u = t[1] - t[0], v = t[2] - t[0];
    return abs(u[0] * v[1] - u[1] * v[0]) / Rational(2);
}

Rational volume(const std::array<Vector3r, 4>& t)
{
    const Vector3r u = t[1] - t[0], v = t[2] - t[0], w = t[3] - t[0];
    return abs(u.dot(v.cross(w))) / Rational(6);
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
    const double M = coord_max(p.data(), N), l = l_.to_double();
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
    const std::array<Vector3r, 3> p{{lift(t[0]), lift(t[1]), lift(t[2])}};
    if (const int s =
            size_sign_certain<3>({{to_double(p[0]), to_double(p[1]), to_double(p[2])}}, l))
        return s;
    // 2 d |sigma| - l (sum of the edge lengths), d = 2
    std::vector<Rational> q;
    for (int i = 0; i < 3; ++i) q.push_back((p[(i + 1) % 3] - p[i]).squaredNorm());
    return sign_sum_sqrt(Rational(4) * volume(t), {-l, -l, -l}, q);
}

int size_sign(const std::array<Vector3r, 4>& t, const Rational& l)
{
    if (const int s = size_sign_certain<4>(
            {{to_double(t[0]), to_double(t[1]), to_double(t[2]), to_double(t[3])}},
            l))
        return s;
    // 2 d |sigma| - l (sum of the facet areas), d = 3; area^2 = |cross|^2 / 4
    std::vector<Rational> q;
    for (int i = 0; i < 4; ++i) {
        const Vector3r u = t[(i + 2) % 4] - t[(i + 1) % 4], v = t[(i + 3) % 4] - t[(i + 1) % 4];
        q.push_back(u.cross(v).squaredNorm() / Rational(4));
    }
    return sign_sum_sqrt(Rational(6) * volume(t), {-l, -l, -l, -l}, q);
}

// ============================================================================================
// The topology of a set of simplices.
// ============================================================================================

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
