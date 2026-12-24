#include "TOpsGrowExact.hpp"

#include <gmp.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace wmtk::components::topological_offset::grow_exact {

// ============================================================================================
// f^2 at a point, the side of a vertex, the queue order.
// ============================================================================================

namespace {

int sgn(const Rational& r)
{
    const int s = r.get_sign();
    return s > 0 ? 1 : (s < 0 ? -1 : 0);
}

Rational R(long n, long d = 1)
{
    return Rational(double(n)) / Rational(double(d));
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

/// A lower bound of the squared distance between two boxes.
double box_lb2(
    const std::array<double, 3>& alo,
    const std::array<double, 3>& ahi,
    const std::array<double, 3>& blo,
    const std::array<double, 3>& bhi)
{
    double s = 0;
    for (int i = 0; i < 3; ++i) {
        double g = 0;
        if (blo[i] > ahi[i]) g = std::max(0., dn(blo[i] - ahi[i]));
        if (alo[i] > bhi[i]) g = std::max(0., dn(alo[i] - bhi[i]));
        s = dn(s + dn(g * g));
    }
    return std::max(0., s);
}

/// An upper bound of the squared distance between two points of two boxes.
double box_ub2(
    const std::array<double, 3>& alo,
    const std::array<double, 3>& ahi,
    const std::array<double, 3>& blo,
    const std::array<double, 3>& bhi)
{
    double s = 0;
    for (int i = 0; i < 3; ++i) {
        const double g = std::max(up(ahi[i] - blo[i]), up(bhi[i] - alo[i]));
        s = up(s + up(g * g));
    }
    return s;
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

/// f^2 at p by the identity of the file comment, over the faces listed (which must hold every
/// face that can be nearest at p).
Rational f2_over(const InputComplex& I, const std::vector<int>& faces, const Vector3r& p)
{
    bool any = false;
    Rational best;
    for (const int i : faces) {
        auto [q, active] = face_q(I.faces()[i], p);
        if (!active) continue;
        if (!any || q < best) {
            best = q;
            any = true;
        }
    }
    if (!any) throw std::logic_error("grow_exact: no face of I_0 is active at the point");
    return best;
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
    m_Vlo.resize(m_V.size());
    m_Vhi.resize(m_V.size());
    for (size_t i = 0; i < m_V.size(); ++i) {
        for (int k = 0; k < 3; ++k) {
            const double d = m_V[i][k].to_double();
            m_Vlo[i][k] = dn(d);
            m_Vhi[i][k] = up(d);
        }
    }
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
        for (int k = 0; k < 3; ++k) {
            F.box_lo[k] = kInf;
            F.box_hi[k] = -kInf;
            for (int i = 0; i < F.n; ++i) {
                F.box_lo[k] = std::min(F.box_lo[k], m_Vlo[f[i]][k]);
                F.box_hi[k] = std::max(F.box_hi[k], m_Vhi[f[i]][k]);
            }
        }
        m_faces.push_back(F);
    }
    if (m_faces.empty()) throw std::invalid_argument("grow_exact: I_0 is empty");
}

std::vector<int> InputComplex::faces_near(const std::vector<Vector3r>& pts) const
{
    // f on the hull is at most the largest distance from the hull to one vertex of I_0.
    const auto [hlo, hhi] = hull_box(pts);
    double R2 = kInf;
    for (const auto& F : m_faces) {
        if (F.n != 1) continue;
        R2 = std::min(R2, box_ub2(hlo, hhi, m_Vlo[F.v[0]], m_Vhi[F.v[0]]));
    }
    return faces_within(pts, R2);
}

std::vector<int> InputComplex::faces_within(const std::vector<Vector3r>& pts, const double R2) const
{
    const auto [hlo, hhi] = hull_box(pts);
    std::vector<int> out;
    for (int i = 0; i < int(m_faces.size()); ++i) {
        if (box_lb2(hlo, hhi, m_faces[i].box_lo, m_faces[i].box_hi) <= R2) out.push_back(i);
    }
    return out;
}

Rational InputComplex::sq_dist(const Vector3r& p) const
{
    return f2_over(*this, faces_near({p}), p);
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

/// f^2 at the rational t of the edge.
Rational f2_pieces(const std::vector<EdgePiece>& P, const Rational& t)
{
    bool any = false;
    Rational best;
    for (const auto& p : P) {
        if (t < p.lo || t > p.hi) continue;
        const Rational v = p.at(t);
        if (!any || v < best) {
            best = v;
            any = true;
        }
    }
    if (!any) throw std::logic_error("grow_exact: no face of I_0 is active on the edge");
    return best;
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
            if (t > zero && t < one && f2_pieces(P, t) >= c2) return t;
        }
        const Rational m = (l + r) / Rational(2);
        if (sign_surd(s.a - m, s.b, s.D) > 0)
            l = m;
        else
            r = m;
    }
    return std::nullopt;
}

} // namespace

namespace {
/// An upper bound of the square root of r >= 0.
double sqrt_ub(const Rational& r)
{
    return up(std::sqrt(up(r.to_double())));
}

/// True only if f < c on the part [t0, t1] of the edge, by certified bounds: f <= (f(t0) + f(t1) +
/// h) / 2 there, h the part's length (f is 1-Lipschitz); a part that this does not settle is halved,
/// at most `depth` times. False decides nothing. fa, fb, L: upper bounds of f at t0 and t1 and of
/// the part's length; c2lo: a lower bound of 2 c.
bool below_on_part(
    const std::vector<EdgePiece>& P,
    const Rational& t0,
    const Rational& t1,
    const double fa,
    const double fb,
    const double L,
    const double c2lo,
    const int depth)
{
    if (up(up(fa + fb) + L) < c2lo) return true;
    if (depth == 0 || !(up(2 * std::max(fa, fb)) < c2lo)) return false;
    const Rational m = (t0 + t1) / Rational(2);
    const double fm = sqrt_ub(f2_pieces(P, m)), h = up(L / 2);
    return below_on_part(P, t0, m, fa, fm, h, c2lo, depth - 1) &&
           below_on_part(P, m, t1, fm, fb, h, c2lo, depth - 1);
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
    const CutParams& p)
{
    if (!root_applies(f2a, f2b, p)) return std::nullopt;
    const auto P = edge_pieces(I, I.faces_near({a, b}), a, b);
    // lo: the end with f < delta, hi: the end with f > delta.
    Rational lo(0), hi(1);
    if (side(f2a, p) == Side::Beyond) std::swap(lo, hi);
    for (int it = 0; it < 4000; ++it) {
        const Rational m = (lo + hi) / Rational(2);
        const Rational f2 = f2_pieces(P, m);
        if (f_ge(f2, p.delta - p.tau_p) && f_le(f2, p.delta + p.tau_p)) return edge_cut(a, b, m);
        if (f_lt(f2, p.delta))
            lo = m;
        else
            hi = m;
    }
    throw std::logic_error("grow_exact: root rule found no point with |f - delta| <= tau'");
}

bool edge_max_ge(const InputComplex& I, const Vector3r& a, const Vector3r& b, const Rational& c)
{
    if (sgn(c) <= 0) return true;
    const auto P = edge_pieces(I, I.faces_near({a, b}), a, b);
    std::vector<Rational> rat;
    std::vector<Surd> irr;
    edge_candidates(P, rat, irr);
    const Rational c2 = c * c;
    for (const auto& t : rat)
        if (f2_pieces(P, t) >= c2) return true;
    for (const auto& s : irr)
        if (f2_ge_surd(P, s, c2)) return true;
    return false;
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
    if (rise_ruled_out(a, b, f2a, f2b, p)) return std::nullopt;
    const Rational c = p.delta + p.max_tol;
    const auto P = edge_pieces(I, I.faces_near({a, b}), a, b);
    const Rational c2 = c * c;
    const Rational zero(0), one(1);
    // A face active on the whole edge has f <= its distance there, whose square is convex along the
    // edge: below c^2 at both ends, f < c on the edge.
    for (const auto& q : P)
        if (q.lo == zero && q.hi == one && q.at(zero) < c2 && q.at(one) < c2) return std::nullopt;
    // Most edges that reach this line end here; the points below cost far more.
    const Vector3r u = sub(b, a);
    if (below_on_part(
            P,
            zero,
            one,
            sqrt_ub(f2a),
            sqrt_ub(f2b),
            sqrt_ub(dot(u, u)),
            dn((Rational(2) * c).to_double()),
            8))
        return std::nullopt;
    std::vector<Rational> rat;
    std::vector<Surd> irr;
    edge_candidates(P, rat, irr);
    // A point with f >= c that is not beyond the ends lies in the open edge, as the ends are not
    // beyond and max_tol > tau.
    for (const auto& t : rat) {
        if (f2_pieces(P, t) < c2) continue;
        if (!(t > zero && t < one))
            throw std::logic_error("grow_exact: rise point at an end of the edge");
        return edge_cut(a, b, t);
    }
    for (const auto& s : irr) {
        if (!f2_ge_surd(P, s, c2)) continue;
        if (auto t = rational_near(P, s, c2)) return edge_cut(a, b, *t);
        throw std::logic_error("grow_exact: rise rule found no rational point with f >= c");
    }
    return std::nullopt;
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
    if (dip_ruled_out(a, b, f2a, f2b, p)) return std::nullopt;
    const Rational c = p.delta - p.max_tol;
    auto [m2, pt] = simplex_min_sq(I, {a, b});
    if (!f_le(m2, c)) return std::nullopt;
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
/// when the list holds every face at that distance from rho.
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

} // namespace

std::pair<Rational, Vector3r> simplex_min_sq(
    const InputComplex& I,
    const std::vector<Vector3r>& rho)
{
    const auto m = min_sq_over(I, I.faces_near(rho), rho);
    if (!m) throw std::logic_error("grow_exact: simplex_min_sq found no minimizer");
    return *m;
}

bool simplex_beyond(const InputComplex& I, const std::vector<Vector3r>& rho, const Rational& c)
{
    const Rational c2 = c * c;
    const auto m = min_sq_over(I, I.faces_within(rho, up(c2.to_double())), rho);
    return !m || m->first > c2;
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

/// The sign of P at the root x (lem:exact-triangle, "Deciding": zero exactly when x is a root of
/// gcd(P, S); otherwise by halving the interval until P has no root in it).
int sign_at(const Poly& P0, RealRoot& x)
{
    Poly P = P0;
    trim(P);
    if (P.empty()) return 0;
    if (x.exact) return sgn(peval(P, x.value));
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
    const auto faces = I.faces_near({a, b, c});
    const Vector3r u = sub(b, a), v = sub(c, a);
    const Rational c2 = bound * bound;
    std::vector<PlaneFace> pf;
    for (const int fi : faces) pf.push_back(face_on_plane(I.faces()[fi], a, u, v));
    // The curves C_rho: q_rho not constant and smaller than bound^2 somewhere on the plane.
    std::vector<int> Rset;
    for (int i = 0; i < int(pf.size()); ++i) {
        auto m = plane_min(pf[i].q);
        if (m && *m < c2) Rset.push_back(i);
    }
    Quad cq;
    cq.c[0] = c2;
    const Lin tx{Rational(0), Rational(1), Rational(0)}, ty{Rational(0), Rational(0), Rational(1)},
        tz{Rational(1), Rational(-1), Rational(-1)};
    for (size_t ii = 0; ii < Rset.size(); ++ii) {
        for (size_t jj = ii + 1; jj < Rset.size(); ++jj) {
            const Quad q1 = quad_axpy(pf[Rset[ii]].q, Rational(-1), cq);
            const Quad q2 = quad_axpy(pf[Rset[jj]].q, Rational(-1), cq);
            std::optional<std::vector<CommonPoint>> pts;
            Rational k(0);
            for (int ki = 0; ki < 64 && !pts; ++ki) {
                k = Rational(double(ki % 2 ? (ki + 1) / 2 : -(ki / 2)));
                const auto p1 = in_XY(q1, k), p2 = in_XY(q2, k);
                if (p1[2].empty() || p2[2].empty()) continue;
                pts = common_points(p1, p2);
            }
            if (!pts)
                throw std::logic_error("grow_exact: no coordinates separate the common points");
            for (auto& P : *pts) {
                // In T.
                if (P.sign(lin_as_quad(tx), k) < 0 || P.sign(lin_as_quad(ty), k) < 0 ||
                    P.sign(lin_as_quad(tz), k) < 0)
                    continue;
                // f >= bound: every face active at P has q >= bound^2.
                bool ge = true;
                for (const auto& F : pf) {
                    bool active = true;
                    for (const auto& l : F.lam)
                        if (P.sign(lin_as_quad(l), k) < 0) {
                            active = false;
                            break;
                        }
                    if (active && P.sign(quad_axpy(F.q, Rational(-1), cq), k) < 0) {
                        ge = false;
                        break;
                    }
                }
                if (!ge) continue;
                // (b): rational points that tend to P, until one is in the open triangle with
                // f >= bound - tau_p.
                const Rational lim = bound - tau_p;
                for (int it = 0; it < 4000; ++it) {
                    const Rational X = P.X.exact ? P.X.value : (P.X.lo + P.X.hi) / Rational(2);
                    const Rational Mx = peval(P.M, X);
                    if (sgn(Mx) != 0) {
                        const Rational Y = peval(P.N, X) / Mx, x = X + k * Y;
                        if (sgn(x) > 0 && sgn(Y) > 0 && x + Y < Rational(1)) {
                            const Vector3r pt = affine(a, u, v, x, Y);
                            if (f_ge(f2_over(I, faces, pt), lim)) return pt;
                        }
                    }
                    if (P.X.exact)
                        throw std::logic_error("grow_exact: the rational point of (a) fails (b)");
                    P.X.refine();
                }
                throw std::logic_error("grow_exact: no rational point for lem:exact-triangle(b)");
            }
        }
    }
    return std::nullopt;
}

TriangleCut rise_on_triangle(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& f2a,
    const Rational& f2b,
    const Rational& f2c,
    const CutParams& p)
{
    if (side(f2a, p) == Side::Beyond || side(f2b, p) == Side::Beyond ||
        side(f2c, p) == Side::Beyond)
        return {};
    const Rational bound = p.delta + p.max_tol;
    if (edge_max_ge(I, a, b, bound) || edge_max_ge(I, b, c, bound) || edge_max_ge(I, c, a, bound))
        return {TriangleRule::AppliesToAnEdge, std::nullopt};
    auto pt = triangle_reaches(I, a, b, c, bound, p.tau_p);
    if (!pt) return {};
    return {TriangleRule::CutsTriangle, pt};
}

TriangleCut dip_on_triangle(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& f2a,
    const Rational& f2b,
    const Rational& f2c,
    const CutParams& p)
{
    if (side(f2a, p) == Side::Inside || side(f2b, p) == Side::Inside ||
        side(f2c, p) == Side::Inside)
        return {};
    const Rational bound = p.delta - p.max_tol;
    if (sgn(bound) < 0) return {};
    const std::array<std::array<Vector3r, 2>, 3> edges{{{{a, b}}, {{b, c}}, {{c, a}}}};
    for (const auto& e : edges)
        if (f_le(simplex_min_sq(I, {e[0], e[1]}).first, bound))
            return {TriangleRule::AppliesToAnEdge, std::nullopt};
    auto [m2, pt] = simplex_min_sq(I, {a, b, c});
    if (!f_le(m2, bound)) return {};
    // pt in the open triangle: its barycentric coordinates in the plane of T are positive. As the
    // rule applies to no edge, the minimum is not taken on the boundary.
    const Vector3r u = sub(b, a), v = sub(c, a), w = sub(pt, a);
    const Rational uu = dot(u, u), uv = dot(u, v), vv = dot(v, v), det = uu * vv - uv * uv;
    const Rational x = (vv * dot(w, u) - uv * dot(w, v)) / det,
                   y = (uu * dot(w, v) - uv * dot(w, u)) / det;
    if (!(sgn(x) > 0 && sgn(y) > 0 && x + y < Rational(1)))
        throw std::logic_error("grow_exact: dip point on the boundary of the triangle");
    return {TriangleRule::CutsTriangle, pt};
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

int size_sign(const std::array<Vector2r, 3>& t, const Rational& l)
{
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

// ============================================================================================
// The rule on Psi (sec:termination).
// ============================================================================================

namespace {

/// The alternating series of atan(x), 0 < x < 1, cut after n terms.
Rational atan_partial(const Rational& x, int n)
{
    Rational s(0), p = x;
    const Rational x2 = x * x;
    for (int i = 0; i < n; ++i) {
        const Rational t = p / Rational(double(2 * i + 1));
        s = (i % 2 == 0) ? s + t : s - t;
        p = p * x2;
    }
    return s;
}

} // namespace

std::pair<Rational, Rational> pi_bounds(int n)
{
    if (n < 1) n = 1;
    const int ne = 2 * n, no = 2 * n + 1; // an even count of terms is below atan, odd above
    const Rational x5 = R(1, 5), x239 = R(1, 239);
    const Rational lo5 = atan_partial(x5, ne), hi5 = atan_partial(x5, no);
    const Rational lo239 = atan_partial(x239, ne), hi239 = atan_partial(x239, no);
    return {Rational(16) * lo5 - Rational(4) * hi239, Rational(16) * hi5 - Rational(4) * lo239};
}

int psi_change_sign(int d, const Rational& dV, int64_t dn_, const Rational& l)
{
    if (d < 1 || d > 3) throw std::invalid_argument("grow_exact: psi_change_sign d");
    if (dn_ == 0) return sgn(dV);
    const Rational h = l / Rational(2), n = Rational(double(dn_));
    if (d == 1) return sgn(Rational(2) * dV - n * Rational(2) * h);
    // 2 dV - K pi, K = dn (l/2)^d omega_d / pi.
    const Rational K = d == 2 ? n * h * h : n * Rational(4) * h * h * h / Rational(3);
    const Rational v2 = Rational(2) * dV;
    for (int m = 4; m < (1 << 20); m *= 2) {
        auto [lo, hi] = pi_bounds(m);
        const Rational a = v2 - K * (sgn(K) > 0 ? hi : lo), b = v2 - K * (sgn(K) > 0 ? lo : hi);
        if (sgn(a) > 0) return 1;
        if (sgn(b) < 0) return -1;
    }
    throw std::logic_error("grow_exact: the sign of the change of Psi not decided");
}

} // namespace wmtk::components::topological_offset::grow_exact
