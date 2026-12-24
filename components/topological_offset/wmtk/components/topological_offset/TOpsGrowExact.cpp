#include "TOpsGrowExact.hpp"

#include <gmp.h>

#include <algorithm>
#include <cmath>
#include <limits>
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
        if (s.empty() || s.size() > 3) throw std::invalid_argument("grow_exact: I_0 simplex size");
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
    for (const auto& f : closed) {
        Face F;
        F.n = int(f.size());
        for (int i = 0; i < F.n; ++i) F.v[i] = f[i];
        F.o = m_V[f[0]];
        for (int i = 1; i < F.n; ++i) F.e[i - 1] = sub(m_V[f[i]], F.o);
        if (F.n == 2) {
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
    std::array<double, 3> hlo{{kInf, kInf, kInf}}, hhi{{-kInf, -kInf, -kInf}};
    for (const auto& p : pts) {
        for (int k = 0; k < 3; ++k) {
            const double d = p[k].to_double();
            hlo[k] = std::min(hlo[k], dn(d));
            hhi[k] = std::max(hhi[k], up(d));
        }
    }
    // f on the hull is at most the largest distance from the hull to one vertex of I_0.
    double R2 = kInf;
    for (const auto& F : m_faces) {
        if (F.n != 1) continue;
        R2 = std::min(R2, box_ub2(hlo, hhi, m_Vlo[F.v[0]], m_Vhi[F.v[0]]));
    }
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

bool root_applies(const Rational& f2a, const Rational& f2b, const CutParams& p)
{
    const Side sa = side(f2a, p), sb = side(f2b, p);
    return (sa == Side::Inside && sb == Side::Beyond) || (sa == Side::Beyond && sb == Side::Inside);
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
    const Rational c = p.delta + p.max_tol;
    const auto P = edge_pieces(I, I.faces_near({a, b}), a, b);
    std::vector<Rational> rat;
    std::vector<Surd> irr;
    edge_candidates(P, rat, irr);
    const Rational c2 = c * c;
    const Rational zero(0), one(1);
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
    const Rational c = p.delta - p.max_tol;
    if (sgn(c) < 0) return std::nullopt;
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

} // namespace

std::pair<Rational, Vector3r> simplex_min_sq(
    const InputComplex& I,
    const std::vector<Vector3r>& rho)
{
    const int nr = int(rho.size());
    if (nr < 2 || nr > 3)
        throw std::invalid_argument("grow_exact: simplex_min_sq takes 2 or 3 points");
    const auto faces = I.faces_near(rho);
    bool any = false;
    Rational best;
    Vector3r best_p;
    // Over every face A of rho and every face B of I_0 (the list is closed): the nearest pair of
    // points of their affine hulls, kept if it is unique and lies in A x B. A minimizer of the
    // distance lies in the relative interior of some pair, where it is such a point; if that
    // pair's hulls have no unique nearest pair, the minimizers there reach a smaller face pair.
    for (int amask = 1; amask < (1 << nr); ++amask) {
        std::vector<Vector3r> A;
        for (int i = 0; i < nr; ++i)
            if (amask & (1 << i)) A.push_back(rho[i]);
        for (const int fi : faces) {
            const auto& F = I.faces()[fi];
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
    if (!any) throw std::logic_error("grow_exact: simplex_min_sq found no minimizer");
    return {best, best_p};
}

} // namespace wmtk::components::topological_offset::grow_exact
