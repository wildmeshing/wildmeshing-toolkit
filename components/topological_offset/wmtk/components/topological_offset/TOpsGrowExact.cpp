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

} // namespace wmtk::components::topological_offset::grow_exact
