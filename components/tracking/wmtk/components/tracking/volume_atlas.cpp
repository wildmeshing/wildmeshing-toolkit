#include "volume_atlas.hpp"

#include <wmtk/utils/predicates.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>

namespace wmtk::components::tracking::volume::atlas {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

// ---------------------------------------------------------------- exact helpers

/// x exactly. Q throws on a value that is not a number, which would end the whole call: build()
/// checks the doubles it takes as exact (all_finite()) and fails the atlas instead.
QVec qvec(const Eigen::Vector3d& x)
{
    return {{Q(x[0]), Q(x[1]), Q(x[2])}};
}

bool all_finite(const Positions& U)
{
    return std::all_of(U.begin(), U.end(), [](const Eigen::Vector3d& x) { return x.allFinite(); });
}

Eigen::Vector3d dvec(const QVec& q)
{
    return {q[0].to_double(), q[1].to_double(), q[2].to_double()};
}

QVec sub(const QVec& a, const QVec& b)
{
    return {{a[0] - b[0], a[1] - b[1], a[2] - b[2]}};
}

/// det(b - a, c - a, d - a), the sign volume::orient() takes.
Q vol(const QVec& a, const QVec& b, const QVec& c, const QVec& d)
{
    const QVec x = sub(b, a), y = sub(c, a), z = sub(d, a);
    return x[0] * (y[1] * z[2] - y[2] * z[1]) - x[1] * (y[0] * z[2] - y[2] * z[0]) +
           x[2] * (y[0] * z[1] - y[1] * z[0]);
}

Q orient2(const QVec& a, const QVec& b, const QVec& c)
{
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

int sign(const Q& q)
{
    return q.get_sign();
}

size_t bits(const Q& q)
{
    return std::max(mpz_sizeinbase(mpq_numref(q.value), 2), mpz_sizeinbase(mpq_denref(q.value), 2));
}

int orient2_double(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c)
{
    return utils::predicates::detail::orient2d_sign(a[0], a[1], b[0], b[1], c[0], c[1]);
}

// ---------------------------------------------------------------- combinatorics

/// The face of tet t (positive) opposite v, oriented so that (v, face) is positive.
Tri opposite(const Tet& t, const Vid v)
{
    static constexpr int even[4][4] = {{0, 1, 2, 3}, {1, 0, 3, 2}, {2, 0, 1, 3}, {3, 0, 2, 1}};
    const int k = int(std::find(t.begin(), t.end(), v) - t.begin());
    return {{t[even[k][1]], t[even[k][2]], t[even[k][3]]}};
}

std::array<Vid, 2> edge_key(Vid a, Vid b)
{
    if (a > b) std::swap(a, b);
    return {{a, b}};
}

// ---------------------------------------------------------------- Tutte and lift

/// Generic scalar helpers, so that one code serves rationals and doubles.
template <typename T>
T from_double(double d)
{
    return T(d);
}
template <typename T>
bool is_zero(const T& x)
{
    return x == T(0.);
}
template <typename T>
T abs_of(const T& x)
{
    return x < T(0.) ? T(0.) - x : x;
}

/// Solves A X = B (dense, Gaussian elimination with the largest pivot). False if singular.
template <typename T>
bool solve(std::vector<std::vector<T>>& A, std::vector<std::array<T, 2>>& B)
{
    const size_t n = A.size();
    for (size_t c = 0; c < n; ++c) {
        size_t p = c;
        for (size_t r = c + 1; r < n; ++r) {
            if (abs_of(A[r][c]) > abs_of(A[p][c])) p = r;
        }
        if (is_zero(A[p][c])) return false;
        std::swap(A[p], A[c]);
        std::swap(B[p], B[c]);
        for (size_t r = c + 1; r < n; ++r) {
            if (is_zero(A[r][c])) continue;
            const T f = A[r][c] / A[c][c];
            for (size_t k = c; k < n; ++k) A[r][k] = A[r][k] - f * A[c][k];
            B[r][0] = B[r][0] - f * B[c][0];
            B[r][1] = B[r][1] - f * B[c][1];
        }
    }
    for (size_t c = n; c-- > 0;) {
        for (size_t k = c + 1; k < n; ++k) {
            B[c][0] = B[c][0] - A[c][k] * B[k][0];
            B[c][1] = B[c][1] - A[c][k] * B[k][1];
        }
        B[c][0] = B[c][0] / A[c][c];
        B[c][1] = B[c][1] / A[c][c];
    }
    return true;
}

/// The convex embedding: Tutte of the link faces with outer triangle t0, Maxwell-Cremona lift
/// from unit stresses with the cap face (the outline) as the plane z = 0, z scaled by a power of
/// two. Positions by vertex (x, y, z); nothing if a step fails.
template <typename T>
std::optional<std::map<Vid, std::array<T, 3>>>
convex_embedding(const std::vector<Tri>& L, const std::vector<Vid>& outline, std::string* why)
{
    std::set<Vid> verts;
    std::set<std::array<Vid, 2>> edges;
    for (const Tri& f : L) {
        for (int k = 0; k < 3; ++k) {
            verts.insert(f[k]);
            edges.insert(edge_key(f[k], f[(k + 1) % 3]));
        }
    }
    const std::set<Vid> on_outline(outline.begin(), outline.end());
    // the outer triangle: a link face with the fewest corners on the outline
    size_t t0 = 0;
    int best = 4;
    for (size_t k = 0; k < L.size(); ++k) {
        int c = 0;
        for (const Vid v : L[k]) c += on_outline.count(v) ? 1 : 0;
        if (c < best) {
            best = c;
            t0 = k;
        }
    }
    std::map<Vid, std::array<T, 2>> P2;
    P2[L[t0][0]] = {from_double<T>(0), from_double<T>(0)};
    P2[L[t0][1]] = {from_double<T>(1), from_double<T>(0)};
    P2[L[t0][2]] = {from_double<T>(0), from_double<T>(1)};
    std::map<Vid, std::vector<Vid>> nb;
    for (const auto& e : edges) {
        nb[e[0]].push_back(e[1]);
        nb[e[1]].push_back(e[0]);
    }
    std::vector<Vid> free;
    std::map<Vid, size_t> fx;
    for (const Vid v : verts) {
        if (!P2.count(v)) {
            fx[v] = free.size();
            free.push_back(v);
        }
    }
    {
        std::vector<std::vector<T>> A(free.size(), std::vector<T>(free.size(), from_double<T>(0)));
        std::vector<std::array<T, 2>> B(free.size(), {from_double<T>(0), from_double<T>(0)});
        for (const Vid v : free) {
            const size_t r = fx[v];
            A[r][r] = from_double<T>(double(nb[v].size()));
            for (const Vid u : nb[v]) {
                if (fx.count(u)) {
                    A[r][fx[u]] = A[r][fx[u]] - from_double<T>(1);
                } else {
                    B[r][0] = B[r][0] + P2[u][0];
                    B[r][1] = B[r][1] + P2[u][1];
                }
            }
        }
        if (!solve(A, B)) {
            if (why) *why = "Tutte system singular";
            return std::nullopt;
        }
        for (const Vid v : free) P2[v] = B[fx[v]];
    }
    // faces: the link faces but t0, and the cap
    std::vector<std::vector<Vid>> F;
    for (size_t k = 0; k < L.size(); ++k) {
        if (k != t0) F.push_back({L[k][0], L[k][1], L[k][2]});
    }
    F.push_back(outline);
    const size_t cap = F.size() - 1;
    std::map<std::array<Vid, 2>, std::vector<size_t>> ef;
    for (size_t k = 0; k < F.size(); ++k) {
        for (size_t a = 0; a < F[k].size(); ++a) {
            ef[edge_key(F[k][a], F[k][(a + 1) % F[k].size()])].push_back(k);
        }
    }
    // each face's plane z = p0 x + p1 y + p2
    std::vector<std::optional<std::array<T, 3>>> plane(F.size());
    plane[cap] = std::array<T, 3>{from_double<T>(0), from_double<T>(0), from_double<T>(0)};
    std::vector<size_t> todo = {cap};
    while (!todo.empty()) {
        const size_t f = todo.back();
        todo.pop_back();
        for (size_t a = 0; a < F[f].size(); ++a) {
            const Vid u = F[f][a], v = F[f][(a + 1) % F[f].size()];
            for (const size_t g : ef[edge_key(u, v)]) {
                if (g == f || plane[g]) continue;
                const T ex = P2[v][0] - P2[u][0], ey = P2[v][1] - P2[u][1];
                T px = T(0.) - ey, py = ex;
                Vid t = u;
                for (const Vid w : F[g]) {
                    if (w != u && w != v) {
                        t = w;
                        break;
                    }
                }
                const T s = px * (P2[t][0] - P2[u][0]) + py * (P2[t][1] - P2[u][1]);
                if (s < T(0.)) {
                    px = T(0.) - px;
                    py = T(0.) - py;
                }
                const auto& pf = *plane[f];
                plane[g] = std::array<T, 3>{
                    pf[0] + px,
                    pf[1] + py,
                    pf[2] - (px * P2[u][0] + py * P2[u][1])};
                todo.push_back(g);
            }
        }
    }
    std::map<Vid, T> z;
    for (size_t k = 0; k < F.size(); ++k) {
        if (!plane[k]) {
            if (why) *why = "lift: a face not reached";
            return std::nullopt;
        }
        for (const Vid v : F[k]) {
            const auto& p = *plane[k];
            const T h = p[0] * P2[v][0] + p[1] * P2[v][1] + p[2];
            const auto it = z.find(v);
            if (it == z.end()) {
                z[v] = h;
            } else if constexpr (std::is_same_v<T, Q>) {
                if (!(it->second == h)) {
                    if (why) *why = "lift: heights disagree";
                    return std::nullopt;
                }
            }
        }
    }
    double zmax = 0;
    for (const auto& [v, h] : z) {
        if constexpr (std::is_same_v<T, Q>) {
            zmax = std::max(zmax, std::abs(h.to_double()));
        } else {
            zmax = std::max(zmax, std::abs(h));
        }
    }
    const int e = zmax > 0 ? -int(std::floor(std::log2(zmax))) : 0;
    const T scale = from_double<T>(std::ldexp(1.0, e));
    std::map<Vid, std::array<T, 3>> out;
    for (const Vid v : verts) out[v] = {P2[v][0], P2[v][1], z[v] * scale};
    for (const Vid v : outline) out[v][2] = from_double<T>(0); // exactly in the plane
    return out;
}

/// Heights z > 0 of the vertices `above` that make every tet of `Ts` positive, every vertex at
/// its (x, y) and the others at z = 0. A tet's volume is then linear in the heights, so this is
/// an LP: the largest s with every tet's volume (over its gradient's norm) and every height at
/// least s, heights at most 1, solved by a log-barrier method. Nothing if its s is not
/// positive. The doubles only propose: the caller certifies the result exactly.
std::optional<std::vector<double>> lift_heights(
    const std::vector<Eigen::Vector2d>& xy,
    const std::vector<Vid>& above,
    const std::vector<const Tets*>& Ts)
{
    const int n = int(above.size());
    std::map<Vid, int> idx;
    for (int k = 0; k < n; ++k) idx[above[k]] = k;
    std::vector<Eigen::VectorXd> rows;
    for (const Tets* T : Ts) {
        for (const Tet& t : *T) {
            const Eigen::Vector2d p0 = xy[t[0]];
            const Eigen::Vector2d a = xy[t[1]] - p0, b = xy[t[2]] - p0, c = xy[t[3]] - p0;
            // det [a d1; b d2; c d3] = d1 (b x c) - d2 (a x c) + d3 (a x b), d_k = z_k - z_0
            const auto cr = [](const Eigen::Vector2d& u, const Eigen::Vector2d& v) {
                return u.x() * v.y() - u.y() * v.x();
            };
            const double c1 = cr(b, c), c2 = -cr(a, c), c3 = cr(a, b);
            Eigen::VectorXd r = Eigen::VectorXd::Zero(n);
            const std::array<double, 4> coef = {{-(c1 + c2 + c3), c1, c2, c3}};
            for (int k = 0; k < 4; ++k) {
                if (const auto it = idx.find(t[k]); it != idx.end()) r[it->second] += coef[k];
            }
            const double nr = r.norm();
            if (!(nr > 0)) return std::nullopt; // a tet flat whatever the heights
            rows.push_back(r / nr);
        }
    }
    // variables w = (z, s); constraints rows.z - s > 0, z - s > 0, 1 - z > 0
    Eigen::VectorXd z = Eigen::VectorXd::Constant(n, 0.5);
    double s = 0.5;
    for (const auto& r : rows) s = std::min(s, r.dot(z));
    s -= 1;
    const auto F = [&](const Eigen::VectorXd& zz, double ss, double tau) {
        double f = -tau * ss;
        for (const auto& r : rows) {
            const double g = r.dot(zz) - ss;
            if (!(g > 0)) return kInf;
            f -= std::log(g);
        }
        for (int v = 0; v < n; ++v) {
            if (!(zz[v] - ss > 0) || !(1 - zz[v] > 0)) return kInf;
            f -= std::log(zz[v] - ss) + std::log(1 - zz[v]);
        }
        return f;
    };
    for (double tau = 1; tau <= 1e7; tau *= 8) {
        for (int it = 0; it < 60; ++it) {
            Eigen::VectorXd g = Eigen::VectorXd::Zero(n + 1);
            Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n + 1, n + 1);
            g[n] = -tau;
            const auto add = [&](const Eigen::VectorXd& d, double val) {
                g -= d / val;
                H += d * d.transpose() / (val * val);
            };
            for (const auto& r : rows) {
                Eigen::VectorXd d(n + 1);
                d << r, -1;
                add(d, r.dot(z) - s);
            }
            for (int v = 0; v < n; ++v) {
                Eigen::VectorXd d = Eigen::VectorXd::Zero(n + 1);
                d[v] = 1;
                d[n] = -1;
                add(d, z[v] - s);
                Eigen::VectorXd e = Eigen::VectorXd::Zero(n + 1);
                e[v] = -1;
                add(e, 1 - z[v]);
            }
            const Eigen::VectorXd step = -H.ldlt().solve(g);
            if (!step.allFinite()) break;
            const double f0 = F(z, s, tau);
            double t = 1;
            while (t > 1e-12) {
                const Eigen::VectorXd z1 = z + t * step.head(n);
                const double s1 = s + t * step[n];
                if (F(z1, s1, tau) <= f0 + 1e-4 * t * g.dot(step)) {
                    z = z1;
                    s = s1;
                    break;
                }
                t /= 2;
            }
            if (!(t > 1e-12) || -g.dot(step) < 1e-10) break;
        }
    }
    if (!(s > 0)) return std::nullopt;
    return std::vector<double>(z.data(), z.data() + n);
}

/// The embedding over a given layout of f_k (`cap`: i and the outline's corners in the plane):
/// the link's other vertices by Tutte (uniform weights) with the outline at its corners, then
/// lifted by lift_heights() over both patches. Positions by vertex; nothing if the lift fails.
std::optional<Positions> prescribed_embedding(
    const std::vector<Tri>& L,
    const std::vector<Vid>& outline,
    const Vid i,
    const std::map<Vid, std::array<double, 2>>& cap,
    const Tets& Tb,
    const Tets& Ta,
    const Vid nv,
    std::string* why)
{
    std::vector<Eigen::Vector2d> xy(nv, Eigen::Vector2d::Zero());
    std::set<Vid> fixed(outline.begin(), outline.end());
    fixed.insert(i);
    for (const Vid v : fixed) {
        const auto it = cap.find(v);
        if (it == cap.end()) {
            if (why) *why = "the cap layout misses a corner";
            return std::nullopt;
        }
        xy[v] = Eigen::Vector2d(it->second[0], it->second[1]);
    }
    std::map<Vid, std::set<Vid>> nb;
    for (const Tri& f : L) {
        for (int k = 0; k < 3; ++k) {
            nb[f[k]].insert(f[(k + 1) % 3]);
            nb[f[(k + 1) % 3]].insert(f[k]);
        }
    }
    std::vector<Vid> free;
    std::map<Vid, int> fx;
    for (const auto& [v, _] : nb) {
        if (!fixed.count(v)) {
            fx[v] = int(free.size());
            free.push_back(v);
        }
    }
    if (!free.empty()) {
        const int m = int(free.size());
        Eigen::MatrixXd A = Eigen::MatrixXd::Zero(m, m);
        Eigen::MatrixXd B = Eigen::MatrixXd::Zero(m, 2);
        for (const Vid v : free) {
            const int r = fx[v];
            A(r, r) = double(nb[v].size());
            for (const Vid u : nb[v]) {
                if (const auto it = fx.find(u); it != fx.end()) {
                    A(r, it->second) -= 1;
                } else {
                    B.row(r) += xy[u].transpose();
                }
            }
        }
        const Eigen::MatrixXd S = A.partialPivLu().solve(B);
        if (!S.allFinite()) {
            if (why) *why = "Tutte system singular";
            return std::nullopt;
        }
        for (const Vid v : free) xy[v] = S.row(fx[v]).transpose();
    }
    const auto z = lift_heights(xy, free, {&Tb, &Ta});
    if (!z) {
        if (why) *why = "no lift keeps every tet positive";
        return std::nullopt;
    }
    Positions P(nv, Eigen::Vector3d::Zero());
    for (Vid v = 0; v < nv; ++v) P[v] = Eigen::Vector3d(xy[v].x(), xy[v].y(), 0.);
    for (size_t k = 0; k < free.size(); ++k) P[free[k]][2] = (*z)[k];
    return P;
}

// ---------------------------------------------------------------- certificates

struct Shape
{
    const Tets* Tb;
    const Tets* Ta;
    const std::vector<Vid>* outline;
    Vid i;
    std::vector<Vid> above; // link vertices off the outline: z > 0
    bool free_outline = false;
};

template <typename Orient3, typename Orient2, typename ZSign, typename P>
bool certify_with(const Shape& s, const P& U, const Orient3& o3, const Orient2& o2, const ZSign& zs)
{
    for (const Tet& t : *s.Tb) {
        if (o3(U[t[0]], U[t[1]], U[t[2]], U[t[3]]) <= 0) return false;
    }
    for (const Tet& t : *s.Ta) {
        if (o3(U[t[0]], U[t[1]], U[t[2]], U[t[3]]) <= 0) return false;
    }
    if (s.free_outline) return true;
    if (zs(U[s.i]) != 0) return false;
    for (const Vid v : *s.outline) {
        if (zs(U[v]) != 0) return false;
    }
    for (const Vid v : s.above) {
        if (zs(U[v]) <= 0) return false;
    }
    // the outline winds once around i in the plane (Sunday's crossing rule, exact)
    const auto& p = U[s.i];
    int wn = 0;
    const auto& C = *s.outline;
    for (size_t k = 0; k < C.size(); ++k) {
        const auto& a = U[C[k]];
        const auto& b = U[C[(k + 1) % C.size()]];
        if (!(p[1] < a[1])) { // a.y <= p.y
            if (p[1] < b[1] && o2(a, b, p) > 0) ++wn;
        } else {
            if (!(p[1] < b[1]) && o2(a, b, p) < 0) --wn;
        }
    }
    return std::abs(wn) == 1;
}

bool certify(const Shape& s, const Positions& U)
{
    return certify_with(
        s,
        U,
        [](const auto& a, const auto& b, const auto& c, const auto& d) {
            return volume::orient(a, b, c, d);
        },
        [](const auto& a, const auto& b, const auto& c) { return orient2_double(a, b, c); },
        [](const Eigen::Vector3d& x) { return x[2] > 0 ? 1 : (x[2] < 0 ? -1 : 0); });
}

bool certify(const Shape& s, const std::vector<QVec>& U)
{
    return certify_with(
        s,
        U,
        [](const QVec& a, const QVec& b, const QVec& c, const QVec& d) {
            return sign(vol(a, b, c, d));
        },
        [](const QVec& a, const QVec& b, const QVec& c) { return sign(orient2(a, b, c)); },
        [](const QVec& x) { return sign(x[2]); });
}

// ---------------------------------------------------------------- AMIPS

struct Element
{
    Tet t;
    Eigen::Matrix3d rest; // the rest edges (rounded from the exact differences)
    Eigen::Matrix3d rest_inv; // their inverse, exactly, rounded
    double rest_det; // det(rest), exactly, rounded
    double w;
};

Eigen::Matrix3d edges(const Positions& P, const Tet& t)
{
    Eigen::Matrix3d D;
    D << P[t[1]] - P[t[0]], P[t[2]] - P[t[0]], P[t[3]] - P[t[0]];
    return D;
}

/// AMIPS tr(J^T J) / det(J)^(2/3) of a tet, and its gradient in the parameter edge matrix.
double amips(const Eigen::Matrix3d& Du, const Eigen::Matrix3d& rest_inv, Eigen::Matrix3d* dDu)
{
    const Eigen::Matrix3d J = Du * rest_inv;
    const double d = J.determinant();
    if (!(d > 0)) return kInf;
    const double tr = J.squaredNorm();
    const double d23 = std::cbrt(d * d);
    if (dDu) {
        const Eigen::Matrix3d dJ =
            (2. / d23) * J - (2. / 3.) * (tr / d23) * J.inverse().transpose();
        *dDu = dJ * rest_inv.transpose();
    }
    return tr / d23;
}

/// AMIPS + lambda (r + 1/r - 2), r = det J / rho, of a tet whose rest shape is e's, and its
/// gradient in the parameter edge matrix; det J and J^-1 from the rest shape's exact
/// determinant and edges, so a sliver's are right.
double tet_energy(
    const Eigen::Matrix3d& Du,
    const Element& e,
    const double rho,
    const double lambda,
    Eigen::Matrix3d* dDu,
    double* r_out = nullptr)
{
    const double du = Du.determinant();
    if (!(du > 0)) return kInf;
    const Eigen::Matrix3d J = Du * e.rest_inv;
    const double d = du / e.rest_det;
    const double tr = J.squaredNorm();
    const double d23 = std::cbrt(d * d);
    const double r = d / rho;
    if (r_out) *r_out = r;
    double E = tr / d23;
    if (lambda > 0) E += lambda * (r + 1 / r - 2);
    if (dDu) {
        // J^-T = (rest Du^-1)^T; d det(Du) / d Du = det(Du) Du^-T
        const Eigen::Matrix3d Dui = Du.inverse();
        const Eigen::Matrix3d JiT = (e.rest * Dui).transpose();
        const Eigen::Matrix3d dJ = (2. / d23) * J - (2. / 3.) * (tr / d23) * JiT;
        *dDu = dJ * e.rest_inv.transpose();
        if (lambda > 0) *dDu += lambda * (r - 1 / r) * Dui.transpose();
    }
    return std::isfinite(E) ? E : kInf;
}

double conformal(const Eigen::Matrix3d& J)
{
    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(J);
    const auto s = svd.singularValues();
    return s[2] > 0 ? s[0] / s[2] : kInf;
}

/// L-BFGS, the line search refusing steps `valid` rejects (as volume_geometry.cpp's).
void lbfgs(
    Eigen::VectorXd& x,
    const std::function<double(const Eigen::VectorXd&, Eigen::VectorXd*)>& f,
    const std::function<bool(const Eigen::VectorXd&)>& valid,
    const double first_scale,
    const int iterations)
{
    Eigen::VectorXd g(x.size());
    double E = f(x, &g);
    if (!std::isfinite(E)) return;
    std::vector<Eigen::VectorXd> S, Y;
    for (int it = 0; it < iterations; ++it) {
        Eigen::VectorXd q = g;
        std::vector<double> al;
        for (int k = int(S.size()) - 1; k >= 0; --k) {
            const double a = S[k].dot(q) / Y[k].dot(S[k]);
            al.push_back(a);
            q -= a * Y[k];
        }
        if (!S.empty()) q *= S.back().dot(Y.back()) / Y.back().dot(Y.back());
        for (size_t k = 0; k < S.size(); ++k) {
            const double b = Y[k].dot(q) / Y[k].dot(S[k]);
            q += (al[S.size() - 1 - k] - b) * S[k];
        }
        Eigen::VectorXd d = -q;
        if (d.dot(g) >= 0) {
            d = -g;
            S.clear();
            Y.clear();
        }
        double t = S.empty() ? std::min(1., first_scale / d.cwiseAbs().maxCoeff()) : 1.;
        Eigen::VectorXd xn;
        double En = kInf;
        while (t > 1e-20) {
            xn = x + t * d;
            En = f(xn, nullptr);
            if (std::isfinite(En) && En <= E + 1e-4 * t * g.dot(d) && valid(xn)) break;
            t *= 0.5;
        }
        if (!(t > 1e-20)) break;
        Eigen::VectorXd gn(x.size());
        En = f(xn, &gn);
        const Eigen::VectorXd s = xn - x, y = gn - g;
        if (s.dot(y) > 1e-300) {
            S.push_back(s);
            Y.push_back(y);
            if (S.size() > 10) {
                S.erase(S.begin());
                Y.erase(Y.begin());
            }
        }
        const double dec = E - En;
        x = xn;
        E = En;
        g = gn;
        if (dec < 1e-10 * E) break;
    }
}

// ---------------------------------------------------------------- exact location

struct Located
{
    size_t tet;
    std::array<Q, 4> b;
};

/// The tet of T (positions Pq exactly, Pd rounded) holding the point p (pd rounded), exactly;
/// the doubles only order the candidates and rule out tets whose box, grown by more than the
/// roundings, misses pd.
std::optional<Located> locate(
    const Tets& T,
    const std::vector<QVec>& Pq,
    const Positions& Pd,
    const QVec& p,
    const Eigen::Vector3d& pd)
{
    std::vector<std::pair<double, size_t>> cand;
    for (size_t k = 0; k < T.size(); ++k) {
        const Tet& t = T[k];
        Eigen::Vector3d lo = Pd[t[0]], hi = lo;
        for (int c = 1; c < 4; ++c) {
            lo = lo.cwiseMin(Pd[t[c]]);
            hi = hi.cwiseMax(Pd[t[c]]);
        }
        const double mag = std::max(
            {lo.cwiseAbs().maxCoeff(), hi.cwiseAbs().maxCoeff(), pd.cwiseAbs().maxCoeff()});
        const double m = 8 * std::numeric_limits<double>::epsilon() * mag +
                         std::numeric_limits<double>::denorm_min();
        if (((pd.array() < lo.array() - m) || (pd.array() > hi.array() + m)).any()) continue;
        const Eigen::Vector4d b = volume::barycentric(pd, Pd[t[0]], Pd[t[1]], Pd[t[2]], Pd[t[3]]);
        const double score = b.allFinite() ? b.minCoeff() : -kInf;
        cand.emplace_back(score, k);
    }
    std::sort(cand.begin(), cand.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;
    });
    for (const auto& [score, k] : cand) {
        const Tet& t = T[k];
        const Q v = vol(Pq[t[0]], Pq[t[1]], Pq[t[2]], Pq[t[3]]);
        if (sign(v) <= 0) continue;
        Located L{k, {}};
        bool in = true;
        for (int c = 0; c < 4 && in; ++c) {
            std::array<QVec, 4> w = {{Pq[t[0]], Pq[t[1]], Pq[t[2]], Pq[t[3]]}};
            w[c] = p;
            const Q vc = vol(w[0], w[1], w[2], w[3]);
            if (sign(vc) < 0) in = false;
            L.b[c] = vc / v;
        }
        if (in) return L;
    }
    return std::nullopt;
}

QVec combine(const std::array<Q, 4>& b, const Tet& t, const std::vector<QVec>& P)
{
    QVec out = {{Q(0.), Q(0.), Q(0.)}};
    for (int c = 0; c < 4; ++c) {
        for (int d = 0; d < 3; ++d) out[d] = out[d] + b[c] * P[t[c]][d];
    }
    return out;
}

} // namespace

// ---------------------------------------------------------------- build

CollapseAtlas CollapseAtlas::build(const CollapseInput& in, const Options& opt)
{
    using clock = std::chrono::steady_clock;
    const auto t_start = clock::now();
    CollapseAtlas A;
    Report& R = A.m_report;
    const Vid i = in.i, j = in.j;
    A.m_i = i;
    A.m_j = j;
    auto fail = [&](const std::string& why) {
        R.failure = why;
        return A;
    };

    // the tets, positive
    Tets K = in.tets;
    std::vector<QVec> Xq;
    Vid n = 0;
    for (const Tet& t : K) {
        for (const Vid v : t) n = std::max(n, v + 1);
    }
    if (in.X.size() < n) return fail("positions missing");
    if (!in.Xq.empty() && in.Xq.size() < n) return fail("exact positions missing");
    for (Vid v = 0; v < n; ++v) {
        if (in.Xq.empty() && !in.X[v].allFinite()) return fail("a position that is not a number");
        Xq.push_back(in.Xq.empty() ? qvec(in.X[v]) : in.Xq[v]);
    }
    for (Tet& t : K) {
        const int s = sign(vol(Xq[t[0]], Xq[t[1]], Xq[t[2]], Xq[t[3]]));
        if (s == 0) return fail("flat tet in the input");
        if (s < 0) std::swap(t[0], t[1]);
    }

    // i's star: its umbrella (the boundary faces at i), the outline, the link
    Tets St;
    for (const Tet& t : K) {
        if (contains(t, i)) St.push_back(t);
    }
    if (St.empty()) return fail("i has no tets");
    std::map<Tri, int> fc;
    for (const Tet& t : St) {
        for (const Tri& f : faces_of(t)) ++fc[f];
    }
    Faces umbrella, link;
    for (const auto& [f, c] : fc) {
        if (c != 1) continue;
        (contains(f, i) ? umbrella : link).insert(f);
    }
    if (umbrella.empty()) return fail("i is not on the boundary");
    const auto cyc = disk_cycle(umbrella);
    if (!cyc || cyc->size() < 3) return fail("i is not a manifold boundary vertex");
    const std::vector<Vid> outline = *cyc;
    const std::set<Vid> on_outline(outline.begin(), outline.end());
    if (!on_outline.count(j)) return fail("(i, j) is not a boundary edge");
    {
        const auto lc = disk_cycle(link);
        if (!lc || std::set<Vid>(lc->begin(), lc->end()) != on_outline) {
            return fail("the link of i is not a disk on the outline");
        }
    }
    R.outline = outline.size();
    R.link_faces = link.size();

    // chords
    std::set<std::array<Vid, 2>> outline_edges, link_edges;
    for (size_t k = 0; k < outline.size(); ++k) {
        outline_edges.insert(edge_key(outline[k], outline[(k + 1) % outline.size()]));
    }
    for (const Tri& f : link) {
        for (int k = 0; k < 3; ++k) link_edges.insert(edge_key(f[k], f[(k + 1) % 3]));
    }
    std::vector<std::array<Vid, 2>> chords;
    for (const auto& e : link_edges) {
        if (on_outline.count(e[0]) && on_outline.count(e[1]) && !outline_edges.count(e)) {
            chords.push_back(e);
        }
    }
    R.chords = chords.size();
    for (const auto& e : chords) R.chords_at_j += (e[0] == j || e[1] == j) ? 1 : 0;
    if (!chords.empty() && !opt.split_chords) return fail("chord");

    // split the chords: every tet of K on one, at a virtual vertex
    std::vector<std::pair<Vid, std::array<Vid, 2>>> at_j; // virtual vertex, chord (j, b)
    Vid next = n;
    for (const auto& e : chords) {
        const Vid m = next++;
        Tets K2;
        for (const Tet& t : K) {
            if (contains(t, e[0]) && contains(t, e[1])) {
                Tet t1 = t, t2 = t;
                std::replace(t1.begin(), t1.end(), e[1], m);
                std::replace(t2.begin(), t2.end(), e[0], m);
                K2.push_back(t1);
                K2.push_back(t2);
            } else {
                K2.push_back(t);
            }
        }
        K = std::move(K2);
        const QVec& a = Xq[e[0]];
        const QVec& b = Xq[e[1]];
        Xq.push_back({{(a[0] + b[0]) / Q(2.), (a[1] + b[1]) / Q(2.), (a[2] + b[2]) / Q(2.)}});
        if (e[0] == j || e[1] == j) at_j.push_back({m, e});
    }
    Tets Tb;
    for (const Tet& t : K) {
        if (contains(t, i)) Tb.push_back(t);
    }
    const auto Ta_opt = volume::collapse(Tb, i, j);
    if (!Ta_opt) return fail("the collapse makes a tet twice");
    if (Ta_opt->empty()) return fail("no tets after the collapse");
    const Tets Ta = *Ta_opt;

    // a chord at j: its virtual vertex moved off (j, b), where every tet at it, before (K) and
    // after (Ta), is positive -- the move and the final collapse of it into j are then
    // identities of the volume. One at a time: a tet at another chord's virtual vertex not
    // placed yet is that one's to keep positive (flat while it is on its edge). Each goes to
    // the centre of its feasible set (an LP) scaled towards the edge by 2^-shrink: the set is
    // convex, so the scaled point is feasible too, and a vertex placed close to its edge leaves
    // the next one room.
    const std::vector<QVec> X_mid = Xq;
    auto place_all = [&](const int shrink) {
        Xq = X_mid;
        std::set<Vid> unplaced;
        for (const auto& [m, e] : at_j) unplaced.insert(m);
        for (const auto& [m, e] : at_j) {
            unplaced.erase(m);
            auto waits = [&](const Tet& t) {
                for (const Vid v : t) {
                    if (unplaced.count(v)) return true;
                }
                return false;
            };
            Tets cons; // the tets at m
            for (const Tets* T : {static_cast<const Tets*>(&K), &Ta}) {
                for (const Tet& t : *T) {
                    if (contains(t, m) && !waits(t)) cons.push_back(t);
                }
            }
            const Eigen::Vector3d p0 = dvec(Xq[m]);
            std::vector<Eigen::Vector3d> N;
            std::vector<double> bb;
            for (const Tet& t : cons) {
                std::array<Eigen::Vector3d, 4> P;
                int km = 0;
                for (int c = 0; c < 4; ++c) {
                    P[c] = t[c] == m ? p0 : dvec(Xq[t[c]]);
                    if (t[c] == m) km = c;
                }
                // det(P1 - P0, P2 - P0, P3 - P0) is affine in P[km]; its gradient
                Eigen::Vector3d g;
                const Eigen::Vector3d e1 = P[1] - P[0], e2 = P[2] - P[0], e3 = P[3] - P[0];
                if (km == 1) g = e2.cross(e3);
                if (km == 2) g = e3.cross(e1);
                if (km == 3) g = e1.cross(e2);
                if (km == 0) g = -(e2.cross(e3) + e3.cross(e1) + e1.cross(e2));
                const double gn = g.norm();
                if (!(gn > 0)) continue;
                N.push_back(-g / gn);
                bb.push_back(e1.dot(e2.cross(e3)) / gn);
            }
            const double L = (dvec(Xq[e[0]]) - dvec(Xq[e[1]])).norm() / 4;
            const auto lp = volume::chebyshev(N, bb, Eigen::Vector3d::Zero(), L, L);
            if (!lp || !(lp->second > 0) || !lp->first.allFinite()) return false;
            // the LP's doubles only propose; the exact signs decide
            Eigen::Vector3d d = std::ldexp(1.0, -shrink) * lp->first;
            bool placed = false;
            for (int h = 0; h < 60 && !placed; ++h, d /= 2) {
                Xq[m] = qvec(p0 + d);
                placed = true;
                for (const Tet& t : cons) {
                    if (sign(vol(Xq[t[0]], Xq[t[1]], Xq[t[2]], Xq[t[3]])) <= 0) {
                        placed = false;
                        break;
                    }
                }
            }
            if (!placed) return false;
        }
        return true;
    };
    if (!at_j.empty()) {
        bool placed = false;
        for (int shrink = 0; shrink <= 40 && !placed; shrink += 4) placed = place_all(shrink);
        if (!placed) return fail("chord at j: no place off the edge");
    }
    for (const Tet& t : K) {
        if (sign(vol(Xq[t[0]], Xq[t[1]], Xq[t[2]], Xq[t[3]])) <= 0) {
            return fail("a tet before is not positive after the splits");
        }
    }
    for (const Tet& t : Ta) {
        if (sign(vol(Xq[t[0]], Xq[t[1]], Xq[t[2]], Xq[t[3]])) <= 0) {
            return fail("the collapse inverts a tet");
        }
    }
    Positions X(Xq.size());
    for (size_t v = 0; v < Xq.size(); ++v) X[v] = dvec(Xq[v]);

    // the convex embedding
    std::vector<Tri> L;
    for (const Tet& t : Tb) L.push_back(opposite(t, i));
    Shape shape{&Tb, &Ta, &outline, i, {}, opt.free_outline};
    {
        std::set<Vid> vs;
        for (const Tri& f : L) vs.insert(f.begin(), f.end());
        for (const Vid v : vs) {
            if (!on_outline.count(v)) shape.above.push_back(v);
        }
    }
    const Vid nv = Vid(Xq.size());
    std::vector<QVec> Uq(nv, {{Q(0.), Q(0.), Q(0.)}});
    Positions U(nv, Eigen::Vector3d::Zero());
    std::string why;
    if (!opt.cap.empty()) {
        // the given layout, or its mirror image if the patches are positive only below it: an
        // affine image of the layout gives the same map of the umbrella's faces
        auto P = prescribed_embedding(L, outline, i, opt.cap, Tb, Ta, nv, &why);
        if (!P) {
            auto mirrored = opt.cap;
            for (auto& [v, p] : mirrored) p[0] = -p[0];
            P = prescribed_embedding(L, outline, i, mirrored, Tb, Ta, nv, &why);
        }
        if (!P) return fail("prescribed cap: " + why);
        U = *P;
        if (!all_finite(U)) return fail("prescribed cap: a position that is not a number");
        for (Vid v = 0; v < nv; ++v) Uq[v] = qvec(U[v]);
        Shape exact_shape = shape;
        exact_shape.free_outline = false;
        R.init_certified = certify(exact_shape, Uq);
        for (const auto& u : Uq) {
            for (const Q& q : u) R.init_bits = std::max(R.init_bits, bits(q));
        }
    } else if (opt.exact_init) {
        const auto E = convex_embedding<Q>(L, outline, &why);
        if (!E) return fail("convex embedding: " + why);
        for (const auto& [v, p] : *E) Uq[v] = {{p[0], p[1], p[2]}};
        QVec c = {{Q(0.), Q(0.), Q(0.)}};
        for (const Vid v : outline) {
            c[0] = c[0] + Uq[v][0];
            c[1] = c[1] + Uq[v][1];
        }
        const Q k(double(outline.size()));
        Uq[i] = {{c[0] / k, c[1] / k, Q(0.)}};
        const Tet& t = Tb.front();
        if (sign(vol(Uq[t[0]], Uq[t[1]], Uq[t[2]], Uq[t[3]])) < 0) {
            for (auto& u : Uq) u[0] = Q(0.) - u[0];
        }
        Shape exact_shape = shape;
        exact_shape.free_outline = false;
        R.init_certified = certify(exact_shape, Uq);
        for (const auto& u : Uq) {
            for (const Q& q : u) R.init_bits = std::max(R.init_bits, bits(q));
        }
        for (Vid v = 0; v < nv; ++v) U[v] = dvec(Uq[v]);
    } else {
        const auto E = convex_embedding<double>(L, outline, &why);
        if (!E) return fail("convex embedding: " + why);
        for (const auto& [v, p] : *E) U[v] = Eigen::Vector3d(p[0], p[1], p[2]);
        Eigen::Vector3d c = Eigen::Vector3d::Zero();
        for (const Vid v : outline) c += U[v];
        U[i] = c / double(outline.size());
        U[i][2] = 0;
        const Tet& t = Tb.front();
        if (volume::orient(U[t[0]], U[t[1]], U[t[2]], U[t[3]]) < 0) {
            for (auto& u : U) u[0] = -u[0];
        }
        if (!all_finite(U)) return fail("convex embedding: a position that is not a number");
        for (Vid v = 0; v < nv; ++v) Uq[v] = qvec(U[v]);
    }
    {
        Shape s = shape;
        s.free_outline = false;
        R.init_certified_double = certify(s, U);
        if (!opt.exact_init) R.init_certified = R.init_certified_double;
    }
    if (!R.init_certified) return fail("convex embedding not certified");

    // The energy of both patches against their physical tets, each rest shape from the exact
    // positions' differences: a sliver positive only exactly has its own, as thin as it is.
    std::vector<Element> elems;
    double total = 0;
    for (const Tets* T : {static_cast<const Tets*>(&Tb), &Ta}) {
        for (const Tet& t : *T) {
            std::array<QVec, 3> E;
            for (int k = 0; k < 3; ++k) {
                for (int d = 0; d < 3; ++d) E[k][d] = Xq[t[k + 1]][d] - Xq[t[0]][d];
            }
            const auto cross = [](const QVec& a, const QVec& b) {
                return QVec{
                    {a[1] * b[2] - a[2] * b[1],
                     a[2] * b[0] - a[0] * b[2],
                     a[0] * b[1] - a[1] * b[0]}};
            };
            const QVec c23 = cross(E[1], E[2]), c31 = cross(E[2], E[0]), c12 = cross(E[0], E[1]);
            const Q det = E[0][0] * c23[0] + E[0][1] * c23[1] + E[0][2] * c23[2];
            if (det.get_sign() <= 0) {
                ++R.unweighted_tets;
                continue;
            }
            Element el;
            el.t = t;
            for (int k = 0; k < 3; ++k) {
                for (int d = 0; d < 3; ++d) el.rest(d, k) = E[k][d].to_double();
            }
            // the inverse's rows are the columns' cross products over the determinant
            const std::array<const QVec*, 3> rows = {{&c23, &c31, &c12}};
            for (int k = 0; k < 3; ++k) {
                for (int d = 0; d < 3; ++d) el.rest_inv(k, d) = ((*rows[k])[d] / det).to_double();
            }
            el.rest_det = det.to_double();
            el.w = el.rest_det / 6;
            elems.push_back(el);
            total += el.w;
        }
    }
    for (auto& e : elems) e.w /= total;
    // the domain's volume over the patches', both patches together (the same boundary)
    const auto rho_of = [&](const Positions& P) {
        double up = 0;
        for (const auto& e : elems) up += edges(P, e.t).determinant() / 6;
        return up / total;
    };
    const double rho = rho_of(U);
    const double lambda = opt.volume_weight;
    auto stats = [&](const Positions& P, double& mean, double& worst, double& vol) {
        mean = 0;
        worst = 0;
        vol = 0;
        for (const auto& e : elems) {
            const Eigen::Matrix3d Du = edges(P, e.t);
            double r = 0;
            tet_energy(Du, e, rho, 0, nullptr, &r);
            mean += e.w * amips(Du, e.rest_inv, nullptr);
            worst = std::max(worst, conformal(Du * e.rest_inv));
            vol = std::max(vol, r > 0 ? std::max(r, 1 / r) : kInf);
        }
    };
    stats(U, R.amips_init, R.conformal_init, R.volume_init);
    R.seconds_init = std::chrono::duration<double>(clock::now() - t_start).count();

    // the optimization, in doubles, each step certified exactly
    if (opt.optimize && R.init_certified_double) {
        const auto t_opt = clock::now();
        std::vector<std::array<int, 3>> var(nv, {{-1, -1, -1}});
        int nvar = 0;
        std::set<Vid> used;
        for (const Tet& t : Tb) used.insert(t.begin(), t.end());
        if (opt.only_i) used = {i};
        for (const Vid v : used) {
            // a given layout of f_k stays as it is
            if (!opt.cap.empty() && (v == i || on_outline.count(v))) continue;
            const bool flat = v == i || (on_outline.count(v) && !opt.free_outline);
            var[v] = {{nvar, nvar + 1, flat ? -1 : nvar + 2}};
            nvar += flat ? 2 : 3;
        }
        auto unpack = [&](const Eigen::VectorXd& x) {
            Positions P = U;
            for (const Vid v : used) {
                for (int d = 0; d < 3; ++d) {
                    if (var[v][d] >= 0) P[v][d] = x[var[v][d]];
                }
            }
            return P;
        };
        Eigen::VectorXd x0(nvar);
        for (const Vid v : used) {
            for (int d = 0; d < 3; ++d) {
                if (var[v][d] >= 0) x0[var[v][d]] = U[v][d];
            }
        }
        auto energy = [&](const Eigen::VectorXd& x, Eigen::VectorXd* g) {
            const Positions P = unpack(x);
            if (g) g->setZero(nvar);
            double E = 0;
            for (const auto& e : elems) {
                Eigen::Matrix3d dD;
                const double a = tet_energy(edges(P, e.t), e, rho, lambda, g ? &dD : nullptr);
                if (!std::isfinite(a)) return kInf;
                E += e.w * a;
                if (g) {
                    const Eigen::Vector3d g1 = e.w * dD.col(0), g2 = e.w * dD.col(1),
                                          g3 = e.w * dD.col(2);
                    const std::array<Eigen::Vector3d, 4> gv = {{-(g1 + g2 + g3), g1, g2, g3}};
                    for (int c = 0; c < 4; ++c) {
                        for (int d = 0; d < 3; ++d) {
                            if (var[e.t[c]][d] >= 0) (*g)[var[e.t[c]][d]] += gv[c][d];
                        }
                    }
                }
            }
            return E;
        };
        auto valid = [&](const Eigen::VectorXd& x) { return certify(shape, unpack(x)); };
        double size = 0;
        for (const Tet& t : Tb) {
            for (const Vid v : t) size = std::max(size, U[v].cwiseAbs().maxCoeff());
        }
        lbfgs(x0, energy, valid, 0.05 * size, opt.iterations);
        U = unpack(x0);
        if (!all_finite(U)) return fail("optimization: a position that is not a number");
        for (Vid v = 0; v < nv; ++v) Uq[v] = qvec(U[v]);
        R.optimized = true;
        R.seconds_opt = std::chrono::duration<double>(clock::now() - t_opt).count();
        if (opt.free_outline) {
            for (const Vid v : outline) {
                R.outline_flatness = std::max(R.outline_flatness, std::abs(U[v][2]) / size);
            }
        }
    }
    stats(U, R.amips_final, R.conformal_final, R.volume_final);
    {
        Shape s = shape;
        s.free_outline = false;
        R.certified = R.optimized ? certify(s, U) : certify(s, Uq);
    }
    R.before_tets = Tb.size();
    R.after_tets = Ta.size();
    A.m_Tb = Tb;
    A.m_Ta = Ta;
    A.m_outline = outline;
    A.m_X = X;
    A.m_U = U;
    A.m_Xq = std::move(Xq);
    A.m_Uq = std::move(Uq);
    return A;
}

// ---------------------------------------------------------------- the map

namespace {

/// x (exactly) in the patch T (physical positions Xq, rounded X), through the parameter
/// positions (Uq, rounded U), into the other patch T2, which has the same physical positions.
CollapseAtlas::Where map_exact(
    const Tets& T,
    const Tets& T2,
    const std::vector<QVec>& Xq,
    const Positions& X,
    const std::vector<QVec>& Uq,
    const Positions& U,
    const QVec& x,
    QVec* out)
{
    const auto a = locate(T, Xq, X, x, dvec(x));
    if (!a) return CollapseAtlas::Where::outside;
    const QVec u = combine(a->b, T[a->tet], Uq);
    const auto b = locate(T2, Uq, U, u, dvec(u));
    if (!b) return CollapseAtlas::Where::lost;
    *out = combine(b->b, T2[b->tet], Xq);
    return CollapseAtlas::Where::mapped;
}

} // namespace

CollapseAtlas::Where CollapseAtlas::to_after_exact(const QVec& x, QVec* y) const
{
    if (!ok()) return Where::outside;
    return map_exact(m_Tb, m_Ta, m_Xq, m_X, m_Uq, m_U, x, y);
}

CollapseAtlas::Where CollapseAtlas::to_before_exact(const QVec& y, QVec* x) const
{
    if (!ok()) return Where::outside;
    return map_exact(m_Ta, m_Tb, m_Xq, m_X, m_Uq, m_U, y, x);
}

CollapseAtlas::Where CollapseAtlas::to_parameter_exact(const QVec& x, QVec* u) const
{
    if (!ok()) return Where::outside;
    const auto a = locate(m_Tb, m_Xq, m_X, x, dvec(x));
    if (!a) return Where::outside;
    *u = combine(a->b, m_Tb[a->tet], m_Uq);
    return Where::mapped;
}

std::optional<Eigen::Vector3d> CollapseAtlas::to_after(const Eigen::Vector3d& x) const
{
    if (!ok() || !x.allFinite()) return std::nullopt;
    QVec y;
    switch (to_after_exact(qvec(x), &y)) {
    case Where::outside: return std::nullopt;
    case Where::lost: return Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    case Where::mapped: return dvec(y);
    default: return std::nullopt;
    }
}

std::optional<Eigen::Vector3d> CollapseAtlas::to_before(const Eigen::Vector3d& y) const
{
    if (!ok() || !y.allFinite()) return std::nullopt;
    QVec x;
    switch (to_before_exact(qvec(y), &x)) {
    case Where::outside: return std::nullopt;
    case Where::lost: return Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    case Where::mapped: return dvec(x);
    default: return std::nullopt;
    }
}

std::optional<Eigen::Matrix3d> CollapseAtlas::jacobian(const Eigen::Vector3d& x) const
{
    if (!ok() || !x.allFinite()) return std::nullopt;
    const auto a = locate(m_Tb, m_Xq, m_X, qvec(x), x);
    if (!a) return std::nullopt;
    const QVec y = combine(a->b, m_Tb[a->tet], m_Uq);
    const auto b = locate(m_Ta, m_Uq, m_U, y, dvec(y));
    if (!b) return std::nullopt;
    const Tet& tb = m_Tb[a->tet];
    const Tet& ta = m_Ta[b->tet];
    return edges(m_X, ta) * edges(m_U, ta).inverse() * edges(m_U, tb) * edges(m_X, tb).inverse();
}

} // namespace wmtk::components::tracking::volume::atlas
