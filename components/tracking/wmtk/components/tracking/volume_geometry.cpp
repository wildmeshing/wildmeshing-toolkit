#include "volume_geometry.hpp"

#include "slim2d.hpp"

#include <wmtk/utils/Rational.hpp>
#include <wmtk/utils/predicates.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>

namespace wmtk::components::tracking::volume {

using Q = wmtk::Rational;

Q to_q(const double x)
{
    if (!std::isfinite(x)) throw Fail("a coordinate that is not a number");
    return Q(x);
}

QPoint to_q(const Eigen::Vector3d& x)
{
    return {{to_q(x[0]), to_q(x[1]), to_q(x[2])}};
}

Eigen::Vector3d to_d(const QPoint& x)
{
    return Eigen::Vector3d(x[0].to_double(), x[1].to_double(), x[2].to_double());
}

QPositions to_q(const Positions& P)
{
    QPositions out;
    out.reserve(P.size());
    for (const auto& x : P) out.push_back(x.allFinite() ? to_q(x) : QPoint{});
    return out;
}

Q qdet(const QPoint& a, const QPoint& b, const QPoint& c, const QPoint& d)
{
    const Q x1 = b[0] - a[0], y1 = b[1] - a[1], z1 = b[2] - a[2];
    const Q x2 = c[0] - a[0], y2 = c[1] - a[1], z2 = c[2] - a[2];
    const Q x3 = d[0] - a[0], y3 = d[1] - a[1], z3 = d[2] - a[2];
    return x1 * (y2 * z3 - y3 * z2) - y1 * (x2 * z3 - x3 * z2) + z1 * (x2 * y3 - x3 * y2);
}

namespace {

inline bool mpz_is_pow2(const mpz_srcptr z)
{
    return mpz_sgn(z) > 0 && mpz_scan1(z, 0) + 1 == mpz_sizeinbase(z, 2);
}

/// Write a QPoint p as (num[0..2]) / den with den > 0, avoiding GCDs when denominators are equal
/// or powers of two.
void qpoint_to_mpz(const QPoint& p, mpz_t num[3], mpz_t den, mpz_t tmp)
{
    const mpz_srcptr d0 = mpq_denref(p[0].value);
    const mpz_srcptr d1 = mpq_denref(p[1].value);
    const mpz_srcptr d2 = mpq_denref(p[2].value);
    if (mpz_cmp(d0, d1) == 0 && mpz_cmp(d0, d2) == 0) {
        mpz_set(den, d0);
        for (int k = 0; k < 3; ++k) mpz_set(num[k], mpq_numref(p[k].value));
        return;
    }
    if (mpz_is_pow2(d0) && mpz_is_pow2(d1) && mpz_is_pow2(d2)) {
        const mp_bitcnt_t s0 = mpz_scan1(d0, 0);
        const mp_bitcnt_t s1 = mpz_scan1(d1, 0);
        const mp_bitcnt_t s2 = mpz_scan1(d2, 0);
        const mp_bitcnt_t sm = std::max({s0, s1, s2});
        mpz_set_ui(den, 1);
        mpz_mul_2exp(den, den, sm);
        mpz_mul_2exp(num[0], mpq_numref(p[0].value), sm - s0);
        mpz_mul_2exp(num[1], mpq_numref(p[1].value), sm - s1);
        mpz_mul_2exp(num[2], mpq_numref(p[2].value), sm - s2);
        return;
    }
    mpz_lcm(tmp, d0, d1);
    mpz_lcm(den, tmp, d2);
    for (int k = 0; k < 3; ++k) {
        mpz_divexact(tmp, den, mpq_denref(p[k].value));
        mpz_mul(num[k], mpq_numref(p[k].value), tmp);
    }
}

/// Write `count` (1..8) rationals as out_num[0..count-1] / out_den with out_den > 0.
void rationals_to_mpz(
    const mpq_srcptr* vals,
    const size_t count,
    mpz_t* out_num,
    mpz_t out_den,
    mpz_t tmp)
{
    bool all_eq = true;
    const mpz_srcptr d0 = mpq_denref(vals[0]);
    for (size_t i = 1; i < count; ++i) {
        if (mpz_cmp(mpq_denref(vals[i]), d0) != 0) {
            all_eq = false;
            break;
        }
    }
    if (all_eq) {
        mpz_set(out_den, d0);
        for (size_t i = 0; i < count; ++i) mpz_set(out_num[i], mpq_numref(vals[i]));
        return;
    }
    bool all_pow2 = true;
    mp_bitcnt_t sm = 0;
    mp_bitcnt_t sh[8];
    for (size_t i = 0; i < count; ++i) {
        const mpz_srcptr di = mpq_denref(vals[i]);
        if (!mpz_is_pow2(di)) {
            all_pow2 = false;
            break;
        }
        sh[i] = mpz_scan1(di, 0);
        if (sh[i] > sm) sm = sh[i];
    }
    if (all_pow2) {
        mpz_set_ui(out_den, 1);
        mpz_mul_2exp(out_den, out_den, sm);
        for (size_t i = 0; i < count; ++i) {
            mpz_mul_2exp(out_num[i], mpq_numref(vals[i]), sm - sh[i]);
        }
        return;
    }
    mpz_set(out_den, d0);
    for (size_t i = 1; i < count; ++i) mpz_lcm(out_den, out_den, mpq_denref(vals[i]));
    for (size_t i = 0; i < count; ++i) {
        mpz_divexact(tmp, out_den, mpq_denref(vals[i]));
        mpz_mul(out_num[i], mpq_numref(vals[i]), tmp);
    }
}

void set_rational_from_mpz(Q& out, const mpz_t num, const mpz_t den)
{
    if (mpz_sgn(num) == 0) {
        out = Q(0.);
        return;
    }
    if (mpz_cmp(num, den) == 0) {
        out = Q(1.);
        return;
    }
    if (mpz_sgn(den) < 0) {
        mpz_neg(mpq_numref(out.value), num);
        mpz_neg(mpq_denref(out.value), den);
    } else {
        mpz_set(mpq_numref(out.value), num);
        mpz_set(mpq_denref(out.value), den);
    }
    mpq_canonicalize(out.value);
}

struct MpzGeomScratch
{
    mpz_t w_num[8], c_num[8], np[3], num[4];
    mpz_t w_den, w_sum, c_den, dp, den, dot, top, bot, tmp;
    MpzGeomScratch()
    {
        for (int i = 0; i < 8; ++i) {
            mpz_init(w_num[i]);
            mpz_init(c_num[i]);
        }
        for (int i = 0; i < 3; ++i) mpz_init(np[i]);
        for (int i = 0; i < 4; ++i) mpz_init(num[i]);
        mpz_init(w_den);
        mpz_init(w_sum);
        mpz_init(c_den);
        mpz_init(dp);
        mpz_init(den);
        mpz_init(dot);
        mpz_init(top);
        mpz_init(bot);
        mpz_init(tmp);
    }
    ~MpzGeomScratch()
    {
        for (int i = 0; i < 8; ++i) {
            mpz_clear(w_num[i]);
            mpz_clear(c_num[i]);
        }
        for (int i = 0; i < 3; ++i) mpz_clear(np[i]);
        for (int i = 0; i < 4; ++i) mpz_clear(num[i]);
        mpz_clear(w_den);
        mpz_clear(w_sum);
        mpz_clear(c_den);
        mpz_clear(dp);
        mpz_clear(den);
        mpz_clear(dot);
        mpz_clear(top);
        mpz_clear(bot);
        mpz_clear(tmp);
    }
};

} // namespace

QPoint q_combine_impl(const Q* w, const QPoint* const* c, const size_t n)
{
    // weights summing to zero are no point (an origin returned for them would stand for one)
    const char* const no_point = "q_combine: weights summing to zero";
    if (n > 8) {
        Q sum(0.);
        for (size_t k = 0; k < n; ++k) sum = sum + w[k];
        if (sum.get_sign() == 0) throw Fail(no_point);
        QPoint y = {{Q(0.), Q(0.), Q(0.)}};
        for (size_t k = 0; k < n; ++k) {
            if (w[k].get_sign() == 0) continue;
            for (int d = 0; d < 3; ++d) y[d] = y[d] + w[k] * (*c[k])[d];
        }
        for (int d = 0; d < 3; ++d) y[d] = y[d] / sum;
        return y;
    }
    size_t act[8];
    mpq_srcptr wq[8];
    size_t na = 0;
    for (size_t k = 0; k < n; ++k) {
        if (mpz_sgn(mpq_numref(w[k].value)) != 0) {
            act[na] = k;
            wq[na] = w[k].value;
            ++na;
        }
    }
    if (na == 0) throw Fail(no_point);
    if (na == 1) return *c[act[0]];

    thread_local MpzGeomScratch sc;
    rationals_to_mpz(wq, na, sc.w_num, sc.w_den, sc.tmp);
    mpz_set(sc.w_sum, sc.w_num[0]);
    for (size_t i = 1; i < na; ++i) mpz_add(sc.w_sum, sc.w_sum, sc.w_num[i]);
    if (mpz_sgn(sc.w_sum) == 0) throw Fail(no_point);

    QPoint y;
    for (int d = 0; d < 3; ++d) {
        bool all_same = true;
        const Q& c0 = (*c[act[0]])[d];
        for (size_t i = 1; i < na; ++i) {
            if (!mpq_equal((*c[act[i]])[d].value, c0.value)) {
                all_same = false;
                break;
            }
        }
        if (all_same) {
            y[d] = c0;
            continue;
        }
        mpq_srcptr cq[8];
        for (size_t i = 0; i < na; ++i) cq[i] = (*c[act[i]])[d].value;
        rationals_to_mpz(cq, na, sc.c_num, sc.c_den, sc.tmp);
        mpz_mul(sc.top, sc.w_num[0], sc.c_num[0]);
        for (size_t i = 1; i < na; ++i) mpz_addmul(sc.top, sc.w_num[i], sc.c_num[i]);
        mpz_mul(sc.bot, sc.w_sum, sc.c_den);
        set_rational_from_mpz(y[d], sc.top, sc.bot);
    }
    return y;
}

struct QTetFrameImpl
{
    mpz_t G[3][3];
    mpz_t Off[3];
    mpz_t Da;
    mpz_t V; // strictly positive
    QTetFrameImpl()
    {
        for (int i = 0; i < 3; ++i) {
            for (int k = 0; k < 3; ++k) mpz_init(G[i][k]);
            mpz_init(Off[i]);
        }
        mpz_init(Da);
        mpz_init(V);
    }
    ~QTetFrameImpl()
    {
        for (int i = 0; i < 3; ++i) {
            for (int k = 0; k < 3; ++k) mpz_clear(G[i][k]);
            mpz_clear(Off[i]);
        }
        mpz_clear(Da);
        mpz_clear(V);
    }
    /// Compute unreduced integer barycentric numerators num[0..3] and positive denominator den
    /// (num[0] + num[1] + num[2] + num[3] == den) for exact point p.
    void eval_mpz(const QPoint& p, MpzGeomScratch& sc) const
    {
        qpoint_to_mpz(p, sc.np, sc.dp, sc.tmp);
        mpz_mul(sc.den, sc.dp, V);
        for (int i = 0; i < 3; ++i) {
            mpz_mul(sc.dot, G[i][0], sc.np[0]);
            mpz_addmul(sc.dot, G[i][1], sc.np[1]);
            mpz_addmul(sc.dot, G[i][2], sc.np[2]);
            mpz_mul(sc.num[i + 1], Da, sc.dot);
            mpz_submul(sc.num[i + 1], sc.dp, Off[i]);
        }
        mpz_sub(sc.num[0], sc.den, sc.num[1]);
        mpz_sub(sc.num[0], sc.num[0], sc.num[2]);
        mpz_sub(sc.num[0], sc.num[0], sc.num[3]);
    }
};

QTetFrame q_frame(const QPoint& a, const QPoint& b, const QPoint& c, const QPoint& d)
{
    QTetFrame f;
    struct BuildScratch
    {
        mpz_t na[3], nb[3], nc[3], nd[3], e1[3], e2[3], e3[3], c23[3], c31[3], c12[3];
        mpz_t Da, Db, Dc, Dd, V, tmp;
        BuildScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_init(na[k]);
                mpz_init(nb[k]);
                mpz_init(nc[k]);
                mpz_init(nd[k]);
                mpz_init(e1[k]);
                mpz_init(e2[k]);
                mpz_init(e3[k]);
                mpz_init(c23[k]);
                mpz_init(c31[k]);
                mpz_init(c12[k]);
            }
            mpz_init(Da);
            mpz_init(Db);
            mpz_init(Dc);
            mpz_init(Dd);
            mpz_init(V);
            mpz_init(tmp);
        }
        ~BuildScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_clear(na[k]);
                mpz_clear(nb[k]);
                mpz_clear(nc[k]);
                mpz_clear(nd[k]);
                mpz_clear(e1[k]);
                mpz_clear(e2[k]);
                mpz_clear(e3[k]);
                mpz_clear(c23[k]);
                mpz_clear(c31[k]);
                mpz_clear(c12[k]);
            }
            mpz_clear(Da);
            mpz_clear(Db);
            mpz_clear(Dc);
            mpz_clear(Dd);
            mpz_clear(V);
            mpz_clear(tmp);
        }
    };
    thread_local BuildScratch bs;
    qpoint_to_mpz(a, bs.na, bs.Da, bs.tmp);
    qpoint_to_mpz(b, bs.nb, bs.Db, bs.tmp);
    qpoint_to_mpz(c, bs.nc, bs.Dc, bs.tmp);
    qpoint_to_mpz(d, bs.nd, bs.Dd, bs.tmp);
    for (int k = 0; k < 3; ++k) {
        mpz_mul(bs.e1[k], bs.Da, bs.nb[k]);
        mpz_submul(bs.e1[k], bs.Db, bs.na[k]);
        mpz_mul(bs.e2[k], bs.Da, bs.nc[k]);
        mpz_submul(bs.e2[k], bs.Dc, bs.na[k]);
        mpz_mul(bs.e3[k], bs.Da, bs.nd[k]);
        mpz_submul(bs.e3[k], bs.Dd, bs.na[k]);
    }
    const auto cross = [](mpz_t out[3], const mpz_t u[3], const mpz_t v[3]) {
        mpz_mul(out[0], u[1], v[2]);
        mpz_submul(out[0], u[2], v[1]);
        mpz_mul(out[1], u[2], v[0]);
        mpz_submul(out[1], u[0], v[2]);
        mpz_mul(out[2], u[0], v[1]);
        mpz_submul(out[2], u[1], v[0]);
    };
    cross(bs.c23, bs.e2, bs.e3);
    cross(bs.c31, bs.e3, bs.e1);
    cross(bs.c12, bs.e1, bs.e2);
    mpz_mul(bs.V, bs.e1[0], bs.c23[0]);
    mpz_addmul(bs.V, bs.e1[1], bs.c23[1]);
    mpz_addmul(bs.V, bs.e1[2], bs.c23[2]);
    const int vsgn = mpz_sgn(bs.V);
    if (vsgn == 0) return f;

    auto impl = std::make_shared<QTetFrameImpl>();
    mpz_set(impl->Da, bs.Da);
    if (vsgn < 0) {
        mpz_neg(impl->V, bs.V);
    } else {
        mpz_set(impl->V, bs.V);
    }
    for (int k = 0; k < 3; ++k) {
        mpz_mul(impl->G[0][k], bs.Db, bs.c23[k]);
        mpz_mul(impl->G[1][k], bs.Dc, bs.c31[k]);
        mpz_mul(impl->G[2][k], bs.Dd, bs.c12[k]);
        if (vsgn < 0) {
            mpz_neg(impl->G[0][k], impl->G[0][k]);
            mpz_neg(impl->G[1][k], impl->G[1][k]);
            mpz_neg(impl->G[2][k], impl->G[2][k]);
        }
    }
    for (int i = 0; i < 3; ++i) {
        mpz_mul(impl->Off[i], impl->G[i][0], bs.na[0]);
        mpz_addmul(impl->Off[i], impl->G[i][1], bs.na[1]);
        mpz_addmul(impl->Off[i], impl->G[i][2], bs.na[2]);
    }
    f.impl = std::move(impl);
    f.flat = false;
    return f;
}

std::array<Q, 4> q_barycentric(const QTetFrame& f, const QPoint& p)
{
    thread_local MpzGeomScratch sc;
    f.impl->eval_mpz(p, sc);
    std::array<Q, 4> l;
    for (int c = 0; c < 4; ++c) set_rational_from_mpz(l[c], sc.num[c], sc.den);
    return l;
}

std::optional<std::array<Q, 4>>
q_barycentric(const QPoint& p, const QPoint& a, const QPoint& b, const QPoint& c, const QPoint& d)
{
    const QTetFrame f = q_frame(a, b, c, d);
    if (f.flat) return std::nullopt;
    return q_barycentric(f, p);
}

struct QAffineTetImpl
{
    QTetFrame frame;
    mpz_t I_num[4][3];
    mpz_t I_den[3];
    bool same_coord[3] = {false, false, false};
    Q same_val[3];
    QAffineTetImpl()
    {
        for (int k = 0; k < 4; ++k) {
            for (int d = 0; d < 3; ++d) mpz_init(I_num[k][d]);
        }
        for (int d = 0; d < 3; ++d) mpz_init(I_den[d]);
    }
    ~QAffineTetImpl()
    {
        for (int k = 0; k < 4; ++k) {
            for (int d = 0; d < 3; ++d) mpz_clear(I_num[k][d]);
        }
        for (int d = 0; d < 3; ++d) mpz_clear(I_den[d]);
    }
};

QAffineTet q_affine_tet(const std::array<QPoint, 4>& c, const std::array<QPoint, 4>& img)
{
    QAffineTet m;
    QTetFrame f = q_frame(c[0], c[1], c[2], c[3]);
    if (f.flat) return m;
    m.flat = false;
    bool ident = true;
    for (int k = 0; k < 4 && ident; ++k) {
        for (int d = 0; d < 3; ++d) {
            if (!mpq_equal(c[k][d].value, img[k][d].value)) {
                ident = false;
                break;
            }
        }
    }
    if (ident) {
        m.is_identity = true;
        return m;
    }
    auto impl = std::make_shared<QAffineTetImpl>();
    impl->frame = std::move(f);
    thread_local MpzGeomScratch sc;
    for (int d = 0; d < 3; ++d) {
        bool all_eq = true;
        for (int k = 1; k < 4; ++k) {
            if (!mpq_equal(img[k][d].value, img[0][d].value)) {
                all_eq = false;
                break;
            }
        }
        if (all_eq) {
            impl->same_coord[d] = true;
            impl->same_val[d] = img[0][d];
            continue;
        }
        mpq_srcptr iq[4] = {img[0][d].value, img[1][d].value, img[2][d].value, img[3][d].value};
        mpz_t tmp_n[4];
        for (int k = 0; k < 4; ++k) mpz_init(tmp_n[k]);
        rationals_to_mpz(iq, 4, tmp_n, impl->I_den[d], sc.tmp);
        for (int k = 0; k < 4; ++k) {
            mpz_set(impl->I_num[k][d], tmp_n[k]);
            mpz_clear(tmp_n[k]);
        }
    }
    m.impl = std::move(impl);
    return m;
}

QPoint q_affine_eval(const QAffineTet& m, const QPoint& p)
{
    if (m.is_identity) return p;
    thread_local MpzGeomScratch sc;
    m.impl->frame.impl->eval_mpz(p, sc);
    QPoint Y;
    for (int d = 0; d < 3; ++d) {
        if (m.impl->same_coord[d]) {
            Y[d] = m.impl->same_val[d];
            continue;
        }
        mpz_mul(sc.top, sc.num[0], m.impl->I_num[0][d]);
        mpz_addmul(sc.top, sc.num[1], m.impl->I_num[1][d]);
        mpz_addmul(sc.top, sc.num[2], m.impl->I_num[2][d]);
        mpz_addmul(sc.top, sc.num[3], m.impl->I_num[3][d]);
        mpz_mul(sc.bot, sc.den, m.impl->I_den[d]);
        set_rational_from_mpz(Y[d], sc.top, sc.bot);
    }
    return Y;
}

int filtered_barycentric(
    const Positions& P,
    const Tet& t,
    const Eigen::Vector3d& p,
    const double delta,
    Eigen::Vector4d& b)
{
    constexpr double eps = std::numeric_limits<double>::epsilon();
    const std::array<Eigen::Vector3d, 4> x = {{P[t[0]], P[t[1]], P[t[2]], P[t[3]]}};
    // det(x1 - x0, x2 - x0, x3 - x0) and a bound on its rounding error
    const auto det = [&](const std::array<Eigen::Vector3d, 4>& y, double& err) {
        const Eigen::Vector3d e1 = y[1] - y[0], e2 = y[2] - y[0], e3 = y[3] - y[0];
        err = 16 * eps * e1.norm() * e2.norm() * e3.norm();
        return e1.dot(e2.cross(e3));
    };
    double eV = 0;
    const double V = det(x, eV);
    if (!(std::abs(V) > 2 * eV)) return 0;
    bool all_in = true;
    double worst = 0;
    for (int k = 0; k < 4; ++k) {
        std::array<Eigen::Vector3d, 4> y = x;
        y[k] = p;
        double eD = 0;
        const double D = det(y, eD);
        // how far the point's rounding can move it: ||p' - p||_2 <= sqrt(3) * delta (1.76 covers
        // sqrt(3) plus the rounding of the cross product and norm) times the opposite face's
        // doubled area
        const Eigen::Vector3d &u = x[(k + 1) % 4], &v = x[(k + 2) % 4], &w = x[(k + 3) % 4];
        eD += 1.76 * delta * (v - u).cross(w - u).norm();
        const double l = D / V;
        const double err = 1.01 * (eD + std::abs(l) * eV) / (std::abs(V) - eV) + 4 * eps;
        if (!std::isfinite(l) || !std::isfinite(err)) return 0;
        if (l + err < 0) return -1;
        if (l - err < 0) all_in = false;
        worst = std::max(worst, err);
        b[k] = l;
    }
    if (!all_in || worst > std::ldexp(1., -51)) return 0;
    return 1;
}

int orient(
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d)
{
    // Shewchuk's sign is that of det(a - d, b - d, c - d), the opposite of det(b - a, c - a, d -
    // a).
    return -int(utils::predicates::orient3d(a, b, c, d));
}

bool inside(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d)
{
    const int s = orient(a, b, c, d);
    if (s == 0) return false;
    return orient(p, b, c, d) * s >= 0 && orient(a, p, c, d) * s >= 0 &&
           orient(a, b, p, d) * s >= 0 && orient(a, b, c, p) * s >= 0;
}

Eigen::Vector4d barycentric(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d)
{
    // A backward stable solve: in a sliver the coordinates themselves are ill-conditioned, but
    // they put the point back where it was to rounding, which is what the maps need.
    Eigen::Matrix3d M;
    M << b - a, c - a, d - a;
    const Eigen::Vector3d l = M.fullPivLu().solve(p - a);
    if (!l.allFinite()) return Eigen::Vector4d::Constant(-std::numeric_limits<double>::infinity());
    return Eigen::Vector4d(1 - l.sum(), l[0], l[1], l[2]);
}

Outside outside_of(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d)
{
    Outside o;
    const int s = orient(a, b, c, d);
    if (s == 0) return {15, std::numeric_limits<double>::infinity()};
    const std::array<Eigen::Vector3d, 4> v = {{a, b, c, d}};
    for (int k = 0; k < 4; ++k) {
        std::array<Eigen::Vector3d, 4> w = v;
        w[k] = p;
        if (orient(w[0], w[1], w[2], w[3]) * s >= 0) continue;
        o.faces |= 1 << k;
        const Eigen::Vector3d &x = v[(k + 1) % 4], &y = v[(k + 2) % 4], &z = v[(k + 3) % 4];
        const Eigen::Vector3d n = (y - x).cross(z - x);
        const double l = n.norm();
        o.distance = std::max(
            o.distance,
            l > 0 ? std::abs(n.dot(p - x)) / l : std::numeric_limits<double>::infinity());
    }
    return o;
}

Eigen::Vector4d exact_barycentric(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d)
{
    // a rational of a NaN or an infinity is a floating point exception in GMP
    if (!(p.allFinite() && a.allFinite() && b.allFinite() && c.allFinite() && d.allFinite())) {
        return Eigen::Vector4d::Constant(-std::numeric_limits<double>::infinity());
    }
    using V = std::array<Q, 3>;
    const auto q = [](const Eigen::Vector3d& x) { return V{{Q(x[0]), Q(x[1]), Q(x[2])}}; };
    const auto vol = [](const V& w, const V& x, const V& y, const V& z) {
        const Q x0 = x[0] - w[0], x1 = x[1] - w[1], x2 = x[2] - w[2];
        const Q y0 = y[0] - w[0], y1 = y[1] - w[1], y2 = y[2] - w[2];
        const Q z0 = z[0] - w[0], z1 = z[1] - w[1], z2 = z[2] - w[2];
        return x0 * (y1 * z2 - y2 * z1) - x1 * (y0 * z2 - y2 * z0) + x2 * (y0 * z1 - y1 * z0);
    };
    const V P = q(p), A = q(a), B = q(b), C = q(c), D = q(d);
    const Q v = vol(A, B, C, D);
    if (v == Q(0.)) return Eigen::Vector4d::Constant(-std::numeric_limits<double>::infinity());
    return Eigen::Vector4d(
        (vol(P, B, C, D) / v).to_double(),
        (vol(A, P, C, D) / v).to_double(),
        (vol(A, B, P, D) / v).to_double(),
        (vol(A, B, C, P) / v).to_double());
}

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

std::set<Vid> vertices_of(const Tets& T)
{
    std::set<Vid> vs;
    for (const Tet& t : T) vs.insert(t.begin(), t.end());
    return vs;
}

/// The vertex every tet of T shares, if exactly one.
std::optional<Vid> common_vertex(const Tets& T)
{
    if (T.empty()) return std::nullopt;
    std::set<Vid> common(T[0].begin(), T[0].end());
    for (const Tet& t : T) {
        std::set<Vid> next;
        for (const Vid v : t) {
            if (common.count(v)) next.insert(v);
        }
        common = std::move(next);
    }
    if (common.empty()) return std::nullopt;
    return *common.begin();
}

} // namespace

std::optional<StarPatch> StarPatch::make(const Tets& T, const Positions& P, const QPositions* Qp)
{
    StarPatch S;
    S.m_T = T;
    S.m_P = P;
    if (Qp) {
        if (Qp->size() < P.size()) return std::nullopt;
        S.m_Q = *Qp;
        S.m_off.assign(P.size(), 0.);
        const auto verts = vertices_of(T);
        for (const Vid v : verts) {
            if (!P[v].allFinite()) {
                S.m_off_doubles = true;
                S.m_off[v] = kInf;
                continue;
            }
            if (S.m_Q[v] == to_q(P[v])) continue;
            S.m_off_doubles = true;
            double d = 0;
            for (int c = 0; c < 3; ++c) {
                const double e = std::abs((S.m_Q[v][c] - Q(P[v][c])).to_double());
                d = std::max(d, e + std::ldexp(e, -50) + 1e-300); // rounded up
            }
            S.m_off[v] = d;
        }
        if (S.m_off_doubles) {
            S.m_Pdd.resize(P.size());
            for (const Vid v : verts) {
                S.m_Pdd[v] = S.m_off[v] == 0 ? bounded::of(P[v]) : bounded::of(S.m_Q[v]);
            }
        }
    }
    const auto sign_of = [&](const Vid a, const Vid b, const Vid c, const Vid d) {
        if (!Qp || !S.m_off_doubles) return orient(P[a], P[b], P[c], P[d]);
        if (S.m_off[a] == 0 && S.m_off[b] == 0 && S.m_off[c] == 0 && S.m_off[d] == 0) {
            return orient(P[a], P[b], P[c], P[d]);
        }
        const int ds = bounded::orient(S.m_Pdd[a], S.m_Pdd[b], S.m_Pdd[c], S.m_Pdd[d]).sign();
        if (ds != 0) return ds;
        return qdet(S.m_Q[a], S.m_Q[b], S.m_Q[c], S.m_Q[d]).get_sign();
    };
    std::map<Tri, std::vector<Vid>> opp;
    for (const Tet& t : T) {
        for (int k = 0; k < 4; ++k) {
            Tri f = {{t[(k + 1) % 4], t[(k + 2) % 4], t[(k + 3) % 4]}};
            opp[sorted(f)].push_back(t[k]);
        }
    }
    int sign = 0;
    for (size_t k = 0; k < T.size(); ++k) {
        const Tet& t = T[k];
        const int o = sign_of(t[0], t[1], t[2], t[3]);
        if (o == 0 || (sign != 0 && o != sign)) return std::nullopt;
        sign = o;
        S.m_index.emplace_back(sorted(t), uint32_t(k));
    }
    std::sort(S.m_index.begin(), S.m_index.end());
    for (const auto& [f, o] : opp) {
        if (o.size() > 2) return std::nullopt;
        if (o.size() != 1) continue;
        S.m_F.push_back(f);
        Tri g = f;
        if (sign_of(f[0], f[1], f[2], o[0]) > 0) std::swap(g[1], g[2]);
        S.m_Fo.push_back(g);
        S.corners.push_back(P[g[0]]);
        if (Qp) {
            // the normal exactly, rounded: its direction right even for a face of a sliver
            const QPoint &a = S.m_Q[g[0]], &b = S.m_Q[g[1]], &c = S.m_Q[g[2]];
            const Q x1 = b[0] - a[0], y1 = b[1] - a[1], z1 = b[2] - a[2];
            const Q x2 = c[0] - a[0], y2 = c[1] - a[1], z2 = c[2] - a[2];
            S.normals.push_back(
                Eigen::Vector3d(
                    (y1 * z2 - z1 * y2).to_double(),
                    (z1 * x2 - x1 * z2).to_double(),
                    (x1 * y2 - y1 * x2).to_double()));
        } else {
            S.normals.push_back((P[g[1]] - P[g[0]]).cross(P[g[2]] - P[g[0]]));
        }
    }
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(kInf), hi = -lo;
    for (const Vid v : vertices_of(T)) {
        lo = lo.cwiseMin(P[v]);
        hi = hi.cwiseMax(P[v]);
    }
    S.m_scale = (hi - lo).norm();
    return S;
}

size_t StarPatch::bytes() const
{
    return sizeof(*this) + m_T.capacity() * sizeof(Tet) +
           (m_P.capacity() + normals.capacity() + corners.capacity()) * sizeof(Eigen::Vector3d) +
           m_Pdd.capacity() * sizeof(bounded::Point) +
           (m_F.capacity() + m_Fo.capacity()) * sizeof(Tri) +
           m_index.capacity() * sizeof(m_index[0]);
}

std::optional<Vid> StarPatch::boundary_apex() const
{
    const auto c = common_vertex(m_T);
    if (!c) return std::nullopt;
    for (const Tri& f : m_F) {
        if (contains(f, *c)) return c;
    }
    return std::nullopt;
}

std::optional<Vid> StarPatch::interior_apex() const
{
    const auto c = common_vertex(m_T);
    if (!c) return std::nullopt;
    for (const Tri& f : m_F) {
        if (contains(f, *c)) return std::nullopt;
    }
    return c;
}

bool StarPatch::sees_all(const Eigen::Vector3d& s) const
{
    if (!s.allFinite()) return false;
    if (has_exact()) return sees_all(to_q(s));
    for (const Tri& g : m_Fo) {
        if (orient(m_P[g[0]], m_P[g[1]], m_P[g[2]], s) >= 0) return false;
    }
    return true;
}

bool StarPatch::sees_all(const QPoint& s) const
{
    const bounded::Point sd = bounded::of(s);
    for (const Tri& g : m_Fo) {
        const int ds = bounded::orient(dd_exact(g[0]), dd_exact(g[1]), dd_exact(g[2]), sd).sign();
        if (ds > 0) return false;
        if (ds < 0) continue;
        if (qdet(exact(g[0]), exact(g[1]), exact(g[2]), s).get_sign() >= 0) return false;
    }
    return true;
}

bool StarPatch::set_centre(const Eigen::Vector3d& s)
{
    if (!sees_all(s)) return false;
    m_s = s;
    m_sq = to_q(s);
    m_sdd = bounded::of(s);
    m_centre_double = true;
    return true;
}

bool StarPatch::set_centre(const QPoint& s)
{
    if (!sees_all(s)) return false;
    m_sq = s;
    m_s = to_d(s);
    m_sdd = bounded::of(s);
    m_centre_double = to_q(m_s) == s;
    return true;
}

double StarPatch::conditioning() const
{
    const auto rel = [](const Eigen::Vector3d& a,
                        const Eigen::Vector3d& b,
                        const Eigen::Vector3d& c,
                        const Eigen::Vector3d& d) {
        const double v = (b - a).dot((c - a).cross(d - a));
        double l = 0;
        const std::array<const Eigen::Vector3d*, 4> p = {{&a, &b, &c, &d}};
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) l = std::max(l, (*p[i] - *p[j]).norm());
        }
        return l > 0 ? v / (l * l * l) : 0.;
    };
    double worst = kInf;
    int sign = 0;
    for (const Tet& t : m_T) {
        const double r = rel(m_P[t[0]], m_P[t[1]], m_P[t[2]], m_P[t[3]]);
        if (!(r != 0) || !std::isfinite(r)) return 0;
        const int s = r > 0 ? 1 : -1;
        if (sign != 0 && s != sign) return 0;
        sign = s;
        worst = std::min(worst, std::abs(r));
    }
    for (const Tri& g : m_Fo) {
        // the centre is inside: below each outward face
        const double r = -rel(m_P[g[0]], m_P[g[1]], m_P[g[2]], m_s);
        if (!(r > 0) || !std::isfinite(r)) return 0;
        worst = std::min(worst, r);
    }
    return worst;
}

double StarPatch::margin() const
{
    double m = kInf;
    for (size_t k = 0; k < normals.size(); ++k) {
        m = std::min(m, normals[k].dot(corners[k] - m_s) / normals[k].norm());
    }
    return m / m_scale;
}

StarPatch::ExactExit StarPatch::exit(const QPoint& x) const
{
    const QPoint& s = m_sq;
    const bounded::Point xd = bounded::of(x);
    std::vector<size_t> order;
    order.reserve(m_Fo.size());
    order.push_back(exit(to_d(x)).face);
    for (size_t k = 0; k < m_Fo.size(); ++k) {
        if (k != order[0]) order.push_back(k);
    }
    for (const size_t k : order) {
        const Tri& g = m_Fo[k];
        const bounded::Point ddA = dd_exact(g[0]), ddB = dd_exact(g[1]), ddC = dd_exact(g[2]);
        const int vs = bounded::orient(ddA, ddB, ddC, m_sdd).sign();
        if (vs != 0) {
            if (bounded::orient(xd, ddB, ddC, m_sdd).sign() * vs < 0 ||
                bounded::orient(ddA, xd, ddC, m_sdd).sign() * vs < 0 ||
                bounded::orient(ddA, ddB, xd, m_sdd).sign() * vs < 0) {
                continue;
            }
        }
        const QPoint A = exact(g[0]), B = exact(g[1]), C = exact(g[2]);
        const auto bary = q_barycentric(x, A, B, C, s);
        if (!bary) continue;
        const std::array<Q, 3> l = {{(*bary)[0], (*bary)[1], (*bary)[2]}};
        if (l[0].get_sign() < 0 || l[1].get_sign() < 0 || l[2].get_sign() < 0) continue;
        ExactExit out;
        out.face = k;
        out.t = l[0] + l[1] + l[2];
        const Tri& f = m_F[k];
        for (int i = 0; i < 3; ++i) {
            const int at = int(std::find(f.begin(), f.end(), g[i]) - f.begin());
            out.w[at] = out.t.get_sign() == 0 ? Q(1. / 3) : l[i] / out.t;
        }
        if (out.t.get_sign() == 0) out.w[2] = Q(1.) - out.w[0] - out.w[1];
        return out;
    }
    throw std::runtime_error("exit: a point out of the patch");
}

std::optional<StarPatch::Located> StarPatch::locate(const QPoint& y, std::optional<size_t> hint)
    const
{
    const auto l = locate_exact(y, hint);
    if (!l) return std::nullopt;
    Located out{l->first, Eigen::Vector4d::Zero()};
    for (int c = 0; c < 4; ++c) out.b[c] = l->second[c].to_double();
    return out;
}

std::optional<std::pair<size_t, std::array<Q, 4>>> StarPatch::locate_exact(
    const QPoint& y,
    std::optional<size_t> hint) const
{
    using Out = std::pair<size_t, std::array<Q, 4>>;
    const Eigen::Vector3d yd = to_d(y);
    // how far yd is from y, per coordinate (mpq_get_d truncates toward zero: <= 1 ulp)
    const double ey = std::ldexp(yd.cwiseAbs().maxCoeff(), -51) + 1e-300;
    const auto try_tet = [&](const size_t k) -> std::optional<Out> {
        const Tet& t = m_T[k];
        Eigen::Vector3d lo = m_P[t[0]], hi = lo;
        double ev = 0;
        for (int c = 0; c < 4; ++c) {
            lo = lo.cwiseMin(m_P[t[c]]);
            hi = hi.cwiseMax(m_P[t[c]]);
            if (!m_off.empty()) ev = std::max(ev, m_off[t[c]]);
        }
        // the exact tet's box is within ev of the doubles', y within ey of yd
        const double m = ey + ev;
        if (((yd.array() < lo.array() - m) || (yd.array() > hi.array() + m)).any())
            return std::nullopt;
        if (ev == 0) {
            Eigen::Vector4d fb;
            if (filtered_barycentric(m_P, t, yd, ey, fb) < 0) return std::nullopt;
        }
        const auto l = q_barycentric(y, exact(t[0]), exact(t[1]), exact(t[2]), exact(t[3]));
        if (!l) return std::nullopt;
        for (const Q& c : *l) {
            if (c.get_sign() < 0) return std::nullopt;
        }
        return Out{k, *l};
    };
    if (hint && *hint < m_T.size()) {
        if (auto l = try_tet(*hint)) return l;
    }
    for (size_t k = 0; k < m_T.size(); ++k) {
        if (hint && k == *hint) continue;
        if (auto l = try_tet(k)) return l;
    }
    return std::nullopt;
}

StarPatch::Exit StarPatch::exit(const Eigen::Vector3d& x, double* raw_min) const
{
    const Eigen::Vector3d d = x - m_s;
    Exit best{0, Eigen::Vector3d::Constant(1. / 3), 0};
    double best_min = -kInf;
    for (size_t k = 0; k < m_Fo.size(); ++k) {
        const Eigen::Vector3d& n = normals[k];
        const double den = n.dot(d);
        if (!(den > 0)) continue;
        const double lam = n.dot(corners[k] - m_s) / den;
        const Eigen::Vector3d q = m_s + lam * d;
        const Tri& g = m_Fo[k];
        const Eigen::Vector3d &a = m_P[g[0]], &b = m_P[g[1]], &c = m_P[g[2]];
        const double nn = n.squaredNorm();
        const double w0 = (b - q).cross(c - q).dot(n) / nn;
        const double w1 = (c - q).cross(a - q).dot(n) / nn;
        const Eigen::Vector3d w(w0, w1, 1 - w0 - w1);
        if (w.minCoeff() <= best_min) continue;
        best_min = w.minCoeff();
        // in the face's sorted corners
        const Tri& f = m_F[k];
        Eigen::Vector3d ws;
        for (int i = 0; i < 3; ++i) ws[int(std::find(f.begin(), f.end(), g[i]) - f.begin())] = w[i];
        ws = ws.cwiseMax(0.);
        ws /= ws.sum();
        best = {k, ws, lam > 0 ? 1 / lam : 0};
    }
    if (raw_min) *raw_min = best_min;
    return best;
}

StarPatch::Located StarPatch::locate(const Eigen::Vector3d& y, bool* exact) const
{
    if (exact) *exact = false;
    if (const auto l = locate_in(m_T, m_P, y, [](size_t) { return true; })) {
        if (exact) *exact = l->min_coordinate == 0;
        return {l->tet, l->b};
    }
    // further out than a rounding: the tet whose smallest coordinate is largest, exactly
    Located best{0, Eigen::Vector4d::Constant(0.25)};
    double best_min = -kInf;
    for (size_t k = 0; k < m_T.size(); ++k) {
        const auto& t = m_T[k];
        const Eigen::Vector4d b = barycentric(y, m_P[t[0]], m_P[t[1]], m_P[t[2]], m_P[t[3]]);
        if (b.minCoeff() > best_min) {
            best_min = b.minCoeff();
            best = {k, b};
        }
    }
    const auto& t = m_T[best.tet];
    best.b = exact_barycentric(y, m_P[t[0]], m_P[t[1]], m_P[t[2]], m_P[t[3]]).cwiseMax(0.);
    best.b /= best.b.sum();
    return best;
}

bounded::Point StarPatch::dd_exact(const Vid v) const
{
    if (!m_off_doubles || m_off[v] == 0) return bounded::of(m_P[v]);
    return m_Pdd[v];
}

bool StarPatch::same_position(const Vid v, const StarPatch& o) const
{
    const bool here = !has_exact() || m_off.empty() || m_off[v] == 0;
    const bool there = !o.has_exact() || o.m_off.empty() || o.m_off[v] == 0;
    if (here && there) return m_P[v] == o.m_P[v];
    if (here != there) return false; // one at its double, the other off it
    return m_Q[v] == o.m_Q[v];
}

bool StarPatch::same_centre(const StarPatch& o) const
{
    if (m_centre_double && o.m_centre_double) return m_s == o.m_s;
    if (m_centre_double != o.m_centre_double) return false;
    return m_sq == o.m_sq;
}

namespace {

/// The box of p, grown by its bounds (rounded outwards).
std::pair<Eigen::Vector3d, Eigen::Vector3d> dd_box(const bounded::Point& p)
{
    Eigen::Vector3d lo, hi;
    for (int d = 0; d < 3; ++d) {
        lo[d] = p[d].lower();
        hi[d] = p[d].upper();
    }
    return {lo, hi};
}

/// p's coordinates in the tet c, if the bounds prove p strictly inside it.
std::optional<std::array<bounded::Bounded, 4>> dd_inside(
    const bounded::Point& p,
    const std::array<bounded::Point, 4>& c)
{
    std::array<bounded::Bounded, 4> l;
    if (dd_where(p, c, &l) > 0) return l;
    return std::nullopt;
}

} // namespace

int dd_where(
    const bounded::Point& p,
    const std::array<bounded::Point, 4>& c,
    std::array<bounded::Bounded, 4>* l)
{
    // the edges from c[0], and from p where it replaces c[0]: the same differences orient()
    // takes, each computed once
    const std::array<bounded::Point, 4> e0 = {{p - c[0], c[1] - c[0], c[2] - c[0], c[3] - c[0]}};
    const std::array<bounded::Point, 3> ep = {{c[1] - p, c[2] - p, c[3] - p}};
    const bounded::Bounded V = bounded::det3(e0[1], e0[2], e0[3]);
    const int sv = V.sign();
    if (sv == 0) return 0;
    std::array<bounded::Bounded, 4> num;
    bool all_in = true;
    for (int k = 0; k < 4; ++k) {
        // orient() of the corners with p for c[k]
        if (k == 0) {
            num[k] = bounded::det3(ep[0], ep[1], ep[2]);
        } else {
            std::array<const bounded::Point*, 3> w = {{&e0[1], &e0[2], &e0[3]}};
            w[k - 1] = &e0[0];
            num[k] = bounded::det3(*w[0], *w[1], *w[2]);
        }
        const int s = num[k].sign();
        // one coordinate provably negative: out, whatever the others
        if (s == -sv) return -1;
        if (s != sv) all_in = false;
    }
    if (!all_in) return 0;
    if (l) {
        for (int k = 0; k < 4; ++k) {
            if (!bounded::divide(num[k], V, (*l)[k])) return 0;
        }
    }
    return 1;
}

int dd_may_hold(
    const bounded::Point& p,
    const std::array<bounded::Point, 4>& c,
    std::array<bounded::Bounded, 4>& l,
    int& undecided)
{
    // as dd_where(), the same differences, each computed once
    const std::array<bounded::Point, 4> e0 = {{p - c[0], c[1] - c[0], c[2] - c[0], c[3] - c[0]}};
    const std::array<bounded::Point, 3> ep = {{c[1] - p, c[2] - p, c[3] - p}};
    const bounded::Bounded V = bounded::det3(e0[1], e0[2], e0[3]);
    const int sv = V.sign();
    if (sv == 0) return 0;
    std::array<bounded::Bounded, 4> num;
    undecided = 0;
    for (int k = 0; k < 4; ++k) {
        if (k == 0) {
            num[k] = bounded::det3(ep[0], ep[1], ep[2]);
        } else {
            std::array<const bounded::Point*, 3> w = {{&e0[1], &e0[2], &e0[3]}};
            w[k - 1] = &e0[0];
            num[k] = bounded::det3(*w[0], *w[1], *w[2]);
        }
        const int s = num[k].sign();
        if (s == -sv) return -1;
        if (s != sv) undecided |= 1 << k;
    }
    for (int k = 0; k < 4; ++k) {
        if (!bounded::divide(num[k], V, l[k])) return 0;
    }
    return 1;
}

std::vector<StarPatch::DDExit> StarPatch::exit_dd(const bounded::Point& x, const bool strict_only)
    const
{
    const bounded::Point& s = m_sdd;
    Eigen::Vector3d xd;
    for (int d = 0; d < 3; ++d) xd[d] = x[d].v.hi;
    const size_t first = exit(xd).face;
    // Face k: nothing if its cone provably does not hold x; false if its formula cannot be
    // bounded; else x's exit there, and whether the cone provably holds x strictly inside.
    const auto try_face = [&](const size_t k, DDExit& out, bool& strict) -> std::optional<bool> {
        const Tri& g = m_Fo[k];
        const bounded::Point A = dd_exact(g[0]), B = dd_exact(g[1]), C = dd_exact(g[2]);
        const bounded::Bounded V = bounded::orient(A, B, C, s);
        const int sv = V.sign();
        if (sv == 0) return false;
        const std::array<bounded::Bounded, 3> num = {
            {bounded::orient(x, B, C, s),
             bounded::orient(A, x, C, s),
             bounded::orient(A, B, x, s)}};
        strict = true;
        for (int i = 0; i < 3; ++i) {
            const int si = num[i].sign();
            if (si == -sv) return std::nullopt;
            strict = strict && si == sv;
        }
        std::array<bounded::Bounded, 3> l;
        for (int i = 0; i < 3; ++i) {
            if (!bounded::divide(num[i], V, l[i])) return false;
        }
        out.face = k;
        out.t = l[0] + l[1] + l[2];
        const Tri& f = m_F[k];
        for (int i = 0; i < 3; ++i) {
            const int at = int(std::find(f.begin(), f.end(), g[i]) - f.begin());
            if (!bounded::divide(l[i], out.t, out.w[at])) return false;
        }
        return true;
    };
    // One pass, from the face the doubles point to: a face whose cone provably holds x strictly
    // inside is the only one (the cones' interiors are disjoint); else every face whose cone may
    // hold x, each by its own formula, in face order; none where one of their formulas cannot be
    // bounded.
    std::vector<DDExit> out;
    bool unbounded = false;
    const auto visit = [&](const size_t k) {
        DDExit e;
        bool strict = false;
        const auto r = try_face(k, e, strict);
        if (!r) return false;
        if (!*r) {
            unbounded = true;
            return false;
        }
        if (strict) {
            e.strict = true;
            out.assign(1, e);
            return true;
        }
        if (!unbounded && !strict_only) out.push_back(e);
        return false;
    };
    if (visit(first)) return out;
    for (size_t k = 0; k < m_Fo.size(); ++k) {
        if (k != first && visit(k)) return out;
    }
    if (unbounded || strict_only) return {};
    std::sort(out.begin(), out.end(), [](const DDExit& a, const DDExit& b) {
        return a.face < b.face;
    });
    return out;
}

bool StarPatch::box_meets(const size_t k, const Eigen::Vector3d& ylo, const Eigen::Vector3d& yhi)
    const
{
    const Tet& t = m_T[k];
    Eigen::Vector3d lo = m_P[t[0]], hi = lo;
    double ev = 0;
    for (int c = 0; c < 4; ++c) {
        lo = lo.cwiseMin(m_P[t[c]]);
        hi = hi.cwiseMax(m_P[t[c]]);
        if (!m_off.empty()) ev = std::max(ev, m_off[t[c]]);
    }
    const Eigen::Vector3d pad(
        bounded::up(ev + 2 * bounded::kU * std::max(std::abs(lo[0]), std::abs(hi[0]))),
        bounded::up(ev + 2 * bounded::kU * std::max(std::abs(lo[1]), std::abs(hi[1]))),
        bounded::up(ev + 2 * bounded::kU * std::max(std::abs(lo[2]), std::abs(hi[2]))));
    return !((yhi.array() < lo.array() - pad.array()) || (ylo.array() > hi.array() + pad.array()))
                .any();
}

std::vector<std::pair<size_t, std::array<bounded::Bounded, 4>>> StarPatch::locate_dd_all(
    const bounded::Point& y) const
{
    if (auto r = locate_dd(y)) return {*r};
    const auto [ylo, yhi] = dd_box(y);
    std::vector<std::pair<size_t, std::array<bounded::Bounded, 4>>> out;
    for (size_t k = 0; k < m_T.size(); ++k) {
        if (!box_meets(k, ylo, yhi)) continue;
        const Tet& t = m_T[k];
        const std::array<bounded::Point, 4> c = {
            {dd_exact(t[0]), dd_exact(t[1]), dd_exact(t[2]), dd_exact(t[3])}};
        std::array<bounded::Bounded, 4> l;
        int undecided = 0;
        const int w = dd_may_hold(y, c, l, undecided);
        if (w < 0) continue;
        if (w == 0) return {};
        out.emplace_back(k, l);
    }
    return out;
}

std::optional<std::pair<size_t, std::array<bounded::Bounded, 4>>> StarPatch::locate_dd(
    const bounded::Point& y) const
{
    const auto [ylo, yhi] = dd_box(y);
    Eigen::Vector3d yd;
    for (int d = 0; d < 3; ++d) yd[d] = y[d].v.hi;
    // whether y may be in tet k: in its exact box, padded outwards against rounding
    const auto near = [&](const size_t k) { return box_meets(k, ylo, yhi); };
    const auto try_tet =
        [&](const size_t k) -> std::optional<std::pair<size_t, std::array<bounded::Bounded, 4>>> {
        const Tet& t = m_T[k];
        const std::array<bounded::Point, 4> c = {
            {dd_exact(t[0]), dd_exact(t[1]), dd_exact(t[2]), dd_exact(t[3])}};
        if (auto l = dd_inside(y, c)) return std::make_pair(k, *l);
        return std::nullopt;
    };
    // the box filter first (a tet out of it holds no y, so it is not even tried later), then
    // the tets whose doubles hold yd before the others
    std::vector<size_t> later;
    for (size_t k = 0; k < m_T.size(); ++k) {
        if (!near(k)) continue;
        const Tet& t = m_T[k];
        if (outside_of(yd, m_P[t[0]], m_P[t[1]], m_P[t[2]], m_P[t[3]]).faces != 0) {
            later.push_back(k);
            continue;
        }
        if (auto r = try_tet(k)) return r;
    }
    for (const size_t k : later) {
        if (auto r = try_tet(k)) return r;
    }
    return std::nullopt;
}

std::optional<size_t> StarPatch::index_of(const Tet& t) const
{
    const Tet k = sorted(t);
    const auto it = std::lower_bound(
        m_index.begin(),
        m_index.end(),
        k,
        [](const std::pair<Tet, uint32_t>& a, const Tet& b) { return a.first < b; });
    if (it == m_index.end() || it->first != k) return std::nullopt;
    return size_t(it->second);
}

namespace {

/// max c.z subject to A z <= b, z >= 0, for b >= 0 (the origin is feasible): a dense tableau,
/// Bland's rule. Nothing if unbounded or out of iterations.
std::optional<Eigen::VectorXd>
simplex_max(const Eigen::VectorXd& c, const Eigen::MatrixXd& A, const Eigen::VectorXd& b)
{
    const int m = int(A.rows()), n = int(A.cols());
    Eigen::MatrixXd tab = Eigen::MatrixXd::Zero(m + 1, n + m + 1);
    tab.topLeftCorner(m, n) = A;
    tab.block(0, n, m, m) = Eigen::MatrixXd::Identity(m, m);
    tab.col(n + m).head(m) = b;
    tab.row(m).head(n) = -c.transpose();
    std::vector<int> basis(m);
    std::iota(basis.begin(), basis.end(), n);
    const double eps = 1e-12;
    for (int it = 0; it < 50 * (n + m); ++it) {
        int enter = -1;
        for (int j = 0; j < n + m; ++j) {
            if (tab(m, j) < -eps) {
                enter = j;
                break;
            }
        }
        if (enter < 0) {
            Eigen::VectorXd z = Eigen::VectorXd::Zero(n);
            for (int i = 0; i < m; ++i) {
                if (basis[i] < n) z[basis[i]] = tab(i, n + m);
            }
            return z;
        }
        int leave = -1;
        double best = kInf;
        for (int i = 0; i < m; ++i) {
            if (tab(i, enter) > eps) {
                const double r = tab(i, n + m) / tab(i, enter);
                if (r < best - eps || (r < best + eps && leave >= 0 && basis[i] < basis[leave])) {
                    best = r;
                    leave = i;
                }
            }
        }
        if (leave < 0) return std::nullopt;
        tab.row(leave) /= tab(leave, enter);
        for (int i = 0; i <= m; ++i) {
            if (i != leave && tab(i, enter) != 0) tab.row(i) -= tab(i, enter) * tab.row(leave);
        }
        basis[leave] = enter;
    }
    return std::nullopt;
}

} // namespace

std::optional<std::pair<Eigen::Vector3d, double>> chebyshev(
    const std::vector<Eigen::Vector3d>& N,
    const std::vector<double>& b,
    const Eigen::Vector3d& x0,
    const double L,
    const double t_max)
{
    const int m = int(N.size());
    double t0 = t_max;
    for (int i = 0; i < m; ++i) t0 = std::min(t0, b[i] - N[i].dot(x0));
    if (!std::isfinite(t0)) return std::nullopt;
    // z = (d+, d-, tau): x = x0 + d+ - d-, t = t0 + tau
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(m + 7, 7);
    Eigen::VectorXd rhs(m + 7);
    for (int i = 0; i < m; ++i) {
        A.block<1, 3>(i, 0) = N[i].transpose();
        A.block<1, 3>(i, 3) = -N[i].transpose();
        A(i, 6) = 1;
        rhs[i] = std::max(0., b[i] - N[i].dot(x0) - t0);
    }
    for (int k = 0; k < 6; ++k) {
        A(m + k, k) = 1;
        rhs[m + k] = L;
    }
    A(m + 6, 6) = 1;
    rhs[m + 6] = std::max(0., t_max - t0);
    Eigen::VectorXd c = Eigen::VectorXd::Zero(7);
    c[6] = 1;
    const auto z = simplex_max(c, A, rhs);
    if (!z) return std::nullopt;
    return std::make_pair(Eigen::Vector3d(x0 + z->head<3>() - z->segment<3>(3)), t0 + (*z)[6]);
}

std::optional<Eigen::Vector3d> kernel(const std::vector<const StarPatch*>& patches)
{
    std::vector<Eigen::Vector3d> N;
    std::vector<double> b;
    double scale = 0;
    Eigen::Vector3d x0 = Eigen::Vector3d::Zero();
    size_t nv = 0;
    for (const StarPatch* S : patches) {
        scale = std::max(scale, S->scale());
        for (size_t k = 0; k < S->normals.size(); ++k) {
            const double l = S->normals[k].norm();
            if (!(l > 1e-300) || !S->corners[k].allFinite()) return std::nullopt;
            N.push_back(S->normals[k] / l);
            b.push_back(N.back().dot(S->corners[k]));
        }
    }
    for (const Vid v : vertices_of(patches[0]->tets())) {
        x0 += patches[0]->positions()[v];
        ++nv;
    }
    x0 /= double(nv);
    const auto r = chebyshev(N, b, x0, scale, scale);
    if (!r || !(r->second > 0)) return std::nullopt;
    for (const StarPatch* S : patches) {
        if (!S->sees_all(r->first)) return std::nullopt;
    }
    return r->first;
}

std::optional<Eigen::Vector3d> apex_centre(const StarPatch& S)
{
    const auto c = S.boundary_apex();
    if (!c) return std::nullopt;
    std::vector<Eigen::Vector3d> N;
    for (size_t k = 0; k < S.faces().size(); ++k) {
        if (!contains(S.faces()[k], *c)) continue;
        const double l = S.normals[k].norm();
        if (!(l > 0)) return std::nullopt;
        N.push_back(S.normals[k] / l);
    }
    const auto r = chebyshev(N, std::vector<double>(N.size(), 0.), Eigen::Vector3d::Zero(), 1, 1);
    if (!r || !(r->second > 0)) return std::nullopt;
    const Eigen::Vector3d pc = S.positions()[*c];
    for (double eps = S.scale(); eps > std::ldexp(S.scale(), -60); eps /= 2) {
        const Eigen::Vector3d s = pc + eps * r->first;
        if (S.sees_all(s)) return s;
    }
    return std::nullopt;
}

std::optional<Eigen::Vector3d> centre_of(const StarPatch& S, bool* thin)
{
    if (thin) *thin = false;
    if (auto s = kernel({&S})) return s;
    if (thin) *thin = true;
    if (auto s = apex_centre(S)) return s;
    if (const auto a = S.interior_apex()) {
        if (S.sees_all(S.positions()[*a])) return S.positions()[*a];
    }
    return std::nullopt;
}

bool place_centre(StarPatch& S, bool* thin)
{
    if (const auto s = centre_of(S, thin)) {
        if (S.set_centre(*s)) return true;
    }
    if (thin) *thin = true;
    // the interior apex, exactly: every tet of a star positive exactly makes it see every face
    if (const auto a = S.interior_apex()) {
        if (S.set_centre(S.exact(*a))) return true;
    }
    // off a boundary apex c along a direction every face at c faces away from, in exact
    // arithmetic, as close to c as it takes
    const auto c = S.boundary_apex();
    if (!c) return false;
    std::vector<Eigen::Vector3d> N;
    for (size_t k = 0; k < S.faces().size(); ++k) {
        if (!contains(S.faces()[k], *c)) continue;
        const double l = S.normals[k].norm();
        if (!(l > 0) || !std::isfinite(l)) return false;
        N.push_back(S.normals[k] / l);
    }
    const auto r = chebyshev(N, std::vector<double>(N.size(), 0.), Eigen::Vector3d::Zero(), 1, 1);
    if (!r || !(r->second > 0)) return false;
    const QPoint pc = S.exact(*c);
    const QPoint d = to_q(r->first);
    Q eps(S.scale());
    const Q half(0.5);
    for (int k = 0; k <= 200; ++k, eps = eps * half) {
        QPoint s;
        for (int i = 0; i < 3; ++i) s[i] = pc[i] + eps * d[i];
        if (S.set_centre(s)) return true;
    }
    return false;
}

bool common_centre(StarPatch& a, StarPatch& b, const std::vector<Vid>& vertices)
{
    const auto both = [&](const QPoint& s) {
        if (!a.sees_all(s) || !b.sees_all(s)) return false;
        a.set_centre(s);
        b.set_centre(s);
        return true;
    };
    if (const auto s = kernel({&a, &b})) {
        if (both(to_q(*s))) return true;
    }
    if (both(a.exact_centre()) || both(b.exact_centre())) return true;
    // a vertex of both patches: the apex of either
    std::vector<Vid> cand;
    for (const Vid v : vertices) {
        if (std::find(cand.begin(), cand.end(), v) == cand.end()) cand.push_back(v);
    }
    for (const StarPatch* S : {&a, &b}) {
        for (const auto v : {S->interior_apex(), S->boundary_apex()}) {
            if (v && std::find(cand.begin(), cand.end(), *v) == cand.end()) cand.push_back(*v);
        }
    }
    const std::set<Vid> va = vertices_of(a.tets()), vb = vertices_of(b.tets());
    for (const Vid v : cand) {
        if (!va.count(v) || !vb.count(v)) continue;
        const QPoint pv = a.exact(v);
        if (!(pv == b.exact(v))) continue;
        if (both(pv)) return true;
        std::vector<Eigen::Vector3d> N;
        bool ok = true;
        for (const StarPatch* S : {&a, &b}) {
            for (size_t k = 0; k < S->faces().size(); ++k) {
                if (!contains(S->faces()[k], v)) continue;
                const double l = S->normals[k].norm();
                if (!(l > 0) || !std::isfinite(l)) ok = false;
                if (ok) N.push_back(S->normals[k] / l);
            }
        }
        if (!ok || N.empty()) continue;
        const auto r =
            chebyshev(N, std::vector<double>(N.size(), 0.), Eigen::Vector3d::Zero(), 1, 1);
        if (!r || !(r->second > 0)) continue;
        const QPoint d = to_q(r->first);
        Q eps(std::max(a.scale(), b.scale()));
        const Q half(0.5);
        for (int k = 0; k <= 200; ++k, eps = eps * half) {
            QPoint s;
            for (int i = 0; i < 3; ++i) s[i] = pv[i] + eps * d[i];
            if (both(s)) return true;
        }
    }
    return false;
}

namespace {

/// Tutte's embedding: `fixed` vertices where given, every other at the mean of its neighbours.
std::map<Vid, Eigen::Vector2d> tutte(
    const std::set<Vid>& verts,
    const std::set<std::array<Vid, 2>>& edges,
    const std::map<Vid, Eigen::Vector2d>& fixed)
{
    std::map<Vid, std::set<Vid>> nb;
    for (const auto& e : edges) {
        nb[e[0]].insert(e[1]);
        nb[e[1]].insert(e[0]);
    }
    std::vector<Vid> free;
    std::map<Vid, int> fx;
    for (const Vid v : verts) {
        if (!fixed.count(v)) {
            fx[v] = int(free.size());
            free.push_back(v);
        }
    }
    std::map<Vid, Eigen::Vector2d> out = fixed;
    if (free.empty()) return out;
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(int(free.size()), int(free.size()));
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(int(free.size()), 2);
    for (const Vid v : free) {
        const int r = fx[v];
        A(r, r) = double(nb[v].size());
        for (const Vid u : nb[v]) {
            if (fx.count(u)) {
                A(r, fx[u]) -= 1;
            } else {
                B.row(r) += fixed.at(u).transpose();
            }
        }
    }
    const Eigen::MatrixXd X = A.partialPivLu().solve(B);
    for (const Vid v : free) out[v] = X.row(fx[v]).transpose();
    return out;
}

/// Heights making the triangles `F` of a planar layout one convex surface (Maxwell-Cremona,
/// from a unit stress on every edge): each face's plane differs from its neighbour's by the
/// edge's perpendicular. Nothing if the heights disagree.
std::optional<std::map<Vid, double>> lift(
    const std::vector<Tri>& F,
    const std::map<Vid, Eigen::Vector2d>& P2)
{
    if (F.empty()) return std::nullopt;
    std::map<std::array<Vid, 2>, std::vector<size_t>> ef;
    for (size_t k = 0; k < F.size(); ++k) {
        for (int i = 0; i < 3; ++i) {
            Vid a = F[k][i], b = F[k][(i + 1) % 3];
            if (a > b) std::swap(a, b);
            ef[{{a, b}}].push_back(k);
        }
    }
    std::vector<std::optional<std::pair<Eigen::Vector2d, double>>> plane(F.size());
    plane[0] = std::make_pair(Eigen::Vector2d::Zero(), 0.);
    std::vector<size_t> todo = {0};
    while (!todo.empty()) {
        const size_t k = todo.back();
        todo.pop_back();
        const auto [a, d] = *plane[k];
        for (int i = 0; i < 3; ++i) {
            const Vid u = F[k][i], v = F[k][(i + 1) % 3];
            for (const size_t g : ef[{{std::min(u, v), std::max(u, v)}}]) {
                if (plane[g]) continue;
                Vid t = 0;
                for (const Vid x : F[g]) {
                    if (x != u && x != v) t = x;
                }
                const Eigen::Vector2d e = P2.at(v) - P2.at(u);
                Eigen::Vector2d perp(-e.y(), e.x());
                if (perp.dot(P2.at(t) - P2.at(u)) < 0) perp = -perp;
                const Eigen::Vector2d bb = a + perp;
                plane[g] = std::make_pair(bb, d + (a - bb).dot(P2.at(u)));
                todo.push_back(g);
            }
        }
    }
    std::map<Vid, double> z;
    for (size_t k = 0; k < F.size(); ++k) {
        if (!plane[k]) return std::nullopt;
        for (const Vid v : F[k]) {
            const double h = plane[k]->first.dot(P2.at(v)) + plane[k]->second;
            const auto it = z.find(v);
            if (it != z.end() && std::abs(it->second - h) > 1e-6 * (1 + std::abs(h))) {
                return std::nullopt;
            }
            z[v] = h;
        }
    }
    return z;
}

/// The size of the patch of T in P, to scale constructions to.
double size_of(const Tets& T, const Positions& P)
{
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(kInf), hi = -lo;
    for (const Vid v : vertices_of(T)) {
        if (v >= P.size() || !P[v].allFinite()) continue;
        lo = lo.cwiseMin(P[v]);
        hi = hi.cwiseMax(P[v]);
    }
    const double s = (hi - lo).norm();
    return std::isfinite(s) && s > 0 ? s : 1.;
}

/// The link triangles of apex c, oriented alike (each traverses a shared edge the other way
/// round its neighbour), and as a whole the way most real tets are: positive with c in front.
std::vector<Tri> oriented_link(const Tets& T, const Positions& P, const Vid c)
{
    const Eigen::Vector3d pc = P[c];
    std::vector<Tri> L;
    for (const Tet& t : T) {
        Tri f;
        int k = 0;
        for (const Vid v : t) {
            if (v != c) f[k++] = v;
        }
        L.push_back(f);
    }
    std::map<std::array<Vid, 2>, std::vector<size_t>> ef;
    for (size_t k = 0; k < L.size(); ++k) {
        for (int i = 0; i < 3; ++i) {
            const Vid a = L[k][i], b = L[k][(i + 1) % 3];
            ef[{{std::min(a, b), std::max(a, b)}}].push_back(k);
        }
    }
    std::vector<std::optional<Tri>> out(L.size());
    for (size_t s0 = 0; s0 < L.size(); ++s0) {
        if (out[s0]) continue;
        out[s0] = L[s0];
        std::vector<size_t> todo = {s0};
        while (!todo.empty()) {
            const size_t k = todo.back();
            todo.pop_back();
            const Tri f = *out[k];
            for (int i = 0; i < 3; ++i) {
                const Vid a = f[i], b = f[(i + 1) % 3];
                for (const size_t k2 : ef[{{std::min(a, b), std::max(a, b)}}]) {
                    if (k2 == k || out[k2]) continue;
                    Tri g = L[k2];
                    const int ia = int(std::find(g.begin(), g.end(), a) - g.begin());
                    const int ib = int(std::find(g.begin(), g.end(), b) - g.begin());
                    if ((ib + 1) % 3 != ia) std::swap(g[0], g[1]);
                    out[k2] = g;
                    todo.push_back(k2);
                }
            }
        }
    }
    std::vector<Tri> res;
    double agree = 0;
    for (const auto& f : out) {
        res.push_back(*f);
        const double det = (P[(*f)[0]] - pc).dot((P[(*f)[1]] - pc).cross(P[(*f)[2]] - pc));
        agree += det > 0 ? 1 : (det < 0 ? -1 : 0);
    }
    if (agree < 0) {
        for (Tri& f : res) std::swap(f[0], f[1]);
    }
    return res;
}

double orient2(const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Eigen::Vector2d& c)
{
    return (b - a).x() * (c - a).y() - (b - a).y() * (c - a).x();
}

/// L-BFGS, the line search refusing steps `valid` rejects: minimises f from x.
void lbfgs(
    Eigen::VectorXd& x,
    const std::function<double(const Eigen::VectorXd&, Eigen::VectorXd*)>& f,
    const std::function<bool(const Eigen::VectorXd&)>& valid,
    const std::function<double(const Eigen::VectorXd&, const Eigen::VectorXd&)>& first_step,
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
        double t = first_step(x, d);
        Eigen::VectorXd xn;
        double En = kInf;
        while (t > 1e-20) {
            xn = x + t * d;
            if (valid(xn)) {
                En = f(xn, nullptr);
                if (En <= E + 1e-4 * t * g.dot(d)) break;
            }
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

} // namespace

std::optional<Positions> spherical(const Tets& T, const Positions& P, const double fat)
{
    const auto c_opt = common_vertex(T);
    if (!c_opt) return std::nullopt;
    const Vid c = *c_opt;
    const auto B = boundary(T);
    if (!B) return std::nullopt;
    if (std::none_of(B->begin(), B->end(), [c](const Tri& f) { return contains(f, c); })) {
        return std::nullopt;
    }
    const Eigen::Vector3d pc = P[c];
    const std::vector<Tri> L = oriented_link(T, P, c);
    std::vector<Vid> vs;
    for (const Vid v : vertices_of(T)) {
        if (v != c) vs.push_back(v);
    }
    std::map<Vid, int> ix;
    for (size_t k = 0; k < vs.size(); ++k) ix[vs[k]] = int(k);
    const int n = int(vs.size());
    // the directed outline: link edges on one triangle, the triangle on their left
    std::map<std::array<Vid, 2>, int> cnt;
    for (const Tri& f : L) {
        for (int i = 0; i < 3; ++i) {
            const Vid a = f[i], b = f[(i + 1) % 3];
            ++cnt[{{std::min(a, b), std::max(a, b)}}];
        }
    }
    std::vector<std::pair<Vid, Vid>> out;
    for (const Tri& f : L) {
        for (int i = 0; i < 3; ++i) {
            const Vid a = f[i], b = f[(i + 1) % 3];
            if (cnt[{{std::min(a, b), std::max(a, b)}}] == 1) out.emplace_back(a, b);
        }
    }
    std::map<Vid, Vid> nxt;
    for (const auto& [a, b] : out) {
        if (!nxt.emplace(a, b).second) return std::nullopt;
    }
    if (out.empty()) return std::nullopt;
    std::vector<Vid> loop = {out[0].first};
    while (true) {
        const auto it = nxt.find(loop.back());
        if (it == nxt.end()) return std::nullopt;
        if (it->second == loop[0]) break;
        loop.push_back(it->second);
        if (loop.size() > out.size()) return std::nullopt;
    }
    if (loop.size() != out.size()) return std::nullopt;

    std::vector<Eigen::Vector3d> X(n), U(n);
    std::vector<double> rho(n);
    for (int k = 0; k < n; ++k) {
        X[k] = P[vs[k]] - pc;
        rho[k] = X[k].norm();
        if (!(rho[k] > 0)) return std::nullopt;
        U[k] = X[k] / rho[k];
    }
    // d: the least violated inward direction of the faces at c
    std::vector<Eigen::Vector3d> Nat;
    for (const auto& [a, b] : out) {
        const Eigen::Vector3d nin = (P[a] - pc).cross(P[b] - pc);
        const double l = nin.norm();
        if (!(l > 0)) return std::nullopt;
        Nat.push_back(-nin / l);
    }
    Eigen::Vector3d d = Eigen::Vector3d::Zero();
    if (const auto r =
            chebyshev(Nat, std::vector<double>(Nat.size(), 0.), Eigen::Vector3d::Zero(), 1, 1)) {
        d = r->first;
    }
    if (!(d.norm() > 1e-9)) {
        for (const auto& u : U) d += u;
    }
    if (!(d.norm() > 1e-12)) return std::nullopt;
    d.normalize();
    const Eigen::Vector3d h =
        std::abs(d.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
    const Eigen::Vector3d e1 = d.cross(h).normalized(), e2 = d.cross(e1);

    // Tutte start: the outline on a circle, spaced by the angles between real directions
    std::vector<double> s(loop.size() + 1, 0.), angles;
    for (size_t k = 0; k < loop.size(); ++k) {
        const double ang =
            std::acos(std::clamp(U[ix[loop[k]]].dot(U[ix[loop[(k + 1) % loop.size()]]]), -1., 1.));
        s[k + 1] = s[k] + ang + 1e-3;
        angles.push_back(std::acos(std::clamp(U[ix[loop[k]]].dot(d), -1., 1.)));
    }
    std::nth_element(angles.begin(), angles.begin() + long(angles.size() / 2), angles.end());
    const double rad = std::tan(std::clamp(angles[angles.size() / 2], 0.3, 1.1));
    std::map<Vid, Eigen::Vector2d> fixed;
    for (size_t k = 0; k < loop.size(); ++k) {
        const double th = 2 * M_PI * s[k] / s.back();
        fixed[loop[k]] = rad * Eigen::Vector2d(std::cos(th), std::sin(th));
    }
    std::set<std::array<Vid, 2>> edges;
    for (const Tri& f : L) {
        for (int i = 0; i < 3; ++i) {
            const Vid a = f[i], b = f[(i + 1) % 3];
            edges.insert({{std::min(a, b), std::max(a, b)}});
        }
    }
    const auto p2 = tutte(std::set<Vid>(vs.begin(), vs.end()), edges, fixed);
    // layout vertices: 0..n-1 the link's, n the origin
    std::vector<Eigen::Vector2d> x(n + 1, Eigen::Vector2d::Zero());
    for (int k = 0; k < n; ++k) x[k] = p2.at(vs[k]);
    bool all_negative = true;
    for (const Tri& f : L)
        all_negative = all_negative && orient2(x[ix[f[0]]], x[ix[f[1]]], x[ix[f[2]]]) < 0;
    if (all_negative) {
        for (auto& p : x) p.y() = -p.y();
    }
    // targets: the real spherical (chordal) link triangles, slivers opened to `fat`
    std::vector<double> vol(L.size());
    double vol_sum = 0;
    for (size_t k = 0; k < L.size(); ++k) {
        const auto& f = L[k];
        vol[k] = std::abs(X[ix[f[0]]].dot(X[ix[f[1]]].cross(X[ix[f[2]]])));
        vol_sum += vol[k];
    }
    std::vector<SlimElement> elements;
    for (size_t k = 0; k < L.size(); ++k) {
        const auto& f = L[k];
        const Eigen::Vector3d a = U[ix[f[0]]], b = U[ix[f[1]]], e = U[ix[f[2]]];
        const Eigen::Vector3d u = b - a, v = e - a;
        const double lu = u.norm();
        if (!(lu > 0)) return std::nullopt;
        const Eigen::Vector3d xu = u / lu;
        const double vx = v.dot(xu);
        double ly = (v - vx * xu).norm();
        const double longest = std::max({lu, v.norm(), (e - b).norm()});
        ly = std::max(ly, fat * longest);
        const double w = 0.5 * (vol_sum > 0 ? vol[k] / vol_sum : 0) + 0.5 / double(L.size());
        elements.push_back(slim_element(
            {{ix[f[0]], ix[f[1]], ix[f[2]]}},
            Eigen::Vector2d(0, 0),
            Eigen::Vector2d(lu, 0),
            Eigen::Vector2d(vx, ly),
            w));
    }
    for (const auto& [a, b] : out) {
        elements.push_back(
            slim_element({{n, ix[a], ix[b]}}, x[n], x[ix[a]], x[ix[b]], 1e-2 / double(out.size())));
    }
    if (!std::isfinite(slim_energy(x, elements))) return std::nullopt; // the start is not valid
    std::vector<char> fixed_flags(n + 1, 0);
    fixed_flags[n] = 1;
    slim(x, fixed_flags, elements, 200);

    // 3D polish: z = (gnomonic p, log radius) per vertex, symmetric Dirichlet of the tets
    std::vector<Eigen::Matrix3d> Rinv;
    std::vector<double> w3;
    std::vector<std::array<int, 3>> LI;
    bool polish = true;
    for (size_t k = 0; k < L.size(); ++k) {
        const auto& f = L[k];
        LI.push_back({{ix[f[0]], ix[f[1]], ix[f[2]]}});
        Eigen::Vector3d A = X[LI[k][0]], Bv = X[LI[k][1]], C = X[LI[k][2]];
        Eigen::Vector3d nrm = (Bv - A).cross(C - A);
        if (!(A.dot(Bv.cross(C)) > 0) || !(nrm.norm() > 0)) {
            polish = false;
            break;
        }
        nrm.normalize();
        const double hgt = A.dot(nrm);
        const double longest = std::max(
            {A.norm(), Bv.norm(), C.norm(), (Bv - A).norm(), (C - A).norm(), (C - Bv).norm()});
        const Eigen::Vector3d lift = std::max(fat * longest - hgt, 0.) * nrm;
        Eigen::Matrix3d R;
        R << A + lift, Bv + lift, C + lift;
        Rinv.push_back(R.inverse());
        w3.push_back(0.5 * (vol_sum > 0 ? vol[k] / vol_sum : 0) + 0.5 / double(L.size()));
    }
    const auto lifted = [&](const Eigen::VectorXd& z,
                            std::vector<Eigen::Vector3d>& Y,
                            std::vector<Eigen::Vector3d>& Uq,
                            std::vector<double>& nw) {
        Y.resize(n);
        Uq.resize(n);
        nw.resize(n);
        for (int k = 0; k < n; ++k) {
            const Eigen::Vector3d Wv = z[3 * k] * e1 + z[3 * k + 1] * e2 + d;
            nw[k] = Wv.norm();
            Uq[k] = Wv / nw[k];
            Y[k] = rho[k] * std::exp(z[3 * k + 2]) * Uq[k];
        }
    };
    const auto valid2d = [&](const Eigen::VectorXd& z) {
        const auto p = [&](int k) { return Eigen::Vector2d(z[3 * k], z[3 * k + 1]); };
        for (const auto& t : LI) {
            if (!(orient2(p(t[0]), p(t[1]), p(t[2])) > 0)) return false;
        }
        for (const auto& [a, b] : out) {
            if (!(orient2(Eigen::Vector2d::Zero(), p(ix[a]), p(ix[b])) > 0)) return false;
        }
        return true;
    };
    std::vector<SlimElement> fan(elements.end() - long(out.size()), elements.end());
    Eigen::VectorXd z(3 * n);
    for (int k = 0; k < n; ++k) {
        z[3 * k] = x[k].x();
        z[3 * k + 1] = x[k].y();
        z[3 * k + 2] = 0;
    }
    if (polish && valid2d(z)) {
        const auto energy = [&](const Eigen::VectorXd& zz, Eigen::VectorXd* g) -> double {
            std::vector<Eigen::Vector3d> Y, Uq;
            std::vector<double> nw;
            lifted(zz, Y, Uq, nw);
            double E = 0;
            std::vector<Eigen::Vector3d> gY(n, Eigen::Vector3d::Zero());
            for (size_t k = 0; k < LI.size(); ++k) {
                Eigen::Matrix3d E3;
                E3 << Y[LI[k][0]], Y[LI[k][1]], Y[LI[k][2]];
                const Eigen::Matrix3d J = E3 * Rinv[k];
                if (!(J.determinant() > 0)) return kInf;
                const Eigen::Matrix3d Ji = J.inverse();
                E += w3[k] * (J.squaredNorm() + Ji.squaredNorm());
                if (g) {
                    const Eigen::Matrix3d dJ =
                        w3[k] * (2 * J - 2 * Ji.transpose() * Ji * Ji.transpose());
                    const Eigen::Matrix3d dE3 = dJ * Rinv[k].transpose();
                    for (int c3 = 0; c3 < 3; ++c3) gY[LI[k][c3]] += dE3.col(c3);
                }
            }
            // the fan scaffold, in the gnomonic plane
            std::vector<Eigen::Vector2d> xp(n + 1, Eigen::Vector2d::Zero());
            for (int k = 0; k < n; ++k) xp[k] = Eigen::Vector2d(zz[3 * k], zz[3 * k + 1]);
            std::vector<Eigen::Vector2d> gp(n + 1, Eigen::Vector2d::Zero());
            for (const SlimElement& e : fan) {
                Eigen::Matrix2d Xe;
                Xe << xp[e.v[1]] - xp[e.v[0]], xp[e.v[2]] - xp[e.v[0]];
                const Eigen::Matrix2d J = Xe * e.rest_inv;
                const double dt = J.determinant();
                if (!(dt > 0)) return kInf;
                const double fro = J.squaredNorm();
                E += e.weight * fro * (1 + 1 / (dt * dt));
                if (g) {
                    Eigen::Matrix2d cof;
                    cof << J(1, 1), -J(1, 0), -J(0, 1), J(0, 0);
                    const Eigen::Matrix2d dJ =
                        e.weight * (2 * J * (1 + 1 / (dt * dt)) - 2 * fro / (dt * dt * dt) * cof);
                    const Eigen::Matrix2d G = dJ * e.rest_inv.transpose();
                    gp[e.v[1]] += G.col(0);
                    gp[e.v[2]] += G.col(1);
                    gp[e.v[0]] -= G.col(0) + G.col(1);
                }
            }
            if (g) {
                g->setZero(3 * n);
                for (int k = 0; k < n; ++k) {
                    const double rr = rho[k] * std::exp(zz[3 * k + 2]);
                    (*g)[3 * k + 2] = gY[k].dot(Y[k]);
                    const Eigen::Vector3d gU = gY[k] * rr;
                    const Eigen::Vector3d gW = (gU - gU.dot(Uq[k]) * Uq[k]) / nw[k];
                    (*g)[3 * k] = gW.dot(e1) + gp[k].x();
                    (*g)[3 * k + 1] = gW.dot(e2) + gp[k].y();
                }
            }
            return E;
        };
        const auto first_step = [](const Eigen::VectorXd& zz, const Eigen::VectorXd& dd) {
            double mx = 1e-3, md = 0;
            for (int k = 0; k < zz.size(); k += 3) {
                mx = std::max({mx, std::abs(zz[k]), std::abs(zz[k + 1])});
            }
            md = dd.cwiseAbs().maxCoeff();
            return std::min(1., 0.25 * mx / std::max(md, 1e-300));
        };
        Eigen::VectorXd z0 = z;
        lbfgs(z, energy, valid2d, first_step, 2000);
        if (!valid2d(z)) z = z0;
    }
    std::vector<Eigen::Vector3d> Y, Uq;
    std::vector<double> nw;
    lifted(z, Y, Uq, nw);
    Positions out_P = P;
    for (int k = 0; k < n; ++k) out_P[vs[k]] = pc + Y[k];
    return out_P;
}

std::optional<Positions> bowl(const Tets& T, const Positions& P)
{
    const auto c_opt = common_vertex(T);
    const auto B = boundary(T);
    if (!c_opt || !B) return std::nullopt;
    const Vid c = *c_opt;
    std::vector<Tri> D;
    for (const Tri& f : *B) {
        if (!contains(f, c)) D.push_back(f);
    }
    const auto cyc = disk_cycle(Faces(D.begin(), D.end()));
    if (!cyc || cyc->empty()) return std::nullopt;
    std::set<Vid> vs;
    std::set<std::array<Vid, 2>> edges;
    for (const Tri& f : D) {
        for (int i = 0; i < 3; ++i) {
            vs.insert(f[i]);
            const Vid a = f[i], b = f[(i + 1) % 3];
            edges.insert({{std::min(a, b), std::max(a, b)}});
        }
    }
    std::map<Vid, Eigen::Vector2d> fixed;
    for (size_t k = 0; k < cyc->size(); ++k) {
        const double th = 2 * M_PI * double(k) / double(cyc->size());
        fixed[(*cyc)[k]] = Eigen::Vector2d(std::cos(th), std::sin(th));
    }
    const auto P2 = tutte(vs, edges, fixed);
    const auto z = lift(D, P2);
    if (!z) return std::nullopt;
    double zmin = kInf, zmax = -kInf;
    for (const auto& [v, h] : *z) {
        zmin = std::min(zmin, h);
        zmax = std::max(zmax, h);
    }
    // every face plane's height above the centre, then above the bowl's rim
    double top = -kInf;
    for (const Tri& f : D) {
        Eigen::Matrix3d M;
        Eigen::Vector3d r;
        for (int i = 0; i < 3; ++i) {
            M.row(i) << P2.at(f[i]).x(), P2.at(f[i]).y(), 1;
            r[i] = z->at(f[i]);
        }
        top = std::max(top, M.partialPivLu().solve(r)[2]);
    }
    const double H = top + (zmax - zmin) + 1.0;
    const double scale = size_of(T, P) / 2;
    Positions out = P;
    for (const Vid v : vs) out[v] = scale * Eigen::Vector3d(P2.at(v).x(), P2.at(v).y(), z->at(v));
    out[c] = scale * Eigen::Vector3d(0, 0, H);
    return out;
}

std::optional<Positions> convex(const Tets& T, const Positions& P)
{
    const auto B = boundary(T);
    if (!B || B->size() < 4) return std::nullopt;
    std::vector<Tri> F(B->begin(), B->end());
    std::set<Vid> vs;
    std::set<std::array<Vid, 2>> edges;
    for (const Tri& f : F) {
        for (int i = 0; i < 3; ++i) {
            vs.insert(f[i]);
            const Vid a = f[i], b = f[(i + 1) % 3];
            edges.insert({{std::min(a, b), std::max(a, b)}});
        }
    }
    const Tri f0 = F[0];
    const std::map<Vid, Eigen::Vector2d> fixed = {
        {f0[0], Eigen::Vector2d(0, 0)},
        {f0[1], Eigen::Vector2d(1, 0)},
        {f0[2], Eigen::Vector2d(0, 1)}};
    const auto P2 = tutte(vs, edges, fixed);
    const std::vector<Tri> rest(F.begin() + 1, F.end());
    const auto z = lift(rest, P2);
    if (!z) return std::nullopt;
    const double scale = size_of(T, P);
    Positions out = P;
    for (const Vid v : vs) {
        if (!z->count(v)) return std::nullopt;
        out[v] = scale * Eigen::Vector3d(P2.at(v).x(), P2.at(v).y(), z->at(v));
    }
    std::set<Vid> inner;
    for (const Vid v : vertices_of(T)) {
        if (!vs.count(v)) inner.insert(v);
    }
    if (inner.size() > 1) return std::nullopt;
    if (inner.size() == 1) {
        Eigen::Vector3d m = Eigen::Vector3d::Zero();
        for (const Vid v : vs) m += out[v];
        out[*inner.begin()] = m / double(vs.size());
    }
    return out;
}

} // namespace wmtk::components::tracking::volume
