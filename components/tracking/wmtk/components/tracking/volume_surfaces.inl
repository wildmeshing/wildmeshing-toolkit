// Part of VolumeMap.cpp, included by it at its end, inside namespace wmtk::components::tracking
// (one translation unit, as before the move): surfaces through the volume map
// (VolumeMap::surfaces_to_output, surfaces_to_input).

// ------------------------------------------------------------------ surfaces

namespace {

/// Whether a, b, c are on one line, exactly (double -> bounded DD -> GCD-free mpz).
bool collinear(const QPoint& a, const QPoint& b, const QPoint& c)
{
    constexpr double eps = std::numeric_limits<double>::epsilon();
    const Eigen::Vector3d ad = to_d(a), bd = to_d(b), cd = to_d(c);
    const Eigen::Vector3d ab = bd - ad, ac = cd - ad;
    const double abn = ab.norm(), acn = ac.norm();
    const double M =
        std::max({ad.cwiseAbs().maxCoeff(), bd.cwiseAbs().maxCoeff(), cd.cwiseAbs().maxCoeff()});
    const double cerr = 32.0 * eps * (abn * acn + M * (abn + acn)) + 1e-290;
    if (ab.cross(ac).cwiseAbs().maxCoeff() > cerr) return false;

    const bounded::Point da = bounded::of(a), db = bounded::of(b), dc = bounded::of(c);
    const bounded::Point dab = db - da, dac = dc - da;
    if ((dab[1] * dac[2] - dab[2] * dac[1]).sign() != 0 ||
        (dab[2] * dac[0] - dab[0] * dac[2]).sign() != 0 ||
        (dab[0] * dac[1] - dab[1] * dac[0]).sign() != 0) {
        return false;
    }

    struct CollinScratch
    {
        mpz_t u[3], v[3], lhs, rhs, tmp;
        CollinScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_init(u[k]);
                mpz_init(v[k]);
            }
            mpz_init(lhs);
            mpz_init(rhs);
            mpz_init(tmp);
        }
        ~CollinScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_clear(u[k]);
                mpz_clear(v[k]);
            }
            mpz_clear(lhs);
            mpz_clear(rhs);
            mpz_clear(tmp);
        }
    };
    thread_local CollinScratch sc;
    for (int k = 0; k < 3; ++k) {
        mpz_mul(sc.u[k], mpq_numref(b[k].value), mpq_denref(a[k].value));
        mpz_submul(sc.u[k], mpq_numref(a[k].value), mpq_denref(b[k].value));
        mpz_mul(sc.v[k], mpq_numref(c[k].value), mpq_denref(a[k].value));
        mpz_submul(sc.v[k], mpq_numref(a[k].value), mpq_denref(c[k].value));
    }
    constexpr int pairs[3][2] = {{1, 2}, {2, 0}, {0, 1}};
    for (const auto& pr : pairs) {
        const int i = pr[0], j = pr[1];
        mpz_mul(sc.lhs, sc.u[i], sc.v[j]);
        mpz_mul(sc.tmp, mpq_denref(b[j].value), mpq_denref(c[i].value));
        mpz_mul(sc.lhs, sc.lhs, sc.tmp);
        mpz_mul(sc.rhs, sc.u[j], sc.v[i]);
        mpz_mul(sc.tmp, mpq_denref(b[i].value), mpq_denref(c[j].value));
        mpz_mul(sc.rhs, sc.rhs, sc.tmp);
        if (mpz_cmp(sc.lhs, sc.rhs) != 0) return false;
    }
    return true;
}

/// Rigorous GCD-free upper bound on |a - b| as a double (valid even down to 2^-1000).
double mpz_diff_upper(const Rat& a, const Rat& b)
{
    if (mpq_equal(a.value, b.value)) return 0.0;
    struct DiffScratch
    {
        mpz_t num, den;
        DiffScratch()
        {
            mpz_init(num);
            mpz_init(den);
        }
        ~DiffScratch()
        {
            mpz_clear(num);
            mpz_clear(den);
        }
    };
    thread_local DiffScratch sc;
    mpz_mul(sc.num, mpq_numref(a.value), mpq_denref(b.value));
    mpz_submul(sc.num, mpq_numref(b.value), mpq_denref(a.value));
    if (mpz_sgn(sc.num) == 0) return 0.0;
    mpz_mul(sc.den, mpq_denref(a.value), mpq_denref(b.value));
    signed long en = 0, ed = 0;
    const double mn = std::abs(mpz_get_d_2exp(&en, sc.num));
    const double md = mpz_get_d_2exp(&ed, sc.den);
    const long de = en - ed;
    if (de > 1000) return std::numeric_limits<double>::infinity();
    if (de < -1000) return std::ldexp(1.0, -999);
    return std::ldexp((mn / md) * 1.000001, int(de));
}

/// Sign of 2D orientation (b[u1]-a[u1])*(c[u2]-a[u2]) - (b[u2]-a[u2])*(c[u1]-a[u1]), exact via
/// bounded DD -> GCD-free mpz (called after a double filter).
int exact_orient2d_sign(
    const QPoint& a,
    const QPoint& b,
    const QPoint& c,
    const int u1,
    const int u2)
{
    if ((mpq_equal(a[u1].value, b[u1].value) && mpq_equal(a[u1].value, c[u1].value)) ||
        (mpq_equal(a[u2].value, b[u2].value) && mpq_equal(a[u2].value, c[u2].value))) {
        return 0;
    }
    const bounded::Bounded au1 = bounded::of(a[u1]), au2 = bounded::of(a[u2]);
    const bounded::Bounded bu1 = bounded::of(b[u1]) - au1, bu2 = bounded::of(b[u2]) - au2;
    const bounded::Bounded cu1 = bounded::of(c[u1]) - au1, cu2 = bounded::of(c[u2]) - au2;
    const int ds = (bu1 * cu2 - bu2 * cu1).sign();
    if (ds != 0) return ds;
    struct Orient2dScratch
    {
        mpz_t u1, u2, v1, v2, lhs, rhs, tmp;
        Orient2dScratch()
        {
            mpz_init(u1);
            mpz_init(u2);
            mpz_init(v1);
            mpz_init(v2);
            mpz_init(lhs);
            mpz_init(rhs);
            mpz_init(tmp);
        }
        ~Orient2dScratch()
        {
            mpz_clear(u1);
            mpz_clear(u2);
            mpz_clear(v1);
            mpz_clear(v2);
            mpz_clear(lhs);
            mpz_clear(rhs);
            mpz_clear(tmp);
        }
    };
    thread_local Orient2dScratch sc;
    if (clip_mpz_is_pow2(mpq_denref(a[u1].value)) && clip_mpz_is_pow2(mpq_denref(b[u1].value)) &&
        clip_mpz_is_pow2(mpq_denref(c[u1].value)) && clip_mpz_is_pow2(mpq_denref(a[u2].value)) &&
        clip_mpz_is_pow2(mpq_denref(b[u2].value)) && clip_mpz_is_pow2(mpq_denref(c[u2].value))) {
        const mp_bitcnt_t sa1 = mpz_scan1(mpq_denref(a[u1].value), 0);
        const mp_bitcnt_t sb1 = mpz_scan1(mpq_denref(b[u1].value), 0);
        const mp_bitcnt_t sc1 = mpz_scan1(mpq_denref(c[u1].value), 0);
        const mp_bitcnt_t s1 = std::max({sa1, sb1, sc1});
        mpz_mul_2exp(sc.tmp, mpq_numref(a[u1].value), s1 - sa1);
        mpz_mul_2exp(sc.u1, mpq_numref(b[u1].value), s1 - sb1);
        mpz_sub(sc.u1, sc.u1, sc.tmp);
        mpz_mul_2exp(sc.v1, mpq_numref(c[u1].value), s1 - sc1);
        mpz_sub(sc.v1, sc.v1, sc.tmp);

        const mp_bitcnt_t sa2 = mpz_scan1(mpq_denref(a[u2].value), 0);
        const mp_bitcnt_t sb2 = mpz_scan1(mpq_denref(b[u2].value), 0);
        const mp_bitcnt_t sc2 = mpz_scan1(mpq_denref(c[u2].value), 0);
        const mp_bitcnt_t s2 = std::max({sa2, sb2, sc2});
        mpz_mul_2exp(sc.tmp, mpq_numref(a[u2].value), s2 - sa2);
        mpz_mul_2exp(sc.u2, mpq_numref(b[u2].value), s2 - sb2);
        mpz_sub(sc.u2, sc.u2, sc.tmp);
        mpz_mul_2exp(sc.v2, mpq_numref(c[u2].value), s2 - sc2);
        mpz_sub(sc.v2, sc.v2, sc.tmp);

        mpz_mul(sc.lhs, sc.u1, sc.v2);
        mpz_mul(sc.rhs, sc.u2, sc.v1);
        const int cmp = mpz_cmp(sc.lhs, sc.rhs);
        return cmp > 0 ? 1 : (cmp < 0 ? -1 : 0);
    }
    mpz_mul(sc.u1, mpq_numref(b[u1].value), mpq_denref(a[u1].value));
    mpz_submul(sc.u1, mpq_numref(a[u1].value), mpq_denref(b[u1].value));
    mpz_mul(sc.u2, mpq_numref(b[u2].value), mpq_denref(a[u2].value));
    mpz_submul(sc.u2, mpq_numref(a[u2].value), mpq_denref(b[u2].value));
    mpz_mul(sc.v1, mpq_numref(c[u1].value), mpq_denref(a[u1].value));
    mpz_submul(sc.v1, mpq_numref(a[u1].value), mpq_denref(c[u1].value));
    mpz_mul(sc.v2, mpq_numref(c[u2].value), mpq_denref(a[u2].value));
    mpz_submul(sc.v2, mpq_numref(a[u2].value), mpq_denref(c[u2].value));
    mpz_mul(sc.lhs, sc.u1, sc.v2);
    mpz_mul(sc.tmp, mpq_denref(b[u2].value), mpq_denref(c[u1].value));
    mpz_mul(sc.lhs, sc.lhs, sc.tmp);
    mpz_mul(sc.rhs, sc.u2, sc.v1);
    mpz_mul(sc.tmp, mpq_denref(b[u1].value), mpq_denref(c[u2].value));
    mpz_mul(sc.rhs, sc.rhs, sc.tmp);
    const int cmp = mpz_cmp(sc.lhs, sc.rhs);
    return cmp > 0 ? 1 : (cmp < 0 ? -1 : 0);
}

/// Dominant normal axis `dom` (0..2) and sign `sn` (-1, 0, +1) of (b - a) x (c - a), exact via
/// double -> 106-bit bounded DD -> GCD-free mpz.
void dominant_cross_axis(
    const QPoint& a,
    const QPoint& b,
    const QPoint& c,
    const Eigen::Vector3d& ad,
    const Eigen::Vector3d& bd,
    const Eigen::Vector3d& cd,
    int& dom,
    int& sn)
{
    constexpr double eps = std::numeric_limits<double>::epsilon();
    const Eigen::Vector3d e1 = bd - ad, e2 = cd - ad;
    const Eigen::Vector3d cr = e1.cross(e2);
    const double e1n = e1.norm(), e2n = e2.norm();
    const double M =
        std::max({ad.cwiseAbs().maxCoeff(), bd.cwiseAbs().maxCoeff(), cd.cwiseAbs().maxCoeff()});
    const double err = 32.0 * eps * (e1n * e2n + M * (e1n + e2n)) + 1e-290;
    dom = 0;
    if (std::abs(cr[1]) > std::abs(cr[dom])) dom = 1;
    if (std::abs(cr[2]) > std::abs(cr[dom])) dom = 2;
    double other = 0.0;
    for (int d = 0; d < 3; ++d) {
        if (d != dom) other = std::max(other, std::abs(cr[d]) + err);
    }
    if (std::abs(cr[dom]) - err > 0.5 * other && std::abs(cr[dom]) > 2.0 * err) {
        sn = cr[dom] > 0.0 ? 1 : -1;
        return;
    }

    const bounded::Point da = bounded::of(a), db = bounded::of(b), dc = bounded::of(c);
    const bounded::Point de1 = db - da, de2 = dc - da;
    const std::array<bounded::Bounded, 3> dn = {
        {de1[1] * de2[2] - de1[2] * de2[1],
         de1[2] * de2[0] - de1[0] * de2[2],
         de1[0] * de2[1] - de1[1] * de2[0]}};
    dom = 0;
    if (dn[1].mag() > dn[dom].mag()) dom = 1;
    if (dn[2].mag() > dn[dom].mag()) dom = 2;
    const double lo_dom = (std::abs(dn[dom].v.hi) - std::abs(dn[dom].v.lo)) - dn[dom].rad();
    double hi_other = 0.0;
    for (int d = 0; d < 3; ++d) {
        if (d != dom) hi_other = std::max(hi_other, dn[d].mag() + dn[d].rad());
    }
    if (lo_dom > 0.0 && lo_dom > 0.5 * hi_other) {
        sn = dn[dom].v.hi > 0.0 ? 1 : -1;
        return;
    }

    struct CrossMpzScratch
    {
        mpz_t na[3], nb[3], nc[3], u[3], v[3], n[3];
        mpz_t Da, Db, Dc, tmp;
        CrossMpzScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_init(na[k]);
                mpz_init(nb[k]);
                mpz_init(nc[k]);
                mpz_init(u[k]);
                mpz_init(v[k]);
                mpz_init(n[k]);
            }
            mpz_init(Da);
            mpz_init(Db);
            mpz_init(Dc);
            mpz_init(tmp);
        }
        ~CrossMpzScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_clear(na[k]);
                mpz_clear(nb[k]);
                mpz_clear(nc[k]);
                mpz_clear(u[k]);
                mpz_clear(v[k]);
                mpz_clear(n[k]);
            }
            mpz_clear(Da);
            mpz_clear(Db);
            mpz_clear(Dc);
            mpz_clear(tmp);
        }
    };
    thread_local CrossMpzScratch sc;
    clip_point_to_mpz(a, sc.na, sc.Da, sc.tmp);
    clip_point_to_mpz(b, sc.nb, sc.Db, sc.tmp);
    clip_point_to_mpz(c, sc.nc, sc.Dc, sc.tmp);
    for (int k = 0; k < 3; ++k) {
        mpz_mul(sc.u[k], sc.Da, sc.nb[k]);
        mpz_submul(sc.u[k], sc.Db, sc.na[k]);
        mpz_mul(sc.v[k], sc.Da, sc.nc[k]);
        mpz_submul(sc.v[k], sc.Dc, sc.na[k]);
    }
    mpz_mul(sc.n[0], sc.u[1], sc.v[2]);
    mpz_submul(sc.n[0], sc.u[2], sc.v[1]);
    mpz_mul(sc.n[1], sc.u[2], sc.v[0]);
    mpz_submul(sc.n[1], sc.u[0], sc.v[2]);
    mpz_mul(sc.n[2], sc.u[0], sc.v[1]);
    mpz_submul(sc.n[2], sc.u[1], sc.v[0]);
    dom = 0;
    if (mpz_cmpabs(sc.n[1], sc.n[dom]) > 0) dom = 1;
    if (mpz_cmpabs(sc.n[2], sc.n[dom]) > 0) dom = 2;
    sn = mpz_sgn(sc.n[dom]);
}

/// GCD-free exact mpz altitude/normal data for a triangle (p0, p1, p2) over scaled integer
/// coordinates p_i = n_i / D_i:
///   (p1 - p0) x (p2 - p0) = N / (D0^2 * D1 * D2),
///   edge2 = F2_3d / (D0 * D1 * D2)^2,  edge2_2d[dom] = F2_dom / (D0 * D1 * D2)^2.
/// For any displacement dr = DR / D_dr,
///   64 * ||dr||^2 * edge2 >= ||n0||^2  <=>  64 * D0^2 * ||DR||^2 * F2_3d >= D_dr^2 * ||N||^2,
///   64 * ||dr_2d||^2 * edge2_2d[dom] >= n0[dom]^2  <=>
///       64 * D0^2 * ||DR_2d||^2 * F2_dom >= D_dr^2 * N[dom]^2.
struct TriAltExact
{
    mpz_t D0_sq, N2_3d, N2_dom, F2_3d, F2_dom;
    int dom = 0;
    int sgn_dom = 0;
    long b_D0_sq = 0, b_N2_3d = 0, b_N2_dom = 0, b_F2_3d = 0, b_F2_dom = 0;

    TriAltExact()
    {
        mpz_init(D0_sq);
        mpz_init(N2_3d);
        mpz_init(N2_dom);
        mpz_init(F2_3d);
        mpz_init(F2_dom);
    }
    ~TriAltExact()
    {
        mpz_clear(D0_sq);
        mpz_clear(N2_3d);
        mpz_clear(N2_dom);
        mpz_clear(F2_3d);
        mpz_clear(F2_dom);
    }
    TriAltExact(const TriAltExact&) = delete;
    TriAltExact& operator=(const TriAltExact&) = delete;

    void init(const QPoint& p0, const QPoint& p1, const QPoint& p2)
    {
        struct Scratch
        {
            mpz_t n0[3], n1[3], n2[3], e1[3], e2[3], f1[3], f2[3], N[3];
            mpz_t D0, D1, D2, tmp;
            Scratch()
            {
                for (int k = 0; k < 3; ++k) {
                    mpz_init(n0[k]);
                    mpz_init(n1[k]);
                    mpz_init(n2[k]);
                    mpz_init(e1[k]);
                    mpz_init(e2[k]);
                    mpz_init(f1[k]);
                    mpz_init(f2[k]);
                    mpz_init(N[k]);
                }
                mpz_init(D0);
                mpz_init(D1);
                mpz_init(D2);
                mpz_init(tmp);
            }
            ~Scratch()
            {
                for (int k = 0; k < 3; ++k) {
                    mpz_clear(n0[k]);
                    mpz_clear(n1[k]);
                    mpz_clear(n2[k]);
                    mpz_clear(e1[k]);
                    mpz_clear(e2[k]);
                    mpz_clear(f1[k]);
                    mpz_clear(f2[k]);
                    mpz_clear(N[k]);
                }
                mpz_clear(D0);
                mpz_clear(D1);
                mpz_clear(D2);
                mpz_clear(tmp);
            }
        };
        thread_local Scratch sc;
        clip_point_to_mpz(p0, sc.n0, sc.D0, sc.tmp);
        clip_point_to_mpz(p1, sc.n1, sc.D1, sc.tmp);
        clip_point_to_mpz(p2, sc.n2, sc.D2, sc.tmp);
        for (int k = 0; k < 3; ++k) {
            mpz_mul(sc.e1[k], sc.D0, sc.n1[k]);
            mpz_submul(sc.e1[k], sc.D1, sc.n0[k]);
            mpz_mul(sc.e2[k], sc.D0, sc.n2[k]);
            mpz_submul(sc.e2[k], sc.D2, sc.n0[k]);
        }
        mpz_mul(sc.N[0], sc.e1[1], sc.e2[2]);
        mpz_submul(sc.N[0], sc.e1[2], sc.e2[1]);
        mpz_mul(sc.N[1], sc.e1[2], sc.e2[0]);
        mpz_submul(sc.N[1], sc.e1[0], sc.e2[2]);
        mpz_mul(sc.N[2], sc.e1[0], sc.e2[1]);
        mpz_submul(sc.N[2], sc.e1[1], sc.e2[0]);
        dom = 0;
        if (mpz_cmpabs(sc.N[1], sc.N[dom]) > 0) dom = 1;
        if (mpz_cmpabs(sc.N[2], sc.N[dom]) > 0) dom = 2;
        sgn_dom = mpz_sgn(sc.N[dom]);
        if (sgn_dom == 0) return;

        mpz_mul(D0_sq, sc.D0, sc.D0);
        mpz_mul(N2_dom, sc.N[dom], sc.N[dom]);
        mpz_set(N2_3d, N2_dom);
        for (int k = 0; k < 3; ++k) {
            if (k == dom) continue;
            mpz_addmul(N2_3d, sc.N[k], sc.N[k]);
        }
        const int u1 = (dom + 1) % 3, u2 = (dom + 2) % 3;
        for (int k = 0; k < 3; ++k) {
            mpz_mul(sc.f1[k], sc.D2, sc.e1[k]);
            mpz_mul(sc.f2[k], sc.D1, sc.e2[k]);
        }
        mpz_set_ui(F2_dom, 0);
        mpz_addmul(F2_dom, sc.f1[u1], sc.f1[u1]);
        mpz_addmul(F2_dom, sc.f1[u2], sc.f1[u2]);
        mpz_addmul(F2_dom, sc.f2[u1], sc.f2[u1]);
        mpz_addmul(F2_dom, sc.f2[u2], sc.f2[u2]);
        mpz_set(F2_3d, F2_dom);
        mpz_addmul(F2_3d, sc.f1[dom], sc.f1[dom]);
        mpz_addmul(F2_3d, sc.f2[dom], sc.f2[dom]);

        b_D0_sq = long(mpz_sizeinbase(D0_sq, 2));
        b_N2_3d = long(mpz_sizeinbase(N2_3d, 2));
        b_N2_dom = long(mpz_sizeinbase(N2_dom, 2));
        b_F2_3d = long(mpz_sizeinbase(F2_3d, 2));
        b_F2_dom = long(mpz_sizeinbase(F2_dom, 2));
    }

    static bool ge_64_prod(
        const mpz_t D0_sq_v,
        const long b_D0_sq_v,
        const mpz_t DR2,
        const mpz_t F2,
        const long b_F2_v,
        const mpz_t D_dr_sq,
        const long b_D_dr_sq,
        const mpz_t N2,
        const long b_N2_v)
    {
        if (mpz_sgn(DR2) == 0 || mpz_sgn(F2) == 0) return mpz_sgn(N2) <= 0;
        const long b_DR2 = long(mpz_sizeinbase(DR2, 2));
        const long lhs_hi = 6 + b_D0_sq_v + b_DR2 + b_F2_v;
        const long lhs_lo = lhs_hi - 3;
        const long rhs_hi = b_D_dr_sq + b_N2_v;
        const long rhs_lo = rhs_hi - 2;
        if (lhs_hi <= rhs_lo) return false;
        if (lhs_lo >= rhs_hi) return true;
        struct MulSc
        {
            mpz_t lhs, rhs;
            MulSc()
            {
                mpz_init(lhs);
                mpz_init(rhs);
            }
            ~MulSc()
            {
                mpz_clear(lhs);
                mpz_clear(rhs);
            }
        };
        thread_local MulSc sc;
        mpz_mul(sc.lhs, D0_sq_v, DR2);
        mpz_mul(sc.lhs, sc.lhs, F2);
        mpz_mul_2exp(sc.lhs, sc.lhs, 6);
        mpz_mul(sc.rhs, D_dr_sq, N2);
        return mpz_cmp(sc.lhs, sc.rhs) >= 0;
    }

    bool exceeds_2d(const mpz_t DR2_2d, const mpz_t D_dr_sq, const long b_D_dr_sq) const
    {
        return ge_64_prod(
            D0_sq,
            b_D0_sq,
            DR2_2d,
            F2_dom,
            b_F2_dom,
            D_dr_sq,
            b_D_dr_sq,
            N2_dom,
            b_N2_dom);
    }
    bool exceeds_3d(const mpz_t DR2_3d, const mpz_t D_dr_sq, const long b_D_dr_sq) const
    {
        return ge_64_prod(
            D0_sq,
            b_D0_sq,
            DR2_3d,
            F2_3d,
            b_F2_3d,
            D_dr_sq,
            b_D_dr_sq,
            N2_3d,
            b_N2_3d);
    }
};

struct DrExact
{
    mpz_t D_dr_sq, DR2_3d, DR2_2d[3];
    long b_D_dr_sq = 0;

    DrExact()
    {
        mpz_init(D_dr_sq);
        mpz_init(DR2_3d);
        for (auto& x : DR2_2d) mpz_init(x);
    }
    ~DrExact()
    {
        mpz_clear(D_dr_sq);
        mpz_clear(DR2_3d);
        for (auto& x : DR2_2d) mpz_clear(x);
    }
    DrExact(const DrExact&) = delete;
    DrExact& operator=(const DrExact&) = delete;

    void set_from_scaled(const mpz_t dr[3], const mpz_t D_dr)
    {
        struct SqSc
        {
            mpz_t sq[3];
            SqSc()
            {
                for (auto& x : sq) mpz_init(x);
            }
            ~SqSc()
            {
                for (auto& x : sq) mpz_clear(x);
            }
        };
        thread_local SqSc sc;
        mpz_mul(D_dr_sq, D_dr, D_dr);
        b_D_dr_sq = long(mpz_sizeinbase(D_dr_sq, 2));
        for (int k = 0; k < 3; ++k) mpz_mul(sc.sq[k], dr[k], dr[k]);
        mpz_add(DR2_3d, sc.sq[0], sc.sq[1]);
        mpz_add(DR2_3d, DR2_3d, sc.sq[2]);
        for (int d = 0; d < 3; ++d) {
            mpz_add(DR2_2d[d], sc.sq[(d + 1) % 3], sc.sq[(d + 2) % 3]);
        }
    }

    void init_diff(const QPoint& y, const QPoint& x0)
    {
        struct DiffSc
        {
            mpz_t ny[3], nx[3], dr[3], Dy, Dx, D_dr, tmp;
            DiffSc()
            {
                for (int k = 0; k < 3; ++k) {
                    mpz_init(ny[k]);
                    mpz_init(nx[k]);
                    mpz_init(dr[k]);
                }
                mpz_init(Dy);
                mpz_init(Dx);
                mpz_init(D_dr);
                mpz_init(tmp);
            }
            ~DiffSc()
            {
                for (int k = 0; k < 3; ++k) {
                    mpz_clear(ny[k]);
                    mpz_clear(nx[k]);
                    mpz_clear(dr[k]);
                }
                mpz_clear(Dy);
                mpz_clear(Dx);
                mpz_clear(D_dr);
                mpz_clear(tmp);
            }
        };
        thread_local DiffSc sc;
        clip_point_to_mpz(y, sc.ny, sc.Dy, sc.tmp);
        clip_point_to_mpz(x0, sc.nx, sc.Dx, sc.tmp);
        for (int k = 0; k < 3; ++k) {
            mpz_mul(sc.dr[k], sc.Dx, sc.ny[k]);
            mpz_submul(sc.dr[k], sc.Dy, sc.nx[k]);
        }
        mpz_mul(sc.D_dr, sc.Dy, sc.Dx);
        set_from_scaled(sc.dr, sc.D_dr);
    }

    void init_point(const QPoint& r)
    {
        struct PtSc
        {
            mpz_t dr[3], D_dr, tmp;
            PtSc()
            {
                for (auto& x : dr) mpz_init(x);
                mpz_init(D_dr);
                mpz_init(tmp);
            }
            ~PtSc()
            {
                for (auto& x : dr) mpz_clear(x);
                mpz_clear(D_dr);
                mpz_clear(tmp);
            }
        };
        thread_local PtSc sc;
        clip_point_to_mpz(r, sc.dr, sc.D_dr, sc.tmp);
        set_from_scaled(sc.dr, sc.D_dr);
    }
};

/// A planar polygon (its corners in order; nearly convex, with straight runs of its boundary
/// and corners a rounding pushed a hair in or out) into triangles on its corners alone, by ear
/// clipping, exactly: in the coordinate plane its normal (Newell's) is most along, a corner is
/// cut off only if it turns the polygon's way (no flat or folded triangle) and no other corner
/// is in or on its triangle (none inside the new diagonal: no T-junction); the least such corner
/// first (a canonical choice). A simple polygon always has two ears.
std::vector<std::array<uint32_t, 3>> triangulate_convex(
    std::vector<uint32_t> v,
    const std::vector<QPoint>& pos,
    size_t* degenerate,
    size_t* fan_fallback)
{
    std::vector<std::array<uint32_t, 3>> out;
    const size_t n0 = v.size();
    if (n0 < 3) return out;
    constexpr double eps_tc = std::numeric_limits<double>::epsilon();
    std::vector<Eigen::Vector3d> dv(n0);
    for (size_t i = 0; i < n0; ++i) dv[i] = to_d(pos[v[i]]);

    Eigen::Vector3d dN = Eigen::Vector3d::Zero();
    double n_err = 0.0;
    const Eigen::Vector3d& d0 = dv[0];
    const double M0 = d0.cwiseAbs().maxCoeff();
    for (size_t i = 1; i + 1 < n0; ++i) {
        const Eigen::Vector3d e1 = dv[i] - d0;
        const Eigen::Vector3d e2 = dv[i + 1] - d0;
        const Eigen::Vector3d cr = e1.cross(e2);
        dN += cr;
        const double e1n = e1.norm(), e2n = e2.norm();
        const double M =
            std::max({M0, dv[i].cwiseAbs().maxCoeff(), dv[i + 1].cwiseAbs().maxCoeff()});
        n_err += 32.0 * eps_tc * (e1n * e2n + M * (e1n + e2n)) +
                 4.0 * eps_tc * double(n0) * cr.cwiseAbs().maxCoeff() + 1e-290;
    }
    int k = 0;
    for (int d = 1; d < 3; ++d) {
        if (std::abs(dN[d]) > std::abs(dN[k])) k = d;
    }
    int s = 0;
    double other_max = 0.0;
    for (int d = 0; d < 3; ++d) {
        if (d != k) other_max = std::max(other_max, std::abs(dN[d]) + n_err);
    }
    if (std::abs(dN[k]) - n_err > 0.5 * other_max && std::abs(dN[k]) > 2.0 * n_err) {
        s = dN[k] > 0.0 ? 1 : -1;
    } else {
        // 106-bit bounded DD shifted Newell sum before exact fallback
        const bounded::Point dd0 = bounded::of(pos[v[0]]);
        std::array<bounded::Bounded, 3> ddN = {
            {bounded::Bounded(0.), bounded::Bounded(0.), bounded::Bounded(0.)}};
        for (size_t i = 1; i + 1 < n0; ++i) {
            const bounded::Point e1 = bounded::of(pos[v[i]]) - dd0;
            const bounded::Point e2 = bounded::of(pos[v[i + 1]]) - dd0;
            ddN[0] = ddN[0] + (e1[1] * e2[2] - e1[2] * e2[1]);
            ddN[1] = ddN[1] + (e1[2] * e2[0] - e1[0] * e2[2]);
            ddN[2] = ddN[2] + (e1[0] * e2[1] - e1[1] * e2[0]);
        }
        k = 0;
        if (ddN[1].mag() > ddN[k].mag()) k = 1;
        if (ddN[2].mag() > ddN[k].mag()) k = 2;
        const double lo_k = (std::abs(ddN[k].v.hi) - std::abs(ddN[k].v.lo)) - ddN[k].rad();
        double hi_other = 0.0;
        for (int d = 0; d < 3; ++d) {
            if (d != k) hi_other = std::max(hi_other, ddN[d].mag() + ddN[d].rad());
        }
        if (lo_k > 0.0 && lo_k > 0.5 * hi_other) {
            s = ddN[k].v.hi > 0.0 ? 1 : -1;
        } else if (n0 == 3) {
            dominant_cross_axis(pos[v[0]], pos[v[1]], pos[v[2]], dv[0], dv[1], dv[2], k, s);
            if (s == 0) {
                if (degenerate) ++(*degenerate);
                return out;
            }
        } else if (n0 <= 12) {
            // Exact GCD-free shifted Newell sum in mpz using prefix/suffix denominator products
            constexpr size_t kMaxN = 12;
            struct NewellSc
            {
                mpz_t nx[kMaxN][3], D[kMaxN], e[kMaxN][3], pref[kMaxN], suff[kMaxN + 1];
                mpz_t N[3], c[3], scale, tmp;
                NewellSc()
                {
                    for (size_t i = 0; i < kMaxN; ++i) {
                        mpz_init(D[i]);
                        mpz_init(pref[i]);
                        for (int d = 0; d < 3; ++d) {
                            mpz_init(nx[i][d]);
                            mpz_init(e[i][d]);
                        }
                    }
                    for (size_t i = 0; i <= kMaxN; ++i) mpz_init(suff[i]);
                    for (int d = 0; d < 3; ++d) {
                        mpz_init(N[d]);
                        mpz_init(c[d]);
                    }
                    mpz_init(scale);
                    mpz_init(tmp);
                }
                ~NewellSc()
                {
                    for (size_t i = 0; i < kMaxN; ++i) {
                        mpz_clear(D[i]);
                        mpz_clear(pref[i]);
                        for (int d = 0; d < 3; ++d) {
                            mpz_clear(nx[i][d]);
                            mpz_clear(e[i][d]);
                        }
                    }
                    for (size_t i = 0; i <= kMaxN; ++i) mpz_clear(suff[i]);
                    for (int d = 0; d < 3; ++d) {
                        mpz_clear(N[d]);
                        mpz_clear(c[d]);
                    }
                    mpz_clear(scale);
                    mpz_clear(tmp);
                }
            };
            thread_local NewellSc ns;
            for (size_t i = 0; i < n0; ++i) clip_point_to_mpz(pos[v[i]], ns.nx[i], ns.D[i], ns.tmp);
            for (size_t i = 1; i < n0; ++i) {
                for (int d = 0; d < 3; ++d) {
                    mpz_mul(ns.e[i][d], ns.D[0], ns.nx[i][d]);
                    mpz_submul(ns.e[i][d], ns.D[i], ns.nx[0][d]);
                }
            }
            mpz_set_ui(ns.pref[0], 1);
            for (size_t i = 1; i < n0; ++i) mpz_mul(ns.pref[i], ns.pref[i - 1], ns.D[i]);
            mpz_set_ui(ns.suff[n0], 1);
            for (size_t i = n0; i-- > 1;) mpz_mul(ns.suff[i], ns.suff[i + 1], ns.D[i]);
            for (int d = 0; d < 3; ++d) mpz_set_ui(ns.N[d], 0);
            for (size_t i = 1; i + 1 < n0; ++i) {
                mpz_mul(ns.c[0], ns.e[i][1], ns.e[i + 1][2]);
                mpz_submul(ns.c[0], ns.e[i][2], ns.e[i + 1][1]);
                mpz_mul(ns.c[1], ns.e[i][2], ns.e[i + 1][0]);
                mpz_submul(ns.c[1], ns.e[i][0], ns.e[i + 1][2]);
                mpz_mul(ns.c[2], ns.e[i][0], ns.e[i + 1][1]);
                mpz_submul(ns.c[2], ns.e[i][1], ns.e[i + 1][0]);
                mpz_mul(ns.scale, ns.pref[i - 1], ns.suff[i + 2]);
                for (int d = 0; d < 3; ++d) mpz_addmul(ns.N[d], ns.c[d], ns.scale);
            }
            k = 0;
            if (mpz_cmpabs(ns.N[1], ns.N[k]) > 0) k = 1;
            if (mpz_cmpabs(ns.N[2], ns.N[k]) > 0) k = 2;
            s = mpz_sgn(ns.N[k]);
            if (s == 0) {
                if (degenerate) ++(*degenerate);
                return out;
            }
        } else {
            const QPoint& q0 = pos[v[0]];
            Rat N[3] = {Rat(0.), Rat(0.), Rat(0.)};
            for (size_t i = 1; i + 1 < n0; ++i) {
                const QPoint& p = pos[v[i]];
                const QPoint& q = pos[v[i + 1]];
                const Rat e1x = p[0] - q0[0], e1y = p[1] - q0[1], e1z = p[2] - q0[2];
                const Rat e2x = q[0] - q0[0], e2y = q[1] - q0[1], e2z = q[2] - q0[2];
                N[0] = N[0] + (e1y * e2z - e1z * e2y);
                N[1] = N[1] + (e1z * e2x - e1x * e2z);
                N[2] = N[2] + (e1x * e2y - e1y * e2x);
            }
            k = 0;
            for (int d = 1; d < 3; ++d) {
                if (abs(N[d]) > abs(N[k])) k = d;
            }
            s = N[k].get_sign();
            if (s == 0) {
                if (degenerate) ++(*degenerate);
                return out;
            }
        }
    }
    const int u = (k + 1) % 3, w2 = (k + 2) % 3;
    const auto turn = [&](const size_t ia, const size_t ib, const size_t ic) -> int {
        const Eigen::Vector3d &dA = dv[ia], &dB = dv[ib], &dC = dv[ic];
        const double ux = dB[u] - dA[u], uy = dB[w2] - dA[w2];
        const double vx = dC[u] - dA[u], vy = dC[w2] - dA[w2];
        const double cr = double(s) * (ux * vy - uy * vx);
        const double M = std::max(
            {dA.cwiseAbs().maxCoeff(), dB.cwiseAbs().maxCoeff(), dC.cwiseAbs().maxCoeff()});
        const double un = std::hypot(ux, uy), vn = std::hypot(vx, vy);
        const double tol = 32.0 * eps_tc * (un * vn + M * (un + vn)) + 1e-285;
        if (cr > tol) return 1;
        if (cr < -tol) return -1;
        return s * exact_orient2d_sign(pos[v[ia]], pos[v[ib]], pos[v[ic]], u, w2);
    };
    std::vector<size_t> lv(n0);
    for (size_t i = 0; i < n0; ++i) lv[i] = i;
    while (lv.size() > 3) {
        const size_t n = lv.size();
        size_t best = n;
        for (size_t i = 0; i < n; ++i) {
            if (best != n && v[lv[i]] >= v[lv[best]]) continue;
            const size_t ia = lv[(i + n - 1) % n], ib = lv[i], ic = lv[(i + 1) % n];
            const uint32_t a = v[ia], b = v[ib], c = v[ic];
            if (turn(ia, ib, ic) <= 0) continue;
            bool clear = true;
            for (size_t j = 0; j < n && clear; ++j) {
                const size_t ix = lv[j];
                const uint32_t x = v[ix];
                if (x == a || x == b || x == c) continue;
                clear = !(turn(ia, ib, ix) >= 0 && turn(ib, ic, ix) >= 0 && turn(ic, ia, ix) >= 0);
            }
            if (!clear) continue;
            best = i;
        }
        if (best == n) break;
        out.push_back({{v[lv[(best + n - 1) % n]], v[lv[best]], v[lv[(best + 1) % n]]}});
        lv.erase(lv.begin() + long(best));
    }
    if (lv.size() == 3) {
        if (turn(lv[0], lv[1], lv[2]) > 0) {
            out.push_back({{v[lv[0]], v[lv[1]], v[lv[2]]}});
        } else if (degenerate) {
            ++(*degenerate);
        }
    } else if (lv.size() > 3) {
        if (fan_fallback) ++(*fan_fallback);
        for (size_t i = 1; i + 1 < lv.size(); ++i) {
            if (!collinear(pos[v[lv[0]]], pos[v[lv[i]]], pos[v[lv[i + 1]]])) {
                out.push_back({{v[lv[0]], v[lv[i]], v[lv[i + 1]]}});
            } else if (degenerate) {
                ++(*degenerate);
            }
        }
    }
    return out;
}

using CertDP = std::array<double, 3>;
constexpr double kCertU = 1.0 / 9007199254740992.0; // 2^-53

std::pair<double, double> cert_orient3_val_bound(
    const CertDP& a,
    const CertDP& b,
    const CertDP& c,
    const CertDP& p,
    const double err)
{
    double u[3], v[3], w[3], L = 0;
    for (int d = 0; d < 3; ++d) {
        u[d] = b[d] - a[d];
        v[d] = c[d] - a[d];
        w[d] = p[d] - a[d];
        L = std::max({L, std::abs(u[d]), std::abs(v[d]), std::abs(w[d])});
    }
    if (!(L >= 1e-60 && L <= 1e95)) return {0.0, 1e300};
    const double eb = 2.01 * err + 3 * kCertU * L;
    const double bound = 18 * (L + eb) * (L + eb) * eb + 64 * kCertU * L * L * L;
    const double f = u[0] * (v[1] * w[2] - v[2] * w[1]) + u[1] * (v[2] * w[0] - v[0] * w[2]) +
                     u[2] * (v[0] * w[1] - v[1] * w[0]);
    return {f, bound};
}

int cert_orient3_d(
    const CertDP& a,
    const CertDP& b,
    const CertDP& c,
    const CertDP& p,
    const double err)
{
    const auto [f, bound] = cert_orient3_val_bound(a, b, c, p, err);
    return f > bound ? 1 : (f < -bound ? -1 : 0);
}

std::pair<double, double> cert_orient2_val_bound(
    const std::array<double, 2>& a,
    const std::array<double, 2>& b,
    const std::array<double, 2>& c,
    const double err)
{
    const double u0 = b[0] - a[0], u1 = b[1] - a[1];
    const double v0 = c[0] - a[0], v1 = c[1] - a[1];
    const double L = std::max({std::abs(u0), std::abs(u1), std::abs(v0), std::abs(v1)});
    if (!(L >= 1e-140 && L <= 1e140)) return {0.0, 1e300};
    const double eb = 2.01 * err + 3 * kCertU * L;
    const double bound = 6 * (L + eb) * eb + 8 * kCertU * L * L;
    const double f = u0 * v1 - u1 * v0;
    return {f, bound};
}

int cert_orient2_d(
    const std::array<double, 2>& a,
    const std::array<double, 2>& b,
    const std::array<double, 2>& c,
    const double err)
{
    const auto [f, bound] = cert_orient2_val_bound(a, b, c, err);
    return f > bound ? 1 : (f < -bound ? -1 : 0);
}

bool cert_sep_edge_2d(
    const std::array<double, 2>& u,
    const std::array<double, 2>& v,
    const std::array<double, 2>& w,
    const std::array<double, 2>& p,
    const std::array<double, 2>& q,
    const double err)
{
    const auto [fw, bw] = cert_orient2_val_bound(u, v, w, err);
    const auto [fp, bp] = cert_orient2_val_bound(u, v, p, err);
    const auto [fq, bq] = cert_orient2_val_bound(u, v, q, err);
    if (bw >= 1e200 || bp >= 1e200 || bq >= 1e200) return false;
    const double tri_lo = std::min(0.0, fw - bw), tri_hi = std::max(0.0, fw + bw);
    const double seg_lo = std::min(fp - bp, fq - bq), seg_hi = std::max(fp + bp, fq + bq);
    return seg_lo > tri_hi || seg_hi < tri_lo;
}

std::array<double, 2> cert_proj_d(const CertDP& p, const int drop)
{
    if (drop == 0) return {{p[1], p[2]}};
    if (drop == 1) return {{p[0], p[2]}};
    return {{p[0], p[1]}};
}

int cert_best_drop_d(const CertDP& a, const CertDP& b, const CertDP& c)
{
    const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    const double nx = std::abs(uy * vz - uz * vy);
    const double ny = std::abs(uz * vx - ux * vz);
    const double nz = std::abs(ux * vy - uy * vx);
    return (nx >= ny && nx >= nz) ? 0 : (ny >= nz ? 1 : 2);
}

bool cert_disjoint_d(
    const CertDP& pd,
    const CertDP& qd,
    const CertDP& ad,
    const CertDP& bd,
    const CertDP& cd,
    const double err)
{
    for (int d = 0; d < 3; ++d) {
        const double lo_pq = std::min(pd[d], qd[d]), hi_pq = std::max(pd[d], qd[d]);
        const double lo_t = std::min({ad[d], bd[d], cd[d]}), hi_t = std::max({ad[d], bd[d], cd[d]});
        const double scale =
            std::max({std::abs(lo_pq), std::abs(hi_pq), std::abs(lo_t), std::abs(hi_t)});
        const double tol = 2.01 * err + 4 * kCertU * scale;
        if (lo_pq - hi_t > tol || lo_t - hi_pq > tol) return true;
    }
    {
        auto [fp, bp] = cert_orient3_val_bound(ad, bd, cd, pd, err);
        auto [fq, bq] = cert_orient3_val_bound(ad, bd, cd, qd, err);
        if ((fp > bp && fq > bq) || (fp < -bp && fq < -bq)) return true;
        if (bp < 1e200 && bq < 1e200) {
            const double sgn_d = fp < fq ? -1.0 : 1.0;
            const double df = sgn_d * (fp - fq);
            const double db = 1.02 * (bp + bq) + 4 * kCertU * (std::abs(fp) + std::abs(fq));
            if (df > db) {
                const double d_lo = df - db, d_hi = df + db;
                const double n_lo = sgn_d * fp - 1.02 * bp, n_hi = sgn_d * fp + 1.02 * bp;
                if (n_hi < 0.0 || n_lo > d_hi) return true;
                double t_lo = (n_lo >= 0.0 ? n_lo / d_hi : n_lo / d_lo);
                double t_hi = (n_hi >= 0.0 ? n_hi / d_lo : n_hi / d_hi);
                const double pad_t = 4 * kCertU * (1.0 + std::max(std::abs(t_lo), std::abs(t_hi)));
                t_lo = std::max(0.0, t_lo - pad_t);
                t_hi = std::min(1.0, t_hi + pad_t);
                if (t_lo > t_hi) return true;
                const double tm = 0.5 * (t_lo + t_hi);
                CertDP md;
                double span = 0, mag = 0;
                for (int d = 0; d < 3; ++d) {
                    md[d] = pd[d] + tm * (qd[d] - pd[d]);
                    span = std::max(span, std::abs(qd[d] - pd[d]));
                    mag = std::max({mag, std::abs(pd[d]), std::abs(qd[d])});
                }
                const double err_m =
                    std::max(err, 1.02 * err + 0.52 * (t_hi - t_lo) * span + 8 * kCertU * mag);
                for (int d = 0; d < 3; ++d) {
                    const double lo_t = std::min({ad[d], bd[d], cd[d]});
                    const double hi_t = std::max({ad[d], bd[d], cd[d]});
                    const double tol_m =
                        err_m + 1.02 * err +
                        4 * kCertU * std::max({std::abs(md[d]), std::abs(lo_t), std::abs(hi_t)});
                    if (md[d] - hi_t > tol_m || lo_t - md[d] > tol_m) return true;
                }
                const int drop = cert_best_drop_d(ad, bd, cd);
                const auto Ad = cert_proj_d(ad, drop), Bd = cert_proj_d(bd, drop),
                           Cd = cert_proj_d(cd, drop);
                const auto Md = cert_proj_d(md, drop);
                const double em2 = std::max(err, err_m);
                if (cert_sep_edge_2d(Ad, Bd, Cd, Md, Md, em2) ||
                    cert_sep_edge_2d(Bd, Cd, Ad, Md, Md, em2) ||
                    cert_sep_edge_2d(Cd, Ad, Bd, Md, Md, em2)) {
                    return true;
                }
            }
        }
    }
    {
        const int d0 = cert_best_drop_d(ad, bd, cd);
        for (int step = 0; step < 3; ++step) {
            const int drop = (d0 + step) % 3;
            const auto Ad = cert_proj_d(ad, drop), Bd = cert_proj_d(bd, drop),
                       Cd = cert_proj_d(cd, drop);
            const auto Pd = cert_proj_d(pd, drop), Qd = cert_proj_d(qd, drop);
            if (cert_sep_edge_2d(Ad, Bd, Cd, Pd, Qd, err) ||
                cert_sep_edge_2d(Bd, Cd, Ad, Pd, Qd, err) ||
                cert_sep_edge_2d(Cd, Ad, Bd, Pd, Qd, err)) {
                return true;
            }
            const int sa = cert_orient2_d(Pd, Qd, Ad, err);
            if (sa != 0 && sa == cert_orient2_d(Pd, Qd, Bd, err) &&
                sa == cert_orient2_d(Pd, Qd, Cd, err)) {
                return true;
            }
        }
    }
    return false;
}

bool cert_scale_dd_vecs(
    CertDP* out_v,
    const std::vector<CertDP>& D1,
    const std::vector<CertDP>& D2,
    const std::vector<double>& E2,
    const uint32_t ref,
    const uint32_t* ids,
    const int n,
    double& err_out)
{
    if (D2.empty()) return false;
    double max_r = 0.0, raw_err = 0.0;
    const CertDP& d_ref = D1[ref];
    const CertDP& d2_ref = D2[ref];
    const double e2_ref = E2[ref];
    for (int i = 0; i < n; ++i) {
        const uint32_t w = ids[i];
        const CertDP& d_w = D1[w];
        const CertDP& d2_w = D2[w];
        const double e2_sum = 1.02 * (E2[w] + e2_ref);
        for (int d = 0; d < 3; ++d) {
            const double a = d_w[d], b = -d_ref[d];
            const double s = a + b;
            const double z = s - a;
            const double eg = (a - (s - z)) + (b - z);
            const double l = d2_w[d] - d2_ref[d];
            const double dr = s + (eg + l);
            out_v[i][d] = dr;
            max_r = std::max(max_r, std::abs(dr));
            raw_err = std::max(
                raw_err,
                1.02 * kCertU * std::abs(dr) +
                    2.02 * kCertU * (std::abs(eg) + std::abs(d2_w[d]) + std::abs(d2_ref[d])) +
                    e2_sum);
        }
    }
    if (!(max_r >= 1e-290 && max_r <= 1e290) || !(raw_err < 1e-3 * max_r)) return false;
    int exp = 0;
    std::frexp(max_r, &exp);
    for (int i = 0; i < n; ++i) {
        for (int d = 0; d < 3; ++d) out_v[i][d] = std::ldexp(out_v[i][d], -exp);
    }
    err_out = 1.02 * std::ldexp(raw_err, -exp) + 4e-308;
    return true;
}

bool cert_inside_segment(const QPoint& a, const QPoint& b, const QPoint& w)
{
    QPoint ab, aw;
    for (int d = 0; d < 3; ++d) {
        ab[d] = b[d] - a[d];
        aw[d] = w[d] - a[d];
    }
    if ((ab[1] * aw[2] - ab[2] * aw[1]).get_sign() != 0 ||
        (ab[2] * aw[0] - ab[0] * aw[2]).get_sign() != 0 ||
        (ab[0] * aw[1] - ab[1] * aw[0]).get_sign() != 0) {
        return false;
    }
    const Rat dt = ab[0] * aw[0] + ab[1] * aw[1] + ab[2] * aw[2];
    const Rat nn = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    return dt.get_sign() > 0 && dt < nn;
}

struct CertExpVal
{
    bounded::DD v = {0.0, 0.0};
    double e = 0.0;
    int exp = 0;
    bool zero = false;
    bool ok = false;
};

/// Exact IEEE-754 frexp exponent for finite normal non-zero double (avoids libm PLT call).
inline bool cert_fast_exp(const double x, int& exp_out)
{
    uint64_t u = 0;
    std::memcpy(&u, &x, sizeof(u));
    const int raw = int((u >> 52) & 0x7ffu);
    if (raw == 0 || raw == 0x7ff) {
        if (x == 0.0 || !std::isfinite(x)) return false;
        std::frexp(x, &exp_out);
        return true;
    }
    exp_out = raw - 1022;
    return true;
}

/// Exact IEEE-754 ldexp(x, sh) when x and result are normal doubles (falls back to std::ldexp).
inline double cert_fast_ldexp(const double x, const int sh)
{
    if (x == 0.0 || sh == 0) return x;
    uint64_t u = 0;
    std::memcpy(&u, &x, sizeof(u));
    const int raw = int((u >> 52) & 0x7ffu);
    const int nraw = raw + sh;
    if (raw > 0 && raw < 0x7ff && nraw > 0 && nraw < 0x7ff) {
        u = (u & 0x800fffffffffffffull) | (uint64_t(nraw) << 52);
        double out = 0.0;
        std::memcpy(&out, &u, sizeof(out));
        return out;
    }
    return std::ldexp(x, sh);
}

/// Exact power of two 2^sh for -1022 <= sh <= 1023 without libm call.
inline double cert_fast_pow2(const int sh)
{
    if (sh >= -1022 && sh <= 1023) {
        const uint64_t u = uint64_t(sh + 1023) << 52;
        double out = 0.0;
        std::memcpy(&out, &u, sizeof(out));
        return out;
    }
    return std::ldexp(1.0, sh);
}

/// Exact scaled difference (emit_pos[pw][d] - emit_pos[pref][d]) = (v.hi + v.lo +/- e) * 2^exp
/// from finite double expansions (position + tail), walking top-down in O(1) terms with exact
/// Shewchuk grow_expansion + compress and dynamic re-scaling (zero GMP, works at any tail depth).
CertExpVal cert_exp_diff_axis(const VolumePoint& pw, const VolumePoint& pref, const int d)
{
    CertExpVal res;
    const auto term_at = [](const VolumePoint& vp, const size_t idx, const int ax) -> double {
        return idx == 0 ? vp.position[ax] : vp.tail[idx - 1][ax];
    };
    const size_t nw = 1 + pw.tail.size();
    const size_t nr = 1 + pref.tail.size();
    const size_t nmax = std::max(nw, nr);
    size_t k0 = 0;
    while (k0 < nw && k0 < nr && term_at(pw, k0, d) == term_at(pref, k0, d)) ++k0;
    if (k0 >= nmax) {
        res.zero = true;
        res.ok = true;
        return res;
    }

    double h[32];
    int nh = 0;
    bool have_e = false;
    int e_cur = 0;
    double tail_rem = 0.0; // upper bound on skipped tail terms in 2^e_cur units

    const auto push_grow = [&](const double val) -> bool {
        if (val == 0.0) return true;
        double q = val;
        int w = 0;
        for (int j = 0; j < nh; ++j) {
            const bounded::DD s = bounded::two_sum(q, h[j]);
            q = s.hi;
            if (s.lo != 0.0) {
                if (!std::isfinite(s.lo) || std::abs(s.lo) < 0x1p-900 || w >= 32) return false;
                h[w++] = s.lo;
            }
        }
        if (q != 0.0) {
            if (!std::isfinite(q) || std::abs(q) < 0x1p-900 || w >= 32) return false;
            h[w++] = q;
        }
        nh = w;
        return true;
    };
    const auto compress_h = [&]() -> bool {
        if (nh < 2) return true;
        double q = h[nh - 1];
        int bot = nh - 1;
        for (int i = nh - 2; i >= 0; --i) {
            const bounded::DD s = bounded::two_sum(q, h[i]);
            if (s.lo != 0.0) {
                if (!std::isfinite(s.hi) || std::abs(s.hi) < 0x1p-900 || !std::isfinite(s.lo) ||
                    std::abs(s.lo) < 0x1p-900) {
                    return false;
                }
                h[bot--] = s.hi;
                q = s.lo;
            } else {
                q = s.hi;
            }
        }
        h[bot] = q;
        int top = 0;
        q = h[bot];
        for (int i = bot + 1; i < nh; ++i) {
            const bounded::DD s = bounded::two_sum(h[i], q);
            if (s.lo != 0.0) {
                if (!std::isfinite(s.lo) || std::abs(s.lo) < 0x1p-900) return false;
                h[top++] = s.lo;
            }
            q = s.hi;
        }
        if (q != 0.0) {
            if (!std::isfinite(q) || std::abs(q) < 0x1p-900) return false;
            h[top++] = q;
        }
        nh = top;
        return true;
    };
    // Add rigorous upper bound on sum_{j=k_from..nmax-1} (|pw[j]| + |pref[j]|) in 2^e_cur units.
    const auto bound_rest = [&](const size_t k_from) -> bool {
        for (size_t j = k_from; j < nmax; ++j) {
            const double aw = (j < nw ? std::abs(term_at(pw, j, d)) : 0.0);
            const double ar = (j < nr ? std::abs(term_at(pref, j, d)) : 0.0);
            if (!std::isfinite(aw) || !std::isfinite(ar)) return false;
            if (aw != 0.0) {
                int ea = 0;
                if (!cert_fast_exp(aw, ea)) return false;
                const int sh = ea - e_cur;
                if (sh > 900) return false;
                tail_rem += (sh < -900) ? 0x1p-899 : cert_fast_pow2(sh);
            }
            if (ar != 0.0) {
                int ea = 0;
                if (!cert_fast_exp(ar, ea)) return false;
                const int sh = ea - e_cur;
                if (sh > 900) return false;
                tail_rem += (sh < -900) ? 0x1p-899 : cert_fast_pow2(sh);
            }
        }
        return std::isfinite(tail_rem);
    };

    for (size_t k = k0; k < nmax; ++k) {
        const double tw = (k < nw ? term_at(pw, k, d) : 0.0);
        const double tr = (k < nr ? term_at(pref, k, d) : 0.0);
        if (tw == tr) continue;
        if (!std::isfinite(tw) || !std::isfinite(tr)) return res;
        int ew = std::numeric_limits<int>::min(), er = std::numeric_limits<int>::min();
        if (tw != 0.0 && !cert_fast_exp(tw, ew)) return res;
        if (tr != 0.0 && !cert_fast_exp(tr, er)) return res;
        const int ek = std::max(ew, er);
        if (!have_e) {
            e_cur = ek;
            have_e = true;
            tail_rem = 0.0;
        }
        if (ek < e_cur - 700) {
            if (!bound_rest(k)) return res;
            break;
        }
        const double sw = (tw != 0.0) ? cert_fast_ldexp(tw, -e_cur) : 0.0;
        const double sr = (tr != 0.0) ? cert_fast_ldexp(-tr, -e_cur) : 0.0;
        if ((tw != 0.0 && (!std::isfinite(sw) || std::abs(sw) < 0x1p-850)) ||
            (tr != 0.0 && (!std::isfinite(sr) || std::abs(sr) < 0x1p-850))) {
            if (!bound_rest(k)) return res;
            break;
        }
        if (!push_grow(sw) || !push_grow(sr) || !compress_h()) return res;
        if (nh == 0) {
            if (tail_rem == 0.0) {
                have_e = false;
                continue;
            }
        } else {
            int et = 0;
            if (!cert_fast_exp(h[nh - 1], et)) return res;
            if (et < -50 && tail_rem == 0.0) {
                for (int i = 0; i < nh; ++i) {
                    h[i] = cert_fast_ldexp(h[i], -et);
                    if (!std::isfinite(h[i])) return res;
                }
                e_cur += et;
                et = 0;
            }
            if (k + 1 < nmax) {
                int en = std::numeric_limits<int>::min();
                for (size_t j = k + 1; j < nmax; ++j) {
                    const double aw = (j < nw ? term_at(pw, j, d) : 0.0);
                    const double ar = (j < nr ? term_at(pref, j, d) : 0.0);
                    int e = 0;
                    if (aw != 0.0) {
                        if (!cert_fast_exp(aw, e)) return res;
                        en = std::max(en, e);
                    }
                    if (ar != 0.0) {
                        if (!cert_fast_exp(ar, e)) return res;
                        en = std::max(en, e);
                    }
                }
                if (en == std::numeric_limits<int>::min()) break;
                if ((e_cur + et) - en >= 118) {
                    if (!bound_rest(k + 1)) return res;
                    break;
                }
            }
        }
    }

    if (!have_e || (nh == 0 && tail_rem == 0.0)) {
        res.zero = true;
        res.ok = true;
        return res;
    }
    if (nh == 0) {
        res.v = {0.0, 0.0};
        res.e = bounded::up(tail_rem);
        res.exp = e_cur;
        res.ok = true;
        return res;
    }
    bounded::DD v = {h[0], 0.0};
    double rem = tail_rem;
    if (nh >= 2) {
        v = bounded::two_sum(h[nh - 1], h[nh - 2]);
        if (!std::isfinite(v.hi) || !std::isfinite(v.lo) ||
            (v.lo != 0.0 && std::abs(v.lo) < 0x1p-950)) {
            return res;
        }
        for (int i = 0; i < nh - 2; ++i) rem += std::abs(h[i]);
    }
    rem = rem * (1.0 + 128.0 * bounded::kU) + 4.0 * bounded::kEta;
    if (v.hi == 0.0) {
        res.v = {0.0, 0.0};
        res.e = bounded::up(rem);
        res.exp = e_cur;
        res.ok = true;
        return res;
    }
    int ev = 0;
    if (!cert_fast_exp(v.hi, ev)) return res;
    const double hi_n = cert_fast_ldexp(v.hi, -ev);
    const double lo_n = cert_fast_ldexp(v.lo, -ev);
    if (!std::isfinite(hi_n) || !std::isfinite(lo_n)) return res;
    res.v = {hi_n, lo_n};
    const double rem_n = cert_fast_ldexp(rem, -ev);
    if (!std::isfinite(rem_n)) return res;
    res.e = bounded::up(rem_n + (v.lo != 0.0 && lo_n == 0.0 ? DBL_MIN : 0.0));
    res.exp = e_cur + ev;
    res.ok = true;
    return res;
}

/// Shift `ids[0..n-1]` (n <= 5) relative to `ref` from exact VolumePoint expansions, rescaled by
/// one common power of two so the largest coordinate lies in [0.5, 1.0).
bool cert_scale_exp_vecs(
    bounded::Point* out_bp,
    CertDP* out_d,
    double& err_d,
    const std::vector<VolumePoint>& verts,
    const uint32_t ref,
    const uint32_t* ids,
    const int n)
{
    CertExpVal vals[5][3];
    bool any_nz = false;
    int exp_all = std::numeric_limits<int>::min();
    const VolumePoint& pref = verts[ref];
    for (int i = 0; i < n; ++i) {
        const VolumePoint& pw = verts[ids[i]];
        for (int d = 0; d < 3; ++d) {
            vals[i][d] = cert_exp_diff_axis(pw, pref, d);
            if (!vals[i][d].ok) return false;
            if (!vals[i][d].zero) {
                any_nz = true;
                exp_all = std::max(exp_all, vals[i][d].exp);
            }
        }
    }
    if (!any_nz) return false;
    err_d = 0.0;
    for (int i = 0; i < n; ++i) {
        for (int d = 0; d < 3; ++d) {
            const CertExpVal& ev = vals[i][d];
            if (ev.zero) {
                out_bp[i][d] = bounded::Bounded(0.0);
                out_d[i][d] = 0.0;
                continue;
            }
            const int sh = ev.exp - exp_all; // <= 0
            if (sh < -900) {
                out_bp[i][d] = bounded::Bounded(bounded::DD{0.0, 0.0}, 0x1p-898);
                out_d[i][d] = 0.0;
                err_d = std::max(err_d, 0x1p-898);
            } else {
                const double hi = cert_fast_ldexp(ev.v.hi, sh);
                const double lo = cert_fast_ldexp(ev.v.lo, sh);
                const double e = bounded::up(
                    cert_fast_ldexp(ev.e, sh) + (ev.v.lo != 0.0 && lo == 0.0 ? DBL_MIN : 0.0));
                if (!std::isfinite(hi) || !std::isfinite(lo) || !std::isfinite(e)) return false;
                out_bp[i][d] = bounded::Bounded(bounded::DD{hi, lo}, e);
                out_d[i][d] = hi;
                err_d = std::max(err_d, 1.02 * (std::abs(lo) + e) + 4e-308);
            }
        }
    }
    return true;
}

inline bounded::Point cert_dd_point(
    const std::vector<CertDP>& D1,
    const std::vector<CertDP>& D2,
    const std::vector<double>& E2,
    const uint32_t u)
{
    const double e = E2[u];
    return {
        {bounded::Bounded(bounded::two_sum(D1[u][0], D2[u][0]), e),
         bounded::Bounded(bounded::two_sum(D1[u][1], D2[u][1]), e),
         bounded::Bounded(bounded::two_sum(D1[u][2], D2[u][2]), e)}};
}

inline bool cert_bounded_seg_disjoint(
    const bounded::Point& bpa,
    const bounded::Point& bpb,
    const bounded::Point& bpc,
    const bounded::Point& bpp,
    const bounded::Point& bpq)
{
    const int bsp = bounded::orient(bpa, bpb, bpc, bpp).sign();
    const int bsq = bounded::orient(bpa, bpb, bpc, bpq).sign();
    if (bsp * bsq > 0) return true;
    if (bsp != 0 && bsq != 0) {
        const bounded::Point& bh = (bsp < 0) ? bpq : bpp;
        const bounded::Point& bl = (bsp < 0) ? bpp : bpq;
        if (bounded::orient(bpa, bpb, bl, bh).sign() < 0 ||
            bounded::orient(bpb, bpc, bl, bh).sign() < 0 ||
            bounded::orient(bpc, bpa, bl, bh).sign() < 0) {
            return true;
        }
    }
    const bounded::Point be1 = bpb - bpa, be2 = bpc - bpa;
    const std::array<bounded::Bounded, 3> bn = {
        {be1[1] * be2[2] - be1[2] * be2[1],
         be1[2] * be2[0] - be1[0] * be2[2],
         be1[0] * be2[1] - be1[1] * be2[0]}};
    int bdrop = 0;
    if (bn[1].mag() > bn[bdrop].mag()) bdrop = 1;
    if (bn[2].mag() > bn[bdrop].mag()) bdrop = 2;
    const int bod = bn[bdrop].sign();
    if (bod != 0) {
        const int bu1 = (bdrop + 1) % 3, bu2 = (bdrop + 2) % 3;
        const auto bo2 =
            [bu1, bu2](const bounded::Point& u, const bounded::Point& v, const bounded::Point& w) {
                return ((v[bu1] - u[bu1]) * (w[bu2] - u[bu2]) -
                        (v[bu2] - u[bu2]) * (w[bu1] - u[bu1]))
                    .sign();
            };
        if (bod * bo2(bpa, bpb, bpp) < 0 && bod * bo2(bpa, bpb, bpq) < 0) return true;
        if (bod * bo2(bpb, bpc, bpp) < 0 && bod * bo2(bpb, bpc, bpq) < 0) return true;
        if (bod * bo2(bpc, bpa, bpp) < 0 && bod * bo2(bpc, bpa, bpq) < 0) return true;
        const int bsa = bo2(bpp, bpq, bpa);
        if (bsa != 0 && bsa == bo2(bpp, bpq, bpb) && bsa == bo2(bpp, bpq, bpc)) return true;
    }
    return false;
}

/// Normalized 106-bit relative vector `(emit_pos[u] - emit_pos[ref]) * 2^(-e_vec)` so its
/// L_inf norm lies in [0.5, 1.0). Exact sign-preserving for multilinear determinants & cross products.
bool cert_exp_vec_norm(
    bounded::Point& out_bp,
    const std::vector<VolumePoint>& verts,
    const uint32_t u,
    const uint32_t ref)
{
    CertExpVal ev[3];
    int e_max = std::numeric_limits<int>::min();
    const VolumePoint& pw = verts[u];
    const VolumePoint& pr = verts[ref];
    for (int d = 0; d < 3; ++d) {
        ev[d] = cert_exp_diff_axis(pw, pr, d);
        if (!ev[d].ok) return false;
        if (!ev[d].zero) e_max = std::max(e_max, ev[d].exp);
    }
    if (e_max == std::numeric_limits<int>::min()) return false;
    for (int d = 0; d < 3; ++d) {
        if (ev[d].zero) {
            out_bp[d] = bounded::Bounded(0.0);
            continue;
        }
        const int sh = ev[d].exp - e_max; // <= 0
        if (sh < -900) {
            out_bp[d] = bounded::Bounded(bounded::DD{0.0, 0.0}, 0x1p-898);
        } else {
            const double hi = cert_fast_ldexp(ev[d].v.hi, sh);
            const double lo = cert_fast_ldexp(ev[d].v.lo, sh);
            const double e = bounded::up(
                cert_fast_ldexp(ev[d].e, sh) + (ev[d].v.lo != 0.0 && lo == 0.0 ? DBL_MIN : 0.0));
            if (!std::isfinite(hi) || !std::isfinite(lo) || !std::isfinite(e)) return false;
            out_bp[d] = bounded::Bounded(bounded::DD{hi, lo}, e);
        }
    }
    return true;
}

/// Cyclic shift (0, 1, or 2) of triangle (a, b, c) placing an endpoint of its shortest edge first,
/// avoiding needle-triangle cancellation when forming (v1 - v0) x (v2 - v0).
int cert_tri_short_shift(
    const std::vector<VolumePoint>& verts,
    const uint32_t a,
    const uint32_t b,
    const uint32_t c)
{
    const uint32_t v[3] = {a, b, c};
    const auto edge_l2 = [&](const int i) {
        const VolumePoint& p0 = verts[v[i]];
        const VolumePoint& p1 = verts[v[(i + 1) % 3]];
        const Eigen::Vector3d d0 = p1.position - p0.position;
        const double s0 = d0.squaredNorm();
        if (s0 > 0.0) return std::make_pair(0, s0);
        const size_t nt = std::max(p0.tail.size(), p1.tail.size());
        for (size_t k = 0; k < nt; ++k) {
            const Eigen::Vector3d t0 = k < p0.tail.size() ? p0.tail[k] : Eigen::Vector3d::Zero();
            const Eigen::Vector3d t1 = k < p1.tail.size() ? p1.tail[k] : Eigen::Vector3d::Zero();
            const double sk = (t1 - t0).squaredNorm();
            if (sk > 0.0) return std::make_pair(-int(k + 1), sk);
        }
        return std::make_pair(-1000000, 0.0);
    };
    int best = 0;
    auto bval = edge_l2(0);
    for (int i = 1; i < 3; ++i) {
        const auto cur = edge_l2(i);
        if (cur < bval) {
            bval = cur;
            best = i;
        }
    }
    return best;
}

/// Certified sign of orient3d(a, b, c, p) from exact VolumePoint expansions using shortest-edge
/// origin and per-vector exponent normalization (immune to needle cancellation and underflow).
int cert_exp_orient3_sign(
    const std::vector<VolumePoint>& verts,
    const uint32_t a,
    const uint32_t b,
    const uint32_t c,
    const uint32_t p)
{
    const uint32_t tri[3] = {a, b, c};
    const int sh = cert_tri_short_shift(verts, a, b, c);
    const uint32_t v0 = tri[sh], v1 = tri[(sh + 1) % 3], v2 = tri[(sh + 2) % 3];
    bounded::Point e1, e2, ep;
    if (!cert_exp_vec_norm(e1, verts, v1, v0) || !cert_exp_vec_norm(e2, verts, v2, v0) ||
        !cert_exp_vec_norm(ep, verts, p, v0)) {
        return 0;
    }
    return bounded::det3(e1, e2, ep).sign();
}

/// Certified sign of orient3d(a, b, ql, ph) = det(b - a, ql - a, ph - ql) using per-vector
/// normalization so tiny edge (a, b) or tiny segment (ql, ph) suffers zero cancellation.
int cert_exp_edge_orient3_sign(
    const std::vector<VolumePoint>& verts,
    const uint32_t a,
    const uint32_t b,
    const uint32_t ql,
    const uint32_t ph)
{
    bounded::Point e_ab, e_aq, e_qp;
    if (!cert_exp_vec_norm(e_ab, verts, b, a) || !cert_exp_vec_norm(e_aq, verts, ql, a) ||
        !cert_exp_vec_norm(e_qp, verts, ph, ql)) {
        return 0;
    }
    return bounded::det3(e_ab, e_aq, e_qp).sign();
}

/// Exact cone/half-space rejection for ray `q` against convex cone `(e1, e2)` (all relative to
/// shared vertex `va`). Works even for 10^-200 degenerate needle triangles without needing orient3d.
inline bool cert_bounded_cone_reject(
    const bounded::Point& e1,
    const bounded::Point& e2,
    const bounded::Point& q)
{
    // Axis half-space separation: e1[d] and e2[d] strictly opposite to q[d]
    for (int d = 0; d < 3; ++d) {
        const int sq = q[d].sign();
        if (sq != 0 && e1[d].sign() == -sq && e2[d].sign() == -sq) return true;
    }
    // Plane through va normal to q: q . e1 < 0 and q . e2 < 0
    const bounded::Bounded d1 = q[0] * e1[0] + q[1] * e1[1] + q[2] * e1[2];
    const bounded::Bounded d2 = q[0] * e2[0] + q[1] * e2[1] + q[2] * e2[2];
    if (d1.sign() < 0 && d2.sign() < 0) return true;
    // 2D cone separation on any coordinate projection:
    // if q = a*e1 + b*e2 (a,b >= 0) then cross(e1,q)*cross(q,e2) = a*b*cross(e1,e2)^2 >= 0,
    // so cross(e1,q)*cross(q,e2) < 0 proves q is strictly outside the 3D cone even if
    // cross(e1,e2)=0!
    constexpr int axes[3][2] = {{0, 1}, {1, 2}, {2, 0}};
    for (const auto& ax : axes) {
        const int u1 = ax[0], u2 = ax[1];
        const int bs1 = (e1[u1] * q[u2] - e1[u2] * q[u1]).sign();
        const int bs2 = (q[u1] * e2[u2] - q[u2] * e2[u1]).sign();
        if (bs1 * bs2 < 0) return true;
        const int bod = (e1[u1] * e2[u2] - e1[u2] * e2[u1]).sign();
        if (bod != 0 && (bod * bs1 < 0 || bod * bs2 < 0)) return true;
    }
    return false;
}

inline bool cert_bounded_wedge_reject(
    const bounded::Point& bpa,
    const bounded::Point& bpb,
    const bounded::Point& bpc,
    const bounded::Point& bpq)
{
    if (bounded::orient(bpa, bpb, bpc, bpq).sign() != 0) return true;
    const bounded::Point be1 = bpb - bpa, be2 = bpc - bpa, bq = bpq - bpa;
    return cert_bounded_cone_reject(be1, be2, bq);
}

/// Whether two triangles sharing a vertex (shifted to the origin; b0, b1 the other corners of one,
/// b2, b3 of the other) meet only there, in 106-bit bounded arithmetic:
/// checks axis half-spaces, 3D plane separation, 2D edge-ray separation, and 2D gap-bisector
/// linear separation (handling 180-deg collinear edges).
inline bool cert_bounded_cone_pair_sep(
    const bounded::Point& b0,
    const bounded::Point& b1,
    const bounded::Point& b2,
    const bounded::Point& b3)
{
    for (int d = 0; d < 3; ++d) {
        const int s0 = b0[d].sign(), s1 = b1[d].sign();
        const int t0 = b2[d].sign(), t1 = b3[d].sign();
        if (s0 != 0 && s0 == s1 && t0 == -s0 && t1 == -s0) return true;
    }
    const int bstd = bounded::det3(b0, b1, b2).sign();
    if (bstd != 0 && bstd == bounded::det3(b0, b1, b3).sign()) return true;
    const int btsb = bounded::det3(b2, b3, b0).sign();
    if (btsb != 0 && btsb == bounded::det3(b2, b3, b1).sign()) return true;
    constexpr int axes[3][2] = {{0, 1}, {1, 2}, {2, 0}};
    for (const auto& ax : axes) {
        const int u1 = ax[0], u2 = ax[1];
        const auto c2 = [u1, u2](const bounded::Point& u, const bounded::Point& v) {
            return (u[u1] * v[u2] - u[u2] * v[u1]).sign();
        };
        const auto b_ray_sep = [&](const bounded::Point& r,
                                   const bounded::Point& o,
                                   const bounded::Point& p,
                                   const bounded::Point& q) {
            const int so = c2(r, o);
            return so != 0 && c2(r, p) == -so && c2(r, q) == -so;
        };
        if (b_ray_sep(b0, b1, b2, b3) || b_ray_sep(b1, b0, b2, b3) || b_ray_sep(b2, b3, b0, b1) ||
            b_ray_sep(b3, b2, b0, b1)) {
            return true;
        }
        // Gap-bisector 2D linear separation at the shared vertex (handles 180-deg collinear edges):
        // any fixed double direction (wx, wy) strictly separating (b0, b1) from (b2, b3) proves
        // the cones meet only at the origin.
        auto unit2 = [u1, u2](const bounded::Point& p) -> std::array<double, 2> {
            const double x = p[u1].v.hi, y = p[u2].v.hi;
            const double n = std::hypot(x, y);
            if (!(n > 0.0) || !std::isfinite(n)) return {{0.0, 0.0}};
            return {{x / n, y / n}};
        };
        const std::array<double, 2> u[4] = {unit2(b0), unit2(b1), unit2(b2), unit2(b3)};
        const auto try_dir = [&](const double wx, const double wy) -> bool {
            if (!std::isfinite(wx) || !std::isfinite(wy) || (wx == 0.0 && wy == 0.0)) return false;
            const bounded::Bounded bwx(wx), bwy(wy);
            const int d0 = (bwx * b0[u1] + bwy * b0[u2]).sign();
            if (d0 == 0) return false;
            if ((bwx * b1[u1] + bwy * b1[u2]).sign() != d0) return false;
            if ((bwx * b2[u1] + bwy * b2[u2]).sign() != -d0) return false;
            return (bwx * b3[u1] + bwy * b3[u2]).sign() == -d0;
        };
        if (try_dir(
                (u[0][0] + u[1][0]) - (u[2][0] + u[3][0]),
                (u[0][1] + u[1][1]) - (u[2][1] + u[3][1]))) {
            return true;
        }
        for (int is = 0; is < 2; ++is) {
            for (int it = 2; it < 4; ++it) {
                const double gx = u[is][0] + u[it][0], gy = u[is][1] + u[it][1];
                if (try_dir(-gy, gx)) return true;
            }
        }
    }
    return false;
}

/// Whether two triangles sharing an edge, from the origin to e_ab, with third corners e_ac and
/// e_ad (all relative to that end of the edge), meet only along it: they are not coplanar, or
/// the third corners are on opposite sides of the edge in a projection.
inline bool cert_bounded_edge_pair_sep(
    const bounded::Point& e_ab,
    const bounded::Point& e_ac,
    const bounded::Point& e_ad)
{
    if (bounded::det3(e_ab, e_ac, e_ad).sign() != 0) return true;
    constexpr int axes[3][2] = {{0, 1}, {1, 2}, {2, 0}};
    for (const auto& ax : axes) {
        const int u1 = ax[0], u2 = ax[1];
        const int sc = (e_ab[u1] * e_ac[u2] - e_ab[u2] * e_ac[u1]).sign();
        if (sc != 0 && sc * (e_ab[u1] * e_ad[u2] - e_ab[u2] * e_ad[u1]).sign() < 0) return true;
    }
    return false;
}

/// Whether the triangles (origin, bp[0], bp[1]) and (bp[2], bp[3], bp[4]) are disjoint: their
/// boxes apart, one strictly on one side of the other's plane, or, in a projection, one
/// strictly outside an edge line of the other.
inline bool cert_bounded_tris_disjoint(const bounded::Point (&bp)[5])
{
    const bounded::Point bzero = {
        {bounded::Bounded(0.0), bounded::Bounded(0.0), bounded::Bounded(0.0)}};
    for (int d = 0; d < 3; ++d) {
        const double slo = std::min({0.0, bp[0][d].lower(), bp[1][d].lower()});
        const double shi = std::max({0.0, bp[0][d].upper(), bp[1][d].upper()});
        const double tlo = std::min({bp[2][d].lower(), bp[3][d].lower(), bp[4][d].lower()});
        const double thi = std::max({bp[2][d].upper(), bp[3][d].upper(), bp[4][d].upper()});
        if (shi < tlo || thi < slo) return true;
    }
    const int bst = bounded::orient(bp[2], bp[3], bp[4], bzero).sign();
    if (bst != 0 && bst == bounded::orient(bp[2], bp[3], bp[4], bp[0]).sign() &&
        bst == bounded::orient(bp[2], bp[3], bp[4], bp[1]).sign()) {
        return true;
    }
    const int bts = bounded::orient(bzero, bp[0], bp[1], bp[2]).sign();
    if (bts != 0 && bts == bounded::orient(bzero, bp[0], bp[1], bp[3]).sign() &&
        bts == bounded::orient(bzero, bp[0], bp[1], bp[4]).sign()) {
        return true;
    }
    constexpr int axes[3][2] = {{0, 1}, {1, 2}, {2, 0}};
    const bounded::Point* sv_p[3] = {&bzero, &bp[0], &bp[1]};
    const bounded::Point* tv_p[3] = {&bp[2], &bp[3], &bp[4]};
    for (const auto& ax : axes) {
        const int u1 = ax[0], u2 = ax[1];
        const auto bsep = [u1,
                           u2](const bounded::Point* const A[3], const bounded::Point* const B[3]) {
            const auto o2 =
                [u1,
                 u2](const bounded::Point& u, const bounded::Point& v, const bounded::Point& w) {
                    return (v[u1] - u[u1]) * (w[u2] - u[u2]) - (v[u2] - u[u2]) * (w[u1] - u[u1]);
                };
            for (int k = 0; k < 3; ++k) {
                const auto& u = *A[k];
                const auto& v = *A[(k + 1) % 3];
                const auto& w = *A[(k + 2) % 3];
                const auto fw = o2(u, v, w);
                const auto f0 = o2(u, v, *B[0]);
                const auto f1 = o2(u, v, *B[1]);
                const auto f2 = o2(u, v, *B[2]);
                const double a_lo = std::min(0.0, fw.lower());
                const double a_hi = std::max(0.0, fw.upper());
                const double b_lo = std::min({f0.lower(), f1.lower(), f2.lower()});
                const double b_hi = std::max({f0.upper(), f1.upper(), f2.upper()});
                if (b_lo > a_hi || b_hi < a_lo) return true;
            }
            return false;
        };
        if (bsep(sv_p, tv_p) || bsep(tv_p, sv_p)) return true;
    }
    return false;
}

/// Whether triangles s and t meet other than where they share corners (exactly, at x_at),
/// filtered in doubles d_at (error at most err a coordinate), then in double-doubles (d1, d2, e2),
/// expansions (vp) or integers (fx, by corner: x_at on a grid, one for all).
template <typename XAt, typename DAt>
bool cert_triangles_meet(
    const std::array<uint32_t, 3>& s,
    const std::array<uint32_t, 3>& t,
    XAt&& x_at,
    DAt&& d_at,
    const double err,
    const std::vector<CertDP>* d1_opt = nullptr,
    const std::vector<CertDP>* d2_opt = nullptr,
    const std::vector<double>* e2_opt = nullptr,
    const std::vector<VolumePoint>* vp_opt = nullptr,
    const std::array<const fixed::Point*, 6>* fx_opt = nullptr)
{
    std::array<uint32_t, 3> shared_v = {{0, 0, 0}};
    size_t n_shared = 0;
    for (const uint32_t a : s) {
        for (const uint32_t b : t) {
            if (a == b) shared_v[n_shared++] = a;
        }
    }
    if (n_shared >= 3) return false;
    const bounded::Point bzero = {
        {bounded::Bounded(0.0), bounded::Bounded(0.0), bounded::Bounded(0.0)}};
    // The exact predicates, by corners: from the integers where they are certain of a sign, so
    // that the rationals are left with the zeros, and what is finer than the grid.
    const auto fx = [&](const uint32_t v) -> const fixed::Point& { return *(*fx_opt)[v]; };
    const auto det_sign =
        [&](const uint32_t a, const uint32_t b, const uint32_t c, const uint32_t d) -> int {
        if (fx_opt) {
            const int o = fixed::orient3(fx(a), fx(b), fx(c), fx(d));
            if (o != 0) return o;
        }
        return exact_det_sign(x_at(a), x_at(b), x_at(c), x_at(d));
    };
    const auto orient2_sign = [&](const uint32_t a,
                                  const uint32_t b,
                                  const uint32_t c,
                                  const int u1,
                                  const int u2) -> int {
        if (fx_opt) {
            const int o = fixed::orient2(fx(a), fx(b), fx(c), u1, u2);
            if (o != 0) return o;
        }
        return exact_orient2d_sign(x_at(a), x_at(b), x_at(c), u1, u2);
    };
    // An axis to drop along which (a, b, c) keeps an area, and its sign (0: it has none).
    const auto drop_axis =
        [&](const uint32_t a, const uint32_t b, const uint32_t c, int& drop, int& o) {
            const QPoint &xa = x_at(a), &xb = x_at(b), &xc = x_at(c);
            if (fx_opt) {
                for (drop = 0; drop < 3; ++drop) {
                    o = fixed::orient2(fx(a), fx(b), fx(c), (drop + 1) % 3, (drop + 2) % 3);
                    if (o != 0) return;
                }
                dominant_cross_axis(xa, xb, xc, to_d(xa), to_d(xb), to_d(xc), drop, o);
                return;
            }
            const CertDP da = d_at(a), db = d_at(b), dc = d_at(c);
            dominant_cross_axis(
                xa,
                xb,
                xc,
                Eigen::Vector3d(da[0], da[1], da[2]),
                Eigen::Vector3d(db[0], db[1], db[2]),
                Eigen::Vector3d(dc[0], dc[1], dc[2]),
                drop,
                o);
        };
    // Fast exact 1-shot pair filters BEFORE looping over all 6 edges.
    if (n_shared == 2) {
        // Two triangles s=(a,b,vc), t=(a,b,vd) sharing edge (a,b) meet improperly iff they are
        // coplanar and vc, vd lie on the same side of line(a,b).
        const uint32_t ea = shared_v[0], eb = shared_v[1];
        uint32_t vc = s[0], vd = t[0];
        for (const uint32_t v : s) {
            if (v != ea && v != eb) vc = v;
        }
        for (const uint32_t v : t) {
            if (v != ea && v != eb) vd = v;
        }
        const CertDP da = d_at(ea), db = d_at(eb), dc = d_at(vc), dd = d_at(vd);
        if (cert_orient3_d(da, db, dc, dd, err) != 0) return false;
        for (int drop = 0; drop < 3; ++drop) {
            const auto A = cert_proj_d(da, drop), B = cert_proj_d(db, drop),
                       C = cert_proj_d(dc, drop), D = cert_proj_d(dd, drop);
            const int sc = cert_orient2_d(A, B, C, err);
            if (sc != 0 && sc * cert_orient2_d(A, B, D, err) < 0) return false;
        }
        if (fx_opt) {
            if (fixed::apart_but_edge(fx(ea), fx(eb), fx(vc), fx(vd))) return false;
        } else if (vp_opt) {
            bounded::Point e_ab, e_ac, e_ad;
            if (cert_exp_vec_norm(e_ab, *vp_opt, eb, ea) &&
                cert_exp_vec_norm(e_ac, *vp_opt, vc, ea) &&
                cert_exp_vec_norm(e_ad, *vp_opt, vd, ea) &&
                cert_bounded_edge_pair_sep(e_ab, e_ac, e_ad)) {
                return false;
            }
            if (cert_exp_orient3_sign(*vp_opt, ea, eb, vc, vd) != 0) return false;
        }
        if (det_sign(ea, eb, vc, vd) != 0) return false;
        int drop = 0, o = 0;
        drop_axis(ea, eb, vc, drop, o);
        if (o == 0) return false;
        const int u1 = (drop + 1) % 3, u2 = (drop + 2) % 3;
        const int od = orient2_sign(ea, eb, vd, u1, u2);
        if (od != 0) return o * od > 0;
        // Degenerate t falls through to general exact test below.
    } else if (n_shared == 1) {
        // Two triangles s=(va,sb,sc), t=(va,td,te) sharing one vertex va: 1-shot plane, half-space,
        // and 2D ray-cone separation BEFORE falling through to 6 edge tests.
        const uint32_t va = shared_v[0];
        uint32_t sb = 0, sc = 0, td = 0, te = 0;
        {
            int si = 0, ti = 0;
            for (const uint32_t v : s) {
                if (v != va) (si++ == 0 ? sb : sc) = v;
            }
            for (const uint32_t v : t) {
                if (v != va) (ti++ == 0 ? td : te) = v;
            }
        }
        const CertDP da = d_at(va), dsb = d_at(sb), dsc = d_at(sc), dtd = d_at(td), dte = d_at(te);
        // 1-shot double plane separation (both directions)
        const int std0 = cert_orient3_d(da, dsb, dsc, dtd, err);
        if (std0 != 0 && std0 == cert_orient3_d(da, dsb, dsc, dte, err)) return false;
        const int tsb0 = cert_orient3_d(da, dtd, dte, dsb, err);
        if (tsb0 != 0 && tsb0 == cert_orient3_d(da, dtd, dte, dsc, err)) return false;
        // 1-shot double 2D ray separation at va (both directions)
        for (int drop = 0; drop < 3; ++drop) {
            const auto A = cert_proj_d(da, drop), B = cert_proj_d(dsb, drop),
                       C = cert_proj_d(dsc, drop), D = cert_proj_d(dtd, drop),
                       E = cert_proj_d(dte, drop);
            const auto ray_sep = [&](const std::array<double, 2>& r,
                                     const std::array<double, 2>& o,
                                     const std::array<double, 2>& p,
                                     const std::array<double, 2>& q) {
                const int so = cert_orient2_d(A, r, o, err);
                return so != 0 && cert_orient2_d(A, r, p, err) == -so &&
                       cert_orient2_d(A, r, q, err) == -so;
            };
            if (ray_sep(B, C, D, E) || ray_sep(C, B, D, E) || ray_sep(D, E, B, C) ||
                ray_sep(E, D, B, C)) {
                return false;
            }
        }
        if (fx_opt) {
            if (fixed::apart_but_corner(fx(va), fx(sb), fx(sc), fx(td), fx(te))) return false;
        } else if (vp_opt) {
            const uint32_t ids[4] = {sb, sc, td, te};
            bounded::Point bp[4];
            CertDP dp[4];
            double err_r = 0.0;
            if (cert_scale_exp_vecs(bp, dp, err_r, *vp_opt, va, ids, 4)) {
                const CertDP z0 = {{0.0, 0.0, 0.0}};
                const int rstd = cert_orient3_d(z0, dp[0], dp[1], dp[2], err_r);
                if (rstd != 0 && rstd == cert_orient3_d(z0, dp[0], dp[1], dp[3], err_r)) {
                    return false;
                }
                const int rtsb = cert_orient3_d(z0, dp[2], dp[3], dp[0], err_r);
                if (rtsb != 0 && rtsb == cert_orient3_d(z0, dp[2], dp[3], dp[1], err_r)) {
                    return false;
                }
                // Axis half-spaces, planes and lines through va, in 106-bit bounded
                // coordinates
                if (cert_bounded_cone_pair_sep(bp[0], bp[1], bp[2], bp[3])) return false;
            }
            // Per-vector normalized plane separation (immune to needle cancellation)
            const int nstd = cert_exp_orient3_sign(*vp_opt, va, sb, sc, td);
            if (nstd != 0 && nstd == cert_exp_orient3_sign(*vp_opt, va, sb, sc, te)) return false;
            const int ntsb = cert_exp_orient3_sign(*vp_opt, va, td, te, sb);
            if (ntsb != 0 && ntsb == cert_exp_orient3_sign(*vp_opt, va, td, te, sc)) return false;
        }
    } else if (n_shared == 0) {
        const CertDP s0 = d_at(s[0]), s1 = d_at(s[1]), s2 = d_at(s[2]);
        const CertDP t0 = d_at(t[0]), t1 = d_at(t[1]), t2 = d_at(t[2]);
        // 1-shot double plane separation (both directions)
        const int st0 = cert_orient3_d(t0, t1, t2, s0, err);
        if (st0 != 0 && st0 == cert_orient3_d(t0, t1, t2, s1, err) &&
            st0 == cert_orient3_d(t0, t1, t2, s2, err)) {
            return false;
        }
        const int ts0 = cert_orient3_d(s0, s1, s2, t0, err);
        if (ts0 != 0 && ts0 == cert_orient3_d(s0, s1, s2, t1, err) &&
            ts0 == cert_orient3_d(s0, s1, s2, t2, err)) {
            return false;
        }
        // 1-shot double 2D SAT on best projection (separates disjoint coplanar triangles in 1 shot)
        const auto sat_2d_d = [&](const CertDP& a0,
                                  const CertDP& a1,
                                  const CertDP& a2,
                                  const CertDP& b0,
                                  const CertDP& b1,
                                  const CertDP& b2,
                                  const double eb) -> bool {
            const int d0 = cert_best_drop_d(a0, a1, a2);
            const auto tri_sep = [&](const std::array<double, 2>& u,
                                     const std::array<double, 2>& v,
                                     const std::array<double, 2>& w,
                                     const std::array<double, 2>& p,
                                     const std::array<double, 2>& q,
                                     const std::array<double, 2>& r) {
                const auto [fw, bw] = cert_orient2_val_bound(u, v, w, eb);
                const auto [fp, bp] = cert_orient2_val_bound(u, v, p, eb);
                const auto [fq, bq] = cert_orient2_val_bound(u, v, q, eb);
                const auto [fr, br] = cert_orient2_val_bound(u, v, r, eb);
                if (bw >= 1e200 || bp >= 1e200 || bq >= 1e200 || br >= 1e200) return false;
                const double t_lo = std::min(0.0, fw - bw), t_hi = std::max(0.0, fw + bw);
                const double b_lo = std::min({fp - bp, fq - bq, fr - br});
                const double b_hi = std::max({fp + bp, fq + bq, fr + br});
                return b_lo > t_hi || b_hi < t_lo;
            };
            for (int step = 0; step < 3; ++step) {
                const int drop = (d0 + step) % 3;
                const auto A0 = cert_proj_d(a0, drop), A1 = cert_proj_d(a1, drop),
                           A2 = cert_proj_d(a2, drop);
                const auto B0 = cert_proj_d(b0, drop), B1 = cert_proj_d(b1, drop),
                           B2 = cert_proj_d(b2, drop);
                if (tri_sep(A0, A1, A2, B0, B1, B2) || tri_sep(A1, A2, A0, B0, B1, B2) ||
                    tri_sep(A2, A0, A1, B0, B1, B2) || tri_sep(B0, B1, B2, A0, A1, A2) ||
                    tri_sep(B1, B2, B0, A0, A1, A2) || tri_sep(B2, B0, B1, A0, A1, A2)) {
                    return true;
                }
            }
            return false;
        };
        if (sat_2d_d(s0, s1, s2, t0, t1, t2, err)) return false;
        // 1-shot expansion-shifted AABB + plane + 2D SAT for disjoint pairs (computes shifts ONCE!)
        if (fx_opt) {
            if (fixed::apart(
                    {{&fx(s[0]), &fx(s[1]), &fx(s[2])}},
                    {{&fx(t[0]), &fx(t[1]), &fx(t[2])}})) {
                return false;
            }
        } else if (vp_opt) {
            const uint32_t ids[5] = {s[1], s[2], t[0], t[1], t[2]};
            bounded::Point bp[5];
            CertDP dp[5];
            double err_r = 0.0;
            if (cert_scale_exp_vecs(bp, dp, err_r, *vp_opt, s[0], ids, 5)) {
                const CertDP z0 = {{0.0, 0.0, 0.0}};
                // Shifted 3D AABB check in exact bounded intervals
                for (int d = 0; d < 3; ++d) {
                    const double slo = std::min({0.0, bp[0][d].lower(), bp[1][d].lower()});
                    const double shi = std::max({0.0, bp[0][d].upper(), bp[1][d].upper()});
                    const double tlo =
                        std::min({bp[2][d].lower(), bp[3][d].lower(), bp[4][d].lower()});
                    const double thi =
                        std::max({bp[2][d].upper(), bp[3][d].upper(), bp[4][d].upper()});
                    if (shi < tlo || thi < slo) return false;
                }
                // Shifted double plane + 2D SAT
                const int rst = cert_orient3_d(dp[2], dp[3], dp[4], z0, err_r);
                if (rst != 0 && rst == cert_orient3_d(dp[2], dp[3], dp[4], dp[0], err_r) &&
                    rst == cert_orient3_d(dp[2], dp[3], dp[4], dp[1], err_r)) {
                    return false;
                }
                const int rts = cert_orient3_d(z0, dp[0], dp[1], dp[2], err_r);
                if (rts != 0 && rts == cert_orient3_d(z0, dp[0], dp[1], dp[3], err_r) &&
                    rts == cert_orient3_d(z0, dp[0], dp[1], dp[4], err_r)) {
                    return false;
                }
                if (sat_2d_d(z0, dp[0], dp[1], dp[2], dp[3], dp[4], err_r)) return false;
                // Shifted 106-bit bounded plane + 2D SAT
                if (cert_bounded_tris_disjoint(bp)) return false;
            }
        }
    }
    const auto allowed = [&](const QPoint& x) {
        if (n_shared == 0) return false;
        if (n_shared == 1) return QPointEq()(x, x_at(shared_v[0]));
        const QPoint& pa = x_at(shared_v[0]);
        const QPoint& pb = x_at(shared_v[1]);
        return QPointEq()(x, pa) || QPointEq()(x, pb) || cert_inside_segment(pa, pb, x);
    };
    const auto in_tri_v = [](const std::array<uint32_t, 3>& tri, const uint32_t v) -> int {
        for (int i = 0; i < 3; ++i) {
            if (tri[i] == v) return i;
        }
        return -1;
    };
    const auto is_sv = [&](const uint32_t v) {
        return (n_shared >= 1 && v == shared_v[0]) || (n_shared == 2 && v == shared_v[1]);
    };
    const auto seg_tri = [&](const uint32_t ip,
                             const uint32_t iq,
                             const uint32_t ia,
                             const uint32_t ib,
                             const uint32_t ic) -> bool {
        const CertDP pd = d_at(ip), qd = d_at(iq);
        const CertDP ad = d_at(ia), bd = d_at(ib), cd = d_at(ic);
        if (cert_disjoint_d(pd, qd, ad, bd, cd, err)) return false;
        if (d1_opt && d2_opt && e2_opt) {
            const uint32_t ids[4] = {ib, ic, ip, iq};
            CertDP sr_dd[4];
            double err_dd = 0.0;
            if (cert_scale_dd_vecs(sr_dd, *d1_opt, *d2_opt, *e2_opt, ia, ids, 4, err_dd)) {
                const CertDP zero = {{0.0, 0.0, 0.0}};
                if (cert_disjoint_d(sr_dd[2], sr_dd[3], zero, sr_dd[0], sr_dd[1], err_dd)) {
                    return false;
                }
            }
            // Full 106-bit bounded DD filter directly from (D1, D2, E2) with zero GMP calls
            const bounded::Point bpa = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, ia);
            const bounded::Point bpb = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, ib);
            const bounded::Point bpc = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, ic);
            const bounded::Point bpp = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, ip);
            const bounded::Point bpq = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, iq);
            if (cert_bounded_seg_disjoint(bpa, bpb, bpc, bpp, bpq)) return false;
        }
        if (vp_opt) {
            const uint32_t tri_v[3] = {ia, ib, ic};
            const int sh = cert_tri_short_shift(*vp_opt, ia, ib, ic);
            const uint32_t v0 = tri_v[sh], v1 = tri_v[(sh + 1) % 3], v2 = tri_v[(sh + 2) % 3];
            const uint32_t ids[4] = {v1, v2, ip, iq};
            bounded::Point bp_rel[4];
            CertDP d_rel[4];
            double err_rel = 0.0;
            if (cert_scale_exp_vecs(bp_rel, d_rel, err_rel, *vp_opt, v0, ids, 4)) {
                const CertDP zero = {{0.0, 0.0, 0.0}};
                if (cert_disjoint_d(d_rel[2], d_rel[3], zero, d_rel[0], d_rel[1], err_rel)) {
                    return false;
                }
                if (cert_bounded_seg_disjoint(bzero, bp_rel[0], bp_rel[1], bp_rel[2], bp_rel[3])) {
                    return false;
                }
            }
            // Per-vector normalized 106-bit orient3d filter (zero needle cancellation / underflow)
            const int bsp = cert_exp_orient3_sign(*vp_opt, ia, ib, ic, ip);
            const int bsq = cert_exp_orient3_sign(*vp_opt, ia, ib, ic, iq);
            if (bsp * bsq > 0) return false;
            if (bsp != 0 && bsq != 0) {
                const uint32_t ql = (bsp < 0) ? ip : iq;
                const uint32_t ph = (bsp < 0) ? iq : ip;
                if (cert_exp_edge_orient3_sign(*vp_opt, ia, ib, ql, ph) < 0 ||
                    cert_exp_edge_orient3_sign(*vp_opt, ib, ic, ql, ph) < 0 ||
                    cert_exp_edge_orient3_sign(*vp_opt, ic, ia, ql, ph) < 0) {
                    return false;
                }
            }
        }
        const QPoint& p = x_at(ip);
        const QPoint& q = x_at(iq);
        const QPoint& a = x_at(ia);
        const QPoint& b = x_at(ib);
        const QPoint& c = x_at(ic);
        const int sp = det_sign(ia, ib, ic, ip);
        const int sq = det_sign(ia, ib, ic, iq);
        if (sp * sq > 0) return false;
        if (sp != 0 || sq != 0) {
            if (sp == 0 && is_sv(ip)) return false;
            if (sq == 0 && is_sv(iq)) return false;
            const bool flip = (sp < 0 || (sp == 0 && sq > 0));
            const uint32_t p_hi = flip ? iq : ip;
            const uint32_t q_lo = flip ? ip : iq;
            const int s_ab = det_sign(ia, ib, q_lo, p_hi);
            if (s_ab < 0) return false;
            const int s_bc = det_sign(ib, ic, q_lo, p_hi);
            if (s_bc < 0) return false;
            const int s_ca = det_sign(ic, ia, q_lo, p_hi);
            if (s_ca < 0) return false;
            if (n_shared == 0) return true;
            if (n_shared == 1) {
                const uint32_t sv = shared_v[0];
                if (sv == ia) return !(s_ab == 0 && s_ca == 0);
                if (sv == ib) return !(s_ab == 0 && s_bc == 0);
                if (sv == ic) return !(s_bc == 0 && s_ca == 0);
                return true;
            }
            if (is_sv(ia) && is_sv(ib)) return s_ab != 0;
            if (is_sv(ib) && is_sv(ic)) return s_bc != 0;
            if (is_sv(ic) && is_sv(ia)) return s_ca != 0;
            return true;
        }
        int drop = 0, o = 0;
        drop_axis(ia, ib, ic, drop, o);
        if (o == 0) return false;
        const int u1 = (drop + 1) % 3, u2 = (drop + 2) % 3;
        if (o * orient2_sign(ia, ib, ip, u1, u2) < 0 && o * orient2_sign(ia, ib, iq, u1, u2) < 0) {
            return false;
        }
        if (o * orient2_sign(ib, ic, ip, u1, u2) < 0 && o * orient2_sign(ib, ic, iq, u1, u2) < 0) {
            return false;
        }
        if (o * orient2_sign(ic, ia, ip, u1, u2) < 0 && o * orient2_sign(ic, ia, iq, u1, u2) < 0) {
            return false;
        }
        const int sa = orient2_sign(ip, iq, ia, u1, u2);
        const int sb = orient2_sign(ip, iq, ib, u1, u2);
        const int sc = orient2_sign(ip, iq, ic, u1, u2);
        if ((sa > 0 && sb > 0 && sc > 0) || (sa < 0 && sb < 0 && sc < 0)) return false;
        if ((sa >= 0 && sb >= 0 && sc >= 0) || (sa <= 0 && sb <= 0 && sc <= 0)) {
            if ((sa != 0 || is_sv(ia)) && (sb != 0 || is_sv(ib)) && (sc != 0 || is_sv(ic))) {
                return false;
            }
        }
        if (n_shared == 0) return true;
        const std::array<Rat, 2> A = {{a[u1], a[u2]}};
        const std::array<Rat, 2> B = {{b[u1], b[u2]}};
        const std::array<Rat, 2> C = {{c[u1], c[u2]}};
        const std::array<Rat, 2> P = {{p[u1], p[u2]}};
        const std::array<Rat, 2> R = {{q[u1], q[u2]}};
        Rat t0(0.), t1(1.);
        const std::array<std::array<Rat, 2>, 3> V = {{A, B, C}};
        const Rat qo = o > 0 ? Rat(1.) : Rat(-1.);
        for (int ei = 0; ei < 3; ++ei) {
            const auto& u = V[ei];
            const auto& w = V[(ei + 1) % 3];
            const auto fn = [&](const std::array<Rat, 2>& x) -> Rat {
                return qo * ((w[0] - u[0]) * (x[1] - u[1]) - (w[1] - u[1]) * (x[0] - u[0]));
            };
            const Rat f0 = fn(P), f1 = fn(R);
            if (f0.get_sign() < 0 && f1.get_sign() < 0) return false;
            if (f0.get_sign() >= 0 && f1.get_sign() >= 0) continue;
            const Rat tau = f0 / (f0 - f1);
            if (f0.get_sign() < 0) {
                if (tau > t0) t0 = tau;
            } else {
                if (tau < t1) t1 = tau;
            }
        }
        if (t0 > t1) return false;
        const Rat half(0.5);
        for (const Rat& tau : {t0, t1, (t0 + t1) * half}) {
            QPoint x;
            for (int d = 0; d < 3; ++d) x[d] = p[d] + tau * (q[d] - p[d]);
            if (!allowed(x)) return true;
        }
        return false;
    };
    const auto test_dir = [&](const std::array<uint32_t, 3>& e_of,
                              const std::array<uint32_t, 3>& tri) -> bool {
        for (int k = 0; k < 3; ++k) {
            const uint32_t ip = e_of[k], iq = e_of[(k + 1) % 3];
            const int tp = in_tri_v(tri, ip), tq = in_tri_v(tri, iq);
            if (tp >= 0 && tq >= 0) continue;
            if (tp >= 0 || tq >= 0) {
                const int idx = tp >= 0 ? tp : tq;
                const uint32_t other = tp >= 0 ? iq : ip;
                const uint32_t va = tri[idx], vb = tri[(idx + 1) % 3], vc = tri[(idx + 2) % 3];
                const auto wedge_reject = [](const CertDP& da,
                                             const CertDP& db,
                                             const CertDP& dc,
                                             const CertDP& dq,
                                             const double eb) {
                    if (cert_orient3_d(da, db, dc, dq, eb) != 0) return true;
                    const int drop = cert_best_drop_d(da, db, dc);
                    const auto Ad = cert_proj_d(da, drop), Bd = cert_proj_d(db, drop),
                               Cd = cert_proj_d(dc, drop);
                    const auto Qd = cert_proj_d(dq, drop);
                    const int od = cert_orient2_d(Ad, Bd, Cd, eb);
                    return od != 0 && (cert_orient2_d(Ad, Bd, Qd, eb) == -od ||
                                       cert_orient2_d(Cd, Ad, Qd, eb) == -od);
                };
                const CertDP da = d_at(va), db = d_at(vb), dc = d_at(vc), dq = d_at(other);
                if (wedge_reject(da, db, dc, dq, err)) continue;
                if (d1_opt && d2_opt && e2_opt) {
                    const uint32_t ids[3] = {vb, vc, other};
                    CertDP sr_dd[3];
                    double err_dd = 0.0;
                    if (cert_scale_dd_vecs(sr_dd, *d1_opt, *d2_opt, *e2_opt, va, ids, 3, err_dd)) {
                        const CertDP zero = {{0.0, 0.0, 0.0}};
                        if (wedge_reject(zero, sr_dd[0], sr_dd[1], sr_dd[2], err_dd)) continue;
                    }
                    // Full 106-bit bounded DD wedge filter directly from (D1, D2, E2)
                    const bounded::Point bpa = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, va);
                    const bounded::Point bpb = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, vb);
                    const bounded::Point bpc = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, vc);
                    const bounded::Point bpq = cert_dd_point(*d1_opt, *d2_opt, *e2_opt, other);
                    if (cert_bounded_wedge_reject(bpa, bpb, bpc, bpq)) continue;
                }
                if (vp_opt) {
                    bounded::Point e1_n, e2_n, q_n;
                    if (cert_exp_vec_norm(e1_n, *vp_opt, vb, va) &&
                        cert_exp_vec_norm(e2_n, *vp_opt, vc, va) &&
                        cert_exp_vec_norm(q_n, *vp_opt, other, va)) {
                        if (cert_bounded_cone_reject(e1_n, e2_n, q_n)) continue;
                    }
                    if (cert_exp_orient3_sign(*vp_opt, va, vb, vc, other) != 0) continue;
                }
                if (det_sign(va, vb, vc, other) != 0) continue;
                int drop = 0, o = 0;
                drop_axis(va, vb, vc, drop, o);
                if (o == 0) continue;
                const int u1 = (drop + 1) % 3, u2 = (drop + 2) % 3;
                if (o * orient2_sign(va, vb, other, u1, u2) < 0 ||
                    o * orient2_sign(vc, va, other, u1, u2) < 0) {
                    continue;
                }
            }
            if (seg_tri(ip, iq, tri[0], tri[1], tri[2])) return true;
        }
        return false;
    };
    return test_dir(s, t) || test_dir(t, s);
}

struct CertBvh
{
    struct Cluster
    {
        uint32_t ref_v = 0;
        int exp = 0;
        std::vector<uint32_t> orig; // local triangle index -> original triangle index
        std::vector<std::pair<CertDP, CertDP>> B;
        std::unique_ptr<CertBvh> sub;
    };

    struct Node
    {
        CertDP lo, hi;
        uint32_t begin = 0, end = 0;
        int left = -1, right = -1;
        int cluster = -1; // >= 0: shifted sub-BVH for sub-double tight clusters
        bool has_rem = true;
    };
    std::vector<uint32_t> ids;
    std::vector<Node> nodes;
    std::vector<int> roots;
    std::vector<Cluster> clusters;
    const std::vector<VolumePoint>* vp_ptr = nullptr;
    const std::vector<VolumeSurfaceMesh::Triangle>* tris_ptr = nullptr;

    static bool overlap(const CertDP& al, const CertDP& ah, const CertDP& bl, const CertDP& bh)
    {
        return ah[0] >= bl[0] && bh[0] >= al[0] && ah[1] >= bl[1] && bh[1] >= al[1] &&
               ah[2] >= bl[2] && bh[2] >= al[2];
    }

    static double max_span(const Node& nd)
    {
        return std::max({nd.hi[0] - nd.lo[0], nd.hi[1] - nd.lo[1], nd.hi[2] - nd.lo[2]});
    }

    static std::pair<double, double> exp_val_interval(const CertExpVal& ev, const int exp_ref)
    {
        constexpr double kInf = 1e300;
        if (!ev.ok) return {-kInf, kInf};
        if (ev.zero) return {0.0, 0.0};
        const int sh = ev.exp - exp_ref;
        if (sh > 900) {
            if (ev.v.hi > ev.e) return {1e270, kInf};
            if (ev.v.hi < -ev.e) return {-kInf, -1e270};
            return {-kInf, kInf};
        }
        if (sh < -900) return {-0x1p-898, 0x1p-898};
        const double hi = cert_fast_ldexp(ev.v.hi, sh);
        const double lo = cert_fast_ldexp(ev.v.lo, sh);
        const double e =
            bounded::up(cert_fast_ldexp(ev.e, sh) + (ev.v.lo != 0.0 && lo == 0.0 ? DBL_MIN : 0.0));
        if (!std::isfinite(hi) || !std::isfinite(lo) || !std::isfinite(e)) return {-kInf, kInf};
        const bounded::Bounded b(bounded::DD{hi, lo}, e);
        const double blo = b.lower(), bhi = b.upper();
        return {std::isfinite(blo) ? blo : -kInf, std::isfinite(bhi) ? bhi : kInf};
    }

    std::pair<CertDP, CertDP> tri_shifted_box(const Cluster& cl, const uint32_t orig_ti) const
    {
        CertDP ql = {{1e300, 1e300, 1e300}}, qh = {{-1e300, -1e300, -1e300}};
        const VolumePoint& pref = (*vp_ptr)[cl.ref_v];
        for (const uint32_t v : (*tris_ptr)[orig_ti].v) {
            const VolumePoint& pw = (*vp_ptr)[v];
            for (int d = 0; d < 3; ++d) {
                const auto [lo, hi] = exp_val_interval(cert_exp_diff_axis(pw, pref, d), cl.exp);
                ql[d] = std::min(ql[d], lo);
                qh[d] = std::max(qh[d], hi);
            }
        }
        return {ql, qh};
    }

    void build(
        const std::vector<std::pair<CertDP, CertDP>>& B,
        const std::vector<char>* active = nullptr,
        const std::vector<VolumePoint>* vp_opt = nullptr,
        const std::vector<VolumeSurfaceMesh::Triangle>* tris_opt = nullptr,
        const std::vector<uint32_t>* orig_map = nullptr,
        const int depth = 0)
    {
        ids.clear();
        nodes.clear();
        roots.clear();
        clusters.clear();
        vp_ptr = vp_opt;
        tris_ptr = tris_opt;
        if (B.empty()) return;
        const auto to_orig = [&](const uint32_t loc_id) -> uint32_t {
            return orig_map ? (*orig_map)[loc_id] : loc_id;
        };
        std::vector<CertDP> cent(B.size());
        std::map<int, std::vector<uint32_t>> tiers;
        for (uint32_t i = 0; i < uint32_t(B.size()); ++i) {
            double ext = 0.0;
            for (int d = 0; d < 3; ++d) {
                cent[i][d] = 0.5 * (B[i].first[d] + B[i].second[d]);
                ext = std::max(ext, B[i].second[d] - B[i].first[d]);
            }
            int tier = -1000;
            if (ext > 0.0 && std::isfinite(ext)) {
                int exp2 = 0;
                std::frexp(ext, &exp2);
                tier = exp2 >= 0 ? (exp2 / 3) : ((exp2 - 2) / 3);
            }
            tiers[tier].push_back(i);
        }
        ids.reserve(B.size());
        std::vector<std::pair<uint32_t, uint32_t>> ranges;
        ranges.reserve(tiers.size());
        for (auto& [tkey, vec] : tiers) {
            (void)tkey;
            const uint32_t beg = uint32_t(ids.size());
            ids.insert(ids.end(), vec.begin(), vec.end());
            ranges.emplace_back(beg, uint32_t(ids.size()));
        }
        nodes.reserve(2 * (B.size() / 16 + tiers.size() + 4));
        const auto rec = [&](auto&& self, const uint32_t b, const uint32_t e) -> int {
            const int idx = int(nodes.size());
            nodes.push_back(Node{});
            CertDP lo = B[ids[b]].first, hi = B[ids[b]].second;
            CertDP clo = cent[ids[b]], chi = clo;
            bool any_act = !active || (*active)[ids[b]] != 0;
            for (uint32_t k = b + 1; k < e; ++k) {
                const uint32_t id = ids[k];
                if (!any_act && (*active)[id] != 0) any_act = true;
                for (int d = 0; d < 3; ++d) {
                    lo[d] = std::min(lo[d], B[id].first[d]);
                    hi[d] = std::max(hi[d], B[id].second[d]);
                    clo[d] = std::min(clo[d], cent[id][d]);
                    chi[d] = std::max(chi[d], cent[id][d]);
                }
            }
            nodes[idx].lo = lo;
            nodes[idx].hi = hi;
            nodes[idx].begin = b;
            nodes[idx].end = e;
            nodes[idx].has_rem = any_act;
            if (e - b <= 16) return idx;
            int axis = 0;
            for (int d = 1; d < 3; ++d) {
                if (chi[d] - clo[d] > chi[axis] - clo[axis]) axis = d;
            }
            double max_abs = 1.0, max_ext = 0.0;
            for (int d = 0; d < 3; ++d) {
                max_abs = std::max({max_abs, std::abs(lo[d]), std::abs(hi[d])});
                max_ext = std::max(max_ext, hi[d] - lo[d]);
            }
            const bool collapsed = (chi[axis] <= clo[axis]) || (max_ext <= 1e-11 * max_abs);
            if (collapsed && vp_opt && tris_opt && depth < 4 && any_act) {
                const uint32_t n_cl = e - b;
                const uint32_t ref_v = (*tris_opt)[to_orig(ids[b])].v[0];
                const VolumePoint& pref = (*vp_opt)[ref_v];
                std::unordered_map<uint32_t, std::array<CertExpVal, 3>> vcache;
                vcache.reserve(n_cl);
                int cl_exp = std::numeric_limits<int>::min();
                bool ok_cl = true;
                for (uint32_t k = b; k < e && ok_cl; ++k) {
                    const auto& tv = (*tris_opt)[to_orig(ids[k])].v;
                    for (const uint32_t v : tv) {
                        auto [vit, fresh] = vcache.emplace(v, std::array<CertExpVal, 3>{});
                        if (fresh) {
                            const VolumePoint& pw = (*vp_opt)[v];
                            for (int d = 0; d < 3; ++d) {
                                const CertExpVal ev = cert_exp_diff_axis(pw, pref, d);
                                if (!ev.ok) {
                                    ok_cl = false;
                                    break;
                                }
                                vit->second[d] = ev;
                                if (!ev.zero) cl_exp = std::max(cl_exp, ev.exp);
                            }
                        }
                        if (!ok_cl) break;
                    }
                }
                if (ok_cl && cl_exp != std::numeric_limits<int>::min()) {
                    Cluster cl;
                    cl.ref_v = ref_v;
                    cl.exp = cl_exp;
                    cl.orig.resize(n_cl);
                    cl.B.resize(n_cl);
                    std::vector<char> c_active;
                    if (active) c_active.resize(n_cl, 0);
                    for (uint32_t k = 0; k < n_cl; ++k) {
                        const uint32_t loc = ids[b + k];
                        const uint32_t og = to_orig(loc);
                        cl.orig[k] = og;
                        if (active) c_active[k] = (*active)[loc];
                        CertDP tlo = {{1e300, 1e300, 1e300}}, thi = {{-1e300, -1e300, -1e300}};
                        for (const uint32_t v : (*tris_opt)[og].v) {
                            const auto& evs = vcache.at(v);
                            for (int d = 0; d < 3; ++d) {
                                const auto [vlo, vhi] = exp_val_interval(evs[d], cl_exp);
                                tlo[d] = std::min(tlo[d], vlo);
                                thi[d] = std::max(thi[d], vhi);
                            }
                        }
                        cl.B[k] = {tlo, thi};
                    }
                    cl.sub = std::make_unique<CertBvh>();
                    cl.sub->build(
                        cl.B,
                        active ? &c_active : nullptr,
                        vp_opt,
                        tris_opt,
                        &cl.orig,
                        depth + 1);
                    nodes[idx].cluster = int(clusters.size());
                    clusters.push_back(std::move(cl));
                    return idx;
                }
            }
            const uint32_t mid = b + (e - b) / 2;
            if (chi[axis] > clo[axis]) {
                std::nth_element(
                    ids.begin() + b,
                    ids.begin() + mid,
                    ids.begin() + e,
                    [&](const uint32_t x, const uint32_t y) {
                        return cent[x][axis] < cent[y][axis];
                    });
            }
            const int L = self(self, b, mid);
            const int R = self(self, mid, e);
            nodes[idx].left = L;
            nodes[idx].right = R;
            return idx;
        };
        roots.reserve(ranges.size());
        for (const auto& [b, e] : ranges) roots.push_back(rec(rec, b, e));
    }

    template <typename Visit>
    void query_shifted(
        const std::vector<std::pair<CertDP, CertDP>>& B,
        const CertDP& ql,
        const CertDP& qh,
        const uint32_t q_orig_ti,
        const std::vector<uint32_t>* orig_map,
        Visit&& visit) const
    {
        if (roots.empty()) return;
        const auto walk = [&](auto&& self, const int u) -> void {
            const Node& nu = nodes[u];
            if (!overlap(nu.lo, nu.hi, ql, qh)) return;
            if (nu.cluster >= 0) {
                const Cluster& cl = clusters[nu.cluster];
                const auto [cql, cqh] = tri_shifted_box(cl, q_orig_ti);
                cl.sub->query_shifted(cl.B, cql, cqh, q_orig_ti, &cl.orig, visit);
                return;
            }
            if (nu.left < 0) {
                for (uint32_t x = nu.begin; x < nu.end; ++x) {
                    const uint32_t ix = ids[x];
                    if (overlap(B[ix].first, B[ix].second, ql, qh)) {
                        visit(orig_map ? (*orig_map)[ix] : ix);
                    }
                }
                return;
            }
            self(self, nu.left);
            self(self, nu.right);
        };
        for (const int r : roots) walk(walk, r);
    }

    template <typename Visit>
    void self_pairs(
        const std::vector<std::pair<CertDP, CertDP>>& B,
        Visit&& visit,
        const std::vector<uint32_t>* orig_map = nullptr) const
    {
        if (roots.empty() || B.size() < 2) return;
        const auto to_orig = [&](const uint32_t loc_id) -> uint32_t {
            return orig_map ? (*orig_map)[loc_id] : loc_id;
        };
        const auto cross_walk = [&](auto&& self, const int u, const int v) -> void {
            const Node& nu = nodes[u];
            const Node& nv = nodes[v];
            if (!nu.has_rem && !nv.has_rem) return;
            if (!overlap(nu.lo, nu.hi, nv.lo, nv.hi)) return;
            if (nu.left < 0 && nv.left < 0) {
                if (nu.cluster >= 0 || nv.cluster >= 0) {
                    const bool iter_v =
                        (nu.cluster >= 0 &&
                         (nv.cluster < 0 || (nv.end - nv.begin) <= (nu.end - nu.begin)));
                    const Node& n_cl = iter_v ? nu : nv;
                    const Node& n_it = iter_v ? nv : nu;
                    const Cluster& cl = clusters[n_cl.cluster];
                    for (uint32_t y = n_it.begin; y < n_it.end; ++y) {
                        const uint32_t iy = ids[y];
                        const auto& by = B[iy];
                        if (!overlap(by.first, by.second, n_cl.lo, n_cl.hi)) continue;
                        const uint32_t og_y = to_orig(iy);
                        const auto [qlo, qhi] = tri_shifted_box(cl, og_y);
                        cl.sub->query_shifted(
                            cl.B,
                            qlo,
                            qhi,
                            og_y,
                            &cl.orig,
                            [&](const uint32_t og_x) {
                                visit(std::min(og_x, og_y), std::max(og_x, og_y));
                            });
                    }
                    return;
                }
                for (uint32_t x = nu.begin; x < nu.end; ++x) {
                    const uint32_t ix = ids[x];
                    const auto& bx = B[ix];
                    const uint32_t og_x = to_orig(ix);
                    for (uint32_t y = nv.begin; y < nv.end; ++y) {
                        const uint32_t iy = ids[y];
                        const auto& by = B[iy];
                        if (overlap(bx.first, bx.second, by.first, by.second)) {
                            const uint32_t og_y = to_orig(iy);
                            visit(std::min(og_x, og_y), std::max(og_x, og_y));
                        }
                    }
                }
                return;
            }
            bool split_u = false;
            if (nu.left >= 0 && nv.left < 0) {
                split_u = true;
            } else if (nu.left >= 0 && nv.left >= 0) {
                const double su = max_span(nu), sv = max_span(nv);
                split_u = (su != sv) ? (su > sv) : ((nu.end - nu.begin) >= (nv.end - nv.begin));
            }
            if (split_u) {
                self(self, nu.left, v);
                self(self, nu.right, v);
            } else {
                self(self, u, nv.left);
                self(self, u, nv.right);
            }
        };
        const auto self_walk = [&](auto&& self, const int u) -> void {
            const Node& nu = nodes[u];
            if (!nu.has_rem) return;
            if (nu.cluster >= 0) {
                const Cluster& cl = clusters[nu.cluster];
                cl.sub->self_pairs(cl.B, visit, &cl.orig);
                return;
            }
            if (nu.left < 0) {
                for (uint32_t x = nu.begin; x < nu.end; ++x) {
                    const uint32_t ix = ids[x];
                    const auto& bx = B[ix];
                    const uint32_t og_x = to_orig(ix);
                    for (uint32_t y = x + 1; y < nu.end; ++y) {
                        const uint32_t iy = ids[y];
                        const auto& by = B[iy];
                        if (overlap(bx.first, bx.second, by.first, by.second)) {
                            const uint32_t og_y = to_orig(iy);
                            visit(std::min(og_x, og_y), std::max(og_x, og_y));
                        }
                    }
                }
                return;
            }
            self(self, nu.left);
            self(self, nu.right);
            cross_walk(cross_walk, nu.left, nu.right);
        };
        for (size_t a = 0; a < roots.size(); ++a) {
            self_walk(self_walk, roots[a]);
            for (size_t b = a + 1; b < roots.size(); ++b) {
                cross_walk(cross_walk, roots[a], roots[b]);
            }
        }
    }

    template <typename Visit>
    void query(
        const std::vector<std::pair<CertDP, CertDP>>& B,
        const CertDP& ql,
        const CertDP& qh,
        Visit&& visit) const
    {
        if (roots.empty()) return;
        const auto walk = [&](auto&& self, const int u) -> bool {
            const Node& nu = nodes[u];
            if (!overlap(nu.lo, nu.hi, ql, qh)) return true;
            if (nu.left < 0) {
                for (uint32_t x = nu.begin; x < nu.end; ++x) {
                    const uint32_t ix = ids[x];
                    if (overlap(B[ix].first, B[ix].second, ql, qh)) {
                        if (!visit(ix)) return false;
                    }
                }
                return true;
            }
            return self(self, nu.left) && self(self, nu.right);
        };
        for (const int r : roots) {
            if (!walk(walk, r)) return;
        }
    }
};

} // namespace

VolumeSurfaceMesh VolumeMap::surfaces_to_output(
    const VolumeSurfaceMesh& s,
    VolumeSurfaceStats* stats,
    const bool strict,
    const int num_threads) const
{
    return map_surfaces(s, true, stats, strict, num_threads);
}

VolumeSurfaceMesh VolumeMap::surfaces_to_input(
    const VolumeSurfaceMesh& s,
    VolumeSurfaceStats* stats,
    const bool strict,
    const int num_threads) const
{
    return map_surfaces(s, false, stats, strict, num_threads);
}

VolumeSurfaceMesh VolumeMap::map_surfaces(
    const VolumeSurfaceMesh& in,
    const bool forward,
    VolumeSurfaceStats* stats_out,
    const bool strict,
    const int num_threads) const
{
    const auto t_start = std::chrono::steady_clock::now();
    VolumeSurfaceStats st;
    st.vertices_in = in.vertices.size();
    st.triangles_in = in.triangles.size();
    const size_t n_regions = m_volume.regions.size();
    for (size_t ti = 0; ti < in.triangles.size(); ++ti) {
        const auto& t = in.triangles[ti];
        for (int k = 0; k < 3; ++k) {
            if (t.v[k] >= in.vertices.size()) {
                log_and_throw_error(
                    "VolumeMap::map_surfaces: triangle {} vertex {} out of range [0, {})",
                    ti,
                    t.v[k],
                    in.vertices.size());
            }
        }
        if (t.region != VolumePoint::kAnyRegion && t.region >= n_regions) {
            log_and_throw_error(
                "VolumeMap::map_surfaces: triangle {} region {} out of range [0, {})",
                ti,
                t.region,
                n_regions);
        }
    }
    std::vector<ExactPoint> pos;
    std::vector<Eigen::Vector3d> pos_d;
    pos.reserve(in.vertices.size());
    pos_d.reserve(in.vertices.size());
    std::vector<uint32_t> in_rep(in.vertices.size(), 0);
    {
        std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> in_canon;
        in_canon.reserve(in.vertices.size());
        for (size_t i = 0; i < in.vertices.size(); ++i) {
            if (!in.vertices[i].position.allFinite()) {
                log_and_throw_error(
                    "VolumeMap::map_surfaces: vertex {} has non-finite position",
                    i);
            }
            for (const auto& tl : in.vertices[i].tail) {
                if (!tl.allFinite()) {
                    log_and_throw_error(
                        "VolumeMap::map_surfaces: vertex {} has non-finite tail term",
                        i);
                }
            }
            ExactPoint x = exact_of(in.vertices[i]);
            const auto [it, fresh] = in_canon.emplace(x, uint32_t(pos.size()));
            if (fresh) {
                pos_d.push_back(to_d(x));
                pos.push_back(std::move(x));
            }
            in_rep[i] = it->second;
        }
    }
    std::vector<uint32_t> pos_ver(pos.size(), 1);
    struct NonCopEntry
    {
        std::array<uint32_t, 4> idx = {{0, 0, 0, 0}};
        std::array<uint32_t, 4> ver = {{0, 0, 0, 0}};
    };
    constexpr size_t kNonCopMask = (size_t(1) << 18) - 1;
    std::vector<NonCopEntry> non_cop_cache(kNonCopMask + 1);
    const auto is_non_coplanar_4 = [&](const uint32_t a0,
                                       const uint32_t a1,
                                       const uint32_t a2,
                                       const uint32_t x) {
        const size_t h = (size_t(a0) * 2654435761ULL ^ size_t(a1) * 2246822519ULL ^
                          size_t(a2) * 3266489917ULL ^ size_t(x) * 668265263ULL) &
                         kNonCopMask;
        NonCopEntry& ce = non_cop_cache[h];
        const std::array<uint32_t, 4> qi = {{a0, a1, a2, x}};
        const std::array<uint32_t, 4> qv = {{pos_ver[a0], pos_ver[a1], pos_ver[a2], pos_ver[x]}};
        if (ce.idx == qi && ce.ver == qv) return true;
        if (exact_det_sign(pos[a0], pos[a1], pos[a2], pos[x]) != 0) {
            ce.idx = qi;
            ce.ver = qv;
            return true;
        }
        return false;
    };
    struct Poly
    {
        std::vector<uint32_t> v;
        uint32_t sheet = 0, region = VolumePoint::kAnyRegion;
        uint64_t affine_tag = 0;
        double lip_bound = 1.0;
        bool alive = true;
        Eigen::Vector3d lo, hi;
    };
    std::vector<Poly> polys;
    // A grid bounded strictly to the operations' box [m_grid_lo, m_grid_hi] plus lookup pad:
    // polygons outside it never meet any operation, coordinates are clamped in double before
    // casting to int64, and polygons spanning more than kMaxPolyCells cells go to `large_polys`.
    const size_t n_edits = m_volume.edits.size();
    const auto grid_pad = [](const Eigen::Vector3d& x) {
        return Eigen::Vector3d::Constant(
            x.cwiseAbs().maxCoeff() * 0x1p-38 + std::numeric_limits<double>::min());
    };
    const Eigen::Vector3d ops_pad = grid_pad(m_grid_lo).cwiseMax(grid_pad(m_grid_hi));
    Eigen::Vector3d ops_lo = m_grid_lo - ops_pad;
    Eigen::Vector3d ops_hi = m_grid_hi + ops_pad;
    if (!ops_lo.allFinite() || !ops_hi.allFinite() || !(ops_hi - ops_lo).allFinite()) {
        ops_lo = m_grid_lo;
        ops_hi = m_grid_hi;
    }
    const Eigen::Vector3d ops_span = (ops_hi - ops_lo).cwiseMax(0.0);
    const double h = std::max({m_grid_cell / 4.0, ops_span.maxCoeff() / 256.0, ops_pad[0], 1e-300});
    const std::array<int64_t, 3> k_lo = {{0, 0, 0}};
    std::array<int64_t, 3> k_hi = {{0, 0, 0}};
    for (int d = 0; d < 3; ++d) {
        const double hi_c = std::ceil((ops_hi[d] - ops_lo[d]) / h);
        k_hi[d] =
            (!std::isfinite(hi_c) || hi_c > 512.0) ? 512 : std::max<int64_t>(0, int64_t(hi_c));
    }
    const auto key = [&](const Eigen::Vector3d& x) {
        std::array<int64_t, 3> k;
        for (int d = 0; d < 3; ++d) {
            const double f = std::floor((x[d] - ops_lo[d]) / h);
            if (!std::isfinite(f)) {
                k[d] = x[d] < ops_lo[d] ? k_lo[d] - 1 : k_hi[d] + 1;
            } else if (f < double(k_lo[d] - 1)) {
                k[d] = k_lo[d] - 1;
            } else if (f > double(k_hi[d] + 1)) {
                k[d] = k_hi[d] + 1;
            } else {
                k[d] = int64_t(f);
            }
        }
        return k;
    };
    struct KeyHash
    {
        size_t operator()(const std::array<int64_t, 3>& k) const
        {
            return size_t(k[0] * 73856093) ^ size_t(k[1] * 19349663) ^ size_t(k[2] * 83492791);
        }
    };
    std::unordered_map<std::array<int64_t, 3>, std::vector<uint32_t>, KeyHash> grid;
    std::vector<uint32_t> large_polys, outside_polys;
    std::vector<char> in_large_polys, in_outside_polys;
    constexpr int64_t kMaxPolyCells = 512;
    const auto compact_list = [&](std::vector<uint32_t>& list, std::vector<char>& in_list) {
        size_t dead = 0;
        for (const uint32_t id : list) dead += !polys[id].alive;
        if (2 * dead > list.size()) {
            list.erase(
                std::remove_if(
                    list.begin(),
                    list.end(),
                    [&](const uint32_t id) {
                        if (!polys[id].alive) {
                            if (id < in_list.size()) in_list[id] = 0;
                            return true;
                        }
                        return false;
                    }),
                list.end());
        }
    };
    const auto insert = [&](const uint32_t id) {
        Poly& P = polys[id];
        P.lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
        P.hi = -P.lo;
        for (const uint32_t v : P.v) {
            const Eigen::Vector3d& d = pos_d[v];
            P.lo = P.lo.cwiseMin(d);
            P.hi = P.hi.cwiseMax(d);
        }
        if (n_edits == 0) return;
        const bool extends_outside =
            (P.lo.array() < ops_lo.array()).any() || (P.hi.array() > ops_hi.array()).any();
        if (extends_outside) {
            if (id >= in_outside_polys.size()) in_outside_polys.resize(size_t(id) + 1, 0);
            if (!in_outside_polys[id]) {
                in_outside_polys[id] = 1;
                outside_polys.push_back(id);
            }
        }
        if (!boxes_meet({P.lo, P.hi}, {ops_lo, ops_hi})) return;
        auto a = key(P.lo), b = key(P.hi);
        for (int d = 0; d < 3; ++d) {
            a[d] = std::max(a[d], k_lo[d]);
            b[d] = std::min(b[d], k_hi[d]);
        }
        if (a[0] > b[0] || a[1] > b[1] || a[2] > b[2]) return;
        const int64_t cells = (b[0] - a[0] + 1) * (b[1] - a[1] + 1) * (b[2] - a[2] + 1);
        if (cells > kMaxPolyCells) {
            if (id >= in_large_polys.size()) in_large_polys.resize(size_t(id) + 1, 0);
            if (!in_large_polys[id]) {
                in_large_polys[id] = 1;
                large_polys.push_back(id);
            }
            return;
        }
        for (int64_t x = a[0]; x <= b[0]; ++x) {
            for (int64_t y = a[1]; y <= b[1]; ++y) {
                for (int64_t z = a[2]; z <= b[2]; ++z) grid[{{x, y, z}}].push_back(id);
            }
        }
    };
    const auto pack_edge = [](const uint32_t a, const uint32_t b) -> uint64_t {
        const uint32_t lo_e = a < b ? a : b;
        const uint32_t hi_e = a < b ? b : a;
        return (uint64_t(lo_e) << 32) | uint64_t(hi_e);
    };
    std::unordered_map<uint64_t, uint32_t> alive_edge_ref;
    std::vector<uint32_t> alive_vert_ref;
    std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> alive_pos_count;
    const auto ref_add_poly = [&](const std::vector<uint32_t>& pv) {
        for (const uint32_t vx : pv) {
            if (vx >= alive_vert_ref.size()) alive_vert_ref.resize(size_t(vx) + 1, 0);
            if (alive_vert_ref[vx]++ == 0) ++alive_pos_count[pos[vx]];
        }
        const size_t m = pv.size();
        if (m >= 2) {
            for (size_t i = 0; i < m; ++i) {
                ++alive_edge_ref[pack_edge(pv[i], pv[(i + 1) % m])];
            }
        }
    };
    const auto ref_del_poly = [&](const std::vector<uint32_t>& pv) {
        for (const uint32_t vx : pv) {
            if (--alive_vert_ref[vx] == 0) {
                const auto pit = alive_pos_count.find(pos[vx]);
                if (pit != alive_pos_count.end() && --pit->second == 0) alive_pos_count.erase(pit);
            }
        }
        const size_t m = pv.size();
        if (m >= 2) {
            for (size_t i = 0; i < m; ++i) {
                const auto it = alive_edge_ref.find(pack_edge(pv[i], pv[(i + 1) % m]));
                if (it != alive_edge_ref.end() && --it->second == 0) alive_edge_ref.erase(it);
            }
        }
    };
    const auto set_pos = [&](const uint32_t vid, const ExactPoint& x, const Eigen::Vector3d& dx) {
        if (!QPointEq()(pos[vid], x)) {
            const bool live = vid < alive_vert_ref.size() && alive_vert_ref[vid] > 0;
            if (live) {
                const auto pit = alive_pos_count.find(pos[vid]);
                if (pit != alive_pos_count.end() && --pit->second == 0) alive_pos_count.erase(pit);
            }
            pos[vid] = x;
            pos_d[vid] = dx;
            ++pos_ver[vid];
            if (live) ++alive_pos_count[pos[vid]];
        } else {
            pos_d[vid] = dx;
        }
    };
    const auto add_poly = [&](Poly&& P) {
        ref_add_poly(P.v);
        polys.push_back(std::move(P));
        insert(uint32_t(polys.size() - 1));
    };
    const auto kill_poly = [&](const uint32_t id) {
        if (!polys[id].alive) return;
        ref_del_poly(polys[id].v);
        polys[id].alive = false;
    };
    uint64_t next_affine_tag = 1;
    for (const auto& t : in.triangles) {
        const uint32_t a = in_rep[t.v[0]], b = in_rep[t.v[1]], c = in_rep[t.v[2]];
        if (a == b || b == c || c == a || collinear(pos[a], pos[b], pos[c])) continue;
        Poly P;
        P.v = {a, b, c};
        P.sheet = t.sheet;
        P.region = t.region;
        P.affine_tag = next_affine_tag++;
        add_poly(std::move(P));
    }
    size_t alive_polys = polys.size();
    std::vector<uint32_t> seen_stamp;
    uint32_t cur_stamp = 0;
    const auto next_stamp = [&]() {
        if (++cur_stamp == 0) {
            std::fill(seen_stamp.begin(), seen_stamp.end(), 0);
            cur_stamp = 1;
        }
        if (seen_stamp.size() < polys.size()) seen_stamp.resize(polys.size(), 0);
    };
    for (size_t step = 0; step < n_edits; ++step) {
        const size_t k = forward ? step : n_edits - 1 - step;
        if (step % 1000 == 0 && step > 0) {
            alive_polys = 0;
            for (const Poly& P : polys) alive_polys += P.alive;
            logger().info(
                "surfaces: operation {} of {}, {} polygons, {} vertices, {:.1f}s",
                step,
                n_edits,
                alive_polys,
                pos.size(),
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count());
        }
        const auto& [blo, bhi] = m_boxes[k];
        // the polygons whose box meets the operation's
        // grid lookups padded past boxes_meet's own pad, so a point a rounding off a cell's side
        // still finds the polygons registered in the cell next to it
        std::vector<uint32_t> cand;
        {
            next_stamp();
            auto a = key(blo - grid_pad(blo)), b = key(bhi + grid_pad(bhi));
            for (int d = 0; d < 3; ++d) {
                a[d] = std::max(a[d], k_lo[d]);
                b[d] = std::min(b[d], k_hi[d]);
            }
            for (int64_t x = a[0]; x <= b[0]; ++x) {
                for (int64_t y = a[1]; y <= b[1]; ++y) {
                    for (int64_t z = a[2]; z <= b[2]; ++z) {
                        const auto it = grid.find({{x, y, z}});
                        if (it == grid.end()) continue;
                        auto& bucket = it->second;
                        size_t dead = 0;
                        for (const uint32_t id : bucket) dead += !polys[id].alive;
                        if (2 * dead > bucket.size()) {
                            bucket.erase(
                                std::remove_if(
                                    bucket.begin(),
                                    bucket.end(),
                                    [&](const uint32_t id) { return !polys[id].alive; }),
                                bucket.end());
                        }
                        for (const uint32_t id : bucket) {
                            if (!polys[id].alive || seen_stamp[id] == cur_stamp) continue;
                            seen_stamp[id] = cur_stamp;
                            if (!boxes_meet({polys[id].lo, polys[id].hi}, {blo, bhi})) continue;
                            cand.push_back(id);
                        }
                    }
                }
            }
            compact_list(large_polys, in_large_polys);
            for (const uint32_t id : large_polys) {
                if (!polys[id].alive || seen_stamp[id] == cur_stamp) continue;
                seen_stamp[id] = cur_stamp;
                if (!boxes_meet({polys[id].lo, polys[id].hi}, {blo, bhi})) continue;
                cand.push_back(id);
            }
        }
        if (cand.empty()) continue;
        const auto& e = m_volume.edits[k];
        std::vector<uint32_t> regions_after;
        const Tets tets_after = e.tets_after(&regions_after);
        const EditGeometry geo(e);
        const int s1 = forward ? 0 : 1, s2 = 1 - s1;
        const Tets& T1 = forward ? e.tets : tets_after;
        const std::vector<uint32_t>& R1 = forward ? e.regions : regions_after;
        const Tets& T2 = forward ? tets_after : e.tets;
        const std::vector<uint32_t>& R2 = forward ? regions_after : e.regions;
        if (T1.empty()) continue;

        std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> tbox(T1.size());
        for (size_t q = 0; q < T1.size(); ++q) {
            std::vector<PieceVertex> c;
            c.reserve(4);
            for (const Vid v : T1[q]) c.push_back(PieceVertex{0, QBary{}, geo.Xq[s1][v]});
            tbox[q] = box_of(c);
        }
        // A polygon whose box meets a tet's may still be nowhere near the tet: a large polygon
        // across the mesh has the whole mesh in its box. The polygon is in the convex hull of
        // its corners, the tet in its box (its corners' roundings, a rounding more), and the two
        // are apart where their projections onto some direction are -- the polygon's normal, in
        // doubles, here; any direction would do -- by more than the roundings of the corners
        // and of the projections. An operation no polygon may meet so is skipped before its map
        // is built.
        const auto hull_apart = [&](const Poly& P,
                                    const std::pair<Eigen::Vector3d, Eigen::Vector3d>& b,
                                    Eigen::Vector3d& n,
                                    bool& n_done) {
            if (!n_done) {
                n_done = true;
                n.setZero();
                const Eigen::Vector3d& o = pos_d[P.v[0]];
                for (size_t i = 1; i + 1 < P.v.size(); ++i) {
                    n += (pos_d[P.v[i]] - o).cross(pos_d[P.v[i + 1]] - o);
                }
                const double nm = n.cwiseAbs().maxCoeff();
                if (std::isfinite(nm) && nm > 0) {
                    n /= nm;
                } else {
                    n.setZero();
                }
            }
            const double n1 = n.cwiseAbs().sum();
            if (!(n1 > 0)) return false;
            double plo = std::numeric_limits<double>::infinity(), phi = -plo, M = 0;
            for (const uint32_t v : P.v) {
                const Eigen::Vector3d& x = pos_d[v];
                const double s = n.dot(x);
                plo = std::min(plo, s);
                phi = std::max(phi, s);
                M = std::max(M, x.cwiseAbs().maxCoeff());
            }
            double box_lo = 0, box_hi = 0;
            for (int d = 0; d < 3; ++d) {
                box_lo += n[d] * (n[d] >= 0 ? b.first[d] : b.second[d]);
                box_hi += n[d] * (n[d] >= 0 ? b.second[d] : b.first[d]);
            }
            M = std::max({M, b.first.cwiseAbs().maxCoeff(), b.second.cwiseAbs().maxCoeff()});
            const double err = 16.0 * std::numeric_limits<double>::epsilon() * n1 * M + 1e-300;
            if (!std::isfinite(err) || !std::isfinite(plo) || !std::isfinite(phi) ||
                !std::isfinite(box_lo) || !std::isfinite(box_hi)) {
                return false;
            }
            return phi < box_lo - err || box_hi < plo - err;
        };
        bool any_box = false;
        for (const uint32_t pid : cand) {
            const Poly& P = polys[pid];
            const std::pair<Eigen::Vector3d, Eigen::Vector3d> pbox{P.lo, P.hi};
            Eigen::Vector3d n;
            bool n_done = false;
            for (size_t q = 0; q < T1.size(); ++q) {
                if (boxes_meet(pbox, tbox[q]) && !hull_apart(P, tbox[q], n, n_done)) {
                    any_box = true;
                    break;
                }
            }
            if (any_box) break;
        }
        if (!any_box) continue;
        if (geo.overlap(s1, T1) || geo.overlap(s2, T2)) {
            // tets flat or turned over at the positions the history stores (roundings of the
            // application's, in an older file: doubles in version 2, double-doubles in 3): no
            // map to cut by, and the polygons are left where they are
            ++st.skipped_flat_ops;
            continue;
        }

        const auto om = op(k);
        if (!om) {
            ++st.ops_failed;
            continue;
        }
        std::map<Tet, uint32_t> region_after;
        for (size_t t = 0; t < T2.size(); ++t) region_after[sorted(T2[t])] = R2[t];

        bool multi_region = false;
        for (size_t q = 1; q < R1.size(); ++q) {
            if (R1[q] != R1[0]) {
                multi_region = true;
                break;
            }
        }
        PieceContext ctx;
        ctx.next_id = uint32_t(pos.size());
        for (const uint32_t pid : cand) {
            for (const uint32_t v : polys[pid].v) ctx.seed(&e, 0, pos[v], v);
        }
        const auto name0 = [&](const PieceVertex& v) { return ctx.id_of(&e, 0, v.x); };
        const auto no_name = [](const PieceVertex&) { return uint32_t(0); };
        struct Rest
        {
            uint32_t poly;
            std::vector<std::vector<PieceVertex>> parts;
        };
        struct DirectPiece
        {
            std::vector<uint32_t> ids;
            uint32_t sheet = 0, region = 0;
            uint64_t affine_tag = 0;
            double lip_bound = 1.0;
        };
        double op_amp = 1.0;
        for (const auto& pr : om->pairs) {
            if (const auto* rp = dynamic_cast<const RadialPair*>(pr.get())) {
                if (!rp->real) {
                    op_amp = std::numeric_limits<double>::infinity();
                    break;
                }
                const double c = std::min(rp->Sb->conditioning(), rp->Sa->conditioning());
                if (!(c >= 0x1p-20) || !std::isfinite(c)) {
                    op_amp = std::numeric_limits<double>::infinity();
                    break;
                }
                op_amp *= std::max(2.0, 1.0 / (3.0 * c));
            } else if (dynamic_cast<const SplitPair*>(pr.get())) {
                op_amp *= 4.0;
            } else {
                op_amp = std::numeric_limits<double>::infinity();
                break;
            }
            if (!std::isfinite(op_amp)) break;
        }
        std::map<std::pair<uint64_t, size_t>, uint64_t> cone_tag;
        const auto get_cone_tag = [&](const uint64_t base_tag, const size_t ci) {
            const auto [it, fresh] =
                cone_tag.emplace(std::make_pair(base_tag, ci), next_affine_tag);
            if (fresh) ++next_affine_tag;
            return it->second;
        };
        std::vector<Piece> pieces;
        std::vector<DirectPiece> direct_pieces;
        std::vector<Rest> rests;
        std::unordered_map<uint32_t, ExactPoint> fpos;
        std::unordered_map<uint32_t, std::pair<Tet, QBary>> where;

        // Direct cone partitioning: when every pair of the operation is a real radial pair on the
        // history's own exact positions (with disjoint patch domains), the radial map is affine on
        // each boundary-cell cone (s1, P0, P1, P2) -> (s2, Y0, Y1, Y2) and the exact identity on
        // every fixed face cone with s1 == s2 and stationary corners -- completely independent of
        // S1's and S2's internal mesh tetrahedra. Partitioning polygons directly against only the
        // non-identity 3D cones avoids slicing across S1 and S2 mesh tets.
        struct ConeTet
        {
            std::array<QPoint, 4> c;
            std::array<QPoint, 4> img;
            QAffineTet affine;
            uint32_t reg = 0;
            std::pair<Eigen::Vector3d, Eigen::Vector3d> box;
        };
        struct WholeCone
        {
            std::array<QPoint, 4> c;
            std::pair<Eigen::Vector3d, Eigen::Vector3d> box;
        };
        std::vector<ConeTet> cone_tets;
        std::vector<WholeCone> whole_cones;
        Eigen::Vector3d cones_lo =
            Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
        Eigen::Vector3d cones_hi = -cones_lo;
        bool direct_radial = om->rename.empty() && !om->pairs.empty();
        if (direct_radial) {
            std::map<Tet, uint32_t> region_before;
            for (size_t q = 0; q < T1.size(); ++q) region_before[sorted(T1[q])] = R1[q];
            for (size_t q = 0; q < T1.size() && direct_radial; ++q) {
                int n_has = 0;
                for (const auto& pr : om->pairs) n_has += pr->has(T1[q], forward);
                if (n_has > 1) {
                    direct_radial = false;
                    break;
                }
                if (n_has == 0) {
                    for (const Vid v : T1[q]) {
                        if (!geo.stays(v)) direct_radial = false;
                    }
                    const auto it_a = region_after.find(sorted(T1[q]));
                    if (it_a == region_after.end() || it_a->second != R1[q]) direct_radial = false;
                }
            }
            const auto qpoint_less = [](const QPoint& a, const QPoint& b) {
                if (!(a[0] == b[0])) return a[0] < b[0];
                if (!(a[1] == b[1])) return a[1] < b[1];
                return a[2] < b[2];
            };
            for (const auto& pr : om->pairs) {
                if (!direct_radial) break;
                const auto* rp = dynamic_cast<const RadialPair*>(pr.get());
                if (!rp || !rp->real) {
                    direct_radial = false;
                    break;
                }
                const StarPatch& S1 = forward ? *rp->Sb : *rp->Sa;
                const StarPatch& S2 = forward ? *rp->Sa : *rp->Sb;
                if (S1.tets().empty() || S2.tets().empty()) {
                    direct_radial = false;
                    break;
                }
                std::optional<uint32_t> pair_reg;
                for (const Tet& t : S1.tets()) {
                    const auto it_b = region_before.find(sorted(t));
                    if (it_b == region_before.end()) {
                        direct_radial = false;
                        break;
                    }
                    if (!pair_reg) {
                        pair_reg = it_b->second;
                    } else if (*pair_reg != it_b->second) {
                        direct_radial = false;
                        break;
                    }
                    for (const Vid v : t) {
                        if (v >= geo.Xq[s1].size() || !QPointEq()(S1.exact(v), geo.Xq[s1][v])) {
                            direct_radial = false;
                            break;
                        }
                    }
                    if (!direct_radial) break;
                }
                if (!direct_radial || !pair_reg) {
                    direct_radial = false;
                    break;
                }
                for (const Tet& t2 : S2.tets()) {
                    const auto it_a = region_after.find(sorted(t2));
                    if (it_a == region_after.end() || it_a->second != *pair_reg) {
                        direct_radial = false;
                        break;
                    }
                    for (const Vid v : t2) {
                        if (v >= geo.Xq[s2].size() || !QPointEq()(S2.exact(v), geo.Xq[s2][v])) {
                            direct_radial = false;
                            break;
                        }
                    }
                    if (!direct_radial) break;
                }
                if (!direct_radial) break;

                const QPoint& s1_c = S1.exact_centre();
                const QPoint& s2_c = S2.exact_centre();
                const bool same_c = QPointEq()(s1_c, s2_c);
                for (const Tri& f : S1.faces()) {
                    if (!direct_radial) break;
                    const bool is_fixed = rp->fixed.count(f) > 0;
                    if (!is_fixed && !rp->cap.q) {
                        direct_radial = false;
                        break;
                    }
                    if (is_fixed && same_c && QPointEq()(S1.exact(f[0]), S2.exact(f[0])) &&
                        QPointEq()(S1.exact(f[1]), S2.exact(f[1])) &&
                        QPointEq()(S1.exact(f[2]), S2.exact(f[2]))) {
                        continue;
                    }
                    const std::array<QPoint, 3> f1_q = {
                        {S1.exact(f[0]), S1.exact(f[1]), S1.exact(f[2])}};
                    const std::array<const QPoint*, 3> f1_p = {{&f1_q[0], &f1_q[1], &f1_q[2]}};
                    std::array<QPoint, 3> f2_q;
                    std::array<const QPoint*, 3> f2_p;
                    if (is_fixed) {
                        f2_q = {{S2.exact(f[0]), S2.exact(f[1]), S2.exact(f[2])}};
                        f2_p = {{&f2_q[0], &f2_q[1], &f2_q[2]}};
                    }
                    const auto eval_face = [&](const QW& w) -> QPoint {
                        if (is_fixed) return q_combine(w, f2_p);
                        const auto [g, w2] = rp->cap.q(f, w, forward);
                        std::array<QPoint, 3> qc;
                        std::array<const QPoint*, 3> qp;
                        QW qw;
                        for (int k2 = 0; k2 < 3; ++k2) {
                            qc[k2] = S2.exact(g[k2]);
                            qp[k2] = &qc[k2];
                            qw[k2] = w2[k2].get_sign() < 0 ? Rat(0.) : w2[k2];
                        }
                        return q_combine(qw, qp);
                    };
                    const size_t first_ci = cone_tets.size();
                    std::vector<std::vector<QW>> polys_2d;
                    try {
                        if (!is_fixed && rp->cap.cells) {
                            polys_2d = rp->cap.cells(f, forward);
                        } else {
                            polys_2d.push_back(
                                {QW{{Rat(1.), Rat(0.), Rat(0.)}},
                                 QW{{Rat(0.), Rat(1.), Rat(0.)}},
                                 QW{{Rat(0.), Rat(0.), Rat(1.)}}});
                        }
                        for (const auto& poly2 : polys_2d) {
                            std::vector<QW> clean_w;
                            std::vector<QPoint> P_vec, Y_vec;
                            clean_w.reserve(poly2.size());
                            P_vec.reserve(poly2.size());
                            Y_vec.reserve(poly2.size());
                            for (size_t m = 0; m < poly2.size(); ++m) {
                                const QPoint Pm = q_combine(poly2[m], f1_p);
                                if (!P_vec.empty() && QPointEq()(P_vec.back(), Pm)) continue;
                                P_vec.push_back(Pm);
                                Y_vec.push_back(eval_face(poly2[m]));
                                clean_w.push_back(poly2[m]);
                            }
                            while (P_vec.size() > 1 && QPointEq()(P_vec.front(), P_vec.back())) {
                                P_vec.pop_back();
                                Y_vec.pop_back();
                                clean_w.pop_back();
                            }
                            if (P_vec.size() < 3) continue;
                            std::vector<std::array<uint32_t, 3>> tris;
                            if (P_vec.size() == 3) {
                                if (!collinear(P_vec[0], P_vec[1], P_vec[2])) {
                                    tris.push_back({{0, 1, 2}});
                                }
                            } else {
                                std::vector<uint32_t> order(P_vec.size());
                                for (size_t m = 0; m < P_vec.size(); ++m) order[m] = uint32_t(m);
                                std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
                                    return qpoint_less(P_vec[a], P_vec[b]);
                                });
                                std::vector<uint32_t> rank_of(P_vec.size());
                                std::vector<QPoint> rank_pos(P_vec.size());
                                for (size_t r = 0; r < P_vec.size(); ++r) {
                                    rank_of[order[r]] = uint32_t(r);
                                    rank_pos[r] = P_vec[order[r]];
                                }
                                std::vector<uint32_t> loop(P_vec.size());
                                for (size_t m = 0; m < P_vec.size(); ++m) loop[m] = rank_of[m];
                                for (const auto& t2 :
                                     triangulate_convex(std::move(loop), rank_pos)) {
                                    tris.push_back({{order[t2[0]], order[t2[1]], order[t2[2]]}});
                                }
                            }
                            const Rat third = Rat(1.) / Rat(3.);
                            for (const auto& tri : tris) {
                                if (!is_fixed) {
                                    QW w_mid;
                                    for (int c2 = 0; c2 < 3; ++c2) {
                                        w_mid[c2] = (clean_w[tri[0]][c2] + clean_w[tri[1]][c2] +
                                                     clean_w[tri[2]][c2]) *
                                                    third;
                                    }
                                    const QPoint Y_mid = eval_face(w_mid);
                                    QPoint Y_avg;
                                    for (int d = 0; d < 3; ++d) {
                                        Y_avg[d] = (Y_vec[tri[0]][d] + Y_vec[tri[1]][d] +
                                                    Y_vec[tri[2]][d]) *
                                                   third;
                                    }
                                    if (!QPointEq()(Y_mid, Y_avg)) {
                                        direct_radial = false;
                                        break;
                                    }
                                }
                                ConeTet ct;
                                ct.c = {{s1_c, P_vec[tri[0]], P_vec[tri[1]], P_vec[tri[2]]}};
                                ct.img = {{s2_c, Y_vec[tri[0]], Y_vec[tri[1]], Y_vec[tri[2]]}};
                                ct.affine = q_affine_tet(ct.c, ct.img);
                                if (ct.affine.flat ||
                                    exact_det_sign(ct.img[0], ct.img[1], ct.img[2], ct.img[3]) ==
                                        0) {
                                    direct_radial = false;
                                    break;
                                }
                                ct.reg = *pair_reg;
                                std::vector<PieceVertex> cv;
                                cv.reserve(4);
                                for (const auto& x : ct.c) cv.push_back(PieceVertex{0, QBary{}, x});
                                ct.box = box_of(cv);
                                cones_lo = cones_lo.cwiseMin(ct.box.first);
                                cones_hi = cones_hi.cwiseMax(ct.box.second);
                                cone_tets.push_back(std::move(ct));
                            }
                            if (!direct_radial) break;
                        }
                        if (direct_radial && cone_tets.size() > first_ci) {
                            const Rat full_abs = abs(qdet(s1_c, f1_q[0], f1_q[1], f1_q[2]));
                            Rat sum_abs(0.);
                            for (size_t ci = first_ci; ci < cone_tets.size(); ++ci) {
                                sum_abs = sum_abs + abs(qdet(
                                                        cone_tets[ci].c[0],
                                                        cone_tets[ci].c[1],
                                                        cone_tets[ci].c[2],
                                                        cone_tets[ci].c[3]));
                            }
                            if (sum_abs == full_abs) {
                                WholeCone wc;
                                wc.c = {{s1_c, f1_q[0], f1_q[1], f1_q[2]}};
                                std::vector<PieceVertex> wv = {
                                    PieceVertex{0, QBary{}, wc.c[0]},
                                    PieceVertex{0, QBary{}, wc.c[1]},
                                    PieceVertex{0, QBary{}, wc.c[2]},
                                    PieceVertex{0, QBary{}, wc.c[3]}};
                                wc.box = box_of(wv);
                                whole_cones.push_back(std::move(wc));
                            } else {
                                for (size_t ci = first_ci; ci < cone_tets.size(); ++ci) {
                                    whole_cones.push_back(
                                        WholeCone{cone_tets[ci].c, cone_tets[ci].box});
                                }
                            }
                        }
                    } catch (const Fail&) {
                        direct_radial = false;
                        break;
                    }
                }
            }
        }

        if (direct_radial) {
            if (cone_tets.empty()) continue;

            // Build a single-pass star-shaped BoundaryFrustum exterior partition of the union of
            // `whole_cones` (cancelling both internal cap-cell splits and shared surface/link
            // walls), so `rem` never slices exterior polygons by internal cone planes.
            struct ConeFrustum
            {
                std::array<uint32_t, 3> f;
                int out_sgn = 0;
                std::array<int, 3> cone_sg = {{0, 0, 0}};
                std::pair<Eigen::Vector3d, Eigen::Vector3d> f_box;
            };
            std::vector<QPoint> wv_pos;
            std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> wv_id;
            const auto get_wvid = [&](const QPoint& x) {
                const auto [it, fresh] = wv_id.emplace(x, uint32_t(wv_pos.size()));
                if (fresh) wv_pos.push_back(x);
                return it->second;
            };
            struct WFaceRec
            {
                std::array<uint32_t, 3> f;
                uint32_t opp = 0;
                int count = 0;
            };
            std::map<std::array<uint32_t, 3>, WFaceRec> wfmap;
            for (const WholeCone& wc : whole_cones) {
                const std::array<uint32_t, 4> wt = {
                    {get_wvid(wc.c[0]), get_wvid(wc.c[1]), get_wvid(wc.c[2]), get_wvid(wc.c[3])}};
                for (int c = 0; c < 4; ++c) {
                    std::array<uint32_t, 3> f = {
                        {wt[(c + 1) % 4], wt[(c + 2) % 4], wt[(c + 3) % 4]}};
                    std::sort(f.begin(), f.end());
                    auto& rec = wfmap[f];
                    rec.f = f;
                    rec.opp = wt[c];
                    ++rec.count;
                }
            }
            std::vector<std::pair<std::array<uint32_t, 3>, int>> wbfaces;
            std::map<std::pair<uint32_t, uint32_t>, std::vector<size_t>> wedge_faces;
            std::set<uint32_t> wbverts;
            for (const auto& [f, rec] : wfmap) {
                if (rec.count != 1) continue;
                const int in_s =
                    exact_det_sign(wv_pos[f[0]], wv_pos[f[1]], wv_pos[f[2]], wv_pos[rec.opp]);
                if (in_s == 0) {
                    wbfaces.clear();
                    break;
                }
                const size_t idx = wbfaces.size();
                wbfaces.emplace_back(f, -in_s);
                for (int e_i = 0; e_i < 3; ++e_i) {
                    uint32_t u = f[e_i], v = f[(e_i + 1) % 3];
                    if (u > v) std::swap(u, v);
                    wedge_faces[{u, v}].push_back(idx);
                    wbverts.insert(f[e_i]);
                }
            }
            bool wclosed = !wbfaces.empty();
            for (const auto& [edge, inc] : wedge_faces) {
                if (inc.size() != 2) {
                    wclosed = false;
                    break;
                }
            }
            if (wclosed) {
                std::vector<char> vis(wbfaces.size(), 0);
                std::vector<size_t> st_bfs = {0};
                vis[0] = 1;
                size_t reached = 0;
                while (!st_bfs.empty()) {
                    const size_t u = st_bfs.back();
                    st_bfs.pop_back();
                    ++reached;
                    const auto& f = wbfaces[u].first;
                    for (int e_i = 0; e_i < 3; ++e_i) {
                        uint32_t a = f[e_i], b = f[(e_i + 1) % 3];
                        if (a > b) std::swap(a, b);
                        for (const size_t nb : wedge_faces[{a, b}]) {
                            if (!vis[nb]) {
                                vis[nb] = 1;
                                st_bfs.push_back(nb);
                            }
                        }
                    }
                }
                if (reached != wbfaces.size()) wclosed = false;
            }
            bool cone_star = false;
            QPoint cone_centre;
            Eigen::Vector3d cone_centre_d = Eigen::Vector3d::Zero();
            std::vector<ConeFrustum> cone_frustums;
            if (wclosed) {
                std::vector<QPoint> cands;
                for (const Vid v : e.op_vertices) {
                    if (v < geo.Xq[s1].size()) cands.push_back(geo.Xq[s1][v]);
                }
                if (e.op_vertices.size() >= 2 && e.op_vertices[0] < geo.Xq[s1].size() &&
                    e.op_vertices[1] < geo.Xq[s1].size()) {
                    QPoint mid;
                    for (int d = 0; d < 3; ++d) {
                        mid[d] =
                            (geo.Xq[s1][e.op_vertices[0]][d] + geo.Xq[s1][e.op_vertices[1]][d]) *
                            Rat(0.5);
                    }
                    cands.push_back(std::move(mid));
                }
                for (const auto& pr : om->pairs) {
                    const auto* rp = static_cast<const RadialPair*>(pr.get());
                    const QPoint& sc = (forward ? rp->Sb : rp->Sa)->exact_centre();
                    cands.push_back(sc);
                    for (const Vid v : e.op_vertices) {
                        if (v < geo.Xq[s1].size()) {
                            QPoint mid;
                            for (int d = 0; d < 3; ++d) {
                                mid[d] = (sc[d] + geo.Xq[s1][v][d]) * Rat(0.5);
                            }
                            cands.push_back(std::move(mid));
                        }
                    }
                }
                if (!wbverts.empty()) {
                    QPoint avg = {{Rat(0.), Rat(0.), Rat(0.)}};
                    for (const uint32_t v : wbverts) {
                        for (int d = 0; d < 3; ++d) avg[d] = avg[d] + wv_pos[v][d];
                    }
                    const Rat inv(1.0 / double(wbverts.size()));
                    for (int d = 0; d < 3; ++d) avg[d] = avg[d] * inv;
                    cands.push_back(std::move(avg));
                }
                const Rat third = Rat(1.) / Rat(3.);
                for (const QPoint& o : cands) {
                    bool sees_all = true;
                    for (const auto& [f, out_sgn] : wbfaces) {
                        if (exact_det_sign(wv_pos[f[0]], wv_pos[f[1]], wv_pos[f[2]], o) !=
                            -out_sgn) {
                            sees_all = false;
                            break;
                        }
                    }
                    if (!sees_all) continue;
                    cone_star = true;
                    cone_centre = o;
                    cone_centre_d = to_d(o);
                    cone_frustums.reserve(wbfaces.size());
                    for (const auto& [f, out_sgn] : wbfaces) {
                        ConeFrustum bf;
                        bf.f = f;
                        bf.out_sgn = out_sgn;
                        QPoint fmid;
                        for (int d = 0; d < 3; ++d) {
                            fmid[d] = (wv_pos[f[0]][d] + wv_pos[f[1]][d] + wv_pos[f[2]][d]) * third;
                        }
                        for (int e_i = 0; e_i < 3; ++e_i) {
                            bf.cone_sg[e_i] =
                                exact_det_sign(o, wv_pos[f[e_i]], wv_pos[f[(e_i + 1) % 3]], fmid);
                        }
                        std::vector<PieceVertex> fv = {
                            PieceVertex{0, QBary{}, wv_pos[f[0]]},
                            PieceVertex{0, QBary{}, wv_pos[f[1]]},
                            PieceVertex{0, QBary{}, wv_pos[f[2]]}};
                        bf.f_box = box_of(fv);
                        cone_frustums.push_back(std::move(bf));
                    }
                    break;
                }
            }

            // Precompute oriented face planes once for all cones and frustums (vectors no longer
            // reallocate from here on).
            std::vector<TetPlanes> cone_planes;
            cone_planes.reserve(cone_tets.size());
            for (const ConeTet& ct : cone_tets) {
                cone_planes.emplace_back(
                    std::array<const QPoint*, 4>{{&ct.c[0], &ct.c[1], &ct.c[2], &ct.c[3]}});
            }
            std::vector<TetPlanes> whole_planes;
            if (!cone_star) {
                whole_planes.reserve(whole_cones.size());
                for (const WholeCone& wc : whole_cones) {
                    whole_planes.emplace_back(
                        std::array<const QPoint*, 4>{{&wc.c[0], &wc.c[1], &wc.c[2], &wc.c[3]}});
                }
            }
            struct FrustumPlanes
            {
                ClipPlaneData out_plane;
                std::array<ClipPlaneData, 3> side_plane;
            };
            std::vector<FrustumPlanes> cone_frustum_planes;
            if (cone_star) {
                cone_frustum_planes.reserve(cone_frustums.size());
                for (const ConeFrustum& bf : cone_frustums) {
                    FrustumPlanes fp;
                    fp.out_plane = ClipPlaneData(
                        wv_pos[bf.f[0]],
                        wv_pos[bf.f[1]],
                        wv_pos[bf.f[2]],
                        bf.out_sgn);
                    for (int e_i = 0; e_i < 3; ++e_i) {
                        if (bf.cone_sg[e_i] != 0) {
                            fp.side_plane[e_i] = ClipPlaneData(
                                cone_centre,
                                wv_pos[bf.f[e_i]],
                                wv_pos[bf.f[(e_i + 1) % 3]],
                                bf.cone_sg[e_i]);
                        }
                    }
                    cone_frustum_planes.push_back(std::move(fp));
                }
            }

            const double cones_span = (cones_hi - cones_lo).maxCoeff();
            for (const uint32_t pid : cand) {
                const Poly& P = polys[pid];
                const std::pair<Eigen::Vector3d, Eigen::Vector3d> pbox{P.lo, P.hi};
                if (!boxes_meet(pbox, {cones_lo, cones_hi})) continue;
                bool any_cone_box = false;
                for (const ConeTet& ct : cone_tets) {
                    if (boxes_meet(pbox, ct.box)) {
                        any_cone_box = true;
                        break;
                    }
                }
                if (!any_cone_box) continue;
                std::vector<PieceVertex> pv;
                pv.reserve(P.v.size());
                for (const uint32_t v : P.v) pv.emplace_back(v, QBary{}, pos[v], pos_d[v]);
                std::vector<size_t> hit_cones;
                Eigen::Vector3d hit_lo =
                    Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
                Eigen::Vector3d hit_hi = -hit_lo;
                for (size_t ci = 0; ci < cone_tets.size(); ++ci) {
                    const ConeTet& ct = cone_tets[ci];
                    if (!boxes_meet(pbox, ct.box)) continue;
                    auto inside = clip_tet(pv, cone_planes[ci], name0);
                    if (inside.empty()) continue;
                    const auto ibox = box_of(inside);
                    hit_lo = hit_lo.cwiseMin(ibox.first);
                    hit_hi = hit_hi.cwiseMax(ibox.second);
                    hit_cones.push_back(ci);
                    std::vector<uint32_t> ids;
                    ids.reserve(inside.size());
                    bool all_stayed = true;
                    for (const auto& v : inside) {
                        ExactPoint Y = q_affine_eval(ct.affine, v.x);
                        if (all_stayed && !ct.affine.is_identity && !QPointEq()(Y, v.x)) {
                            all_stayed = false;
                        }
                        const auto it = fpos.find(v.id);
                        if (it == fpos.end()) {
                            fpos.emplace(v.id, std::move(Y));
                        } else if (!QPointEq()(it->second, Y)) {
                            ++st.inconsistent_vertices;
                        }
                        ids.push_back(v.id);
                    }
                    const uint64_t piece_tag =
                        all_stayed ? P.affine_tag : get_cone_tag(P.affine_tag, ci);
                    const double piece_lip = all_stayed ? P.lip_bound : P.lip_bound * op_amp;
                    direct_pieces.push_back(
                        DirectPiece{std::move(ids), P.sheet, ct.reg, piece_tag, piece_lip});
                }
                if (hit_cones.empty()) continue;

                std::vector<std::vector<PieceVertex>> rem;
                std::vector<PieceVertex> core = pv;
                if ((pbox.second - pbox.first).maxCoeff() > 8.0 * std::max(cones_span, 1e-30)) {
                    const double scale =
                        std::max({1.0, hit_lo.cwiseAbs().maxCoeff(), hit_hi.cwiseAbs().maxCoeff()});
                    const double peel_step = std::ldexp(
                        1.0,
                        int(std::floor(std::log2(std::max(cones_span * 0.5, scale * 1e-9)))));
                    for (int d = 0; d < 3 && !core.empty(); ++d) {
                        const double lo_cut = (std::floor(hit_lo[d] / peel_step) - 1.0) * peel_step;
                        const double hi_cut = (std::ceil(hit_hi[d] / peel_step) + 1.0) * peel_step;
                        const int u = (d + 1) % 3, w = (d + 2) % 3;
                        const auto make_axis_plane = [&](const double val) {
                            std::array<QPoint, 3> ax = {
                                {{{Rat(0.), Rat(0.), Rat(0.)}},
                                 {{Rat(0.), Rat(0.), Rat(0.)}},
                                 {{Rat(0.), Rat(0.), Rat(0.)}}}};
                            const Rat qv(val);
                            ax[0][d] = qv;
                            ax[1][d] = qv;
                            ax[1][u] = Rat(1.);
                            ax[2][d] = qv;
                            ax[2][w] = Rat(1.);
                            return ax;
                        };
                        if (pbox.first[d] < lo_cut) {
                            const auto axP = make_axis_plane(lo_cut);
                            auto out = clip_plane(core, axP[0], axP[1], axP[2], -1, name0);
                            if (!out.empty()) rem.push_back(std::move(out));
                            core = clip_plane(core, axP[0], axP[1], axP[2], 1, name0);
                        }
                        if (!core.empty() && pbox.second[d] > hi_cut) {
                            const auto axP = make_axis_plane(hi_cut);
                            auto out = clip_plane(core, axP[0], axP[1], axP[2], 1, name0);
                            if (!out.empty()) rem.push_back(std::move(out));
                            core = clip_plane(core, axP[0], axP[1], axP[2], -1, name0);
                        }
                    }
                }
                if (!core.empty()) {
                    if (cone_star) {
                        const auto cbox = box_of(core);
                        const std::pair<Eigen::Vector3d, Eigen::Vector3d> pyr_box{
                            cbox.first.cwiseMin(cone_centre_d),
                            cbox.second.cwiseMax(cone_centre_d)};
                        for (size_t fi = 0; fi < cone_frustums.size(); ++fi) {
                            const ConeFrustum& bf = cone_frustums[fi];
                            if (!boxes_meet(bf.f_box, pyr_box)) continue;
                            const FrustumPlanes& fp = cone_frustum_planes[fi];
                            auto sub = clip_plane(core, fp.out_plane, name0);
                            for (int e_i = 0; e_i < 3 && !sub.empty(); ++e_i) {
                                if (bf.cone_sg[e_i] == 0) continue;
                                sub = clip_plane(sub, fp.side_plane[e_i], name0);
                            }
                            if (!sub.empty()) rem.push_back(std::move(sub));
                        }
                    } else {
                        std::vector<std::vector<PieceVertex>> cur_rem = {std::move(core)};
                        for (size_t wi = 0; wi < whole_cones.size(); ++wi) {
                            const WholeCone& wc = whole_cones[wi];
                            if (!boxes_meet(pbox, wc.box)) continue;
                            const TetPlanes& wtp = whole_planes[wi];
                            std::vector<std::vector<PieceVertex>> next;
                            for (auto& Q : cur_rem) {
                                if (!boxes_meet(box_of(Q), wc.box) || !clip_tet_nonempty(Q, wtp)) {
                                    next.push_back(std::move(Q));
                                    continue;
                                }
                                std::vector<PieceVertex> cur = Q;
                                for (int f = 0; f < 4 && !cur.empty(); ++f) {
                                    const ClipPlaneData& in_pl = wtp.face[f];
                                    const ClipPlaneData out_pl(
                                        *in_pl.a,
                                        *in_pl.b,
                                        *in_pl.c,
                                        -in_pl.sgn);
                                    auto out = clip_plane(cur, out_pl, name0);
                                    if (!out.empty()) next.push_back(std::move(out));
                                    cur = clip_plane(cur, in_pl, name0);
                                }
                            }
                            cur_rem = std::move(next);
                        }
                        for (auto& Q : cur_rem) rem.push_back(std::move(Q));
                    }
                }
                rests.push_back(Rest{pid, std::move(rem)});
            }
            if (rests.empty()) continue;
            st.pieces_mapped += direct_pieces.size();
            ++st.ops_touched;
        }
        std::unordered_map<uint32_t, ExactPoint> pre_pos;
        if (!direct_radial) {
            // Where the operation moves nothing: radial pairs on the history's own positions with
            // one centre are the identity on the cones over the faces they keep, at the same place
            // before and after. Then a polygon that meets none of the moving pieces -- the cones
            // over the other faces, and tets no pair maps whose corners move -- is left whole.
            struct Moving
            {
                std::array<QPoint, 4> c;
                std::pair<Eigen::Vector3d, Eigen::Vector3d> box;
            };
            std::vector<Moving> moving;
            bool identity_known = om->rename.empty();
            for (const auto& pr : om->pairs) {
                if (!identity_known) break;
                const auto* rp = dynamic_cast<const RadialPair*>(pr.get());
                if (!rp || !rp->real ||
                    !QPointEq()(rp->Sb->exact_centre(), rp->Sa->exact_centre())) {
                    identity_known = false;
                    break;
                }
                const StarPatch& S1 = forward ? *rp->Sb : *rp->Sa;
                const StarPatch& S2 = forward ? *rp->Sa : *rp->Sb;
                // Check each side explicitly: VolumeMap::add() may alias Sb and Sa to one patch.
                for (const auto& [S, side] : {std::make_pair(&S1, s1), std::make_pair(&S2, s2)}) {
                    for (const Tet& t : S->tets()) {
                        for (const Vid v : t) {
                            if (v >= geo.Xq[side].size() ||
                                !QPointEq()(S->exact(v), geo.Xq[side][v])) {
                                identity_known = false;
                            }
                        }
                    }
                }
                if (!identity_known) break;
                for (size_t f = 0; f < S1.faces().size(); ++f) {
                    const Tri& g = S1.faces()[f];
                    bool same = rp->fixed.count(g) > 0;
                    for (int i = 0; i < 3 && same; ++i)
                        same = QPointEq()(S1.exact(g[i]), S2.exact(g[i]));
                    if (same) continue;
                    Moving m;
                    m.c = {{S1.exact_centre(), S1.exact(g[0]), S1.exact(g[1]), S1.exact(g[2])}};
                    std::vector<PieceVertex> pv;
                    for (const auto& x : m.c) pv.push_back(PieceVertex{0, QBary{}, x});
                    m.box = box_of(pv);
                    moving.push_back(std::move(m));
                }
            }
            const auto tets_overlap_3d = [](const std::array<const QPoint*, 4>& A,
                                            const std::array<const QPoint*, 4>& B) {
                const auto separated_by = [](const std::array<const QPoint*, 4>& P,
                                             const std::array<const QPoint*, 4>& Q) {
                    for (int f = 0; f < 4; ++f) {
                        const QPoint* fc[3];
                        int m = 0;
                        for (int j = 0; j < 4; ++j) {
                            if (j != f) fc[m++] = P[j];
                        }
                        const int in_sg = exact_det_sign(*fc[0], *fc[1], *fc[2], *P[f]);
                        if (in_sg == 0) continue;
                        bool all_out = true;
                        for (int j = 0; j < 4; ++j) {
                            if (exact_det_sign(*fc[0], *fc[1], *fc[2], *Q[j]) == in_sg) {
                                all_out = false;
                                break;
                            }
                        }
                        if (all_out) return true;
                    }
                    return false;
                };
                return !separated_by(A, B) && !separated_by(B, A);
            };

            std::vector<char> tet_moves(T1.size(), 0);
            for (size_t q = 0; q < T1.size(); ++q) {
                Tet tt = T1[q];
                bool renamed = false;
                if (!forward) {
                    for (Vid& v : tt) {
                        if (const auto it = om->rename.find(v); it != om->rename.end()) {
                            v = it->second;
                            renamed = true;
                        }
                    }
                } else if (!om->rename.empty()) {
                    renamed = true;
                }
                bool has_pair = false;
                for (const auto& pr : om->pairs) {
                    if (pr->has(tt, forward)) {
                        has_pair = true;
                        break;
                    }
                }
                bool corner_moves = false;
                for (const Vid v : T1[q]) {
                    if (!geo.stays(v)) corner_moves = true;
                }
                if (!has_pair && !renamed && !corner_moves) {
                    tet_moves[q] = 0;
                    continue;
                }
                if (identity_known && has_pair && !renamed && !corner_moves) {
                    const auto it_after = region_after.find(sorted(T1[q]));
                    if (it_after != region_after.end() && it_after->second == R1[q]) {
                        const std::array<const QPoint*, 4> tq = {
                            {&geo.Xq[s1][T1[q][0]],
                             &geo.Xq[s1][T1[q][1]],
                             &geo.Xq[s1][T1[q][2]],
                             &geo.Xq[s1][T1[q][3]]}};
                        bool hits = false;
                        for (const Moving& m : moving) {
                            if (!boxes_meet(tbox[q], m.box)) continue;
                            if (tets_overlap_3d(tq, {{&m.c[0], &m.c[1], &m.c[2], &m.c[3]}})) {
                                hits = true;
                                break;
                            }
                        }
                        if (!hits) {
                            tet_moves[q] = 0;
                            continue;
                        }
                    }
                }
                tet_moves[q] = 1;
            }
            if (identity_known) {
                for (size_t q = 0; q < T1.size(); ++q) {
                    bool has_pair = false;
                    for (const auto& pr : om->pairs) has_pair = has_pair || pr->has(T1[q], forward);
                    if (has_pair || !tet_moves[q]) continue;
                    Moving m;
                    m.c = {
                        {geo.Xq[s1][T1[q][0]],
                         geo.Xq[s1][T1[q][1]],
                         geo.Xq[s1][T1[q][2]],
                         geo.Xq[s1][T1[q][3]]}};
                    m.box = tbox[q];
                    moving.push_back(std::move(m));
                }
            }

            struct BoundaryFrustum
            {
                std::array<const QPoint*, 3> f;
                int out_sgn = 0;
                std::array<int, 3> cone_sg = {{0, 0, 0}};
                std::pair<Eigen::Vector3d, Eigen::Vector3d> f_box;
                ClipPlaneData out_plane;
                std::array<ClipPlaneData, 3> side_plane;
            };
            struct DomainCache
            {
                std::vector<size_t> tets;
                bool star = false;
                QPoint centre;
                std::vector<BoundaryFrustum> frustums;
                std::pair<Eigen::Vector3d, Eigen::Vector3d> box;
            };
            constexpr uint32_t kActiveUnion = uint32_t(-2);
            std::map<uint32_t, DomainCache> domains;
            const auto get_domain = [&](const uint32_t reg) -> const DomainCache& {
                const auto it = domains.find(reg);
                if (it != domains.end()) return it->second;
                DomainCache D;
                D.box.first = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
                D.box.second = -D.box.first;
                const bool need_all = (reg == VolumePoint::kAnyRegion && multi_region);
                for (size_t q = 0; q < T1.size(); ++q) {
                    if (reg != VolumePoint::kAnyRegion && reg != kActiveUnion && R1[q] != reg)
                        continue;
                    if (!need_all && !tet_moves[q]) continue;
                    D.tets.push_back(q);
                    D.box.first = D.box.first.cwiseMin(tbox[q].first);
                    D.box.second = D.box.second.cwiseMax(tbox[q].second);
                }
                if (D.tets.empty()) return domains.emplace(reg, std::move(D)).first->second;
                struct FaceRec
                {
                    Tri f;
                    Vid opp = 0;
                    int count = 0;
                };
                std::map<Tri, FaceRec> fmap;
                for (const size_t q : D.tets) {
                    const Tet& t = T1[q];
                    for (int c = 0; c < 4; ++c) {
                        Tri f = {{t[(c + 1) % 4], t[(c + 2) % 4], t[(c + 3) % 4]}};
                        std::sort(f.begin(), f.end());
                        auto& rec = fmap[f];
                        rec.f = f;
                        rec.opp = t[c];
                        ++rec.count;
                    }
                }
                std::vector<std::pair<Tri, int>> bfaces;
                std::map<std::pair<Vid, Vid>, std::vector<size_t>> edge_faces;
                std::set<Vid> bverts;
                for (const auto& [f, rec] : fmap) {
                    if (rec.count != 1) continue;
                    const int in_s = exact_det_sign(
                        geo.Xq[s1][f[0]],
                        geo.Xq[s1][f[1]],
                        geo.Xq[s1][f[2]],
                        geo.Xq[s1][rec.opp]);
                    if (in_s == 0) {
                        bfaces.clear();
                        break;
                    }
                    const size_t idx = bfaces.size();
                    bfaces.emplace_back(f, -in_s);
                    for (int e_i = 0; e_i < 3; ++e_i) {
                        Vid u = f[e_i], v = f[(e_i + 1) % 3];
                        if (u > v) std::swap(u, v);
                        edge_faces[{u, v}].push_back(idx);
                        bverts.insert(f[e_i]);
                    }
                }
                bool closed_connected = !bfaces.empty();
                for (const auto& [edge, inc] : edge_faces) {
                    if (inc.size() != 2) {
                        closed_connected = false;
                        break;
                    }
                }
                if (closed_connected) {
                    std::vector<char> vis(bfaces.size(), 0);
                    std::vector<size_t> st_bfs = {0};
                    vis[0] = 1;
                    size_t reached = 0;
                    while (!st_bfs.empty()) {
                        const size_t u = st_bfs.back();
                        st_bfs.pop_back();
                        ++reached;
                        const Tri& f = bfaces[u].first;
                        for (int e_i = 0; e_i < 3; ++e_i) {
                            Vid a = f[e_i], b = f[(e_i + 1) % 3];
                            if (a > b) std::swap(a, b);
                            for (const size_t nb : edge_faces[{a, b}]) {
                                if (!vis[nb]) {
                                    vis[nb] = 1;
                                    st_bfs.push_back(nb);
                                }
                            }
                        }
                    }
                    if (reached != bfaces.size()) closed_connected = false;
                }
                if (closed_connected) {
                    std::vector<QPoint> cands;
                    for (const Vid v : e.op_vertices) {
                        if (v < geo.Xq[s1].size()) cands.push_back(geo.Xq[s1][v]);
                    }
                    if (e.op_vertices.size() >= 2 && e.op_vertices[0] < geo.Xq[s1].size() &&
                        e.op_vertices[1] < geo.Xq[s1].size()) {
                        QPoint mid;
                        for (int d = 0; d < 3; ++d)
                            mid[d] = (geo.Xq[s1][e.op_vertices[0]][d] +
                                      geo.Xq[s1][e.op_vertices[1]][d]) *
                                     Rat(0.5);
                        cands.push_back(std::move(mid));
                    }
                    if (!bverts.empty()) {
                        QPoint avg = {{Rat(0.), Rat(0.), Rat(0.)}};
                        for (const Vid v : bverts) {
                            for (int d = 0; d < 3; ++d) avg[d] = avg[d] + geo.Xq[s1][v][d];
                        }
                        const Rat inv(1.0 / double(bverts.size()));
                        for (int d = 0; d < 3; ++d) avg[d] = avg[d] * inv;
                        cands.push_back(std::move(avg));
                    }
                    for (const auto& pr : om->pairs) {
                        if (const auto* rp = dynamic_cast<const RadialPair*>(pr.get())) {
                            cands.push_back((forward ? rp->Sb : rp->Sa)->exact_centre());
                        }
                    }
                    for (const QPoint& o : cands) {
                        bool sees_all = true;
                        for (const auto& [f, out_sgn] : bfaces) {
                            if (exact_det_sign(
                                    geo.Xq[s1][f[0]],
                                    geo.Xq[s1][f[1]],
                                    geo.Xq[s1][f[2]],
                                    o) != -out_sgn) {
                                sees_all = false;
                                break;
                            }
                        }
                        if (!sees_all) continue;
                        D.star = true;
                        D.centre = o;
                        D.frustums.reserve(bfaces.size());
                        const Rat third = Rat(1.) / Rat(3.);
                        for (const auto& [f, out_sgn] : bfaces) {
                            BoundaryFrustum bf;
                            bf.f = {{&geo.Xq[s1][f[0]], &geo.Xq[s1][f[1]], &geo.Xq[s1][f[2]]}};
                            bf.out_sgn = out_sgn;
                            QPoint fmid;
                            for (int d = 0; d < 3; ++d) {
                                fmid[d] = ((*bf.f[0])[d] + (*bf.f[1])[d] + (*bf.f[2])[d]) * third;
                            }
                            for (int e_i = 0; e_i < 3; ++e_i) {
                                bf.cone_sg[e_i] =
                                    exact_det_sign(o, *bf.f[e_i], *bf.f[(e_i + 1) % 3], fmid);
                            }
                            std::vector<PieceVertex> fv = {
                                PieceVertex{0, QBary{}, *bf.f[0]},
                                PieceVertex{0, QBary{}, *bf.f[1]},
                                PieceVertex{0, QBary{}, *bf.f[2]}};
                            bf.f_box = box_of(fv);
                            D.frustums.push_back(std::move(bf));
                        }
                        break;
                    }
                }
                auto& D_ref = domains.emplace(reg, std::move(D)).first->second;
                if (D_ref.star) {
                    for (BoundaryFrustum& bf : D_ref.frustums) {
                        bf.out_plane = ClipPlaneData(*bf.f[0], *bf.f[1], *bf.f[2], bf.out_sgn);
                        for (int e_i = 0; e_i < 3; ++e_i) {
                            if (bf.cone_sg[e_i] != 0) {
                                bf.side_plane[e_i] = ClipPlaneData(
                                    D_ref.centre,
                                    *bf.f[e_i],
                                    *bf.f[(e_i + 1) % 3],
                                    bf.cone_sg[e_i]);
                            }
                        }
                    }
                }
                return D_ref;
            };

            std::vector<TetPlanes> moving_planes;
            if (identity_known) {
                moving_planes.reserve(moving.size());
                for (const Moving& m : moving) {
                    moving_planes.emplace_back(
                        std::array<const QPoint*, 4>{{&m.c[0], &m.c[1], &m.c[2], &m.c[3]}});
                }
            }
            std::vector<std::optional<TetPlanes>> t1_planes(T1.size());
            const auto get_t1_planes = [&](const size_t q) -> const TetPlanes& {
                if (!t1_planes[q]) {
                    const Tet& t = T1[q];
                    t1_planes[q].emplace(
                        std::array<const QPoint*, 4>{
                            {&geo.Xq[s1][t[0]],
                             &geo.Xq[s1][t[1]],
                             &geo.Xq[s1][t[2]],
                             &geo.Xq[s1][t[3]]}});
                }
                return *t1_planes[q];
            };

            std::unordered_map<uint64_t, QBary> entry_bary; // by vertex id and tet
            std::vector<std::optional<QTetFrame>> entry_frame(T1.size());
            for (const uint32_t pid : cand) {
                const Poly& P = polys[pid];
                const std::pair<Eigen::Vector3d, Eigen::Vector3d> pbox{P.lo, P.hi};
                std::vector<PieceVertex> pv;
                if (identity_known) {
                    bool any_m_box = false;
                    for (const Moving& m : moving) {
                        if (boxes_meet(pbox, m.box)) {
                            any_m_box = true;
                            break;
                        }
                    }
                    if (!any_m_box) continue;
                    pv.reserve(P.v.size());
                    for (const uint32_t v : P.v) pv.emplace_back(v, QBary{}, pos[v], pos_d[v]);
                    bool meets = false;
                    for (size_t mi = 0; mi < moving.size(); ++mi) {
                        if (!boxes_meet(pbox, moving[mi].box)) continue;
                        if (clip_tet_nonempty(pv, moving_planes[mi])) {
                            meets = true;
                            break;
                        }
                    }
                    if (!meets) continue;
                }
                // Every polygon is partitioned against the active union D_ext (`mine` = P \cap
                // D_ext, `rem` = P \setminus D_ext) so mine \sqcup rem == P identically with zero
                // gaps even when histories without exact positions bend interfaces by half-ulp
                // midpoint splits.
                const uint32_t dkey = (P.region == VolumePoint::kAnyRegion && multi_region)
                                          ? VolumePoint::kAnyRegion
                                          : kActiveUnion;
                const DomainCache& D = get_domain(dkey);
                if (D.tets.empty() || !boxes_meet(pbox, D.box)) continue;
                const DomainCache& D_ext = D;

                if (pv.empty()) {
                    bool any_t_box = false;
                    for (const size_t q : D.tets) {
                        if (boxes_meet(pbox, tbox[q])) {
                            any_t_box = true;
                            break;
                        }
                    }
                    if (!any_t_box) continue;
                    pv.reserve(P.v.size());
                    for (const uint32_t v : P.v) pv.emplace_back(v, QBary{}, pos[v], pos_d[v]);
                }
                std::vector<Piece> mine;
                std::vector<size_t> hit_ext;
                Eigen::Vector3d hit_lo =
                    Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
                Eigen::Vector3d hit_hi = -hit_lo;
                for (const size_t q : D.tets) {
                    if (!boxes_meet(pbox, tbox[q])) continue;
                    const Tet& t = T1[q];
                    auto inside = clip_tet(pv, get_t1_planes(q), name0);
                    if (inside.empty()) continue;
                    const auto ibox = box_of(inside);
                    hit_lo = hit_lo.cwiseMin(ibox.first);
                    hit_hi = hit_hi.cwiseMax(ibox.second);
                    hit_ext.push_back(q);
                    for (auto& v : inside) {
                        const uint64_t bkey = (uint64_t(v.id) << 20) ^ uint64_t(q);
                        auto it = entry_bary.find(bkey);
                        if (it == entry_bary.end()) {
                            if (!entry_frame[q]) {
                                entry_frame[q] = q_frame(
                                    geo.Xq[s1][t[0]],
                                    geo.Xq[s1][t[1]],
                                    geo.Xq[s1][t[2]],
                                    geo.Xq[s1][t[3]]);
                            }
                            it =
                                entry_bary.emplace(bkey, q_barycentric(*entry_frame[q], v.x)).first;
                        }
                        v.b = it->second;
                    }
                    mine.push_back(Piece{t, std::move(inside), pid});
                }
                if (mine.empty()) continue;

                std::vector<std::vector<PieceVertex>> rem;
                if (D_ext.star && hit_ext.size() >= 3) {
                    const Eigen::Vector3d od = to_d(D_ext.centre);
                    const Eigen::Vector3d dlo = hit_lo;
                    const Eigen::Vector3d dhi = hit_hi;
                    const double scale =
                        std::max({1.0, dlo.cwiseAbs().maxCoeff(), dhi.cwiseAbs().maxCoeff()});
                    const double hit_span = (dhi - dlo).maxCoeff();
                    const double peel_step = std::ldexp(
                        1.0,
                        int(std::floor(std::log2(std::max(hit_span * 0.125, scale * 1e-12)))));
                    std::vector<PieceVertex> core = pv;
                    for (int d = 0; d < 3 && !core.empty(); ++d) {
                        const double lo_cut = (std::floor(dlo[d] / peel_step) - 1.0) * peel_step;
                        const double hi_cut = (std::ceil(dhi[d] / peel_step) + 1.0) * peel_step;
                        const int u = (d + 1) % 3, w = (d + 2) % 3;
                        const auto make_axis_plane = [&](const double val) {
                            std::array<QPoint, 3> ax = {
                                {{{Rat(0.), Rat(0.), Rat(0.)}},
                                 {{Rat(0.), Rat(0.), Rat(0.)}},
                                 {{Rat(0.), Rat(0.), Rat(0.)}}}};
                            const Rat qv(val);
                            ax[0][d] = qv;
                            ax[1][d] = qv;
                            ax[1][u] = Rat(1.);
                            ax[2][d] = qv;
                            ax[2][w] = Rat(1.);
                            return ax;
                        };
                        if (pbox.first[d] < lo_cut) {
                            const auto axP = make_axis_plane(lo_cut);
                            auto out = clip_plane(core, axP[0], axP[1], axP[2], -1, name0);
                            if (!out.empty()) rem.push_back(std::move(out));
                            core = clip_plane(core, axP[0], axP[1], axP[2], 1, name0);
                        }
                        if (!core.empty() && pbox.second[d] > hi_cut) {
                            const auto axP = make_axis_plane(hi_cut);
                            auto out = clip_plane(core, axP[0], axP[1], axP[2], 1, name0);
                            if (!out.empty()) rem.push_back(std::move(out));
                            core = clip_plane(core, axP[0], axP[1], axP[2], -1, name0);
                        }
                    }
                    if (!core.empty()) {
                        const auto cbox = box_of(core);
                        const std::pair<Eigen::Vector3d, Eigen::Vector3d> pyr_box{
                            cbox.first.cwiseMin(od),
                            cbox.second.cwiseMax(od)};
                        for (const BoundaryFrustum& bf : D_ext.frustums) {
                            if (!boxes_meet(bf.f_box, pyr_box)) continue;
                            auto sub = clip_plane(core, bf.out_plane, name0);
                            for (int e_i = 0; e_i < 3 && !sub.empty(); ++e_i) {
                                if (bf.cone_sg[e_i] == 0) continue;
                                sub = clip_plane(sub, bf.side_plane[e_i], name0);
                            }
                            if (!sub.empty()) rem.push_back(std::move(sub));
                        }
                    }
                } else {
                    rem = {pv};
                    for (const size_t q : hit_ext) {
                        const TetPlanes& tp = get_t1_planes(q);
                        std::vector<std::vector<PieceVertex>> next;
                        for (auto& Q : rem) {
                            if (!clip_tet_nonempty(Q, tp)) {
                                next.push_back(std::move(Q));
                                continue;
                            }
                            std::vector<PieceVertex> cur = Q;
                            for (int f = 0; f < 4 && !cur.empty(); ++f) {
                                const ClipPlaneData& in_pl = tp.face[f];
                                const ClipPlaneData out_pl(
                                    *in_pl.a,
                                    *in_pl.b,
                                    *in_pl.c,
                                    -in_pl.sgn);
                                auto out = clip_plane(cur, out_pl, name0);
                                if (!out.empty()) next.push_back(std::move(out));
                                cur = clip_plane(cur, in_pl, name0);
                            }
                        }
                        rem = std::move(next);
                    }
                }
                for (auto& pc : mine) pieces.push_back(std::move(pc));
                rests.push_back(Rest{pid, std::move(rem)});
            }
            if (rests.empty()) continue;
            for (const auto& pc : pieces) {
                for (const auto& v : pc.v) pre_pos.try_emplace(v.id, v.x);
            }
            // through the pairs, as OpMap::apply_with takes a point
            try {
                if (!forward) {
                    for (auto& pc : pieces) {
                        for (Vid& v : pc.t) {
                            if (const auto it = om->rename.find(v); it != om->rename.end())
                                v = it->second;
                        }
                    }
                }
                const size_t np = om->pairs.size();
                for (size_t i = 0; i < np; ++i) {
                    const auto& pr = om->pairs[forward ? i : np - 1 - i];
                    std::vector<Piece> mapped, other;
                    for (auto& pc : pieces)
                        (pr->has(pc.t, forward) ? mapped : other).push_back(std::move(pc));
                    if (!mapped.empty()) pr->map_pieces(mapped, forward, ctx);
                    pieces = std::move(other);
                    for (auto& pc : mapped) pieces.push_back(std::move(pc));
                }
                if (forward) {
                    for (auto& pc : pieces) {
                        for (Vid& v : pc.t) {
                            for (const auto& [real, nm] : om->rename) {
                                if (v == nm) v = real;
                            }
                        }
                    }
                }
                for (const auto& pc : pieces) {
                    if (!region_after.count(sorted(pc.t)))
                        throw Fail("surfaces: a piece in no tet after");
                }
            } catch (const Fail&) {
                ++st.ops_failed;
                continue;
            }
            st.pieces_mapped += pieces.size();
            ++st.ops_touched;
            for (const auto& pc : pieces) {
                for (const auto& v : pc.v) {
                    ExactPoint Y = geo.place_q(s2, pc.t, v.b);
                    const auto it = fpos.find(v.id);
                    if (it == fpos.end()) {
                        fpos.emplace(v.id, std::move(Y));
                        where.emplace(v.id, std::make_pair(pc.t, v.b));
                    } else if (!QPointEq()(it->second, Y)) {
                        ++st.inconsistent_vertices;
                    }
                }
            }
        }
        for (const auto& r : rests) {
            for (const auto& part : r.parts) {
                for (const auto& v : part) {
                    const auto it = fpos.find(v.id);
                    if (it == fpos.end()) {
                        fpos.emplace(v.id, v.x);
                    } else if (!QPointEq()(it->second, v.x)) {
                        ++st.inconsistent_vertices;
                    }
                }
            }
        }
        for (const auto& r : rests) kill_poly(r.poly);

        std::set<uint32_t> rounded;
        // The vertices this operation changed: new, moved or rounded. An untouched polygon was
        // without corners inside its edges before, so only a changed vertex can land in one.
        std::vector<std::pair<uint32_t, Eigen::Vector3d>> changed;
        for (const auto& [id, x] : fpos) {
            if (id >= pos.size() || rounded.count(id) || !QPointEq()(x, pos[id])) {
                changed.emplace_back(id, to_d(x));
            }
        }
        std::vector<uint32_t> around;
        const auto visit = [&](std::array<int64_t, 3> a,
                               std::array<int64_t, 3> b,
                               std::vector<uint32_t>& dst,
                               const std::function<bool(const Poly&)>& meets) {
            for (int d = 0; d < 3; ++d) {
                a[d] = std::max(a[d], k_lo[d]);
                b[d] = std::min(b[d], k_hi[d]);
            }
            for (int64_t x = a[0]; x <= b[0]; ++x) {
                for (int64_t y = a[1]; y <= b[1]; ++y) {
                    for (int64_t z = a[2]; z <= b[2]; ++z) {
                        const auto it = grid.find({{x, y, z}});
                        if (it == grid.end()) continue;
                        auto& bucket = it->second;
                        size_t dead = 0;
                        for (const uint32_t id : bucket) dead += !polys[id].alive;
                        if (2 * dead > bucket.size()) {
                            bucket.erase(
                                std::remove_if(
                                    bucket.begin(),
                                    bucket.end(),
                                    [&](const uint32_t id) { return !polys[id].alive; }),
                                bucket.end());
                        }
                        for (const uint32_t id : bucket) {
                            if (!polys[id].alive || seen_stamp[id] == cur_stamp) continue;
                            if (!meets(polys[id])) continue;
                            seen_stamp[id] = cur_stamp;
                            dst.push_back(id);
                        }
                    }
                }
            }
        };
        {
            next_stamp();
            // Only a polygon whose box holds a changed vertex can need anything: a new vertex can
            // only merge with one of its corners there, a changed one land in one of its edges, a
            // rounded one bend it. The changed vertices by grid cell: each cell scanned once.
            std::unordered_map<std::array<int64_t, 3>, std::vector<Eigen::Vector3d>, KeyHash>
                by_cell;
            std::vector<Eigen::Vector3d> all_changed_d, outside_changed_d;
            all_changed_d.reserve(changed.size() * 2);
            const auto file = [&](const Eigen::Vector3d& d) {
                all_changed_d.push_back(d);
                const Eigen::Vector3d gp = grid_pad(d);
                const Eigen::Vector3d dlo_p = d - gp, dhi_p = d + gp;
                if ((dlo_p.array() < ops_lo.array()).any() ||
                    (dhi_p.array() > ops_hi.array()).any()) {
                    outside_changed_d.push_back(d);
                }
                auto a = key(dlo_p), b = key(dhi_p);
                for (int dim = 0; dim < 3; ++dim) {
                    a[dim] = std::max(a[dim], k_lo[dim]);
                    b[dim] = std::min(b[dim], k_hi[dim]);
                }
                if (a[0] > b[0] || a[1] > b[1] || a[2] > b[2]) return;
                for (int64_t x = a[0]; x <= b[0]; ++x) {
                    for (int64_t y = a[1]; y <= b[1]; ++y) {
                        for (int64_t z = a[2]; z <= b[2]; ++z) by_cell[{{x, y, z}}].push_back(d);
                    }
                }
            };
            for (const auto& [id, d] : changed) {
                file(d);
                // and where a moved vertex was: the polygons it is a corner of hold that
                if (id < pos_d.size()) file(pos_d[id]);
            }
            // Sort cell keys so polygon traversal order is deterministic across standard libraries.
            std::vector<std::array<int64_t, 3>> cell_keys;
            cell_keys.reserve(by_cell.size());
            for (const auto& kv : by_cell) cell_keys.push_back(kv.first);
            std::sort(cell_keys.begin(), cell_keys.end());
            for (const auto& kc : cell_keys) {
                auto& ds = by_cell[kc];
                Eigen::Vector3d dlo = ds[0], dhi = ds[0];
                for (const auto& d : ds) {
                    dlo = dlo.cwiseMin(d);
                    dhi = dhi.cwiseMax(d);
                }
                if (ds.size() > 16) {
                    std::sort(
                        ds.begin(),
                        ds.end(),
                        [](const Eigen::Vector3d& x, const Eigen::Vector3d& y) {
                            return x[0] < y[0];
                        });
                }
                visit(kc, kc, around, [&](const Poly& P) {
                    if (!boxes_meet({P.lo, P.hi}, {dlo, dhi})) return false;
                    if (ds.size() <= 16) {
                        for (const auto& d : ds) {
                            if (boxes_meet({P.lo, P.hi}, {d, d})) return true;
                        }
                        return false;
                    }
                    const double pad = std::max(
                                           {P.lo.cwiseAbs().maxCoeff(),
                                            P.hi.cwiseAbs().maxCoeff(),
                                            dlo.cwiseAbs().maxCoeff(),
                                            dhi.cwiseAbs().maxCoeff()}) *
                                       0x1p-40;
                    auto it = std::lower_bound(
                        ds.begin(),
                        ds.end(),
                        P.lo[0] - pad,
                        [](const Eigen::Vector3d& x, const double v) { return x[0] < v; });
                    for (; it != ds.end() && (*it)[0] <= P.hi[0] + pad; ++it) {
                        if (boxes_meet({P.lo, P.hi}, {*it, *it})) return true;
                    }
                    return false;
                });
            }
            const auto scan_extra = [&](std::vector<uint32_t>& list,
                                        std::vector<char>& in_list,
                                        const std::vector<Eigen::Vector3d>& pts_d) {
                if (list.empty() || pts_d.empty()) return;
                compact_list(list, in_list);
                Eigen::Vector3d all_dlo = pts_d[0], all_dhi = pts_d[0];
                for (const auto& d : pts_d) {
                    all_dlo = all_dlo.cwiseMin(d);
                    all_dhi = all_dhi.cwiseMax(d);
                }
                for (const uint32_t id : list) {
                    if (!polys[id].alive || seen_stamp[id] == cur_stamp) continue;
                    const Poly& P = polys[id];
                    if (!boxes_meet({P.lo, P.hi}, {all_dlo, all_dhi})) continue;
                    bool hit = false;
                    for (const auto& d : pts_d) {
                        if (boxes_meet({P.lo, P.hi}, {d, d})) {
                            hit = true;
                            break;
                        }
                    }
                    if (hit) {
                        seen_stamp[id] = cur_stamp;
                        around.push_back(id);
                    }
                }
            };
            scan_extra(large_polys, in_large_polys, all_changed_d);
            scan_extra(outside_polys, in_outside_polys, outside_changed_d);
        }
        std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> canon;
        std::unordered_map<uint32_t, uint32_t> rep;
        for (const uint32_t pid : around) {
            for (const uint32_t v : polys[pid].v) {
                const auto [it, fresh] = canon.emplace(pos[v], v);
                if (!fresh && v < it->second) it->second = v;
            }
        }
        for (const auto& [id, x] : fpos) {
            const auto [it, fresh] = canon.emplace(x, id);
            if (!fresh && id < it->second) it->second = id;
        }
        for (const uint32_t pid : around) {
            for (const uint32_t v : polys[pid].v) rep[v] = canon.at(pos[v]);
        }
        for (const auto& [id, x] : fpos) rep[id] = canon.at(x);
        const auto R = [&](const uint32_t id) { return rep.count(id) ? rep.at(id) : id; };

        if (pos.size() < ctx.next_id) {
            pos.resize(ctx.next_id, ExactPoint{});
            pos_d.resize(ctx.next_id, Eigen::Vector3d::Zero());
            pos_ver.resize(ctx.next_id, 1);
        }
        for (const auto& [id, x] : fpos) {
            const uint32_t rid = rep.at(id);
            set_pos(rid, x, to_d(x));
        }

        struct NewPoly
        {
            std::vector<uint32_t> v;
            uint32_t sheet, region;
            uint64_t affine_tag;
            double lip_bound = 1.0;
        };
        std::vector<NewPoly> made;
        const auto add = [&](const std::vector<uint32_t>& ids,
                             const uint32_t sheet,
                             const uint32_t region,
                             const uint64_t affine_tag,
                             const double lip_bound) {
            std::vector<uint32_t> v;
            for (const uint32_t id : ids) {
                const uint32_t r = R(id);
                if (v.empty() || v.back() != r) v.push_back(r);
            }
            while (v.size() > 1 && v.front() == v.back()) v.pop_back();
            if (v.size() >= 3)
                made.push_back(NewPoly{std::move(v), sheet, region, affine_tag, lip_bound});
        };
        for (const auto& dp : direct_pieces) {
            add(dp.ids, dp.sheet, dp.region, dp.affine_tag, dp.lip_bound);
        }
        for (const auto& pc : pieces) {
            std::vector<uint32_t> ids;
            ids.reserve(pc.v.size());
            bool all_stayed = !pc.v.empty();
            for (const auto& v : pc.v) {
                ids.push_back(v.id);
                if (all_stayed) {
                    const auto pit = pre_pos.find(v.id);
                    const auto fit = fpos.find(v.id);
                    if (pit == pre_pos.end() || fit == fpos.end() ||
                        !QPointEq()(pit->second, fit->second)) {
                        all_stayed = false;
                    }
                }
            }
            const uint64_t ptag = all_stayed ? polys[pc.poly].affine_tag : next_affine_tag++;
            const double plip =
                all_stayed ? polys[pc.poly].lip_bound : polys[pc.poly].lip_bound * op_amp;
            add(ids, polys[pc.poly].sheet, region_after.at(sorted(pc.t)), ptag, plip);
        }
        for (const auto& r : rests) {
            for (const auto& part : r.parts) {
                std::vector<uint32_t> ids;
                ids.reserve(part.size());
                for (const auto& v : part) ids.push_back(v.id);
                const uint32_t reg =
                    (polys[r.poly].region == VolumePoint::kAnyRegion && !multi_region)
                        ? R1[0]
                        : polys[r.poly].region;
                add(ids,
                    polys[r.poly].sheet,
                    reg,
                    polys[r.poly].affine_tag,
                    polys[r.poly].lip_bound);
            }
        }
        // No corner of a polygon inside another's edge: a vertex in the neighborhood that lies
        // strictly inside an edge of another polygon goes into that edge. The polygons made
        // against every vertex around; those around, untouched, against the changed ones only.
        const auto insert_on_edges = [&](const bool only_rounded) -> size_t {
            const size_t inserted_before = st.inserted_on_edges;
            const auto holds_rounded = [&](const std::vector<uint32_t>& v) {
                for (const uint32_t x : v) {
                    if (rounded.count(x)) return true;
                }
                return false;
            };
            constexpr double eps = std::numeric_limits<double>::epsilon();
            std::set<uint32_t> cand_v, changed_v;
            std::unordered_set<std::array<int64_t, 3>, KeyHash> edge_cells;
            std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> outside_edge_boxes;
            const auto mark_edge_cells = [&](const std::vector<uint32_t>& v, const bool remap) {
                if (v.size() < 2) return;
                for (size_t i = 0; i < v.size(); ++i) {
                    const uint32_t a = remap ? R(v[i]) : v[i];
                    const uint32_t b = remap ? R(v[(i + 1) % v.size()]) : v[(i + 1) % v.size()];
                    const Eigen::Vector3d& da = pos_d[a];
                    const Eigen::Vector3d& db = pos_d[b];
                    const Eigen::Vector3d dab = db - da;
                    const double Mab = std::max(da.cwiseAbs().maxCoeff(), db.cwiseAbs().maxCoeff());
                    const Eigen::Vector3d ep = grid_pad(da).cwiseMax(grid_pad(db)) +
                                               Eigen::Vector3d::Constant(32.0 * eps * Mab + 1e-280);
                    const Eigen::Vector3d elo = da.cwiseMin(db) - ep;
                    const Eigen::Vector3d ehi = da.cwiseMax(db) + ep;
                    if ((elo.array() < ops_lo.array()).any() ||
                        (ehi.array() > ops_hi.array()).any()) {
                        outside_edge_boxes.emplace_back(elo, ehi);
                    }
                    // The grid's cells: only a vertex in the operations' box is found through
                    // them (one outside it, of a polygon outside it, through the edge's box
                    // above), so the edge is clipped to that box and stepped from its nearer end,
                    // padded by the roundings there, not by those of a far end. A vertex in the
                    // box on the exact edge is within ce of the doubles' segment: its own
                    // rounding, the corners' -- the far one's taken along the segment no further
                    // than the vertex is from the near one, so a relative 2^-52 of where the
                    // vertex is -- and those of clipping and stepping, all a few units in the last
                    // place of the near end and the box. Both ends far (a segment across the box
                    // from far off on both sides) and the pad is as wide as the uncertainty of
                    // where the segment is.
                    const bool a_near = da.cwiseAbs().maxCoeff() <= db.cwiseAbs().maxCoeff();
                    const Eigen::Vector3d& dn = a_near ? da : db;
                    const Eigen::Vector3d dnf = a_near ? dab : Eigen::Vector3d(-dab);
                    const double Mn = std::max(
                        {dn.cwiseAbs().maxCoeff(),
                         ops_lo.cwiseAbs().maxCoeff(),
                         ops_hi.cwiseAbs().maxCoeff()});
                    const double ce = 64.0 * eps * Mn + 1e-280;
                    double t_min = 0.0, t_max = 1.0;
                    bool seg_in_box = std::isfinite(ce);
                    for (int dim = 0; dim < 3 && seg_in_box; ++dim) {
                        const double lo_d = ops_lo[dim] - ce, hi_d = ops_hi[dim] + ce;
                        const double d_dim = dnf[dim];
                        if (d_dim == 0.0) {
                            if (dn[dim] < lo_d || dn[dim] > hi_d) seg_in_box = false;
                        } else {
                            double t0_d = (lo_d - dn[dim]) / d_dim;
                            double t1_d = (hi_d - dn[dim]) / d_dim;
                            if (t0_d > t1_d) std::swap(t0_d, t1_d);
                            if (std::isfinite(t0_d)) t_min = std::max(t_min, t0_d);
                            if (std::isfinite(t1_d)) t_max = std::min(t_max, t1_d);
                            if (t_min > t_max) seg_in_box = false;
                        }
                    }
                    if (!seg_in_box) continue;
                    const Eigen::Vector3d ca = dn + t_min * dnf;
                    const Eigen::Vector3d cb = dn + t_max * dnf;
                    const Eigen::Vector3d cab = cb - ca;
                    const Eigen::Vector3d sp =
                        grid_pad(ca).cwiseMax(grid_pad(cb)) + Eigen::Vector3d::Constant(ce);
                    const double steps_d = std::ceil(cab.cwiseAbs().maxCoeff() / h);
                    const int64_t nsteps = (!std::isfinite(steps_d) || steps_d >= 1024.0)
                                               ? 1024
                                               : std::max<int64_t>(1, int64_t(steps_d));
                    for (int64_t s = 0; s < nsteps; ++s) {
                        const double t0 = double(s) / double(nsteps);
                        const double t1 = double(s + 1) / double(nsteps);
                        const Eigen::Vector3d p0 = ca + t0 * cab;
                        const Eigen::Vector3d p1 = ca + t1 * cab;
                        auto ka = key(p0.cwiseMin(p1) - sp);
                        auto kb = key(p0.cwiseMax(p1) + sp);
                        for (int d = 0; d < 3; ++d) {
                            ka[d] = std::max(ka[d], k_lo[d]);
                            kb[d] = std::min(kb[d], k_hi[d]);
                        }
                        for (int64_t x = ka[0]; x <= kb[0]; ++x) {
                            for (int64_t y = ka[1]; y <= kb[1]; ++y) {
                                for (int64_t z = ka[2]; z <= kb[2]; ++z) {
                                    edge_cells.insert({{x, y, z}});
                                }
                            }
                        }
                    }
                }
            };
            for (const auto& m : made) {
                for (const uint32_t v : m.v) cand_v.insert(v);
                if (!only_rounded || holds_rounded(m.v)) mark_edge_cells(m.v, false);
            }
            for (const uint32_t id : around) {
                for (const uint32_t v : polys[id].v) cand_v.insert(R(v));
                if (only_rounded && holds_rounded(polys[id].v)) mark_edge_cells(polys[id].v, true);
            }
            st.edge_cells += edge_cells.size();
            if (!edge_cells.empty()) {
                next_stamp();
                const auto collect_poly_verts = [&](const uint32_t id) {
                    if (!polys[id].alive || seen_stamp[id] == cur_stamp) return;
                    seen_stamp[id] = cur_stamp;
                    for (const uint32_t v : polys[id].v) {
                        const uint32_t r = R(v);
                        const auto ck = key(pos_d[r]);
                        if (ck[0] < k_lo[0] || ck[0] > k_hi[0] || ck[1] < k_lo[1] ||
                            ck[1] > k_hi[1] || ck[2] < k_lo[2] || ck[2] > k_hi[2]) {
                            continue;
                        }
                        if (edge_cells.count(ck)) cand_v.insert(r);
                    }
                };
                for (const auto& kc : edge_cells) {
                    const auto it = grid.find(kc);
                    if (it == grid.end()) continue;
                    auto& bucket = it->second;
                    size_t dead = 0;
                    for (const uint32_t id : bucket) dead += !polys[id].alive;
                    if (2 * dead > bucket.size()) {
                        bucket.erase(
                            std::remove_if(
                                bucket.begin(),
                                bucket.end(),
                                [&](const uint32_t id) { return !polys[id].alive; }),
                            bucket.end());
                    }
                    for (const uint32_t id : bucket) collect_poly_verts(id);
                }
                compact_list(large_polys, in_large_polys);
                for (const uint32_t id : large_polys) collect_poly_verts(id);
            }
            if (!outside_edge_boxes.empty() && !outside_polys.empty()) {
                compact_list(outside_polys, in_outside_polys);
                Eigen::Vector3d all_elo = outside_edge_boxes[0].first;
                Eigen::Vector3d all_ehi = outside_edge_boxes[0].second;
                for (const auto& eb : outside_edge_boxes) {
                    all_elo = all_elo.cwiseMin(eb.first);
                    all_ehi = all_ehi.cwiseMax(eb.second);
                }
                next_stamp();
                for (const uint32_t id : outside_polys) {
                    if (!polys[id].alive || seen_stamp[id] == cur_stamp) continue;
                    seen_stamp[id] = cur_stamp;
                    const Poly& P = polys[id];
                    if (!boxes_meet({P.lo, P.hi}, {all_elo, all_ehi})) continue;
                    for (const uint32_t v : P.v) {
                        const uint32_t r = R(v);
                        const Eigen::Vector3d& pr = pos_d[r];
                        if (!boxes_meet({pr, pr}, {all_elo, all_ehi})) continue;
                        for (const auto& eb : outside_edge_boxes) {
                            if (boxes_meet({pr, pr}, eb)) {
                                cand_v.insert(r);
                                break;
                            }
                        }
                    }
                }
            }
            for (const auto& [id, d] : changed) {
                changed_v.insert(R(id));
            }
            struct MpzDiffScratch
            {
                mpz_t num, den;
                MpzDiffScratch()
                {
                    mpz_init(num);
                    mpz_init(den);
                }
                ~MpzDiffScratch()
                {
                    mpz_clear(num);
                    mpz_clear(den);
                }
            } mpz_ds;
            // Exact GCD-free (a - b) ~= mant * 2^exp_out with 0.5 <= |mant| < 1 and rel err <=
            // 2e-15.
            const auto diff_exp_mant =
                [&](const Rat& a, const Rat& b, double& mant, long& exp_out) -> bool {
                if (mpq_equal(a.value, b.value)) {
                    mant = 0.0;
                    exp_out = 0;
                    return true;
                }
                mpz_mul(mpz_ds.num, mpq_numref(a.value), mpq_denref(b.value));
                mpz_submul(mpz_ds.num, mpq_numref(b.value), mpq_denref(a.value));
                if (mpz_sgn(mpz_ds.num) == 0) {
                    mant = 0.0;
                    exp_out = 0;
                    return true;
                }
                mpz_mul(mpz_ds.den, mpq_denref(a.value), mpq_denref(b.value));
                signed long en = 0, ed = 0;
                const double mn = mpz_get_d_2exp(&en, mpz_ds.num);
                const double md = mpz_get_d_2exp(&ed, mpz_ds.den);
                const double q = mn / md;
                if (!std::isfinite(q) || q == 0.0) return false;
                int ef = 0;
                mant = std::frexp(q, &ef);
                exp_out = (en - ed) + ef;
                return true;
            };
            struct PointBvh
            {
                struct Cluster
                {
                    uint32_t ref_v = 0;
                    long exp = 0;
                    std::vector<uint32_t> orig; // local idx -> original vertex id
                    std::vector<Eigen::Vector3d> rel_d;
                    std::unique_ptr<PointBvh> sub;
                };
                struct Node
                {
                    Eigen::Vector3d lo = Eigen::Vector3d::Zero();
                    Eigen::Vector3d hi = Eigen::Vector3d::Zero();
                    uint32_t left = 0; // child index if count == 0, else start offset in pts
                    uint32_t count = 0; // 0 => internal (children are left and left + 1)
                    int cluster = -1; // >= 0 => shifted sub-BVH for sub-double tight clusters
                };
                std::vector<uint32_t> pts;
                std::vector<Node> nodes;
                std::vector<Cluster> clusters;

                void build(
                    std::vector<uint32_t> ids,
                    const std::vector<Eigen::Vector3d>& pd,
                    const std::vector<ExactPoint>& qpos,
                    MpzDiffScratch& ds,
                    const std::vector<uint32_t>* orig_map = nullptr,
                    const int depth = 0)
                {
                    pts = std::move(ids);
                    nodes.clear();
                    clusters.clear();
                    if (pts.empty()) return;
                    nodes.reserve(pts.size() / 4 + 2);
                    nodes.push_back(Node{});
                    build_node(0, 0, uint32_t(pts.size()), pd, qpos, ds, orig_map, depth);
                }

                static bool
                diff_em(MpzDiffScratch& ds, const Rat& a, const Rat& b, double& mant, long& exp_out)
                {
                    if (mpq_equal(a.value, b.value)) {
                        mant = 0.0;
                        exp_out = 0;
                        return true;
                    }
                    mpz_mul(ds.num, mpq_numref(a.value), mpq_denref(b.value));
                    mpz_submul(ds.num, mpq_numref(b.value), mpq_denref(a.value));
                    if (mpz_sgn(ds.num) == 0) {
                        mant = 0.0;
                        exp_out = 0;
                        return true;
                    }
                    mpz_mul(ds.den, mpq_denref(a.value), mpq_denref(b.value));
                    signed long en = 0, ed = 0;
                    const double mn = mpz_get_d_2exp(&en, ds.num);
                    const double md = mpz_get_d_2exp(&ed, ds.den);
                    const double q = mn / md;
                    if (!std::isfinite(q) || q == 0.0) return false;
                    int ef = 0;
                    mant = std::frexp(q, &ef);
                    exp_out = (en - ed) + ef;
                    return true;
                }

                void build_node(
                    const uint32_t ni,
                    const uint32_t beg,
                    const uint32_t end,
                    const std::vector<Eigen::Vector3d>& pd,
                    const std::vector<ExactPoint>& qpos,
                    MpzDiffScratch& ds,
                    const std::vector<uint32_t>* orig_map,
                    const int depth)
                {
                    Eigen::Vector3d lo_n = pd[pts[beg]], hi_n = lo_n;
                    for (uint32_t i = beg + 1; i < end; ++i) {
                        const Eigen::Vector3d& p = pd[pts[i]];
                        lo_n = lo_n.cwiseMin(p);
                        hi_n = hi_n.cwiseMax(p);
                    }
                    nodes[ni].lo = lo_n;
                    nodes[ni].hi = hi_n;
                    const uint32_t n = end - beg;
                    if (n <= 16) {
                        nodes[ni].left = beg;
                        nodes[ni].count = n;
                        return;
                    }
                    const Eigen::Vector3d ext = hi_n - lo_n;
                    int ax = 0;
                    if (ext[1] > ext[ax]) ax = 1;
                    if (ext[2] > ext[ax]) ax = 2;
                    const double max_abs =
                        std::max({1.0, lo_n.cwiseAbs().maxCoeff(), hi_n.cwiseAbs().maxCoeff()});
                    if (ext[ax] <= 1e-12 * max_abs && depth < 4) {
                        const auto to_orig = [&](const uint32_t loc) {
                            return orig_map ? (*orig_map)[loc] : loc;
                        };
                        const uint32_t ref_v = to_orig(pts[beg]);
                        const ExactPoint& pref = qpos[ref_v];
                        std::vector<std::array<double, 3>> mv(n);
                        std::vector<std::array<long, 3>> ev(n);
                        long cl_exp = std::numeric_limits<long>::min();
                        bool ok_cl = true;
                        for (uint32_t k = 0; k < n && ok_cl; ++k) {
                            const ExactPoint& pw = qpos[to_orig(pts[beg + k])];
                            for (int d = 0; d < 3; ++d) {
                                if (!diff_em(ds, pw[d], pref[d], mv[k][d], ev[k][d])) {
                                    ok_cl = false;
                                    break;
                                }
                                if (mv[k][d] != 0.0) cl_exp = std::max(cl_exp, ev[k][d]);
                            }
                        }
                        if (ok_cl && cl_exp != std::numeric_limits<long>::min()) {
                            Cluster cl;
                            cl.ref_v = ref_v;
                            cl.exp = cl_exp;
                            cl.orig.resize(n);
                            cl.rel_d.resize(n);
                            std::vector<uint32_t> loc_ids(n);
                            for (uint32_t k = 0; k < n; ++k) {
                                cl.orig[k] = to_orig(pts[beg + k]);
                                loc_ids[k] = k;
                                for (int d = 0; d < 3; ++d) {
                                    if (mv[k][d] == 0.0) {
                                        cl.rel_d[k][d] = 0.0;
                                    } else {
                                        const long sh = ev[k][d] - cl_exp;
                                        cl.rel_d[k][d] =
                                            (sh < -800) ? 0.0 : cert_fast_ldexp(mv[k][d], int(sh));
                                    }
                                }
                            }
                            cl.sub = std::make_unique<PointBvh>();
                            cl.sub->build(
                                std::move(loc_ids),
                                cl.rel_d,
                                qpos,
                                ds,
                                &cl.orig,
                                depth + 1);
                            nodes[ni].left = beg;
                            nodes[ni].count = n;
                            nodes[ni].cluster = int(clusters.size());
                            clusters.push_back(std::move(cl));
                            return;
                        }
                    }
                    if (ext[ax] == 0.0) {
                        nodes[ni].left = beg;
                        nodes[ni].count = n;
                        return;
                    }
                    const uint32_t mid = beg + n / 2;
                    std::nth_element(
                        pts.begin() + beg,
                        pts.begin() + mid,
                        pts.begin() + end,
                        [&](const uint32_t u, const uint32_t v) { return pd[u][ax] < pd[v][ax]; });
                    const uint32_t lc = uint32_t(nodes.size());
                    nodes[ni].left = lc;
                    nodes[ni].count = 0;
                    nodes.push_back(Node{});
                    nodes.push_back(Node{});
                    build_node(lc, beg, mid, pd, qpos, ds, orig_map, depth);
                    build_node(lc + 1, mid, end, pd, qpos, ds, orig_map, depth);
                }
            };

            PointBvh bvh_placed, bvh_changed, bvh_rounded;
            bvh_placed
                .build(std::vector<uint32_t>(cand_v.begin(), cand_v.end()), pos_d, pos, mpz_ds);
            bvh_changed.build(
                std::vector<uint32_t>(changed_v.begin(), changed_v.end()),
                pos_d,
                pos,
                mpz_ds);
            if (only_rounded && !rounded.empty()) {
                std::vector<uint32_t> rlist;
                rlist.reserve(rounded.size());
                for (const uint32_t x : rounded) rlist.push_back(R(x));
                std::sort(rlist.begin(), rlist.end());
                rlist.erase(std::unique(rlist.begin(), rlist.end()), rlist.end());
                bvh_rounded.build(std::move(rlist), pos_d, pos, mpz_ds);
            }
            using EdgeCache = std::unordered_map<uint64_t, std::vector<uint32_t>>;
            EdgeCache cache_placed, cache_changed, cache_rounded;
            std::unordered_map<uint32_t, bounded::Point> dd_cache;
            const auto get_dd = [&](const uint32_t u) -> const bounded::Point& {
                auto [it, fresh] = dd_cache.emplace(u, bounded::Point{});
                if (fresh) it->second = bounded::of(pos[u]);
                return it->second;
            };
            struct MpzScratch
            {
                mpz_t ab_n[3];
                mpz_t z[6];
                MpzScratch()
                {
                    for (auto& x : ab_n) mpz_init(x);
                    for (auto& x : z) mpz_init(x);
                }
                ~MpzScratch()
                {
                    for (auto& x : ab_n) mpz_clear(x);
                    for (auto& x : z) mpz_clear(x);
                }
            } mpz_sc;
            const auto diff_num = [](mpz_t dst, const Rat& q, const Rat& p) {
                mpz_mul(dst, mpq_numref(q.value), mpq_denref(p.value));
                mpz_submul(dst, mpq_numref(p.value), mpq_denref(q.value));
            };
            const auto fix = [&](std::vector<uint32_t>& v, const PointBvh& bvh, EdgeCache& cache) {
                if (bvh.nodes.empty() || v.size() < 2) return;
                std::vector<uint32_t> out;
                out.reserve(v.size());
                for (size_t i = 0; i < v.size(); ++i) {
                    const uint32_t a = v[i], b = v[(i + 1) % v.size()];
                    out.push_back(a);
                    if (a == b) continue;
                    const bool fwd = a < b;
                    const uint32_t ea = fwd ? a : b;
                    const uint32_t eb = fwd ? b : a;
                    const uint64_t ekey = (uint64_t(ea) << 32) | uint64_t(eb);
                    auto [cit, inserted] = cache.emplace(ekey, std::vector<uint32_t>{});
                    if (inserted) {
                        auto& on = cit->second;
                        const Eigen::Vector3d& da = pos_d[ea];
                        const Eigen::Vector3d& db = pos_d[eb];
                        const Eigen::Vector3d dab = db - da;
                        const double Mab =
                            std::max(da.cwiseAbs().maxCoeff(), db.cwiseAbs().maxCoeff());
                        bool ab_ready = false;
                        bool dd_ab_ready = false;
                        bounded::Point dd_a{}, dd_ab{};
                        bounded::Bounded dd_ab2{};
                        int dom = 0, s_dom = 0;
                        const auto check_exact_cand = [&](const uint32_t w) {
                            const QPoint& A = pos[ea];
                            const QPoint& B = pos[eb];
                            const QPoint& W = pos[w];
                            const Eigen::Vector3d& dw = pos_d[w];
                            const double M = std::max(Mab, dw.cwiseAbs().maxCoeff());
                            if (!dd_ab_ready) {
                                dd_a = get_dd(ea);
                                dd_ab = get_dd(eb) - dd_a;
                                dd_ab2 =
                                    dd_ab[0] * dd_ab[0] + dd_ab[1] * dd_ab[1] + dd_ab[2] * dd_ab[2];
                                dd_ab_ready = true;
                            }
                            const bounded::Point dd_aw = get_dd(w) - dd_a;
                            if ((dd_ab[1] * dd_aw[2] - dd_ab[2] * dd_aw[1]).sign() != 0 ||
                                (dd_ab[2] * dd_aw[0] - dd_ab[0] * dd_aw[2]).sign() != 0 ||
                                (dd_ab[0] * dd_aw[1] - dd_ab[1] * dd_aw[0]).sign() != 0) {
                                return;
                            }
                            const bounded::Bounded dd_dot =
                                dd_ab[0] * dd_aw[0] + dd_ab[1] * dd_aw[1] + dd_ab[2] * dd_aw[2];
                            if (dd_dot.sign() < 0 || (dd_ab2 - dd_dot).sign() < 0) return;
                            if (!ab_ready) {
                                for (int d = 0; d < 3; ++d) diff_num(mpz_sc.ab_n[d], B[d], A[d]);
                                dom = 0;
                                if (std::abs(dab[1]) > std::abs(dab[dom]) &&
                                    mpz_sgn(mpz_sc.ab_n[1]) != 0)
                                    dom = 1;
                                if (std::abs(dab[2]) > std::abs(dab[dom]) &&
                                    mpz_sgn(mpz_sc.ab_n[2]) != 0)
                                    dom = 2;
                                if (mpz_sgn(mpz_sc.ab_n[dom]) == 0) {
                                    for (int d = 0; d < 3; ++d) {
                                        if (mpz_sgn(mpz_sc.ab_n[d]) != 0) dom = d;
                                    }
                                }
                                s_dom = mpz_sgn(mpz_sc.ab_n[dom]);
                                ab_ready = true;
                            }
                            if (s_dom == 0) return;
                            const double d_tol = 4.0 * eps * M + 1e-290;
                            if (s_dom > 0) {
                                if (dw[dom] <= da[dom] - d_tol || dw[dom] >= db[dom] + d_tol) {
                                    return;
                                }
                                if (dw[dom] <= da[dom] + d_tol &&
                                    !(mpq_cmp(A[dom].value, W[dom].value) < 0)) {
                                    return;
                                }
                                if (dw[dom] >= db[dom] - d_tol &&
                                    !(mpq_cmp(W[dom].value, B[dom].value) < 0)) {
                                    return;
                                }
                            } else {
                                if (dw[dom] <= db[dom] - d_tol || dw[dom] >= da[dom] + d_tol) {
                                    return;
                                }
                                if (dw[dom] <= db[dom] + d_tol &&
                                    !(mpq_cmp(B[dom].value, W[dom].value) < 0)) {
                                    return;
                                }
                                if (dw[dom] >= da[dom] - d_tol &&
                                    !(mpq_cmp(W[dom].value, A[dom].value) < 0)) {
                                    return;
                                }
                            }
                            diff_num(mpz_sc.z[0], W[dom], A[dom]);
                            const auto collin_axis = [&](const int u) {
                                diff_num(mpz_sc.z[1], W[u], A[u]);
                                const int s1 = s_dom * mpz_sgn(mpz_sc.z[1]);
                                const int s2 = mpz_sgn(mpz_sc.ab_n[u]) * mpz_sgn(mpz_sc.z[0]);
                                if (s1 != s2) return false;
                                if (s1 == 0) return true;
                                const long b_lhs =
                                    long(mpz_sizeinbase(mpz_sc.ab_n[dom], 2)) +
                                    long(mpz_sizeinbase(mpz_sc.z[1], 2)) +
                                    long(mpz_sizeinbase(mpq_denref(B[u].value), 2)) +
                                    long(mpz_sizeinbase(mpq_denref(W[dom].value), 2));
                                const long b_rhs =
                                    long(mpz_sizeinbase(mpz_sc.ab_n[u], 2)) +
                                    long(mpz_sizeinbase(mpz_sc.z[0], 2)) +
                                    long(mpz_sizeinbase(mpq_denref(B[dom].value), 2)) +
                                    long(mpz_sizeinbase(mpq_denref(W[u].value), 2));
                                if (std::abs(b_lhs - b_rhs) >= 4) return false;
                                mpz_mul(mpz_sc.z[2], mpz_sc.ab_n[dom], mpz_sc.z[1]);
                                mpz_mul(
                                    mpz_sc.z[3],
                                    mpq_denref(B[u].value),
                                    mpq_denref(W[dom].value));
                                mpz_mul(mpz_sc.z[4], mpz_sc.z[2], mpz_sc.z[3]);
                                mpz_mul(mpz_sc.z[2], mpz_sc.ab_n[u], mpz_sc.z[0]);
                                mpz_mul(
                                    mpz_sc.z[3],
                                    mpq_denref(B[dom].value),
                                    mpq_denref(W[u].value));
                                mpz_mul(mpz_sc.z[5], mpz_sc.z[2], mpz_sc.z[3]);
                                return mpz_cmp(mpz_sc.z[4], mpz_sc.z[5]) == 0;
                            };
                            const int u1 = (dom + 1) % 3, u2 = (dom + 2) % 3;
                            if (!collin_axis(u1) || !collin_axis(u2)) return;
                            on.push_back(w);
                        };
                        const auto walk_bvh = [&](auto&& self,
                                                  const PointBvh& tbvh,
                                                  const std::vector<Eigen::Vector3d>& tpd,
                                                  const std::vector<uint32_t>* orig_map,
                                                  const Eigen::Vector3d& tda,
                                                  const Eigen::Vector3d& tdb,
                                                  const double rel_pad_scale) -> void {
                            const Eigen::Vector3d tdab = tdb - tda;
                            const double tabn = tdab.norm();
                            const double tMab = std::max(
                                {1.0, tda.cwiseAbs().maxCoeff(), tdb.cwiseAbs().maxCoeff()});
                            const Eigen::Vector3d tlo = tda.cwiseMin(tdb), thi = tda.cwiseMax(tdb);
                            const double tpad = rel_pad_scale * tMab + 1e-290;
                            const Eigen::Vector3d tlo_pad = tlo - Eigen::Vector3d::Constant(tpad);
                            const Eigen::Vector3d thi_pad = thi + Eigen::Vector3d::Constant(tpad);
                            const double tqpad_base = 4.0 * tpad;
                            std::vector<uint32_t> stk;
                            stk.reserve(64);
                            stk.push_back(0);
                            while (!stk.empty()) {
                                const PointBvh::Node& nd = tbvh.nodes[stk.back()];
                                stk.pop_back();
                                if ((nd.hi.array() < tlo_pad.array()).any() ||
                                    (nd.lo.array() > thi_pad.array()).any()) {
                                    continue;
                                }
                                if (nd.count == 0) {
                                    const double qpad =
                                        tqpad_base +
                                        rel_pad_scale * std::max(
                                                            {tMab,
                                                             nd.lo.cwiseAbs().maxCoeff(),
                                                             nd.hi.cwiseAbs().maxCoeff()}) +
                                        1e-280;
                                    double t_lo = 0.0, t_hi = 1.0;
                                    bool hits = true;
                                    for (int d = 0; d < 3; ++d) {
                                        const double L = nd.lo[d] - qpad - tda[d];
                                        const double U = nd.hi[d] + qpad - tda[d];
                                        if (std::abs(tdab[d]) <= 1e-200) {
                                            if (L > 0.0 || U < 0.0) {
                                                hits = false;
                                                break;
                                            }
                                        } else {
                                            double s0 = L / tdab[d], s1 = U / tdab[d];
                                            if (s0 > s1) std::swap(s0, s1);
                                            if (std::isfinite(s0)) {
                                                t_lo = std::max(
                                                    t_lo,
                                                    s0 - (8.0 * eps * std::abs(s0) + 1e-12));
                                            }
                                            if (std::isfinite(s1)) {
                                                t_hi = std::min(
                                                    t_hi,
                                                    s1 + (8.0 * eps * std::abs(s1) + 1e-12));
                                            }
                                            if (t_lo > t_hi) {
                                                hits = false;
                                                break;
                                            }
                                        }
                                    }
                                    if (!hits) continue;
                                    stk.push_back(nd.left);
                                    stk.push_back(nd.left + 1);
                                    continue;
                                }
                                if (nd.cluster >= 0) {
                                    // 1) Fast double ball-to-segment rejection for the entire
                                    // cluster
                                    const Eigen::Vector3d c_mid = 0.5 * (nd.lo + nd.hi);
                                    const double c_rad = 0.5 * (nd.hi - nd.lo).norm();
                                    const Eigen::Vector3d tdc = c_mid - tda;
                                    const double tMc = std::max(tMab, c_mid.cwiseAbs().maxCoeff());
                                    const double tcerr_c =
                                        (rel_pad_scale > 1e-12 ? 1e-8 : 24.0 * eps) *
                                            (tabn * (tdc.norm() + c_rad) +
                                             tMc * (tabn + tdc.norm() + c_rad)) +
                                        tabn * c_rad + (rel_pad_scale > 1e-12 ? 1e-12 : 1e-290);
                                    if (tdab.cross(tdc).cwiseAbs().maxCoeff() > tcerr_c) continue;
                                    const double tddot_c = tdab.dot(tdc);
                                    if (tddot_c <= -tcerr_c || tddot_c >= tabn * tabn + tcerr_c) {
                                        continue;
                                    }
                                    const PointBvh::Cluster& cl = tbvh.clusters[nd.cluster];
                                    const ExactPoint& pref = pos[cl.ref_v];
                                    double ma[3], mb[3];
                                    long ea_e[3], eb_e[3];
                                    bool ok_ab = true;
                                    for (int d = 0; d < 3; ++d) {
                                        if (!diff_exp_mant(pos[ea][d], pref[d], ma[d], ea_e[d]) ||
                                            !diff_exp_mant(pos[eb][d], pref[d], mb[d], eb_e[d])) {
                                            ok_ab = false;
                                            break;
                                        }
                                    }
                                    if (ok_ab) {
                                        // Axis separation: both endpoints strictly beyond +/-2 of
                                        // the cluster [-1, 1]^3 on the same side.
                                        bool sep = false;
                                        long max_sh = std::numeric_limits<long>::min();
                                        for (int d = 0; d < 3; ++d) {
                                            const long sha =
                                                ma[d] == 0.0 ? -1000 : (ea_e[d] - cl.exp);
                                            const long shb =
                                                mb[d] == 0.0 ? -1000 : (eb_e[d] - cl.exp);
                                            if (sha > 2 && shb > 2 &&
                                                (ma[d] > 0.0) == (mb[d] > 0.0)) {
                                                sep = true;
                                                break;
                                            }
                                            if (ma[d] != 0.0) max_sh = std::max(max_sh, sha);
                                            if (mb[d] != 0.0) max_sh = std::max(max_sh, shb);
                                        }
                                        if (sep) continue;
                                        if (max_sh <= 20) {
                                            Eigen::Vector3d rda, rdb;
                                            for (int d = 0; d < 3; ++d) {
                                                const long sha = ea_e[d] - cl.exp;
                                                const long shb = eb_e[d] - cl.exp;
                                                rda[d] = (ma[d] == 0.0 || sha < -800)
                                                             ? 0.0
                                                             : cert_fast_ldexp(ma[d], int(sha));
                                                rdb[d] = (mb[d] == 0.0 || shb < -800)
                                                             ? 0.0
                                                             : cert_fast_ldexp(mb[d], int(shb));
                                            }
                                            self(self, *cl.sub, cl.rel_d, &cl.orig, rda, rdb, 1e-9);
                                            continue;
                                        }
                                    }
                                    // 2) 106-bit bounded box rejection for external long edge
                                    // straddling a tight cluster (avoids O(cluster_size) GMP scan).
                                    if (cl.exp <= 900) {
                                        if (!dd_ab_ready) {
                                            dd_a = get_dd(ea);
                                            dd_ab = get_dd(eb) - dd_a;
                                            dd_ab2 = dd_ab[0] * dd_ab[0] + dd_ab[1] * dd_ab[1] +
                                                     dd_ab[2] * dd_ab[2];
                                            dd_ab_ready = true;
                                        }
                                        const double r_up = (cl.exp < -1000)
                                                                ? cert_fast_pow2(-1000)
                                                                : cert_fast_pow2(int(cl.exp));
                                        bounded::Point cl_box = get_dd(cl.ref_v) - dd_a;
                                        for (int d = 0; d < 3; ++d) {
                                            cl_box[d].e = bounded::up(cl_box[d].e + r_up);
                                        }
                                        if ((dd_ab[1] * cl_box[2] - dd_ab[2] * cl_box[1]).sign() !=
                                                0 ||
                                            (dd_ab[2] * cl_box[0] - dd_ab[0] * cl_box[2]).sign() !=
                                                0 ||
                                            (dd_ab[0] * cl_box[1] - dd_ab[1] * cl_box[0]).sign() !=
                                                0) {
                                            continue;
                                        }
                                        const bounded::Bounded cl_dot = dd_ab[0] * cl_box[0] +
                                                                        dd_ab[1] * cl_box[1] +
                                                                        dd_ab[2] * cl_box[2];
                                        if (cl_dot.sign() < 0 || (dd_ab2 - cl_dot).sign() < 0) {
                                            continue;
                                        }
                                    }
                                    // Rare external edge genuinely piercing within cluster radius:
                                    for (uint32_t k_pt = 0; k_pt < nd.count; ++k_pt) {
                                        const uint32_t loc = tbvh.pts[nd.left + k_pt];
                                        const uint32_t w = orig_map ? (*orig_map)[loc] : loc;
                                        if (w == ea || w == eb) continue;
                                        check_exact_cand(w);
                                    }
                                    continue;
                                }
                                for (uint32_t k_pt = 0; k_pt < nd.count; ++k_pt) {
                                    const uint32_t loc = tbvh.pts[nd.left + k_pt];
                                    const uint32_t w = orig_map ? (*orig_map)[loc] : loc;
                                    if (w == ea || w == eb) continue;
                                    const Eigen::Vector3d& tdw = tpd[loc];
                                    if (((tdw.array() < tlo_pad.array()) ||
                                         (tdw.array() > thi_pad.array()))
                                            .any()) {
                                        continue;
                                    }
                                    const Eigen::Vector3d tdaw = tdw - tda;
                                    const double tM = std::max(tMab, tdw.cwiseAbs().maxCoeff());
                                    const double tcerr =
                                        (rel_pad_scale > 1e-12 ? 1e-8 : 24.0 * eps) *
                                            (tabn * tdaw.norm() + tM * (tabn + tdaw.norm())) +
                                        (rel_pad_scale > 1e-12 ? 1e-12 : 1e-290);
                                    if (tdab.cross(tdaw).cwiseAbs().maxCoeff() > tcerr) continue;
                                    const double tddot = tdab.dot(tdaw);
                                    if (tddot <= -tcerr || tddot >= tabn * tabn + tcerr) continue;
                                    check_exact_cand(w);
                                }
                            }
                        };
                        walk_bvh(walk_bvh, bvh, pos_d, nullptr, da, db, 16.0 * eps);
                        if (on.size() > 1) {
                            std::sort(
                                on.begin(),
                                on.end(),
                                [&](const uint32_t x, const uint32_t y) {
                                    if (x == y) return false;
                                    const double dx = pos_d[x][dom], dy = pos_d[y][dom];
                                    const double stol =
                                        4.0 * eps * std::max(std::abs(dx), std::abs(dy)) + 1e-290;
                                    if (std::abs(dx - dy) > stol) {
                                        return s_dom > 0 ? (dx < dy) : (dy < dx);
                                    }
                                    return s_dom > 0
                                               ? (mpq_cmp(pos[x][dom].value, pos[y][dom].value) < 0)
                                               : (mpq_cmp(pos[y][dom].value, pos[x][dom].value) <
                                                  0);
                                });
                        }
                    }
                    const auto& on = cit->second;
                    if (fwd) {
                        for (const uint32_t w : on) {
                            if (out.back() != w) {
                                out.push_back(w);
                                ++st.inserted_on_edges;
                            }
                        }
                    } else {
                        for (auto rit = on.rbegin(); rit != on.rend(); ++rit) {
                            const uint32_t w = *rit;
                            if (out.back() != w) {
                                out.push_back(w);
                                ++st.inserted_on_edges;
                            }
                        }
                    }
                }
                v = std::move(out);
            };
            // after rounding: a polygon holding a rounded vertex against every vertex around, the
            // others against the rounded ones only (one may have landed on an edge of theirs)
            for (auto& m : made) {
                if (!only_rounded || holds_rounded(m.v)) {
                    fix(m.v, bvh_placed, cache_placed);
                } else if (!bvh_rounded.nodes.empty()) {
                    fix(m.v, bvh_rounded, cache_rounded);
                }
            }
            for (const uint32_t id : around) {
                if (only_rounded) {
                    auto& v = polys[id].v;
                    const size_t before = v.size();
                    std::vector<uint32_t> tmp_v = v;
                    if (holds_rounded(tmp_v)) {
                        fix(tmp_v, bvh_placed, cache_placed);
                    } else if (!bvh_rounded.nodes.empty()) {
                        fix(tmp_v, bvh_rounded, cache_rounded);
                    }
                    if (tmp_v.size() != before) {
                        if (polys[id].alive) ref_del_poly(v);
                        v = std::move(tmp_v);
                        if (polys[id].alive) ref_add_poly(v);
                        insert(id);
                    }
                    continue;
                }
                auto& v = polys[id].v;
                std::vector<uint32_t> w;
                for (const uint32_t x : v) {
                    const uint32_t r = R(x);
                    if (w.empty() || w.back() != r) w.push_back(r);
                }
                while (w.size() > 1 && w.front() == w.back()) w.pop_back();
                const bool renamed = w != v;
                const size_t before = w.size();
                if (!bvh_changed.nodes.empty()) {
                    fix(w, bvh_changed, cache_changed);
                }
                if (renamed || w.size() != before) {
                    if (polys[id].alive) ref_del_poly(v);
                    v = std::move(w);
                    if (polys[id].alive) ref_add_poly(v);
                    insert(id);
                }
            }
            return st.inserted_on_edges - inserted_before;
        };
        insert_on_edges(false);
        const auto split_poly_set = [&](const std::set<uint32_t>& which) {
            if (which.empty()) return;
            const auto holds = [&](const std::vector<uint32_t>& v) {
                for (const uint32_t x : v) {
                    if (which.count(x)) return true;
                }
                return false;
            };
            std::vector<NewPoly> split;
            split.reserve(made.size());
            for (auto& mp : made) {
                if (!holds(mp.v)) {
                    split.push_back(std::move(mp));
                    continue;
                }
                if (mp.v.size() == 3) {
                    if (!collinear(pos[mp.v[0]], pos[mp.v[1]], pos[mp.v[2]])) {
                        split.push_back(std::move(mp));
                    }
                    continue;
                }
                for (const auto& t : triangulate_convex(
                         mp.v,
                         pos,
                         &st.triangulate_degenerate,
                         &st.triangulate_fan_fallback)) {
                    split.push_back(
                        NewPoly{
                            {t[0], t[1], t[2]},
                            mp.sheet,
                            mp.region,
                            mp.affine_tag,
                            mp.lip_bound});
                }
            }
            made = std::move(split);
            for (const uint32_t id : around) {
                std::vector<uint32_t> v;
                v.reserve(polys[id].v.size());
                for (const uint32_t x : polys[id].v) v.push_back(R(x));
                if (!holds(v)) continue;
                if (v.size() == 3) {
                    if (collinear(pos[v[0]], pos[v[1]], pos[v[2]])) {
                        kill_poly(id);
                    } else if (v != polys[id].v) {
                        if (polys[id].alive) ref_del_poly(polys[id].v);
                        polys[id].v = std::move(v);
                        if (polys[id].alive) ref_add_poly(polys[id].v);
                        insert(id);
                    }
                    continue;
                }
                kill_poly(id);
                for (const auto& t : triangulate_convex(
                         v,
                         pos,
                         &st.triangulate_degenerate,
                         &st.triangulate_fan_fallback)) {
                    made.push_back(
                        NewPoly{
                            {t[0], t[1], t[2]},
                            polys[id].sheet,
                            polys[id].region,
                            polys[id].affine_tag,
                            polys[id].lip_bound});
                }
            }
            around.erase(
                std::remove_if(
                    around.begin(),
                    around.end(),
                    [&](const uint32_t id) { return !polys[id].alive; }),
                around.end());
        };

        // Bounded sizes: a vertex this operation placed whose exact coordinates have grown past
        // kLimbs limbs is rounded -- through a tet, in its barycentric coordinates there, in a
        // canonical order (by vertex, the largest taking one minus the others: the same in every
        // tet it is in, a zero kept zero, so it stays on the faces it is on). Outside the moving
        // tets there is no tet to round it in, and it keeps its exact coordinates: rounded in
        // space it would leave a slanted outer face. Every >3-gon holding a candidate vertex is
        // triangulated first on the exact unrounded points (where every polygon is planar and
        // convex), and each rounding is accepted only if it collides with no other vertex, keeps
        // every incident triangle's normal oriented with its exact unrounded normal, and leaves
        // every incident triangle off every triangle near it (but where they share corners);
        // else the next precision is tried, and failing all, the exact coordinates are kept.
        {
            constexpr size_t kLimbs = 20;
            const auto limbs = [](const ExactPoint& x) {
                size_t n = 0;
                for (const auto& c : x) {
                    n = std::max(n, mpz_size(mpq_numref(c.value)) + mpz_size(mpq_denref(c.value)));
                }
                return n;
            };
            std::set<uint32_t> cand_round;
            for (const auto& [cid, cd] : changed) {
                const uint32_t id = R(cid);
                if (limbs(pos[id]) > kLimbs) cand_round.insert(id);
            }
            if (!cand_round.empty()) {
                using Nz = std::vector<std::pair<Vid, Rat>>;
                const auto nonzero = [](const Tet& t, const QBary& b) {
                    Nz nz;
                    for (int c = 0; c < 4; ++c) {
                        if (b[c].get_sign() > 0) nz.emplace_back(t[c], b[c]);
                    }
                    std::sort(nz.begin(), nz.end(), [](const auto& a, const auto& c) {
                        return a.first < c.first;
                    });
                    return nz;
                };
                const auto nz_less = [](const Nz& a, const Nz& b) {
                    for (size_t i = 0; i < a.size() && i < b.size(); ++i) {
                        if (a[i].first != b[i].first) return a[i].first < b[i].first;
                        if (!(a[i].second == b[i].second)) return a[i].second < b[i].second;
                    }
                    return a.size() < b.size();
                };
                std::unordered_map<uint32_t, Nz> where_r;
                for (const auto& [wid, tb] : where) {
                    Nz nz = nonzero(tb.first, tb.second);
                    const auto [it, fresh] = where_r.emplace(rep.at(wid), nz);
                    if (!fresh && nz_less(nz, it->second)) it->second = std::move(nz);
                }
                for (const uint32_t id : cand_round) {
                    if (where_r.find(id) == where_r.end()) {
                        if (const auto loc =
                                geo.locate_q_strict(s2, T2, pos[id], [](size_t) { return true; })) {
                            where_r.emplace(id, nonzero(T2[loc->first], loc->second));
                        }
                    }
                }

                const auto make_rounded = [&](const uint32_t id, const size_t terms) {
                    const auto w = where_r.find(id);
                    if (w == where_r.end()) return pos[id]; // outside T2
                    Nz nz = w->second;
                    size_t m = 0;
                    for (size_t i = 1; i < nz.size(); ++i) {
                        if (nz[i].second > nz[m].second) m = i;
                    }
                    Rat rest(0.);
                    for (size_t i = 0; i < nz.size(); ++i) {
                        if (i == m) continue;
                        nz[i].second = round_terms(nz[i].second, terms);
                        if (nz[i].second.get_sign() < 0) nz[i].second = Rat(0.);
                        rest = rest + nz[i].second;
                    }
                    nz[m].second = Rat(1.) - rest;
                    if (nz.size() <= 4) {
                        std::array<Rat, 4> w4 = {{Rat(0.), Rat(0.), Rat(0.), Rat(0.)}};
                        std::array<const QPoint*, 4> p4 = {
                            {&geo.Xq[s2][nz[0].first],
                             &geo.Xq[s2][nz[0].first],
                             &geo.Xq[s2][nz[0].first],
                             &geo.Xq[s2][nz[0].first]}};
                        for (size_t i = 0; i < nz.size(); ++i) {
                            w4[i] = nz[i].second;
                            p4[i] = &geo.Xq[s2][nz[i].first];
                        }
                        return q_combine(w4, p4);
                    }
                    ExactPoint y = {{Rat(0.), Rat(0.), Rat(0.)}};
                    for (const auto& [v, c] : nz) {
                        for (int d = 0; d < 3; ++d) y[d] = y[d] + c * geo.Xq[s2][v][d];
                    }
                    return y;
                };

                std::unordered_map<uint32_t, ExactPoint> cached_y4;
                for (auto it = cand_round.begin(); it != cand_round.end();) {
                    const uint32_t id = *it;
                    ExactPoint y4 = make_rounded(id, 4);
                    if (limbs(y4) >= limbs(pos[id]) || QPointEq()(y4, pos[id])) {
                        it = cand_round.erase(it);
                    } else {
                        cached_y4.emplace(id, std::move(y4));
                        ++it;
                    }
                }

                if (!cand_round.empty()) {
                    split_poly_set(cand_round);

                    constexpr double eps_r = std::numeric_limits<double>::epsilon();
                    struct IncTri
                    {
                        std::array<uint32_t, 3> v;
                        mutable std::unique_ptr<TriAltExact> exact;
                        Eigen::Vector3d dn0;
                        double dn0_norm = 0;
                        double cerr0 = 0;
                    };
                    std::vector<IncTri> inc_tris;
                    std::unordered_map<uint32_t, std::vector<size_t>> inc_of;
                    std::unordered_map<uint32_t, std::vector<uint32_t>> around_of;
                    std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> occupied;
                    const auto refresh_inc_tri = [&](IncTri& T) {
                        T.exact.reset();
                        const Eigen::Vector3d& d0 = pos_d[T.v[0]];
                        const Eigen::Vector3d& d1 = pos_d[T.v[1]];
                        const Eigen::Vector3d& d2 = pos_d[T.v[2]];
                        const Eigen::Vector3d e01 = d1 - d0, e02 = d2 - d0;
                        T.dn0 = e01.cross(e02);
                        T.dn0_norm = T.dn0.norm();
                        const double e01n = e01.norm(), e20n = e02.norm();
                        const double M0 = std::max(
                            {d0.cwiseAbs().maxCoeff(),
                             d1.cwiseAbs().maxCoeff(),
                             d2.cwiseAbs().maxCoeff()});
                        T.cerr0 = 64.0 * eps_r * (e01n * e20n + M0 * (e01n + e20n)) + 1e-290;
                    };
                    const auto reg_tri = [&](const std::vector<uint32_t>& v,
                                             const uint32_t around_pid) {
                        for (const uint32_t x : v) {
                            occupied.emplace(pos[x], x);
                        }
                        if (v.size() != 3) return;
                        bool any = false;
                        for (const uint32_t x : v) {
                            if (cand_round.count(x)) any = true;
                        }
                        if (!any) return;
                        const size_t ti = inc_tris.size();
                        inc_tris.push_back(IncTri{{{v[0], v[1], v[2]}}, nullptr, {}, 0.0, 0.0});
                        refresh_inc_tri(inc_tris.back());
                        for (const uint32_t x : v) {
                            if (cand_round.count(x)) {
                                inc_of[x].push_back(ti);
                                if (around_pid != std::numeric_limits<uint32_t>::max()) {
                                    around_of[x].push_back(around_pid);
                                }
                            }
                        }
                    };
                    std::unordered_map<uint32_t, std::vector<uint32_t>> made_of;
                    std::vector<Eigen::Vector3d> made_lo(made.size()), made_hi(made.size());
                    const auto index_made = [&](const uint32_t mi) {
                        Eigen::Vector3d mlo =
                            Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
                        Eigen::Vector3d mhi = -mlo;
                        for (const uint32_t u : made[mi].v) {
                            mlo = mlo.cwiseMin(pos_d[u]);
                            mhi = mhi.cwiseMax(pos_d[u]);
                        }
                        made_lo[mi] = mlo;
                        made_hi[mi] = mhi;
                    };
                    for (uint32_t mi = 0; mi < uint32_t(made.size()); ++mi) {
                        reg_tri(made[mi].v, std::numeric_limits<uint32_t>::max());
                        index_made(mi);
                        for (const uint32_t u : made[mi].v) {
                            if (cand_round.count(u)) made_of[u].push_back(mi);
                        }
                    }
                    std::vector<uint32_t> made_stamp(made.size(), 0);
                    uint32_t cur_made_stamp = 0;
                    for (const uint32_t pid : around) {
                        if (polys[pid].alive) reg_tri(polys[pid].v, pid);
                    }
                    // A box tree over polygons (alive ones by id, this operation's new ones by
                    // index into made), for the candidates' searches for triangles near theirs.
                    struct CandBoxBvh
                    {
                        struct Item
                        {
                            Eigen::Vector3d lo, hi;
                            uint32_t id = 0; // index into polys (if !is_made) or made (if is_made)
                            bool is_made = false;
                        };
                        struct Node
                        {
                            Eigen::Vector3d lo, hi;
                            uint32_t left = 0, right = 0,
                                     count = 0; // count==0 => internal (left, right)
                        };
                        std::vector<Item> items;
                        std::vector<Node> nodes;
                        void build()
                        {
                            nodes.clear();
                            if (items.empty()) return;
                            nodes.reserve(items.size() * 2);
                            const auto rec = [&](auto& self,
                                                 const uint32_t beg,
                                                 const uint32_t end) -> uint32_t {
                                const uint32_t ni = uint32_t(nodes.size());
                                nodes.push_back(Node{});
                                Eigen::Vector3d nlo = items[beg].lo, nhi = items[beg].hi;
                                for (uint32_t i = beg + 1; i < end; ++i) {
                                    nlo = nlo.cwiseMin(items[i].lo);
                                    nhi = nhi.cwiseMax(items[i].hi);
                                }
                                nodes[ni].lo = nlo;
                                nodes[ni].hi = nhi;
                                const uint32_t cnt = end - beg;
                                if (cnt <= 8) {
                                    nodes[ni].left = beg;
                                    nodes[ni].right = 0;
                                    nodes[ni].count = cnt;
                                    return ni;
                                }
                                Eigen::Vector3d span = nhi - nlo;
                                int ax = 0;
                                if (span[1] > span[ax]) ax = 1;
                                if (span[2] > span[ax]) ax = 2;
                                const uint32_t mid = beg + cnt / 2;
                                std::nth_element(
                                    items.begin() + beg,
                                    items.begin() + mid,
                                    items.begin() + end,
                                    [ax](const Item& a, const Item& b) {
                                        return (a.lo[ax] + a.hi[ax]) < (b.lo[ax] + b.hi[ax]);
                                    });
                                const uint32_t lc = self(self, beg, mid);
                                const uint32_t rc = self(self, mid, end);
                                nodes[ni].left = lc;
                                nodes[ni].right = rc;
                                nodes[ni].count = 0;
                                return ni;
                            };
                            rec(rec, 0, uint32_t(items.size()));
                        }
                    };
                    const auto query_cand_bvh = [](const CandBoxBvh& bvh,
                                                   const Eigen::Vector3d& b_qlo,
                                                   const Eigen::Vector3d& b_qhi,
                                                   auto&& fn) {
                        if (bvh.nodes.empty()) return;
                        uint32_t stk[128];
                        int top = 0;
                        stk[top++] = 0;
                        while (top > 0) {
                            const CandBoxBvh::Node& nd = bvh.nodes[stk[--top]];
                            if ((nd.hi.array() < b_qlo.array()).any() ||
                                (nd.lo.array() > b_qhi.array()).any()) {
                                continue;
                            }
                            if (nd.count > 0) {
                                for (uint32_t i = nd.left; i < nd.left + nd.count; ++i) {
                                    const CandBoxBvh::Item& it = bvh.items[i];
                                    if ((it.hi.array() < b_qlo.array()).any() ||
                                        (it.lo.array() > b_qhi.array()).any()) {
                                        continue;
                                    }
                                    fn(it);
                                }
                            } else {
                                stk[top++] = nd.right;
                                stk[top++] = nd.left;
                            }
                        }
                    };
                    // Built once per operation, over the alive polygons (from the grid,
                    // large_polys and outside_polys) and this operation's new polygons whose
                    // boxes meet [all_qlo, all_qhi], the padded box of every incident triangle
                    // and every 4-term rounding. A search reaching outside it, or with a larger
                    // pad, scans instead; polygons moved since (op_dirty_*) are checked apart.
                    CandBoxBvh op_cand_bvh;
                    std::vector<uint32_t> op_dirty_polys;
                    std::vector<uint32_t> op_dirty_made;
                    double op_prefilter_pad = 0.0;
                    Eigen::Vector3d all_qlo = Eigen::Vector3d::Zero(),
                                    all_qhi = Eigen::Vector3d::Zero();
                    if (!inc_tris.empty()) {
                        Eigen::Vector3d all_ilo =
                            Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
                        Eigen::Vector3d all_ihi = -all_ilo;
                        for (const IncTri& T : inc_tris) {
                            for (const uint32_t v : T.v) {
                                all_ilo = all_ilo.cwiseMin(pos_d[v]);
                                all_ihi = all_ihi.cwiseMax(pos_d[v]);
                            }
                        }
                        for (const auto& [cid, y4] : cached_y4) {
                            const Eigen::Vector3d dy4 = to_d(y4);
                            all_ilo = all_ilo.cwiseMin(dy4);
                            all_ihi = all_ihi.cwiseMax(dy4);
                        }
                        op_prefilter_pad =
                            2e-6 *
                            std::max(all_ilo.cwiseAbs().maxCoeff(), all_ihi.cwiseAbs().maxCoeff());
                        const Eigen::Vector3d all_pad =
                            grid_pad(all_ilo).cwiseMax(grid_pad(all_ihi)) +
                            Eigen::Vector3d::Constant(op_prefilter_pad);
                        all_qlo = all_ilo - all_pad;
                        all_qhi = all_ihi + all_pad;
                        next_stamp();
                        const auto add_poly_if_hit = [&](const uint32_t pid) {
                            if (!polys[pid].alive || seen_stamp[pid] == cur_stamp) return;
                            if (!boxes_meet({polys[pid].lo, polys[pid].hi}, {all_qlo, all_qhi})) {
                                return;
                            }
                            seen_stamp[pid] = cur_stamp;
                            op_cand_bvh.items.push_back(
                                CandBoxBvh::Item{polys[pid].lo, polys[pid].hi, pid, false});
                        };
                        const auto add_poly_list_to_bvh = [&](std::vector<uint32_t>& src,
                                                              std::vector<char>& in_src) {
                            if (src.empty()) return;
                            compact_list(src, in_src);
                            for (const uint32_t pid : src) add_poly_if_hit(pid);
                        };
                        add_poly_list_to_bvh(large_polys, in_large_polys);
                        add_poly_list_to_bvh(outside_polys, in_outside_polys);
                        auto oa = key(all_qlo), ob = key(all_qhi);
                        for (int d = 0; d < 3; ++d) {
                            oa[d] = std::max(oa[d], k_lo[d]);
                            ob[d] = std::min(ob[d], k_hi[d]);
                        }
                        if (oa[0] <= ob[0] && oa[1] <= ob[1] && oa[2] <= ob[2]) {
                            const int64_t dx = ob[0] - oa[0] + 1;
                            const int64_t dy_c = ob[1] - oa[1] + 1;
                            const int64_t dz = ob[2] - oa[2] + 1;
                            if (dx <= 256 && dy_c <= 256 && dz <= 256 &&
                                dx * dy_c * dz <= int64_t(grid.size())) {
                                for (int64_t gx = oa[0]; gx <= ob[0]; ++gx) {
                                    for (int64_t gy = oa[1]; gy <= ob[1]; ++gy) {
                                        for (int64_t gz = oa[2]; gz <= ob[2]; ++gz) {
                                            const auto git = grid.find({{gx, gy, gz}});
                                            if (git == grid.end()) continue;
                                            for (const uint32_t pid : git->second) {
                                                add_poly_if_hit(pid);
                                            }
                                        }
                                    }
                                }
                            } else {
                                for (const auto& kv : grid) {
                                    const auto& ck = kv.first;
                                    if (ck[0] < oa[0] || ck[0] > ob[0] || ck[1] < oa[1] ||
                                        ck[1] > ob[1] || ck[2] < oa[2] || ck[2] > ob[2]) {
                                        continue;
                                    }
                                    for (const uint32_t pid : kv.second) add_poly_if_hit(pid);
                                }
                            }
                        }
                        for (uint32_t mi = 0; mi < uint32_t(made.size()); ++mi) {
                            if (made[mi].v.size() < 3) continue;
                            if (!boxes_meet({made_lo[mi], made_hi[mi]}, {all_qlo, all_qhi})) {
                                continue;
                            }
                            op_cand_bvh.items.push_back(
                                CandBoxBvh::Item{made_lo[mi], made_hi[mi], mi, true});
                        }
                        op_cand_bvh.build();
                    }
                    const auto collides_grid = [&](const ExactPoint& y, const Eigen::Vector3d&) {
                        return alive_pos_count.find(y) != alive_pos_count.end();
                    };

                    struct NearTri
                    {
                        std::array<uint32_t, 3> v;
                    };
                    std::vector<uint32_t> near_pids;
                    std::vector<NearTri> near_tris;
                    std::array<uint32_t, 6> loc_vid{};
                    std::array<CertDP, 6> loc_d{};
                    std::array<const fixed::Point*, 6> loc_fx{};
                    // The positions as integers, on a grid kGridBits bits finer than the largest
                    // coordinate of the candidates' triangles: the candidates' neighbours are far
                    // closer to each other than doubles, or double-doubles, tell apart.
                    constexpr long kGridBits = 384;
                    double grid_max = 0.0;
                    for (const IncTri& T : inc_tris) {
                        for (const uint32_t v : T.v) {
                            grid_max = std::max(grid_max, pos_d[v].cwiseAbs().maxCoeff());
                        }
                    }
                    const long grid_k = kGridBits - (grid_max > 0.0 && std::isfinite(grid_max)
                                                         ? long(std::ilogb(grid_max))
                                                         : 0);
                    std::unordered_map<uint32_t, fixed::Point> pos_fx;
                    fixed::Point y_fx;
                    double max_round_shift = 0.0;

                    DrExact dr_exact;
                    st.capping_candidates += cand_round.size();
                    for (const uint32_t id : cand_round) {
                        const size_t cur_limbs = limbs(pos[id]);
                        bool near_ready = false;
                        double near_pad_built = 0.0;
                        for (const size_t terms : {size_t(4), size_t(8), size_t(12)}) {
                            ExactPoint y = (terms == 4) ? std::move(cached_y4.at(id))
                                                        : make_rounded(id, terms);
                            if (terms != 4 && (limbs(y) >= cur_limbs || QPointEq()(y, pos[id])))
                                break;
                            const Eigen::Vector3d dy = to_d(y);
                            if (occupied.count(y) || collides_grid(y, dy)) continue;
                            const double rem_d = mpz_diff_upper(y[0], pos[id][0]) +
                                                 mpz_diff_upper(y[1], pos[id][1]) +
                                                 mpz_diff_upper(y[2], pos[id][2]);
                            bool dr_ready = false;
                            const auto ensure_dr = [&]() {
                                if (dr_ready) return;
                                dr_exact.init_diff(y, pos[id]);
                                dr_ready = true;
                            };
                            bool ok = true;
                            const auto inc_it = inc_of.find(id);
                            if (inc_it != inc_of.end()) {
                                for (const size_t ti : inc_it->second) {
                                    const IncTri& T = inc_tris[ti];
                                    const ExactPoint& A = (T.v[0] == id) ? y : pos[T.v[0]];
                                    const ExactPoint& B = (T.v[1] == id) ? y : pos[T.v[1]];
                                    const ExactPoint& C = (T.v[2] == id) ? y : pos[T.v[2]];
                                    if (T.dn0_norm > T.cerr0 + 1e-100 && rem_d > 0.0 &&
                                        std::isfinite(rem_d)) {
                                        const Eigen::Vector3d& da =
                                            (T.v[0] == id) ? dy : pos_d[T.v[0]];
                                        const Eigen::Vector3d& db =
                                            (T.v[1] == id) ? dy : pos_d[T.v[1]];
                                        const Eigen::Vector3d& dc =
                                            (T.v[2] == id) ? dy : pos_d[T.v[2]];
                                        const Eigen::Vector3d e1 = db - da, e2 = dc - da;
                                        const Eigen::Vector3d dcr = e1.cross(e2);
                                        const double e1n = e1.norm(), e2n = e2.norm();
                                        const double M = std::max(
                                            {da.cwiseAbs().maxCoeff(),
                                             db.cwiseAbs().maxCoeff(),
                                             dc.cwiseAbs().maxCoeff()});
                                        const double cerr =
                                            64 * eps_r * (e1n * e2n + M * (e1n + e2n)) + 1e-290;
                                        const double move_bound =
                                            16.0 * rem_d * (e1n + e2n + 1e-300);
                                        int dom_d = 0;
                                        if (std::abs(T.dn0[1]) > std::abs(T.dn0[dom_d])) dom_d = 1;
                                        if (std::abs(T.dn0[2]) > std::abs(T.dn0[dom_d])) dom_d = 2;
                                        if (std::abs(T.dn0[dom_d]) - T.cerr0 > move_bound &&
                                            std::abs(dcr[dom_d]) > cerr &&
                                            dcr[dom_d] * T.dn0[dom_d] > 0.0) {
                                            continue;
                                        }
                                    }
                                    // 106-bit bounded DD filter: any component lo_d > mb implies
                                    // |n0[dom_q]| >= |n0[d]| >= lo_d > 16*rem*(e1+e2), which
                                    // certifies non-degeneracy, preserved orientation, and both
                                    // 2D and 3D altitude bounds without needing dom_dd == dom_q.
                                    if (rem_d > 0.0 && std::isfinite(rem_d)) {
                                        const bounded::Point p0 = bounded::of(pos[T.v[0]]);
                                        const bounded::Point p1 = bounded::of(pos[T.v[1]]);
                                        const bounded::Point p2 = bounded::of(pos[T.v[2]]);
                                        const bounded::Point e1 = p1 - p0, e2 = p2 - p0;
                                        const std::array<bounded::Bounded, 3> dn = {
                                            {e1[1] * e2[2] - e1[2] * e2[1],
                                             e1[2] * e2[0] - e1[0] * e2[2],
                                             e1[0] * e2[1] - e1[1] * e2[0]}};
                                        double lo_max = 0.0;
                                        for (int d = 0; d < 3; ++d) {
                                            const double lo_d =
                                                (std::abs(dn[d].v.hi) - std::abs(dn[d].v.lo)) -
                                                dn[d].rad();
                                            if (lo_d > lo_max) lo_max = lo_d;
                                        }
                                        if (lo_max > 0.0) {
                                            const double e1_up =
                                                2.0 * (e1[0].mag() + e1[1].mag() + e1[2].mag() +
                                                       e1[0].rad() + e1[1].rad() + e1[2].rad());
                                            const double e2_up =
                                                2.0 * (e2[0].mag() + e2[1].mag() + e2[2].mag() +
                                                       e2[0].rad() + e2[1].rad() + e2[2].rad());
                                            const double mb =
                                                16.0 * rem_d * (e1_up + e2_up) + 1e-300;
                                            if (lo_max > mb) continue;
                                        }
                                    }
                                    ensure_dr();
                                    if (!T.exact) {
                                        T.exact = std::make_unique<TriAltExact>();
                                        T.exact->init(pos[T.v[0]], pos[T.v[1]], pos[T.v[2]]);
                                    }
                                    const TriAltExact& ex = *T.exact;
                                    if (ex.sgn_dom == 0) {
                                        ok = false;
                                        break;
                                    }
                                    const int u1 = (ex.dom + 1) % 3, u2 = (ex.dom + 2) % 3;
                                    if (exact_orient2d_sign(A, B, C, u1, u2) != ex.sgn_dom) {
                                        ok = false;
                                        break;
                                    }
                                    if (ex.exceeds_2d(
                                            dr_exact.DR2_2d[ex.dom],
                                            dr_exact.D_dr_sq,
                                            dr_exact.b_D_dr_sq) ||
                                        ex.exceeds_3d(
                                            dr_exact.DR2_3d,
                                            dr_exact.D_dr_sq,
                                            dr_exact.b_D_dr_sq)) {
                                        ok = false;
                                        break;
                                    }
                                }
                            }
                            if (!ok) continue;
                            // No new intersection: with id at y, no incident triangle of id may
                            // meet another triangle (incident or not) near it, but where they
                            // share corners.
                            if (inc_it != inc_of.end() && !inc_it->second.empty()) {
                                const double rem_safe = std::isfinite(rem_d) ? rem_d : 0.0;
                                Eigen::Vector3d ilo = pos_d[id].cwiseMin(dy);
                                Eigen::Vector3d ihi = pos_d[id].cwiseMax(dy);
                                std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> inc_boxes;
                                inc_boxes.reserve(inc_it->second.size());
                                for (const size_t ti : inc_it->second) {
                                    Eigen::Vector3d tlo = Eigen::Vector3d::Constant(
                                        std::numeric_limits<double>::infinity());
                                    Eigen::Vector3d thi = -tlo;
                                    for (const uint32_t v : inc_tris[ti].v) {
                                        const Eigen::Vector3d& pv = pos_d[v];
                                        tlo = tlo.cwiseMin(pv);
                                        thi = thi.cwiseMax(pv);
                                        if (v == id) {
                                            tlo = tlo.cwiseMin(dy);
                                            thi = thi.cwiseMax(dy);
                                        }
                                    }
                                    ilo = ilo.cwiseMin(tlo);
                                    ihi = ihi.cwiseMax(thi);
                                    inc_boxes.emplace_back(tlo, thi);
                                }
                                // Relative to the coordinates, as grid_pad is: an absolute pad
                                // would make every triangle of a tiny model near every other.
                                const double M_inc =
                                    std::max(ilo.cwiseAbs().maxCoeff(), ihi.cwiseAbs().maxCoeff());
                                const double need_pad =
                                    rem_safe + max_round_shift + 16.0 * kCertU * M_inc;
                                if (!near_ready || need_pad > near_pad_built) {
                                    near_ready = true;
                                    near_pad_built = need_pad;
                                    const Eigen::Vector3d ip =
                                        grid_pad(ilo).cwiseMax(grid_pad(ihi)) +
                                        Eigen::Vector3d::Constant(near_pad_built);
                                    const Eigen::Vector3d qlo = ilo - ip;
                                    const Eigen::Vector3d qhi = ihi + ip;
                                    const auto box_hits_any_inc =
                                        [&](const Eigen::Vector3d& b_lo,
                                            const Eigen::Vector3d& b_hi) -> bool {
                                        if (!boxes_meet({b_lo, b_hi}, {qlo, qhi})) return false;
                                        for (const auto& tb : inc_boxes) {
                                            if (boxes_meet(
                                                    {b_lo, b_hi},
                                                    {tb.first - ip, tb.second + ip})) {
                                                return true;
                                            }
                                        }
                                        return false;
                                    };
                                    near_pids.clear();
                                    near_tris.clear();
                                    next_stamp();
                                    const auto push_poly_tris = [&](const std::vector<uint32_t>& pv,
                                                                    const bool remap) {
                                        if (pv.size() < 3) return;
                                        Eigen::Vector3d plo = Eigen::Vector3d::Constant(
                                            std::numeric_limits<double>::infinity());
                                        Eigen::Vector3d phi = -plo;
                                        for (const uint32_t u_raw : pv) {
                                            const uint32_t u = remap ? R(u_raw) : u_raw;
                                            const Eigen::Vector3d& pu = pos_d[u];
                                            plo = plo.cwiseMin(pu);
                                            phi = phi.cwiseMax(pu);
                                            if (u == id) {
                                                plo = plo.cwiseMin(dy);
                                                phi = phi.cwiseMax(dy);
                                            }
                                        }
                                        if (!box_hits_any_inc(plo, phi)) return;
                                        const uint32_t v0 = remap ? R(pv[0]) : pv[0];
                                        for (size_t ki = 1; ki + 1 < pv.size(); ++ki) {
                                            const uint32_t v1 = remap ? R(pv[ki]) : pv[ki];
                                            const uint32_t v2 = remap ? R(pv[ki + 1]) : pv[ki + 1];
                                            if (v0 == v1 || v1 == v2 || v2 == v0) continue;
                                            near_tris.push_back(NearTri{{{v0, v1, v2}}});
                                        }
                                    };
                                    ++cur_made_stamp;
                                    const bool inside_op_bvh =
                                        (near_pad_built <= op_prefilter_pad) &&
                                        (qlo.array() >= all_qlo.array()).all() &&
                                        (qhi.array() <= all_qhi.array()).all();
                                    if (inside_op_bvh) {
                                        for (const auto& tb : inc_boxes) {
                                            const Eigen::Vector3d tqlo = tb.first - ip;
                                            const Eigen::Vector3d tqhi = tb.second + ip;
                                            query_cand_bvh(
                                                op_cand_bvh,
                                                tqlo,
                                                tqhi,
                                                [&](const CandBoxBvh::Item& it) {
                                                    if (it.is_made) {
                                                        if (made_stamp[it.id] == cur_made_stamp) {
                                                            return;
                                                        }
                                                        made_stamp[it.id] = cur_made_stamp;
                                                        push_poly_tris(made[it.id].v, false);
                                                    } else {
                                                        if (!polys[it.id].alive ||
                                                            seen_stamp[it.id] == cur_stamp) {
                                                            return;
                                                        }
                                                        seen_stamp[it.id] = cur_stamp;
                                                        near_pids.push_back(it.id);
                                                    }
                                                });
                                        }
                                        for (const uint32_t mi : op_dirty_made) {
                                            if (made_stamp[mi] == cur_made_stamp) continue;
                                            if (!box_hits_any_inc(made_lo[mi], made_hi[mi])) {
                                                continue;
                                            }
                                            made_stamp[mi] = cur_made_stamp;
                                            push_poly_tris(made[mi].v, false);
                                        }
                                        for (const uint32_t pid : op_dirty_polys) {
                                            if (!polys[pid].alive || seen_stamp[pid] == cur_stamp) {
                                                continue;
                                            }
                                            if (!box_hits_any_inc(polys[pid].lo, polys[pid].hi)) {
                                                continue;
                                            }
                                            seen_stamp[pid] = cur_stamp;
                                            near_pids.push_back(pid);
                                        }
                                    } else {
                                        for (uint32_t mi = 0; mi < uint32_t(made.size()); ++mi) {
                                            if (made[mi].v.size() < 3 ||
                                                made_stamp[mi] == cur_made_stamp) {
                                                continue;
                                            }
                                            if (!box_hits_any_inc(made_lo[mi], made_hi[mi])) {
                                                continue;
                                            }
                                            made_stamp[mi] = cur_made_stamp;
                                            push_poly_tris(made[mi].v, false);
                                        }
                                        auto ga = key(qlo), gb = key(qhi);
                                        for (int d = 0; d < 3; ++d) {
                                            ga[d] = std::max(ga[d], k_lo[d]);
                                            gb[d] = std::min(gb[d], k_hi[d]);
                                        }
                                        if (ga[0] <= gb[0] && ga[1] <= gb[1] && ga[2] <= gb[2]) {
                                            for (const auto& kv : grid) {
                                                const auto& ck = kv.first;
                                                if (ck[0] < ga[0] || ck[0] > gb[0] ||
                                                    ck[1] < ga[1] || ck[1] > gb[1] ||
                                                    ck[2] < ga[2] || ck[2] > gb[2]) {
                                                    continue;
                                                }
                                                for (const uint32_t pid : kv.second) {
                                                    if (!polys[pid].alive ||
                                                        seen_stamp[pid] == cur_stamp) {
                                                        continue;
                                                    }
                                                    if (!box_hits_any_inc(
                                                            polys[pid].lo,
                                                            polys[pid].hi)) {
                                                        continue;
                                                    }
                                                    seen_stamp[pid] = cur_stamp;
                                                    near_pids.push_back(pid);
                                                }
                                            }
                                        }
                                        const auto scan_near_list =
                                            [&](const std::vector<uint32_t>& list) {
                                                for (const uint32_t pid : list) {
                                                    if (!polys[pid].alive ||
                                                        seen_stamp[pid] == cur_stamp) {
                                                        continue;
                                                    }
                                                    const Poly& P = polys[pid];
                                                    if (!box_hits_any_inc(P.lo, P.hi)) continue;
                                                    seen_stamp[pid] = cur_stamp;
                                                    near_pids.push_back(pid);
                                                }
                                            };
                                        scan_near_list(large_polys);
                                        scan_near_list(outside_polys);
                                    }
                                    for (const uint32_t pid : near_pids) {
                                        push_poly_tris(polys[pid].v, true);
                                    }
                                }
                                // The corners on the grid, and relative to y in doubles, from
                                // the grid: where a candidate's neighbours agree with it in
                                // doubles, its tiny triangles still keep their shape there.
                                struct Rel
                                {
                                    const fixed::Point* fx = nullptr;
                                    CertDP d{};
                                };
                                fixed::set(y_fx, y, grid_k);
                                std::unordered_map<uint32_t, Rel> rel_cache;
                                const auto get_rel = [&](const uint32_t v) -> const Rel& {
                                    const auto [it, fresh] = rel_cache.emplace(v, Rel{});
                                    if (fresh) {
                                        if (v == id) {
                                            it->second.fx = &y_fx;
                                        } else {
                                            const auto [pit, unset] = pos_fx.try_emplace(v);
                                            if (unset) fixed::set(pit->second, pos[v], grid_k);
                                            it->second.fx = &pit->second;
                                            it->second.d =
                                                fixed::difference(pit->second, y_fx, grid_k);
                                        }
                                    }
                                    return it->second;
                                };
                                // Whether, with id at y, triangles s_tri and t_tri may meet
                                // other than where they share corners: filtered in doubles
                                // relative to y (scaled to unit size) and in integers, then
                                // decided exactly.
                                const auto run_cert_pair =
                                    [&](const std::array<uint32_t, 3>& s_tri,
                                        const std::array<uint32_t, 3>& t_tri) -> bool {
                                    uint32_t n_loc = 0;
                                    const auto map_v = [&](const uint32_t v) -> uint32_t {
                                        for (uint32_t j = 0; j < n_loc; ++j) {
                                            if (loc_vid[j] == v) return j;
                                        }
                                        loc_vid[n_loc] = v;
                                        return n_loc++;
                                    };
                                    const std::array<uint32_t, 3> ls = {
                                        {map_v(s_tri[0]), map_v(s_tri[1]), map_v(s_tri[2])}};
                                    const std::array<uint32_t, 3> lt = {
                                        {map_v(t_tri[0]), map_v(t_tri[1]), map_v(t_tri[2])}};
                                    // Relative to y (the predicates are translation and scale
                                    // invariant), scaled by a power of two to unit size.
                                    double m = 0.0;
                                    for (uint32_t j = 0; j < n_loc; ++j) {
                                        const Rel& r = get_rel(loc_vid[j]);
                                        loc_fx[j] = r.fx;
                                        loc_d[j] = r.d;
                                        for (int d = 0; d < 3; ++d) {
                                            m = std::max(m, std::abs(r.d[d]));
                                        }
                                    }
                                    double err_rel = std::numeric_limits<double>::infinity();
                                    if (std::isfinite(m)) {
                                        const int sc = (m > 0.0) ? -std::ilogb(m) : 0;
                                        for (uint32_t j = 0; j < n_loc; ++j) {
                                            for (int d = 0; d < 3; ++d) {
                                                loc_d[j][d] = std::ldexp(loc_d[j][d], sc);
                                            }
                                        }
                                        err_rel = fixed::scaled_difference_error(sc, grid_k);
                                    } else {
                                        for (uint32_t j = 0; j < n_loc; ++j) {
                                            loc_d[j] = {{0.0, 0.0, 0.0}};
                                        }
                                    }
                                    const auto d_rel = [&](const uint32_t li) -> const CertDP& {
                                        return loc_d[li];
                                    };
                                    const auto x_abs = [&](const uint32_t li) -> const QPoint& {
                                        return loc_vid[li] == id ? y : pos[loc_vid[li]];
                                    };
                                    return cert_triangles_meet(
                                        ls,
                                        lt,
                                        x_abs,
                                        d_rel,
                                        err_rel,
                                        nullptr,
                                        nullptr,
                                        nullptr,
                                        nullptr,
                                        &loc_fx);
                                };
                                // Pairs of triangles both at id are met twice, (T, U) and
                                // (U, T): those found apart, by sorted corners.
                                std::vector<std::array<uint32_t, 6>> fan_apart;
                                const auto fan_key = [](std::array<uint32_t, 3> a,
                                                        std::array<uint32_t, 3> b) {
                                    std::sort(a.begin(), a.end());
                                    std::sort(b.begin(), b.end());
                                    if (b < a) std::swap(a, b);
                                    return std::array<uint32_t, 6>{
                                        {a[0], a[1], a[2], b[0], b[1], b[2]}};
                                };
                                for (const NearTri& U : near_tris) {
                                    const bool u_at_id =
                                        U.v[0] == id || U.v[1] == id || U.v[2] == id;
                                    Eigen::Vector3d ulo = (U.v[0] == id) ? dy : pos_d[U.v[0]];
                                    Eigen::Vector3d uhi = ulo;
                                    for (int ki = 1; ki < 3; ++ki) {
                                        const Eigen::Vector3d& pu =
                                            (U.v[ki] == id) ? dy : pos_d[U.v[ki]];
                                        ulo = ulo.cwiseMin(pu);
                                        uhi = uhi.cwiseMax(pu);
                                    }
                                    const double u_max = std::max(
                                        ulo.cwiseAbs().maxCoeff(),
                                        uhi.cwiseAbs().maxCoeff());
                                    for (const size_t ti : inc_it->second) {
                                        const IncTri& T = inc_tris[ti];
                                        if ((T.v[0] == U.v[0] || T.v[0] == U.v[1] ||
                                             T.v[0] == U.v[2]) &&
                                            (T.v[1] == U.v[0] || T.v[1] == U.v[1] ||
                                             T.v[1] == U.v[2]) &&
                                            (T.v[2] == U.v[0] || T.v[2] == U.v[1] ||
                                             T.v[2] == U.v[2])) {
                                            continue;
                                        }
                                        Eigen::Vector3d tlo = (T.v[0] == id) ? dy : pos_d[T.v[0]];
                                        Eigen::Vector3d thi = tlo;
                                        for (int ki = 1; ki < 3; ++ki) {
                                            const Eigen::Vector3d& pt =
                                                (T.v[ki] == id) ? dy : pos_d[T.v[ki]];
                                            tlo = tlo.cwiseMin(pt);
                                            thi = thi.cwiseMax(pt);
                                        }
                                        const double M_tu = std::max(
                                            {u_max,
                                             tlo.cwiseAbs().maxCoeff(),
                                             thi.cwiseAbs().maxCoeff()});
                                        const double pad_tu =
                                            rem_safe + 8.0 * kCertU * M_tu + 1e-280;
                                        const Eigen::Vector3d pv_tu =
                                            Eigen::Vector3d::Constant(pad_tu);
                                        if (!boxes_meet({tlo - pv_tu, thi + pv_tu}, {ulo, uhi})) {
                                            continue;
                                        }
                                        // The rounding y is accepted only if no incident
                                        // triangle T(y) meets a nearby triangle U other than
                                        // where they share corners.
                                        std::array<uint32_t, 6> fan_pair{};
                                        if (u_at_id) {
                                            fan_pair = fan_key(T.v, U.v);
                                            if (std::find(
                                                    fan_apart.begin(),
                                                    fan_apart.end(),
                                                    fan_pair) != fan_apart.end()) {
                                                continue;
                                            }
                                        }
                                        ++st.capping_pairs;
                                        if (run_cert_pair(T.v, U.v)) {
                                            ok = false;
                                            break;
                                        }
                                        if (u_at_id) fan_apart.push_back(fan_pair);
                                    }
                                    if (!ok) break;
                                }
                                // A finer rounding (more terms) may keep apart what this one
                                // brought together: try it.
                                if (!ok) ++st.capping_refused_meeting;
                            }
                            if (!ok) continue;
                            const bool pos_d_changed = (dy != pos_d[id]);
                            occupied.erase(pos[id]);
                            set_pos(id, y, dy);
                            occupied.emplace(pos[id], id);
                            pos_fx.erase(id);
                            if (std::isfinite(rem_d)) {
                                max_round_shift = std::max(max_round_shift, rem_d);
                            }
                            if (inc_it != inc_of.end()) {
                                for (const size_t ti : inc_it->second) {
                                    refresh_inc_tri(inc_tris[ti]);
                                }
                            }
                            if (pos_d_changed) {
                                if (const auto mit = made_of.find(id); mit != made_of.end()) {
                                    for (const uint32_t mi : mit->second) {
                                        index_made(mi);
                                        op_dirty_made.push_back(mi);
                                    }
                                }
                                if (const auto ait = around_of.find(id); ait != around_of.end()) {
                                    for (const uint32_t pid : ait->second) {
                                        if (polys[pid].alive) {
                                            insert(pid);
                                            op_dirty_polys.push_back(pid);
                                        }
                                    }
                                }
                            }
                            rounded.insert(id);
                            changed.emplace_back(id, dy);
                            ++st.capping_rounded;
                            break;
                        }
                    }
                }
            }
        }

        if (!rounded.empty()) {
            for (auto& mp : made) {
                for (const uint32_t x : mp.v) {
                    if (rounded.count(x)) {
                        mp.affine_tag = next_affine_tag++;
                        break;
                    }
                }
            }
            for (const uint32_t id : around) {
                if (!polys[id].alive) continue;
                for (const uint32_t x : polys[id].v) {
                    if (rounded.count(R(x))) {
                        polys[id].affine_tag = next_affine_tag++;
                        break;
                    }
                }
            }
        }
        // after rounding: put any rounded vertex that landed strictly inside another edge into it,
        // and cut any polygon that gained a corner past three
        for (int pass = 0; pass < 4; ++pass) {
            if (rounded.empty() || insert_on_edges(true) == 0) break;
            split_poly_set(rounded);
        }

        // Exact local Hertel-Mehlhorn convex coplanar merging: fuse adjacent coplanar polygons of
        // the same sheet and region whose union is convex (and drop collinear degree-2 vertices
        // held by no other polygon), preventing polygon fragmentation across rem cuts and reverse
        // un-bending while preserving exact geometry and topology.
        if (!made.empty()) {
            auto edge_key = [](const uint32_t a, const uint32_t b) {
                return std::make_pair(std::min(a, b), std::max(a, b));
            };
            std::set<std::pair<uint32_t, uint32_t>> made_edges;
            for (const auto& m : made) {
                for (size_t i = 0; i < m.v.size(); ++i) {
                    made_edges.insert(edge_key(m.v[i], m.v[(i + 1) % m.v.size()]));
                }
            }
            std::vector<NewPoly> pool = std::move(made);
            made.clear();
            for (const uint32_t id : around) {
                if (!polys[id].alive || polys[id].v.size() < 3) continue;
                bool shares = false;
                const auto& pv = polys[id].v;
                for (size_t i = 0; i < pv.size() && !shares; ++i) {
                    if (made_edges.count(edge_key(pv[i], pv[(i + 1) % pv.size()]))) shares = true;
                }
                if (shares) {
                    kill_poly(id);
                    pool.push_back(
                        NewPoly{
                            polys[id].v,
                            polys[id].sheet,
                            polys[id].region,
                            polys[id].affine_tag,
                            polys[id].lip_bound});
                }
            }
            const auto external_holds_edge = [&](const uint32_t u, const uint32_t w) {
                return alive_edge_ref.find(pack_edge(u, w)) != alive_edge_ref.end();
            };
            std::unordered_map<uint32_t, int> pool_v_count;
            for (const auto& mp : pool) {
                if (mp.v.size() < 3) continue;
                for (const uint32_t x : mp.v) ++pool_v_count[x];
            }
            const auto external_holds_vert = [&](const uint32_t u) {
                if (pool_v_count[u] > 1) return true;
                return u < alive_vert_ref.size() && alive_vert_ref[u] > 0;
            };
            constexpr double eps_m = std::numeric_limits<double>::epsilon();
            std::vector<uint32_t> pver(pool.size(), 0);
            std::set<std::tuple<size_t, uint32_t, size_t, uint32_t>> tried_merge;
            bool merged_any = true;
            while (merged_any) {
                merged_any = false;
                std::vector<char> busy(pool.size(), 0);
                std::map<
                    std::pair<uint32_t, uint32_t>,
                    std::vector<std::tuple<size_t, size_t, bool>>>
                    edge_inc;
                for (size_t pi = 0; pi < pool.size(); ++pi) {
                    const auto& pv = pool[pi].v;
                    if (pv.size() < 3) continue;
                    for (size_t i = 0; i < pv.size(); ++i) {
                        const uint32_t a = pv[i], b = pv[(i + 1) % pv.size()];
                        edge_inc[edge_key(a, b)].emplace_back(pi, i, a < b);
                    }
                }
                for (const auto& [ek, inc] : edge_inc) {
                    if (inc.size() != 2) continue;
                    auto [p, ip, dir_p] = inc[0];
                    auto [q, iq, dir_q] = inc[1];
                    if (p == q || dir_p == dir_q || busy[p] || busy[q]) continue;
                    if (p > q) {
                        std::swap(p, q);
                        std::swap(ip, iq);
                        std::swap(dir_p, dir_q);
                    }
                    if (pool[p].sheet != pool[q].sheet || pool[p].region != pool[q].region ||
                        (forward && pool[p].affine_tag != pool[q].affine_tag)) {
                        continue;
                    }
                    const auto& vp = pool[p].v;
                    const auto& vq = pool[q].v;
                    if (vp.size() < 3 || vq.size() < 3) continue;
                    if (vp.size() + vq.size() - 2 > 24) continue;
                    if (!tried_merge.emplace(p, pver[p], q, pver[q]).second) continue;
                    const uint32_t a = vp[ip], b = vp[(ip + 1) % vp.size()];
                    if (!(vq[iq] == b && vq[(iq + 1) % vq.size()] == a)) continue;
                    if (external_holds_edge(a, b)) continue;
                    // Share only vertices a and b
                    bool extra_shared = false;
                    for (const uint32_t x : vp) {
                        if (x == a || x == b) continue;
                        for (const uint32_t y : vq) {
                            if (x == y) {
                                extra_shared = true;
                                break;
                            }
                        }
                        if (extra_shared) break;
                    }
                    if (extra_shared) continue;

                    // Fast shifted double coplanarity & convexity filter before exact checks
                    Eigen::Vector3d dNp = Eigen::Vector3d::Zero();
                    const Eigen::Vector3d& dP0 = pos_d[vp[0]];
                    double dP_max_e = 0.0;
                    double dP_M0 = dP0.cwiseAbs().maxCoeff();
                    for (size_t i = 1; i + 1 < vp.size(); ++i) {
                        const Eigen::Vector3d e1 = pos_d[vp[i]] - dP0;
                        const Eigen::Vector3d e2 = pos_d[vp[i + 1]] - dP0;
                        dP_max_e = std::max({dP_max_e, e1.norm(), e2.norm()});
                        dP_M0 = std::max(
                            {dP_M0,
                             pos_d[vp[i]].cwiseAbs().maxCoeff(),
                             pos_d[vp[i + 1]].cwiseAbs().maxCoeff()});
                        dNp += e1.cross(e2);
                    }
                    const double dNp_n = dNp.norm();
                    const double dNp_err =
                        32.0 * eps_m * double(vp.size()) * (dP_max_e * dP_max_e + dP_M0 * dP_max_e);
                    if (dNp_n > 4.0 * dNp_err + 1e-200) {
                        int d_dom = 0;
                        if (std::abs(dNp[1]) > std::abs(dNp[d_dom])) d_dom = 1;
                        if (std::abs(dNp[2]) > std::abs(dNp[d_dom])) d_dom = 2;
                        const double d_sn = dNp[d_dom] >= 0.0 ? 1.0 : -1.0;
                        const int du1 = (d_dom + 1) % 3, du2 = (d_dom + 2) % 3;
                        const Eigen::Vector3d& dA0 = pos_d[vp[0]];
                        bool d_ok = true;
                        for (const uint32_t x : vq) {
                            const Eigen::Vector3d& dx = pos_d[x];
                            const double M =
                                std::max(dA0.cwiseAbs().maxCoeff(), dx.cwiseAbs().maxCoeff());
                            const double dxn = (dx - dA0).norm();
                            const double tol = 64.0 * eps_m * (dNp_n * dxn + M * dNp_n + M * dxn) +
                                               4.0 * dNp_err * (dxn + M) + 1e-280;
                            if (std::abs((dx - dA0).dot(dNp)) > tol) {
                                d_ok = false;
                                break;
                            }
                        }
                        if (!d_ok) continue;
                        // Check the two splice corners in doubles first
                        const auto d_turn_ok = [&](const uint32_t ua,
                                                   const uint32_t ub,
                                                   const uint32_t uc) {
                            const Eigen::Vector3d &PA = pos_d[ua], &PB = pos_d[ub], &PC = pos_d[uc];
                            const double ux = PB[du1] - PA[du1], uy = PB[du2] - PA[du2];
                            const double vx = PC[du1] - PA[du1], vy = PC[du2] - PA[du2];
                            const double cr = d_sn * (ux * vy - uy * vx);
                            const double M = std::max(
                                {PA.cwiseAbs().maxCoeff(),
                                 PB.cwiseAbs().maxCoeff(),
                                 PC.cwiseAbs().maxCoeff()});
                            const double un = std::hypot(ux, uy), vn = std::hypot(vx, vy);
                            const double tol = 64.0 * eps_m * (un * vn + M * (un + vn)) + 1e-280;
                            return cr >= -tol;
                        };
                        const uint32_t p_prev = vp[(ip + vp.size() - 1) % vp.size()];
                        const uint32_t p_next = vp[(ip + 2) % vp.size()];
                        const uint32_t q_prev = vq[(iq + vq.size() - 1) % vq.size()];
                        const uint32_t q_next = vq[(iq + 2) % vq.size()];
                        if (!d_turn_ok(p_prev, a, q_next) || !d_turn_ok(q_prev, b, p_next)) {
                            continue;
                        }
                    }

                    // Find 3 non-collinear corners of vp
                    const uint32_t A0 = vp[0], A1 = vp[1];
                    uint32_t A2 = A0;
                    for (size_t k2 = 2; k2 < vp.size(); ++k2) {
                        if (!collinear(pos[A0], pos[A1], pos[vp[k2]])) {
                            A2 = vp[k2];
                            break;
                        }
                    }
                    if (A2 == A0) continue;
                    bool coplanar = true;
                    for (const uint32_t x : vq) {
                        if (x == A0 || x == A1 || x == A2) continue;
                        if (is_non_coplanar_4(A0, A1, A2, x)) {
                            coplanar = false;
                            break;
                        }
                    }
                    for (const uint32_t x : vp) {
                        if (!coplanar) break;
                        if (x == A0 || x == A1 || x == A2) continue;
                        if (is_non_coplanar_4(A0, A1, A2, x)) {
                            coplanar = false;
                            break;
                        }
                    }
                    if (!coplanar) continue;

                    // Dominant projection plane of vp from its non-collinear triple (A0, A1, A2):
                    // vp is convex and coplanar with (A0, A1, A2), so (A1 - A0) x (A2 - A0) has the
                    // exact same direction and sign as vp's Newell normal, with zero GMP GCDs.
                    int dom = 0, sn = 0;
                    dominant_cross_axis(
                        pos[A0],
                        pos[A1],
                        pos[A2],
                        pos_d[A0],
                        pos_d[A1],
                        pos_d[A2],
                        dom,
                        sn);
                    if (sn == 0) continue;
                    const int u1 = (dom + 1) % 3, u2 = (dom + 2) % 3;
                    const auto turn2d_raw = [&](const uint32_t u_a,
                                                const uint32_t u_b,
                                                const uint32_t u_c) {
                        const Eigen::Vector3d &dA = pos_d[u_a], &dB = pos_d[u_b], &dC = pos_d[u_c];
                        const double ux = dB[u1] - dA[u1], uy = dB[u2] - dA[u2];
                        const double vx = dC[u1] - dA[u1], vy = dC[u2] - dA[u2];
                        const double cr = ux * vy - uy * vx;
                        const double M = std::max(
                            {dA.cwiseAbs().maxCoeff(),
                             dB.cwiseAbs().maxCoeff(),
                             dC.cwiseAbs().maxCoeff()});
                        const double un = std::hypot(ux, uy), vn = std::hypot(vx, vy);
                        const double tol = 32.0 * eps_m * (un * vn + M * (un + vn)) + 1e-285;
                        if (cr > tol) return 1;
                        if (cr < -tol) return -1;
                        return exact_orient2d_sign(pos[u_a], pos[u_b], pos[u_c], u1, u2);
                    };
                    int aq_sn = 0;
                    for (size_t k2 = 2; k2 < vq.size(); ++k2) {
                        const int ts = turn2d_raw(vq[0], vq[1], vq[k2]);
                        if (ts != 0) {
                            aq_sn = ts;
                            break;
                        }
                    }
                    if (aq_sn != sn) continue;

                    std::vector<uint32_t> L;
                    L.reserve(vp.size() + vq.size() - 2);
                    L.push_back(a);
                    for (size_t step_q = 2; step_q <= vq.size(); ++step_q) {
                        L.push_back(vq[(iq + step_q) % vq.size()]);
                    }
                    for (size_t step_p = 2; step_p < vp.size(); ++step_p) {
                        L.push_back(vp[(ip + step_p) % vp.size()]);
                    }
                    const auto turn2d =
                        [&](const uint32_t u_a, const uint32_t u_b, const uint32_t u_c) {
                            return sn * turn2d_raw(u_a, u_b, u_c);
                        };
                    bool convex_ok = true;
                    size_t pos_turns = 0;
                    for (size_t r = 0; r < L.size(); ++r) {
                        const int tr =
                            turn2d(L[(r + L.size() - 1) % L.size()], L[r], L[(r + 1) % L.size()]);
                        if (tr < 0) {
                            convex_ok = false;
                            break;
                        }
                        if (tr > 0) ++pos_turns;
                    }
                    if (!convex_ok || pos_turns < 3) continue;

                    pool[q].v.clear();
                    --pool_v_count[a];
                    --pool_v_count[b];
                    // Drop collinear degree-2 endpoints a or b if held by no other polygon
                    for (const uint32_t end_v : {a, b}) {
                        if (L.size() <= 3) break;
                        const auto it_e = std::find(L.begin(), L.end(), end_v);
                        if (it_e == L.end()) continue;
                        const size_t idx = size_t(it_e - L.begin());
                        if (turn2d(
                                L[(idx + L.size() - 1) % L.size()],
                                L[idx],
                                L[(idx + 1) % L.size()]) == 0 &&
                            !external_holds_vert(end_v)) {
                            L.erase(it_e);
                            --pool_v_count[end_v];
                        }
                    }
                    pool[p].v = std::move(L);
                    pool[p].lip_bound = std::max(pool[p].lip_bound, pool[q].lip_bound);
                    ++pver[p];
                    busy[p] = 1;
                    busy[q] = 1;
                    merged_any = true;
                }
            }
            for (auto& mp : pool) {
                if (mp.v.size() >= 3) made.push_back(std::move(mp));
            }
        }
        for (auto& m : made) {
            Poly P;
            P.v = std::move(m.v);
            P.sheet = m.sheet;
            P.region = m.region;
            P.affine_tag = m.affine_tag;
            P.lip_bound = m.lip_bound;
            add_poly(std::move(P));
        }
    }
    // the output: convex polygons triangulated on their corners alone (triangulate_convex: no
    // Steiner vertex, no flat triangle, no corner inside a diagonal)
    VolumeSurfaceMesh out;
    std::unordered_map<uint32_t, uint32_t> new_id;
    std::vector<ExactPoint> out_pos;
    std::vector<char> v_lip_high;
    const auto vid = [&](const uint32_t v) {
        const auto [it, fresh] = new_id.emplace(v, uint32_t(out_pos.size()));
        if (fresh) {
            out_pos.push_back(pos[v]);
            v_lip_high.push_back(0);
        }
        return it->second;
    };
    const double lip_thresh =
        m_options.certify ? std::max(1.0, 0.01 * m_options.source_accuracy * 0x1p105) : 0.0;
    for (size_t pi_out = 0; pi_out < polys.size(); ++pi_out) {
        const Poly& P = polys[pi_out];
        if (!P.alive || P.v.size() < 3) continue;
        ++st.polygons_out;
        const bool high_lip = !(P.lip_bound < lip_thresh);
        if (P.v.size() == 3) {
            // a flat triangle (its corners on one line) has no area: not one of the output's
            if (!collinear(pos[P.v[0]], pos[P.v[1]], pos[P.v[2]])) {
                const uint32_t a = vid(P.v[0]), b = vid(P.v[1]), c = vid(P.v[2]);
                if (high_lip) v_lip_high[a] = v_lip_high[b] = v_lip_high[c] = 1;
                out.triangles.push_back({{{a, b, c}}, P.sheet, P.region});
            }
            continue;
        }
        ++st.polygons_out_large;
        for (const auto& t : triangulate_convex(
                 P.v,
                 pos,
                 &st.triangulate_degenerate,
                 &st.triangulate_fan_fallback)) {
            const uint32_t a = vid(t[0]), b = vid(t[1]), c = vid(t[2]);
            if (high_lip) v_lip_high[a] = v_lip_high[b] = v_lip_high[c] = 1;
            out.triangles.push_back({{{a, b, c}}, P.sheet, P.region});
        }
    }
    {
        std::unordered_map<uint32_t, uint32_t>().swap(new_id);
        std::vector<Poly>().swap(polys);
        std::vector<ExactPoint>().swap(pos);
        std::vector<Eigen::Vector3d>().swap(pos_d);
        std::vector<uint32_t>().swap(in_rep);
        std::vector<uint32_t>().swap(pos_ver);
        std::vector<NonCopEntry>().swap(non_cop_cache);
        decltype(grid)().swap(grid);
        std::vector<uint32_t>().swap(large_polys);
        std::vector<char>().swap(in_large_polys);
        std::vector<uint32_t>().swap(outside_polys);
        std::vector<char>().swap(in_outside_polys);
        decltype(alive_edge_ref)().swap(alive_edge_ref);
        std::vector<uint32_t>().swap(alive_vert_ref);
        decltype(alive_pos_count)().swap(alive_pos_count);
        std::vector<uint32_t>().swap(seen_stamp);
    }
    constexpr int kBaseTail = 1;
    std::vector<ExactPoint> rem = out_pos;
    std::vector<ExactPoint> emit_pos(out_pos.size());
    out.vertices.resize(out_pos.size());
    std::vector<char> u_has_rem(out_pos.size(), 0);
    std::vector<double> rem_d_sum(out_pos.size(), 0.0);
    const auto has_rem = [](const ExactPoint& r) {
        return r[0].get_sign() != 0 || r[1].get_sign() != 0 || r[2].get_sign() != 0;
    };
    const auto refresh_rem_meta = [&](const size_t u) {
        const ExactPoint& r = rem[u];
        const bool hr = has_rem(r);
        u_has_rem[u] = hr ? 1 : 0;
        rem_d_sum[u] = hr ? (std::abs(r[0].to_double()) + std::abs(r[1].to_double()) +
                             std::abs(r[2].to_double()))
                          : 0.0;
    };
    // A vertex whose next term would be below the doubles' range (what is left of it under
    // 2^-1074, in every coordinate) is written exactly instead (VolumePoint::exact): no sum of
    // doubles says it to the precision asked of it -- where it is closer to another vertex, or
    // its triangles thinner, than 2^-1074, as cuts near cuts can leave them -- and the output
    // stays the exact image, every vertex apart and every triangle the right way round. Whether
    // the vertex changed: a term more, or written exactly.
    std::vector<char> u_exact(out_pos.size(), 0);
    const auto extend_tail = [&](const size_t u, const int count) {
        VolumePoint& p = out.vertices[u];
        ExactPoint& r = rem[u];
        bool changed = false;
        for (int t = 0; t < count && has_rem(r); ++t) {
            const Eigen::Vector3d term = to_d(r);
            if ((term.array() == 0.0).all()) {
                p.exact = std::make_shared<const ExactPoint>(out_pos[u]);
                emit_pos[u] = out_pos[u];
                for (int d = 0; d < 3; ++d) r[d] = Rat(0.);
                u_exact[u] = 1;
                changed = true;
                break;
            }
            p.tail.push_back(term);
            for (int d = 0; d < 3; ++d) {
                const Rat qterm(term[d]);
                r[d] = r[d] - qterm;
                emit_pos[u][d] = emit_pos[u][d] + qterm;
            }
            changed = true;
        }
        refresh_rem_meta(u);
        return changed;
    };
    for (size_t u = 0; u < out_pos.size(); ++u) {
        out.vertices[u].position = to_d(rem[u]);
        for (int d = 0; d < 3; ++d) {
            const Rat q0(out.vertices[u].position[d]);
            emit_pos[u][d] = q0;
            rem[u][d] = rem[u][d] - q0;
        }
        extend_tail(u, kBaseTail);
    }
    // A vertex on an outer face of the mesh must stay on it: a rounding off it to the outside is
    // in no tet, and has no way back. Hardly any sum of doubles is on a slanted plane, so a vertex
    // whose terms leave an outer face it is exactly on is written exactly. The outer faces are
    // among the tracked ones, the target surface's, but not told from the others: a face counts as
    // outer for a vertex on the border of its sheet, and for one whose triangles are all on one
    // side of the face, or in it. A sheet crossing an inner face is on both sides of it, and its
    // vertices there keep their terms.
    {
        const auto& s_verts = forward ? m_surface.output_vertices() : m_surface.input_vertices();
        const auto& s_lo = forward ? m_surface.output_vertices_lo() : m_surface.input_vertices_lo();
        const auto& s_faces = forward ? m_surface.output_faces() : m_surface.input_faces();
        const auto& s_alive =
            forward ? m_surface.output_face_alive() : m_surface.input_face_alive();
        std::vector<uint32_t> todo; // the vertices with a residual: the others are written exactly
        for (uint32_t u = 0; u < uint32_t(out_pos.size()); ++u) {
            if (u_has_rem[u]) todo.push_back(u);
        }
        if (!todo.empty() && !s_faces.empty()) {
            std::vector<char> on_border(out_pos.size(), 0);
            {
                std::vector<std::array<uint32_t, 3>> edges; // sheet, smaller vertex, larger
                edges.reserve(3 * out.triangles.size());
                for (const auto& t : out.triangles) {
                    for (int k = 0; k < 3; ++k) {
                        const uint32_t a = t.v[k], b = t.v[(k + 1) % 3];
                        edges.push_back({{t.sheet, std::min(a, b), std::max(a, b)}});
                    }
                }
                std::sort(edges.begin(), edges.end());
                for (size_t i = 0; i < edges.size();) {
                    size_t j = i + 1;
                    while (j < edges.size() && edges[j] == edges[i]) ++j;
                    if (j == i + 1) on_border[edges[i][1]] = on_border[edges[i][2]] = 1;
                    i = j;
                }
            }
            // the triangles at each vertex, once a vertex off the borders needs them
            std::vector<std::vector<uint32_t>> tris_at;
            const auto triangles_at = [&](const uint32_t u) -> const std::vector<uint32_t>& {
                if (tris_at.empty()) {
                    tris_at.resize(out_pos.size());
                    for (uint32_t t = 0; t < uint32_t(out.triangles.size()); ++t) {
                        for (const uint32_t v : out.triangles[t].v) tris_at[v].push_back(t);
                    }
                }
                return tris_at[u];
            };
            // those vertices in a grid over their box: each face looks up the ones in its own
            Eigen::Vector3d lo = out.vertices[todo[0]].position, hi = lo;
            for (const uint32_t u : todo) {
                lo = lo.cwiseMin(out.vertices[u].position);
                hi = hi.cwiseMax(out.vertices[u].position);
            }
            const double cell = (hi - lo).maxCoeff() / std::cbrt(double(todo.size()));
            const auto cell_of = [&](const Eigen::Vector3d& x) {
                std::array<int64_t, 3> k;
                for (int d = 0; d < 3; ++d) {
                    const double c = (std::min(std::max(x[d], lo[d]), hi[d]) - lo[d]) / cell;
                    k[d] = std::isfinite(c) ? int64_t(c) : 0;
                }
                return k;
            };
            std::unordered_map<std::array<int64_t, 3>, std::vector<uint32_t>, KeyHash> cells;
            for (const uint32_t u : todo) cells[cell_of(out.vertices[u].position)].push_back(u);

            constexpr double eps = std::numeric_limits<double>::epsilon();
            struct ExactFace
            {
                ExactPoint a, b, c, n;
                int i = 0, j = 0; // the coordinates the face is projected on
            };
            for (size_t f = 0; f < s_faces.size(); ++f) {
                if (f < s_alive.size() && !s_alive[f]) continue;
                const auto& t = s_faces[f];
                if (t[0] >= s_verts.size() || t[1] >= s_verts.size() || t[2] >= s_verts.size()) {
                    continue;
                }
                const Eigen::Vector3d &a = s_verts[t[0]], &b = s_verts[t[1]], &c = s_verts[t[2]];
                const double scale = std::max(
                    {a.cwiseAbs().maxCoeff(), b.cwiseAbs().maxCoeff(), c.cwiseAbs().maxCoeff()});
                // a corner's low part, and the rounding of a vertex, are below an ulp each
                const Eigen::Vector3d pad = Eigen::Vector3d::Constant(4 * eps * scale + 1e-300);
                const Eigen::Vector3d flo = a.cwiseMin(b).cwiseMin(c) - pad;
                const Eigen::Vector3d fhi = a.cwiseMax(b).cwiseMax(c) + pad;
                if ((fhi.array() < lo.array()).any() || (flo.array() > hi.array()).any()) continue;
                const Eigen::Vector3d n = (b - a).cross(c - a);
                const double n_norm = n.norm(), size = (b - a).norm() + (c - a).norm();
                std::optional<ExactFace> q; // made for the first vertex the doubles cannot rule out
                bool flat = false;
                const auto exact_face = [&]() -> const ExactFace& {
                    if (q) return *q;
                    const auto corner = [&](const uint64_t v) {
                        ExactPoint x = to_q(s_verts[v]);
                        if (v < s_lo.size()) {
                            for (int d = 0; d < 3; ++d) x[d] = x[d] + Rat(s_lo[v][d]);
                        }
                        return x;
                    };
                    q.emplace();
                    q->a = corner(t[0]);
                    q->b = corner(t[1]);
                    q->c = corner(t[2]);
                    ExactPoint e1, e2;
                    for (int d = 0; d < 3; ++d) {
                        e1[d] = q->b[d] - q->a[d];
                        e2[d] = q->c[d] - q->a[d];
                    }
                    flat = true;
                    for (int d = 0; d < 3; ++d) {
                        const int i = (d + 1) % 3, j = (d + 2) % 3;
                        q->n[d] = e1[i] * e2[j] - e1[j] * e2[i];
                        if (q->n[d].get_sign() != 0) {
                            flat = false;
                            q->i = i;
                            q->j = j;
                        }
                    }
                    return *q;
                };
                // the side of the face's plane x is on, p its rounding: by the doubles where the
                // rounding of n, of p and of the product cannot change it, else exactly
                const auto side = [&](const ExactPoint& x, const Eigen::Vector3d& p) {
                    const Eigen::Vector3d r = p - a;
                    const double s = n.dot(r);
                    const double err = 128 * eps *
                                           (size * (scale + size) * r.norm() +
                                            std::max(scale, p.cwiseAbs().maxCoeff()) * n_norm) +
                                       1e-290;
                    if (std::abs(s) > err) return s > 0 ? 1 : -1;
                    const ExactFace& e = exact_face();
                    Rat d(0.);
                    for (int k = 0; k < 3; ++k) d = d + e.n[k] * (x[k] - e.a[k]);
                    return d.get_sign();
                };
                const auto in_face = [&](const ExactPoint& x, const Eigen::Vector3d& p) {
                    if (side(x, p) != 0) return false;
                    const ExactFace& e = exact_face();
                    if (flat) return false;
                    int least = 1, most = -1;
                    for (const auto& [X, Y] :
                         {std::make_pair(&e.a, &e.b),
                          std::make_pair(&e.b, &e.c),
                          std::make_pair(&e.c, &e.a)}) {
                        const int o = (((*Y)[e.i] - (*X)[e.i]) * (x[e.j] - (*X)[e.j]) -
                                       ((*Y)[e.j] - (*X)[e.j]) * (x[e.i] - (*X)[e.i]))
                                          .get_sign();
                        least = std::min(least, o);
                        most = std::max(most, o);
                    }
                    return least >= 0 || most <= 0;
                };
                const auto may_be_outer = [&](const uint32_t u) {
                    if (on_border[u]) return true;
                    int least = 0, most = 0;
                    for (const uint32_t k : triangles_at(u)) {
                        for (const uint32_t v : out.triangles[k].v) {
                            if (v == u) continue;
                            const int o = side(out_pos[v], out.vertices[v].position);
                            least = std::min(least, o);
                            most = std::max(most, o);
                        }
                        if (least < 0 && most > 0) return false;
                    }
                    return true;
                };
                const auto check = [&](const std::vector<uint32_t>& bucket) {
                    for (const uint32_t u : bucket) {
                        if (!u_has_rem[u]) continue;
                        VolumePoint& p = out.vertices[u];
                        if ((p.position.array() < flo.array()).any() ||
                            (p.position.array() > fhi.array()).any()) {
                            continue;
                        }
                        if (!in_face(out_pos[u], p.position) || in_face(emit_pos[u], p.position) ||
                            !may_be_outer(u)) {
                            continue;
                        }
                        p.exact = std::make_shared<const ExactPoint>(out_pos[u]);
                        emit_pos[u] = out_pos[u];
                        for (int d = 0; d < 3; ++d) rem[u][d] = Rat(0.);
                        u_exact[u] = 1;
                        refresh_rem_meta(u);
                    }
                };
                const auto k0 = cell_of(flo), k1 = cell_of(fhi);
                double n_cells = 1;
                for (int d = 0; d < 3; ++d) n_cells *= double(k1[d] - k0[d] + 1);
                if (n_cells > double(cells.size())) {
                    for (const auto& [k, bucket] : cells) check(bucket);
                    continue;
                }
                for (int64_t x = k0[0]; x <= k1[0]; ++x) {
                    for (int64_t y = k0[1]; y <= k1[1]; ++y) {
                        for (int64_t z = k0[2]; z <= k1[2]; ++z) {
                            const auto it = cells.find({{x, y, z}});
                            if (it != cells.end()) check(it->second);
                        }
                    }
                }
            }
        }
    }
    // Stage 0 (when certify is enabled): every emitted vertex with further terms (a non-zero
    // residual past them) must map back, by the inverse volume map, to within source_accuracy *
    // diagonal of where its exact point maps. An interval double-double pass over all of them
    // decides most, soundly on its own: its bounds hold the images of the whole box from the
    // exact point out to the residual, so a later term, which only brings the emitted point
    // closer to the exact one, keeps the vertex certified. A vertex on a boundary between the
    // pieces of a map (as map_pieces cuts them: most are) goes by every piece its bounds cannot
    // rule out, to the union of their images, and each step starts from the point's bounds as a
    // box, carried to first order in its coordinates, so the bounds grow by about the map's
    // stretch. Those its bounds cannot decide (near a sliver, past an ill-conditioned operation,
    // on a face between regions) are checked by mapping both points back (at 4, then 9, doubles
    // a step) and comparing exactly, and given a term more until they pass (at most 8); one
    // whose map gives no image to compare is unresolved. A vertex checked so is checked again
    // where stage 1 or 2 gives it more terms.
    // The polygons' amplification estimates (`lip_bound`, from the patches' conditioning in
    // doubles: not a bound) only order the exact checks, the likely-hard vertices first.
    const size_t nv_c = out.vertices.size();
    const double diagonal = (m_grid_hi - m_grid_lo).stableNorm();
    const double acc_d = m_options.source_accuracy * diagonal;
    std::vector<uint32_t> v_reg;
    // per vertex checked exactly: its number of terms when it passed (or unresolved, or none)
    constexpr size_t kNotChecked = size_t(-1), kUnresolved = size_t(-2);
    std::vector<size_t> checked_terms(nv_c, kNotChecked);
    // The points back through the map, in chunks on num_threads tasks of the toolkit's pool:
    // each point is mapped on its own, and its result goes to its own index, so the result is
    // the same for any number of threads. Per point: where it went exactly (nothing where no
    // operation moved it), and whether an operation's map failed for it.
    const auto map_once_par = [&](const std::vector<VolumePoint>& pts_in,
                                  const std::vector<size_t>& prec_in,
                                  const std::vector<ExactPoint>* init_in) {
        const size_t total = pts_in.size();
        std::pair<std::vector<std::optional<ExactPoint>>, std::vector<char>> res;
        res.first.resize(total);
        res.second.assign(total, 0);
        wmtk::threading::dynamic_parallel_for(
            total,
            num_threads,
            256,
            [&](const size_t a, const size_t b) {
                std::vector<VolumePoint> sub_pts(
                    pts_in.begin() + ptrdiff_t(a),
                    pts_in.begin() + ptrdiff_t(b));
                std::vector<size_t> sub_prec(
                    prec_in.begin() + ptrdiff_t(a),
                    prec_in.begin() + ptrdiff_t(b));
                std::vector<ExactPoint> sub_init;
                if (init_in) {
                    sub_init.assign(
                        init_in->begin() + ptrdiff_t(a),
                        init_in->begin() + ptrdiff_t(b));
                }
                std::vector<std::optional<ExactPoint>> sub_out;
                std::vector<char> sub_failed;
                map_once(
                    std::move(sub_pts),
                    !forward,
                    sub_out,
                    false,
                    &sub_prec,
                    init_in ? &sub_init : nullptr,
                    &sub_failed);
                for (size_t j = 0; j < sub_out.size(); ++j) {
                    res.first[a + j] = std::move(sub_out[j]);
                    res.second[a + j] = sub_failed[j];
                }
            });
        return res;
    };
    // The exact check of `pending`; the vertices it gave more terms.
    const auto check_exact = [&](std::vector<size_t> pending) {
        std::vector<size_t> extended;
        if (pending.empty()) return extended;
        const Rat acc_q(acc_d);
        const Rat acc2_q = acc_q * acc_q;
        // where the exact points go back to, at `prec` doubles a step
        const auto reference = [&](const std::vector<size_t>& us, const size_t prec) {
            std::vector<VolumePoint> pts;
            std::vector<ExactPoint> init;
            pts.reserve(us.size());
            init.reserve(us.size());
            for (const size_t u : us) {
                VolumePoint vp;
                vp.position = out.vertices[u].position;
                vp.region = v_reg[u];
                pts.push_back(std::move(vp));
                init.push_back(out_pos[u]);
            }
            return map_once_par(pts, std::vector<size_t>(us.size(), prec), &init);
        };
        const auto most_terms = [&]() {
            size_t m = 0;
            for (const size_t u : pending) m = std::max(m, out.vertices[u].tail.size());
            return m;
        };
        constexpr size_t kMaxCertTerms = 8;
        // at 9 doubles a step once a vertex has three further terms
        bool ref_upgraded = most_terms() >= 3;
        auto ref_back = reference(pending, ref_upgraded ? 9 : 4);
        while (!pending.empty()) {
            if (!ref_upgraded && most_terms() >= 3) {
                ref_upgraded = true;
                ref_back = reference(pending, 9);
            }
            const size_t eval_k = ref_upgraded ? size_t(9) : size_t(4);
            std::vector<VolumePoint> q_pts;
            q_pts.reserve(pending.size());
            for (const size_t u : pending) {
                VolumePoint vp = out.vertices[u];
                vp.region = v_reg[u];
                q_pts.push_back(std::move(vp));
            }
            const auto em_out =
                map_once_par(q_pts, std::vector<size_t>(pending.size(), eval_k), nullptr);
            decltype(ref_back) next_r;
            std::vector<size_t> next_p;
            for (size_t m = 0; m < pending.size(); ++m) {
                const size_t u = pending[m];
                if (ref_back.second[m] || em_out.second[m]) {
                    // no image to compare: an operation's map failed for one of the points
                    ++st.stage0_unresolved;
                    checked_terms[u] = kUnresolved;
                    continue;
                }
                // a point no operation moved stays where it is
                const ExactPoint& b_ref = ref_back.first[m] ? *ref_back.first[m] : out_pos[u];
                const ExactPoint& b_em = em_out.first[m] ? *em_out.first[m] : emit_pos[u];
                Rat d2(0.);
                for (int d = 0; d < 3; ++d) {
                    const Rat df = b_em[d] - b_ref[d];
                    d2 = d2 + df * df;
                }
                if (d2 <= acc2_q) {
                    checked_terms[u] = out.vertices[u].tail.size();
                    continue;
                }
                const size_t before_t = out.vertices[u].tail.size();
                if (before_t < kMaxCertTerms && u_has_rem[u]) extend_tail(u, 1);
                if (u_exact[u]) {
                    // written exactly: its image is its source's
                    checked_terms[u] = out.vertices[u].tail.size();
                    continue;
                }
                if (out.vertices[u].tail.size() == before_t) {
                    ++st.stage0_unresolved;
                    checked_terms[u] = kUnresolved;
                    continue;
                }
                extended.push_back(u);
                next_p.push_back(u);
                next_r.first.push_back(std::move(ref_back.first[m]));
                next_r.second.push_back(0);
            }
            pending = std::move(next_p);
            ref_back = std::move(next_r);
        }
        std::sort(extended.begin(), extended.end());
        extended.erase(std::unique(extended.begin(), extended.end()), extended.end());
        return extended;
    };
    // The vertices checked exactly that have had more terms since: checked again; the vertices
    // that gave more terms.
    const auto recheck_exact = [&]() {
        std::vector<size_t> stale;
        for (size_t u = 0; u < nv_c; ++u) {
            const size_t c = checked_terms[u];
            if (c != kNotChecked && c != kUnresolved && out.vertices[u].tail.size() != c) {
                stale.push_back(u);
            }
        }
        st.stage0_rechecked += stale.size();
        return check_exact(std::move(stale));
    };
    if (m_options.certify && !m_volume.edits.empty() && !out.vertices.empty()) {
        std::vector<size_t> active;
        active.reserve(nv_c);
        for (size_t u = 0; u < nv_c; ++u) {
            if (u_has_rem[u]) active.push_back(u);
        }
        if (!active.empty() && std::isfinite(diagonal) && std::isfinite(acc_d) && acc_d > 0.0) {
            constexpr uint32_t kUnsetReg = VolumePoint::kAnyRegion - 1;
            v_reg.assign(nv_c, kUnsetReg);
            for (const auto& T : out.triangles) {
                for (const uint32_t u : T.v) {
                    if (v_reg[u] == kUnsetReg) {
                        v_reg[u] = T.region;
                    } else if (v_reg[u] != T.region) {
                        v_reg[u] = VolumePoint::kAnyRegion;
                    }
                }
            }
            for (uint32_t& r : v_reg) {
                if (r == kUnsetReg) r = VolumePoint::kAnyRegion;
            }
            const size_t na = active.size();
            std::vector<bounded::Point> pd(na);
            std::vector<uint32_t> reg_a(na);
            std::vector<char> flagged(na, 0);
            const double max_e_axis = 0.25 * acc_d;
            for (size_t i = 0; i < na; ++i) {
                const size_t u = active[i];
                reg_a[i] = v_reg[u];
                pd[i] = bounded::of(out_pos[u]);
                for (int d = 0; d < 3; ++d) {
                    const double rd = std::abs(rem[u][d].to_double());
                    const double r_up =
                        rd > 0.0 ? bounded::up(rd + std::ldexp(rd, -50) + 1e-300) : 0.0;
                    pd[i][d].e = bounded::up(pd[i][d].e + r_up);
                    if (!std::isfinite(pd[i][d].v.hi) || !std::isfinite(pd[i][d].v.lo) ||
                        !std::isfinite(pd[i][d].e) || pd[i][d].e > max_e_axis) {
                        flagged[i] = 1;
                    }
                }
            }
            // Fast interval double-double backward pass: every unflagged point keeps
            // pd[i][d].rad() <= 0.25 * acc_d and encloses both emit_pos[u] and out_pos[u], each
            // step computed to first order in the coordinates of the box it starts from
            // (bounded::Bounded).
            {
                const Eigen::Vector3d& glo = m_grid_lo;
                const double gh = m_grid_cell;
                const double gpad =
                    acc_d +
                    std::ldexp(
                        std::max(m_grid_lo.cwiseAbs().maxCoeff(), m_grid_hi.cwiseAbs().maxCoeff()),
                        -48) +
                    1e-300;
                const Eigen::Vector3d glo_p = m_grid_lo - Eigen::Vector3d::Constant(gpad);
                const Eigen::Vector3d ghi_p = m_grid_hi + Eigen::Vector3d::Constant(gpad);
                const auto in_g = [&](const Eigen::Vector3d& x) {
                    return (x.array() >= glo_p.array()).all() && (x.array() <= ghi_p.array()).all();
                };
                const auto gkey = [&](const Eigen::Vector3d& x) {
                    std::array<int64_t, 3> gk;
                    for (int d = 0; d < 3; ++d) {
                        const double f = std::floor((x[d] - glo[d]) / gh);
                        if (!std::isfinite(f)) {
                            gk[d] = 0;
                        } else if (f < -1e9) {
                            gk[d] = -1000000000LL;
                        } else if (f > 1e9) {
                            gk[d] = 1000000000LL;
                        } else {
                            gk[d] = int64_t(f);
                        }
                    }
                    return gk;
                };
                std::unordered_map<std::array<int64_t, 3>, std::vector<size_t>, KeyHash> pgrid;
                std::vector<size_t> cpos(na, size_t(-1));
                std::vector<std::array<int64_t, 3>> ckey(na);
                std::vector<Eigen::Vector3d> cur_d(na);
                const auto insert_p = [&](const size_t i, const Eigen::Vector3d& x) {
                    cur_d[i] = x;
                    if (!flagged[i] && in_g(x)) {
                        const auto ck = gkey(x);
                        auto& bk = pgrid[ck];
                        ckey[i] = ck;
                        cpos[i] = bk.size();
                        bk.push_back(i);
                    }
                };
                const auto remove_p = [&](const size_t i) {
                    if (cpos[i] == size_t(-1)) return;
                    auto& bk = pgrid[ckey[i]];
                    const size_t s = cpos[i];
                    const size_t last = bk.back();
                    bk[s] = last;
                    cpos[last] = s;
                    bk.pop_back();
                    cpos[i] = size_t(-1);
                };
                const auto move_p = [&](const size_t i, const Eigen::Vector3d& to) {
                    cur_d[i] = to;
                    const bool in_new = !flagged[i] && in_g(to);
                    if (cpos[i] != size_t(-1)) {
                        if (in_new) {
                            const auto nk = gkey(to);
                            if (nk == ckey[i]) return;
                            remove_p(i);
                            auto& bk = pgrid[nk];
                            ckey[i] = nk;
                            cpos[i] = bk.size();
                            bk.push_back(i);
                            return;
                        }
                        remove_p(i);
                        return;
                    }
                    if (in_new) {
                        const auto nk = gkey(to);
                        auto& bk = pgrid[nk];
                        ckey[i] = nk;
                        cpos[i] = bk.size();
                        bk.push_back(i);
                    }
                };
                for (size_t i = 0; i < na; ++i) {
                    insert_p(i, Eigen::Vector3d(pd[i][0].v.hi, pd[i][1].v.hi, pd[i][2].v.hi));
                }
                const bool inv_fwd = !forward;
                const size_t n_ed = m_volume.edits.size();
                for (size_t step = 0; step < n_ed; ++step) {
                    const size_t ek = inv_fwd ? step : n_ed - 1 - step;
                    const auto& [blo0, bhi0] = m_boxes[ek];
                    const double bpad =
                        acc_d +
                        std::ldexp(
                            std::max(blo0.cwiseAbs().maxCoeff(), bhi0.cwiseAbs().maxCoeff()),
                            -48) +
                        1e-300;
                    const Eigen::Vector3d blo = blo0 - Eigen::Vector3d::Constant(bpad);
                    const Eigen::Vector3d bhi = bhi0 + Eigen::Vector3d::Constant(bpad);
                    const auto k0 = gkey(blo), k1 = gkey(bhi);
                    const int64_t dx = k1[0] - k0[0] + 1;
                    const int64_t dy = k1[1] - k0[1] + 1;
                    const int64_t dz = k1[2] - k0[2] + 1;
                    constexpr int64_t kMaxC = 4096;
                    const int64_t clim = std::min<int64_t>(kMaxC, int64_t(na));
                    const bool scan_all = dx <= 0 || dy <= 0 || dz <= 0 || dx > clim || dy > clim ||
                                          dz > clim || (dx * dy > clim) || (dx * dy * dz > clim);
                    std::vector<size_t> cands;
                    if (scan_all) {
                        for (size_t i = 0; i < na; ++i) {
                            if (flagged[i]) continue;
                            const auto& x = cur_d[i];
                            if ((x.array() >= blo.array()).all() &&
                                (x.array() <= bhi.array()).all()) {
                                cands.push_back(i);
                            }
                        }
                    } else {
                        for (int64_t gx = k0[0]; gx <= k1[0]; ++gx) {
                            for (int64_t gy = k0[1]; gy <= k1[1]; ++gy) {
                                for (int64_t gz = k0[2]; gz <= k1[2]; ++gz) {
                                    const auto it = pgrid.find({{gx, gy, gz}});
                                    if (it == pgrid.end()) continue;
                                    for (const size_t i : it->second) {
                                        if (flagged[i]) continue;
                                        const auto& x = cur_d[i];
                                        if ((x.array() >= blo.array()).all() &&
                                            (x.array() <= bhi.array()).all()) {
                                            cands.push_back(i);
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if (cands.empty()) continue;
                    const auto& e_c = m_volume.edits[ek];
                    std::vector<uint32_t> regions_after_c;
                    const Tets tets_after_c = e_c.tets_after(&regions_after_c);
                    const EditGeometry geo_c(e_c, true);
                    const int s1_c = inv_fwd ? 0 : 1, s2_c = 1 - s1_c;
                    const Tets& T1_c = inv_fwd ? e_c.tets : tets_after_c;
                    const std::vector<uint32_t>& R1_c = inv_fwd ? e_c.regions : regions_after_c;
                    const Tets& T2_c = inv_fwd ? tets_after_c : e_c.tets;
                    const std::vector<uint32_t>& R2_c = inv_fwd ? regions_after_c : e_c.regions;
                    std::map<Tet, uint32_t> reg_after_c;
                    for (size_t t = 0; t < T2_c.size(); ++t) reg_after_c[sorted(T2_c[t])] = R2_c[t];
                    bool multi_r1 = false;
                    for (size_t q = 1; q < R1_c.size(); ++q) {
                        if (R1_c[q] != R1_c[0]) {
                            multi_r1 = true;
                            break;
                        }
                    }
                    std::shared_ptr<const OpMap> om_c;
                    bool tried_c = false;
                    std::vector<std::pair<size_t, DBary>> locs_c;
                    std::vector<OpMap::DDImage> ims_c;
                    for (const size_t i : cands) {
                        const bool any_c = reg_a[i] == VolumePoint::kAnyRegion;
                        const auto accept_c = [&](size_t q) {
                            return any_c || R1_c[q] == reg_a[i];
                        };
                        const auto give_up = [&]() {
                            flagged[i] = 1;
                            remove_p(i);
                        };
                        // The step's input as a box, its coordinates y in [-1, 1]^3: everything
                        // known about the point (its bound and earlier steps' terms) as terms in
                        // y, which the step carries to first order -- its own roundings, not the
                        // earlier ones blown up by its formulas, are what it adds to the bound.
                        for (int d = 0; d < 3; ++d) {
                            const double r = pd[i][d].rad();
                            pd[i][d].e = 0;
                            pd[i][d].g = {{0, 0, 0}};
                            pd[i][d].g[size_t(d)] = r;
                        }
                        // the tet holding the box, or each tet that may hold part of it (a surface
                        // vertex is often on a face between tets), and whether part of it may be
                        // out of the operation's tets
                        bool outside_c = false;
                        const int w =
                            geo_c.locate_dd_all(s1_c, T1_c, pd[i], accept_c, locs_c, outside_c);
                        if (w < 0) continue;
                        if (w == 0) {
                            give_up();
                            continue;
                        }
                        if (any_c && !geo_c.exact && multi_r1) {
                            give_up();
                            continue;
                        }
                        if (!tried_c) {
                            om_c = op(ek);
                            tried_c = true;
                        }
                        if (!om_c) {
                            // the operation's map cannot be built: for the exact check to tell
                            give_up();
                            continue;
                        }
                        // Each image the box may have -- by each of those tets, then each piece of
                        // the operation's map the bounds cannot rule out -- and the region each
                        // leaves the vertex in, which must agree. The map is continuous (and the
                        // identity out of the operation's tets), so the images agree to within
                        // their bounds, and the box's image is in their union.
                        std::optional<bounded::Point> Yu;
                        const auto join = [&](const bounded::Point& y) {
                            Yu = Yu ? bounded::hull(*Yu, y) : y;
                        };
                        std::optional<uint32_t> reg_new;
                        bool ok = true, moved = false;
                        const auto leave_in = [&](const uint32_t r) {
                            if (reg_new && *reg_new != r) ok = false;
                            reg_new = r;
                        };
                        if (outside_c) {
                            join(pd[i]);
                            leave_in(reg_a[i]);
                        }
                        for (const auto& [k, bk] : locs_c) {
                            if (!om_c->apply_dd_all(T1_c[k], bk, inv_fwd, ims_c)) {
                                ok = false;
                                break;
                            }
                            const uint32_t ra = any_c && geo_c.exact ? R1_c[k] : reg_a[i];
                            const uint32_t cr = ra == VolumePoint::kAnyRegion ? R1_c[k] : ra;
                            for (const OpMap::DDImage& im : ims_c) {
                                const auto it_r = reg_after_c.find(sorted(im.t));
                                if (it_r == reg_after_c.end()) {
                                    ok = false;
                                    break;
                                }
                                leave_in(
                                    it_r->second != cr && !om_c->keeps_surface ? it_r->second : ra);
                                const bool is_id =
                                    !im.mapped && im.t == T1_c[k] &&
                                    std::all_of(im.t.begin(), im.t.end(), [&](Vid v) {
                                        return geo_c.stays(v);
                                    });
                                if (is_id) {
                                    join(pd[i]);
                                    continue;
                                }
                                std::array<bounded::Point, 4> cp_c;
                                for (int c = 0; c < 4; ++c) cp_c[c] = geo_c.dd_at(s2_c, im.t[c]);
                                bounded::Point Y = cp_c[0];
                                for (int c = 1; c < 4; ++c) Y = Y + im.b[c] * (cp_c[c] - cp_c[0]);
                                join(Y);
                                moved = true;
                            }
                            if (!ok) break;
                        }
                        if (!ok || !reg_new) {
                            give_up();
                            continue;
                        }
                        reg_a[i] = *reg_new;
                        if (!moved) continue;
                        const bounded::Point& Y = *Yu;
                        bool ok_y = true;
                        for (int d = 0; d < 3; ++d) {
                            const double r = Y[d].rad();
                            if (!std::isfinite(Y[d].v.hi) || !std::isfinite(Y[d].v.lo) ||
                                !std::isfinite(r) || r > max_e_axis) {
                                ok_y = false;
                                break;
                            }
                        }
                        if (!ok_y) {
                            give_up();
                            continue;
                        }
                        pd[i] = Y;
                        move_p(i, Eigen::Vector3d(Y[0].v.hi, Y[1].v.hi, Y[2].v.hi));
                    }
                }
                // both images in the bounds: per axis at most twice their reach apart
                const double acc_d2 = acc_d * acc_d;
                for (size_t i = 0; i < na; ++i) {
                    if (flagged[i]) continue;
                    const double r0 = pd[i][0].rad(), r1 = pd[i][1].rad(), r2 = pd[i][2].rad();
                    if (!(4.0 * bounded::up(r0 * r0 + r1 * r1 + r2 * r2) <= acc_d2)) flagged[i] = 1;
                }
            }
            if (m_options.check_fast_bounds) {
                // what the bounds passed, checked exactly: the exact images of the exact point
                // and of the emitted one within the bounds
                std::vector<size_t> passed;
                std::vector<VolumePoint> p_ref, p_em;
                std::vector<ExactPoint> init;
                for (size_t i = 0; i < na; ++i) {
                    if (flagged[i]) continue;
                    const size_t u = active[i];
                    passed.push_back(i);
                    VolumePoint vp;
                    vp.position = out.vertices[u].position;
                    vp.region = v_reg[u];
                    p_ref.push_back(vp);
                    init.push_back(out_pos[u]);
                    VolumePoint ve = out.vertices[u];
                    ve.region = v_reg[u];
                    p_em.push_back(std::move(ve));
                }
                const std::vector<size_t> terms(passed.size(), 9);
                const auto a_back = map_once_par(p_ref, terms, &init);
                const auto b_back = map_once_par(p_em, terms, nullptr);
                for (size_t m = 0; m < passed.size(); ++m) {
                    const size_t i = passed[m], u = active[i];
                    if (a_back.second[m] || b_back.second[m]) {
                        ++st.stage0_fast_wrong;
                        continue;
                    }
                    const ExactPoint& a = a_back.first[m] ? *a_back.first[m] : out_pos[u];
                    const ExactPoint& b = b_back.first[m] ? *b_back.first[m] : emit_pos[u];
                    bool holds = true;
                    for (int d = 0; d < 3; ++d) {
                        const Rat lo(pd[i][d].lower()), hi(pd[i][d].upper());
                        holds = holds && lo <= a[d] && a[d] <= hi && lo <= b[d] && b[d] <= hi;
                    }
                    if (!holds) ++st.stage0_fast_wrong;
                }
            }
            std::vector<size_t> pending_c;
            for (size_t i = 0; i < na; ++i) {
                if (flagged[i]) pending_c.push_back(active[i]);
            }
            st.stage0_checked += na;
            st.stage0_exact += pending_c.size();
            std::stable_partition(pending_c.begin(), pending_c.end(), [&](const size_t u) {
                return v_lip_high[u] != 0;
            });
            if (!pending_c.empty()) {
                check_exact(std::move(pending_c));
                // Propagate tail precision across triangles so boundary corners of an
                // ill-conditioned-sliver triangle match their interior neighbors (keeping
                // triangle interiors, centroids, and round-trip surface tracking accurate).
                {
                    std::vector<size_t> target_tail(nv_c, 0);
                    for (const auto& T : out.triangles) {
                        const size_t max_t = std::max(
                            {out.vertices[T.v[0]].tail.size(),
                             out.vertices[T.v[1]].tail.size(),
                             out.vertices[T.v[2]].tail.size()});
                        if (max_t <= size_t(kBaseTail)) continue;
                        for (const uint32_t u : T.v) {
                            target_tail[u] = std::max(target_tail[u], max_t);
                        }
                    }
                    for (size_t u = 0; u < nv_c; ++u) {
                        if (u_has_rem[u] && out.vertices[u].tail.size() < target_tail[u]) {
                            extend_tail(u, int(target_tail[u] - out.vertices[u].tail.size()));
                        }
                    }
                }
            }
        }
    }
    // Canonical exact IEEE-754 round-to-nearest-even double key of emit_pos[u].
    // Theorem: emit_pos[u] == emit_pos[v] implies emit_rn_key(u) == emit_rn_key(v) whenever both
    // succeed (ok = true), allowing O(N) exact collision detection without GMP QPoint hash tables.
    struct EmitKeyHash
    {
        size_t operator()(const std::array<uint64_t, 3>& k) const noexcept
        {
            uint64_t h = k[0] * 0x9e3779b97f4a7c15ULL;
            h ^= k[1] * 0xbf58476d1ce4e5b9ULL + (h << 6) + (h >> 2);
            h ^= k[2] * 0x94d049bb133111ebULL + (h << 6) + (h >> 2);
            return size_t(h ^ (h >> 30));
        }
    };
    const auto emit_rn_axis = [](const VolumePoint& vp, const int d, double& out_rn) -> bool {
        const size_t nt = vp.tail.size();
        if (nt == 0) {
            const double x = vp.position[d];
            if (!std::isfinite(x)) return false;
            out_rn = (std::abs(x) < 0x1p-900) ? 0.0 : x;
            return true;
        }
        if (nt == 1) {
            const double s = vp.position[d] + vp.tail[0][d];
            if (!std::isfinite(s)) return false;
            out_rn = (std::abs(s) < 0x1p-900) ? 0.0 : s;
            return true;
        }
        std::vector<double> h;
        h.reserve(nt + 2);
        auto push_val = [&](const double val) -> bool {
            if (val == 0.0) return true;
            if (!std::isfinite(val) || std::abs(val) < 0x1p-960) return false;
            double q = val;
            size_t w = 0;
            for (size_t j = 0; j < h.size(); ++j) {
                const bounded::DD s = bounded::two_sum(q, h[j]);
                q = s.hi;
                if (s.lo != 0.0) {
                    if (!std::isfinite(s.lo) || std::abs(s.lo) < 0x1p-960) return false;
                    h[w++] = s.lo;
                }
            }
            if (q != 0.0) {
                if (!std::isfinite(q) || std::abs(q) < 0x1p-960) return false;
                if (w < h.size())
                    h[w++] = q;
                else {
                    h.push_back(q);
                    w = h.size();
                }
            }
            h.resize(w);
            return true;
        };
        if (!push_val(vp.position[d])) return false;
        for (size_t k = 0; k < nt; ++k) {
            if (!push_val(vp.tail[k][d])) return false;
        }
        for (int pass = 0; pass < 2 && h.size() >= 2; ++pass) {
            double q = h.back();
            size_t bot = h.size() - 1;
            for (size_t i = h.size() - 1; i-- > 0;) {
                const bounded::DD s = bounded::two_sum(q, h[i]);
                if (s.lo != 0.0) {
                    if (!std::isfinite(s.hi) || std::abs(s.hi) < 0x1p-960 || !std::isfinite(s.lo) ||
                        std::abs(s.lo) < 0x1p-960) {
                        return false;
                    }
                    h[bot--] = s.hi;
                    q = s.lo;
                } else {
                    q = s.hi;
                }
            }
            h[bot] = q;
            size_t top = 0;
            for (size_t i = bot + 1; i < h.size(); ++i) {
                const bounded::DD s = bounded::two_sum(h[i], q);
                if (s.lo != 0.0) {
                    if (!std::isfinite(s.hi) || std::abs(s.hi) < 0x1p-960 || !std::isfinite(s.lo) ||
                        std::abs(s.lo) < 0x1p-960) {
                        return false;
                    }
                    h[top++] = s.lo;
                }
                q = s.hi;
            }
            h[top++] = q;
            h.resize(top);
        }
        if (h.empty()) {
            out_rn = 0.0;
            return true;
        }
        if (h.size() == 1) {
            out_rn = (std::abs(h[0]) < 0x1p-900) ? 0.0 : h[0];
            return true;
        }
        const size_t m = h.size();
        const bounded::DD top = bounded::two_sum(h[m - 1], h[m - 2]);
        if (!std::isfinite(top.hi)) return false;
        if (std::abs(top.hi) < 0x1p-900) {
            out_rn = 0.0;
            return true;
        }
        double rn = top.hi;
        if (top.lo != 0.0 && m >= 3) {
            const double step = std::nextafter(top.hi, top.hi + top.lo) - top.hi;
            if (top.lo == 0.5 * step && ((h[m - 3] > 0.0) == (top.lo > 0.0))) rn = top.hi + step;
        }
        out_rn = (std::abs(rn) < 0x1p-900) ? 0.0 : rn;
        return true;
    };
    const auto emit_rn_key = [&](const size_t u, std::array<uint64_t, 3>& key_out) -> bool {
        for (int d = 0; d < 3; ++d) {
            double rn = 0.0;
            if (!emit_rn_axis(out.vertices[u], d, rn)) return false;
            if (rn == 0.0) rn = 0.0;
            uint64_t bits = 0;
            std::memcpy(&bits, &rn, sizeof(bits));
            key_out[d] = bits;
        }
        return true;
    };
    // Stage 1: ensure emitted expansions never collide on distinct vertices and keep every sliver
    // triangle's truncation residual well below its altitude (|rem| < h_T / 8) and oriented.
    // Stage 2: certify via exact BVH intersection testing on `emit_pos` that truncation introduces
    // zero self-intersections or spurious sheet crossings, escalating tails locally where needed.
    {
        constexpr double eps_out = std::numeric_limits<double>::epsilon();
        // 40 terms x 53 bits > full IEEE-754 double exponent range (2^+1023 down to 2^-1074).
        // Extending only the failing corner(s) by 1 term at a time avoids inflating a vertex
        // shared by a fan of sliver triangles into unneeded deep tails, which would otherwise
        // shrink cut residuals below subnormal minimum (2^-1074) on a subsequent round-trip.
        constexpr int kMaxEmitPasses = 40;
        const size_t nv = out.vertices.size();
        // Stage 1A: exact collision check on emit_pos via O(N) double RN buckets (fallback to
        // exact QPoint hash only if any vertex hits the subnormal boundary).
        auto resolve_emit_collisions = [&]() -> size_t {
            for (int pass = 0; pass <= kMaxEmitPasses; ++pass) {
                std::set<size_t> need_more;
                bool ok_keys = true;
                std::unordered_map<std::array<uint64_t, 3>, uint32_t, EmitKeyHash> head;
                head.reserve(nv);
                std::unordered_map<uint32_t, std::vector<uint32_t>> multi;
                for (uint32_t u = 0; u < uint32_t(nv); ++u) {
                    std::array<uint64_t, 3> k;
                    if (!emit_rn_key(u, k)) {
                        ok_keys = false;
                        break;
                    }
                    const auto [it, fresh] = head.emplace(k, u);
                    if (!fresh) {
                        auto& vec = multi[it->second];
                        if (vec.empty()) vec.push_back(it->second);
                        vec.push_back(u);
                    }
                }
                if (ok_keys) {
                    for (const auto& [first_u, vec] : multi) {
                        (void)first_u;
                        if (vec.size() == 2) {
                            const uint32_t a = vec[0], b = vec[1];
                            if (emit_pos[a] == emit_pos[b]) {
                                if (u_has_rem[a]) need_more.insert(a);
                                if (u_has_rem[b]) need_more.insert(b);
                            }
                        } else {
                            std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> local;
                            local.reserve(vec.size());
                            for (const uint32_t u : vec) {
                                const auto [it, fresh] = local.emplace(emit_pos[u], u);
                                if (!fresh) {
                                    if (u_has_rem[u]) need_more.insert(u);
                                    if (u_has_rem[it->second]) need_more.insert(it->second);
                                }
                            }
                        }
                    }
                } else {
                    std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> seen_emit;
                    seen_emit.reserve(nv);
                    for (uint32_t u = 0; u < uint32_t(nv); ++u) {
                        const auto [it, fresh] = seen_emit.emplace(emit_pos[u], u);
                        if (!fresh) {
                            if (u_has_rem[u]) need_more.insert(u);
                            if (u_has_rem[it->second]) need_more.insert(it->second);
                        }
                    }
                }
                if (need_more.empty()) return 0;
                if (pass == kMaxEmitPasses) return need_more.size();
                size_t extended = 0;
                for (const size_t u : need_more) extended += extend_tail(u, 1);
                if (extended == 0) return need_more.size();
            }
            return 0;
        };
        size_t s1a_unresolved = resolve_emit_collisions();

        // Stage 1B: single-pass sliver altitude & orientation certification.
        // Because `out_pos` is fixed and `extend_tail` strictly shrinks |rem[u]| on every axis,
        // each triangle initializes `TriAltExact` at most once and extends its own corners in
        // place until |rem| < h_T / 8 and orientation matches; later extensions of any corner
        // only reduce |rem| further and strictly preserve orientation (4rL + 4r^2 < 9/16 |n|).
        TriAltExact tri_ex;
        DrExact rem_ex;
        std::vector<bounded::Point> out_dd(nv);
        std::vector<char> out_dd_ready(nv, 0);
        const auto get_out_dd = [&](const size_t u) -> const bounded::Point& {
            if (!out_dd_ready[u]) {
                out_dd[u] = bounded::of(out_pos[u]);
                out_dd_ready[u] = 1;
            }
            return out_dd[u];
        };
        bool any_tri_extended = false;
        for (const auto& T : out.triangles) {
            const size_t a = T.v[0], b = T.v[1], c = T.v[2];
            if (!u_has_rem[a] && !u_has_rem[b] && !u_has_rem[c]) continue;
            const Eigen::Vector3d& da = out.vertices[a].position;
            const Eigen::Vector3d& db = out.vertices[b].position;
            const Eigen::Vector3d& dc = out.vertices[c].position;
            const Eigen::Vector3d e1 = db - da, e2 = dc - da;
            const double e1n = e1.norm(), e2n = e2.norm();
            const double M = std::max(
                {da.cwiseAbs().maxCoeff(), db.cwiseAbs().maxCoeff(), dc.cwiseAbs().maxCoeff()});
            const double rem_max_d = std::max({rem_d_sum[a], rem_d_sum[b], rem_d_sum[c]});
            const double cerr = 64 * eps_out * (e1n * e2n + M * (e1n + e2n)) +
                                16.0 * rem_max_d * (e1n + e2n + 1e-300) + 1e-290;
            const Eigen::Vector3d dcr = e1.cross(e2);
            int dom_d = 0;
            if (std::abs(dcr[1]) > std::abs(dcr[dom_d])) dom_d = 1;
            if (std::abs(dcr[2]) > std::abs(dcr[dom_d])) dom_d = 2;
            if (std::abs(dcr[dom_d]) > cerr) continue;
            {
                const bounded::Point& p0 = get_out_dd(a);
                const bounded::Point& p1 = get_out_dd(b);
                const bounded::Point& p2 = get_out_dd(c);
                const bounded::Point de1 = p1 - p0, de2 = p2 - p0;
                const std::array<bounded::Bounded, 3> dn = {
                    {de1[1] * de2[2] - de1[2] * de2[1],
                     de1[2] * de2[0] - de1[0] * de2[2],
                     de1[0] * de2[1] - de1[1] * de2[0]}};
                double lo_max = 0.0;
                for (int d = 0; d < 3; ++d) {
                    const double lo_d = (std::abs(dn[d].v.hi) - std::abs(dn[d].v.lo)) - dn[d].rad();
                    if (lo_d > lo_max) lo_max = lo_d;
                }
                if (lo_max > 0.0) {
                    const double e1_up = 2.0 * (de1[0].mag() + de1[1].mag() + de1[2].mag() +
                                                de1[0].rad() + de1[1].rad() + de1[2].rad());
                    const double e2_up = 2.0 * (de2[0].mag() + de2[1].mag() + de2[2].mag() +
                                                de2[0].rad() + de2[1].rad() + de2[2].rad());
                    const double rem_up = 1.01 * rem_max_d;
                    if (lo_max > 48.0 * rem_up * (e1_up + e2_up + 2.0 * rem_up) + 1e-300) {
                        continue;
                    }
                }
            }

            tri_ex.init(out_pos[a], out_pos[b], out_pos[c]);
            if (tri_ex.sgn_dom == 0) continue;
            const int u1 = (tri_ex.dom + 1) % 3, u2 = (tri_ex.dom + 2) % 3;
            const std::array<size_t, 3> tri_u = {{a, b, c}};
            for (int tries = 0; tries <= kMaxEmitPasses; ++tries) {
                const bool bad_orient =
                    (exact_orient2d_sign(emit_pos[a], emit_pos[b], emit_pos[c], u1, u2) !=
                     tri_ex.sgn_dom);
                std::array<char, 3> bad_corner = {{0, 0, 0}};
                bool any_bad_corner = false;
                for (int ci = 0; ci < 3; ++ci) {
                    const size_t u = tri_u[ci];
                    if (!u_has_rem[u]) continue;
                    rem_ex.init_point(rem[u]);
                    if (tri_ex.exceeds_3d(rem_ex.DR2_3d, rem_ex.D_dr_sq, rem_ex.b_D_dr_sq) ||
                        tri_ex.exceeds_2d(
                            rem_ex.DR2_2d[tri_ex.dom],
                            rem_ex.D_dr_sq,
                            rem_ex.b_D_dr_sq)) {
                        bad_corner[ci] = 1;
                        any_bad_corner = true;
                    }
                }
                if (!bad_orient && !any_bad_corner) break;
                if (tries == kMaxEmitPasses) {
                    ++st.emission_stage1_unresolved;
                    break;
                }
                size_t extended = 0;
                for (int ci = 0; ci < 3; ++ci) {
                    if (any_bad_corner && !bad_corner[ci]) continue;
                    const size_t u = tri_u[ci];
                    if (!u_has_rem[u]) continue;
                    extended += extend_tail(u, 1);
                }
                if (extended == 0) {
                    ++st.emission_stage1_unresolved;
                    break;
                }
                any_tri_extended = true;
            }
        }
        std::vector<bounded::Point>().swap(out_dd);
        std::vector<char>().swap(out_dd_ready);
        if (any_tri_extended) s1a_unresolved = resolve_emit_collisions();
        // the vertices stage 0 checked exactly that stage 1 gave more terms: checked again (and
        // the collisions again, where that gives them more)
        while (!recheck_exact().empty()) s1a_unresolved = resolve_emit_collisions();
        st.emission_stage1_unresolved += s1a_unresolved;

        if (out.triangles.size() >= 2) {
            std::vector<CertDP> D1_em(nv), D2_em(nv, {{0.0, 0.0, 0.0}});
            std::vector<double> E2_em(nv, 0.0), err_u(nv, 0.0);
            const auto sync_dd = [&](const size_t u) {
                const VolumePoint& vp = out.vertices[u];
                D1_em[u] = {{vp.position[0], vp.position[1], vp.position[2]}};
                if (!vp.tail.empty()) {
                    D2_em[u] = {{vp.tail[0][0], vp.tail[0][1], vp.tail[0][2]}};
                    err_u[u] = 2.02 * vp.tail[0].cwiseAbs().maxCoeff() + 1e-308;
                    if (vp.tail.size() >= 2) {
                        const double t1 = vp.tail[1].cwiseAbs().maxCoeff();
                        E2_em[u] = 2.02 * t1 + 1e-308;
                    } else {
                        E2_em[u] = 0.0;
                    }
                } else {
                    D2_em[u] = {{0.0, 0.0, 0.0}};
                    E2_em[u] = 0.0;
                    err_u[u] = 0.0;
                }
                // written exactly: past its doubles by less than 2^-1074
                if (u_exact[u]) {
                    err_u[u] = std::max(err_u[u], 0x1p-1060);
                    E2_em[u] = std::max(E2_em[u], 0x1p-1060);
                }
            };
            for (size_t u = 0; u < nv; ++u) sync_dd(u);
            std::vector<std::pair<CertDP, CertDP>> B_em(out.triangles.size());
            std::vector<double> tri_err(out.triangles.size(), 0.0);
            std::vector<char> tri_has_rem(out.triangles.size(), 0);
            size_t n_has_rem = 0;
            std::vector<std::vector<uint32_t>> v_tris(nv);
            for (uint32_t ti = 0; ti < uint32_t(out.triangles.size()); ++ti) {
                const auto& tv = out.triangles[ti].v;
                CertDP lo = D1_em[tv[0]], hi = lo;
                double e_ti = 0.0, m_ti = 0.0;
                bool hr = false;
                for (const uint32_t v : tv) {
                    v_tris[v].push_back(ti);
                    if (has_rem(rem[v])) hr = true;
                    e_ti = std::max(e_ti, err_u[v]);
                    for (int d = 0; d < 3; ++d) {
                        lo[d] = std::min(lo[d], D1_em[v][d]);
                        hi[d] = std::max(hi[d], D1_em[v][d]);
                        m_ti = std::max(m_ti, std::abs(D1_em[v][d]));
                    }
                }
                if (hr) {
                    tri_has_rem[ti] = 1;
                    ++n_has_rem;
                }
                tri_err[ti] = e_ti;
                const double pad_ti = 2.0 * e_ti + 4.0 * kCertU * m_ti + 1e-308;
                for (int d = 0; d < 3; ++d) {
                    lo[d] -= pad_ti;
                    hi[d] += pad_ti;
                }
                B_em[ti] = {lo, hi};
            }
            CertBvh bvh_em;
            if (n_has_rem > 0) bvh_em.build(B_em, &tri_has_rem, &out.vertices, &out.triangles);
            const auto x_em = [&](const uint32_t u) -> const QPoint& { return emit_pos[u]; };
            const auto x_exact = [&](const uint32_t u) -> const QPoint& { return out_pos[u]; };
            const auto d_em = [&](const uint32_t u) -> const CertDP& { return D1_em[u]; };

            std::vector<uint32_t> dirty_tris;
            std::vector<char> is_dirty(out.triangles.size(), 0);
            for (int pass = 0; pass <= kMaxEmitPasses && n_has_rem > 0; ++pass) {
                std::set<size_t> need_more;
                const auto flag_pair = [&](const uint32_t a, const uint32_t b) {
                    if (!tri_has_rem[a] && !tri_has_rem[b]) return;
                    const double err_ab = std::max(tri_err[a], tri_err[b]);
                    if (!cert_triangles_meet(
                            out.triangles[a].v,
                            out.triangles[b].v,
                            x_em,
                            d_em,
                            err_ab,
                            &D1_em,
                            &D2_em,
                            &E2_em,
                            &out.vertices)) {
                        return;
                    }
                    // Do not escalate tails for pairs that already intersect in exact out_pos
                    // (e.g., non-conforming crossing input sheets): truncation did not cause it.
                    if (cert_triangles_meet(
                            out.triangles[a].v,
                            out.triangles[b].v,
                            x_exact,
                            d_em,
                            err_ab)) {
                        return;
                    }
                    double max_rem = 0.0;
                    for (const uint32_t u : out.triangles[a].v) {
                        if (u_has_rem[u]) max_rem = std::max(max_rem, rem_d_sum[u]);
                    }
                    for (const uint32_t u : out.triangles[b].v) {
                        if (u_has_rem[u]) max_rem = std::max(max_rem, rem_d_sum[u]);
                    }
                    const double rem_cut = max_rem * 1e-3;
                    for (const uint32_t u : out.triangles[a].v) {
                        if (u_has_rem[u] && rem_d_sum[u] >= rem_cut) need_more.insert(u);
                    }
                    for (const uint32_t u : out.triangles[b].v) {
                        if (u_has_rem[u] && rem_d_sum[u] >= rem_cut) need_more.insert(u);
                    }
                };
                if (pass == 0) {
                    if (n_has_rem * 2 < out.triangles.size()) {
                        for (uint32_t ta = 0; ta < uint32_t(out.triangles.size()); ++ta) {
                            if (!tri_has_rem[ta]) continue;
                            bvh_em.query_shifted(
                                B_em,
                                B_em[ta].first,
                                B_em[ta].second,
                                ta,
                                nullptr,
                                [&](const uint32_t tb) {
                                    if (ta == tb) return;
                                    if (tri_has_rem[tb] && tb < ta) return;
                                    flag_pair(std::min(ta, tb), std::max(ta, tb));
                                });
                        }
                    } else {
                        bvh_em.self_pairs(B_em, flag_pair);
                    }
                } else {
                    for (const uint32_t ta : dirty_tris) {
                        bvh_em.query(B_em, B_em[ta].first, B_em[ta].second, [&](const uint32_t tb) {
                            if (ta == tb) return true;
                            if (is_dirty[tb] && tb < ta) return true;
                            flag_pair(std::min(ta, tb), std::max(ta, tb));
                            return true;
                        });
                    }
                    for (const uint32_t ta : dirty_tris) is_dirty[ta] = 0;
                    dirty_tris.clear();
                }
                if (need_more.empty()) {
                    // the vertices stage 0 checked exactly that this stage gave more terms:
                    // checked again, and the triangles of those that took more still again
                    const auto more = recheck_exact();
                    for (const size_t u : more) {
                        sync_dd(u);
                        for (const uint32_t ti : v_tris[u]) {
                            if (!is_dirty[ti]) {
                                is_dirty[ti] = 1;
                                dirty_tris.push_back(ti);
                            }
                        }
                    }
                    if (dirty_tris.empty()) break;
                    if (pass == kMaxEmitPasses) {
                        st.emission_stage2_unresolved += more.size();
                        break;
                    }
                    continue;
                }
                if (pass == kMaxEmitPasses) {
                    st.emission_stage2_unresolved += need_more.size();
                    break;
                }
                size_t extended = 0;
                for (const size_t u : need_more) {
                    if (extend_tail(u, 1)) {
                        ++extended;
                        sync_dd(u);
                        for (const uint32_t ti : v_tris[u]) {
                            if (!is_dirty[ti]) {
                                is_dirty[ti] = 1;
                                dirty_tris.push_back(ti);
                            }
                        }
                    }
                }
                if (extended == 0 || dirty_tris.empty()) {
                    st.emission_stage2_unresolved += need_more.size();
                    break;
                }
            }
        }

        // Any pair separated below IEEE-754 subnormal minimum (~5e-324) has identical finite
        // double expansions: merge them so no duplicate vertex or zero-area needle is emitted.
        std::vector<uint32_t> out_rep(emit_pos.size(), 0);
        uint32_t n_unique = uint32_t(emit_pos.size());
        {
            std::unordered_map<std::array<uint64_t, 3>, uint32_t, EmitKeyHash> head;
            head.reserve(emit_pos.size());
            std::unordered_map<uint32_t, std::vector<uint32_t>> multi;
            bool ok_keys = true;
            for (uint32_t u = 0; u < uint32_t(emit_pos.size()); ++u) {
                out_rep[u] = u;
                std::array<uint64_t, 3> k;
                if (!emit_rn_key(u, k)) {
                    ok_keys = false;
                    break;
                }
                const auto [it, fresh] = head.emplace(k, u);
                if (!fresh) {
                    auto& vec = multi[it->second];
                    if (vec.empty()) vec.push_back(it->second);
                    vec.push_back(u);
                }
            }
            if (!ok_keys) {
                std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> final_canon;
                final_canon.reserve(emit_pos.size());
                n_unique = 0;
                for (size_t u = 0; u < emit_pos.size(); ++u) {
                    const auto [it, fresh] = final_canon.emplace(emit_pos[u], n_unique);
                    if (fresh) ++n_unique;
                    out_rep[u] = it->second;
                }
            } else if (!multi.empty()) {
                bool any_dup = false;
                for (const auto& [first_u, vec] : multi) {
                    (void)first_u;
                    std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq> local;
                    local.reserve(vec.size());
                    for (const uint32_t u : vec) {
                        const auto [it, fresh] = local.emplace(emit_pos[u], u);
                        if (!fresh) {
                            out_rep[u] = it->second;
                            any_dup = true;
                        }
                    }
                }
                if (any_dup) {
                    std::vector<uint32_t> remap(emit_pos.size(), UINT32_MAX);
                    n_unique = 0;
                    for (uint32_t u = 0; u < uint32_t(emit_pos.size()); ++u) {
                        const uint32_t r = out_rep[u];
                        if (remap[r] == UINT32_MAX) remap[r] = n_unique++;
                        out_rep[u] = remap[r];
                    }
                }
            }
        }
        if (n_unique != out.vertices.size()) {
            std::vector<VolumePoint> unique_verts(n_unique);
            std::vector<ExactPoint> unique_emit(n_unique);
            std::vector<char> placed_u(n_unique, 0);
            for (size_t u = 0; u < emit_pos.size(); ++u) {
                const uint32_t r = out_rep[u];
                if (!placed_u[r]) {
                    placed_u[r] = 1;
                    unique_verts[r] = std::move(out.vertices[u]);
                    unique_emit[r] = std::move(emit_pos[u]);
                }
            }
            out.vertices = std::move(unique_verts);
            std::vector<VolumeSurfaceMesh::Triangle> kept_tris;
            kept_tris.reserve(out.triangles.size());
            for (auto& T : out.triangles) {
                const uint32_t a = out_rep[T.v[0]], b = out_rep[T.v[1]], c = out_rep[T.v[2]];
                if (a == b || b == c || c == a ||
                    collinear(unique_emit[a], unique_emit[b], unique_emit[c])) {
                    ++st.weld_dropped_triangles;
                    continue;
                }
                T.v = {{a, b, c}};
                kept_tris.push_back(T);
            }
            out.triangles = std::move(kept_tris);
        }
    }
    {
        std::unordered_map<std::array<uint64_t, 3>, size_t, EmitKeyHash> d_seen;
        d_seen.reserve(out.vertices.size());
        for (const auto& p : out.vertices) {
            st.tailed += !p.tail.empty();
            st.exact_vertices += p.exact != nullptr;
            std::array<uint64_t, 3> dk;
            for (int d = 0; d < 3; ++d) {
                const double x = p.position[d] == 0.0 ? 0.0 : p.position[d];
                uint64_t bits = 0;
                std::memcpy(&bits, &x, sizeof(bits));
                dk[d] = bits;
            }
            if (++d_seen[dk] > 1) ++st.duplicate_vertices_in_doubles;
        }
        for (const auto& T : out.triangles) {
            const Eigen::Vector3d& pa = out.vertices[T.v[0]].position;
            const Eigen::Vector3d& pb = out.vertices[T.v[1]].position;
            const Eigen::Vector3d& pc = out.vertices[T.v[2]].position;
            if (pa == pb || pb == pc || pc == pa || (pb - pa).cross(pc - pa).squaredNorm() == 0.0) {
                ++st.degenerate_in_doubles;
            }
        }
    }
    st.vertices_out = out.vertices.size();
    st.triangles_out = out.triangles.size();
    st.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    if (stats_out) *stats_out = st;
    if (st.warnings() > 0) {
        std::ostringstream oss;
        oss << "VolumeMap::map_surfaces: " << st.warnings()
            << " warning(s) (ops_failed=" << st.ops_failed
            << ", skipped_flat_ops=" << st.skipped_flat_ops
            << ", inconsistent_vertices=" << st.inconsistent_vertices
            << ", stage0_unresolved=" << st.stage0_unresolved
            << ", stage0_fast_wrong=" << st.stage0_fast_wrong
            << ", emission_stage1_unresolved=" << st.emission_stage1_unresolved
            << ", emission_stage2_unresolved=" << st.emission_stage2_unresolved
            << ", weld_dropped_triangles=" << st.weld_dropped_triangles
            << ", triangulate_degenerate=" << st.triangulate_degenerate
            << ", triangulate_fan_fallback=" << st.triangulate_fan_fallback << ")";
        if (st.skipped_flat_ops > 0) {
            oss << "; " << st.skipped_flat_ops
                << " operation(s) skipped, their tets flat or turned over at the positions the "
                   "history stores (an older history, without exact positions): the surfaces "
                   "go through them unmapped";
        }
        if (strict) log_and_throw_error("{}", oss.str());
        logger().warn("{}", oss.str());
    }
    return out;
}
