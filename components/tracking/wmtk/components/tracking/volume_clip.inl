// Part of VolumeMap.cpp, included by it inside its first anonymous namespace (one translation
// unit, as before the move): the exact clipping of surfaces into the pieces on which each local
// map is affine. The pair classes there use it too.

// ------------------------------------------------------------------ surfaces: exact clipping
// Surfaces go through an operation as convex planar polygons cut, exactly, into the pieces on
// which each local map is affine, their vertices mapped by the exact point map.

/// A hash of an exact point, from its rationals' limbs.
struct QPointHash
{
    size_t operator()(const QPoint& x) const
    {
        size_t h = 1469598103934665603ull;
        const auto mix = [&h](const mpz_srcptr z) {
            h = (h ^ size_t(mpz_sgn(z) + 1)) * 1099511628211ull;
            for (size_t i = 0; i < mpz_size(z); ++i)
                h = (h ^ size_t(mpz_getlimbn(z, i))) * 1099511628211ull;
        };
        for (const auto& c : x) {
            mix(mpq_numref(c.value));
            mix(mpq_denref(c.value));
        }
        return h;
    }
};
struct QPointEq
{
    bool operator()(const QPoint& a, const QPoint& b) const
    {
        return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
    }
};

/// A vertex of a polygon piece: its id, its exact coordinates in the piece's tet (in the tet's
/// vertex order), and its exact position in the space being cut.
struct PieceVertex
{
    uint32_t id = 0;
    QBary b;
    QPoint x;
    mutable Eigen::Vector3d xd = Eigen::Vector3d::Zero();
    mutable bool xd_ready = false;
    PieceVertex() = default;
    PieceVertex(const uint32_t id_, QBary b_, QPoint x_)
        : id(id_)
        , b(std::move(b_))
        , x(std::move(x_))
    {}
    PieceVertex(const uint32_t id_, QBary b_, QPoint x_, const Eigen::Vector3d& xd_)
        : id(id_)
        , b(std::move(b_))
        , x(std::move(x_))
        , xd(xd_)
        , xd_ready(true)
    {}
    void set_x(QPoint x_)
    {
        x = std::move(x_);
        xd_ready = false;
    }
    const Eigen::Vector3d& approx() const
    {
        if (!xd_ready) {
            xd = to_d(x);
            xd_ready = true;
        }
        return xd;
    }
};
/// A convex planar polygon in one tet, of an operation's or a pair's naming; `poly` names the
/// polygon it is a piece of.
struct Piece
{
    Tet t;
    std::vector<PieceVertex> v;
    uint32_t poly = 0;
};

/// What the pairs share while they cut and map an operation's pieces: fresh vertex ids, and per
/// space (a pair's side, the operation's before and after) the id of each exact point, so a
/// point reached twice -- on an edge two pieces share -- is one vertex.
struct PieceContext
{
    uint32_t next_id = 0;
    std::
        map<std::pair<const void*, int>, std::unordered_map<QPoint, uint32_t, QPointHash, QPointEq>>
            ids;
    struct BarySupportEq
    {
        bool operator()(
            const std::vector<std::pair<Vid, Rat>>& a,
            const std::vector<std::pair<Vid, Rat>>& b) const
        {
            return a == b;
        }
    };
    struct BarySupportHash
    {
        size_t operator()(const std::vector<std::pair<Vid, Rat>>& s) const
        {
            size_t h = 1469598103934665603ull;
            const auto mix = [&h](const mpz_srcptr z) {
                h = (h ^ size_t(mpz_sgn(z) + 1)) * 1099511628211ull;
                for (size_t i = 0; i < mpz_size(z); ++i)
                    h = (h ^ size_t(mpz_getlimbn(z, i))) * 1099511628211ull;
            };
            for (const auto& [v, r] : s) {
                h = (h ^ size_t(v + 1)) * 1099511628211ull;
                mix(mpq_numref(r.value));
                mix(mpq_denref(r.value));
            }
            return h;
        }
    };
    std::map<
        std::pair<const void*, int>,
        std::unordered_map<
            std::vector<std::pair<Vid, Rat>>,
            uint32_t,
            BarySupportHash,
            BarySupportEq>>
        bary_ids;
    uint32_t id_of(const void* space, const int side, const QPoint& x)
    {
        auto& m = ids[{space, side}];
        const auto it = m.find(x);
        if (it != m.end()) return it->second;
        const uint32_t id = next_id++;
        m.emplace(x, id);
        return id;
    }
    uint32_t id_of_bary(const void* space, const int side, const Tet& t, const QBary& b)
    {
        std::vector<std::pair<Vid, Rat>> sup;
        sup.reserve(4);
        for (int c = 0; c < 4; ++c) {
            if (b[c].get_sign() != 0) sup.emplace_back(t[c], b[c]);
        }
        std::sort(sup.begin(), sup.end(), [](const auto& x, const auto& y) {
            return x.first < y.first;
        });
        auto& m = bary_ids[{space, side}];
        const auto it = m.find(sup);
        if (it != m.end()) return it->second;
        const uint32_t id = next_id++;
        m.emplace(std::move(sup), id);
        return id;
    }
    void seed(const void* space, const int side, const QPoint& x, const uint32_t id)
    {
        ids[{space, side}].emplace(x, id);
    }
};

/// Fast error-bounded double filter for sign of qdet(a, b, c, d), accounting for 0.5-ulp rounding
/// of to_d() on each input point; falls back to zero-allocation exact mpz determinant sign when
/// within the rounding bound.
inline bool clip_mpz_is_pow2(const mpz_srcptr z)
{
    return mpz_sgn(z) > 0 && mpz_scan1(z, 0) + 1 == mpz_sizeinbase(z, 2);
}

int exact_det_sign(const QPoint& a, const QPoint& b, const QPoint& c, const QPoint& d)
{
    for (int k = 0; k < 3; ++k) {
        if (mpq_equal(a[k].value, b[k].value) && mpq_equal(a[k].value, c[k].value) &&
            mpq_equal(a[k].value, d[k].value)) {
            return 0;
        }
    }
    constexpr double eps = std::numeric_limits<double>::epsilon();
    constexpr double kSqrt3 = 1.7320508075688773;
    const Eigen::Vector3d ad = to_d(a), bd = to_d(b), cd = to_d(c), dd = to_d(d);
    const Eigen::Vector3d e1 = bd - ad, e2 = cd - ad, e3 = dd - ad;
    const double det = e1.dot(e2.cross(e3));
    const double e1n = kSqrt3 * e1.cwiseAbs().maxCoeff();
    const double e2n = kSqrt3 * e2.cwiseAbs().maxCoeff();
    const double e3n = kSqrt3 * e3.cwiseAbs().maxCoeff();
    const double M = std::max(
        {ad.cwiseAbs().maxCoeff(),
         bd.cwiseAbs().maxCoeff(),
         cd.cwiseAbs().maxCoeff(),
         dd.cwiseAbs().maxCoeff()});
    const double err =
        24 * eps * (e1n * e2n * e3n + M * (e1n * e2n + e2n * e3n + e3n * e1n)) + 1e-290;
    if (std::isfinite(det) && std::isfinite(err)) {
        if (det > err) return 1;
        if (det < -err) return -1;
    }

    const int ds =
        bounded::orient(bounded::of(a), bounded::of(b), bounded::of(c), bounded::of(d)).sign();
    if (ds != 0) return ds;

    struct DetMpzScratch
    {
        mpz_t u[3], v[3], w[3], c0, c1, c2, tot, tmp;
        DetMpzScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_init(u[k]);
                mpz_init(v[k]);
                mpz_init(w[k]);
            }
            mpz_init(c0);
            mpz_init(c1);
            mpz_init(c2);
            mpz_init(tot);
            mpz_init(tmp);
        }
        ~DetMpzScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_clear(u[k]);
                mpz_clear(v[k]);
                mpz_clear(w[k]);
            }
            mpz_clear(c0);
            mpz_clear(c1);
            mpz_clear(c2);
            mpz_clear(tot);
            mpz_clear(tmp);
        }
    };
    thread_local DetMpzScratch sc;

    bool all_pow2 = true;
    for (int k = 0; k < 3 && all_pow2; ++k) {
        all_pow2 =
            clip_mpz_is_pow2(mpq_denref(a[k].value)) && clip_mpz_is_pow2(mpq_denref(b[k].value)) &&
            clip_mpz_is_pow2(mpq_denref(c[k].value)) && clip_mpz_is_pow2(mpq_denref(d[k].value));
    }
    if (all_pow2) {
        for (int k = 0; k < 3; ++k) {
            const mp_bitcnt_t sa = mpz_scan1(mpq_denref(a[k].value), 0);
            const mp_bitcnt_t sb = mpz_scan1(mpq_denref(b[k].value), 0);
            const mp_bitcnt_t sc_b = mpz_scan1(mpq_denref(c[k].value), 0);
            const mp_bitcnt_t sd = mpz_scan1(mpq_denref(d[k].value), 0);
            const mp_bitcnt_t sm = std::max({sa, sb, sc_b, sd});
            mpz_mul_2exp(sc.tmp, mpq_numref(a[k].value), sm - sa);
            mpz_mul_2exp(sc.u[k], mpq_numref(b[k].value), sm - sb);
            mpz_sub(sc.u[k], sc.u[k], sc.tmp);
            mpz_mul_2exp(sc.v[k], mpq_numref(c[k].value), sm - sc_b);
            mpz_sub(sc.v[k], sc.v[k], sc.tmp);
            mpz_mul_2exp(sc.w[k], mpq_numref(d[k].value), sm - sd);
            mpz_sub(sc.w[k], sc.w[k], sc.tmp);
        }
    } else {
        const auto fill_row = [&](mpz_t row[3], const QPoint& p) {
            const mpz_srcptr d0 = mpq_denref(p[0].value);
            const mpz_srcptr d1 = mpq_denref(p[1].value);
            const mpz_srcptr d2 = mpq_denref(p[2].value);
            const bool same_den = mpz_cmp(d0, d1) == 0 && mpz_cmp(d0, d2) == 0;
            const bool p_pow2 =
                !same_den && clip_mpz_is_pow2(d0) && clip_mpz_is_pow2(d1) && clip_mpz_is_pow2(d2);
            mp_bitcnt_t ps[3] = {0, 0, 0}, psm = 0;
            if (p_pow2) {
                ps[0] = mpz_scan1(d0, 0);
                ps[1] = mpz_scan1(d1, 0);
                ps[2] = mpz_scan1(d2, 0);
                psm = std::max({ps[0], ps[1], ps[2]});
            }
            for (int k = 0; k < 3; ++k) {
                mpz_mul(row[k], mpq_numref(p[k].value), mpq_denref(a[k].value));
                mpz_submul(row[k], mpq_numref(a[k].value), mpq_denref(p[k].value));
                if (!same_den && mpz_sgn(row[k]) != 0) {
                    if (p_pow2) {
                        mpz_mul_2exp(row[k], row[k], psm - ps[k]);
                    } else {
                        mpz_mul(
                            sc.tmp,
                            mpq_denref(p[(k + 1) % 3].value),
                            mpq_denref(p[(k + 2) % 3].value));
                        mpz_mul(row[k], row[k], sc.tmp);
                    }
                }
            }
        };
        fill_row(sc.u, b);
        fill_row(sc.v, c);
        fill_row(sc.w, d);
    }

    mpz_mul(sc.c0, sc.v[1], sc.w[2]);
    mpz_submul(sc.c0, sc.v[2], sc.w[1]);
    mpz_mul(sc.c1, sc.v[2], sc.w[0]);
    mpz_submul(sc.c1, sc.v[0], sc.w[2]);
    mpz_mul(sc.c2, sc.v[0], sc.w[1]);
    mpz_submul(sc.c2, sc.v[1], sc.w[0]);

    mpz_mul(sc.tot, sc.u[0], sc.c0);
    mpz_addmul(sc.tot, sc.u[1], sc.c1);
    mpz_addmul(sc.tot, sc.u[2], sc.c2);
    return mpz_sgn(sc.tot);
}

/// The generic direction ties are broken by: a polygon lying in a cutting plane is taken to the
/// side it would be on moved by an infinitesimal step along it -- one step for every plane, so
/// the choices agree (a piece goes to exactly one of two cells sharing the plane).
const QPoint& tie_direction(const int which)
{
    static const QPoint d0 = {{Rat(1.), Rat(0.5078125), Rat(0.2504882812500)}};
    static const QPoint d1 = {{Rat(0.3330078125), Rat(1.), Rat(0.7001953125)}};
    return which == 0 ? d0 : d1;
}

/// The part of polygon p where val >= 0 (val: a function affine on p, its values at p's
/// vertices): Sutherland-Hodgman on exact signs, a vertex on the line kept. All of p on the
/// line: all of it if tie > 0, none else. A vertex on a crossing edge is interpolated (b and x)
/// and named by `name`. Empty if nothing of positive area is left.
std::vector<PieceVertex> clip_half(
    const std::vector<PieceVertex>& p,
    const std::vector<Rat>& val,
    const int tie,
    const std::function<uint32_t(const PieceVertex&)>& name)
{
    const size_t n = p.size();
    bool pos = false, neg = false;
    for (const Rat& v : val) {
        pos = pos || v.get_sign() > 0;
        neg = neg || v.get_sign() < 0;
    }
    if (!pos && !neg) return tie > 0 ? p : std::vector<PieceVertex>{};
    if (!neg) return p;
    if (!pos) return {};
    std::vector<PieceVertex> out;
    for (size_t i = 0; i < n; ++i) {
        const size_t j = (i + 1) % n;
        const int si = val[i].get_sign(), sj = val[j].get_sign();
        if (si >= 0) out.push_back(p[i]);
        if ((si > 0 && sj < 0) || (si < 0 && sj > 0)) {
            const Rat tau = val[i] / (val[i] - val[j]);
            PieceVertex v;
            for (int c = 0; c < 4; ++c) v.b[c] = p[i].b[c] + tau * (p[j].b[c] - p[i].b[c]);
            for (int c = 0; c < 3; ++c) v.x[c] = p[i].x[c] + tau * (p[j].x[c] - p[i].x[c]);
            v.id = name(v);
            out.push_back(std::move(v));
        }
    }
    if (out.size() < 3) return {};
    return out;
}

/// Exact linear interpolation a + tau * (b - a) in integers with at most one canonicalization.
Rat lerp_q(const Rat& a, const Rat& b, const Rat& tau)
{
    if (mpq_equal(a.value, b.value)) return a;
    if (mpz_sgn(mpq_numref(tau.value)) == 0) return a;
    if (mpz_cmp(mpq_numref(tau.value), mpq_denref(tau.value)) == 0) return b;
    struct LerpScratch
    {
        mpz_t rem, t1, t2, bot;
        LerpScratch()
        {
            mpz_init(rem);
            mpz_init(t1);
            mpz_init(t2);
            mpz_init(bot);
        }
        ~LerpScratch()
        {
            mpz_clear(rem);
            mpz_clear(t1);
            mpz_clear(t2);
            mpz_clear(bot);
        }
    };
    thread_local LerpScratch sc;
    const mpz_srcptr na = mpq_numref(a.value), da = mpq_denref(a.value);
    const mpz_srcptr nb = mpq_numref(b.value), db = mpq_denref(b.value);
    const mpz_srcptr nt = mpq_numref(tau.value), dt = mpq_denref(tau.value);
    mpz_sub(sc.rem, dt, nt);
    mpz_mul(sc.t1, sc.rem, na);
    mpz_mul(sc.t1, sc.t1, db);
    mpz_mul(sc.t2, nt, nb);
    mpz_mul(sc.t2, sc.t2, da);
    mpz_add(sc.t1, sc.t1, sc.t2);
    if (mpz_sgn(sc.t1) == 0) return Rat(0.);
    mpz_mul(sc.bot, dt, da);
    mpz_mul(sc.bot, sc.bot, db);
    Rat out;
    mpz_set(mpq_numref(out.value), sc.t1);
    mpz_set(mpq_denref(out.value), sc.bot);
    mpq_canonicalize(out.value);
    return out;
}

void clip_point_to_mpz(const QPoint& p, mpz_t num[3], mpz_t den, mpz_t tmp)
{
    const mpz_srcptr d0 = mpq_denref(p[0].value);
    const mpz_srcptr d1 = mpq_denref(p[1].value);
    const mpz_srcptr d2 = mpq_denref(p[2].value);
    if (mpz_cmp(d0, d1) == 0 && mpz_cmp(d0, d2) == 0) {
        mpz_set(den, d0);
        for (int k = 0; k < 3; ++k) mpz_set(num[k], mpq_numref(p[k].value));
        return;
    }
    if (clip_mpz_is_pow2(d0) && clip_mpz_is_pow2(d1) && clip_mpz_is_pow2(d2)) {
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

/// Exact integer form of oriented plane sgn * det(a, b, c, x) >= 0:
///   K * Da * Dx * sgn * det(a, b, c, x) = Da * (N . nx) - Dx * C
/// where K = Da^2 * Db * Dc > 0, x = nx / Dx (Dx > 0), and a = na / Da (Da > 0).
struct ExactPlaneMpz
{
    mpz_t N[3];
    mpz_t C;
    mpz_t Da;
    int tie_sgn = 1;
    struct EvalScratch
    {
        mpz_t na[3], nb[3], nc[3], u[3], v[3], nx[3];
        mpz_t Db, Dc, num_i, Dx_i, num_j, Dx_j, dot, top, bot, tmp;
        EvalScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_init(na[k]);
                mpz_init(nb[k]);
                mpz_init(nc[k]);
                mpz_init(u[k]);
                mpz_init(v[k]);
                mpz_init(nx[k]);
            }
            mpz_init(Db);
            mpz_init(Dc);
            mpz_init(num_i);
            mpz_init(Dx_i);
            mpz_init(num_j);
            mpz_init(Dx_j);
            mpz_init(dot);
            mpz_init(top);
            mpz_init(bot);
            mpz_init(tmp);
        }
        ~EvalScratch()
        {
            for (int k = 0; k < 3; ++k) {
                mpz_clear(na[k]);
                mpz_clear(nb[k]);
                mpz_clear(nc[k]);
                mpz_clear(u[k]);
                mpz_clear(v[k]);
                mpz_clear(nx[k]);
            }
            mpz_clear(Db);
            mpz_clear(Dc);
            mpz_clear(num_i);
            mpz_clear(Dx_i);
            mpz_clear(num_j);
            mpz_clear(Dx_j);
            mpz_clear(dot);
            mpz_clear(top);
            mpz_clear(bot);
            mpz_clear(tmp);
        }
    };
    ExactPlaneMpz(const QPoint& a, const QPoint& b, const QPoint& c, const int sgn)
    {
        for (int k = 0; k < 3; ++k) mpz_init(N[k]);
        mpz_init(C);
        mpz_init(Da);
        thread_local EvalScratch sc;
        clip_point_to_mpz(a, sc.na, Da, sc.tmp);
        clip_point_to_mpz(b, sc.nb, sc.Db, sc.tmp);
        clip_point_to_mpz(c, sc.nc, sc.Dc, sc.tmp);
        for (int k = 0; k < 3; ++k) {
            mpz_mul(sc.u[k], Da, sc.nb[k]);
            mpz_submul(sc.u[k], sc.Db, sc.na[k]);
            mpz_mul(sc.v[k], Da, sc.nc[k]);
            mpz_submul(sc.v[k], sc.Dc, sc.na[k]);
        }
        mpz_mul(N[0], sc.u[1], sc.v[2]);
        mpz_submul(N[0], sc.u[2], sc.v[1]);
        mpz_mul(N[1], sc.u[2], sc.v[0]);
        mpz_submul(N[1], sc.u[0], sc.v[2]);
        mpz_mul(N[2], sc.u[0], sc.v[1]);
        mpz_submul(N[2], sc.u[1], sc.v[0]);
        if (sgn < 0) {
            for (int k = 0; k < 3; ++k) mpz_neg(N[k], N[k]);
        }
        mpz_mul(C, N[0], sc.na[0]);
        mpz_addmul(C, N[1], sc.na[1]);
        mpz_addmul(C, N[2], sc.na[2]);
        tie_sgn = 1;
        for (int w = 0; w < 2; ++w) {
            clip_point_to_mpz(tie_direction(w), sc.nx, sc.Dx_i, sc.tmp);
            mpz_mul(sc.dot, N[0], sc.nx[0]);
            mpz_addmul(sc.dot, N[1], sc.nx[1]);
            mpz_addmul(sc.dot, N[2], sc.nx[2]);
            const int ts = mpz_sgn(sc.dot);
            if (ts != 0) {
                tie_sgn = ts;
                break;
            }
        }
    }
    ~ExactPlaneMpz()
    {
        for (int k = 0; k < 3; ++k) mpz_clear(N[k]);
        mpz_clear(C);
        mpz_clear(Da);
    }
    void eval(const QPoint& x, mpz_t out_num, mpz_t out_Dx, EvalScratch& sc) const
    {
        clip_point_to_mpz(x, sc.nx, out_Dx, sc.tmp);
        mpz_mul(sc.dot, N[0], sc.nx[0]);
        mpz_addmul(sc.dot, N[1], sc.nx[1]);
        mpz_addmul(sc.dot, N[2], sc.nx[2]);
        mpz_mul(out_num, Da, sc.dot);
        mpz_submul(out_num, out_Dx, C);
    }
    int exact_sign(const QPoint& x) const
    {
        thread_local EvalScratch sc;
        eval(x, sc.num_i, sc.Dx_i, sc);
        return mpz_sgn(sc.num_i);
    }
    Rat crossing_tau(const QPoint& xi, const QPoint& xj) const
    {
        thread_local EvalScratch sc;
        eval(xi, sc.num_i, sc.Dx_i, sc);
        eval(xj, sc.num_j, sc.Dx_j, sc);
        mpz_mul(sc.top, sc.num_i, sc.Dx_j);
        mpz_mul(sc.bot, sc.num_j, sc.Dx_i);
        mpz_sub(sc.bot, sc.top, sc.bot);
        if (mpz_sgn(sc.bot) < 0) {
            mpz_neg(sc.top, sc.top);
            mpz_neg(sc.bot, sc.bot);
        }
        Rat tau;
        mpz_set(mpq_numref(tau.value), sc.top);
        mpz_set(mpq_denref(tau.value), sc.bot);
        mpq_canonicalize(tau.value);
        return tau;
    }
};

/// Precomputed oriented plane sgn * det(a, b, c, x) >= 0. Caller keeps `a, b, c` alive at fixed
/// addresses for the lifetime of this struct. Double filter is eager; DD and exact mpz are lazy.
struct ClipPlaneData
{
    const QPoint* a = nullptr;
    const QPoint* b = nullptr;
    const QPoint* c = nullptr;
    int sgn = 0;
    Eigen::Vector3d ad = Eigen::Vector3d::Zero();
    Eigen::Vector3d nrm = Eigen::Vector3d::Zero();
    double e1n = 0, e2n = 0, e12 = 0, Mabc = 0;
    mutable bool dd_ready = false;
    mutable bounded::Point add, bdd, cdd;
    mutable std::unique_ptr<ExactPlaneMpz> mpz;

    ClipPlaneData() = default;
    ClipPlaneData(const QPoint& a_, const QPoint& b_, const QPoint& c_, const int sgn_)
        : a(&a_)
        , b(&b_)
        , c(&c_)
        , sgn(sgn_)
    {
        constexpr double kSqrt3 = 1.7320508075688773;
        ad = to_d(a_);
        const Eigen::Vector3d bd = to_d(b_), cd = to_d(c_);
        const Eigen::Vector3d e1 = bd - ad, e2 = cd - ad;
        nrm = e1.cross(e2);
        e1n = kSqrt3 * e1.cwiseAbs().maxCoeff();
        e2n = kSqrt3 * e2.cwiseAbs().maxCoeff();
        e12 = e1n * e2n;
        Mabc = std::max(
            {ad.cwiseAbs().maxCoeff(), bd.cwiseAbs().maxCoeff(), cd.cwiseAbs().maxCoeff()});
    }
    void ensure_dd() const
    {
        if (!dd_ready) {
            add = bounded::of(*a);
            bdd = bounded::of(*b);
            cdd = bounded::of(*c);
            dd_ready = true;
        }
    }
    void ensure_mpz() const
    {
        if (!mpz) mpz = std::make_unique<ExactPlaneMpz>(*a, *b, *c, sgn);
    }
};

enum class ClipStatus { empty, unchanged, clipped };

/// Fast sound double-precision filter for the sign of pl.sgn * det(a, b, c, x). Returns +1/-1
/// only when strictly certified by the linear-in-|x| error bound; returns 0 otherwise.
inline int plane_side_double(const Eigen::Vector3d& xd, const ClipPlaneData& pl)
{
    constexpr double eps = std::numeric_limits<double>::epsilon();
    constexpr double kSqrt3 = 1.7320508075688773;
    const Eigen::Vector3d e3 = xd - pl.ad;
    const double e3n = kSqrt3 * e3.cwiseAbs().maxCoeff();
    const double Mx = xd.cwiseAbs().maxCoeff();
    const double err =
        24 * eps *
            (pl.e12 * (e3n + Mx + pl.Mabc) + pl.Mabc * (pl.e1n + pl.e2n + eps * pl.Mabc) * e3n) +
        1e-290;
    const double d = pl.sgn * e3.dot(pl.nrm);
    if (std::isfinite(d) && std::isfinite(err)) {
        if (d > err) return 1;
        if (d < -err) return -1;
    }
    return 0;
}

/// Clip convex polygon `p` against precomputed plane `pl`, writing into `out` only when clipped.
template <typename NameFn>
ClipStatus clip_plane_into(
    const std::vector<PieceVertex>& p,
    const ClipPlaneData& pl,
    const NameFn& name,
    std::vector<PieceVertex>& out)
{
    if (p.empty()) return ClipStatus::empty;
    const size_t n = p.size();
    int side_stack[32];
    std::vector<int> side_heap;
    int* side = side_stack;
    if (n > 32) {
        side_heap.resize(n);
        side = side_heap.data();
    }
    bool pos = false, neg = false;
    for (size_t i = 0; i < n; ++i) {
        int s = plane_side_double(p[i].approx(), pl);
        if (s == 0) {
            pl.ensure_dd();
            const int ds =
                bounded::orient(pl.add, pl.bdd, pl.cdd, bounded::of(p[i].x)).sign() * pl.sgn;
            if (ds != 0) {
                s = ds;
            } else {
                pl.ensure_mpz();
                s = pl.mpz->exact_sign(p[i].x);
            }
        }
        side[i] = s;
        pos = pos || s > 0;
        neg = neg || s < 0;
    }
    if (!pos && !neg) {
        pl.ensure_mpz();
        return pl.mpz->tie_sgn > 0 ? ClipStatus::unchanged : ClipStatus::empty;
    }
    if (!neg) return ClipStatus::unchanged;
    if (!pos) return ClipStatus::empty;
    pl.ensure_mpz();
    out.clear();
    out.reserve(n + 2);
    for (size_t i = 0; i < n; ++i) {
        const size_t j = (i + 1) % n;
        if (side[i] >= 0) out.push_back(p[i]);
        if ((side[i] > 0 && side[j] < 0) || (side[i] < 0 && side[j] > 0)) {
            const Rat tau = pl.mpz->crossing_tau(p[i].x, p[j].x);
            PieceVertex v;
            for (int c2 = 0; c2 < 4; ++c2) v.b[c2] = lerp_q(p[i].b[c2], p[j].b[c2], tau);
            for (int c2 = 0; c2 < 3; ++c2) v.x[c2] = lerp_q(p[i].x[c2], p[j].x[c2], tau);
            v.id = name(v);
            out.push_back(std::move(v));
        }
    }
    if (out.size() < 3) return ClipStatus::empty;
    return ClipStatus::clipped;
}

template <typename NameFn>
std::vector<PieceVertex>
clip_plane(const std::vector<PieceVertex>& p, const ClipPlaneData& pl, const NameFn& name)
{
    std::vector<PieceVertex> out;
    const ClipStatus st = clip_plane_into(p, pl, name, out);
    if (st == ClipStatus::empty) return {};
    if (st == ClipStatus::unchanged) return p;
    return out;
}

/// clip_half() by the half-space of points x with sgn * det(a, b, c, x) >= 0, ties broken by
/// tie_direction(). Uses double -> bounded DD -> GCD-free mpz plane filter before canonicalizing.
std::vector<PieceVertex> clip_plane(
    const std::vector<PieceVertex>& p,
    const QPoint& a,
    const QPoint& b,
    const QPoint& c,
    const int sgn,
    const std::function<uint32_t(const PieceVertex&)>& name)
{
    if (p.empty()) return p;
    const ClipPlaneData pl(a, b, c, sgn);
    return clip_plane(p, pl, name);
}

/// Precomputed four oriented face planes of a non-degenerate tet (q[0..3]). Caller keeps the four
/// QPoints alive at fixed addresses for the lifetime of this struct.
struct TetPlanes
{
    bool valid = false;
    std::array<ClipPlaneData, 4> face;
    TetPlanes() = default;
    explicit TetPlanes(const std::array<const QPoint*, 4>& q)
    {
        const int o = exact_det_sign(*q[0], *q[1], *q[2], *q[3]);
        if (o == 0) return;
        valid = true;
        for (int k = 0; k < 4; ++k) {
            std::array<const QPoint*, 3> f;
            int m = 0;
            for (int c = 0; c < 4; ++c) {
                if (c != k) f[m++] = q[c];
            }
            const int s = (k % 2 == 0) ? -o : o;
            face[k] = ClipPlaneData(*f[0], *f[1], *f[2], s);
        }
    }
};

/// The part of p in the precomputed closed tet `tp`, avoiding copies on rejection or no-op faces.
template <typename NameFn>
std::vector<PieceVertex>
clip_tet(const std::vector<PieceVertex>& p, const TetPlanes& tp, const NameFn& name)
{
    if (!tp.valid || p.empty()) return {};
    uint8_t skip_mask = 0;
    for (int k = 0; k < 4; ++k) {
        bool all_neg = true, all_pos = true;
        for (const auto& v : p) {
            const int s = plane_side_double(v.approx(), tp.face[k]);
            if (s >= 0) all_neg = false;
            if (s <= 0) all_pos = false;
            if (!all_neg && !all_pos) break;
        }
        if (all_neg) return {};
        if (all_pos) skip_mask |= uint8_t(1u << k);
    }
    if (skip_mask == 0xFu) return p;
    const std::vector<PieceVertex>* cur = &p;
    std::vector<PieceVertex> buf[2];
    int bi = 0;
    for (int k = 0; k < 4; ++k) {
        if (skip_mask & uint8_t(1u << k)) continue;
        const ClipStatus st = clip_plane_into(*cur, tp.face[k], name, buf[bi]);
        if (st == ClipStatus::empty) return {};
        if (st == ClipStatus::clipped) {
            cur = &buf[bi];
            bi ^= 1;
        }
    }
    if (cur == &p) return p;
    return std::move(buf[bi ^ 1]);
}

/// Whether p has positive-area intersection with the closed tet `tp` (zero-copy on rejection).
bool clip_tet_nonempty(const std::vector<PieceVertex>& p, const TetPlanes& tp)
{
    if (!tp.valid || p.empty()) return false;
    uint8_t skip_mask = 0;
    for (int k = 0; k < 4; ++k) {
        bool all_neg = true, all_pos = true;
        for (const auto& v : p) {
            const int s = plane_side_double(v.approx(), tp.face[k]);
            if (s >= 0) all_neg = false;
            if (s <= 0) all_pos = false;
            if (!all_neg && !all_pos) break;
        }
        if (all_neg) return false;
        if (all_pos) skip_mask |= uint8_t(1u << k);
    }
    if (skip_mask == 0xFu) return true;
    static const auto no_name = [](const PieceVertex&) { return uint32_t(0); };
    const std::vector<PieceVertex>* cur = &p;
    std::vector<PieceVertex> buf[2];
    int bi = 0;
    for (int k = 0; k < 4; ++k) {
        if (skip_mask & uint8_t(1u << k)) continue;
        const ClipStatus st = clip_plane_into(*cur, tp.face[k], no_name, buf[bi]);
        if (st == ClipStatus::empty) return false;
        if (st == ClipStatus::clipped) {
            cur = &buf[bi];
            bi ^= 1;
        }
    }
    return true;
}

/// The part of p in the closed tet (a, b, c, d) (either way round), ties broken as clip_plane.
std::vector<PieceVertex> clip_tet(
    const std::vector<PieceVertex>& p,
    const std::array<const QPoint*, 4>& q,
    const std::function<uint32_t(const PieceVertex&)>& name)
{
    if (p.empty()) return {};
    const TetPlanes tp(q);
    return clip_tet(p, tp, name);
}

/// The bounding box of a polygon's vertices' roundings.
std::pair<Eigen::Vector3d, Eigen::Vector3d> box_of(const std::vector<PieceVertex>& p)
{
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()),
                    hi = -lo;
    for (const auto& v : p) {
        const Eigen::Vector3d& d = v.approx();
        lo = lo.cwiseMin(d);
        hi = hi.cwiseMax(d);
    }
    return {lo, hi};
}

bool boxes_meet(
    const std::pair<Eigen::Vector3d, Eigen::Vector3d>& a,
    const std::pair<Eigen::Vector3d, Eigen::Vector3d>& b)
{
    // padded by a rounding of the coordinates: a filter only
    const double pad = std::max(
                           {a.first.cwiseAbs().maxCoeff(),
                            a.second.cwiseAbs().maxCoeff(),
                            b.first.cwiseAbs().maxCoeff(),
                            b.second.cwiseAbs().maxCoeff()}) *
                       0x1p-40;
    return !(
        (a.second.array() < b.first.array() - pad).any() ||
        (b.second.array() < a.first.array() - pad).any());
}

std::vector<std::array<uint32_t, 3>> triangulate_convex(
    std::vector<uint32_t> v,
    const std::vector<QPoint>& pos,
    size_t* degenerate = nullptr,
    size_t* fan_fallback = nullptr);
