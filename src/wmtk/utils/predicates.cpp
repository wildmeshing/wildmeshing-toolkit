#include <wmtk/utils/dd.hpp>
#include <wmtk/utils/predicates.hpp>

// The exact-predicate backend, and the ONLY place in the toolkit that names it. Everything
// goes through the wrappers in the header, so changing backend again is a change to this
// file alone rather than to the call sites.
//
// Marco Attene's Indirect_Predicates, fetched and pinned -- at the same commit -- by both
// VolumeRemesher and fast-envelope. orient2d/orient3d here are the direct (non-indirect) predicates: a semi-static double
// filter first, falling back to exact expansion arithmetic only when the filter cannot
// decide the sign.
#include <implicit_point.h>
#include <numerics.h>

#include <cmath>

namespace wmtk::utils::predicates::detail {

namespace {

using E = NFG::expansionObject;

inline int dd_to_exp(const dd& x, double out[2])
{
    const dd n = dd::sum(x.hi, x.lo);
    if (n.lo == 0.0) {
        out[0] = n.hi;
        return 1;
    }
    out[0] = n.lo;
    out[1] = n.hi;
    return 2;
}

inline int diff_dd_exp(const dd& a, const dd& b, double out[4])
{
    double ea[2], eb[2];
    const int la = dd_to_exp(a, ea);
    const int lb = dd_to_exp(b, eb);
    return E::Gen_Diff(la, ea, lb, eb, out);
}

inline int exp_sign(const int len, const double* e)
{
    if (len <= 0) return 0;
    const double ms = e[len - 1];
    return (ms > 0.0) - (ms < 0.0);
}

} // namespace

int orient2d_sign(
    const double ax,
    const double ay,
    const double bx,
    const double by,
    const double cx,
    const double cy)
{
    return ::orient2d(ax, ay, bx, by, cx, cy);
}

int orient3d_sign(
    const double ax,
    const double ay,
    const double az,
    const double bx,
    const double by,
    const double bz,
    const double cx,
    const double cy,
    const double cz,
    const double dx,
    const double dy,
    const double dz)
{
    // Negated: the backend orients det[b-a; c-a; d-a] where Shewchuk orients
    // det[a-d; b-d; c-d], and the two are opposite. See the note on orient3d() in the header
    // for the measurement.
    return -::orient3d(ax, ay, az, bx, by, bz, cx, cy, cz, dx, dy, dz);
}

int orient2d_dd_sign(
    const dd& ax,
    const dd& ay,
    const dd& bx,
    const dd& by,
    const dd& cx,
    const dd& cy)
{
    // Fast double-double filter: each dd op has relative error <= 4 u^2 (~5e-32).
    // 1e-28 gives >1000x headroom; 1e-280 guards against subnormal loss of low bits.
    const dd adx = ax - cx, ady = ay - cy;
    const dd bdx = bx - cx, bdy = by - cy;
    const dd detleft = adx * bdy;
    const dd detright = ady * bdx;
    const dd det = detleft - detright;
    const double perm = std::abs(detleft.hi) + std::abs(detright.hi);
    if (std::isfinite(perm) && std::isfinite(det.hi) &&
        std::abs(det.hi) > 1e-28 * perm + 1e-280) {
        return (det.hi > 0.0) - (det.hi < 0.0);
    }

    // Exact expansion arithmetic on stack buffers (no NFG thread pool touched).
    double e_adx[4], e_ady[4], e_bdx[4], e_bdy[4];
    const int l_adx = diff_dd_exp(ax, cx, e_adx);
    const int l_ady = diff_dd_exp(ay, cy, e_ady);
    const int l_bdx = diff_dd_exp(bx, cx, e_bdx);
    const int l_bdy = diff_dd_exp(by, cy, e_bdy);

    double left[32], right[32], res[64];
    const int l_left = E::Gen_Product(l_adx, e_adx, l_bdy, e_bdy, left);
    const int l_right = E::Gen_Product(l_ady, e_ady, l_bdx, e_bdx, right);
    const int l_res = E::Gen_Diff(l_left, left, l_right, right, res);
    return exp_sign(l_res, res);
}

int orient3d_dd_sign(
    const dd& ax,
    const dd& ay,
    const dd& az,
    const dd& bx,
    const dd& by,
    const dd& bz,
    const dd& cx,
    const dd& cy,
    const dd& cz,
    const dd& dx,
    const dd& dy,
    const dd& dz)
{
    // Shewchuk's convention: det[a - d; b - d; c - d].
    const dd adx = ax - dx, ady = ay - dy, adz = az - dz;
    const dd bdx = bx - dx, bdy = by - dy, bdz = bz - dz;
    const dd cdx = cx - dx, cdy = cy - dy, cdz = cz - dz;

    const dd bdy_cdz = bdy * cdz, bdz_cdy = bdz * cdy;
    const dd bdz_cdx = bdz * cdx, bdx_cdz = bdx * cdz;
    const dd bdx_cdy = bdx * cdy, bdy_cdx = bdy * cdx;

    const dd det = adx * (bdy_cdz - bdz_cdy) + ady * (bdz_cdx - bdx_cdz) +
                   adz * (bdx_cdy - bdy_cdx);
    const double perm = std::abs(adx.hi) * (std::abs(bdy_cdz.hi) + std::abs(bdz_cdy.hi)) +
                        std::abs(ady.hi) * (std::abs(bdz_cdx.hi) + std::abs(bdx_cdz.hi)) +
                        std::abs(adz.hi) * (std::abs(bdx_cdy.hi) + std::abs(bdy_cdx.hi));
    if (std::isfinite(perm) && std::isfinite(det.hi) &&
        std::abs(det.hi) > 1e-27 * perm + 1e-270) {
        return (det.hi > 0.0) - (det.hi < 0.0);
    }

    // Exact expansion arithmetic on stack buffers (no NFG thread pool touched).
    double e_adx[4], e_ady[4], e_adz[4];
    double e_bdx[4], e_bdy[4], e_bdz[4];
    double e_cdx[4], e_cdy[4], e_cdz[4];
    const int l_adx = diff_dd_exp(ax, dx, e_adx);
    const int l_ady = diff_dd_exp(ay, dy, e_ady);
    const int l_adz = diff_dd_exp(az, dz, e_adz);
    const int l_bdx = diff_dd_exp(bx, dx, e_bdx);
    const int l_bdy = diff_dd_exp(by, dy, e_bdy);
    const int l_bdz = diff_dd_exp(bz, dz, e_bdz);
    const int l_cdx = diff_dd_exp(cx, dx, e_cdx);
    const int l_cdy = diff_dd_exp(cy, dy, e_cdy);
    const int l_cdz = diff_dd_exp(cz, dz, e_cdz);

    double u0[32], u1[32], bc_yz[64], bc_zx[64], bc_xy[64];
    int lu0 = E::Gen_Product(l_bdy, e_bdy, l_cdz, e_cdz, u0);
    int lu1 = E::Gen_Product(l_bdz, e_bdz, l_cdy, e_cdy, u1);
    const int l_yz = E::Gen_Diff(lu0, u0, lu1, u1, bc_yz);

    lu0 = E::Gen_Product(l_bdz, e_bdz, l_cdx, e_cdx, u0);
    lu1 = E::Gen_Product(l_bdx, e_bdx, l_cdz, e_cdz, u1);
    const int l_zx = E::Gen_Diff(lu0, u0, lu1, u1, bc_zx);

    lu0 = E::Gen_Product(l_bdx, e_bdx, l_cdy, e_cdy, u0);
    lu1 = E::Gen_Product(l_bdy, e_bdy, l_cdx, e_cdx, u1);
    const int l_xy = E::Gen_Diff(lu0, u0, lu1, u1, bc_xy);

    double p0[512], p1[512], p2[512], p01[1024], res[1536];
    const int l_p0 = E::Gen_Product(l_adx, e_adx, l_yz, bc_yz, p0);
    const int l_p1 = E::Gen_Product(l_ady, e_ady, l_zx, bc_zx, p1);
    const int l_p2 = E::Gen_Product(l_adz, e_adz, l_xy, bc_xy, p2);
    const int l_p01 = E::Gen_Sum(l_p0, p0, l_p1, p1, p01);
    const int l_res = E::Gen_Sum(l_p01, p01, l_p2, p2, res);
    return exp_sign(l_res, res);
}

} // namespace wmtk::utils::predicates::detail
