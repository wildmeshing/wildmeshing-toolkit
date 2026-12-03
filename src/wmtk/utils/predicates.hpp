#pragma once

#include <Eigen/Core>

#include <type_traits>

namespace wmtk {
class dd;
}

namespace wmtk::utils::predicates {

/**
 * @brief Sign of an exact geometric predicate.
 *
 * Deliberately the same shape and the same values as igl::predicates::Orientation, which
 * this replaced: the call sites were written against that enum, and comparing against
 * POSITIVE / COLLINEAR / COPLANAR reads the same either way.
 */
enum class Orientation {
    POSITIVE = 1,
    INSIDE = 1,
    NEGATIVE = -1,
    OUTSIDE = -1,
    COLLINEAR = 0,
    COPLANAR = 0,
    COCIRCULAR = 0,
    COSPHERICAL = 0,
    DEGENERATE = 0
};

namespace detail {

/**
 * @brief The exact backend, behind a plain-double interface.
 *
 * Declared here and defined in predicates.cpp rather than included. This used to be forced:
 * VolumeRemesher wrapped NFG in `namespace vol_rem { #include <numerics.h> }`, so whichever
 * party included the header first captured it into its namespace. Upstream now puts NFG and
 * Indirect_Predicates in their own namespaces and VolumeRemesher includes them unwrapped, so
 * that conflict is gone.
 *
 * The include stays in a single .cpp anyway: it keeps a heavy header out of every translation
 * unit, and leaves the backend swappable in one place. It costs the inlining of the predicate
 * call: measured at 0.54 ns per call, about 16% of the predicate's own cost but far below
 * run-to-run noise on any real workload, so it is not worth trading the isolation for.
 *
 * These return -1 / 0 / +1 in the convention the wrappers below document.
 */
int orient2d_sign(double ax, double ay, double bx, double by, double cx, double cy);
int orient3d_sign(
    double ax,
    double ay,
    double az,
    double bx,
    double by,
    double bz,
    double cx,
    double cy,
    double cz,
    double dx,
    double dy,
    double dz);
int orient2d_dd_sign(
    const dd& ax,
    const dd& ay,
    const dd& bx,
    const dd& by,
    const dd& cx,
    const dd& cy);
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
    const dd& dz);

inline Orientation from_sign(const int s)
{
    return s > 0 ? Orientation::POSITIVE : (s < 0 ? Orientation::NEGATIVE : Orientation::COLLINEAR);
}

} // namespace detail

/**
 * @brief No-op, kept so call sites that initialized the old backend still compile.
 *
 * Shewchuk's predicates compute their error bounds once at start-up; the current backend
 * carries its filter constants as literals and needs nothing. Left as an empty inline rather
 * than deleted, so that a future backend which does need initialization has somewhere to put
 * it and the call sites do not have to be found again.
 */
inline void exactinit() {}

/**
 * @brief Exact orientation of three 2D points: POSITIVE when counter-clockwise.
 *
 * The backend and Shewchuk agree here, sign for sign. Verified over 400k mixed
 * random/integer/degenerate triples: 400000 identical, 0 flipped, 5329 of them degenerate.
 */
template <typename D0, typename D1, typename D2>
inline Orientation orient2d(
    const Eigen::MatrixBase<D0>& a,
    const Eigen::MatrixBase<D1>& b,
    const Eigen::MatrixBase<D2>& c)
{
    if constexpr (
        std::is_same_v<typename D0::Scalar, dd> || std::is_same_v<typename D1::Scalar, dd> ||
        std::is_same_v<typename D2::Scalar, dd>) {
        return detail::from_sign(
            detail::orient2d_dd_sign(dd(a[0]), dd(a[1]), dd(b[0]), dd(b[1]), dd(c[0]), dd(c[1])));
    } else {
        return detail::from_sign(detail::orient2d_sign(a[0], a[1], b[0], b[1], c[0], c[1]));
    }
}

/**
 * @brief Exact orientation of four 3D points, in Shewchuk's convention.
 *
 * The two libraries disagree on the sign here, because they take the determinant of
 * different differences: Shewchuk uses det[a-d; b-d; c-d], the backend det[b-a; c-a; d-a],
 * and those are opposite. Measured over 400k mixed quadruples: 399197 flipped, and the 803
 * that matched were exactly the 803 degenerate ones, where the sign cannot tell them apart.
 *
 * Getting this wrong inverts every tet-orientation test in the toolkit while still passing
 * anything that only asks about degeneracy, so the correction lives in one place --
 * orient3d_sign -- rather than at the call sites.
 */
template <typename D0, typename D1, typename D2, typename D3>
inline Orientation orient3d(
    const Eigen::MatrixBase<D0>& a,
    const Eigen::MatrixBase<D1>& b,
    const Eigen::MatrixBase<D2>& c,
    const Eigen::MatrixBase<D3>& d)
{
    if constexpr (
        std::is_same_v<typename D0::Scalar, dd> || std::is_same_v<typename D1::Scalar, dd> ||
        std::is_same_v<typename D2::Scalar, dd> || std::is_same_v<typename D3::Scalar, dd>) {
        return detail::from_sign(
            detail::orient3d_dd_sign(
                dd(a[0]),
                dd(a[1]),
                dd(a[2]),
                dd(b[0]),
                dd(b[1]),
                dd(b[2]),
                dd(c[0]),
                dd(c[1]),
                dd(c[2]),
                dd(d[0]),
                dd(d[1]),
                dd(d[2])));
    } else {
        return detail::from_sign(
            detail::orient3d_sign(
                a[0],
                a[1],
                a[2],
                b[0],
                b[1],
                b[2],
                c[0],
                c[1],
                c[2],
                d[0],
                d[1],
                d[2]));
    }
}

/**
 * @brief Check if three vertices are collinear using exact predicates.
 */
template <typename D0, typename D1, typename D2>
inline bool is_degenerate(
    const Eigen::MatrixBase<D0>& v0,
    const Eigen::MatrixBase<D1>& v1,
    const Eigen::MatrixBase<D2>& v2)
{
    if constexpr (Eigen::MatrixBase<D0>::RowsAtCompileTime == 3) {
        // Three points in 3D are collinear only if they are collinear in all three
        // coordinate-plane projections; any one projection can flatten a real triangle.
        using S = std::conditional_t<
            std::is_same_v<typename D0::Scalar, dd> || std::is_same_v<typename D1::Scalar, dd> ||
                std::is_same_v<typename D2::Scalar, dd>,
            dd,
            double>;
        for (int dim = 0; dim < 3; ++dim) {
            const Eigen::Matrix<S, 2, 1> p0{
                static_cast<S>(v0[dim]),
                static_cast<S>(v0[(dim + 1) % 3])};
            const Eigen::Matrix<S, 2, 1> p1{
                static_cast<S>(v1[dim]),
                static_cast<S>(v1[(dim + 1) % 3])};
            const Eigen::Matrix<S, 2, 1> p2{
                static_cast<S>(v2[dim]),
                static_cast<S>(v2[(dim + 1) % 3])};
            if (orient2d(p0, p1, p2) != Orientation::COLLINEAR) {
                return false;
            }
        }
        return true;
    } else {
        return orient2d(v0, v1, v2) == Orientation::COLLINEAR;
    }
}

/**
 * @brief Check if four vertices in 3D are coplanar using exact predicates.
 */
template <typename D0, typename D1, typename D2, typename D3>
inline bool is_degenerate(
    const Eigen::MatrixBase<D0>& v0,
    const Eigen::MatrixBase<D1>& v1,
    const Eigen::MatrixBase<D2>& v2,
    const Eigen::MatrixBase<D3>& v3)
{
    return orient3d(v0, v1, v2, v3) == Orientation::COPLANAR;
}

/**
 * @brief Whether the triangle (a, b, c) faces along n, exactly: n . ((b - a) x (c - a)) > 0.
 *
 * orient3d of the triangle and a point below it along n. Only that point is rounded, so n tilts
 * by a rounding error -- harmless, n being a direction an operation chose -- and a flat triangle
 * stays flat whatever n is. n is scaled to the coordinates to keep that error relative.
 */
inline bool faces_along(
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& n)
{
    const Eigen::Vector3d below = a - (1 + a.lpNorm<Eigen::Infinity>()) * n.normalized();
    return orient3d(a, b, c, below) == Orientation::POSITIVE;
}

} // namespace wmtk::utils::predicates
