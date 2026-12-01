#pragma once

// A double-double number: an unevaluated sum hi + lo of two doubles with |lo| <= ulp(hi) / 2,
// about 106 bits. The algorithms are the double-word ones of Joldes, Muller and Popescu, "Tight
// and rigorous error bounds for basic building blocks of double-word arithmetic" (ACM TOMS
// 2017), which have proven relative error bounds (u = 2^-53):
//   +, -  AccurateDWPlusDW (Alg. 6)   3u^2 + 13u^3
//   *     DWTimesDW3 with FMA (Alg. 12) 4u^2
//   /     DWDivDW2 (Alg. 17)         15u^2 + 56u^3
//   * double  DWTimesFP3 (Alg. 9)    2u^2
//   sqrt  one Newton step from the double square root, about 3u^2 (not in the paper).
// Shaped after Kairn's Expansion<double, 2>, so it can be swapped for it once Kairn has
// division and square roots and a C++17 header.
//
// Every product of two doubles whose error is needed goes through std::fma, which is correctly
// rounded on every platform. The error-free transformations break if the compiler contracts a
// product and a sum into an fma of its own: code using this header is to be built with
// -ffp-contract=off (the tracking component is; see its CMakeLists.txt). No pragma does it here:
// one at file scope would change every file that includes the header.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <limits>
#include <ostream>

namespace wmtk {

class dd
{
public:
    double hi = 0, lo = 0;

    constexpr dd() = default;
    /// A double, exactly.
    constexpr dd(const double x)
        : hi(x)
        , lo(0)
    {}
    /// hi + lo, which need not be normalised: it is.
    static dd sum(const double a, const double b) { return two_sum(a, b); }
    /// hi + lo as they are; |lo| <= ulp(hi) / 2 must hold.
    static constexpr dd raw(const double hi, const double lo)
    {
        dd r;
        r.hi = hi;
        r.lo = lo;
        return r;
    }

    explicit operator double() const { return hi + lo; }
    double to_double() const { return hi + lo; }

    // --- error-free transformations ---------------------------------------------------------

    /// a + b = s + e exactly (Knuth).
    static dd two_sum(const double a, const double b)
    {
        const double s = a + b;
        const double bb = s - a;
        const double e = (a - (s - bb)) + (b - bb);
        return raw(s, e);
    }
    /// a + b = s + e exactly, given |a| >= |b| or a = 0 (Dekker).
    static dd fast_two_sum(const double a, const double b)
    {
        const double s = a + b;
        const double e = b - (s - a);
        return raw(s, e);
    }
    /// a b = p + e exactly.
    static dd two_prod(const double a, const double b)
    {
        const double p = a * b;
        const double e = std::fma(a, b, -p);
        return raw(p, e);
    }

    // --- arithmetic ------------------------------------------------------------------------

    friend dd operator+(const dd& x, const dd& y)
    {
        const dd s = two_sum(x.hi, y.hi);
        const dd t = two_sum(x.lo, y.lo);
        const double c = s.lo + t.hi;
        const dd v = fast_two_sum(s.hi, c);
        const double w = t.lo + v.lo;
        return fast_two_sum(v.hi, w);
    }
    friend dd operator-(const dd& x) { return raw(-x.hi, -x.lo); }
    friend dd operator-(const dd& x, const dd& y) { return x + (-y); }
    friend dd operator*(const dd& x, const dd& y)
    {
        const dd c = two_prod(x.hi, y.hi);
        const double tl0 = x.lo * y.lo;
        const double tl1 = std::fma(x.hi, y.lo, tl0);
        const double cl2 = std::fma(x.lo, y.hi, tl1);
        const double cl3 = c.lo + cl2;
        return fast_two_sum(c.hi, cl3);
    }
    /// x times a double.
    static dd times(const dd& x, const double y)
    {
        const dd c = two_prod(x.hi, y);
        const double cl3 = std::fma(x.lo, y, c.lo);
        return fast_two_sum(c.hi, cl3);
    }
    friend dd operator/(const dd& x, const dd& y)
    {
        const double th = x.hi / y.hi;
        const dd r = times(y, th);
        const double pi_h = x.hi - r.hi; // exact (Sterbenz)
        const double delta_l = x.lo - r.lo;
        const double delta = pi_h + delta_l;
        const double tl = delta / y.hi;
        return fast_two_sum(th, tl);
    }

    dd& operator+=(const dd& y) { return *this = *this + y; }
    dd& operator-=(const dd& y) { return *this = *this - y; }
    dd& operator*=(const dd& y) { return *this = *this * y; }
    dd& operator/=(const dd& y) { return *this = *this / y; }

    // --- comparisons: by value; hi + lo is normalised, so hi decides unless equal ------------

    friend bool operator==(const dd& a, const dd& b) { return a.hi == b.hi && a.lo == b.lo; }
    friend bool operator!=(const dd& a, const dd& b) { return !(a == b); }
    friend bool operator<(const dd& a, const dd& b)
    {
        return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo);
    }
    friend bool operator>(const dd& a, const dd& b) { return b < a; }
    // Not !(b < a): false, as for doubles, when either is not a number.
    friend bool operator<=(const dd& a, const dd& b)
    {
        return a.hi < b.hi || (a.hi == b.hi && a.lo <= b.lo);
    }
    friend bool operator>=(const dd& a, const dd& b) { return b <= a; }
};

inline dd abs(const dd& x)
{
    return x.hi < 0 || (x.hi == 0 && x.lo < 0) ? -x : x;
}
inline dd sqrt(const dd& x)
{
    if (!(x.hi > 0)) return dd(x.hi == 0 ? 0. : std::numeric_limits<double>::quiet_NaN());
    const double s = std::sqrt(x.hi);
    // x - s^2, exactly to the first order: (x.hi - p) is exact, as s^2 is within an ulp of x.hi.
    const dd p = dd::two_prod(s, s);
    const double r = ((x.hi - p.hi) - p.lo) + x.lo;
    return dd::fast_two_sum(s, r / (2 * s));
}
inline bool isfinite(const dd& x)
{
    return std::isfinite(x.hi) && std::isfinite(x.lo);
}
inline bool isnan(const dd& x)
{
    return std::isnan(x.hi) || std::isnan(x.lo);
}
inline bool isinf(const dd& x)
{
    return std::isinf(x.hi);
}
inline dd ldexp(const dd& x, const int e)
{
    return dd::raw(std::ldexp(x.hi, e), std::ldexp(x.lo, e));
}
inline dd copysign(const dd& x, const dd& s)
{
    return std::signbit(x.hi) != std::signbit(s.hi) ? -x : x;
}
inline dd min(const dd& a, const dd& b)
{
    return b < a ? b : a;
}
inline dd max(const dd& a, const dd& b)
{
    return a < b ? b : a;
}
inline int sign(const dd& x)
{
    return (x.hi > 0) - (x.hi < 0);
}
// For Eigen.
inline const dd& conj(const dd& x)
{
    return x;
}
inline const dd& real(const dd& x)
{
    return x;
}
inline dd imag(const dd&)
{
    return dd(0.);
}
inline dd abs2(const dd& x)
{
    return x * x;
}

inline std::ostream& operator<<(std::ostream& os, const dd& x)
{
    return os << x.hi << (x.lo < 0 ? " - " : " + ") << std::abs(x.lo);
}

} // namespace wmtk

namespace Eigen {
template <>
struct NumTraits<wmtk::dd> : GenericNumTraits<wmtk::dd>
{
    using Real = wmtk::dd;
    using NonInteger = wmtk::dd;
    using Literal = wmtk::dd;
    using Nested = wmtk::dd;
    enum {
        IsComplex = 0,
        IsInteger = 0,
        IsSigned = 1,
        RequireInitialization = 1,
        ReadCost = 2,
        AddCost = 20,
        MulCost = 10
    };
    static inline Real epsilon() { return wmtk::dd(std::ldexp(1., -104)); }
    static inline Real dummy_precision() { return wmtk::dd(1e-28); }
    static inline Real highest() { return wmtk::dd(std::numeric_limits<double>::max()); }
    static inline Real lowest() { return wmtk::dd(-std::numeric_limits<double>::max()); }
    static inline int digits10() { return 31; }
    static inline int digits() { return 106; }
};
} // namespace Eigen

namespace wmtk {

/// Vectors of double-doubles.
using Vector2dd = Eigen::Matrix<dd, 2, 1>;
using Vector3dd = Eigen::Matrix<dd, 3, 1>;
using Matrix3dd = Eigen::Matrix<dd, 3, 3>;

/// hi + lo componentwise.
inline Vector3dd to_dd(const Eigen::Vector3d& hi, const Eigen::Vector3d& lo)
{
    return Vector3dd(dd::sum(hi[0], lo[0]), dd::sum(hi[1], lo[1]), dd::sum(hi[2], lo[2]));
}
inline Vector3dd to_dd(const Eigen::Vector3d& hi)
{
    return Vector3dd(dd(hi[0]), dd(hi[1]), dd(hi[2]));
}
inline Eigen::Vector3d hi_of(const Vector3dd& v)
{
    return {v[0].hi, v[1].hi, v[2].hi};
}
inline Eigen::Vector3d lo_of(const Vector3dd& v)
{
    return {v[0].lo, v[1].lo, v[2].lo};
}
inline Eigen::Vector3d to_double(const Vector3dd& v)
{
    return {v[0].to_double(), v[1].to_double(), v[2].to_double()};
}

} // namespace wmtk
