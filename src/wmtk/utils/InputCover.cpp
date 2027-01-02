#include "InputCover.hpp"

#include <Eigen/Geometry>

#include <limits>

namespace wmtk::utils {

namespace {

constexpr double inf = std::numeric_limits<double>::infinity();

template <typename Vec>
double segment_distance2(const Vec& p, const Vec& a, const Vec& b)
{
    const Vec d = b - a;
    const double l2 = d.squaredNorm();
    const double t = l2 > 0 ? std::clamp((p - a).dot(d) / l2, 0., 1.) : 0.;
    return (a + t * d - p).squaredNorm();
}

/// An interval of t, cut down constraint by constraint.
struct Range
{
    double lo = -inf, hi = inf;
    void empty() { lo = inf, hi = -inf; }
    /// min <= from + t * step <= max
    void clip(const double from, const double step, const double min, const double max)
    {
        if (step == 0) {
            if (from < min || from > max) empty();
            return;
        }
        const double t = (min - from) / step, v = (max - from) / step;
        lo = std::max(lo, std::min(t, v));
        hi = std::min(hi, std::max(t, v));
    }
    /// |w + t d|^2 <= r2
    template <typename Vec>
    void ball(const Vec& w, const Vec& d, const double r2)
    {
        const double a = d.squaredNorm(), b = w.dot(d), c = w.squaredNorm() - r2;
        if (a == 0) {
            if (c > 0) empty();
            return;
        }
        const double disc = b * b - a * c;
        if (disc < 0) {
            empty();
            return;
        }
        const double r = std::sqrt(disc);
        lo = std::max(lo, (-b - r) / a);
        hi = std::min(hi, (-b + r) / a);
    }
};

/// The hull of the intervals added.
struct Hull
{
    double lo = inf, hi = -inf;
    void add(const Range& r)
    {
        if (r.lo > r.hi) return;
        lo = std::min(lo, r.lo);
        hi = std::max(hi, r.hi);
    }
};

/// The line p + t d within eps of the segment (a, b): the balls at its ends and the band between.
template <typename Vec>
void add_segment(Hull& h, const Vec& p, const Vec& d, const Vec& a, const Vec& b, const double eps)
{
    const double r2 = eps * eps;
    for (const Vec& c : {a, b}) {
        Range r;
        r.ball(Vec(p - c), d, r2);
        h.add(r);
    }
    const double l = (b - a).norm();
    if (l == 0) return;
    const Vec u = (b - a) / l, w = p - a;
    Range r;
    r.clip(w.dot(u), d.dot(u), 0, l);
    r.ball(Vec(w - w.dot(u) * u), Vec(d - d.dot(u) * u), r2);
    h.add(r);
}

} // namespace

template <>
double InputCover<2>::distance2(const Vec& p, const Holder& s)
{
    return segment_distance2(p, s[0], s[1]);
}

template <>
double InputCover<3>::distance2(const Vec& p, const Holder& s)
{
    const Vec n = (s[1] - s[0]).cross(s[2] - s[0]);
    const double n2 = n.squaredNorm();
    if (n2 > 0) {
        bool inside = true;
        for (int i = 0; i < 3 && inside; ++i)
            inside = (s[(i + 1) % 3] - s[i]).cross(p - s[i]).dot(n) >= 0;
        if (inside) {
            const double h = n.dot(p - s[0]);
            return h * h / n2;
        }
    }
    return std::min(
        {segment_distance2(p, s[0], s[1]),
         segment_distance2(p, s[1], s[2]),
         segment_distance2(p, s[2], s[0])});
}

// What is within eps of a holder is convex, and the union of parts a line meets each in an
// interval: the line's is the hull of those.

template <>
std::pair<double, double> InputCover<2>::within(const uint32_t i, const Holder& s) const
{
    const auto& [p, q] = m_input[i];
    Hull h;
    add_segment<Vec>(h, p, q - p, s[0], s[1], m_eps);
    return {std::max(h.lo, 0.), std::min(h.hi, 1.)};
}

template <>
std::pair<double, double> InputCover<3>::within(const uint32_t i, const Holder& s) const
{
    const auto& [p, q] = m_input[i];
    const Vec d = q - p;
    // Apart by a box first: most of a star is.
    for (int k = 0; k < 3; ++k) {
        const auto [lo, hi] = std::minmax({s[0][k], s[1][k], s[2][k]});
        if (std::max(p[k], q[k]) < lo - m_eps || std::min(p[k], q[k]) > hi + m_eps) return {1, 0};
    }
    Hull h;
    for (int k = 0; k < 3; ++k) add_segment<Vec>(h, p, d, s[k], s[(k + 1) % 3], m_eps);
    // The prism over the triangle.
    const Vec n = (s[1] - s[0]).cross(s[2] - s[0]);
    const double l = n.norm();
    if (l > 0) {
        Range r;
        r.clip(n.dot(p - s[0]) / l, n.dot(d) / l, -m_eps, m_eps);
        for (int k = 0; k < 3; ++k) {
            const Vec in = n.cross(s[(k + 1) % 3] - s[k]);
            r.clip(in.dot(p - s[k]), in.dot(d), 0, inf);
        }
        h.add(r);
    }
    return {std::max(h.lo, 0.), std::min(h.hi, 1.)};
}

} // namespace wmtk::utils
