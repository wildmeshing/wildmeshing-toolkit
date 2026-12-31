#pragma once

#include <wmtk/Types.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace wmtk::utils {

/**
 * @brief The input held near what an application changes: the side a one-sided envelope does not
 * see (OptimizerParameters::two_sided_envelope).
 *
 * The input is its segments: in 2D the curves, in 3D the edges of the triangles. Every stretch of
 * each is held by one simplex of the changed mesh -- a holder, a segment in 2D and a triangle in
 * 3D -- within `eps` of all of it. The part of a segment within eps of a holder is one interval,
 * the distance to a convex set being convex, so a stretch is held when both of its ends are, and
 * nothing between them has to be sampled. An operation that moves or removes holders hands their
 * stretches to the ones it leaves (hand_over()), cut where one takes over from another, and is
 * refused if a part is within eps of none.
 */
template <int Dim>
class InputCover
{
public:
    using Vec = Eigen::Matrix<double, Dim, 1>;
    using Segment = std::array<Vec, 2>;
    using Holder = std::array<Vec, Dim>;
    /// The stretch [t0, t1] of an input segment, 0 at its first end and 1 at its second.
    struct Piece
    {
        uint32_t segment;
        double t0, t1;
    };

    InputCover() = default;
    InputCover(std::vector<Segment> input, const double eps)
        : m_eps(eps)
        , m_input(std::move(input))
    {}

    double eps() const { return m_eps; }
    const std::vector<Segment>& input() const { return m_input; }

    /// Whether all of `p` is within eps of `s`.
    bool holds(const Holder& s, const Piece& p) const
    {
        const auto& [a, b] = m_input[p.segment];
        const double r2 = m_eps * m_eps * (1 + 1e-9);
        return distance2(a + p.t0 * (b - a), s) <= r2 && distance2(a + p.t1 * (b - a), s) <= r2;
    }

    /// The part of input segment `i`, as {t0, t1} within [0, 1], within eps of `s`; t0 > t1 if none.
    std::pair<double, double> within(const uint32_t i, const Holder& s) const;

    /**
     * @brief Hand `pieces` (reordered) to the holders `to`: into `out`, each part with the index
     * in `to` of the one that takes it. `allowed(input segment, index)`: whether that one may.
     * @return the length of what none of them takes, as a sum of t: 0 when all is held. That part
     * is left out of `out`.
     */
    template <typename Allowed>
    double hand_over(
        std::vector<Piece>& pieces,
        const std::vector<Holder>& to,
        const Allowed& allowed,
        std::vector<std::pair<size_t, Piece>>& out,
        const bool stop_at_first_loss = true) const
    {
        out.clear();
        std::sort(pieces.begin(), pieces.end(), [](const Piece& a, const Piece& b) {
            return a.segment != b.segment ? a.segment < b.segment : a.t0 < b.t0;
        });
        double lost = 0;
        thread_local std::vector<std::array<double, 2>> range;
        for (size_t i = 0; i < pieces.size();) {
            // One input segment's pieces, those that touch as one.
            const uint32_t s = pieces[i].segment;
            range.assign(to.size(), {{1, 0}});
            for (size_t k = 0; k < to.size(); ++k) {
                if (!allowed(s, k)) continue;
                const auto [lo, hi] = within(s, to[k]);
                range[k] = {{lo, hi}};
            }
            while (i < pieces.size() && pieces[i].segment == s) {
                double t = pieces[i].t0, end = pieces[i].t1;
                for (++i; i < pieces.size() && pieces[i].segment == s && pieces[i].t0 <= end; ++i)
                    end = std::max(end, pieces[i].t1);
                // From t on, each time the one that holds the most.
                // A gap shorter than a thousandth of eps is rounding, at the edge of the band.
                const double slack = gap_t(s);
                do {
                    size_t by = to.size();
                    double reach = t;
                    for (size_t k = 0; k < to.size(); ++k) {
                        if (range[k][0] <= range[k][1] && range[k][0] <= t + slack &&
                            range[k][1] + slack >= t && (by == to.size() || range[k][1] > reach)) {
                            by = k;
                            reach = std::max(t, range[k][1]);
                        }
                    }
                    if (by != to.size() && (reach > t || end <= t + slack)) {
                        if (reach + slack >= end) reach = end;
                        out.push_back({by, {s, t, reach}});
                        t = reach;
                        continue;
                    }
                    // None holds what follows t: lost up to where the next one starts.
                    if (stop_at_first_loss) return std::max(end - t, slack);
                    double next = end;
                    for (const auto& [lo, hi] : range) {
                        if (lo <= hi && lo > t) next = std::min(next, lo);
                    }
                    lost += next - t;
                    if (next == t) break;
                    t = next;
                } while (t < end);
            }
        }
        return lost;
    }

    static double distance2(const Vec& p, const Holder& s);

private:
    double gap_t(const uint32_t i) const
    {
        const double l = (m_input[i][1] - m_input[i][0]).norm();
        return l > 0 ? 1e-3 * m_eps / l : 1;
    }

    double m_eps = 0;
    std::vector<Segment> m_input;
};

} // namespace wmtk::utils
