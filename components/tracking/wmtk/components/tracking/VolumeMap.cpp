#include "VolumeMap.hpp"

#include "volume_atlas.hpp"
#include "volume_complex.hpp"
#include "volume_fixed.hpp"
#include "volume_geometry.hpp"

#include <wmtk/history/Replay.hpp>
#include <wmtk/threading/dynamic_parallel_for.hpp>
#include <wmtk/utils/Logger.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <functional>
#include <iterator>
#include <list>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace wmtk::components::tracking {

using namespace volume;

namespace {

constexpr uint64_t kNone = history::kNoVertex;

/// A point on a face: the face (sorted corners) and barycentric coordinates in that order.
using FacePoint = std::pair<Tri, Eigen::Vector3d>;
/// A map of face points, one way or the other (`forward`).
/// A point on a face exactly: the face and barycentric coordinates in that order.
using QW = std::array<wmtk::Rational, 3>;
using QFacePoint = std::pair<Tri, QW>;
/// The same in double-doubles, each coordinate within its bound of the exact one.
using DW = std::array<bounded::Bounded, 3>;
using DFacePoint = std::pair<Tri, DW>;
/// A map of face points, in doubles and, where it has one (`q`), exactly: the cap map a pair
/// takes points across its non-fixed faces by.
struct CapFn
{
    std::function<FacePoint(const Tri&, const Eigen::Vector3d&, bool forward)> d;
    std::function<QFacePoint(const Tri&, const QW&, bool forward)> q;
    /// q() in double-doubles: the image by each piece the point may be in, on each face it may
    /// land on (one where the bounds decide both; more where the point may be on a boundary
    /// between pieces, where q() is continuous); none where one of them cannot be bounded
    /// (then q() maps it).
    std::function<std::vector<DFacePoint>(const Tri&, const DW&, bool forward)> dd;
    /// The pieces of a face (convex polygons in its coordinates, covering it) on which `q` is
    /// affine; none: the whole face.
    std::function<std::vector<std::vector<QW>>(const Tri&, bool forward)> cells;
    CapFn() = default;
    template <typename F, typename = std::enable_if_t<!std::is_same_v<std::decay_t<F>, CapFn>>>
    CapFn(F f)
        : d(std::move(f))
    {}
    FacePoint operator()(const Tri& f, const Eigen::Vector3d& w, const bool forward) const
    {
        return d(f, w, forward);
    }
};
/// A translation of face points between two namings of the same faces.
struct Rename
{
    std::function<FacePoint(const Tri&, const Eigen::Vector3d&)> d;
    std::function<QFacePoint(const Tri&, const QW&)> q;
    /// q() in double-doubles: the image by each branch the bounds cannot rule out (one where
    /// they decide every branch); none where one of them cannot be bounded.
    std::function<std::vector<DFacePoint>(const Tri&, const DW&)> dd;
    /// Where the renaming of a face is piecewise (a split face's coordinates going to the piece
    /// of the corner nearest the opposite): the positions in the face of the corners it chooses
    /// among, in the order it breaks ties by; empty where it is affine.
    std::function<std::vector<int>(const Tri&)> chooses;
    Rename() = default;
    Rename(std::nullptr_t) {}
    explicit operator bool() const { return bool(d); }
    FacePoint operator()(const Tri& f, const Eigen::Vector3d& w) const { return d(f, w); }
};

int index_in(const Tri& t, const Vid v)
{
    return int(std::find(t.begin(), t.end(), v) - t.begin());
}

int index_in(const Tet& t, const Vid v)
{
    return int(std::find(t.begin(), t.end(), v) - t.begin());
}

Faces minus(const Faces& a, const Faces& b)
{
    Faces out;
    std::set_difference(a.begin(), a.end(), b.begin(), b.end(), std::inserter(out, out.end()));
    return out;
}

Faces intersect(const Faces& a, const Faces& b)
{
    Faces out;
    std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::inserter(out, out.end()));
    return out;
}

Tets with_vertex(const Tets& T, const Vid v)
{
    Tets out;
    for (const Tet& t : T) {
        if (contains(t, v)) out.push_back(t);
    }
    return out;
}

Tets merged(const Tets& a, const Tets& b)
{
    Tets out = a;
    std::set<Tet> k = keys(a);
    for (const Tet& t : b) {
        if (k.insert(sorted(t)).second) out.push_back(t);
    }
    return out;
}

using history::ExactPoint;
using Rat = wmtk::Rational;

/// Barycentric coordinates exactly (summing to one).
using QBary = std::array<Rat, 4>;
/// Barycentric coordinates in double-doubles, each within its bound of the exact one.
using DBary = std::array<bounded::Bounded, 4>;

/// x rounded to `terms` doubles (a nonoverlapping expansion: the rounding, then the rounding of
/// what is left, ...), as a rational: bounded in size, so a point carried through many
/// operations at that precision does not grow.
Rat round_terms(const Rat& x, const size_t terms)
{
    Rat sum(0.), r = x;
    for (size_t k = 0; k < terms; ++k) {
        if (r.get_sign() == 0) break;
        const Rat t(r.to_double());
        sum = sum + t;
        r = r - t;
    }
    return sum;
}

ExactPoint round_terms(const ExactPoint& x, const size_t terms)
{
    return {{round_terms(x[0], terms), round_terms(x[1], terms), round_terms(x[2], terms)}};
}

/// b with each coordinate rounded to `terms` doubles, scaled exactly to sum to one.
/// b (made non-negative and to sum to one) with every coordinate but the largest rounded to
/// `terms` doubles and the largest one minus the others: the four sum to one exactly and are
/// dyadic -- no odd denominators to grow through the operations. The largest is at least 1/4,
/// the others at most 3/4 together, so it stays above 1/8; each moves by at most 3 2^-53terms.
void round_bary(QBary& b, const size_t terms)
{
    Rat sum(0.);
    for (auto& c : b) {
        if (c.get_sign() < 0) c = Rat(0.);
        sum = sum + c;
    }
    if (sum.get_sign() == 0) throw Fail("coordinates none of which is positive");
    if (!(sum == Rat(1.))) {
        for (auto& c : b) c = c / sum;
    }
    int m = 0;
    for (int c = 1; c < 4; ++c) {
        if (b[c] > b[m]) m = c;
    }
    Rat rest(0.);
    for (int c = 0; c < 4; ++c) {
        if (c == m) continue;
        b[c] = round_terms(b[c], terms);
        if (b[c].get_sign() < 0) b[c] = Rat(0.);
        rest = rest + b[c];
    }
    b[m] = Rat(1.) - rest;
}

Eigen::Vector4d bary_d(const QBary& b)
{
    return Eigen::Vector4d(b[0].to_double(), b[1].to_double(), b[2].to_double(), b[3].to_double());
}

QBary bary_q(const Eigen::Vector4d& b)
{
    QBary q = {
        {to_q(std::max(b[0], 0.)),
         to_q(std::max(b[1], 0.)),
         to_q(std::max(b[2], 0.)),
         to_q(std::max(b[3], 0.))}};
    Rat sum = q[0] + q[1] + q[2] + q[3];
    if (sum.get_sign() == 0) throw Fail("coordinates none of which is positive");
    for (auto& c : q) c = c / sum;
    return q;
}

Rat exact_det(const ExactPoint& a, const ExactPoint& b, const ExactPoint& c, const ExactPoint& d)
{
    const Rat x1 = b[0] - a[0], y1 = b[1] - a[1], z1 = b[2] - a[2];
    const Rat x2 = c[0] - a[0], y2 = c[1] - a[1], z2 = c[2] - a[2];
    const Rat x3 = d[0] - a[0], y3 = d[1] - a[1], z3 = d[2] - a[2];
    return x1 * (y2 * z3 - y3 * z2) - y1 * (x2 * z3 - x3 * z2) + z1 * (x2 * y3 - x3 * y2);
}

/**
 * An edit's positions before and after it: rounded, and exactly where the history holds exact
 * ones (an application's vertices not rounded yet, whose tets may be flat or turned over at the
 * roundings). Where it does, a point is located in the tets exactly -- the point as the
 * rational of its doubles -- and placed by its coordinates at the exact positions, rounded once.
 */
struct EditGeometry
{
    const history::VolumeEdit* e_src = nullptr;
    Positions X[2];
    /// Pointers into e_src->exact / e_src->moved_exact for vertices with exact positions (null
    /// for vertices at their doubles). Valid for the lifetime of e_src.
    std::vector<const ExactPoint*> exact_ptr[2];
    /// The positions exactly. Built on demand by ensure_q() when lazy.
    mutable std::vector<ExactPoint> Xq[2];
    bool exact = false;
    mutable bool q_ready = true;
    /// Locations locate() decided only exactly (neither doubles nor double-doubles could).
    mutable size_t n_exact_locates = 0;

    explicit EditGeometry(const history::VolumeEdit& e, const bool lazy = false)
        : e_src(&e)
        , exact(e.has_exact())
    {
        X[0] = e.positions;
        X[1] = e.positions_after();
        const size_t nv = X[0].size();
        for (int s = 0; s < 2; ++s) {
            at_double[s].assign(nv, 1);
            off_double[s].assign(nv, 0.);
            exact_ptr[s].assign(nv, nullptr);
        }
        if (exact) {
            for (const auto& [v, q] : e.exact) {
                exact_ptr[0][v] = &q;
                exact_ptr[1][v] = &q;
            }
            for (const auto& [v, _] : e.moved) exact_ptr[1][v] = nullptr;
            for (const auto& [v, q] : e.moved_exact) exact_ptr[1][v] = &q;
            for (int s = 0; s < 2; ++s) {
                for (size_t v = 0; v < nv; ++v) {
                    const ExactPoint* qp = exact_ptr[s][v];
                    if (!qp) continue;
                    if (!X[s][v].allFinite()) {
                        at_double[s][v] = 0;
                        off_double[s][v] = std::numeric_limits<double>::infinity();
                        continue;
                    }
                    at_double[s][v] = (*qp == to_q(X[s][v]));
                    if (!at_double[s][v]) {
                        double d = 0;
                        for (int c = 0; c < 3; ++c) {
                            const Rat diff = (*qp)[c] - Rat(X[s][v][c]);
                            const double ed = std::abs(diff.to_double());
                            d = std::max(d, ed + std::ldexp(ed, -50) + 1e-300); // rounded up
                        }
                        off_double[s][v] = d;
                    }
                }
            }
        }
        if (lazy) {
            q_ready = false;
        } else if (exact) {
            Xq[0] = e.exact_positions();
            Xq[1] = e.exact_positions_after();
        } else {
            Xq[0] = to_q(X[0]);
            Xq[1] = to_q(X[1]);
        }
    }
    void ensure_q() const
    {
        if (q_ready) return;
        if (exact) {
            Xq[0] = e_src->exact_positions();
            Xq[1] = e_src->exact_positions_after();
        } else {
            Xq[0] = to_q(X[0]);
            Xq[1] = to_q(X[1]);
        }
        q_ready = true;
    }
    /// Whether a vertex's exact position is its double, and how far it is from it at most (0
    /// at its double), in each coordinate.
    std::vector<char> at_double[2];
    std::vector<double> off_double[2];

    /// p's coordinates in a tet whose corners are at their doubles, in doubles, where they are
    /// provably within 2^-51 of the exact ones for the point p is the rounding of (by at most
    /// `delta` in each coordinate): `in` 1 if provably in the closed tet (and `b` then those
    /// coordinates), -1 if provably out of it, 0 if the doubles cannot tell or are not that
    /// close (then exact arithmetic decides).
    static int filtered(
        const Positions& P,
        const Tet& t,
        const Eigen::Vector3d& p,
        const double delta,
        Eigen::Vector4d& b)
    {
        return filtered_barycentric(P, t, p, delta, b);
    }
    /// The tet of T (side 0: before, 1: after) holding p, as locate_in() gives it; `pq`, if
    /// given, is p exactly (a point an operation before placed exactly, p its rounding).
    template <typename Accept>
    std::optional<Location> locate(
        const int side,
        const Tets& T,
        const Eigen::Vector3d& p,
        const Accept& accept,
        const ExactPoint* given = nullptr) const
    {
        return locate(
            side,
            T,
            p,
            accept,
            given != nullptr,
            [given]() { return given; },
            [&]() { return given ? bounded::of(*given) : bounded::of(p); });
    }
    /// The same, `pq` made by get() only where neither doubles nor double-doubles (of
    /// get_dd(), pq within its bounds) can tell; has_given: there is one.
    template <typename Accept, typename Get, typename GetDD>
    std::optional<Location> locate(
        const int side,
        const Tets& T,
        const Eigen::Vector3d& p,
        const Accept& accept,
        const bool has_given,
        const Get& get,
        const GetDD& get_dd) const
    {
        std::optional<bounded::Point> pd_made;
        if (!p.allFinite()) return std::nullopt;
        const Positions& P = X[side];
        // p exactly, and the positions exactly, made only where the doubles cannot tell
        std::optional<ExactPoint> pq_made;
        const auto exact_p = [&]() -> const ExactPoint& {
            if (has_given) return *get();
            if (!pq_made) pq_made = ExactPoint{{Rat(p[0]), Rat(p[1]), Rat(p[2])}};
            return *pq_made;
        };
        for (size_t k = 0; k < T.size(); ++k) {
            if (!accept(k)) continue;
            const Tet& t = T[k];
            Eigen::Vector3d lo = P[t[0]], hi = lo;
            for (int c = 1; c < 4; ++c) {
                lo = lo.cwiseMin(P[t[c]]);
                hi = hi.cwiseMax(P[t[c]]);
            }
            // the box of the roundings, grown past them: a candidate filter only
            const double m = 1e-12 * ((hi - lo).maxCoeff() + hi.cwiseAbs().maxCoeff() +
                                      lo.cwiseAbs().maxCoeff());
            if (((p.array() < lo.array() - m) || (p.array() > hi.array() + m)).any()) continue;
            if (at_double[side][t[0]] && at_double[side][t[1]] && at_double[side][t[2]] &&
                at_double[side][t[3]]) {
                // doubles first, where they can tell; p is pq's rounding (mpq_get_d truncates
                // toward zero, so up to 1 ulp per coordinate) or pq itself
                const double delta =
                    has_given ? std::ldexp(p.cwiseAbs().maxCoeff(), -51) + 1e-300 : 0.;
                Eigen::Vector4d fb;
                const int in = filtered(P, t, p, delta, fb);
                if (in < 0) continue;
                if (in > 0) {
                    if (!accept(k)) continue;
                    return Location{k, fb, fb.minCoeff()};
                }
            }
            {
                // double-doubles next, on the exact corners: strictly in or provably out
                if (!pd_made) pd_made = get_dd();
                const std::array<bounded::Point, 4> c = {
                    {dd_at(side, t[0]), dd_at(side, t[1]), dd_at(side, t[2]), dd_at(side, t[3])}};
                DBary l;
                const int w = volume::dd_where(*pd_made, c, &l);
                if (w < 0) continue;
                if (w > 0) {
                    Location L{k, Eigen::Vector4d::Zero(), 0};
                    for (int i = 0; i < 4; ++i) L.b[i] = l[i].v.hi;
                    L.min_coordinate = L.b.minCoeff();
                    return L;
                }
            }
            ++n_exact_locates;
            ensure_q();
            const std::vector<ExactPoint>& Q = Xq[side];
            const ExactPoint& pq = exact_p();
            const Rat v = exact_det(Q[t[0]], Q[t[1]], Q[t[2]], Q[t[3]]);
            if (v.get_sign() == 0) continue;
            Location L{k, Eigen::Vector4d::Zero(), 0};
            bool in = true;
            for (int c = 0; c < 4 && in; ++c) {
                std::array<ExactPoint, 4> w = {{Q[t[0]], Q[t[1]], Q[t[2]], Q[t[3]]}};
                w[c] = pq;
                const Rat l = exact_det(w[0], w[1], w[2], w[3]) / v;
                in = l.get_sign() >= 0;
                L.b[c] = l.to_double();
            }
            if (!in) continue;
            L.min_coordinate = L.b.minCoeff();
            return L;
        }
        // In none exactly. A point an operation before placed exactly is then out of these
        // tets. One given as doubles (a caller's, which may be another call's rounding just
        // off the tets' faces): where the doubles find it. On an exact-position edit, whose
        // tets at the doubles may be slivers: the tet at the doubles holding it exactly, as
        // locate_q() takes it; else the tet it is just out of only where its coordinates made
        // non-negative move it by no more than its own rounding (half a unit in the last
        // place of each of its doubles) and that of placing it -- next to a sliver, a point a
        // rounding away from a face can have a coordinate of -0.8, and making that zero moved it
        // across the sliver; such a point is out of the operation.
        if (has_given) return std::nullopt;
        if (!exact) return locate_in(T, X[side], p, accept);
        if (const auto l = locate_at_doubles(side, T, exact_p(), accept)) {
            Eigen::Vector4d b;
            for (int c = 0; c < 4; ++c) b[c] = l->second[c].to_double();
            return Location{l->first, b, b.minCoeff()};
        }
        const auto l = locate_in(T, X[side], p, accept);
        if (!l) return l;
        const Tet& t = T[l->tet];
        Eigen::Vector3d y = Eigen::Vector3d::Zero();
        double M = p.cwiseAbs().maxCoeff();
        for (int c = 0; c < 4; ++c) {
            y += l->b[c] * X[side][t[c]];
            M = std::max(M, X[side][t[c]].cwiseAbs().maxCoeff());
        }
        // |p - y| exact to within the rounding of y (four products and sums, each coordinate)
        // and of the norm; p stands for any point within half an ulp of each coordinate
        const double bound =
            std::sqrt(3.) * (std::ldexp(p.cwiseAbs().maxCoeff(), -53) + 8 * bounded::kU * M);
        if (!((y - p).norm() <= bounded::up(bound))) return std::nullopt;
        return l;
    }
    /// The tet of T (side) holding pq exactly, and pq's exact coordinates there; nothing if none.
    /// With `slack` > 0, if no accepted tet holds pq exactly but one of another region does (pq
    /// across a face between regions): the accepted tet pq is out of by at most slack (its
    /// distance to each face plane it is out of), pq's coordinates there made non-negative, if
    /// that moves pq by at most slack (measured exactly: in a sliver it can move far along it),
    /// the tet where it moves least -- slack being a bound on how far the point it stands for
    /// is (the rounding of its representation), never a fixed tolerance.
    template <typename Accept>
    std::optional<std::pair<size_t, QBary>> locate_q(
        const int side,
        const Tets& T,
        const ExactPoint& pq,
        const Accept& accept,
        const double slack = 0) const
    {
        ensure_q();
        if (auto l = locate_q_strict(side, T, pq, accept)) return l;
        if (!(slack > 0)) return std::nullopt;
        // Only across a face between regions: pq in a tet of the operation of another region.
        // Out of all its tets, the point is out of the operation, in a tet next to it.
        if (!locate_q_strict(side, T, pq, [&](size_t k) { return !accept(k); }))
            return std::nullopt;
        const Positions& P = X[side];
        const std::vector<ExactPoint>& Q = Xq[side];
        const Eigen::Vector3d p = to_d(pq);
        std::optional<std::pair<size_t, QBary>> best;
        double best_out = 0;
        for (size_t k = 0; k < T.size(); ++k) {
            if (!accept(k)) continue;
            const Tet& t = T[k];
            Eigen::Vector3d lo = P[t[0]], hi = lo;
            for (int c = 1; c < 4; ++c) {
                lo = lo.cwiseMin(P[t[c]]);
                hi = hi.cwiseMax(P[t[c]]);
            }
            const double m = 2 * slack + 1e-12 * ((hi - lo).maxCoeff() + hi.cwiseAbs().maxCoeff() +
                                                  lo.cwiseAbs().maxCoeff());
            if (((p.array() < lo.array() - m) || (p.array() > hi.array() + m)).any()) continue;
            if (!exact) {
                const double M = std::max(
                    {1.0,
                     p.cwiseAbs().maxCoeff(),
                     lo.cwiseAbs().maxCoeff(),
                     hi.cwiseAbs().maxCoeff()});
                bool d_in = true;
                for (int c = 0; c < 4 && d_in; ++c) {
                    const Eigen::Vector3d &o = P[t[c]], &u = P[t[(c + 1) % 4]],
                                          &v = P[t[(c + 2) % 4]], &w = P[t[(c + 3) % 4]];
                    const Eigen::Vector3d nv = (v - u).cross(w - u);
                    const double vol_d = (o - u).dot(nv);
                    const double nvn = nv.norm();
                    if (std::abs(vol_d) <= 1e-100 || nvn <= 1e-150) continue;
                    const double sgn_v = vol_d > 0.0 ? 1.0 : -1.0;
                    const double bound =
                        (slack + 64.0 * std::numeric_limits<double>::epsilon() * M) * nvn + 1e-280;
                    if (sgn_v * (p - u).dot(nv) < -bound) d_in = false;
                }
                if (!d_in) continue;
            }
            const Rat V = exact_det(Q[t[0]], Q[t[1]], Q[t[2]], Q[t[3]]);
            if (V.get_sign() == 0) continue;
            auto l = q_barycentric(pq, Q[t[0]], Q[t[1]], Q[t[2]], Q[t[3]]);
            if (!l) continue;
            // distance out of face c's plane: -l_c |V| / |n_c|, n_c the opposite face's doubled
            // area vector
            double out = 0;
            bool ok = true;
            for (int c = 0; c < 4 && ok; ++c) {
                if ((*l)[c].get_sign() >= 0) continue;
                const Eigen::Vector3d &u = P[t[(c + 1) % 4]], &v = P[t[(c + 2) % 4]],
                                      &w = P[t[(c + 3) % 4]];
                const double area2 = (v - u).cross(w - u).norm();
                const double dist =
                    (-(*l)[c]).to_double() * std::abs(V.to_double()) / std::max(area2, 1e-300);
                ok = dist <= slack;
                out = std::max(out, dist);
            }
            if (!ok || (best && !(out < best_out))) continue;
            for (auto& c : *l) {
                if (c.get_sign() < 0) c = Rat(0.);
            }
            const Rat sum = (*l)[0] + (*l)[1] + (*l)[2] + (*l)[3];
            for (auto& c : *l) c = c / sum;
            // How far that moved pq, exactly: at least its distance to the planes, but in a
            // sliver (corners off their doubles by a rounding, the tet as thin) the coordinates
            // are large and the clamped point can be far along the sliver from pq.
            Rat moved2(0.);
            for (int d = 0; d < 3; ++d) {
                Rat y(0.);
                for (int c = 0; c < 4; ++c) y = y + (*l)[c] * Q[t[c]][d];
                const Rat e = y - pq[d];
                moved2 = moved2 + e * e;
            }
            const double moved = std::sqrt(moved2.to_double());
            if (!(moved <= slack) || (best && !(moved < best_out))) continue;
            best = std::make_pair(k, std::move(*l));
            best_out = moved;
        }
        return best;
    }
    /// The tet of T (side) holding pq exactly at the doubles of the positions, and pq's exact
    /// coordinates there; nothing if none.
    template <typename Accept>
    std::optional<std::pair<size_t, QBary>> locate_at_doubles(
        const int side,
        const Tets& T,
        const ExactPoint& pq,
        const Accept& accept) const
    {
        const Positions& P = X[side];
        const Eigen::Vector3d p = to_d(pq);
        for (size_t k = 0; k < T.size(); ++k) {
            if (!accept(k)) continue;
            const Tet& t = T[k];
            Eigen::Vector3d lo = P[t[0]], hi = lo;
            for (int c = 1; c < 4; ++c) {
                lo = lo.cwiseMin(P[t[c]]);
                hi = hi.cwiseMax(P[t[c]]);
            }
            if (((p.array() < lo.array()) || (p.array() > hi.array())).any()) continue;
            const auto l =
                q_barycentric(pq, to_q(P[t[0]]), to_q(P[t[1]]), to_q(P[t[2]]), to_q(P[t[3]]));
            if (!l) continue;
            bool in = true;
            for (const Rat& c : *l) in = in && c.get_sign() >= 0;
            if (in) return std::make_pair(k, *l);
        }
        return std::nullopt;
    }
    template <typename Accept>
    std::optional<std::pair<size_t, QBary>>
    locate_q_strict(const int side, const Tets& T, const ExactPoint& pq, const Accept& accept) const
    {
        ensure_q();
        const Positions& P = X[side];
        const std::vector<ExactPoint>& Q = Xq[side];
        const Eigen::Vector3d p = to_d(pq);
        // how far p is from pq, per coordinate (the rounding to nearest, rounded up)
        const double ep = std::ldexp(p.cwiseAbs().maxCoeff(), -52) + 1e-300;
        for (size_t k = 0; k < T.size(); ++k) {
            if (!accept(k)) continue;
            const Tet& t = T[k];
            Eigen::Vector3d lo = P[t[0]], hi = lo;
            double ev = 0; // how far a corner's double is from its exact position, at most
            bool doubles = true;
            for (int c = 0; c < 4; ++c) {
                lo = lo.cwiseMin(P[t[c]]);
                hi = hi.cwiseMax(P[t[c]]);
                ev = std::max(ev, off_double[side][t[c]]);
                doubles = doubles && at_double[side][t[c]];
            }
            // the exact tet's box is within ev of the doubles', pq within ep of p: a tet whose
            // box so grown does not hold p cannot hold pq
            const double m = ep + ev;
            if (((p.array() < lo.array() - m) || (p.array() > hi.array() + m)).any()) continue;
            if (doubles) {
                // corners at their doubles: the doubles' bound tells most tets out
                Eigen::Vector4d fb;
                if (filtered(P, t, p, ep, fb) < 0) continue;
            }
            const auto l = q_barycentric(pq, Q[t[0]], Q[t[1]], Q[t[2]], Q[t[3]]);
            if (!l) continue;
            bool in = true;
            for (const Rat& c : *l) in = in && c.get_sign() >= 0;
            if (in) return std::make_pair(k, *l);
        }
        return std::nullopt;
    }
    /// A vertex's exact position as double-doubles (its double where it is at it), once.
    const bounded::Point& dd_at(const int side, const Vid v) const
    {
        auto& cache = dd_pos[side];
        if (cache.size() != X[side].size()) {
            cache.assign(X[side].size(), bounded::Point{});
            dd_done[side].assign(X[side].size(), 0);
        }
        if (!dd_done[side][v]) {
            cache[v] =
                at_double[side][v] ? bounded::of(X[side][v]) : bounded::of(*exact_ptr[side][v]);
            dd_done[side][v] = 1;
        }
        return cache[v];
    }
    mutable std::vector<bounded::Point> dd_pos[2];
    mutable std::vector<char> dd_done[2];

    /// Whether tet t (side) may hold a point in [plo, phi]: the exact tet's box is within the
    /// largest offset of its corners from their doubles of the doubles' box, padded outwards
    /// against rounding.
    bool box_meets(
        const int side,
        const Tet& t,
        const Eigen::Vector3d& plo,
        const Eigen::Vector3d& phi) const
    {
        const Positions& P = X[side];
        Eigen::Vector3d lo = P[t[0]], hi = lo;
        double ev = 0;
        for (int c = 0; c < 4; ++c) {
            lo = lo.cwiseMin(P[t[c]]);
            hi = hi.cwiseMax(P[t[c]]);
            ev = std::max(ev, off_double[side][t[c]]);
        }
        const Eigen::Vector3d pad(
            bounded::up(ev + 2 * bounded::kU * std::max(std::abs(lo[0]), std::abs(hi[0]))),
            bounded::up(ev + 2 * bounded::kU * std::max(std::abs(lo[1]), std::abs(hi[1]))),
            bounded::up(ev + 2 * bounded::kU * std::max(std::abs(lo[2]), std::abs(hi[2]))));
        return !((phi.array() < lo.array() - pad.array()) ||
                 (plo.array() > hi.array() + pad.array()))
                    .any();
    }
    /// locate_q() in double-doubles, for p known to within its bounds: 1 and the tet (an
    /// accepted one) holding p provably strictly inside, with p's coordinates there; -1 if p is
    /// provably strictly out of every tet of T; 0 if the bounds cannot tell, or p is inside a
    /// tet `accept` does not take (then locate_q() decides, exactly, with its slack).
    template <typename Accept>
    int locate_dd(
        const int side,
        const Tets& T,
        const bounded::Point& p,
        const Accept& accept,
        std::pair<size_t, DBary>& out) const
    {
        Eigen::Vector3d plo, phi;
        for (int d = 0; d < 3; ++d) {
            plo[d] = p[d].lower();
            phi[d] = p[d].upper();
        }
        for (size_t k = 0; k < T.size(); ++k) {
            const Tet& t = T[k];
            if (!box_meets(side, t, plo, phi)) continue;
            const std::array<bounded::Point, 4> c = {
                {dd_at(side, t[0]), dd_at(side, t[1]), dd_at(side, t[2]), dd_at(side, t[3])}};
            DBary l;
            const int w = volume::dd_where(p, c, &l);
            if (w < 0) continue;
            if (w == 0 || !accept(k)) return 0;
            out = {k, l};
            return 1;
        }
        return -1;
    }
    /// locate_dd() for p the bounds may put on a face between tets: 1 with every tet of T that
    /// may hold p (one, where one holds it provably strictly inside), each with p's coordinates
    /// by its own formula, and `outside` set where part of p may be out of every tet of T; -1 if
    /// p is provably strictly out of every tet; 0 if a tet that may hold p is one `accept` does
    /// not take (then locate_q() decides, with its slack), or a formula cannot be bounded.
    ///
    /// `outside` is clear only where the tets that may hold p cover it: each face of theirs
    /// whose side p's bounds cannot tell is between two of them. (A point x of p out of them all:
    /// the segment from inside one of them to x leaves the last at a face whose plane x is
    /// beyond -- a face its bounds cannot tell, so between two of them, and past it the segment
    /// is in the other. So no such x.) A face on T's boundary, or to a tet that provably does
    /// not hold p (as at a reflex edge of T's boundary, p beyond it), sets it.
    template <typename Accept>
    int locate_dd_all(
        const int side,
        const Tets& T,
        const bounded::Point& p,
        const Accept& accept,
        std::vector<std::pair<size_t, DBary>>& out,
        bool& outside) const
    {
        out.clear();
        outside = false;
        std::pair<size_t, DBary> one;
        const int w = locate_dd(side, T, p, accept, one);
        if (w > 0) out.push_back(one);
        if (w != 0) return w;
        Eigen::Vector3d plo, phi;
        for (int d = 0; d < 3; ++d) {
            plo[d] = p[d].lower();
            phi[d] = p[d].upper();
        }
        const auto face_opposite = [](const Tet& t, const int k) {
            return sorted(Tri{{t[(k + 1) % 4], t[(k + 2) % 4], t[(k + 3) % 4]}});
        };
        std::vector<Tri> open; // the faces whose side p's bounds cannot tell
        for (size_t k = 0; k < T.size(); ++k) {
            const Tet& t = T[k];
            if (!box_meets(side, t, plo, phi)) continue;
            const std::array<bounded::Point, 4> c = {
                {dd_at(side, t[0]), dd_at(side, t[1]), dd_at(side, t[2]), dd_at(side, t[3])}};
            DBary l;
            int undecided = 0;
            const int m = volume::dd_may_hold(p, c, l, undecided);
            if (m < 0) continue;
            if (m == 0 || !accept(k)) return 0;
            for (int f = 0; f < 4; ++f) {
                if (undecided >> f & 1) open.push_back(face_opposite(t, f));
            }
            out.emplace_back(k, l);
        }
        if (out.empty()) return -1;
        // each open face between two of the tets that may hold p, or p may be out of them all
        std::map<Tri, int> held; // the faces of those tets, and how many of them have each
        for (const auto& [k, l] : out) {
            for (int f = 0; f < 4; ++f) ++held[face_opposite(T[k], f)];
        }
        for (const Tri& f : open) {
            if (held[f] < 2) outside = true;
        }
        return 1;
    }
    ExactPoint place_q(const int side, const Tet& t, const QBary& b) const
    {
        ensure_q();
        std::array<const QPoint*, 4> c = {
            {&Xq[side][t[0]], &Xq[side][t[1]], &Xq[side][t[2]], &Xq[side][t[3]]}};
        return q_combine(b, c);
    }
    /// The point of tet t (side) with coordinates b, exactly (where the positions are exact).
    /// Coordinates no point has -- not numbers, or none positive -- are a Fail.
    ExactPoint place_exact(const int side, const Tet& t, const Eigen::Vector4d& b) const
    {
        ensure_q();
        std::array<Rat, 4> w;
        Rat sum(0.);
        for (int c = 0; c < 4; ++c) {
            w[c] = to_q(std::max(b[c], 0.));
            sum = sum + w[c];
        }
        if (sum.get_sign() == 0) throw Fail("coordinates none of which is positive");
        ExactPoint y = {{Rat(0.), Rat(0.), Rat(0.)}};
        for (int c = 0; c < 4; ++c) {
            const Rat wc = w[c] / sum;
            for (int d = 0; d < 3; ++d) y[d] = y[d] + wc * Xq[side][t[c]][d];
        }
        return y;
    }
    /// The point of tet t (side) with coordinates b.
    Eigen::Vector3d place(const int side, const Tet& t, const Eigen::Vector4d& b) const
    {
        if (!exact) {
            Eigen::Vector3d y = Eigen::Vector3d::Zero();
            for (int c = 0; c < 4; ++c) y += b[c] * X[side][t[c]];
            return y;
        }
        ensure_q();
        std::array<Rat, 4> w;
        Rat sum(0.);
        for (int c = 0; c < 4; ++c) {
            w[c] = to_q(b[c]);
            sum = sum + w[c];
        }
        if (sum.get_sign() == 0) throw Fail("coordinates summing to zero");
        ExactPoint y = {{Rat(0.), Rat(0.), Rat(0.)}};
        for (int c = 0; c < 4; ++c) {
            for (int d = 0; d < 3; ++d) y[d] = y[d] + w[c] * Xq[side][t[c]][d];
        }
        return Eigen::Vector3d(
            (y[0] / sum).to_double(),
            (y[1] / sum).to_double(),
            (y[2] / sum).to_double());
    }
    /// Whether v is at the same place before and after.
    bool stays(const Vid v) const
    {
        if (!exact || (at_double[0][v] && at_double[1][v])) return X[0][v] == X[1][v];
        if (at_double[0][v] != at_double[1][v]) return false;
        if (exact_ptr[0][v] == exact_ptr[1][v]) return true;
        return *exact_ptr[0][v] == *exact_ptr[1][v];
    }
    /// Whether a tet of T (side) is flat, or turned the other way round from the others.
    bool overlap(const int side, const Tets& T) const
    {
        size_t pos = 0, neg = 0, flat = 0;
        for (const Tet& t : T) {
            const int o =
                exact ? exact_det(Xq[side][t[0]], Xq[side][t[1]], Xq[side][t[2]], Xq[side][t[3]])
                            .get_sign()
                      : orient(X[side][t[0]], X[side][t[1]], X[side][t[2]], X[side][t[3]]);
            (o > 0 ? pos : o < 0 ? neg : flat)++;
        }
        return flat > 0 || (pos > 0 && neg > 0);
    }
};

// Surfaces: exact clipping (in its own file).
#include "volume_clip.inl"


} // namespace

/// The tracked faces among an operation's tets, before and after it: per face (sorted local
/// corners), its surface face and its corners in the order the surface history stores them.
struct VolumeMap::Faces
{
    struct Tracked
    {
        Tri face;
        uint64_t fid;
        Tri stored;
    };
    /// Sorted by face.
    std::vector<Tracked> before, after;

    static const Tracked* find(const std::vector<Tracked>& fs, const Tri& f)
    {
        const auto it =
            std::lower_bound(fs.begin(), fs.end(), f, [](const Tracked& a, const Tri& b) {
                return a.face < b;
            });
        return it != fs.end() && it->face == f ? &*it : nullptr;
    }
    static const Tracked* by_fid(const std::vector<Tracked>& fs, const uint64_t fid)
    {
        for (const Tracked& t : fs) {
            if (t.fid == fid) return &t;
        }
        return nullptr;
    }
};

/// One operation's map: patch pairs applied in turn, each to the points in its tets.
struct VolumeMap::OpMap
{
    struct Pair
    {
        virtual ~Pair() = default;
        virtual bool has(const Tet& t, bool forward) const = 0;
        /// Maps a point, its tet (any vertex order) and barycentric coordinates in that order.
        virtual void map(Tet& t, Eigen::Vector4d& b, bool forward) const = 0;
        /// The same, exactly: coordinates as rationals, the image's rounded to `terms` doubles
        /// each (a point carried at that precision). By default through map(), in doubles.
        virtual void map_q(Tet& t, QBary& b, const bool forward, const size_t terms) const
        {
            Eigen::Vector4d d = bary_d(b);
            map(t, d, forward);
            b = bary_q(d);
            round_bary(b, terms);
        }
        /// map_q() in double-doubles, for coordinates known to within their bounds (summing
        /// to 1 exactly): false where the bounds cannot decide a step (nothing changed), for
        /// the caller to map the point exactly. By default never.
        virtual bool map_dd(Tet& t, DBary& b, const bool forward) const
        {
            (void)t;
            (void)b;
            (void)forward;
            return false;
        }
        /// map_dd() for a point the bounds may put on a boundary between the pair's pieces (or its
        /// image on a face between tets): each (tet, coordinates) the point may go to, by each
        /// piece the bounds cannot rule out -- the map is continuous there, so they agree to
        /// within their bounds; false where a formula cannot be bounded. By default map_dd()'s
        /// one.
        virtual bool map_dd_all(
            const Tet& t,
            const DBary& b,
            const bool forward,
            std::vector<std::pair<Tet, DBary>>& out) const
        {
            Tet tt = t;
            DBary bb = b;
            if (!map_dd(tt, bb, forward)) return false;
            out.assign(1, {tt, bb});
            return true;
        }
        /// For surfaces: pieces in tets this pair has, cut into the pieces on which it is affine
        /// and mapped -- each a convex polygon in a tet of its other side, its vertices mapped by
        /// the exact point map (map_q), so the pieces and the points agree. A vertex keeps its id
        /// as it moves; a vertex a cut makes gets one from `ctx`.
        virtual void map_pieces(std::vector<Piece>& pieces, bool forward, PieceContext& ctx) const
        {
            (void)pieces;
            (void)forward;
            (void)ctx;
            throw Fail("surfaces: no polygon map for a pair of kind " + kind);
        }
        /// About the memory it holds, in bytes.
        virtual size_t bytes() const = 0;
        std::string kind;
        bool real = true;
    };
    std::vector<std::unique_ptr<Pair>> pairs;
    /// A real vertex after the operation -> its name in the pairs' complex after (a collapse
    /// mapped the other way round).
    std::map<Vid, Vid> rename;
    /// Whether it keeps the tracked surface, so each region (VolumeMapStats::surface_not_kept).
    bool keeps_surface = true;
    /// About the memory it holds, in bytes, and what it shares among its pairs (the cell
    /// index of the cap maps).
    size_t bytes() const
    {
        size_t n = sizeof(*this) + shared_bytes + rename.size() * 48;
        for (const auto& p : pairs) n += p->bytes();
        return n;
    }
    size_t shared_bytes = 0;

    /// Whether a pair mapped the point; `used` collects the pairs that did.
    bool apply(
        Tet& t,
        Eigen::Vector4d& b,
        const bool forward,
        std::vector<const Pair*>* used = nullptr) const
    {
        return apply_with(t, forward, used, [&](const Pair& p, Tet& tt, const bool f) {
            p.map(tt, b, f);
        });
    }
    /// apply(), exactly, the point carried at `terms` doubles (Pair::map_q).
    bool apply_q(
        Tet& t,
        QBary& b,
        const bool forward,
        const size_t terms,
        std::vector<const Pair*>* used = nullptr) const
    {
        return apply_with(t, forward, used, [&](const Pair& p, Tet& tt, const bool f) {
            p.map_q(tt, b, f, terms);
        });
    }
    /// apply() in double-doubles (Pair::map_dd): 1 if a pair mapped the point, 0 if none did,
    /// -1 if one could not decide a step (t and b then as they were: map the point exactly).
    int apply_dd(Tet& t, DBary& b, const bool forward) const
    {
        const Tet t0 = t;
        const DBary b0 = b;
        bool mapped = false;
        const auto undo = [&]() {
            t = t0;
            b = b0;
            return -1;
        };
        if (!forward) {
            for (Vid& v : t) {
                if (const auto it = rename.find(v); it != rename.end()) v = it->second;
            }
            for (auto p = pairs.rbegin(); p != pairs.rend(); ++p) {
                if ((*p)->has(t, false)) {
                    if (!(*p)->map_dd(t, b, false)) return undo();
                    mapped = true;
                }
            }
            return mapped ? 1 : 0;
        }
        for (const auto& p : pairs) {
            if (p->has(t, true)) {
                if (!p->map_dd(t, b, true)) return undo();
                mapped = true;
            }
        }
        for (Vid& v : t) {
            for (const auto& [real, name] : rename) {
                if (v == name) v = real;
            }
        }
        return mapped ? 1 : 0;
    }
    /// A point's image by apply_dd_all(): its tet and coordinates, and whether a pair mapped it.
    struct DDImage
    {
        Tet t;
        DBary b;
        bool mapped = false;
    };
    /// apply_dd() for a point the bounds may put on a boundary between a pair's pieces: every
    /// image it may have, through each pair as apply_dd() takes it, each pair's every image
    /// (Pair::map_dd_all); false where a formula cannot be bounded.
    bool apply_dd_all(const Tet& t, const DBary& b, const bool forward, std::vector<DDImage>& out)
        const
    {
        out.assign(1, DDImage{t, b, false});
        std::vector<DDImage> next;
        std::vector<std::pair<Tet, DBary>> step;
        const auto through = [&](const Pair& p, const bool f) {
            next.clear();
            for (const DDImage& im : out) {
                if (!p.has(im.t, f)) {
                    next.push_back(im);
                    continue;
                }
                if (!p.map_dd_all(im.t, im.b, f, step)) return false;
                for (const auto& [tt, bb] : step) next.push_back(DDImage{tt, bb, true});
            }
            out.swap(next);
            return true;
        };
        if (!forward) {
            for (Vid& v : out[0].t) {
                if (const auto it = rename.find(v); it != rename.end()) v = it->second;
            }
            for (auto p = pairs.rbegin(); p != pairs.rend(); ++p) {
                if (!through(**p, false)) return false;
            }
            return true;
        }
        for (const auto& p : pairs) {
            if (!through(*p, true)) return false;
        }
        for (DDImage& im : out) {
            for (Vid& v : im.t) {
                for (const auto& [real, name] : rename) {
                    if (v == name) v = real;
                }
            }
        }
        return true;
    }
    template <typename Step>
    bool apply_with(Tet& t, const bool forward, std::vector<const Pair*>* used, const Step& step)
        const
    {
        bool mapped = false;
        if (!forward) {
            for (Vid& v : t) {
                if (const auto it = rename.find(v); it != rename.end()) v = it->second;
            }
            for (auto p = pairs.rbegin(); p != pairs.rend(); ++p) {
                if ((*p)->has(t, false)) {
                    step(**p, t, false);
                    mapped = true;
                    if (used) used->push_back(p->get());
                }
            }
            return mapped;
        }
        for (const auto& p : pairs) {
            if (p->has(t, true)) {
                step(*p, t, true);
                mapped = true;
                if (used) used->push_back(p.get());
            }
        }
        for (Vid& v : t) {
            for (const auto& [real, name] : rename) {
                if (v == name) v = real;
            }
        }
        return mapped;
    }
};

namespace {

using Pair = VolumeMap::OpMap::Pair;

/// The radial map between two star-shaped patches: a point leaves its patch along the ray from
/// the centre, crosses to the other patch's boundary by the boundary map -- the same face and
/// coordinates on a fixed face, the cap map on the others -- and comes back in along the ray
/// from the other centre, as far in as it was.
struct RadialPair : Pair
{
    std::shared_ptr<StarPatch> Sb, Sa;
    Faces fixed;
    CapFn cap;
    /// Whether doubles may evaluate it: both patches at doubles, their centres doubles, and
    /// their tets and cones well shaped (conditioning() at least 2^-20). Else, and wherever
    /// the doubles cannot place a point (an exit off every face, a point in no tet but within
    /// a rounding), it is evaluated exactly: the point at its patch's exact positions, its
    /// exit, the crossing and the tet it lands in exactly, its coordinates rounded once.
    bool doubles = true;

    bool has(const Tet& t, const bool forward) const override
    {
        return (forward ? Sb : Sa)->index_of(t).has_value();
    }
    void map(Tet& t, Eigen::Vector4d& b, const bool forward) const override
    {
        const StarPatch& S1 = forward ? *Sb : *Sa;
        const StarPatch& S2 = forward ? *Sa : *Sb;
        const Tet& tt = S1.tets()[*S1.index_of(t)];
        if (doubles) {
            Eigen::Vector3d X = Eigen::Vector3d::Zero();
            for (int k = 0; k < 4; ++k) X += b[index_in(t, tt[k])] * S1.positions()[tt[k]];
            double exit_min = 0;
            const StarPatch::Exit ex = S1.exit(X, &exit_min);
            if (exit_min >= 0) {
                const Tri& f = S1.faces()[ex.face];
                Eigen::Vector3d q = Eigen::Vector3d::Zero();
                if (fixed.count(f)) {
                    for (int k = 0; k < 3; ++k) q += ex.w[k] * S2.positions()[f[k]];
                } else {
                    const auto [g, w] = cap(f, ex.w, forward);
                    for (int k = 0; k < 3; ++k) q += w[k] * S2.positions()[g[k]];
                }
                const Eigen::Vector3d Y = S2.centre() + ex.t * (q - S2.centre());
                bool held = false;
                const StarPatch::Located loc = S2.locate(Y, &held);
                if (held) {
                    t = S2.tets()[loc.tet];
                    b = loc.b;
                    return;
                }
            }
        }
        // Double-double middle tier before GMP: handles thin/unrounded pairs without rationals
        // whenever the output coordinates are proven accurate to within 1 double ulp.
        {
            DBary db;
            bounded::Bounded sum(0.);
            bool valid = true;
            for (int k = 0; k < 4; ++k) {
                if (!std::isfinite(b[k])) valid = false;
                db[k] = bounded::Bounded(std::max(b[k], 0.));
                sum = sum + db[k];
            }
            if (valid && sum.sign() > 0) {
                bool norm_ok = true;
                for (int k = 0; k < 4; ++k) {
                    if (!bounded::divide(db[k], sum, db[k])) {
                        norm_ok = false;
                        break;
                    }
                }
                Tet td = t;
                if (norm_ok && map_dd(td, db, forward)) {
                    double max_err = 0;
                    for (int k = 0; k < 4; ++k) max_err = std::max(max_err, db[k].rad());
                    if (max_err <= 0x1p-52) {
                        t = td;
                        for (int k = 0; k < 4; ++k) b[k] = std::max(0., db[k].v.hi);
                        const double bs = b.sum();
                        if (bs > 0) b /= bs;
                        return;
                    }
                }
            }
        }
        map_exact(S1, S2, tt, t, b, forward);
    }
    void map_exact(
        const StarPatch& S1,
        const StarPatch& S2,
        const Tet& tt,
        Tet& t,
        Eigen::Vector4d& b,
        const bool forward) const
    {
        QBary q = bary_q(b);
        exact_core(S1, S2, tt, t, q, forward);
        b = bary_d(q);
    }
    void map_q(Tet& t, QBary& b, const bool forward, const size_t terms) const override
    {
        const StarPatch& S1 = forward ? *Sb : *Sa;
        const StarPatch& S2 = forward ? *Sa : *Sb;
        const Tet& tt = S1.tets()[*S1.index_of(t)];
        if (S1.same_centre(S2) && S2.index_of(tt).has_value() && S1.same_position(tt[0], S2) &&
            S1.same_position(tt[1], S2) && S1.same_position(tt[2], S2) &&
            S1.same_position(tt[3], S2)) {
            std::array<bounded::Point, 4> c;
            for (int k = 0; k < 4; ++k) c[k] = S1.dd_exact(tt[k]);
            bounded::Point X = c[0];
            for (int k = 1; k < 4; ++k) {
                X = X + bounded::of(b[index_in(t, tt[k])]) * (c[k] - c[0]);
            }
            if (const auto exs = S1.exit_dd(X, true); !exs.empty()) {
                const Tri& f = S1.faces()[exs[0].face];
                if (fixed.count(f) && S1.same_position(f[0], S2) && S1.same_position(f[1], S2) &&
                    S1.same_position(f[2], S2)) {
                    round_bary(b, terms);
                    return;
                }
            }
        }
        exact_core(S1, S2, tt, t, b, forward);
        round_bary(b, terms);
    }
    /// map_dd()'s image of the point, in S2's space: false where a formula cannot be bounded;
    /// else `identity` where the point stays as it is (t and b with it), or its image Y.
    bool image_dd(
        const Tet& t,
        const DBary& b,
        const bool forward,
        bool& identity,
        bounded::Point& Y_out) const
    {
        const StarPatch& S1 = forward ? *Sb : *Sa;
        const StarPatch& S2 = forward ? *Sa : *Sb;
        const Tet& tt = S1.tets()[*S1.index_of(t)];
        // the point, from the first corner (its coordinates sum to 1 exactly)
        std::array<bounded::Point, 4> c;
        for (int k = 0; k < 4; ++k) c[k] = S1.dd_exact(tt[k]);
        bounded::Point X = c[0];
        for (int k = 1; k < 4; ++k) X = X + b[index_in(t, tt[k])] * (c[k] - c[0]);
        // Each face whose cone may hold X, and each face point across the cap X's exit may go
        // to: X may be on a boundary between cones, or its exit between the cap's pieces --
        // where map_pieces cuts the surfaces, so where their vertices are -- and the map,
        // continuous there, takes it to the same point by each. Its image is in the union of
        // the images each gives.
        const auto exits = S1.exit_dd(X);
        if (exits.empty()) return false;
        const bounded::Point& s2 = S2.dd_centre();
        std::optional<bounded::Point> Y;
        const auto join = [&](const bounded::Point& y) { Y = Y ? bounded::hull(*Y, y) : y; };
        identity = true;
        for (const auto& ex : exits) {
            const Tri& f = S1.faces()[ex.face];
            const bool is_fixed = fixed.count(f) > 0;
            if (is_fixed && S1.same_centre(S2) && S2.index_of(tt).has_value() &&
                S1.same_position(f[0], S2) && S1.same_position(f[1], S2) &&
                S1.same_position(f[2], S2) && S1.same_position(tt[0], S2) &&
                S1.same_position(tt[1], S2) && S1.same_position(tt[2], S2) &&
                S1.same_position(tt[3], S2)) {
                // the identity on the cone over a face that stays, from a centre that stays
                join(X);
                continue;
            }
            identity = false;
            // the exit point on the same face after with the same coordinates, or across the
            // cap, by its map in double-doubles where it has one; as far in
            std::vector<DFacePoint> across;
            if (is_fixed) {
                across.emplace_back(f, ex.w);
            } else {
                if (cap.dd) across = cap.dd(f, ex.w, forward);
                if (across.empty()) return false;
            }
            for (const auto& [g, wg] : across) {
                const bounded::Point g0 = S2.dd_exact(g[0]);
                const bounded::Point q =
                    g0 + wg[1] * (S2.dd_exact(g[1]) - g0) + wg[2] * (S2.dd_exact(g[2]) - g0);
                join(s2 + ex.t * (q - s2));
            }
        }
        if (!identity) Y_out = *Y;
        return true;
    }
    bool map_dd(Tet& t, DBary& b, const bool forward) const override
    {
        bool identity = true;
        bounded::Point Y;
        if (!image_dd(t, b, forward, identity, Y)) return false;
        if (identity) return true;
        const StarPatch& S2 = forward ? *Sa : *Sb;
        const auto loc = S2.locate_dd(Y);
        if (!loc) return false;
        t = S2.tets()[loc->first];
        b = loc->second;
        return true;
    }
    bool map_dd_all(
        const Tet& t,
        const DBary& b,
        const bool forward,
        std::vector<std::pair<Tet, DBary>>& out) const override
    {
        bool identity = true;
        bounded::Point Y;
        if (!image_dd(t, b, forward, identity, Y)) return false;
        if (identity) {
            out.assign(1, {t, b});
            return true;
        }
        // Y in the tet holding it strictly inside, or else in each tet that may hold it (on a
        // face between them, where the map's image of a surface vertex can be)
        const StarPatch& S2 = forward ? *Sa : *Sb;
        const auto locs = S2.locate_dd_all(Y);
        if (locs.empty()) return false;
        out.clear();
        for (const auto& [k, l] : locs) out.emplace_back(S2.tets()[k], l);
        return true;
    }
    /// X (in S1's space, in the patch) through the radial map, exactly: its image in S2's space.
    QPoint image_of(const StarPatch& S1, const StarPatch& S2, const QPoint& X, const bool forward)
        const
    {
        using Q = wmtk::Rational;
        StarPatch::ExactExit ex;
        try {
            ex = S1.exit(X);
        } catch (const std::runtime_error&) {
            throw Fail("radial: a point out of its patch");
        }
        const Tri& f = S1.faces()[ex.face];
        std::array<QPoint, 3> qc;
        std::array<const QPoint*, 3> qp;
        std::array<Q, 3> qw;
        if (fixed.count(f)) {
            for (int k = 0; k < 3; ++k) {
                qc[k] = S2.exact(f[k]);
                qw[k] = ex.w[k];
            }
        } else if (cap.q) {
            const auto [g, w2] = cap.q(f, ex.w, forward);
            for (int k = 0; k < 3; ++k) {
                qc[k] = S2.exact(g[k]);
                qw[k] = w2[k].get_sign() < 0 ? Q(0.) : w2[k];
            }
        } else {
            const Eigen::Vector3d wd(ex.w[0].to_double(), ex.w[1].to_double(), ex.w[2].to_double());
            const auto [g, w2] = cap(f, wd, forward);
            for (int k = 0; k < 3; ++k) {
                qc[k] = S2.exact(g[k]);
                qw[k] = to_q(std::max(w2[k], 0.));
            }
        }
        for (int k = 0; k < 3; ++k) qp[k] = &qc[k];
        const QPoint q = q_combine(qw, qp);
        const QPoint& s2 = S2.exact_centre();
        QPoint Y;
        for (int d = 0; d < 3; ++d) Y[d] = s2[d] + ex.t * (q[d] - s2[d]);
        return Y;
    }
    void map_pieces(std::vector<Piece>& pieces, const bool forward, PieceContext& ctx)
        const override
    {
        const StarPatch& S1 = forward ? *Sb : *Sa;
        const StarPatch& S2 = forward ? *Sa : *Sb;
        const int side1 = forward ? 0 : 1, side2 = 1 - side1;
        const auto name1 = [&](const PieceVertex& v) { return ctx.id_of(this, side1, v.x); };
        const auto name2 = [&](const PieceVertex& v) { return ctx.id_of(this, side2 + 2, v.x); };
        // per boundary face of S1, the pieces of it the map is affine on (the cap's cells on a
        // face that is not fixed), lifted to S1's space; the cones from the centre over them
        const QPoint& s1 = S1.exact_centre();
        const bool same_centre = QPointEq()(s1, S2.exact_centre());
        struct Cell
        {
            std::vector<QPoint> P; // the polygon on the face, in S1's space
            std::vector<int> sg;
            std::pair<Eigen::Vector3d, Eigen::Vector3d> box;
            bool identity = false;
        };
        // the cone over a polygon on face f (its corners in f's coordinates)
        const auto make_cell = [&](const std::array<QPoint, 3>& corner,
                                   const std::vector<QW>& poly,
                                   const bool identity) {
            Cell c;
            c.identity = identity;
            QPoint mid = {{Rat(0.), Rat(0.), Rat(0.)}};
            for (const QW& w : poly) {
                QPoint x = {{Rat(0.), Rat(0.), Rat(0.)}};
                for (int i = 0; i < 3; ++i) {
                    for (int d = 0; d < 3; ++d) x[d] = x[d] + w[i] * corner[i][d];
                }
                for (int d = 0; d < 3; ++d) mid[d] = mid[d] + x[d];
                c.P.push_back(std::move(x));
            }
            const Rat n(double(poly.size()));
            for (int d = 0; d < 3; ++d) mid[d] = mid[d] / n;
            QPoint inside;
            for (int d = 0; d < 3; ++d) inside[d] = (s1[d] + mid[d]) * Rat(0.5);
            c.sg.resize(c.P.size(), 0);
            for (size_t i = 0; i < c.P.size(); ++i) {
                c.sg[i] = exact_det_sign(s1, c.P[i], c.P[(i + 1) % c.P.size()], inside);
            }
            std::vector<PieceVertex> pv;
            pv.reserve(c.P.size() + 1);
            for (const auto& x : c.P) pv.push_back(PieceVertex{0, QBary{}, x});
            pv.push_back(PieceVertex{0, QBary{}, s1});
            c.box = box_of(pv);
            return c;
        };
        // per boundary face: the cone over it, and -- built only when a piece meets that cone --
        // the cones over the cap's cells on it, where the map is affine
        struct FaceCone
        {
            Tri f;
            std::array<QPoint, 3> corner;
            Cell whole;
            bool split = false; // the cap's cells are needed (a face that is not fixed)
            bool built = false;
            std::vector<Cell> parts;
        };
        std::vector<FaceCone> faces;
        const std::vector<QW> whole_face = {
            QW{{Rat(1.), Rat(0.), Rat(0.)}},
            QW{{Rat(0.), Rat(1.), Rat(0.)}},
            QW{{Rat(0.), Rat(0.), Rat(1.)}}};
        for (size_t k = 0; k < S1.faces().size(); ++k) {
            FaceCone fc;
            fc.f = S1.faces()[k];
            const bool is_fixed = fixed.count(fc.f) > 0;
            const bool id_face = same_centre && is_fixed &&
                                 QPointEq()(S1.exact(fc.f[0]), S2.exact(fc.f[0])) &&
                                 QPointEq()(S1.exact(fc.f[1]), S2.exact(fc.f[1])) &&
                                 QPointEq()(S1.exact(fc.f[2]), S2.exact(fc.f[2]));
            fc.corner = {{S1.exact(fc.f[0]), S1.exact(fc.f[1]), S1.exact(fc.f[2])}};
            fc.whole = make_cell(fc.corner, whole_face, id_face);
            fc.split = !is_fixed && bool(cap.cells);
            faces.push_back(std::move(fc));
        }
        const auto parts_of = [&](FaceCone& fc) -> const std::vector<Cell>& {
            if (!fc.built) {
                for (const auto& poly : cap.cells(fc.f, forward))
                    fc.parts.push_back(make_cell(fc.corner, poly, false));
                fc.built = true;
            }
            return fc.parts;
        };
        const auto clip_cell = [&](std::vector<PieceVertex> sub, const Cell& c) {
            for (size_t i = 0; i < c.P.size() && !sub.empty(); ++i) {
                if (c.sg[i] == 0) continue; // a repeated corner
                sub = clip_plane(sub, s1, c.P[i], c.P[(i + 1) % c.P.size()], c.sg[i], name1);
            }
            return sub;
        };
        const size_t n2 = S2.tets().size();
        std::vector<std::array<QPoint, 4>> s2_q(n2);
        std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> s2_box(n2);
        for (size_t t = 0; t < n2; ++t) {
            const Tet& t2 = S2.tets()[t];
            s2_q[t] = {{S2.exact(t2[0]), S2.exact(t2[1]), S2.exact(t2[2]), S2.exact(t2[3])}};
            std::vector<PieceVertex> tb;
            tb.reserve(4);
            for (const auto& x : s2_q[t]) tb.push_back(PieceVertex{0, QBary{}, x});
            s2_box[t] = box_of(tb);
        }
        std::unordered_map<uint32_t, QPoint> image; // by vertex id
        std::unordered_map<uint64_t, QBary> bary_cache; // by vertex id and tet of S2
        std::vector<std::optional<QTetFrame>> s2_frame(S2.tets().size());
        std::vector<std::optional<TetPlanes>> s2_planes(n2);
        const auto get_s2_planes = [&](const size_t ti) -> const TetPlanes& {
            if (!s2_planes[ti]) {
                const auto& q2 = s2_q[ti];
                s2_planes[ti].emplace(
                    std::array<const QPoint*, 4>{{&q2[0], &q2[1], &q2[2], &q2[3]}});
            }
            return *s2_planes[ti];
        };
        std::vector<Piece> out;
        for (Piece& pc : pieces) {
            const Tet& tt = S1.tets()[*S1.index_of(pc.t)];
            const std::array<QPoint, 4> corners = {
                {S1.exact(tt[0]), S1.exact(tt[1]), S1.exact(tt[2]), S1.exact(tt[3])}};
            const std::array<const QPoint*, 4> cp = {
                {&corners[0], &corners[1], &corners[2], &corners[3]}};
            for (auto& v : pc.v) {
                std::array<Rat, 4> w;
                for (int k = 0; k < 4; ++k) w[k] = v.b[index_in(pc.t, tt[k])];
                v.set_x(q_combine(w, cp));
                ctx.seed(this, side1, v.x, v.id);
            }
            const auto pbox = box_of(pc.v);
            // Fast path: if pc meets no non-identity cone, its image is Y == X identically with
            // zero S1 cone cuts (and zero S2 tet cuts when tt itself is unchanged in S2).
            if (same_centre) {
                bool hits_moving = false;
                for (const FaceCone& fc : faces) {
                    if (fc.whole.identity || !boxes_meet(pbox, fc.whole.box)) continue;
                    if (!clip_cell(pc.v, fc.whole).empty()) {
                        hits_moving = true;
                        break;
                    }
                }
                if (!hits_moving) {
                    if (const auto idx2 = S2.index_of(tt)) {
                        const Tet& t2 = S2.tets()[*idx2];
                        if (QPointEq()(S1.exact(t2[0]), S2.exact(t2[0])) &&
                            QPointEq()(S1.exact(t2[1]), S2.exact(t2[1])) &&
                            QPointEq()(S1.exact(t2[2]), S2.exact(t2[2])) &&
                            QPointEq()(S1.exact(t2[3]), S2.exact(t2[3]))) {
                            Piece q{t2, pc.v, pc.poly};
                            for (auto& v : q.v) {
                                QBary nb;
                                for (int k = 0; k < 4; ++k) nb[k] = v.b[index_in(pc.t, t2[k])];
                                v.b = std::move(nb);
                                ctx.seed(this, side2 + 2, v.x, v.id);
                            }
                            out.push_back(std::move(q));
                            continue;
                        }
                    }
                    for (const auto& v : pc.v) ctx.seed(this, side2 + 2, v.x, v.id);
                    for (size_t ti = 0; ti < n2; ++ti) {
                        if (!boxes_meet(pbox, s2_box[ti])) continue;
                        const auto& q2 = s2_q[ti];
                        auto in = clip_tet(pc.v, get_s2_planes(ti), name2);
                        if (in.empty()) continue;
                        for (auto& v : in) {
                            const uint64_t bkey = (uint64_t(v.id) << 20) ^ uint64_t(ti);
                            auto it = bary_cache.find(bkey);
                            if (it == bary_cache.end()) {
                                if (!s2_frame[ti])
                                    s2_frame[ti] = q_frame(q2[0], q2[1], q2[2], q2[3]);
                                if (s2_frame[ti]->flat) throw Fail("radial: a flat tet");
                                it = bary_cache.emplace(bkey, q_barycentric(*s2_frame[ti], v.x))
                                         .first;
                            }
                            v.b = it->second;
                        }
                        out.push_back(Piece{S2.tets()[ti], std::move(in), pc.poly});
                    }
                    continue;
                }
            }
            // the piece's parts: in each face's cone, then in each of the cap's cells there
            std::vector<std::pair<std::vector<PieceVertex>, const Cell*>> parts;
            for (FaceCone& fc : faces) {
                if (!boxes_meet(pbox, fc.whole.box)) continue;
                auto in_cone = clip_cell(pc.v, fc.whole);
                if (in_cone.empty()) continue;
                if (!fc.split) {
                    parts.emplace_back(std::move(in_cone), &fc.whole);
                    continue;
                }
                const auto cbox = box_of(in_cone);
                for (const Cell& c : parts_of(fc)) {
                    if (!boxes_meet(cbox, c.box)) continue;
                    auto in_cell = clip_cell(in_cone, c);
                    if (!in_cell.empty()) parts.emplace_back(std::move(in_cell), &c);
                }
            }
            for (auto& [sub, cp_] : parts) {
                const Cell& c = *cp_;
                // the cell's piece mapped: each vertex by the point map, once
                std::vector<PieceVertex> img;
                img.reserve(sub.size());
                for (const auto& v : sub) {
                    auto it = image.find(v.id);
                    if (it == image.end()) {
                        QPoint Y;
                        if (c.identity) {
                            Y = v.x;
                        } else {
                            try {
                                Y = image_of(S1, S2, v.x, forward);
                            } catch (const std::runtime_error&) {
                                throw Fail("radial: a vertex out of its patch");
                            }
                        }
                        it = image.emplace(v.id, std::move(Y)).first;
                        ctx.seed(this, side2 + 2, it->second, v.id);
                    }
                    img.push_back(PieceVertex{v.id, QBary{}, it->second});
                }
                // If the mapped corners of a >3-gon bend slightly across two surface-chart boundary
                // walls, split `sub` on its exact coplanar corners before 3D tet clipping so every
                // clipped polygon lies in a single exact plane.
                bool img_coplanar = true;
                for (size_t k2 = 3; k2 < img.size() && img_coplanar; ++k2) {
                    if (qdet(img[0].x, img[1].x, img[2].x, img[k2].x).get_sign() != 0) {
                        img_coplanar = false;
                    }
                }
                std::vector<std::vector<PieceVertex>> imgs;
                if (img_coplanar) {
                    imgs.push_back(std::move(img));
                } else {
                    std::vector<uint32_t> order(sub.size());
                    for (size_t k2 = 0; k2 < sub.size(); ++k2) order[k2] = uint32_t(k2);
                    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
                        return sub[a].id < sub[b].id;
                    });
                    std::vector<uint32_t> rank_of(sub.size());
                    std::vector<QPoint> rank_pos(sub.size());
                    std::vector<PieceVertex> rank_img(sub.size());
                    for (size_t r = 0; r < sub.size(); ++r) {
                        rank_of[order[r]] = uint32_t(r);
                        rank_pos[r] = sub[order[r]].x;
                        rank_img[r] = img[order[r]];
                    }
                    std::vector<uint32_t> loop(sub.size());
                    for (size_t k2 = 0; k2 < sub.size(); ++k2) loop[k2] = rank_of[k2];
                    for (const auto& tri : triangulate_convex(std::move(loop), rank_pos)) {
                        imgs.push_back({rank_img[tri[0]], rank_img[tri[1]], rank_img[tri[2]]});
                    }
                }
                // and cut by S2's tets
                for (const auto& im : imgs) {
                    const auto ibox = box_of(im);
                    for (size_t ti = 0; ti < n2; ++ti) {
                        if (!boxes_meet(ibox, s2_box[ti])) continue;
                        const auto& q2 = s2_q[ti];
                        auto in = clip_tet(im, get_s2_planes(ti), name2);
                        if (in.empty()) continue;
                        for (auto& v : in) {
                            // a vertex's coordinates in a tet once, however many pieces share it
                            const uint64_t key = (uint64_t(v.id) << 20) ^ uint64_t(ti);
                            auto it = bary_cache.find(key);
                            if (it == bary_cache.end()) {
                                if (!s2_frame[ti])
                                    s2_frame[ti] = q_frame(q2[0], q2[1], q2[2], q2[3]);
                                if (s2_frame[ti]->flat) throw Fail("radial: a flat tet");
                                it = bary_cache.emplace(key, q_barycentric(*s2_frame[ti], v.x))
                                         .first;
                            }
                            v.b = it->second;
                        }
                        out.push_back(Piece{S2.tets()[ti], std::move(in), pc.poly});
                    }
                }
            }
        }
        pieces = std::move(out);
    }
    /// The radial map exactly: (t, b), b exact in t's order, to the tet of S2 holding the image
    /// and its exact coordinates; across the cap by the cap map's exact form where it has one.
    void exact_core(
        const StarPatch& S1,
        const StarPatch& S2,
        const Tet& tt,
        Tet& t,
        QBary& b,
        const bool forward) const
    {
        using Q = wmtk::Rational;
        std::array<Q, 4> w;
        std::array<QPoint, 4> corners;
        std::array<const QPoint*, 4> cp;
        for (int k = 0; k < 4; ++k) {
            w[k] = b[index_in(t, tt[k])];
            if (w[k].get_sign() < 0) w[k] = Q(0.);
            corners[k] = S1.exact(tt[k]);
            cp[k] = &corners[k];
        }
        const QPoint X = q_combine(w, cp);
        if (QPointEq()(S1.exact_centre(), S2.exact_centre()) && S2.index_of(tt).has_value() &&
            QPointEq()(S1.exact(tt[0]), S2.exact(tt[0])) &&
            QPointEq()(S1.exact(tt[1]), S2.exact(tt[1])) &&
            QPointEq()(S1.exact(tt[2]), S2.exact(tt[2])) &&
            QPointEq()(S1.exact(tt[3]), S2.exact(tt[3]))) {
            StarPatch::ExactExit ex;
            try {
                ex = S1.exit(X);
            } catch (const std::runtime_error&) {
                throw Fail("radial: a point out of its patch");
            }
            const Tri& f = S1.faces()[ex.face];
            if (fixed.count(f) && QPointEq()(S1.exact(f[0]), S2.exact(f[0])) &&
                QPointEq()(S1.exact(f[1]), S2.exact(f[1])) &&
                QPointEq()(S1.exact(f[2]), S2.exact(f[2]))) {
                return;
            }
        }
        const QPoint Y = image_of(S1, S2, X, forward);
        const auto loc = S2.locate_exact(Y);
        if (!loc) throw Fail("radial: an image out of its patch");
        t = S2.tets()[loc->first];
        b = loc->second;
    }
    size_t bytes() const override
    {
        // a std::set node: the face and about four pointers
        return sizeof(*this) + Sb->bytes() + (Sa != Sb ? Sa->bytes() : 0) + fixed.size() * 48;
    }
};

/// An edge or face split at a point m of it, which changes nothing in space: done on barycentric
/// coordinates alone (a point's piece is the one replacing the corner of the split simplex it is
/// nearest the opposite of).
struct SplitPair : Pair
{
    std::map<Tet, Tet> removed, split; // by sorted vertices
    std::vector<Vid> common;
    Vid m = 0;

    bool has(const Tet& t, const bool forward) const override
    {
        return (forward ? removed : split).count(sorted(t)) > 0;
    }
    void map(Tet& t, Eigen::Vector4d& b, const bool forward) const override
    {
        std::map<Vid, double> lam;
        for (int k = 0; k < 4; ++k) lam[t[k]] = b[k];
        const auto in_common = [this](Vid v) {
            return std::find(common.begin(), common.end(), v) != common.end();
        };
        std::map<Vid, double> nb;
        Tet nt;
        if (forward) {
            Vid lo = common[0];
            for (const Vid v : common) {
                if (lam[v] < lam[lo]) lo = v;
            }
            nt = t;
            std::replace(nt.begin(), nt.end(), lo, m);
            for (const Vid v : t) {
                if (v != lo) nb[v] = lam[v] - (in_common(v) ? lam[lo] : 0);
            }
            nb[m] = double(common.size()) * lam[lo];
            nt = split.at(sorted(nt));
        } else {
            const double share = lam[m] / double(common.size());
            std::set<Vid> want;
            for (const Vid v : t) {
                if (v != m) want.insert(v);
            }
            for (const Vid v : common) want.insert(v);
            const auto it = std::find_if(removed.begin(), removed.end(), [&](const auto& kv) {
                return std::set<Vid>(kv.first.begin(), kv.first.end()) == want;
            });
            if (it == removed.end()) throw Fail("split: no tet to unsplit into");
            nt = it->second;
            for (const Vid v : nt) nb[v] = (lam.count(v) ? lam[v] : 0) + (in_common(v) ? share : 0);
        }
        for (int k = 0; k < 4; ++k) b[k] = nb[nt[k]];
        t = nt;
    }
    void map_pieces(std::vector<Piece>& pieces, const bool forward, PieceContext& ctx)
        const override
    {
        const auto in_common = [this](Vid v) {
            return std::find(common.begin(), common.end(), v) != common.end();
        };
        const Rat n_common = Rat(double(common.size()));
        std::vector<Piece> out;
        for (Piece& pc : pieces) {
            // a cut's vertex named by its canonical non-zero (Vid, Rat) barycentric support, so
            // two tets sharing a face or edge name the same cut point identically
            const auto name = [&](const PieceVertex& v) {
                return ctx.id_of_bary(this, forward ? 4 : 5, pc.t, v.b); // NOLINT
            };
            if (!forward) {
                // back: one tet into its parent, affine
                const Vid mv = m;
                std::set<Vid> want;
                for (const Vid v : pc.t) {
                    if (v != mv) want.insert(v);
                }
                for (const Vid v : common) want.insert(v);
                const auto it = std::find_if(removed.begin(), removed.end(), [&](const auto& kv) {
                    return std::set<Vid>(kv.first.begin(), kv.first.end()) == want;
                });
                if (it == removed.end()) throw Fail("split: no tet to unsplit into");
                const Tet nt = it->second;
                Piece q{nt, {}, pc.poly};
                for (const auto& v : pc.v) {
                    std::map<Vid, Rat> lam;
                    for (int k = 0; k < 4; ++k) lam[pc.t[k]] = v.b[k];
                    const Rat share = lam[mv] / n_common;
                    PieceVertex w{v.id, QBary{}, v.x};
                    for (int k = 0; k < 4; ++k) {
                        Rat x = lam.count(nt[k]) ? lam[nt[k]] : Rat(0.);
                        if (in_common(nt[k])) x = x + share;
                        w.b[k] = x;
                    }
                    q.v.push_back(std::move(w));
                }
                out.push_back(std::move(q));
                continue;
            }
            // forward: the cell of each corner u of the split simplex -- where its coordinate
            // is the smallest of theirs (ties to the first, as map() takes them) -- into the
            // tet replacing u by m
            for (size_t iu = 0; iu < common.size(); ++iu) {
                const Vid u = common[iu];
                std::vector<PieceVertex> sub = pc.v;
                for (size_t iv = 0; iv < common.size() && !sub.empty(); ++iv) {
                    if (iv == iu) continue;
                    const Vid v = common[iv];
                    std::vector<Rat> val;
                    for (const auto& pv : sub)
                        val.push_back(pv.b[index_in(pc.t, v)] - pv.b[index_in(pc.t, u)]);
                    sub = clip_half(sub, val, iu < iv ? 1 : -1, name);
                }
                if (sub.empty()) continue;
                Tet nt = pc.t;
                std::replace(nt.begin(), nt.end(), u, m);
                nt = split.at(sorted(nt));
                Piece q{nt, {}, pc.poly};
                for (const auto& v : sub) {
                    std::map<Vid, Rat> lam;
                    for (int k = 0; k < 4; ++k) lam[pc.t[k]] = v.b[k];
                    PieceVertex w{v.id, QBary{}, v.x};
                    for (int k = 0; k < 4; ++k) {
                        const Vid x = nt[k];
                        if (x == m) {
                            w.b[k] = n_common * lam[u];
                        } else {
                            w.b[k] = in_common(x) ? lam[x] - lam[u] : lam[x];
                        }
                    }
                    q.v.push_back(std::move(w));
                }
                out.push_back(std::move(q));
            }
        }
        pieces = std::move(out);
    }
    /// map_dd() forward, into the piece of the common corner lo (the one whose coordinate is
    /// least): its tet and coordinates by that piece's formula; false if it has no such piece.
    bool forward_at(
        const Tet& t,
        std::map<Vid, bounded::Bounded>& lam,
        const Vid lo,
        Tet& t_out,
        DBary& b_out) const
    {
        const auto in_common = [this](Vid v) {
            return std::find(common.begin(), common.end(), v) != common.end();
        };
        std::map<Vid, bounded::Bounded> nb;
        Tet nt = t;
        std::replace(nt.begin(), nt.end(), lo, m);
        for (const Vid v : t) {
            if (v != lo) nb[v] = in_common(v) ? lam[v] - lam[lo] : lam[v];
        }
        nb[m] = bounded::Bounded(double(common.size())) * lam[lo];
        const auto it = split.find(sorted(nt));
        if (it == split.end()) return false;
        nt = it->second;
        for (int k = 0; k < 4; ++k) b_out[k] = nb[nt[k]];
        t_out = nt;
        return true;
    }
    bool map_dd_all(
        const Tet& t,
        const DBary& b,
        const bool forward,
        std::vector<std::pair<Tet, DBary>>& out) const override
    {
        if (!forward) return Pair::map_dd_all(t, b, forward, out);
        // the piece of each common corner whose coordinate may be the least (none provably
        // greater than another's): one where the bounds tell; more at a tie, on the face between
        // the pieces, where the map is continuous
        std::map<Vid, bounded::Bounded> lam;
        for (int k = 0; k < 4; ++k) lam[t[k]] = b[k];
        out.clear();
        for (const Vid lo : common) {
            bool above = false;
            for (const Vid v : common) {
                above = above || (v != lo && (lam[lo] - lam[v]).sign() > 0);
            }
            if (above) continue;
            Tet nt;
            DBary nb;
            if (!forward_at(t, lam, lo, nt, nb)) return false;
            out.emplace_back(nt, nb);
        }
        return !out.empty();
    }
    bool map_dd(Tet& t, DBary& b, const bool forward) const override
    {
        // as map_q(), in double-doubles; the smallest of the common corners' coordinates only
        // where the bounds tell it
        std::map<Vid, bounded::Bounded> lam;
        for (int k = 0; k < 4; ++k) lam[t[k]] = b[k];
        if (forward) {
            Vid lo = common[0];
            for (const Vid v : common) {
                if (v == lo) continue;
                const int s = (lam[v] - lam[lo]).sign();
                if (s == 0) return false; // a tie or too close to tell (map_dd_all takes each)
                if (s < 0) lo = v;
            }
            return forward_at(t, lam, lo, t, b);
        }
        const auto in_common = [this](Vid v) {
            return std::find(common.begin(), common.end(), v) != common.end();
        };
        bounded::Bounded share;
        if (!bounded::divide(lam[m], bounded::Bounded(double(common.size())), share)) return false;
        std::set<Vid> want;
        for (const Vid v : t) {
            if (v != m) want.insert(v);
        }
        for (const Vid v : common) want.insert(v);
        const auto it = std::find_if(removed.begin(), removed.end(), [&](const auto& kv) {
            return std::set<Vid>(kv.first.begin(), kv.first.end()) == want;
        });
        if (it == removed.end()) return false;
        const Tet nt = it->second;
        std::map<Vid, bounded::Bounded> nb;
        for (const Vid v : nt) {
            bounded::Bounded x = lam.count(v) ? lam[v] : bounded::Bounded(0.);
            if (in_common(v)) x = x + share;
            nb[v] = x;
        }
        for (int k = 0; k < 4; ++k) b[k] = nb[nt[k]];
        t = nt;
        return true;
    }
    void map_q(Tet& t, QBary& b, const bool forward, const size_t terms) const override
    {
        // as map(), in rationals: it only moves shares of coordinates around, exactly
        std::map<Vid, Rat> lam;
        for (int k = 0; k < 4; ++k) lam[t[k]] = b[k];
        const auto in_common = [this](Vid v) {
            return std::find(common.begin(), common.end(), v) != common.end();
        };
        std::map<Vid, Rat> nb;
        Tet nt;
        const Rat n_common = Rat(double(common.size()));
        if (forward) {
            Vid lo = common[0];
            for (const Vid v : common) {
                if (lam[v] < lam[lo]) lo = v;
            }
            nt = t;
            std::replace(nt.begin(), nt.end(), lo, m);
            for (const Vid v : t) {
                if (v != lo) nb[v] = in_common(v) ? lam[v] - lam[lo] : lam[v];
            }
            nb[m] = n_common * lam[lo];
            nt = split.at(sorted(nt));
        } else {
            const Rat share = lam[m] / n_common;
            std::set<Vid> want;
            for (const Vid v : t) {
                if (v != m) want.insert(v);
            }
            for (const Vid v : common) want.insert(v);
            const auto it = std::find_if(removed.begin(), removed.end(), [&](const auto& kv) {
                return std::set<Vid>(kv.first.begin(), kv.first.end()) == want;
            });
            if (it == removed.end()) throw Fail("split: no tet to unsplit into");
            nt = it->second;
            for (const Vid v : nt) {
                Rat x = lam.count(v) ? lam[v] : Rat(0.);
                if (in_common(v)) x = x + share;
                nb[v] = x;
            }
        }
        for (int k = 0; k < 4; ++k) b[k] = nb[nt[k]];
        t = nt;
        round_bary(b, terms);
    }
    size_t bytes() const override
    {
        return sizeof(*this) + (removed.size() + split.size()) * 64 + common.size() * sizeof(Vid);
    }
};

/// One side of a collapse through the exact atlas (volume_atlas.hpp), the side's tets before
/// and after in the operation's naming: a point goes from its tet and coordinates to its exact
/// position, through the atlas in exact rationals, and is located exactly in the tet of the
/// other side holding its image. The atlas lays f_k out as the surface map's cell does, so a
/// point of a tracked face maps as the cell maps it, and the identity on the side's other faces.
struct AtlasPair : Pair
{
    std::shared_ptr<const atlas::CollapseAtlas> A;
    Tets Tb, Ta;
    std::map<Tet, size_t> kb, ka; // sorted -> index
    /// The operation's positions (the same before and after at every vertex of the side's tets
    /// after), exactly and rounded.
    std::vector<atlas::QVec> Pq;
    Positions P;
    /// The side's boundary before: for keeps_surface().
    volume::Faces boundary_before;

    bool has(const Tet& t, const bool forward) const override
    {
        return (forward ? kb : ka).count(sorted(t)) > 0;
    }
    void map(Tet& t, Eigen::Vector4d& b, const bool forward) const override
    {
        QBary q = bary_q(b);
        map_core(t, q, forward);
        b = bary_d(q);
    }
    void map_q(Tet& t, QBary& b, const bool forward, const size_t terms) const override
    {
        map_core(t, b, forward);
        round_bary(b, terms);
    }
    void map_pieces(std::vector<Piece>& pieces, const bool forward, PieceContext& ctx)
        const override
    {
        // affine on each of the atlas's tets on this side intersected with the preimage of each
        // of its tets on the other: cut in space by the first, in the parameter domain by the
        // second, then into this pair's tets on the other side
        const Tets& TB = forward ? A->before() : A->after();
        const Tets& TA = forward ? A->after() : A->before();
        const Tets& T2 = forward ? Ta : Tb;
        const auto& Xq = A->physical_exact();
        const auto& Uq = A->parameter_exact();
        const int side = forward ? 0 : 1;
        const auto name_x = [&](const PieceVertex& v) { return ctx.id_of(this, side, v.x); };
        const auto name_u = [&](const PieceVertex& v) { return ctx.id_of(this, side + 6, v.x); };
        const auto name_y = [&](const PieceVertex& v) { return ctx.id_of(this, side + 8, v.x); };
        const auto corners = [](const std::vector<atlas::QVec>& P, const Tet& t) {
            return std::array<const QPoint*, 4>{{&P[t[0]], &P[t[1]], &P[t[2]], &P[t[3]]}};
        };
        const auto box4 = [](const std::array<const QPoint*, 4>& c) {
            std::vector<PieceVertex> v;
            for (const QPoint* x : c) v.push_back(PieceVertex{0, QBary{}, *x});
            return box_of(v);
        };
        std::vector<Piece> out;
        for (Piece& pc : pieces) {
            for (auto& v : pc.v) {
                std::array<Rat, 4> w;
                std::array<const QPoint*, 4> cp;
                for (int k = 0; k < 4; ++k) {
                    w[k] = v.b[k];
                    cp[k] = &Pq[pc.t[k]];
                }
                v.set_x(q_combine(w, cp));
                ctx.seed(this, side, v.x, v.id);
            }
            const auto pbox = box_of(pc.v);
            for (const Tet& tb : TB) {
                const auto cb = corners(Xq, tb);
                if (!boxes_meet(pbox, box4(cb))) continue;
                auto sub = clip_tet(pc.v, cb, name_x);
                if (sub.empty()) continue;
                // into the parameter domain, affinely on tb
                const auto ub = corners(Uq, tb);
                std::vector<PieceVertex> par;
                for (const auto& v : sub) {
                    const auto l = q_barycentric(v.x, *cb[0], *cb[1], *cb[2], *cb[3]);
                    if (!l) throw Fail("atlas: a flat tet");
                    std::array<Rat, 4> w = *l;
                    const QPoint u = q_combine(w, ub);
                    ctx.seed(this, side + 6, u, v.id);
                    par.push_back(PieceVertex{v.id, QBary{}, u});
                }
                const auto ubox = box_of(par);
                for (const Tet& ta : TA) {
                    const auto ua = corners(Uq, ta);
                    if (!boxes_meet(ubox, box4(ua))) continue;
                    auto psub = clip_tet(par, ua, name_u);
                    if (psub.empty()) continue;
                    // back into space, affinely on ta
                    const auto ca = corners(Xq, ta);
                    std::vector<PieceVertex> img;
                    for (const auto& v : psub) {
                        const auto l = q_barycentric(v.x, *ua[0], *ua[1], *ua[2], *ua[3]);
                        if (!l) throw Fail("atlas: a flat parameter tet");
                        std::array<Rat, 4> w = *l;
                        const QPoint y = q_combine(w, ca);
                        ctx.seed(this, side + 8, y, v.id);
                        img.push_back(PieceVertex{v.id, QBary{}, y});
                    }
                    const auto ibox = box_of(img);
                    for (const Tet& t2 : T2) {
                        const auto c2 = corners(Pq, t2);
                        if (!boxes_meet(ibox, box4(c2))) continue;
                        auto in = clip_tet(img, c2, name_y);
                        if (in.empty()) continue;
                        for (auto& v : in) {
                            const auto l = q_barycentric(v.x, *c2[0], *c2[1], *c2[2], *c2[3]);
                            if (!l) throw Fail("atlas: a flat tet after");
                            v.b = *l;
                        }
                        out.push_back(Piece{t2, std::move(in), pc.poly});
                    }
                }
            }
        }
        pieces = std::move(out);
    }
    void map_core(Tet& t, QBary& b, const bool forward) const
    {
        using atlas::Q;
        // the point, exactly
        std::array<Q, 4> w;
        Q sum(0.);
        for (int c = 0; c < 4; ++c) {
            w[c] = b[c].get_sign() < 0 ? Q(0.) : b[c];
            sum = sum + w[c];
        }
        if (sum.get_sign() <= 0) throw Fail("atlas: a point with no coordinates");
        atlas::QVec x = {{Q(0.), Q(0.), Q(0.)}};
        for (int c = 0; c < 4; ++c) {
            const Q wc = w[c] / sum;
            for (int d = 0; d < 3; ++d) x[d] = x[d] + wc * Pq[t[c]][d];
        }
        atlas::QVec y;
        const auto where = forward ? A->to_after_exact(x, &y) : A->to_before_exact(x, &y);
        if (where != atlas::CollapseAtlas::Where::mapped)
            throw Fail("atlas: a point of its patch not mapped");
        // the tet of the other side holding y, exactly
        const Tets& T2 = forward ? Ta : Tb;
        const Eigen::Vector3d yd(y[0].to_double(), y[1].to_double(), y[2].to_double());
        auto det = [](const atlas::QVec& a,
                      const atlas::QVec& p1,
                      const atlas::QVec& p2,
                      const atlas::QVec& p3) {
            const Q x1 = p1[0] - a[0], y1 = p1[1] - a[1], z1 = p1[2] - a[2];
            const Q x2 = p2[0] - a[0], y2 = p2[1] - a[1], z2 = p2[2] - a[2];
            const Q x3 = p3[0] - a[0], y3 = p3[1] - a[1], z3 = p3[2] - a[2];
            return x1 * (y2 * z3 - y3 * z2) - y1 * (x2 * z3 - x3 * z2) + z1 * (x2 * y3 - x3 * y2);
        };
        // the tets whose box (grown past a rounding) holds y's rounding first: a candidate
        // filter; then every other
        for (int pass = 0; pass < 2; ++pass)
            for (const Tet& t2 : T2) {
                Eigen::Vector3d lo = P[t2[0]], hi = lo;
                for (int c = 1; c < 4; ++c) {
                    lo = lo.cwiseMin(P[t2[c]]);
                    hi = hi.cwiseMax(P[t2[c]]);
                }
                const double m = 1e-12 * ((hi - lo).maxCoeff() + hi.cwiseAbs().maxCoeff() +
                                          lo.cwiseAbs().maxCoeff());
                const bool in_box =
                    !((yd.array() < lo.array() - m) || (yd.array() > hi.array() + m)).any();
                if (in_box != (pass == 0)) continue;
                const Q v = det(Pq[t2[0]], Pq[t2[1]], Pq[t2[2]], Pq[t2[3]]);
                if (v.get_sign() == 0) continue;
                std::array<Q, 4> l;
                bool in = true;
                for (int c = 0; c < 4 && in; ++c) {
                    std::array<atlas::QVec, 4> q = {{Pq[t2[0]], Pq[t2[1]], Pq[t2[2]], Pq[t2[3]]}};
                    q[c] = y;
                    l[c] = det(q[0], q[1], q[2], q[3]) / v;
                    in = l[c].get_sign() >= 0;
                }
                if (!in) continue;
                t = t2;
                for (int c = 0; c < 4; ++c) b[c] = l[c];
                return;
            }
        throw Fail("atlas: an image in no tet of the side");
    }
    size_t bytes() const override
    {
        const auto& R = A->report();
        // the atlas's tets and positions (exact ones about 4 numbers of 32 bytes per coordinate)
        return sizeof(*this) + (R.before_tets + R.after_tets) * 16 * 2 +
               A->physical().size() * (2 * 24 + 2 * 3 * 4 * 32) + (Tb.size() + Ta.size()) * 64 +
               Pq.size() * 3 * 64 + P.size() * 24;
    }
};

/// A surface map cell's corner of a face (its coordinates in the face, doubles summing to one to
/// a rounding) exactly, summing to one exactly: negatives cleared, the largest one minus the
/// others. Then the cell maps are affine in exact arithmetic, no division by a sum, and their
/// inverses exact.
QW canonical_corner(const Eigen::Vector3d& v)
{
    if (!v.allFinite()) throw Fail("a surface map cell's corner that is not a number");
    QW q;
    int m = 0;
    for (int k = 1; k < 3; ++k) {
        if (v[k] > v[m]) m = k;
    }
    Rat rest(0.);
    for (int k = 0; k < 3; ++k) {
        if (k == m) continue;
        q[k] = Rat(std::max(v[k], 0.));
        rest = rest + q[k];
    }
    q[m] = Rat(1.) - rest;
    return q;
}

/// The surface map's local maps of an operation, by face.
struct CellIndex
{
    std::vector<const SurfaceMap::Cell*> cells;
    std::map<uint64_t, std::vector<std::pair<size_t, size_t>>> index[2];
    std::vector<std::vector<std::array<QW, 3>>> sub_q[2];
    std::vector<std::vector<std::array<DW, 3>>> sub_dd[2];

    explicit CellIndex(
        std::vector<const SurfaceMap::Cell*> cs,
        const VolumeMap::Faces* faces = nullptr)
        : cells(std::move(cs))
    {
        for (int side = 0; side < 2; ++side) {
            sub_q[side].resize(cells.size());
            sub_dd[side].resize(cells.size());
            std::map<std::pair<Vid, Vid>, std::vector<std::pair<double, std::pair<Rat, Rat>>>>
                edge_splits;
            const auto* f_list = faces ? (side == 0 ? &faces->before : &faces->after) : nullptr;
            for (size_t c = 0; c < cells.size(); ++c) {
                const auto& fs = side == 0 ? cells[c]->before : cells[c]->after;
                sub_q[side][c].resize(fs.size());
                sub_dd[side][c].resize(fs.size());
                for (size_t p = 0; p < fs.size(); ++p) {
                    index[side][fs[p].fid].emplace_back(c, p);
                    const auto* tr =
                        f_list ? VolumeMap::Faces::by_fid(*f_list, fs[p].fid) : nullptr;
                    for (int k = 0; k < 3; ++k) {
                        // the layout is taken as exact point by point (map_q(), the cap's
                        // cells): one that is not a number fails the operation here, once
                        if (!fs[p].uv[k].allFinite()) {
                            throw Fail(
                                "a surface map cell laid out with a value that is not a "
                                "number");
                        }
                        const Eigen::Vector3d& v = fs[p].sub[k];
                        QW q = canonical_corner(v);
                        if (tr) {
                            int nz_idx[3] = {0, 0, 0};
                            int nnz = 0;
                            for (int j = 0; j < 3; ++j) {
                                if (q[j].get_sign() > 0) nz_idx[nnz++] = j;
                            }
                            if (nnz == 2) {
                                const int i0 = nz_idx[0], i1 = nz_idx[1];
                                const Vid u0 = tr->stored[i0], u1 = tr->stored[i1];
                                const Vid ulo = std::min(u0, u1), uhi = std::max(u0, u1);
                                const int ilo = (u0 == ulo) ? i0 : i1;
                                const int ihi = (u0 == ulo) ? i1 : i0;
                                const double wlo = std::max(v[ilo], 0.0);
                                auto& vec = edge_splits[{ulo, uhi}];
                                bool matched = false;
                                for (const auto& [wp, qp] : vec) {
                                    if (std::abs(wlo - wp) < 1e-11) {
                                        q = {{Rat(0.), Rat(0.), Rat(0.)}};
                                        q[ilo] = qp.first;
                                        q[ihi] = qp.second;
                                        matched = true;
                                        break;
                                    }
                                }
                                if (!matched) {
                                    vec.emplace_back(wlo, std::make_pair(q[ilo], q[ihi]));
                                }
                            }
                        }
                        sub_dd[side][c][p][k] = {
                            {bounded::of(q[0]), bounded::of(q[1]), bounded::of(q[2])}};
                        sub_q[side][c][p][k] = std::move(q);
                    }
                }
            }
        }
    }
    size_t bytes() const
    {
        size_t dd_faces = 0;
        for (int side = 0; side < 2; ++side) {
            for (const auto& v : sub_dd[side]) dd_faces += v.capacity();
        }
        return sizeof(*this) + cells.capacity() * sizeof(cells[0]) +
               (index[0].size() + index[1].size()) * 80 + dd_faces * sizeof(std::array<DW, 3>);
    }
    std::set<uint64_t> fids(const int side) const
    {
        std::set<uint64_t> f;
        for (const auto& [fid, _] : index[side]) f.insert(fid);
        return f;
    }
    /// A point of face `fid` (coordinates in its stored corner order) through the cell holding
    /// it: the face it lands on, and its coordinates there. A face no cell holds keeps both, as
    /// in the surface map, which moves only the points on its cells' faces: the operation's
    /// surface edits changed it at most by moving its corners -- a surface vertex collapsed into
    /// one off the surface is a move there, and one the surface map keeps barycentric has no cell.
    std::pair<uint64_t, Eigen::Vector3d>
    map(const uint64_t fid, const Eigen::Vector3d& bs, const bool forward) const
    {
        const int src = forward ? 0 : 1;
        const auto it = index[src].find(fid);
        if (it == index[src].end()) return {fid, bs};
        double best = -std::numeric_limits<double>::infinity();
        size_t bc = 0;
        Eigen::Vector2d q = Eigen::Vector2d::Zero();
        for (const auto& [c, p] : it->second) {
            const SurfaceMap::Face& piece = forward ? cells[c]->before[p] : cells[c]->after[p];
            Eigen::Matrix3d S;
            for (int k = 0; k < 3; ++k) S.col(k) = piece.sub[k];
            const Eigen::Vector3d lam = S.partialPivLu().solve(bs);
            if (lam.minCoeff() > best) {
                best = lam.minCoeff();
                bc = c;
                q = lam[0] * piece.uv[0] + lam[1] * piece.uv[1] + lam[2] * piece.uv[2];
            }
        }
        const auto& dst = forward ? cells[bc]->after : cells[bc]->before;
        best = -std::numeric_limits<double>::infinity();
        std::pair<uint64_t, Eigen::Vector3d> out{0, Eigen::Vector3d::Zero()};
        for (const SurfaceMap::Face& g : dst) {
            const Eigen::Vector2d a = g.uv[0], e1 = g.uv[1] - a, e2 = g.uv[2] - a;
            Eigen::Matrix2d M;
            M << e1, e2;
            const Eigen::Vector2d l12 = M.partialPivLu().solve(q - a);
            Eigen::Vector3d l(1 - l12.sum(), l12[0], l12[1]);
            if (!(l.minCoeff() > best)) continue;
            best = l.minCoeff();
            l = l.cwiseMax(0.);
            l /= l.sum();
            out = {g.fid, l[0] * g.sub[0] + l[1] * g.sub[1] + l[2] * g.sub[2]};
        }
        return out;
    }
    /// map(), exactly: the cells' sub-face corners and layouts taken as exact; the piece holding
    /// the point exactly (else the one it is nearest), the face after holding its image exactly.
    std::pair<uint64_t, QW> map_q(const uint64_t fid, const QW& bs, const bool forward) const
    {
        using Q = Rat;
        const int src = forward ? 0 : 1;
        const auto it = index[src].find(fid);
        if (it == index[src].end()) return {fid, bs};
        // 3x3 and 2x2 solves by Cramer's rule
        const auto det3 = [](const std::array<QW, 3>& c) {
            return c[0][0] * (c[1][1] * c[2][2] - c[1][2] * c[2][1]) -
                   c[1][0] * (c[0][1] * c[2][2] - c[0][2] * c[2][1]) +
                   c[2][0] * (c[0][1] * c[1][2] - c[0][2] * c[1][1]);
        };
        std::optional<std::pair<size_t, std::array<Q, 2>>> best;
        Q best_min(0.);
        for (const auto& [c, p] : it->second) {
            const SurfaceMap::Face& piece = forward ? cells[c]->before[p] : cells[c]->after[p];
            const std::array<QW, 3>& S = sub_q[src][c][p];
            const Q D = det3(S);
            if (D.get_sign() == 0) continue;
            std::array<Q, 3> lam;
            for (int k = 0; k < 3; ++k) {
                std::array<QW, 3> Sk = S;
                Sk[k] = bs;
                lam[k] = det3(Sk) / D;
            }
            // homogeneous: the corners' doubles need not sum to one, and the image is scaled to
            // sum to one, so the coordinates are too -- which makes the map back the exact inverse
            {
                const Q sum = lam[0] + lam[1] + lam[2];
                if (sum.get_sign() == 0) continue;
                for (auto& l : lam) l = l / sum;
            }
            const Q mn = std::min({lam[0], lam[1], lam[2]});
            if (best && !(mn > best_min)) continue;
            std::array<Q, 2> q = {{Q(0.), Q(0.)}};
            for (int k = 0; k < 3; ++k) {
                for (int d = 0; d < 2; ++d) q[d] = q[d] + lam[k] * Q(piece.uv[k][d]);
            }
            best = std::make_pair(c, q);
            best_min = mn;
            if (mn.get_sign() >= 0) break;
        }
        if (!best) return {fid, bs};
        const int dst_side = 1 - src;
        const auto& dst = forward ? cells[best->first]->after : cells[best->first]->before;
        const std::array<Q, 2>& q = best->second;
        std::optional<std::pair<uint64_t, QW>> out;
        Q out_min(0.);
        for (size_t gi = 0; gi < dst.size(); ++gi) {
            const SurfaceMap::Face& g = dst[gi];
            const Q ax(g.uv[0][0]), ay(g.uv[0][1]);
            const Q e1x = Q(g.uv[1][0]) - ax, e1y = Q(g.uv[1][1]) - ay;
            const Q e2x = Q(g.uv[2][0]) - ax, e2y = Q(g.uv[2][1]) - ay;
            const Q D = e1x * e2y - e1y * e2x;
            if (D.get_sign() == 0) continue;
            const Q rx = q[0] - ax, ry = q[1] - ay;
            const Q l1 = (rx * e2y - ry * e2x) / D, l2 = (e1x * ry - e1y * rx) / D;
            const std::array<Q, 3> l = {{Q(1.) - l1 - l2, l1, l2}};
            const Q mn = std::min({l[0], l[1], l[2]});
            if (out && !(mn > out_min)) continue;
            QW w = {{Q(0.), Q(0.), Q(0.)}};
            for (int k = 0; k < 3; ++k) {
                const Q lk = l[k].get_sign() < 0 ? Q(0.) : l[k];
                const QW& gk = sub_q[dst_side][best->first][gi][k];
                for (int d = 0; d < 3; ++d) w[d] = w[d] + lk * gk[d];
            }
            const Q sum = w[0] + w[1] + w[2];
            for (auto& x : w) x = x / sum;
            out = std::make_pair(g.fid, w);
            out_min = mn;
            if (mn.get_sign() >= 0) break;
        }
        if (!out) return {fid, bs};
        return *out;
    }
    /// map_q() in double-doubles: the image by each piece the point may be in (no coordinate
    /// provably of the other sign), on each face after it may land on. One where the bounds
    /// tell both, as a piece or face holding a point provably strictly inside is the only one;
    /// more where the point may be on a boundary between pieces, or its image between faces,
    /// where map_q() is continuous. None where one of them cannot be bounded.
    std::vector<std::pair<uint64_t, DW>>
    map_dd(const uint64_t fid, const DW& bs, const bool forward) const
    {
        using B = bounded::Bounded;
        const int src = forward ? 0 : 1;
        const auto it = index[src].find(fid);
        if (it == index[src].end()) return {{fid, bs}};
        const auto det3 = [](const std::array<std::array<B, 3>, 3>& c) {
            return c[0][0] * (c[1][1] * c[2][2] - c[1][2] * c[2][1]) -
                   c[1][0] * (c[0][1] * c[2][2] - c[0][2] * c[2][1]) +
                   c[2][0] * (c[0][1] * c[1][2] - c[0][2] * c[1][1]);
        };
        // the pieces the point may be in, and its coordinates by each
        std::vector<std::pair<size_t, std::array<B, 2>>> at;
        for (const auto& [c, p] : it->second) {
            const SurfaceMap::Face& piece = forward ? cells[c]->before[p] : cells[c]->after[p];
            const std::array<DW, 3>& S = sub_dd[src][c][p];
            const B D = det3(S);
            const int sd = D.sign();
            if (sd == 0) return {};
            std::array<B, 3> lam;
            bool out = false, sure = true;
            for (int k = 0; k < 3 && !out; ++k) {
                std::array<std::array<B, 3>, 3> Sk = S;
                Sk[k] = bs;
                lam[k] = det3(Sk);
                const int sk = lam[k].sign();
                if (sk == -sd) out = true;
                if (sk != sd) sure = false;
            }
            if (out) continue;
            // homogeneous, as map_q(): the coordinates scaled to sum to one
            const B sum = lam[0] + lam[1] + lam[2];
            std::array<B, 3> l;
            for (int k = 0; k < 3; ++k) {
                if (!bounded::divide(lam[k], sum, l[k])) return {};
            }
            std::array<B, 2> q = {{B(0.), B(0.)}};
            for (int k = 0; k < 3; ++k) {
                for (int d = 0; d < 2; ++d) q[d] = q[d] + l[k] * B(piece.uv[k][d]);
            }
            if (sure) {
                at.assign(1, {c, q});
                break;
            }
            at.emplace_back(c, q);
        }
        if (at.empty()) return {};
        const int dst_side = 1 - src;
        std::vector<std::pair<uint64_t, DW>> res;
        for (const auto& [cell, q] : at) {
            const auto& dst = forward ? cells[cell]->after : cells[cell]->before;
            std::vector<std::pair<uint64_t, DW>> on;
            for (size_t gi = 0; gi < dst.size(); ++gi) {
                const SurfaceMap::Face& g = dst[gi];
                const B ax(g.uv[0][0]), ay(g.uv[0][1]);
                const B e1x = B(g.uv[1][0]) - ax, e1y = B(g.uv[1][1]) - ay;
                const B e2x = B(g.uv[2][0]) - ax, e2y = B(g.uv[2][1]) - ay;
                const B D = e1x * e2y - e1y * e2x;
                const int sd = D.sign();
                if (sd == 0) return {};
                const B rx = q[0] - ax, ry = q[1] - ay;
                const B n1 = rx * e2y - ry * e2x, n2 = e1x * ry - e1y * rx;
                const B n0 = D - n1 - n2;
                const std::array<int, 3> sg = {{n0.sign(), n1.sign(), n2.sign()}};
                if (sg[0] == -sd || sg[1] == -sd || sg[2] == -sd) continue;
                std::array<B, 3> l;
                if (!bounded::divide(n0, D, l[0]) || !bounded::divide(n1, D, l[1]) ||
                    !bounded::divide(n2, D, l[2])) {
                    return {};
                }
                std::array<B, 3> w = {{B(0.), B(0.), B(0.)}};
                for (int k = 0; k < 3; ++k) {
                    const DW& gk = sub_dd[dst_side][cell][gi][k];
                    for (int d = 0; d < 3; ++d) w[d] = w[d] + l[k] * gk[d];
                }
                const B sum = w[0] + w[1] + w[2];
                for (auto& x : w) {
                    if (!bounded::divide(x, sum, x)) return {};
                }
                if (sg[0] == sd && sg[1] == sd && sg[2] == sd) {
                    on.assign(1, {g.fid, w});
                    break;
                }
                on.emplace_back(g.fid, w);
            }
            if (on.empty()) return {};
            res.insert(res.end(), on.begin(), on.end());
        }
        return res;
    }
};

/// Builds one operation's map.
class Builder
{
public:
    Builder(
        const history::VolumeEdit& e,
        const VolumeMap::Faces& faces,
        std::vector<const SurfaceMap::Cell*> cells,
        VolumeMapStats& stats,
        const VolumeMapOptions::Atlas use_atlas = VolumeMapOptions::Atlas::never)
        : m_use_atlas(use_atlas)
        , m_e(e)
        , m_faces(faces)
        , m_cells(std::move(cells))
        , m_stats(stats)
        , m_n(Vid(e.positions.size()))
    {
        m_K = e.tets;
        std::vector<uint32_t> ra;
        m_A = e.tets_after(&ra);
        for (size_t k = 0; k < m_K.size(); ++k) m_region[sorted(m_K[k])] = e.regions[k];
        for (size_t k = 0; k < m_A.size(); ++k) m_region[sorted(m_A[k])] = ra[k];
        for (const auto& t : faces.before) m_surf_b.insert(t.face);
        for (const auto& t : faces.after) m_surf_a.insert(t.face);
        m_cell_index = std::make_shared<CellIndex>(m_cells, &m_faces);
        m_Pb = e.positions;
        m_Pa = e.positions_after();
        if (e.has_exact()) {
            m_Xb = e.exact_positions();
            m_Xa = e.exact_positions_after();
            set_twin(m_Pb, m_Xb);
            set_twin(m_Pa, m_Xa);
        }
        for (const Tet& t : m_K) {
            const int o =
                m_Xb.empty() ? orient(m_Pb[t[0]], m_Pb[t[1]], m_Pb[t[2]], m_Pb[t[3]])
                             : exact_det(m_Xb[t[0]], m_Xb[t[1]], m_Xb[t[2]], m_Xb[t[3]]).get_sign();
            if (o != 0) {
                m_sign = o;
                break;
            }
        }
    }

    std::unique_ptr<VolumeMap::OpMap> build()
    {
        m_op = std::make_unique<VolumeMap::OpMap>();
        try {
            switch (m_e.op) {
            case history::VolumeOp::collapse: build_collapse(); break;
            case history::VolumeOp::smooth: build_move(); break;
            case history::VolumeOp::swap_32:
            case history::VolumeOp::swap_44:
            case history::VolumeOp::swap_56:
            case history::VolumeOp::swap_23: build_swap(); break;
            default: break;
            }
        } catch (const Fail& f) {
            // Where the surface cannot be kept (the boundary of an open sheet, a weld), the volume
            // still can: one pair over the whole operation, every face of it kept.
            m_op = std::make_unique<VolumeMap::OpMap>();
            if (!volume_only()) throw;
            ++m_stats.surface_not_kept;
            m_op->keeps_surface = false;
            m_op->shared_bytes = m_cell_index->bytes();
            return std::move(m_op);
        }
        if (!keeps_surface()) {
            ++m_stats.surface_not_kept;
            m_op->keeps_surface = false;
        }
        m_op->shared_bytes = m_cell_index->bytes();
        return std::move(m_op);
    }

private:
    // ------------------------------------------------------------------ positions, regions
    /// P with room for vertex v.
    static void make_room(Positions& P, const Vid v)
    {
        if (P.size() <= v) P.resize(size_t(v) + 1, Eigen::Vector3d::Zero());
    }
    std::optional<uint32_t> region_of(const Tets& T) const
    {
        for (const Tet& t : T) {
            const auto it = m_region.find(sorted(t));
            if (it != m_region.end()) return it->second;
        }
        return std::nullopt;
    }

    // ------------------------------------------------------------------ embeddings
    /// A star-shaped embedding of T: its real geometry P if that is one, else a fallback.
    std::shared_ptr<StarPatch> embed(const Tets& T, const Positions& P, bool force, bool& real)
    {
        if (!force) {
            // the real geometry, exactly where the history holds exact positions, however thin
            // its kernel: the radial map then evaluates it exactly where doubles cannot
            if (auto S = StarPatch::make(T, P, twin(P))) {
                if (place_centre(*S)) {
                    real = true;
                    return std::make_shared<StarPatch>(std::move(*S));
                }
            }
        }
        real = false;
        if (auto S = spherical_patch(T, P)) return S;
        for (const auto& Q : {bowl(T, P), convex(T, P)}) {
            if (!Q) continue;
            if (auto S = StarPatch::make(T, *Q)) {
                if (place_centre(*S)) return std::make_shared<StarPatch>(std::move(*S));
            }
        }
        throw Fail("no star-shaped embedding");
    }
    std::shared_ptr<StarPatch> spherical_patch(const Tets& T, const Positions& P)
    {
        const auto Q = spherical(T, P);
        if (!Q) return nullptr;
        auto S = StarPatch::make(T, *Q);
        if (!S) return nullptr;
        if (!place_centre(*S)) return nullptr;
        return std::make_shared<StarPatch>(std::move(*S));
    }
    bool real_ok(const Tets& Tb, const Tets& Ta, const Positions& Pb, const Positions& Pa) const
    {
        for (const auto& [T, P] : {std::make_pair(&Tb, &Pb), std::make_pair(&Ta, &Pa)}) {
            auto S = StarPatch::make(*T, *P, twin(*P));
            if (!S || !place_centre(*S)) return false;
        }
        return true;
    }
    /// The exact twin of positions the builder made (the history's, a decomposition's states):
    /// the same layout, exactly; nothing for positions that are their own (all doubles). A twin
    /// is kept with the positions it was made for, and serves only positions equal to them.
    const QPositions* twin(const Positions& P) const
    {
        const auto it = m_twin.find(&P);
        if (it == m_twin.end()) return nullptr;
        const Positions& kept = it->second.first;
        if (kept.size() != P.size() ||
            (!P.empty() && std::memcmp(kept.data(), P.data(), P.size() * sizeof(P[0])) != 0)) {
            return nullptr;
        }
        return &it->second.second;
    }
    /// P's twin, or P exactly.
    QPositions twin_or_exact(const Positions& P) const
    {
        if (const auto* q = twin(P)) return *q;
        return to_q(P);
    }
    void set_twin(const Positions& P, QPositions q) { m_twin[&P] = {P, std::move(q)}; }
    /// Whether doubles may evaluate a pair of these patches (RadialPair::doubles).
    static bool doubles_ok(const StarPatch& a, const StarPatch& b)
    {
        const double kWell = std::ldexp(1., -20);
        for (const StarPatch* S : {&a, &b}) {
            if (S->off_doubles() || !S->centre_is_double()) return false;
            if (!(S->conditioning() >= kWell)) return false;
        }
        return true;
    }
    void add(
        const std::string& kind,
        const Tets& Tb,
        const Tets& Ta,
        const Faces& fixed,
        const Positions& Pb,
        const Positions& Pa,
        CapFn cap,
        const bool force = false)
    {
        auto p = std::make_unique<RadialPair>();
        p->kind = kind;
        p->fixed = fixed;
        p->cap = std::move(cap);
        bool rb = false, ra = false;
        p->Sb = embed(Tb, Pb, force, rb);
        p->Sa = embed(Ta, Pa, force, ra);
        if (keys(Tb) == keys(Ta) && !(rb && ra)) {
            // One triangulation before and after (a move): one embedding serves both, a real
            // one if either side is star-shaped; outside the cap's cone a point then follows
            // its tet's affine map, whatever the embedding.
            if (!rb && ra) p->Sb = p->Sa;
            p->Sa = p->Sb;
            p->real = rb || ra;
        } else {
            if (rb && ra) {
                // a common centre makes the map the identity on the cone over the fixed faces:
                // there the map keeps volume, however thin a tet
                std::vector<Vid> ov(m_e.op_vertices.begin(), m_e.op_vertices.end());
                if (!common_centre(*p->Sb, *p->Sa, ov)) ++m_stats.two_centres;
            }
            p->real = rb && ra;
        }
        p->doubles = doubles_ok(*p->Sb, *p->Sa);
        if (!p->doubles) ++m_stats.exact_pairs;
        ++(p->real ? m_stats.real_pairs : m_stats.fallback_pairs);
        m_op->pairs.push_back(std::move(p));
    }

    // ------------------------------------------------------------------ cap maps
    /// The surface map's local map on the cap, the faces given in the pairs' naming, which
    /// `to_real_*` / `from_real_*` translate to and from the operation's faces.
    CapFn cell_cap(
        Rename to_real_b = nullptr,
        Rename from_real_b = nullptr,
        Rename to_real_a = nullptr,
        Rename from_real_a = nullptr) const
    {
        const auto cells = m_cell_index;
        const VolumeMap::Faces* F = &m_faces;
        const bool barycentric = m_cells.empty() && m_e.op == history::VolumeOp::smooth;
        CapFn out =
            [=](const Tri& face, const Eigen::Vector3d& w, const bool forward) -> FacePoint {
            if (barycentric) return {face, w}; // a move the surface map keeps barycentric
            const Rename& to_r = forward ? to_real_b : to_real_a;
            const Rename& from_r = forward ? from_real_a : from_real_b;
            const auto& src = forward ? F->before : F->after;
            const auto& dst = forward ? F->after : F->before;
            const auto [g, wg] = to_r ? to_r(face, w) : FacePoint{face, w};
            const auto* it = VolumeMap::Faces::find(src, g);
            if (!it) throw Fail("cap point on a face that is not tracked");
            Eigen::Vector3d bs;
            for (int k = 0; k < 3; ++k) bs[k] = wg[index_in(g, it->stored[k])];
            const auto [fid2, b2] = cells->map(it->fid, bs, forward);
            const auto* jt = VolumeMap::Faces::by_fid(dst, fid2);
            if (!jt) throw Fail("cap point mapped onto a face not among the tets");
            const Tri g2 = jt->face;
            const Tri& stored2 = jt->stored;
            Eigen::Vector3d w2;
            for (int k = 0; k < 3; ++k) w2[index_in(g2, stored2[k])] = b2[k];
            return from_r ? from_r(g2, w2) : FacePoint{g2, w2};
        };
        // the same exactly: the cells' layouts (doubles) taken as exact, so the cap map is one
        // piecewise linear map both ways
        const auto rename_q = [](const Rename& r, const Tri& f, const QW& w) -> QFacePoint {
            if (!r) return {f, w};
            if (r.q) return r.q(f, w);
            const auto [g, wd] =
                r(f, Eigen::Vector3d(w[0].to_double(), w[1].to_double(), w[2].to_double()));
            return {g, QW{{to_q(wd[0]), to_q(wd[1]), to_q(wd[2])}}};
        };
        out.q = [=](const Tri& face, const QW& w, const bool forward) -> QFacePoint {
            if (barycentric) return {face, w};
            const Rename& to_r = forward ? to_real_b : to_real_a;
            const Rename& from_r = forward ? from_real_a : from_real_b;
            const auto& src = forward ? F->before : F->after;
            const auto& dst = forward ? F->after : F->before;
            const auto [g, wg] = rename_q(to_r, face, w);
            const auto* it = VolumeMap::Faces::find(src, g);
            if (!it) throw Fail("cap point on a face that is not tracked");
            QW bs;
            for (int k = 0; k < 3; ++k) bs[k] = wg[index_in(g, it->stored[k])];
            const auto [fid2, b2] = cells->map_q(it->fid, bs, forward);
            const auto* jt = VolumeMap::Faces::by_fid(dst, fid2);
            if (!jt) throw Fail("cap point mapped onto a face not among the tets");
            const Tri g2 = jt->face;
            const Tri& stored2 = jt->stored;
            QW w2;
            for (int k = 0; k < 3; ++k) w2[index_in(g2, stored2[k])] = b2[k];
            return rename_q(from_r, g2, w2);
        };
        out.dd = [=](const Tri& face, const DW& w, const bool forward) -> std::vector<DFacePoint> {
            if (barycentric) return {DFacePoint{face, w}};
            const Rename& to_r = forward ? to_real_b : to_real_a;
            const Rename& from_r = forward ? from_real_a : from_real_b;
            // each branch the bounds cannot rule out, through each step
            std::vector<DFacePoint> starts = {DFacePoint{face, w}};
            if (to_r) {
                if (!to_r.dd) return {};
                starts = to_r.dd(face, w);
                if (starts.empty()) return {};
            }
            const auto& src = forward ? F->before : F->after;
            const auto& dst = forward ? F->after : F->before;
            std::vector<DFacePoint> res;
            for (const auto& [g, wg] : starts) {
                const auto* it = VolumeMap::Faces::find(src, g);
                if (!it) return {};
                DW bs;
                for (int k = 0; k < 3; ++k) bs[k] = wg[index_in(g, it->stored[k])];
                const auto rs = cells->map_dd(it->fid, bs, forward);
                if (rs.empty()) return {};
                for (const auto& [fid2, b2] : rs) {
                    const auto* jt = VolumeMap::Faces::by_fid(dst, fid2);
                    if (!jt) return {};
                    const Tri g2 = jt->face;
                    DW w2;
                    for (int k = 0; k < 3; ++k) w2[index_in(g2, jt->stored[k])] = b2[k];
                    if (!from_r) {
                        res.emplace_back(g2, w2);
                        continue;
                    }
                    if (!from_r.dd) return {};
                    const auto fr = from_r.dd(g2, w2);
                    if (fr.empty()) return {};
                    res.insert(res.end(), fr.begin(), fr.end());
                }
            }
            return res;
        };
        // The cells on which out.q is affine, in the face's coordinates: the pieces of the face
        // the surface map's cells hold, each cut by the faces after it maps onto, and by the
        // corner choices of a split face's renaming after.
        out.cells = [=](const Tri& face, const bool forward) -> std::vector<std::vector<QW>> {
            using Q = Rat;
            using Poly = std::vector<QW>;
            const QW e0{{Q(1.), Q(0.), Q(0.)}}, e1{{Q(0.), Q(1.), Q(0.)}},
                e2{{Q(0.), Q(0.), Q(1.)}};
            const std::vector<Poly> whole = {{e0, e1, e2}};
            if (barycentric) return whole;
            const Rename& to_r = forward ? to_real_b : to_real_a;
            const Rename& from_r = forward ? from_real_a : from_real_b;
            const auto& src = forward ? F->before : F->after;
            const auto& dst = forward ? F->after : F->before;
            const Tri g = rename_q(to_r, face, e0).first;
            const auto* it = VolumeMap::Faces::find(src, g);
            if (!it) throw Fail("cap cells: a face that is not tracked");
            const auto idx = cells->index[forward ? 0 : 1].find(it->fid);
            if (idx == cells->index[forward ? 0 : 1].end()) return whole;
            // the face's point w in the stored order of its real face
            const auto bs_of = [&](const QW& w) {
                const auto [gg, wg] = rename_q(to_r, face, w);
                QW bs;
                for (int k = 0; k < 3; ++k) bs[k] = wg[index_in(g, it->stored[k])];
                return bs;
            };
            // 2D clipping by an affine function's sign, by its values at the vertices
            const auto clip = [](const Poly& p, const std::function<Q(const QW&)>& f) -> Poly {
                if (p.empty()) return p;
                std::vector<Q> val;
                bool pos = false, neg = false;
                for (const QW& w : p) {
                    val.push_back(f(w));
                    pos = pos || val.back().get_sign() > 0;
                    neg = neg || val.back().get_sign() < 0;
                }
                if (!neg) return pos ? p : Poly{};
                if (!pos) return {};
                Poly o;
                for (size_t i = 0; i < p.size(); ++i) {
                    const size_t j = (i + 1) % p.size();
                    const int si = val[i].get_sign(), sj = val[j].get_sign();
                    if (si >= 0) o.push_back(p[i]);
                    if ((si > 0 && sj < 0) || (si < 0 && sj > 0)) {
                        const Q tau = val[i] / (val[i] - val[j]);
                        QW w;
                        for (int c = 0; c < 3; ++c) w[c] = p[i][c] + tau * (p[j][c] - p[i][c]);
                        o.push_back(w);
                    }
                }
                return o.size() < 3 ? Poly{} : o;
            };
            const auto det3 = [](const std::array<QW, 3>& c) {
                return c[0][0] * (c[1][1] * c[2][2] - c[1][2] * c[2][1]) -
                       c[1][0] * (c[0][1] * c[2][2] - c[0][2] * c[2][1]) +
                       c[2][0] * (c[0][1] * c[1][2] - c[0][2] * c[1][1]);
            };
            const int src_side = forward ? 0 : 1;
            const int dst_side = 1 - src_side;
            std::vector<Poly> result;
            for (const auto& [c, pi] : idx->second) {
                const SurfaceMap::Face& piece =
                    forward ? cells->cells[c]->before[pi] : cells->cells[c]->after[pi];
                const std::array<QW, 3>& S = cells->sub_q[src_side][c][pi];
                const Q D = det3(S);
                if (D.get_sign() == 0) continue;
                // the piece's coordinates of w, affine in w
                const auto lam = [&](const QW& w) {
                    const QW bs = bs_of(w);
                    std::array<Q, 3> l;
                    for (int k = 0; k < 3; ++k) {
                        std::array<QW, 3> Sk = S;
                        Sk[k] = bs;
                        l[k] = det3(Sk) / D;
                    }
                    return l;
                };
                Poly poly = whole[0];
                for (int k = 0; k < 3 && !poly.empty(); ++k) {
                    poly = clip(poly, [&](const QW& w) { return lam(w)[k]; });
                }
                if (poly.empty()) continue;
                const auto uv = [&](const QW& w) {
                    const auto l = lam(w);
                    std::array<Q, 2> q = {{Q(0.), Q(0.)}};
                    for (int k = 0; k < 3; ++k) {
                        for (int d = 0; d < 2; ++d) q[d] = q[d] + l[k] * Q(piece.uv[k][d]);
                    }
                    return q;
                };
                const auto& after = forward ? cells->cells[c]->after : cells->cells[c]->before;
                for (size_t gi = 0; gi < after.size(); ++gi) {
                    const SurfaceMap::Face& gf = after[gi];
                    const Q ax(gf.uv[0][0]), ay(gf.uv[0][1]);
                    const Q e1x = Q(gf.uv[1][0]) - ax, e1y = Q(gf.uv[1][1]) - ay;
                    const Q e2x = Q(gf.uv[2][0]) - ax, e2y = Q(gf.uv[2][1]) - ay;
                    const Q DD = e1x * e2y - e1y * e2x;
                    if (DD.get_sign() == 0) continue;
                    const auto l_of = [&](const QW& w) {
                        const auto q = uv(w);
                        const Q rx = q[0] - ax, ry = q[1] - ay;
                        const Q l1 = (rx * e2y - ry * e2x) / DD, l2 = (e1x * ry - e1y * rx) / DD;
                        return std::array<Q, 3>{{Q(1.) - l1 - l2, l1, l2}};
                    };
                    Poly q = poly;
                    for (int k = 0; k < 3 && !q.empty(); ++k) {
                        q = clip(q, [&](const QW& w) { return l_of(w)[k]; });
                    }
                    if (q.empty()) continue;
                    const auto* jt = VolumeMap::Faces::by_fid(dst, gf.fid);
                    const std::vector<int> choose =
                        jt && from_r.chooses ? from_r.chooses(jt->face) : std::vector<int>{};
                    if (choose.empty()) {
                        result.push_back(std::move(q));
                        continue;
                    }
                    // the face after's coordinates (its naming), affine on this cell
                    const std::array<QW, 3>& G = cells->sub_q[dst_side][c][gi];
                    const auto w2_of = [&](const QW& w) {
                        const auto l = l_of(w);
                        QW st = {{Q(0.), Q(0.), Q(0.)}};
                        for (int j = 0; j < 3; ++j) {
                            for (int k = 0; k < 3; ++k) st[k] = st[k] + l[j] * G[j][k];
                        }
                        QW w2;
                        for (int k = 0; k < 3; ++k) w2[index_in(jt->face, jt->stored[k])] = st[k];
                        return w2;
                    };
                    for (size_t a = 0; a < choose.size(); ++a) {
                        Poly r = q;
                        for (size_t b = 0; b < choose.size() && !r.empty(); ++b) {
                            if (b == a) continue;
                            r = clip(r, [&](const QW& w) {
                                const QW w2 = w2_of(w);
                                return w2[choose[b]] - w2[choose[a]];
                            });
                        }
                        if (!r.empty()) result.push_back(std::move(r));
                    }
                }
            }
            return result;
        };
        return out;
    }
    static CapFn no_cap()
    {
        return [](const Tri&, const Eigen::Vector3d&, bool) -> FacePoint {
            throw Fail("cap point on a pair with no cap");
        };
    }
    /// The tracked faces the surface map's cells hold, before and after.
    Faces cap_faces(const bool after) const
    {
        const std::set<uint64_t> fids = m_cell_index->fids(after ? 1 : 0);
        Faces out;
        for (const auto& tr : after ? m_faces.after : m_faces.before) {
            if (fids.count(tr.fid)) out.insert(tr.face);
        }
        return out;
    }

    // ------------------------------------------------------------------ virtual vertices
    /// Places each of `W` in `tets` (the decomposition's tets after its collapse) where its tets
    /// are as far from flat as an LP can make them, starting where it is.
    void lp_place(const std::vector<Vid>& W, const Tets& tets, Positions& pos) const
    {
        for (int sweep = 0; sweep < 2; ++sweep) {
            for (const Vid w : W) {
                const Tets ts = with_vertex(tets, w);
                if (ts.empty()) continue;
                std::vector<Eigen::Vector3d> N;
                std::vector<double> b;
                double ell = 0;
                for (const Tet& t : ts) {
                    const auto det_at = [&](const Eigen::Vector3d& x) {
                        Eigen::Vector3d q[4];
                        for (int k = 0; k < 4; ++k) q[k] = t[k] == w ? x : pos[t[k]];
                        return m_sign * (q[1] - q[0]).dot((q[2] - q[0]).cross(q[3] - q[0]));
                    };
                    const double h = det_at(Eigen::Vector3d::Zero());
                    Eigen::Vector3d g;
                    for (int k = 0; k < 3; ++k) g[k] = det_at(Eigen::Vector3d::Unit(k)) - h;
                    const double l = g.norm() + 1e-300;
                    N.push_back(-g / l);
                    b.push_back(h / l);
                    for (const Vid v : t) {
                        if (v != w) ell = std::max(ell, (pos[v] - pos[w]).norm());
                    }
                }
                const auto r = chebyshev(N, b, pos[w], ell, ell);
                if (r && r->second > 0) pos[w] = r->first;
            }
        }
    }
    /// Positions for a decomposition's states: every virtual vertex at its chord's midpoint
    /// once split (an exact subdivision: exactly, in their twins), then where lp_place() puts
    /// it after the collapse.
    void virtual_states(
        const Decomposition& d,
        const Positions& pos,
        const Vid j,
        Positions& p1,
        Positions& p2)
    {
        QPositions q1 = twin_or_exact(pos);
        p1 = pos;
        std::vector<Vid> W;
        const wmtk::Rational half(0.5);
        for (const auto& [w, x] : d.virtuals) {
            make_room(p1, w);
            if (q1.size() <= w) q1.resize(size_t(w) + 1, to_q(Eigen::Vector3d::Zero()));
            for (int c = 0; c < 3; ++c) q1[w][c] = (q1[j][c] + q1[x][c]) * half;
            p1[w] = to_d(q1[w]);
            W.push_back(w);
        }
        p2 = p1;
        if (!W.empty()) lp_place(W, d.collapsed, p2);
        QPositions q2 = q1;
        for (const Vid w : W) q2[w] = to_q(p2[w]);
        set_twin(p1, std::move(q1));
        set_twin(p2, std::move(q2));
    }
    /// The positions of a decomposition step, before and after.
    std::pair<const Positions*, const Positions*> state_positions(
        const std::string& kind,
        const Positions& real_b,
        const Positions& real_a,
        const Positions& p1,
        const Positions& p2) const
    {
        if (kind == "split") return {&p1, &p1};
        if (kind.rfind("refined", 0) == 0) return {&p1, &p2};
        if (kind == "unsplit") return {&p2, &p2};
        return {&real_b, &real_a};
    }
    /// Every region, to add_decomposition().
    static constexpr uint32_t kAll = uint32_t(-1);
    /// Adds a decomposition's pairs of region r (the first time each), regions followed through
    /// the steps; r = kAll: all of them.
    void add_decomposition(
        const Decomposition& d,
        const uint32_t r,
        std::vector<char>& added,
        const Positions& real_b,
        const Positions& real_a,
        const Positions& p1,
        const Positions& p2,
        const CapFn& cap,
        const std::string& prefix = "")
    {
        std::map<Tet, uint32_t> region = m_region;
        for (size_t k = 0; k < d.pairs.size(); ++k) {
            const PairSpec& p = d.pairs[k];
            std::optional<uint32_t> rp;
            for (const Tet& t : p.before) {
                const auto it = region.find(sorted(t));
                if (it != region.end()) {
                    rp = it->second;
                    break;
                }
            }
            if (!rp && r != kAll) throw Fail("decomposition: a step in no known region");
            if (rp) {
                for (const Tet& t : p.after) region.emplace(sorted(t), *rp);
            }
            if ((r != kAll && *rp != r) || added[k]) continue;
            added[k] = 1;
            const auto [Pb, Pa] = state_positions(p.kind, real_b, real_a, p1, p2);
            const bool has_cap = !p.cap_before.empty() || !p.cap_after.empty();
            add(prefix + p.kind, p.before, p.after, p.fixed, *Pb, *Pa, has_cap ? cap : no_cap());
        }
    }

    /// Drops the pairs added so far: the operation goes through a decomposition as a whole.
    void drop_pairs()
    {
        for (const auto& p : m_op->pairs) {
            if (dynamic_cast<const RadialPair*>(p.get())) {
                --(p->real ? m_stats.real_pairs : m_stats.fallback_pairs);
                if (!static_cast<const RadialPair*>(p.get())->doubles) --m_stats.exact_pairs;
            }
        }
        m_op->pairs.clear();
    }
    /// Whether every tracked face the surface map's cells map before the operation is on the
    /// boundary of a patch a pair maps (it, or a piece of it a split made): else the map does not
    /// keep the surface there.
    bool keeps_surface() const
    {
        for (const Tri& f : cap_faces(false)) {
            bool found = false;
            for (const auto& p : m_op->pairs) {
                if (const auto* ap = dynamic_cast<const AtlasPair*>(p.get())) {
                    found = found || ap->boundary_before.count(f) > 0;
                    continue;
                }
                const auto* rp = dynamic_cast<const RadialPair*>(p.get());
                if (!rp) continue;
                for (const Tri& g : rp->Sb->faces()) {
                    int common = 0, virtual_corners = 0;
                    for (const Vid v : g) {
                        common += contains(f, v);
                        virtual_corners += v >= m_n;
                    }
                    found = found || common == 3 || (common == 2 && virtual_corners == 1);
                }
            }
            if (!found) return false;
        }
        return true;
    }
    /// One pair over all the tets the operation changes, every face of the patch kept: a
    /// bijection of the volume that leaves the tracked surface to the radial map. The removed
    /// vertex's whole star for a collapse (its boundary, the link, stays), the swap's tets, the
    /// moved vertex's star.
    bool volume_only()
    {
        Tets B, A;
        if (m_e.op == history::VolumeOp::collapse) {
            const Vid i = m_e.op_vertices[0], j = m_e.op_vertices[1];
            B = with_vertex(m_K, i);
            const auto c = collapse(B, i, j);
            if (!c) return false;
            A = *c;
        } else if (m_e.op == history::VolumeOp::smooth) {
            B = A = with_vertex(m_K, m_e.op_vertices[0]);
        } else {
            const std::set<Tet> kb = keys(m_K), ka = keys(m_A);
            for (const Tet& t : m_K) {
                if (!ka.count(sorted(t))) B.push_back(t);
            }
            for (const Tet& t : m_A) {
                if (!kb.count(sorted(t))) A.push_back(t);
            }
        }
        const auto p = make_pair("volume only", B, A, {}, {});
        if (!p) return false;
        try {
            add("volume only", B, A, p->fixed, m_Pb, m_Pa, no_cap());
        } catch (const Fail&) {
            return false;
        }
        return true;
    }

    // ------------------------------------------------------------------ collapse
    /// Whether the surface map's cells holding a face of side M's cap in the collapse of i into
    /// j -- M's tracked faces at i before, at j after -- hold no other face: the cap is whole
    /// cells, so M's small pair maps it whatever patch the surface map took.
    bool cells_within(const Tets& M, const Vid i, const Vid j) const
    {
        Tets Ma = M;
        for (Tet& t : Ma) std::replace(t.begin(), t.end(), i, j);
        const auto Bb = boundary(M), Ba = boundary(Ma);
        if (!Bb || !Ba) return false;
        const volume::Faces cap_b = minus(*Bb, *Ba), cap_a = minus(*Ba, *Bb);
        std::set<uint64_t> fb, fa;
        for (const auto& t : m_faces.before) {
            if (cap_b.count(t.face)) fb.insert(t.fid);
        }
        for (const auto& t : m_faces.after) {
            if (cap_a.count(t.face)) fa.insert(t.fid);
        }
        if (fb.size() != cap_b.size() || fa.size() != cap_a.size()) return false;
        bool any = false;
        for (const auto* c : m_cells) {
            const bool touches =
                std::any_of(c->before.begin(), c->before.end(), [&](const auto& f) {
                    return fb.count(f.fid) > 0;
                });
            if (!touches) continue;
            any = true;
            for (const auto& f : c->before) {
                if (!fb.count(f.fid)) return false;
            }
            for (const auto& f : c->after) {
                if (!fa.count(f.fid)) return false;
            }
        }
        return any;
    }

    /// Side M of the collapse of i into j through the exact atlas, f_k laid out as the surface
    /// map's one cell over M's umbrella lays it out; nothing (counted) if that cannot be: the
    /// umbrella not all tracked or not one cell's faces, a cell with split faces, a chord at j
    /// (its virtual vertex would move faces of M's boundary), a tet flat at the history's
    /// positions, no lift.
    std::unique_ptr<AtlasPair> atlas_pair(const Tets& M, const Vid i, const Vid j)
    {
        const auto refuse = [&](const std::string& why) {
            ++m_stats.atlas_refused;
            ++m_stats.atlas_refusals[why];
            return std::unique_ptr<AtlasPair>();
        };
        const auto Ma = collapse(M, i, j);
        if (!Ma || Ma->empty()) return refuse("no tets after");
        const auto Bb = boundary(M), Ba = boundary(*Ma);
        if (!Bb || !Ba) return refuse("not a manifold side");
        std::set<uint64_t> fids;
        for (const Tri& f : *Bb) {
            if (!contains(f, i)) continue;
            const auto* tr = VolumeMap::Faces::find(m_faces.before, f);
            if (!tr) return refuse("an umbrella face not tracked");
            fids.insert(tr->fid);
        }
        const SurfaceMap::Cell* cell = nullptr;
        for (const auto* c : m_cells) {
            for (const auto& f : c->before) {
                if (!fids.count(f.fid)) continue;
                if (cell && cell != c) return refuse("the umbrella in several cells");
                cell = c;
            }
        }
        if (!cell || cell->before.size() != fids.size())
            return refuse("the cell is not the umbrella");
        std::map<Vid, std::array<double, 2>> cap;
        const auto put = [&](const std::vector<VolumeMap::Faces::Tracked>& side,
                             const SurfaceMap::Face& f) -> const VolumeMap::Faces::Tracked* {
            for (int k = 0; k < 3; ++k) {
                if (f.sub[k] != Eigen::Vector3d::Unit(k)) return nullptr;
            }
            const auto* tr = VolumeMap::Faces::by_fid(side, f.fid);
            if (!tr) return nullptr;
            for (int k = 0; k < 3; ++k) {
                const std::array<double, 2> p = {{f.uv[k].x(), f.uv[k].y()}};
                const auto [it, fresh] = cap.emplace(tr->stored[k], p);
                if (!fresh && it->second != p) return nullptr;
            }
            return tr;
        };
        for (const auto& f : cell->before) {
            if (!put(m_faces.before, f))
                return refuse("the cell's layout (split faces or two points)");
        }
        // the cell's faces after: the fan of j over the same corners, M's new faces at j
        volume::Faces fan, cell_after;
        for (const Tri& f : *Ba) {
            if (contains(f, j) && !Bb->count(f)) fan.insert(f);
        }
        for (const auto& f : cell->after) {
            const auto* tr = put(m_faces.after, f);
            if (!tr) return refuse("the cell's layout after");
            cell_after.insert(tr->face);
        }
        if (cell_after != fan) return refuse("the cell after is not the fan of j");
        // j stays, as do the others: one set of positions
        const bool exact = !m_Xb.empty();
        for (const Tet& t : *Ma) {
            for (const Vid v : t) {
                if (m_Pa.size() <= v || m_Pb.size() <= v || m_Pa[v] != m_Pb[v])
                    return refuse("a vertex moves");
                if (exact && !(m_Xa[v][0] == m_Xb[v][0] && m_Xa[v][1] == m_Xb[v][1] &&
                               m_Xa[v][2] == m_Xb[v][2])) {
                    return refuse("a vertex moves");
                }
            }
        }
        atlas::CollapseInput in;
        in.tets = M;
        in.X = m_Pb;
        if (exact) in.Xq = m_Xb;
        in.i = i;
        in.j = j;
        atlas::Options opt;
        opt.cap = std::move(cap);
        auto A = std::make_shared<const atlas::CollapseAtlas>(atlas::CollapseAtlas::build(in, opt));
        if (!A->ok()) return refuse("atlas: " + A->report().failure);
        if (!A->report().certified) return refuse("atlas: not certified");
        if (A->report().chords_at_j > 0) return refuse("a chord at j");
        auto p = std::make_unique<AtlasPair>();
        p->kind = "atlas";
        p->real = true;
        p->A = std::move(A);
        p->Tb = M;
        p->Ta = *Ma;
        for (size_t k = 0; k < M.size(); ++k) p->kb[sorted(M[k])] = k;
        for (size_t k = 0; k < Ma->size(); ++k) p->ka[sorted((*Ma)[k])] = k;
        p->P = m_Pb;
        if (exact) {
            p->Pq = m_Xb;
        } else {
            p->Pq.reserve(m_Pb.size());
            for (const auto& x : m_Pb)
                p->Pq.push_back({{atlas::Q(x[0]), atlas::Q(x[1]), atlas::Q(x[2])}});
        }
        p->boundary_before = *Bb;
        // the tracked faces: as the surface map's cell maps them
        {
            const CapFn cell_map = cell_cap();
            Eigen::Vector3d lo = m_Pb[M[0][0]], hi = lo;
            for (const Tet& t : M) {
                for (const Vid v : t) {
                    lo = lo.cwiseMin(m_Pb[v]);
                    hi = hi.cwiseMax(m_Pb[v]);
                }
            }
            const double size = (hi - lo).norm();
            const std::array<Eigen::Vector3d, 4> ws = {
                {Eigen::Vector3d(1, 1, 1) / 3,
                 Eigen::Vector3d(0.6, 0.3, 0.1),
                 Eigen::Vector3d(0.1, 0.6, 0.3),
                 Eigen::Vector3d(0.3, 0.1, 0.6)}};
            for (const Tri& f : *Bb) {
                if (!contains(f, i)) continue;
                const Tet* home = nullptr;
                for (const Tet& t : M) {
                    if (std::count_if(f.begin(), f.end(), [&](Vid v) { return contains(t, v); }) ==
                        3) {
                        home = &t;
                        break;
                    }
                }
                if (!home) continue;
                for (const auto& w : ws) {
                    Tet t = *home;
                    Eigen::Vector4d b = Eigen::Vector4d::Zero();
                    for (int k = 0; k < 3; ++k) b[index_in(t, f[k])] = w[k];
                    Eigen::Vector3d want = Eigen::Vector3d::Zero();
                    try {
                        const auto [g, wg] = cell_map(f, w, true);
                        for (int k = 0; k < 3; ++k) want += wg[k] * m_Pb[g[k]];
                        p->map(t, b, true);
                    } catch (const Fail&) {
                        return refuse("a tracked face the atlas or the cell cannot map");
                    }
                    Eigen::Vector3d got = Eigen::Vector3d::Zero();
                    for (int k = 0; k < 4; ++k) got += b[k] * m_Pb[t[k]];
                    m_stats.atlas_cap_deviation =
                        std::max(m_stats.atlas_cap_deviation, (got - want).norm() / size);
                }
            }
        }
        ++m_stats.atlas_pairs;
        return p;
    }

    void build_collapse()
    {
        if (m_e.op_vertices.size() != 2) throw Fail("collapse: not two vertices");
        const Vid i = m_e.op_vertices[0], j = m_e.op_vertices[1];
        const auto direct = collapse(m_K, i, j);
        if (!direct || keys(*direct) != keys(m_A)) throw Fail("collapse: the tets do not match it");
        // A collapse that changes the tracked surface's topology -- two sheets welded, a curve
        // pinched -- has no bijection of the surface, so no map of the volume keeps it: build()
        // maps the volume alone. A pair built here regardless would squeeze the volume between
        // the welded sheets into what the tets around them leave.
        if (!surface_link_condition(m_surf_b, i, j)) {
            throw Fail("collapse: the tracked surface changes topology");
        }
        const volume::Faces sa = surf_after(m_surf_b, i, j);
        const volume::Faces capB = cap_faces(false), capA = cap_faces(true);
        const bool j_on = std::any_of(m_surf_b.begin(), m_surf_b.end(), [j](const Tri& f) {
            return contains(f, j);
        });
        if (!j_on) {
            build_collapse_off(i, j, sa, capB, capA);
            return;
        }
        volume::Faces U, F;
        for (const Tri& f : m_surf_b) {
            if (contains(f, i)) U.insert(f);
        }
        for (const Tri& f : sa) {
            if (!m_surf_b.count(f)) F.insert(f);
        }
        const bool star_cells = capB == U && capA == F;
        const Positions &Pb = m_Pb, &Pa = m_Pa;
        const CapFn cell = cell_cap();
        std::optional<Decomposition> dec;
        std::vector<char> added;
        Positions p1, p2;
        const std::vector<Tets> i_sides = sides(m_K, i, m_surf_b);
        const std::vector<Tets> j_sides = sides(m_K, j, m_surf_b);
        const std::vector<Tets> both_sides =
            star_cells ? std::vector<Tets>{} : side_groups(m_K, m_surf_b);
        // Each side in a region of its own, as between simwild's tags: a side the decomposition
        // maps takes its region's steps. Else (one region all round, as in tetwild) a side that
        // needs it sends the whole collapse through it.
        std::set<uint32_t> side_regions;
        for (const Tets& M : i_sides) {
            if (const auto r = region_of(M)) side_regions.insert(*r);
        }
        const bool distinct = side_regions.size() == i_sides.size();
        std::set<Tet> covered;
        for (const Tets& M : i_sides) {
            if (std::all_of(M.begin(), M.end(), [&](const Tet& t) {
                    return covered.count(sorted(t)) > 0;
                })) {
                continue;
            }
            const auto r = region_of(M);
            if (!r) throw Fail("collapse: a side in no region");
            const std::set<Tet> km = keys(M);
            std::vector<Tets> Ns;
            for (const Tets& N : j_sides) {
                const std::set<Tet> kn = keys(N);
                if (std::any_of(km.begin(), km.end(), [&](const Tet& t) { return kn.count(t); })) {
                    Ns.push_back(N);
                }
            }
            Tets MN = M;
            for (const Tets& N : Ns) MN = merged(MN, N);
            const Tets* full_group = nullptr;
            for (const Tets& G : both_sides) {
                const std::set<Tet> kg = keys(G);
                if (kg.count(sorted(M[0])) && kg.size() > keys(MN).size()) {
                    full_group = &G;
                    break;
                }
            }
            const char cls = side_class(M, i, j);
            const bool vanishing =
                cls == 'b' && !Ns.empty() && std::all_of(km.begin(), km.end(), [&](const Tet& t) {
                    return keys(Ns[0]).count(t) > 0;
                });
            struct Candidate
            {
                std::string kind;
                Tets before;
                bool real_only;
            };
            std::vector<Candidate> candidates;
            if (star_cells) {
                if (cls == 'a') candidates.push_back({"small", M, true});
                if (vanishing) candidates.push_back({"vanishing side", Ns[0], true});
            }
            if (!Ns.empty()) candidates.push_back({"single", MN, true});
            if (full_group) candidates.push_back({"single", *full_group, true});
            // the exact atlas over M: first, or once the radial maps on the real geometry fail
            if (m_use_atlas != VolumeMapOptions::Atlas::never && (cls == 'a' || cls == 'c')) {
                const Candidate a{"atlas", M, false};
                if (m_use_atlas == VolumeMapOptions::Atlas::first) {
                    candidates.insert(candidates.begin(), a);
                } else {
                    candidates.push_back(a);
                }
            }
            if (star_cells) {
                if (cls == 'a') candidates.push_back({"small", M, false});
                if (vanishing) candidates.push_back({"vanishing side", Ns[0], false});
            } else if (!Ns.empty()) {
                candidates.push_back({"single", MN, false});
                if (full_group) candidates.push_back({"single", *full_group, false});
            } else if (cls == 'a' && cells_within(M, i, j)) {
                // A side j does not reach, the surface map's cells over both stars (a vertex of
                // a curve collapsed into one of a sheet): its cap is i's faces on other sheets.
                candidates.push_back({"small", M, true});
                candidates.push_back({"small", M, false});
            }
            bool done = false;
            for (const Candidate& c : candidates) {
                if (std::any_of(c.before.begin(), c.before.end(), [&](const Tet& t) {
                        return covered.count(sorted(t)) > 0;
                    })) {
                    continue;
                }
                if (c.kind == "atlas") {
                    if (auto p = atlas_pair(M, i, j)) {
                        for (const Tet& t : M) covered.insert(sorted(t));
                        m_op->pairs.push_back(std::move(p));
                        done = true;
                        break;
                    }
                    continue;
                }
                std::optional<Tets> Na;
                if (c.kind == "vanishing side") {
                    Tets a;
                    for (const Tet& t : c.before) {
                        if (!contains(t, i)) a.push_back(t);
                    }
                    Na = a;
                } else {
                    Na = collapse(c.before, i, j);
                }
                if (!Na) continue;
                if (!make_pair(c.kind, c.before, *Na, m_surf_b, sa)) continue;
                const volume::Faces Bb = *boundary(c.before), Ba = *boundary(*Na);
                const volume::Faces cb = intersect(Bb, capB), ca = intersect(Ba, capA);
                if (minus(Bb, cb) != minus(Ba, ca)) continue;
                if (c.real_only && !real_ok(c.before, *Na, Pb, Pa)) continue;
                try {
                    add(c.kind, c.before, *Na, minus(Bb, cb), Pb, Pa, cell);
                } catch (const Fail&) {
                    continue;
                }
                for (const Tet& t : c.before) covered.insert(sorted(t));
                done = true;
                break;
            }
            if (done) continue;
            if (!star_cells) throw Fail("collapse: a side no pair over both stars maps");
            if (!dec) {
                std::string why;
                dec = decompose_collapse(m_K, i, j, m_surf_b, m_n, &why);
                if (!dec) throw Fail("collapse decomposition: " + why);
                virtual_states(*dec, Pb, j, p1, p2);
                added.assign(dec->pairs.size(), 0);
                ++m_stats.decompositions;
            }
            if (!distinct) {
                drop_pairs();
                add_decomposition(*dec, kAll, added, Pb, Pa, p1, p2, cell);
                return;
            }
            add_decomposition(*dec, *r, added, Pb, Pa, p1, p2, cell);
        }
        // When the surface map reparameterizes both i's and j's stars (!star_cells), any side N of
        // j's star that shares no tet with i's star still bounds tracked faces in capB == capA that
        // the surface map moves; map N -> N with those faces as its cap and the rest fixed so both
        // sides of every tracked face move continuously together.
        if (!star_cells) {
            for (const Tets& N : j_sides) {
                const bool any_cov = std::any_of(N.begin(), N.end(), [&](const Tet& t) {
                    return covered.count(sorted(t)) > 0;
                });
                if (any_cov) {
                    const bool all_cov = std::all_of(N.begin(), N.end(), [&](const Tet& t) {
                        return covered.count(sorted(t)) > 0;
                    });
                    if (!all_cov) throw Fail("collapse: a j-side only partly covered");
                    continue;
                }
                const auto Bn = boundary(N);
                if (!Bn) throw Fail("collapse: a j-side is not a manifold");
                const volume::Faces cb = intersect(*Bn, capB), ca = intersect(*Bn, capA);
                if (cb.empty() && ca.empty()) continue;
                if (cb != ca) throw Fail("collapse: a j-side without i changes its cap faces");
                add("j-side", N, N, minus(*Bn, cb), Pb, Pa, cell);
                for (const Tet& t : N) covered.insert(sorted(t));
            }
        }
    }

    void build_collapse_off(
        const Vid i,
        const Vid j,
        const volume::Faces& sa,
        const volume::Faces& capB,
        const volume::Faces& capA)
    {
        const Positions &Pb = m_Pb, &Pa = m_Pa;
        struct Built
        {
            Tets before, after;
            volume::Faces fixed;
        };
        std::vector<Built> built;
        for (const Tets& M : sides(m_K, i, m_surf_b)) {
            const std::set<Tet> km = keys(M);
            Tets Nb = M;
            for (const Tets& N : sides(m_K, j, m_surf_b)) {
                const std::set<Tet> kn = keys(N);
                if (std::any_of(km.begin(), km.end(), [&](const Tet& t) { return kn.count(t); })) {
                    Nb = merged(M, N);
                    break;
                }
            }
            const auto Na = collapse(Nb, i, j);
            bool ok = Na && make_pair("single", Nb, *Na, m_surf_b, sa);
            if (ok) {
                const volume::Faces Bb = *boundary(Nb), Ba = *boundary(*Na);
                const volume::Faces cb = intersect(Bb, capB), ca = intersect(Ba, capA);
                ok = minus(Bb, cb) == minus(Ba, ca) && real_ok(Nb, *Na, Pb, Pa);
                if (ok) built.push_back({Nb, *Na, minus(Bb, cb)});
            }
            if (!ok) {
                build_reverse(i, j);
                return;
            }
        }
        const CapFn cell = cell_cap();
        for (const Built& b : built) add("single", b.before, b.after, b.fixed, Pb, Pa, cell);
    }

    /// j off the tracked surface: as complexes, collapsing i into j is collapsing j into i with
    /// the survivor named j. So: an interior collapse of j into i in j's region (no tracked face
    /// changes), then a move of i to where j was (the surface map's cells).
    void build_reverse(const Vid i, const Vid j)
    {
        const Positions &Pb = m_Pb, &Pa = m_Pa;
        const Tets Tj = with_vertex(m_K, j);
        Tets Ta;
        for (Tet t : Tj) {
            if (contains(t, i)) continue;
            std::replace(t.begin(), t.end(), j, i);
            Ta.push_back(t);
        }
        const auto p = make_pair("interior j->i", Tj, Ta, m_surf_b, m_surf_b);
        if (!p) throw Fail("collapse (reverse): the interior collapse is not a pair");
        Positions mid = Pb;
        mid[i] = Pa[j];
        if (const auto* qb = twin(Pb)) {
            QPositions q = *qb;
            q[i] = twin_or_exact(Pa)[j];
            set_twin(mid, std::move(q));
        }
        add("interior j->i", Tj, Ta, p->fixed, Pb, mid, no_cap());
        const auto K2 = collapse(m_K, j, i);
        if (!K2) throw Fail("collapse (reverse): the collapse makes a tet twice");
        Positions after = Pa;
        after[i] = Pa[j];
        if (const auto* qa = twin(Pa)) {
            QPositions q = *qa;
            q[i] = (*qa)[j];
            set_twin(after, std::move(q));
        }
        m_op->rename[j] = i;
        const auto rename_to = [](const Vid from, const Vid to) {
            Rename r;
            r.d = [from, to](const Tri& f, const Eigen::Vector3d& w) -> FacePoint {
                Tri g = f;
                std::replace(g.begin(), g.end(), from, to);
                const Tri gs = sorted(g);
                Eigen::Vector3d ws;
                for (int k = 0; k < 3; ++k) ws[index_in(gs, g[k])] = w[k];
                return {gs, ws};
            };
            r.q = [from, to](const Tri& f, const QW& w) -> QFacePoint {
                Tri g = f;
                std::replace(g.begin(), g.end(), from, to);
                const Tri gs = sorted(g);
                QW ws;
                for (int k = 0; k < 3; ++k) ws[index_in(gs, g[k])] = w[k];
                return {gs, ws};
            };
            r.dd = [from, to](const Tri& f, const DW& w) -> std::vector<DFacePoint> {
                Tri g = f;
                std::replace(g.begin(), g.end(), from, to);
                const Tri gs = sorted(g);
                DW ws;
                for (int k = 0; k < 3; ++k) ws[index_in(gs, g[k])] = w[k];
                return {DFacePoint{gs, ws}};
            };
            return r;
        };
        const CapFn cap = cell_cap(nullptr, nullptr, rename_to(i, j), rename_to(j, i));
        for (const Tets& M : sides(*K2, i, m_surf_b)) {
            volume::Faces caps;
            const volume::Faces Bm = *boundary(M);
            for (const Tri& f : Bm) {
                if (contains(f, i) && m_surf_b.count(f)) caps.insert(f);
            }
            add("move i", M, M, minus(Bm, caps), mid, after, cap);
        }
    }

    // ------------------------------------------------------------------ smoothing
    void build_move()
    {
        if (m_e.op_vertices.empty()) throw Fail("move: no vertex");
        const Vid v = m_e.op_vertices[0];
        const CapFn cap = cell_cap();
        for (const Tets& M : sides(with_vertex(m_K, v), v, m_surf_b)) {
            volume::Faces caps;
            const volume::Faces Bm = *boundary(M);
            for (const Tri& f : Bm) {
                if (contains(f, v) && m_surf_b.count(f)) caps.insert(f);
            }
            if (caps.empty()) continue;
            add("move", M, M, minus(Bm, caps), m_Pb, m_Pa, cap);
        }
    }

    // ------------------------------------------------------------------ swaps
    /// Region by region: the region's tets the swap removes onto the ones it adds, one pair;
    /// else the swap as an exact split of the shared edge (face) at a point m, then m collapsed
    /// into the apex whose fan the swap makes -- the collapse decomposed as above, its cap map
    /// the cell after the split's inverse.
    void build_swap()
    {
        const std::set<Tet> kb = keys(m_K), ka = keys(m_A);
        Tets removed, added;
        for (const Tet& t : m_K) {
            if (!ka.count(sorted(t))) removed.push_back(t);
        }
        for (const Tet& t : m_A) {
            if (!kb.count(sorted(t))) added.push_back(t);
        }
        // The sides of the tracked surface the swap changes: its tets before (after) joined
        // across faces that are not tracked, each side before matched with the side after that
        // keeps the same untracked faces.
        const std::vector<Tets> before_sides = side_groups(removed, m_surf_b);
        const std::vector<Tets> after_sides = side_groups(added, m_surf_a);
        std::vector<std::pair<Tets, Tets>> sides;
        bool matched = before_sides.size() == after_sides.size();
        for (const Tets& gb : before_sides) {
            const auto Bb = boundary(gb);
            bool found = false;
            for (const Tets& ga : after_sides) {
                const auto Ba = boundary(ga);
                if (Bb && Ba && minus(*Bb, m_surf_b) == minus(*Ba, m_surf_a)) {
                    sides.emplace_back(gb, ga);
                    found = true;
                    break;
                }
            }
            matched = matched && found;
        }
        std::set<uint32_t> side_regions;
        for (const auto& [gb, ga] : sides) side_regions.insert(m_region.at(sorted(gb[0])));
        const bool distinct = matched && side_regions.size() == sides.size();
        const Positions &Pb = m_Pb, &Pa = m_Pa;
        std::vector<size_t> undone;
        for (size_t k = 0; matched && k < sides.size(); ++k) {
            const auto& [Tb, Ta] = sides[k];
            if (const auto p = make_pair("swap side", Tb, Ta, m_surf_b, m_surf_a)) {
                if (real_ok(Tb, Ta, Pb, Pa)) {
                    try {
                        add("swap side", Tb, Ta, p->fixed, Pb, Pa, cell_cap());
                        continue;
                    } catch (const Fail&) {
                    }
                }
            }
            undone.push_back(k);
        }
        if (matched && undone.empty()) return;
        Decomposition dec;
        Positions pos, p1, p2;
        CapFn dec_cap;
        std::shared_ptr<SplitPair> split_all;
        swap_decomposition(removed, Pb, dec, pos, p1, p2, dec_cap, split_all);
        std::vector<char> dec_added(dec.pairs.size(), 0);
        ++m_stats.decompositions;
        if (!distinct) {
            // one region on both sides (tetwild), or sides that do not match: the whole swap
            drop_pairs();
            split_all->kind = "swap split";
            m_op->pairs.push_back(std::make_unique<SplitPair>(*split_all));
            add_decomposition(dec, kAll, dec_added, pos, Pa, p1, p2, dec_cap, "swap ");
            return;
        }
        for (const size_t k : undone) {
            const Tets& Tb = sides[k].first;
            const uint32_t r = m_region.at(sorted(Tb[0]));
            auto sp = std::make_unique<SplitPair>();
            sp->kind = "swap split";
            sp->common = split_all->common;
            sp->m = split_all->m;
            for (const Tet& t : Tb) {
                const Tet key = sorted(t);
                sp->removed[key] = split_all->removed.at(key);
                for (const auto& [sk, st] : split_all->split) {
                    std::set<Vid> a(st.begin(), st.end());
                    a.erase(sp->m);
                    std::set<Vid> b(t.begin(), t.end());
                    if (std::includes(b.begin(), b.end(), a.begin(), a.end())) sp->split[sk] = st;
                }
            }
            m_op->pairs.push_back(std::move(sp));
            add_decomposition(dec, r, dec_added, pos, Pa, p1, p2, dec_cap, "swap ");
        }
    }

    void swap_decomposition(
        const Tets& removed,
        const Positions& Pb,
        Decomposition& dec,
        Positions& pos,
        Positions& p1,
        Positions& p2,
        CapFn& cap,
        std::shared_ptr<SplitPair>& split_all)
    {
        std::set<Vid> common(removed[0].begin(), removed[0].end());
        for (const Tet& t : removed) {
            std::set<Vid> next;
            for (const Vid v : t) {
                if (common.count(v)) next.insert(v);
            }
            common = next;
        }
        if (common.size() != 2 && common.size() != 3) {
            throw Fail("swap: the removed tets do not share an edge or a face");
        }
        const Vid m = m_n;
        pos = Pb;
        make_room(pos, m);
        // the split point exactly at the centroid of the shared edge (face), in pos's twin
        {
            QPositions q = twin_or_exact(Pb);
            if (q.size() <= m) q.resize(size_t(m) + 1, to_q(Eigen::Vector3d::Zero()));
            const wmtk::Rational n(double(common.size()));
            for (int c = 0; c < 3; ++c) {
                wmtk::Rational sum(0.);
                for (const Vid v : common) sum = sum + q[v][c];
                q[m][c] = sum / n;
            }
            pos[m] = to_d(q[m]);
            set_twin(pos, std::move(q));
        }
        split_all = std::make_shared<SplitPair>();
        split_all->common.assign(common.begin(), common.end());
        split_all->m = m;
        Tets K1;
        const std::set<Tet> kr = keys(removed);
        for (const Tet& t : m_K) {
            if (!kr.count(sorted(t))) K1.push_back(t);
        }
        for (const Tet& t : removed) {
            split_all->removed[sorted(t)] = t;
            for (const Vid v : common) {
                Tet s = t;
                std::replace(s.begin(), s.end(), v, m);
                split_all->split[sorted(s)] = s;
                K1.push_back(s);
                m_region[sorted(s)] = m_region.at(sorted(t));
            }
        }
        volume::Faces surf1;
        std::map<Tri, Tri> sub_of;
        for (const Tri& f : m_surf_b) {
            const bool has_all =
                std::all_of(common.begin(), common.end(), [&](Vid v) { return contains(f, v); });
            if (!has_all) {
                surf1.insert(f);
                continue;
            }
            for (const Vid v : common) {
                Tri g = f;
                std::replace(g.begin(), g.end(), v, m);
                g = sorted(g);
                surf1.insert(g);
                sub_of[g] = f;
            }
        }
        const std::set<Tet> target = keys(m_A);
        std::set<Vid> ring;
        for (const Tet& t : removed) {
            for (const Vid v : t) {
                if (!common.count(v)) ring.insert(v);
            }
        }
        std::vector<Vid> order;
        for (const Vid c : ring) {
            const bool on = std::any_of(surf1.begin(), surf1.end(), [&](const Tri& f) {
                return contains(f, m) && contains(f, c);
            });
            if (on) order.push_back(c);
        }
        for (const Vid c : ring) {
            if (std::find(order.begin(), order.end(), c) == order.end()) order.push_back(c);
        }
        std::optional<Vid> apex;
        for (const Vid c : order) {
            const auto K2 = collapse(K1, m, c);
            if (K2 && keys(*K2) == target) {
                apex = c;
                break;
            }
        }
        if (!apex) throw Fail("swap: no split and collapse makes it");
        const Tets Kmc = merged(with_vertex(K1, m), with_vertex(K1, *apex));
        std::string why;
        auto d = decompose_collapse(Kmc, m, *apex, surf1, m + 1, &why);
        if (!d) throw Fail("swap decomposition: " + why);
        dec = std::move(*d);
        virtual_states(dec, pos, *apex, p1, p2);
        const std::vector<Vid> cv(common.begin(), common.end());
        // a piece of a split face (holding m) <-> the face it halves
        Rename to_real_b, from_real_b;
        to_real_b.d = [=](const Tri& f, const Eigen::Vector3d& w) -> FacePoint {
            if (!contains(f, m)) return {f, w};
            const Tri g = sub_of.at(f);
            Eigen::Vector3d out = Eigen::Vector3d::Zero();
            int n_in = 0;
            for (const Vid x : cv) n_in += contains(g, x);
            for (int k = 0; k < 3; ++k) {
                if (f[k] == m) {
                    for (const Vid u : cv) {
                        if (contains(g, u)) out[index_in(g, u)] += w[k] / n_in;
                    }
                } else {
                    out[index_in(g, f[k])] += w[k];
                }
            }
            return {g, out};
        };
        from_real_b.d = [=](const Tri& g, const Eigen::Vector3d& w) -> FacePoint {
            bool split = false;
            for (const auto& [piece, parent] : sub_of) split = split || parent == g;
            if (!split) return {g, w};
            std::map<Vid, double> lam;
            for (int k = 0; k < 3; ++k) lam[g[k]] = w[k];
            std::vector<Vid> cin;
            for (const Vid u : cv) {
                if (contains(g, u)) cin.push_back(u);
            }
            Vid lo = cin[0];
            for (const Vid u : cin) {
                if (lam[u] < lam[lo]) lo = u;
            }
            Tri f = g;
            std::replace(f.begin(), f.end(), lo, m);
            f = sorted(f);
            std::map<Vid, double> nb;
            for (const Vid v : g) {
                if (v == lo) continue;
                const bool in = std::find(cin.begin(), cin.end(), v) != cin.end();
                nb[v] = lam[v] - (in ? lam[lo] : 0);
            }
            nb[m] = double(cin.size()) * lam[lo];
            return {f, Eigen::Vector3d(nb[f[0]], nb[f[1]], nb[f[2]])};
        };
        // the same exactly: a split face's piece and the face it halves, coordinates moved
        // between them as rationals
        to_real_b.q = [=](const Tri& f, const QW& w) -> QFacePoint {
            if (!contains(f, m)) return {f, w};
            const Tri g = sub_of.at(f);
            QW out = {{Rat(0.), Rat(0.), Rat(0.)}};
            int n_in = 0;
            for (const Vid x : cv) n_in += contains(g, x);
            const Rat nq = Rat(double(n_in));
            for (int k = 0; k < 3; ++k) {
                if (f[k] == m) {
                    for (const Vid u : cv) {
                        if (contains(g, u)) out[index_in(g, u)] = out[index_in(g, u)] + w[k] / nq;
                    }
                } else {
                    out[index_in(g, f[k])] = out[index_in(g, f[k])] + w[k];
                }
            }
            return {g, out};
        };
        from_real_b.q = [=](const Tri& g, const QW& w) -> QFacePoint {
            bool split = false;
            for (const auto& [piece, parent] : sub_of) split = split || parent == g;
            if (!split) return {g, w};
            std::map<Vid, Rat> lam;
            for (int k = 0; k < 3; ++k) lam[g[k]] = w[k];
            std::vector<Vid> cin;
            for (const Vid u : cv) {
                if (contains(g, u)) cin.push_back(u);
            }
            Vid lo = cin[0];
            for (const Vid u : cin) {
                if (lam[u] < lam[lo]) lo = u;
            }
            Tri f = g;
            std::replace(f.begin(), f.end(), lo, m);
            f = sorted(f);
            std::map<Vid, Rat> nb;
            for (const Vid v : g) {
                if (v == lo) continue;
                const bool in = std::find(cin.begin(), cin.end(), v) != cin.end();
                nb[v] = in ? lam[v] - lam[lo] : lam[v];
            }
            nb[m] = Rat(double(cin.size())) * lam[lo];
            return {f, QW{{nb[f[0]], nb[f[1]], nb[f[2]]}}};
        };
        to_real_b.dd = [=](const Tri& f, const DW& w) -> std::vector<DFacePoint> {
            if (!contains(f, m)) return {DFacePoint{f, w}};
            const auto it = sub_of.find(f);
            if (it == sub_of.end()) return {};
            const Tri g = it->second;
            DW out = {{bounded::Bounded(0.), bounded::Bounded(0.), bounded::Bounded(0.)}};
            int n_in = 0;
            for (const Vid x : cv) n_in += contains(g, x);
            const bounded::Bounded nd{double(n_in)};
            for (int k = 0; k < 3; ++k) {
                if (f[k] == m) {
                    bounded::Bounded share;
                    if (!bounded::divide(w[k], nd, share)) return {};
                    for (const Vid u : cv) {
                        if (contains(g, u)) out[index_in(g, u)] = out[index_in(g, u)] + share;
                    }
                } else {
                    out[index_in(g, f[k])] = out[index_in(g, f[k])] + w[k];
                }
            }
            return {DFacePoint{g, out}};
        };
        from_real_b.dd = [=](const Tri& g, const DW& w) -> std::vector<DFacePoint> {
            bool split = false;
            for (const auto& [piece, parent] : sub_of) split = split || parent == g;
            if (!split) return {DFacePoint{g, w}};
            std::map<Vid, bounded::Bounded> lam;
            for (int k = 0; k < 3; ++k) lam[g[k]] = w[k];
            std::vector<Vid> cin;
            for (const Vid u : cv) {
                if (contains(g, u)) cin.push_back(u);
            }
            // the piece of each corner whose coordinate may be the least (none provably
            // greater than another's): one where the bounds tell; more at a tie, where the
            // pieces meet and the map is continuous
            std::vector<DFacePoint> res;
            for (const Vid lo : cin) {
                bool above = false;
                for (const Vid u : cin) above = above || (u != lo && (lam[lo] - lam[u]).sign() > 0);
                if (above) continue;
                Tri f = g;
                std::replace(f.begin(), f.end(), lo, m);
                f = sorted(f);
                std::map<Vid, bounded::Bounded> nb;
                for (const Vid v : g) {
                    if (v == lo) continue;
                    const bool in = std::find(cin.begin(), cin.end(), v) != cin.end();
                    nb[v] = in ? lam[v] - lam[lo] : lam[v];
                }
                nb[m] = bounded::Bounded(double(cin.size())) * lam[lo];
                res.push_back(DFacePoint{f, DW{{nb[f[0]], nb[f[1]], nb[f[2]]}}});
            }
            return res;
        };
        // from_real_b chooses, on a split face, the piece of the corner whose coordinate is
        // least, among those of the split simplex in the face, ties to the first in cv's order
        from_real_b.chooses = [=](const Tri& g) -> std::vector<int> {
            bool split = false;
            for (const auto& [piece, parent] : sub_of) split = split || parent == g;
            if (!split) return {};
            std::vector<int> out;
            for (const Vid u : cv) {
                if (contains(g, u)) out.push_back(index_in(g, u));
            }
            return out;
        };
        cap = cell_cap(to_real_b, from_real_b);
    }

    VolumeMapOptions::Atlas m_use_atlas;
    /// Exact twins of positions (twin()).
    std::map<const Positions*, std::pair<Positions, QPositions>> m_twin;
    const history::VolumeEdit& m_e;
    const VolumeMap::Faces& m_faces;
    std::vector<const SurfaceMap::Cell*> m_cells;
    std::shared_ptr<CellIndex> m_cell_index;
    VolumeMapStats& m_stats;
    Vid m_n;
    Tets m_K, m_A;
    std::map<Tet, uint32_t> m_region;
    volume::Faces m_surf_b, m_surf_a;
    Positions m_Pb, m_Pa;
    /// The exact positions, where the history holds exact ones; empty: m_Pb and m_Pa are.
    std::vector<history::ExactPoint> m_Xb, m_Xa;
    int m_sign = 1;
    std::unique_ptr<VolumeMap::OpMap> m_op;
};

/// Adds the counts of `from` to `to`.
void add(VolumeMapStats& to, const VolumeMapStats& from)
{
    to.built += from.built;
    to.failed += from.failed;
    for (const auto& [why, n] : from.failures) to.failures[why] += n;
    to.real_pairs += from.real_pairs;
    to.fallback_pairs += from.fallback_pairs;
    to.exact_pairs += from.exact_pairs;
    to.two_centres += from.two_centres;
    to.decompositions += from.decompositions;
    to.atlas_pairs += from.atlas_pairs;
    to.atlas_refused += from.atlas_refused;
    for (const auto& [why, n] : from.atlas_refusals) to.atlas_refusals[why] += n;
    to.atlas_cap_deviation = std::max(to.atlas_cap_deviation, from.atlas_cap_deviation);
    to.surface_not_kept += from.surface_not_kept;
    to.inverted_ops += from.inverted_ops;
    to.region_changed += from.region_changed;
    to.through_failed += from.through_failed;
    to.dd_steps += from.dd_steps;
    to.exact_steps += from.exact_steps;
    to.exact_locates += from.exact_locates;
}

/// The volume history's surface ids are the recorder's; the saved surface history may number
/// faces differently only before its first recorded edit, which the offset skips.
SurfaceMapOptions volume_options()
{
    SurfaceMapOptions o;
    o.collapse_patch = CollapsePatch::removed_star;
    return o;
}

} // namespace

struct VolumeMap::Shared
{
    std::mutex mutex;
    /// Per operation: 0 not built yet, 1 built, 2 failed.
    std::vector<char> built;
    /// The maps kept, the most recently used first, and the bytes they take.
    struct Kept
    {
        std::shared_ptr<const OpMap> map;
        size_t bytes;
        std::list<size_t>::iterator at;
    };
    std::unordered_map<size_t, Kept> kept;
    std::list<size_t> recent;
    size_t bytes = 0;
    VolumeMapStats stats;
};

VolumeMap::VolumeMap(
    const history::SurfaceHistory& surface,
    history::VolumeHistory volume,
    const VolumeMapOptions& options)
    : m_volume(std::move(volume))
    , m_options(options)
    , m_surface(surface, volume_options())
    , m_shared(std::make_unique<Shared>())
{
    // The volume history must be the one recorded with this surface history: its operations'
    // edits, their surface vertices, are this history's.
    if (m_volume.surface) {
        const history::SurfaceKey key = history::surface_key(surface);
        if (key.edits != m_volume.surface->edits) {
            log_and_throw_error(
                "volume map: the volume history was recorded with a surface history of {} "
                "edits, not with this one, of {}",
                m_volume.surface->edits,
                key.edits);
        }
        if (key.hash != m_volume.surface->hash) {
            log_and_throw_error(
                "volume map: the volume history was recorded with another surface history, of "
                "as many edits ({})",
                key.edits);
        }
    }
    const uint64_t n_surface = surface.edits.size();
    history::Replay r(surface);
    size_t applied = 0;
    const auto advance = [&](const size_t to) {
        while (applied < to) r.apply(surface.edits[applied++]);
    };
    using Tracked = Faces::Tracked;
    const auto lookup = [&r](
                            const Tets& tets,
                            const std::vector<uint64_t>& sid,
                            std::vector<Tracked>& out,
                            const uint64_t at) {
        std::map<uint64_t, Vid> local;
        for (Vid v = 0; v < Vid(sid.size()); ++v) {
            if (sid[v] == kNone) continue;
            if (sid[v] >= r.vertex_alive().size() || !r.vertex_alive()[sid[v]]) {
                log_and_throw_error(
                    "volume map: the volume history does not match the surface history: at "
                    "surface edit {} it names surface vertex {}, which the surface does not have",
                    at,
                    sid[v]);
            }
            local[sid[v]] = v;
        }
        std::set<Tri> seen;
        for (const Tet& t : tets) {
            for (const Tri& f : faces_of(t)) {
                if (!seen.insert(f).second) continue;
                if (sid[f[0]] == kNone || sid[f[1]] == kNone || sid[f[2]] == kNone) continue;
                std::array<uint64_t, 3> want = {{sid[f[0]], sid[f[1]], sid[f[2]]}};
                std::sort(want.begin(), want.end());
                for (const uint64_t fid : r.faces_of(sid[f[0]])) {
                    std::array<uint64_t, 3> c = r.faces()[fid];
                    std::array<uint64_t, 3> cs = c;
                    std::sort(cs.begin(), cs.end());
                    if (cs != want) continue;
                    out.push_back({f, fid, Tri{{local.at(c[0]), local.at(c[1]), local.at(c[2])}}});
                    break;
                }
            }
        }
    };
    for (const auto& e : m_volume.edits) {
        const uint64_t offset = m_volume.surface_edit_offset;
        if (offset > n_surface || e.first_edit > n_surface - offset ||
            e.n_edits > n_surface - offset - e.first_edit) {
            log_and_throw_error(
                "volume map: the volume history names surface edits up to {}, past the end of "
                "the surface history, at {}",
                offset + e.first_edit + e.n_edits,
                n_surface);
        }
        const size_t first = e.first_edit + offset;
        auto f = std::make_unique<Faces>();
        advance(first);
        lookup(e.tets, e.surface_before, f->before, first);
        advance(first + e.n_edits);
        lookup(e.tets_after(), e.surface_after, f->after, first + e.n_edits);
        for (auto* fs : {&f->before, &f->after}) {
            std::sort(fs->begin(), fs->end(), [](const Tracked& a, const Tracked& b) {
                return a.face < b.face;
            });
            fs->shrink_to_fit();
        }
        m_faces.push_back(std::move(f));
        // Its tets, each the way round the others are, at the positions the history holds
        // (exactly, where it holds exact ones)?
        {
            const EditGeometry g(e);
            if (g.overlap(0, e.tets) || g.overlap(1, e.tets_after()))
                ++m_shared->stats.inverted_ops;
        }
        Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
        Eigen::Vector3d hi = -lo;
        for (const auto& x : e.positions) {
            lo = lo.cwiseMin(x);
            hi = hi.cwiseMax(x);
        }
        for (const auto& [v, x] : e.moved) {
            lo = lo.cwiseMin(x);
            hi = hi.cwiseMax(x);
        }
        // and the exact positions, rounded, and a rounding more: a point on the box's side,
        // rounded, is still in it (the box only picks the points to look at)
        if (e.has_exact()) {
            for (const auto& Q : {e.exact_positions(), e.exact_positions_after()}) {
                for (const auto& x : Q) {
                    const Eigen::Vector3d d = to_d(x);
                    if (!d.allFinite()) continue;
                    lo = lo.cwiseMin(d);
                    hi = hi.cwiseMax(d);
                }
            }
        }
        if (!lo.allFinite() || !hi.allFinite() || !(hi - lo).allFinite()) {
            log_and_throw_error("VolumeMap: edit {} has non-finite bounding box", m_boxes.size());
        }
        const Eigen::Vector3d pad = Eigen::Vector3d::Constant(
            std::ldexp(std::max(lo.cwiseAbs().maxCoeff(), hi.cwiseAbs().maxCoeff()), -50));
        const Eigen::Vector3d lo_p = lo - pad, hi_p = hi + pad;
        if (!lo_p.allFinite() || !hi_p.allFinite() || !(hi_p - lo_p).allFinite()) {
            log_and_throw_error("VolumeMap: edit {} bounding box overflows double", m_boxes.size());
        }
        m_boxes.emplace_back(lo_p, hi_p);
    }
    m_shared->built.assign(m_volume.edits.size(), 0);
    if (!m_boxes.empty()) {
        m_grid_lo = m_boxes[0].first;
        m_grid_hi = m_boxes[0].second;
        std::vector<double> extent;
        for (const auto& [lo, hi] : m_boxes) {
            m_grid_lo = m_grid_lo.cwiseMin(lo);
            m_grid_hi = m_grid_hi.cwiseMax(hi);
            extent.push_back((hi - lo).maxCoeff());
        }
        const Eigen::Vector3d gspan = m_grid_hi - m_grid_lo;
        if (!m_grid_lo.allFinite() || !m_grid_hi.allFinite() || !gspan.allFinite()) {
            log_and_throw_error("VolumeMap: non-finite global bounding box");
        }
        std::nth_element(extent.begin(), extent.begin() + extent.size() / 2, extent.end());
        // not so small a cell that the grid has more than about 2^20 of them along an axis
        const double span = gspan.maxCoeff();
        m_grid_cell = std::max({extent[extent.size() / 2], span / (1 << 20), 1e-300});
    }
}

VolumeMap::~VolumeMap() = default;
VolumeMap::VolumeMap(VolumeMap&&) noexcept = default;

std::optional<uint32_t> VolumeMap::region_of(std::vector<int64_t> tags) const
{
    std::sort(tags.begin(), tags.end());
    tags.erase(std::unique(tags.begin(), tags.end()), tags.end());
    const auto& R = m_volume.regions;
    const auto it = std::find(R.begin(), R.end(), tags);
    if (it == R.end()) return std::nullopt;
    return uint32_t(it - R.begin());
}

std::optional<uint32_t> VolumeMap::region_of_groups(const std::set<std::string>& names) const
{
    // io::collect_tags lists the background in a group "ambient": the tets with no tag but
    // overlays. An application that keeps the background as no tag of its own (simwild) recorded
    // those tets' regions without it -- {} or the overlays alone -- so "ambient" is dropped before
    // matching; one that keeps it as a tag of its own, labelled "ambient" (the offset's tag 0),
    // recorded it, and the group is that tag.
    const bool ambient_tag =
        std::any_of(m_volume.tag_names.begin(), m_volume.tag_names.end(), [](const auto& kv) {
            return kv.second == "ambient";
        });
    std::vector<int64_t> tags;
    for (const std::string& n : names) {
        if (!ambient_tag && n == "ambient") continue;
        const auto it = std::find_if(
            m_volume.tag_names.begin(),
            m_volume.tag_names.end(),
            [&n](const auto& kv) { return kv.second == n; });
        if (it == m_volume.tag_names.end()) return std::nullopt;
        tags.push_back(it->first);
    }
    return region_of(tags);
}

std::shared_ptr<const VolumeMap::OpMap> VolumeMap::op(const size_t k) const
{
    Shared& sh = *m_shared;
    {
        std::lock_guard<std::mutex> lock(sh.mutex);
        if (sh.built[k] == 2) return nullptr;
        if (const auto it = sh.kept.find(k); it != sh.kept.end()) {
            sh.recent.splice(sh.recent.begin(), sh.recent, it->second.at);
            return it->second.map;
        }
    }
    const auto& e = m_volume.edits[k];
    std::vector<const SurfaceMap::Cell*> cells;
    for (uint64_t d = 0; d < e.n_edits; ++d) {
        for (const auto* c : m_surface.cells_of(e.first_edit + m_volume.surface_edit_offset + d)) {
            cells.push_back(c);
        }
    }
    // Built outside the lock, which only the stats of its first build are added under.
    VolumeMapStats stats;
    std::shared_ptr<const OpMap> om;
    std::string why;
    try {
        om = Builder(e, *m_faces[k], std::move(cells), stats, m_options.collapse_atlas).build();
    } catch (const Fail& f) {
        why = f.what();
    } catch (const std::exception& x) {
        // what the history's checks let through: no reason to stop the other operations
        why = std::string("its data does not fit together: ") + x.what();
    }
    std::lock_guard<std::mutex> lock(sh.mutex);
    char& built = sh.built[k];
    if (!om) {
        if (built != 2) {
            ++sh.stats.failed;
            ++sh.stats.failures[why];
            built = 2;
        }
        return nullptr;
    }
    if (built == 0) {
        ++stats.built;
        add(sh.stats, stats);
        built = 1;
    }
    // kept, unless another thread built it meanwhile; the least recently used go past the cap
    if (m_options.cache_bytes > 0 && !sh.kept.count(k)) {
        sh.recent.push_front(k);
        const size_t n = om->bytes();
        sh.kept[k] = {om, n, sh.recent.begin()};
        sh.bytes += n;
        while (sh.bytes > m_options.cache_bytes && !sh.recent.empty()) {
            const auto it = sh.kept.find(sh.recent.back());
            sh.bytes -= it->second.bytes;
            sh.kept.erase(it);
            sh.recent.pop_back();
        }
    }
    return om;
}

void VolumeMap::build_all() const
{
    for (size_t k = 0; k < m_volume.edits.size(); ++k) op(k);
}

std::vector<std::string> VolumeMap::op_kinds(const size_t k) const
{
    std::vector<std::string> out;
    if (const auto om = op(k)) {
        for (const auto& p : om->pairs) out.push_back(p->kind);
    }
    return out;
}

std::vector<VolumeMap::ProbePoint>
VolumeMap::probe(const size_t k, const size_t samples, const unsigned seed) const
{
    std::vector<ProbePoint> out;
    const auto om = op(k);
    if (!om) return out;
    const auto& e = m_volume.edits[k];
    const Tets& Tb = e.tets;
    const Tets Ta = e.tets_after();
    const EditGeometry geo(e);
    const Positions& Pb = geo.X[0];
    std::vector<size_t> cand;
    for (size_t t = 0; t < Tb.size(); ++t) {
        for (const auto& p : om->pairs) {
            if (p->has(Tb[t], true)) {
                cand.push_back(t);
                break;
            }
        }
    }
    if (cand.empty()) return out;
    Eigen::Vector3d lo = Pb[Tb[0][0]], hi = lo;
    for (const Tet& t : Tb) {
        for (const Vid v : t) {
            lo = lo.cwiseMin(Pb[v]);
            hi = hi.cwiseMax(Pb[v]);
        }
    }
    const double size = (hi - lo).norm();
    const double eps = 1e-6 * size;
    // one point through the operation, as map() takes it; nothing if it is not in its tets or
    // a pair cannot map it
    const auto map1 = [&](const Eigen::Vector3d& x,
                          const bool forward,
                          std::vector<const Pair*>* used) -> std::optional<Eigen::Vector3d> {
        const Tets& T1 = forward ? Tb : Ta;
        const auto loc = geo.locate(forward ? 0 : 1, T1, x, [](size_t) { return true; });
        if (!loc || !(loc->min_coordinate >= -1e-9)) return std::nullopt;
        Tet t = T1[loc->tet];
        Eigen::Vector4d b = loc->b.cwiseMax(0.);
        b /= b.sum();
        try {
            om->apply(t, b, forward, used);
            return geo.place(forward ? 1 : 0, t, b);
        } catch (const Fail&) {
            return std::nullopt;
        }
    };
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0.05, 1);
    std::uniform_int_distribution<size_t> pick(0, cand.size() - 1);
    for (size_t s = 0; s < samples; ++s) {
        const Tet& t = Tb[cand[pick(rng)]];
        Eigen::Vector4d w(u(rng), u(rng), u(rng), u(rng));
        w /= w.sum();
        Eigen::Vector3d x = Eigen::Vector3d::Zero();
        for (int c = 0; c < 4; ++c) x += w[c] * Pb[t[c]];
        std::vector<const Pair*> used;
        const auto y = map1(x, true, &used);
        if (!y) continue;
        Eigen::Matrix3d J;
        bool ok = true;
        for (int a = 0; a < 3 && ok; ++a) {
            const auto yp = map1(x + eps * Eigen::Vector3d::Unit(a), true, nullptr);
            const auto ym = map1(x - eps * Eigen::Vector3d::Unit(a), true, nullptr);
            ok = yp && ym;
            if (ok) J.col(a) = (*yp - *ym) / (2 * eps);
        }
        if (!ok) continue;
        const auto back = map1(*y, false, nullptr);
        ProbePoint p;
        std::set<std::string> kinds;
        for (const Pair* q : used) {
            kinds.insert(q->kind);
            p.fallback = p.fallback || !q->real;
        }
        for (const auto& kd : kinds) p.kinds += (p.kinds.empty() ? "" : "+") + kd;
        if (p.kinds.empty()) p.kinds = "none";
        const Eigen::Vector3d sv = J.jacobiSvd().singularValues();
        p.conformal = sv[2] > 0 ? sv[0] / sv[2] : std::numeric_limits<double>::infinity();
        p.det = J.determinant();
        p.roundtrip = back ? (*back - x).norm() / size : std::numeric_limits<double>::infinity();
        out.push_back(p);
    }
    return out;
}

std::string VolumeMap::trace(const size_t k, const Eigen::Vector3d& x) const
{
    std::ostringstream out;
    out.precision(17);
    const auto om = op(k);
    if (!om) return "no map";
    const auto& e = m_volume.edits[k];
    const Tets Ta = e.tets_after();
    const EditGeometry geo(e);
    std::optional<ExactPoint> carried;
    auto step = [&](const Eigen::Vector3d& p,
                    const bool forward) -> std::optional<Eigen::Vector3d> {
        const Tets& T1 = forward ? e.tets : Ta;
        const auto loc = geo.locate(
            forward ? 0 : 1,
            T1,
            p,
            [](size_t) { return true; },
            carried ? &*carried : nullptr);
        if (!loc) {
            out << "  not located\n";
            return std::nullopt;
        }
        Tet t = T1[loc->tet];
        Eigen::Vector4d b = loc->b.cwiseMax(0.);
        b /= b.sum();
        out << "  " << (forward ? "forward" : "back") << ": in tet " << loc->tet << " (" << t[0]
            << " " << t[1] << " " << t[2] << " " << t[3] << ") b " << loc->b.transpose() << "\n";
        // every tet holding p exactly, and the orientation of each
        {
            const int side = forward ? 0 : 1;
            std::vector<ExactPoint> Q = geo.exact ? geo.Xq[side] : std::vector<ExactPoint>();
            if (!geo.exact) {
                for (const auto& v : geo.X[side]) Q.push_back({{Rat(v[0]), Rat(v[1]), Rat(v[2])}});
            }
            const ExactPoint pq = {{Rat(p[0]), Rat(p[1]), Rat(p[2])}};
            out << "    tets:";
            for (size_t q = 0; q < T1.size(); ++q) {
                const Tet& u = T1[q];
                out << " (" << u[0] << " " << u[1] << " " << u[2] << " " << u[3] << ")"
                    << (exact_det(Q[u[0]], Q[u[1]], Q[u[2]], Q[u[3]]).get_sign() > 0 ? "+" : "-");
            }
            out << "\n    op vertices:";
            for (const auto v : e.op_vertices) out << " " << v;
            out << "\n";
            for (size_t q = 0; q < T1.size(); ++q) {
                const Tet& u = T1[q];
                const Rat v = exact_det(Q[u[0]], Q[u[1]], Q[u[2]], Q[u[3]]);
                if (v.get_sign() == 0) continue;
                bool in = true;
                std::ostringstream bs;
                for (int c = 0; c < 4; ++c) {
                    std::array<ExactPoint, 4> w = {{Q[u[0]], Q[u[1]], Q[u[2]], Q[u[3]]}};
                    w[c] = pq;
                    const Rat l = exact_det(w[0], w[1], w[2], w[3]) / v;
                    in = in && l.get_sign() >= 0;
                    bs << " " << l.to_double();
                }
                if (in)
                    out << "    exactly in tet " << q << " (" << u[0] << " " << u[1] << " " << u[2]
                        << " " << u[3] << ") b" << bs.str() << "\n";
            }
        }
        std::vector<const Pair*> used;
        try {
            om->apply(t, b, forward, &used);
            carried = geo.place_exact(forward ? 1 : 0, t, b);
        } catch (const Fail& f) {
            out << "  fail: " << f.what() << "\n";
            return std::nullopt;
        }
        for (const Pair* q : used) {
            out << "    pair " << q->kind << (q->real ? " real" : " fallback");
            if (const auto* rp = dynamic_cast<const RadialPair*>(q)) {
                out << (rp->doubles ? ", doubles" : ", exact") << "; before: conditioning "
                    << rp->Sb->conditioning() << " margin " << rp->Sb->margin()
                    << (rp->Sb->centre_is_double() ? "" : " exact centre")
                    << (rp->Sb->off_doubles() ? " off doubles" : "") << "; after: conditioning "
                    << rp->Sa->conditioning() << " margin " << rp->Sa->margin()
                    << (rp->Sa->centre_is_double() ? "" : " exact centre")
                    << (rp->Sa->off_doubles() ? " off doubles" : "")
                    << (rp->Sb->exact_centre() == rp->Sa->exact_centre() ? "; one centre"
                                                                         : "; two centres");
            }
            out << "\n";
        }
        const Eigen::Vector3d y = to_d(*carried);
        {
            // how thin the tet the point lands in is: its volume over its longest edge cubed
            const Positions& P = geo.X[forward ? 1 : 0];
            double l = 0;
            for (int a = 0; a < 4; ++a) {
                for (int c = a + 1; c < 4; ++c) l = std::max(l, (P[t[a]] - P[t[c]]).norm());
            }
            const double vol =
                (P[t[1]] - P[t[0]]).dot((P[t[2]] - P[t[0]]).cross(P[t[3]] - P[t[0]])) / 6;
            out << "    lands in a tet of relative volume " << vol / (l * l * l) << "\n";
        }
        out << "    -> tet (" << t[0] << " " << t[1] << " " << t[2] << " " << t[3] << ") b "
            << b.transpose() << " at " << y.transpose() << "\n";
        return y;
    };
    out << "op " << k << " at " << x.transpose() << " (surface edits " << e.n_edits << ")\n";
    const auto y = step(x, true);
    if (!y) return out.str();
    const auto z = step(*y, false);
    if (z) out << "  back off by " << (*z - x).norm() << "\n";
    // the same at 2 doubles, exact coordinates through the pairs
    {
        const ExactPoint x0 = to_q(x);
        ExactPoint p = x0;
        for (const bool fw : {true, false}) {
            const Tets& T1 = fw ? e.tets : Ta;
            const auto lq = geo.locate_q(fw ? 0 : 1, T1, p, [](size_t) { return true; });
            if (!lq) {
                out << "  precise: not located\n";
                return out.str();
            }
            Tet t = T1[lq->first];
            QBary bq = lq->second;
            try {
                for (const auto& pr : om->pairs) {
                    if (!pr->has(t, fw)) continue;
                    if (const auto* rp = dynamic_cast<const RadialPair*>(pr.get())) {
                        out << "  precise pair " << rp->kind
                            << (rp->cap.q ? ", exact cap" : ", cap in doubles")
                            << (rp->Sb == rp->Sa ? " shared" : "") << "\n";
                    } else {
                        out << "  precise pair " << pr->kind << "\n";
                    }
                }
                om->apply_q(t, bq, fw, 9);
                round_bary(bq, 9);
            } catch (const Fail& f) {
                out << "  precise: fail " << f.what() << "\n";
                return out.str();
            }
            p = geo.place_q(fw ? 1 : 0, t, bq);
            out << "  precise " << (fw ? "forward" : "back") << " -> (" << t[0] << " " << t[1]
                << " " << t[2] << " " << t[3] << ") b " << bary_d(bq).transpose() << "\n";
        }
        Rat d2(0.);
        for (int d = 0; d < 3; ++d) {
            const Rat diff = p[d] - x0[d];
            d2 = d2 + diff * diff;
        }
        out << "  precise back off by " << std::sqrt(d2.to_double()) << " (exactly)\n";
    }
    return out.str();
}

VolumeMapStats VolumeMap::stats() const
{
    std::lock_guard<std::mutex> lock(m_shared->mutex);
    VolumeMapStats s = m_shared->stats;
    s.kept = m_shared->kept.size();
    s.kept_bytes = m_shared->bytes;
    return s;
}

std::vector<VolumePoint> VolumeMap::to_output(std::vector<VolumePoint> points) const
{
    return map(std::move(points), true);
}

std::vector<VolumePoint> VolumeMap::to_input(std::vector<VolumePoint> points) const
{
    return map(std::move(points), false);
}

namespace {

/// A point exactly: its doubles and further terms summed.
ExactPoint exact_of(const VolumePoint& p)
{
    if (p.exact) return *p.exact;
    ExactPoint q = to_q(p.position);
    for (const auto& t : p.tail) {
        for (int d = 0; d < 3; ++d) q[d] = q[d] + Rat(t[d]);
    }
    return q;
}

/// x as its rounding and `terms` doubles past it: position, then each term the rounding of
/// what is left (a nonoverlapping expansion).
void store(const ExactPoint& x, const size_t terms, VolumePoint& p)
{
    ExactPoint r = x;
    p.position = to_d(r);
    for (int d = 0; d < 3; ++d) r[d] = r[d] - Rat(p.position[d]);
    p.tail.clear();
    // exactly `terms` terms, zeros once what is left is zero: the count is the precision the
    // point is carried at when mapped again
    for (size_t k = 0; k < terms; ++k) {
        const Eigen::Vector3d t = to_d(r);
        p.tail.push_back(t);
        for (int d = 0; d < 3; ++d) r[d] = r[d] - Rat(t[d]);
    }
}

} // namespace

std::vector<VolumePoint> VolumeMap::map(std::vector<VolumePoint> pts, const bool forward) const
{
    // A point given with a low part (VolumePoint::lo) and no further terms is its double-double
    // sum: its one further term. Each point mapped gets the sum of its terms, rounded, as its
    // low part.
    for (auto& p : pts) {
        if (!p.lo.allFinite()) {
            log_and_throw_error("VolumeMap::map: non-finite low part");
        }
        for (const auto& t : p.tail) {
            if (!t.allFinite()) log_and_throw_error("VolumeMap::map: non-finite tail term");
        }
        if (p.position.allFinite() && p.tail.empty() && !p.lo.isZero(0)) p.tail.push_back(p.lo);
    }
    const auto with_lo = [](std::vector<VolumePoint>& v) {
        for (auto& p : v) {
            // a point map writes its points as doubles (its start's exact point is not its
            // image's)
            p.exact.reset();
            if (p.tail.size() == 1) {
                p.lo = p.tail[0];
                continue;
            }
            ExactPoint r{{Rat(0.), Rat(0.), Rat(0.)}};
            for (const auto& t : p.tail) {
                for (int d = 0; d < 3; ++d) r[d] = r[d] + Rat(t[d]);
            }
            p.lo = to_d(r);
        }
        return std::move(v);
    };
    // A point stored with L further terms is carried through the operations at K(L) doubles:
    // as doubles for L = 0, else with exact coordinates through each pair, rounded to L + 1
    // doubles between them (so a point mapped back with its terms takes the same path).
    // Certified, every point is tried as doubles first (still starting at its exact point, and
    // checked against it below): nearly all are in tets where doubles return them to it, and
    // one that does not is mapped again at its own precision at least.
    constexpr size_t kMostTerms = 8;
    const auto K = [](const size_t L) { return L == 0 ? size_t(0) : L + 1; };
    const size_t min_level =
        (m_options.certify && m_options.source_accuracy < 0x1p-51) ? size_t(1) : size_t(0);
    std::vector<size_t> level(pts.size(), 0);
    std::vector<size_t> as_first(pts.size(), 0);
    for (size_t n = 0; n < pts.size(); ++n) {
        level[n] = m_options.certify
                       ? (pts[n].tail.empty()
                              ? min_level
                              : std::max(min_level, std::min(pts[n].tail.size(), kMostTerms)))
                       : pts[n].tail.size();
        as_first[n] = K(level[n]);
    }
    std::vector<std::optional<ExactPoint>> fin;
    std::vector<VolumePoint> out =
        map_once(pts, forward, fin, true, m_options.certify ? &as_first : nullptr);
    for (size_t n = 0; n < out.size(); ++n) {
        if (fin[n]) store(*fin[n], level[n], out[n]);
    }
    if (!m_options.certify) return with_lo(out);
    // Checked by mapping the stored point back: one that does not return to the point it
    // started as, to source_accuracy of the diagonal, is mapped again a level more precisely
    // and stored with a term more.
    const double diagonal = (m_grid_hi - m_grid_lo).stableNorm();
    const double acc_d = m_options.source_accuracy * diagonal;
    if (!std::isfinite(diagonal) || !std::isfinite(acc_d)) {
        log_and_throw_error("VolumeMap::map: non-finite bounding box diagonal");
    }
    const Rat acc(acc_d);
    const Rat acc2 = acc * acc;
    std::vector<size_t> pending;
    for (size_t n = 0; n < out.size(); ++n) {
        if (fin[n]) pending.push_back(n);
    }
    VolumeMapStats seen;
    while (!pending.empty()) {
        std::vector<VolumePoint> q;
        std::vector<size_t> prec;
        for (const size_t n : pending) {
            q.push_back(out[n]);
            prec.push_back(K(level[n]));
        }
        std::vector<std::optional<ExactPoint>> back_exact;
        const std::vector<VolumePoint> back = map_once(q, !forward, back_exact, false, &prec);
        std::vector<size_t> missed;
        for (size_t m = 0; m < pending.size(); ++m) {
            const size_t n = pending[m];
            const ExactPoint b = back_exact[m] ? *back_exact[m] : exact_of(back[m]);
            const ExactPoint a = exact_of(pts[n]);
            Rat d2(0.);
            for (int d = 0; d < 3; ++d) {
                const Rat e = b[d] - a[d];
                d2 = d2 + e * e;
            }
            if (!(d2 <= acc2)) missed.push_back(n);
        }
        if (missed.empty()) break;
        // the missed points again, a level more precisely
        std::vector<VolumePoint> again;
        std::vector<size_t> again_prec, next;
        for (const size_t n : missed) {
            if (level[n] + 1 > kMostTerms) {
                ++seen.uncertified;
                continue;
            }
            level[n] = (level[n] == 0 && pts[n].tail.size() > 1)
                           ? size_t(1)
                           : std::max(level[n] + 1, pts[n].tail.size());
            again.push_back(pts[n]);
            again_prec.push_back(K(level[n]));
            next.push_back(n);
        }
        if (next.empty()) break;
        std::vector<std::optional<ExactPoint>> again_exact;
        const std::vector<VolumePoint> redo =
            map_once(again, forward, again_exact, false, &again_prec);
        for (size_t m = 0; m < next.size(); ++m) {
            const size_t n = next[m];
            out[n] = redo[m];
            if (again_exact[m]) {
                fin[n] = again_exact[m];
                store(*fin[n], level[n], out[n]);
            }
        }
        pending = std::move(next);
    }
    for (const auto& p : out) {
        if (!p.tail.empty()) {
            ++seen.tailed;
            seen.most_terms = std::max(seen.most_terms, p.tail.size());
        }
    }
    std::lock_guard<std::mutex> lock(m_shared->mutex);
    m_shared->stats.tailed += seen.tailed;
    m_shared->stats.uncertified += seen.uncertified;
    m_shared->stats.most_terms = std::max(m_shared->stats.most_terms, seen.most_terms);
    return with_lo(out);
}

std::vector<VolumePoint> VolumeMap::map_once(
    std::vector<VolumePoint> pts,
    const bool forward,
    std::vector<std::optional<ExactPoint>>& exact_out,
    const bool count,
    const std::vector<size_t>* terms,
    const std::vector<ExactPoint>* init_exact,
    std::vector<char>* failed) const
{
    exact_out.assign(pts.size(), std::nullopt);
    if (failed) failed->assign(pts.size(), 0);
    if (pts.empty() || m_volume.edits.empty()) return pts;
    // A grid of the points in the operations' boxes, to find those in an operation's tets: a
    // point outside them all -- far off, or not a number -- is in none.
    const Eigen::Vector3d& lo = m_grid_lo;
    const double h = m_grid_cell;
    const auto inside = [&](const Eigen::Vector3d& x) {
        return (x.array() >= m_grid_lo.array()).all() && (x.array() <= m_grid_hi.array()).all();
    };
    struct KeyHash
    {
        size_t operator()(const std::array<int64_t, 3>& k) const
        {
            return size_t(k[0] * 73856093) ^ size_t(k[1] * 19349663) ^ size_t(k[2] * 83492791);
        }
    };
    const auto key = [&](const Eigen::Vector3d& x) {
        std::array<int64_t, 3> k;
        for (int d = 0; d < 3; ++d) {
            const double f = std::floor((x[d] - lo[d]) / h);
            if (!std::isfinite(f)) {
                k[d] = 0;
            } else if (f < -1e9) {
                k[d] = -1000000000LL;
            } else if (f > 1e9) {
                k[d] = 1000000000LL;
            } else {
                k[d] = int64_t(f);
            }
        }
        return k;
    };
    std::unordered_map<std::array<int64_t, 3>, std::vector<size_t>, KeyHash> grid;
    std::vector<size_t> cell_pos(pts.size(), size_t(-1));
    std::vector<std::array<int64_t, 3>> cell_key(pts.size());
    for (size_t n = 0; n < pts.size(); ++n) {
        if (inside(pts[n].position)) {
            const auto ck = key(pts[n].position);
            auto& bucket = grid[ck];
            cell_key[n] = ck;
            cell_pos[n] = bucket.size();
            bucket.push_back(n);
        }
    }
    const auto move_point = [&](const size_t n, const Eigen::Vector3d& to) {
        const bool in_new = inside(to);
        if (cell_pos[n] != size_t(-1)) {
            if (in_new) {
                const auto nk = key(to);
                if (nk == cell_key[n]) {
                    pts[n].position = to;
                    return;
                }
                auto& old_cell = grid[cell_key[n]];
                const size_t s = cell_pos[n];
                const size_t last = old_cell.back();
                old_cell[s] = last;
                cell_pos[last] = s;
                old_cell.pop_back();
                auto& new_cell = grid[nk];
                cell_key[n] = nk;
                cell_pos[n] = new_cell.size();
                new_cell.push_back(n);
                pts[n].position = to;
                return;
            }
            auto& old_cell = grid[cell_key[n]];
            const size_t s = cell_pos[n];
            const size_t last = old_cell.back();
            old_cell[s] = last;
            cell_pos[last] = s;
            old_cell.pop_back();
            cell_pos[n] = size_t(-1);
            pts[n].position = to;
            return;
        }
        pts[n].position = to;
        if (in_new) {
            const auto nk = key(to);
            auto& new_cell = grid[nk];
            cell_key[n] = nk;
            cell_pos[n] = new_cell.size();
            new_cell.push_back(n);
        }
    };

    // A point an operation with exact positions placed, exactly: the next such operation
    // locates it so. Its tets may be positive only exactly (tets around an application's
    // vertices not rounded yet can be 1e-17 of a regular one thick), which a rounded point may
    // be out of; between operations without exact positions it is its rounding.
    std::vector<std::optional<history::ExactPoint>> exact_at(pts.size());
    // The same, for a point a double-double step placed in a tet whose corners are at their
    // doubles: its coordinates as exact sums of doubles (bounded::Expansion), so the next step
    // needs no rationals; exact_at is then not set, until a step needs it (materialize()).
    std::vector<std::optional<std::array<bounded::Expansion, 3>>> exp_at(pts.size());
    const auto materialize = [&](const size_t n) {
        if (!exp_at[n]) return;
        exact_at[n] = ExactPoint{
            {bounded::rational((*exp_at[n])[0]),
             bounded::rational((*exp_at[n])[1]),
             bounded::rational((*exp_at[n])[2])}};
        exp_at[n].reset();
    };
    std::vector<char> moved(pts.size(), 0);
    std::vector<uint32_t> fallback_reg(pts.size(), VolumePoint::kAnyRegion);
    // per point carried at K > 0 doubles: a bound on how far its last placement's rounding moved it
    std::vector<double> placed_err(pts.size(), 0.);
    // the precision each point is carried at: the caller's, else as many doubles as it has
    // (position and tail), else doubles alone
    std::vector<size_t> precision(pts.size(), 0);
    for (size_t n = 0; n < pts.size(); ++n) {
        precision[n] = terms ? (*terms)[n] : pts[n].tail.empty() ? 0 : pts[n].tail.size() + 1;
    }
    // a point given with exact starting coordinates or further terms starts there, exactly
    for (size_t n = 0; n < pts.size(); ++n) {
        if (init_exact) {
            exact_at[n] = (*init_exact)[n];
        } else if (!pts[n].tail.empty() && pts[n].position.allFinite()) {
            exact_at[n] = exact_of(pts[n]);
        }
    }
    // this call's points' stats, added to the map's at its end
    VolumeMapStats seen;
    const size_t n_edits = m_volume.edits.size();
    for (size_t step = 0; step < n_edits; ++step) {
        const size_t k = forward ? step : n_edits - 1 - step;
        // the points in the box of its positions, before and after
        const auto& [blo, bhi] = m_boxes[k];
        const auto k0 = key(blo), k1 = key(bhi);
        const int64_t dx = k1[0] - k0[0] + 1;
        const int64_t dy = k1[1] - k0[1] + 1;
        const int64_t dz = k1[2] - k0[2] + 1;
        // the grid's cells over the box, one lookup each, unless there are more of them than
        // points: then a box test of every point costs less (a fixed cap on the cells would scan
        // every point of a large call for each large operation)
        const int64_t cell_limit = int64_t(pts.size());
        const bool scan_pts = dx <= 0 || dy <= 0 || dz <= 0 || dx > cell_limit || dy > cell_limit ||
                              dz > cell_limit || (dx * dy > cell_limit) ||
                              (dx * dy * dz > cell_limit);
        std::vector<size_t> cand;
        if (scan_pts) {
            for (size_t n = 0; n < pts.size(); ++n) {
                const auto& x = pts[n].position;
                if (x.allFinite() && (x.array() >= blo.array()).all() &&
                    (x.array() <= bhi.array()).all()) {
                    cand.push_back(n);
                }
            }
        } else {
            for (int64_t a = k0[0]; a <= k1[0]; ++a) {
                for (int64_t b = k0[1]; b <= k1[1]; ++b) {
                    for (int64_t c = k0[2]; c <= k1[2]; ++c) {
                        const auto it = grid.find({{a, b, c}});
                        if (it == grid.end()) continue;
                        for (const size_t n : it->second) {
                            const auto& x = pts[n].position;
                            if ((x.array() >= blo.array()).all() &&
                                (x.array() <= bhi.array()).all()) {
                                cand.push_back(n);
                            }
                        }
                    }
                }
            }
        }
        if (cand.empty()) continue;
        const double op_scale = std::max(
            {(bhi - blo).maxCoeff(), blo.cwiseAbs().maxCoeff(), bhi.cwiseAbs().maxCoeff(), 1e-300});
        // its tets after it, only for an operation some point may be in
        const auto& e = m_volume.edits[k];
        std::vector<uint32_t> regions_after;
        const Tets tets_after = e.tets_after(&regions_after);
        const EditGeometry geo(e, true); // exact positions only where a step needs them
        const int s1 = forward ? 0 : 1, s2 = 1 - s1;
        const Tets& T1 = forward ? e.tets : tets_after;
        const std::vector<uint32_t>& R1 = forward ? e.regions : regions_after;
        const Tets& T2 = forward ? tets_after : e.tets;
        const std::vector<uint32_t>& R2 = forward ? regions_after : e.regions;
        std::map<Tet, uint32_t> region_after;
        for (size_t t = 0; t < T2.size(); ++t) region_after[sorted(T2[t])] = R2[t];
        std::shared_ptr<const OpMap> om;
        bool tried = false;
        // The point of tet t (side s2) with coordinates b (non-negative, summing to about one),
        // where t's corners are at their doubles: every coordinate but the largest as given
        // (rounded to doubles, or double-doubles), the largest one minus the others, so the
        // point is in t exactly; its coordinates exact sums of doubles. False (nothing set)
        // where a corner is off its double or a product would underflow.
        const auto place_expansion_dd =
            [&](const size_t n, const Tet& t, const std::array<bounded::DD, 4>& bv) {
                for (int c = 0; c < 4; ++c) {
                    if (!geo.at_double[s2][t[c]]) return false;
                }
                int m = 0;
                for (int c = 1; c < 4; ++c) {
                    if (bv[c].hi > bv[m].hi) m = c;
                }
                // the coordinates as expansions, the largest one minus the others
                std::array<bounded::Expansion, 4> be;
                be[m].c.push_back(1.);
                for (int c = 0; c < 4; ++c) {
                    if (c == m) continue;
                    be[c] = bounded::of_dd(bv[c]);
                    bounded::grow_into(be[m], -bv[c].lo);
                    bounded::grow_into(be[m], -bv[c].hi);
                }
                std::array<bounded::Expansion, 3> x;
                bounded::Expansion scaled;
                bool ok = be[m].ok;
                for (int d = 0; d < 3 && ok; ++d) {
                    x[d].c.reserve(16);
                    for (int c = 0; c < 4; ++c) {
                        bounded::scale_into(scaled, be[c], geo.X[s2][t[c]][d]);
                        x[d] = bounded::sum(std::move(x[d]), scaled);
                    }
                    ok = x[d].ok;
                }
                if (!ok) return false;
                exp_at[n] = std::move(x);
                exact_at[n].reset();
                return true;
            };
        const auto place_expansion = [&](const size_t n, const Tet& t, const Eigen::Vector4d& b) {
            // normalized as place_exact() does (in doubles: the point moves by a rounding)
            double sum = 0;
            for (int c = 0; c < 4; ++c) sum += std::max(b[c], 0.);
            if (!(sum > 0) || !std::isfinite(sum)) return false;
            std::array<bounded::DD, 4> bv;
            for (int c = 0; c < 4; ++c) bv[c] = bounded::DD{std::max(b[c], 0.) / sum, 0};
            return place_expansion_dd(n, t, bv);
        };
        const auto exp_pos = [&](const size_t n) {
            Eigen::Vector3d y;
            for (int d = 0; d < 3; ++d) y[d] = bounded::bounded((*exp_at[n])[d]).v.hi;
            return y;
        };
        // One point's step in double-doubles: 1 if done (the point placed, as exactly as the
        // exact step would, its bound added to placed_err), -1 if the point is provably in none of
        // the operation's tets (as the exact step finds), 0 if the bounds cannot decide some step
        // -- then nothing has changed, and the step is taken exactly.
        const auto dd_step = [&](const size_t n) -> int {
            const bool any = pts[n].region == VolumePoint::kAnyRegion;
            const auto accept = [&](size_t q) { return any || R1[q] == pts[n].region; };
            bounded::Point pd;
            if (exp_at[n]) {
                for (int d = 0; d < 3; ++d) pd[d] = bounded::bounded((*exp_at[n])[d]);
            } else {
                pd = bounded::of(*exact_at[n]);
            }
            std::pair<size_t, DBary> loc;
            const int w = geo.locate_dd(s1, T1, pd, accept, loc);
            if (w < 0) {
                // the exact step's fallback for a caller's point given as doubles
                if (!moved[n] && pts[n].tail.empty() && geo.exact) return 0;
                return -1;
            }
            if (w == 0) return 0;
            if (!tried) {
                om = op(k);
                tried = true;
            }
            if (!om) return 0;
            const size_t bt = loc.first;
            Tet t = T1[bt];
            DBary b = loc.second;
            const Tet t0 = t;
            const int mapped = om->apply_dd(t, b, forward);
            if (mapped < 0) return 0;
            const auto it = region_after.find(sorted(t));
            if (it == region_after.end()) return 0;
            const bool is_identity =
                mapped == 0 && t == t0 &&
                std::all_of(t.begin(), t.end(), [&](Vid v) { return geo.stays(v); });
            // Verify the double-double output coordinates are tightly bounded before mutating
            // any point/stats state; if a sliver lost too many bits, fall back to exact GMP.
            int m = 0;
            std::array<bounded::DD, 4> bv;
            double moved_by = 0;
            if (!is_identity) {
                for (int c = 1; c < 4; ++c) {
                    if (b[c].v.hi > b[m].v.hi) m = c;
                }
                double rest_hi = 0;
                for (int c = 0; c < 4; ++c) {
                    if (!std::isfinite(b[c].v.hi) || !std::isfinite(b[c].v.lo) ||
                        !std::isfinite(b[c].rad())) {
                        return 0;
                    }
                    bv[c] = b[c].v.hi <= 0 ? bounded::DD{0, 0} : b[c].v;
                    moved_by += b[c].rad();
                    if (c != m) rest_hi += bv[c].hi;
                }
                if (!(moved_by <= 0x1p-65) || !(rest_hi < 1. - 0x1p-50)) return 0;
            }
            // p strictly inside one tet is in no tet of another region: not on an interface. At
            // double positions the exact step counts a point near another region's tet as on
            // the interface too (unrecorded splits round interface corners): fall back to it only
            // when p is not provably far outside every tet of any other region.
            if (any && !geo.exact) {
                const Eigen::Vector3d& pp = pts[n].position;
                const double near_slack =
                    std::sqrt(3.) * std::ldexp(std::max(op_scale, pp.cwiseAbs().maxCoeff()), -46);
                const Positions& P1 = geo.X[s1];
                for (size_t q = 0; q < T1.size(); ++q) {
                    if (R1[q] == R1[bt]) continue;
                    const Tet& tq = T1[q];
                    Eigen::Vector3d tlo = P1[tq[0]], thi = tlo;
                    for (int c = 1; c < 4; ++c) {
                        tlo = tlo.cwiseMin(P1[tq[c]]);
                        thi = thi.cwiseMax(P1[tq[c]]);
                    }
                    const double pad =
                        2.0 * near_slack +
                        1e-11 *
                            std::max(op_scale, (thi - tlo).maxCoeff() + pp.cwiseAbs().maxCoeff());
                    if (((pp.array() < tlo.array() - pad) || (pp.array() > thi.array() + pad))
                            .any()) {
                        continue;
                    }
                    bool far_out = false;
                    const double M = std::max(
                        {op_scale,
                         pp.cwiseAbs().maxCoeff(),
                         tlo.cwiseAbs().maxCoeff(),
                         thi.cwiseAbs().maxCoeff()});
                    for (int c = 0; c < 4; ++c) {
                        const Eigen::Vector3d &o = P1[tq[c]], &u = P1[tq[(c + 1) % 4]],
                                              &v = P1[tq[(c + 2) % 4]], &pw = P1[tq[(c + 3) % 4]];
                        const Eigen::Vector3d nv = (v - u).cross(pw - u);
                        const double vol_d = (o - u).dot(nv);
                        const double nvn = nv.norm();
                        if (std::abs(vol_d) <= 1e-100 || nvn <= 1e-150) continue;
                        const double sgn_v = vol_d > 0.0 ? 1.0 : -1.0;
                        const double bound =
                            (near_slack + 64.0 * std::numeric_limits<double>::epsilon() * M) * nvn +
                            1e-280;
                        if (sgn_v * (pp - u).dot(nv) < -bound) {
                            far_out = true;
                            break;
                        }
                    }
                    if (!far_out) return 0;
                }
            }
            if (any) {
                if (geo.exact) {
                    pts[n].region = R1[bt];
                } else if (fallback_reg[n] == VolumePoint::kAnyRegion) {
                    fallback_reg[n] = R1[bt];
                }
            }
            const uint32_t cur_reg =
                (pts[n].region == VolumePoint::kAnyRegion) ? R1[bt] : pts[n].region;
            if (it->second != cur_reg) {
                ++seen.region_changed;
                if (!om->keeps_surface) pts[n].region = it->second;
            }
            if (is_identity) return 1;
            // the coordinates rounded to two doubles in the tet, as the exact step rounds them
            // (a double-double is two doubles; one below zero by its bound is the zero it may
            // be), then placed exactly
            const size_t K = precision[n];
            const Eigen::Vector3d old_pos = pts[n].position;
            Eigen::Vector3d new_pos;
            if (place_expansion_dd(n, t, bv)) {
                new_pos = exp_pos(n);
            } else {
                QBary bq;
                Rat rest(0.);
                for (int c = 0; c < 4; ++c) {
                    if (c == m) continue;
                    bq[c] = bounded::exact(bv[c]);
                    rest = rest + bq[c];
                }
                bq[m] = Rat(1.) - rest;
                exact_at[n] = geo.place_q(s2, t, bq);
                exp_at[n].reset();
                new_pos = to_d(*exact_at[n]);
            }
            const Positions& P2 = geo.X[s2];
            double diam = 0;
            for (int a = 0; a < 4; ++a) {
                for (int c = a + 1; c < 4; ++c) diam = std::max(diam, (P2[t[a]] - P2[t[c]]).norm());
            }
            // the rounding as in the exact step, and how far the bounds let the coordinates be
            // off the exact image's: each coordinate's error moves the point by at most it times
            // the tet's longest edge (twice, for the largest coordinate taking up the others')
            placed_err[n] = bounded::up(std::ldexp(diam, 5 - 53 * int(K)) + 2 * moved_by * diam);
            if (pts[n].region == VolumePoint::kAnyRegion &&
                (new_pos - old_pos).norm() > 1e-13 * std::max(op_scale, old_pos.norm())) {
                pts[n].region = it->second;
            }
            move_point(n, new_pos);
            moved[n] = 1;
            return 1;
        };
        // a point's exact coordinates (K > 0), set before each use: made once, not per point
        QBary bq;
        for (const size_t n : cand) {
            // the tet of the point's region holding it
            const bool any = pts[n].region == VolumePoint::kAnyRegion;
            const auto accept = [&](size_t t) { return any || R1[t] == pts[n].region; };
            // carried at K doubles (exact coordinates through the pairs), or as doubles (K 0)
            const size_t K = precision[n];
            size_t bt = 0;
            Eigen::Vector4d bb;
            if (K == 0) {
                const auto loc = geo.locate(
                    s1,
                    T1,
                    pts[n].position,
                    accept,
                    exact_at[n].has_value() || exp_at[n].has_value(),
                    [&]() -> const ExactPoint* {
                        materialize(n);
                        return &*exact_at[n];
                    },
                    [&]() -> bounded::Point {
                        if (exp_at[n]) {
                            bounded::Point q;
                            for (int d = 0; d < 3; ++d) q[d] = bounded::bounded((*exp_at[n])[d]);
                            return q;
                        }
                        if (exact_at[n]) return bounded::of(*exact_at[n]);
                        return bounded::of(pts[n].position);
                    });
                if (!loc) continue;
                bt = loc->tet;
                bb = loc->b;
                // Fast K = 0 double pass: if this misses a round trip under certify, map()
                // re-maps the point at K >= 2 through the exact locate_q branch below.
                if (!(loc->min_coordinate >= -1e-9)) continue; // not in the operation's tets
            } else {
                if (!exact_at[n] && !exp_at[n]) exact_at[n] = to_q(pts[n].position);
                // Carried at two doubles: the step in double-doubles first, where their bounds
                // decide every sign (Pair::map_dd), else exactly below.
                if (K == 2) {
                    const int r = dd_step(n);
                    if (r > 0) {
                        ++seen.dd_steps;
                        continue;
                    }
                    if (r < 0) continue; // provably in none of the operation's tets
                    ++seen.exact_steps;
                }
                // a point as the caller gave it (position and tail) stands for the exact one
                // it was stored from, to within its last term's rounding: off a face of its
                // region's tets by at most that, it is in them
                double slack = 0;
                if (moved[n]) {
                    slack = placed_err[n];
                } else if (init_exact) {
                    slack = 0;
                } else if (!pts[n].tail.empty()) {
                    slack =
                        std::sqrt(3.) * std::ldexp(pts[n].tail.back().cwiseAbs().maxCoeff(), -52);
                } else {
                    slack = std::sqrt(3.) * std::ldexp(pts[n].position.cwiseAbs().maxCoeff(), -52);
                }
                if (!geo.exact) {
                    // When the history stores only double vertex positions, unrecorded midpoint
                    // splits round inter-region face corners to doubles (~0.5 ulp).
                    slack = std::max(
                        slack,
                        std::sqrt(3.) *
                            std::ldexp(
                                std::max(op_scale, pts[n].position.cwiseAbs().maxCoeff()),
                                -48));
                }
                // Fast double-double negative filter and single-tet hint before materializing
                // exact GMP coordinates for the operation: pad the interval by `slack` so a point
                // provably outside every tet even after `slack` skips ensure_q()/locate_q()
                // completely, and one provably strictly inside tet `loc_dd.first` tries that tet
                // first in locate_q().
                std::optional<size_t> dd_hint;
                if (K > 2 && std::isfinite(slack)) {
                    bounded::Point pd_f =
                        exp_at[n]
                            ? bounded::
                                  Point{{bounded::bounded((*exp_at[n])[0]), bounded::bounded((*exp_at[n])[1]), bounded::bounded((*exp_at[n])[2])}}
                            : bounded::of(*exact_at[n]);
                    if (slack > 0.0) {
                        const double sp = bounded::up(slack);
                        for (int d = 0; d < 3; ++d) pd_f[d].e = bounded::up(pd_f[d].e + sp);
                    }
                    std::pair<size_t, DBary> loc_f;
                    const int wf = geo.locate_dd(s1, T1, pd_f, accept, loc_f);
                    if (wf < 0) {
                        if (!(!moved[n] && pts[n].tail.empty() && geo.exact && !init_exact))
                            continue;
                    } else if (wf > 0) {
                        dd_hint = loc_f.first;
                    }
                }
                materialize(n);
                std::optional<std::pair<size_t, QBary>> lq;
                if (dd_hint) {
                    geo.ensure_q();
                    const Tet& th = T1[*dd_hint];
                    if (const auto bh = q_barycentric(
                            *exact_at[n],
                            geo.Xq[s1][th[0]],
                            geo.Xq[s1][th[1]],
                            geo.Xq[s1][th[2]],
                            geo.Xq[s1][th[3]])) {
                        bool all_ge = true;
                        for (const Rat& c : *bh) {
                            if (c.get_sign() < 0) {
                                all_ge = false;
                                break;
                            }
                        }
                        if (all_ge) lq = std::make_pair(*dd_hint, *bh);
                    }
                }
                if (!lq) lq = geo.locate_q(s1, T1, *exact_at[n], accept, slack);
                if (!lq && !moved[n] && pts[n].tail.empty() && geo.exact && !init_exact) {
                    // Given as doubles, a point of the mesh as a file of the doubles has it: in
                    // none of the tets at the exact positions, the tet at the doubles holding it,
                    // exactly -- and then the point of the same coordinates in that tet at the
                    // exact positions.
                    lq = geo.locate_at_doubles(s1, T1, *exact_at[n], accept);
                }
                if (!lq) continue;
                bt = lq->first;
                bq = std::move(lq->second);
            }
            const auto check_interface = [&]() {
                materialize(n);
                bool multi_reg = false;
                for (const uint32_t r : R1) {
                    if (r != R1[bt]) {
                        multi_reg = true;
                        break;
                    }
                }
                if (!multi_reg) return false;
                const ExactPoint xq = exact_at[n] ? *exact_at[n] : to_q(pts[n].position);
                if (geo.exact) {
                    return geo
                        .locate_q_strict(s1, T1, xq, [&](size_t q) { return R1[q] != R1[bt]; })
                        .has_value();
                }
                const double near_slack =
                    std::sqrt(3.) *
                    std::ldexp(std::max(op_scale, pts[n].position.cwiseAbs().maxCoeff()), -46);
                return geo
                    .locate_q(
                        s1,
                        T1,
                        xq,
                        [&](size_t q) { return R1[q] != R1[bt]; },
                        near_slack)
                    .has_value();
            };
            if (any) {
                if (geo.exact) {
                    if (!check_interface()) {
                        pts[n].region = R1[bt];
                    } else if (fallback_reg[n] == VolumePoint::kAnyRegion) {
                        fallback_reg[n] = R1[bt];
                    }
                } else if (fallback_reg[n] == VolumePoint::kAnyRegion && !check_interface()) {
                    fallback_reg[n] = R1[bt];
                }
            }
            if (!tried) {
                om = op(k);
                tried = true;
            }
            if (!om) {
                ++seen.through_failed;
                if (failed) (*failed)[n] = 1;
                continue;
            }
            Tet t = T1[bt];
            Eigen::Vector4d b = Eigen::Vector4d::Zero();
            if (K == 0) {
                b = bb.cwiseMax(0.);
                b /= b.sum();
            }
            const Tet t0 = t;
            bool mapped = false;
            try {
                mapped = K == 0 ? om->apply(t, b, forward) : om->apply_q(t, bq, forward, K);
                // coordinates no point has -- not numbers, or none positive: a pair's doubles
                // that lost the point -- fail it here, before anything of it changes, rather
                // than in the placement below (place_exact(), round_bary())
                const bool a_point = K == 0 ? b.allFinite() && b.maxCoeff() > 0
                                            : std::any_of(bq.begin(), bq.end(), [](const Rat& c) {
                                                  return c.get_sign() > 0;
                                              });
                if (!a_point) throw Fail("a point mapped to coordinates no point has");
            } catch (const Fail&) {
                ++seen.through_failed;
                if (failed) (*failed)[n] = 1;
                continue;
            }
            const auto it = region_after.find(sorted(t));
            if (it == region_after.end()) {
                ++seen.through_failed;
                if (failed) (*failed)[n] = 1;
                continue;
            }
            const uint32_t cur_reg =
                (pts[n].region == VolumePoint::kAnyRegion) ? R1[bt] : pts[n].region;
            if (it->second != cur_reg) {
                ++seen.region_changed;
                // a map that does not keep the surface takes the point into another region:
                // it is in that one now, for the operations that follow
                if (!om->keeps_surface) pts[n].region = it->second;
            }
            // in a tet no pair maps and whose corners stay: the point stays, exactly
            if (!mapped && t == t0 &&
                std::all_of(t.begin(), t.end(), [&](Vid v) { return geo.stays(v); })) {
                continue;
            }
            const Eigen::Vector3d old_pos = pts[n].position;
            const bool pre_on_interface =
                (pts[n].region == VolumePoint::kAnyRegion) ? check_interface() : false;
            // placed exactly, at the exact positions (or the doubles, exactly): the next
            // operation locates the point so, whatever thin tets it lands in
            if (K == 0) {
                // at doubles' corners, the coordinates as round_bary() makes them -- all but the
                // largest the doubles, the largest one minus the others -- the point an exact
                // sum of doubles; else exactly at the exact positions
                // (a point placed exactly drops its earlier sum of doubles, which would
                // otherwise stand for it still)
                if (!place_expansion(n, t, b)) {
                    exact_at[n] = geo.place_exact(s2, t, b);
                    exp_at[n].reset();
                }
            } else {
                // the coordinates rounded to K doubles in the tet (non-negative, so the point
                // stays in it, and in its region), then placed exactly: never rounded in space
                round_bary(bq, K);
                exact_at[n] = geo.place_q(s2, t, bq);
                exp_at[n].reset();
                // how far rounding the coordinates to K doubles can have moved it: each by a
                // relative 2^-53K of at most 1, the sum renormalized -- at most 2^(5-53K) of
                // the tet's longest edge. The next operation may find it out of its region's
                // tets by that much (a point on a face between regions), and no more.
                const Positions& P2 = geo.X[s2];
                double diam = 0;
                for (int a = 0; a < 4; ++a) {
                    for (int c = a + 1; c < 4; ++c)
                        diam = std::max(diam, (P2[t[a]] - P2[t[c]]).norm());
                }
                placed_err[n] = std::ldexp(diam, 5 - 53 * int(K));
            }
            const Eigen::Vector3d new_pos = exp_at[n] ? exp_pos(n) : to_d(*exact_at[n]);
            if (pts[n].region == VolumePoint::kAnyRegion && !pre_on_interface &&
                (new_pos - old_pos).norm() > 1e-13 * std::max(op_scale, old_pos.norm())) {
                pts[n].region = it->second;
            }
            move_point(n, new_pos);
            moved[n] = 1;
        }
        seen.exact_locates += geo.n_exact_locates;
    }
    for (size_t n = 0; n < pts.size(); ++n) {
        if (!moved[n] && pts[n].region == VolumePoint::kAnyRegion &&
            fallback_reg[n] != VolumePoint::kAnyRegion) {
            pts[n].region = fallback_reg[n];
        }
    }
    if (count) {
        std::lock_guard<std::mutex> lock(m_shared->mutex);
        add(m_shared->stats, seen);
    }
    for (size_t n = 0; n < pts.size(); ++n) {
        materialize(n);
        if (moved[n]) exact_out[n] = std::move(exact_at[n]);
    }
    return pts;
}

// Surfaces through the map (in its own file).
#include "volume_surfaces.inl"


} // namespace wmtk::components::tracking
