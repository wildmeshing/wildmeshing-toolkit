#include "CurveMap.hpp"

#include <wmtk/history/Replay.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>

namespace wmtk::components::tracking {

namespace {

using history::CurveReplay;
using history::Edit;
using history::EditKind;
using Segment = std::array<uint64_t, 2>;
constexpr uint64_t kNone = history::kNoVertex;

/// A segment's corners and their positions.
struct Geometry
{
    Segment corners;
    std::array<Eigen::Vector3d, 2> p;
    /// The low parts of p (history::VertexMove::lo).
    std::array<Eigen::Vector3d, 2> lo = {{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
    bool operator==(const Geometry& o) const
    {
        return corners == o.corners && p == o.p && lo == o.lo;
    }
};

Geometry geometry(const CurveReplay& r, const uint64_t f)
{
    const Segment& c = r.faces()[f];
    return {
        c,
        {{r.vertices()[c[0]], r.vertices()[c[1]]}},
        {{r.vertices_lo()[c[0]], r.vertices_lo()[c[1]]}}};
}

/// The length of the segment from p0 + lo0 to p1 + lo1, in double-double, rounded.
double length_dd(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& lo0,
    const Eigen::Vector3d& p1,
    const Eigen::Vector3d& lo1)
{
    const Vector3dd d = to_dd(p1, lo1) - to_dd(p0, lo0);
    return sqrt(d.dot(d)).to_double();
}
double length_dd(const Geometry& g)
{
    return length_dd(g.p[0], g.lo[0], g.p[1], g.lo[1]);
}

/// Corner k of segment f in double-double: `p` plus its low part, if `lo` has any.
using Ends = std::vector<std::array<Eigen::Vector3d, 2>>;
Vector3dd end_dd(const Ends& p, const Ends& lo, const uint64_t f, const int k)
{
    return lo.empty() ? to_dd(p[f][k]) : to_dd(p[f][k], lo[f][k]);
}

/// What a vertex is on one side of an operation.
struct VertexState
{
    bool alive = false;
    size_t valence = 0;
    bool feature = false;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
};

VertexState state_of(const CurveReplay& r, const uint64_t v)
{
    VertexState s;
    if (v >= r.vertices().size() || !r.vertex_alive()[v]) return s;
    s.alive = true;
    s.valence = r.faces_of(v).size();
    s.feature = r.is_feature({{v}});
    s.p = r.vertices()[v];
    return s;
}

/// The parameter of the point of segment (a, b) nearest x, in [0, 1].
double parameter(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& x)
{
    const Eigen::Vector3d d = b - a;
    const double l2 = d.squaredNorm();
    if (!(l2 > 0)) return 0;
    return std::clamp((x - a).dot(d) / l2, 0., 1.);
}

Eigen::Vector2d bary_of(const double t)
{
    return Eigen::Vector2d(1 - t, t);
}

template <typename T>
const T* find_in(const std::vector<std::pair<uint64_t, T>>& sorted, const uint64_t key)
{
    const auto it = std::lower_bound(
        sorted.begin(),
        sorted.end(),
        key,
        [](const std::pair<uint64_t, T>& e, uint64_t k) { return e.first < k; });
    return it != sorted.end() && it->first == key ? &it->second : nullptr;
}

using Placed = std::pair<uint64_t, std::array<Eigen::Vector3d, 2>>;

/// The nearest point to x of the segments `to` (Step::near_before).
CurvePoint nearest_on(const std::vector<Placed>& to, const Eigen::Vector3d& x)
{
    double best = std::numeric_limits<double>::infinity();
    CurvePoint p{to.front().first, Eigen::Vector2d(1, 0), Eigen::Vector2d::Zero()};
    for (const auto& [g, c] : to) {
        const Eigen::Vector3d d = c[1] - c[0];
        const double l2 = d.squaredNorm();
        const double t = l2 > 0 ? std::clamp((x - c[0]).dot(d) / l2, 0., 1.) : 0.;
        const double dist = (c[0] + d * t - x).squaredNorm();
        if (dist < best) {
            best = dist;
            p = {g, Eigen::Vector2d(1 - t, t), Eigen::Vector2d::Zero()};
        }
    }
    return p;
}

/// Where p, on one of the segments `on`, is.
Eigen::Vector3d place_on(const std::vector<Placed>& on, const CurvePoint& p)
{
    const auto it =
        std::find_if(on.begin(), on.end(), [&](const Placed& s) { return s.first == p.segment; });
    return it->second[0] * p.bary[0] + it->second[1] * p.bary[1];
}

/// The distance between two segments.
double between(const std::array<Eigen::Vector3d, 2>& p, const std::array<Eigen::Vector3d, 2>& q)
{
    // From an end of one to the other, or between points inside both.
    double best = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 2; ++k) {
        for (const auto& [x, s] : {std::pair{&p[k], &q}, {&q[k], &p}}) {
            const Eigen::Vector3d d = (*s)[1] - (*s)[0];
            const double l2 = d.squaredNorm();
            const double t = l2 > 0 ? std::clamp((*x - (*s)[0]).dot(d) / l2, 0., 1.) : 0.;
            best = std::min(best, ((*s)[0] + d * t - *x).norm());
        }
    }
    const Eigen::Vector3d u = p[1] - p[0], v = q[1] - q[0], w = p[0] - q[0];
    const double a = u.dot(u), b = u.dot(v), c = v.dot(v), d = u.dot(w), e = v.dot(w);
    const double den = a * c - b * b;
    if (den > 1e-14 * a * c) {
        const double s = (b * e - c * d) / den, t = (a * e - b * d) / den;
        if (s > 0 && s < 1 && t > 0 && t < 1) best = std::min(best, (w + s * u - t * v).norm());
    }
    return best;
}

/// Whether going from x, on the segment `ends`, to y is going along it more than off it.
bool pulled_along(
    const std::array<Eigen::Vector3d, 2>& ends,
    const Eigen::Vector3d& x,
    const Eigen::Vector3d& y)
{
    const Eigen::Vector3d d = ends[1] - ends[0], m = y - x;
    return std::abs(m.dot(d)) > 0.5 * m.norm() * d.norm();
}

} // namespace

/// The segments near a point, as the edits change them (Step::near_onto). A grid of cells about
/// as large as a segment, each with the segments that pass through it, or did: one that changed is
/// added again and never taken out, and a query looks at where each is now.
class CurveMap::SegmentGrid
{
public:
    explicit SegmentGrid(const CurveReplay& r)
    {
        Eigen::AlignedBox3d box;
        for (uint64_t v = 0; v < r.vertices().size(); ++v) {
            if (r.vertex_alive()[v]) box.extend(r.vertices()[v]);
        }
        if (!box.isEmpty()) m_least = 1e-6 * box.diagonal().norm();
    }
    /// The segments of `r` within `reach` of `c`, in order.
    std::vector<uint64_t> near(const CurveReplay& r, const Eigen::Vector3d& c, const double reach)
    {
        if (!m_built || m_entries > 4 * m_entries_built + 1000) build(r);
        const std::array<int64_t, 3> lo = cell_of(c.array() - reach),
                                     hi = cell_of(c.array() + reach);
        std::array<int64_t, 3> a, b;
        double n_cells = 1;
        for (int k = 0; k < 3; ++k) {
            a[k] = std::max(lo[k], m_lo[k]);
            b[k] = std::min(hi[k], m_hi[k]);
            n_cells *= double(std::max<int64_t>(0, b[k] - a[k] + 1));
        }
        std::vector<uint64_t> out;
        const auto take = [&](const uint64_t g) {
            if (g < r.faces().size() && r.face_alive()[g] && distance(r, g, c) <= reach)
                out.push_back(g);
        };
        if (n_cells > double(m_entries_built)) {
            for (uint64_t g = 0; g < r.faces().size(); ++g) take(g);
            return out;
        }
        std::vector<uint64_t> found;
        for (int64_t x = a[0]; x <= b[0]; ++x) {
            for (int64_t y = a[1]; y <= b[1]; ++y) {
                for (int64_t z = a[2]; z <= b[2]; ++z) {
                    const auto it = m_cells.find({{x, y, z}});
                    if (it == m_cells.end()) continue;
                    found.insert(found.end(), it->second.begin(), it->second.end());
                }
            }
        }
        std::sort(found.begin(), found.end());
        found.erase(std::unique(found.begin(), found.end()), found.end());
        for (const uint64_t g : found) take(g);
        return out;
    }
    /// Segment g of `r` is new, or where it was not.
    void add(const CurveReplay& r, const uint64_t g)
    {
        if (!m_built) return;
        const Eigen::Vector3d &p = r.vertices()[r.faces()[g][0]],
                              &q = r.vertices()[r.faces()[g][1]];
        // Far outside the box the cells were made for: they no longer fit the curves.
        const double far = (p - m_origin).cwiseAbs().cwiseMax((q - m_origin).cwiseAbs()).maxCoeff();
        if (!(far <= 1e5 * m_cell)) return clear();
        // Piece by piece, none longer than a cell, each into the cells of its box.
        const int n = std::max(1, int(std::ceil((q - p).norm() / m_cell)));
        for (int i = 0; i < n; ++i) {
            const Eigen::Vector3d u = p + (q - p) * (double(i) / n),
                                  v = p + (q - p) * (double(i + 1) / n);
            const std::array<int64_t, 3> a = cell_of(u.cwiseMin(v)), b = cell_of(u.cwiseMax(v));
            for (int k = 0; k < 3; ++k) {
                m_lo[k] = std::min(m_lo[k], a[k]);
                m_hi[k] = std::max(m_hi[k], b[k]);
            }
            for (int64_t x = a[0]; x <= b[0]; ++x) {
                for (int64_t y = a[1]; y <= b[1]; ++y) {
                    for (int64_t z = a[2]; z <= b[2]; ++z) {
                        std::vector<uint64_t>& in = m_cells[{{x, y, z}}];
                        if (!in.empty() && in.back() == g) continue;
                        in.push_back(g);
                        ++m_entries;
                    }
                }
            }
        }
    }
    /// The segments were renumbered, or changed all at once: built again when next asked.
    void clear() { m_built = false; }
    /// The least pull to follow (Step::near_onto): a millionth of the curves' extent, far below
    /// any envelope. An arrangement leaves segments much shorter, by the hundred thousand.
    double least() const { return m_least; }

private:
    /// How far c is from segment g.
    static double distance(const CurveReplay& r, const uint64_t g, const Eigen::Vector3d& c)
    {
        const Eigen::Vector3d &a = r.vertices()[r.faces()[g][0]],
                              &b = r.vertices()[r.faces()[g][1]];
        const double l2 = (b - a).squaredNorm();
        const double t = l2 > 0 ? std::clamp((c - a).dot(b - a) / l2, 0., 1.) : 0.;
        return (a + t * (b - a) - c).norm();
    }
    struct Hash
    {
        size_t operator()(const std::array<int64_t, 3>& c) const
        {
            uint64_t h = 0;
            for (const int64_t x : c) h = (h ^ uint64_t(x)) * 0x9E3779B97F4A7C15ull;
            return size_t(h ^ (h >> 32));
        }
    };
    std::array<int64_t, 3> cell_of(const Eigen::Vector3d& x) const
    {
        std::array<int64_t, 3> c;
        for (int k = 0; k < 3; ++k) {
            const double i = std::floor((x[k] - m_origin[k]) / m_cell);
            c[k] = int64_t(std::clamp(i, -1e15, 1e15));
        }
        return c;
    }
    void build(const CurveReplay& r)
    {
        m_cells.clear();
        m_entries = 0;
        m_lo.fill(std::numeric_limits<int64_t>::max());
        m_hi.fill(std::numeric_limits<int64_t>::min());
        Eigen::AlignedBox3d box;
        double total = 0;
        size_t n = 0;
        for (uint64_t g = 0; g < r.faces().size(); ++g) {
            if (!r.face_alive()[g]) continue;
            const Eigen::Vector3d &a = r.vertices()[r.faces()[g][0]],
                                  &b = r.vertices()[r.faces()[g][1]];
            box.extend(a).extend(b);
            total += (b - a).norm();
            ++n;
        }
        m_built = true;
        m_origin = n > 0 ? Eigen::Vector3d(box.min()) : Eigen::Vector3d(0, 0, 0);
        // The mean length, but no more than 4096 cells across.
        m_cell = n > 0 ? std::max(total / double(n), box.diagonal().norm() / 4096) : 1;
        if (!(m_cell > 0)) m_cell = 1;
        for (uint64_t g = 0; g < r.faces().size(); ++g) {
            if (r.face_alive()[g]) add(r, g);
        }
        m_built = true;
        m_entries_built = m_entries;
    }

    double m_least = 0;
    bool m_built = false;
    double m_cell = 1;
    Eigen::Vector3d m_origin = Eigen::Vector3d::Zero();
    std::array<int64_t, 3> m_lo, m_hi;
    std::unordered_map<std::array<int64_t, 3>, std::vector<uint64_t>, Hash> m_cells;
    size_t m_entries = 0, m_entries_built = 0;
};

CurveMap::CurveMap(const history::CurveHistory& h, const CurveMapOptions& options)
{
    CurveReplay r(h);
    m_in_vertices = r.vertices();
    m_in_segments = r.faces();
    m_in_alive = r.face_alive();
    for (const auto& f : h.features) m_features.push_back({{f[0], f[0]}});
    const bool flatten = options.smoothing == Smoothing::flatten;
    const bool nearest = options.anchors == CurveAnchors::nearest;
    SegmentGrid grid(r); // for nearest alone

    for (size_t i = 0; i < h.edits.size(); ++i) {
        const Edit& e = h.edits[i];
        const size_t warned = m_build_warnings.total();
        // Feature points follow their vertices: what a consolidation ranks them to, and where an
        // embed finds them again.
        std::vector<uint64_t> rank;
        std::vector<Eigen::Vector3d> at;
        if (e.kind == EditKind::consolidate) {
            rank.assign(r.vertices().size(), kNone);
            uint64_t n = 0;
            for (uint64_t v = 0; v < rank.size(); ++v) {
                if (r.vertex_alive()[v]) rank[v] = n++;
            }
        }
        if (e.kind == EditKind::embed) {
            for (const auto& [in, v] : m_features) {
                at.push_back(v == kNone ? Eigen::Vector3d::Zero() : r.vertices()[v]);
            }
        }

        Step step;
        step.kind = e.kind;
        switch (e.kind) {
        case EditKind::consolidate:
        case EditKind::relabel: build_renumbering(r, e, step); break;
        case EditKind::embed: build_embed(r, e, step); break;
        case EditKind::replace_faces: build_replace(r, e, step); break;
        default: build_local(r, e, step, flatten, nearest ? &grid : nullptr); break;
        }
        if (e.kind == EditKind::consolidate || e.kind == EditKind::relabel ||
            e.kind == EditKind::embed || e.kind == EditKind::replace_faces) {
            grid.clear();
        }

        std::map<std::array<double, 3>, uint64_t> vertex_at;
        if (e.kind == EditKind::embed) {
            for (uint64_t v = 0; v < r.vertices().size(); ++v) {
                const Eigen::Vector3d& p = r.vertices()[v];
                if (r.vertex_alive()[v])
                    vertex_at.emplace(std::array<double, 3>{{p[0], p[1], p[2]}}, v);
            }
        }
        for (size_t k = 0; k < m_features.size(); ++k) {
            uint64_t& v = m_features[k][1];
            if (v == kNone) continue;
            switch (e.kind) {
            case EditKind::collapse_edge:
                if (v == e.v[0]) v = e.v[1];
                break;
            case EditKind::relabel: v = v < e.v.size() ? e.v[v] : kNone; break;
            case EditKind::consolidate: v = v < rank.size() ? rank[v] : kNone; break;
            case EditKind::embed: {
                const auto it = vertex_at.find({{at[k][0], at[k][1], at[k][2]}});
                v = it == vertex_at.end() ? kNone : it->second;
                break;
            }
            default: break;
            }
            if (v != kNone && (v >= r.vertex_alive().size() || !r.vertex_alive()[v])) v = kNone;
        }

        if (m_build_warnings.total() > warned) m_warned_edits.push_back(i);
        const bool identity = step.chains.empty() && step.forward.empty() &&
                              step.backward.empty() && step.old_to_new.empty() &&
                              step.to_after.empty();
        if (!identity) m_steps.push_back(std::move(step));
    }

    m_out_vertices = r.vertices();
    m_out_segments = r.faces();
    m_out_alive = r.face_alive();
    for (const auto& f : r.features()) m_out_features.push_back(f[0]);
}

void CurveMap::build_local(
    CurveReplay& r,
    const Edit& e,
    Step& step,
    const bool flatten,
    SegmentGrid* const grid)
{
    const bool nearest = grid != nullptr;
    // A move of low parts alone (history::VertexMove::lo; a rounding sweep): by less than a unit
    // in the last place of the doubles. Every point keeps its segment and coordinates.
    if (e.kind == EditKind::move_vertices &&
        std::all_of(e.moves.begin(), e.moves.end(), [&r](const history::VertexMove& m) {
            return m.vid < r.vertices().size() && r.vertices()[m.vid] == m.pos;
        })) {
        r.apply(e);
        return;
    }
    // The vertices whose segments may change, and what the operation renames.
    std::vector<uint64_t> touched;
    uint64_t removed = kNone, kept = kNone;
    if (e.kind == EditKind::split_edge) touched = {e.v[0], e.v[1], e.v[2]};
    if (e.kind == EditKind::collapse_edge) {
        removed = e.v[0];
        kept = e.v[1];
        touched = {removed, kept};
    }
    for (const auto& m : e.moves) touched.push_back(m.vid);
    std::sort(touched.begin(), touched.end());
    touched.erase(std::unique(touched.begin(), touched.end()), touched.end());
    const auto renamed = [&](const uint64_t v) { return v == removed ? kept : v; };

    // The segments at them, before and after, and the state of their vertices.
    std::map<uint64_t, Geometry> before, after;
    std::map<uint64_t, VertexState> vb, va;
    const auto gather = [&](std::map<uint64_t, Geometry>& segs) {
        for (const uint64_t t : touched) {
            if (t >= r.vertices().size() || !r.vertex_alive()[t]) continue;
            for (const uint64_t f : r.faces_of(t)) segs.emplace(f, geometry(r, f));
        }
    };
    gather(before);
    std::set<uint64_t> vertices(touched.begin(), touched.end());
    for (const auto& [f, g] : before) vertices.insert(g.corners.begin(), g.corners.end());
    for (const uint64_t v : vertices) vb[v] = state_of(r, v);
    r.apply(e);
    gather(after);
    for (const auto& [f, g] : after) vertices.insert(g.corners.begin(), g.corners.end());
    for (const uint64_t v : vertices) va[v] = state_of(r, v);
    const auto state = [](const std::map<uint64_t, VertexState>& m, const uint64_t v) {
        const auto it = m.find(v);
        return it == m.end() ? VertexState() : it->second;
    };

    // Only segments whose corners or positions change take part -- and, where a collapse moves a
    // junction, an end or a feature point onto the survivor, every segment at the survivor: the
    // chain the collapsed segment was on goes on through it.
    const auto ends_chains = [](const VertexState& s) { return s.feature || s.valence != 2; };
    const bool moves_anchor = e.kind == EditKind::collapse_edge && ends_chains(state(vb, removed));
    std::set<uint64_t> changed_before, changed_after;
    for (const auto& [f, g] : before) {
        const auto it = after.find(f);
        const bool at_kept = moves_anchor && (g.corners[0] == kept || g.corners[1] == kept);
        if (at_kept || it == after.end() || !(it->second == g)) changed_before.insert(f);
    }
    for (const auto& [f, g] : after) {
        const auto it = before.find(f);
        const bool at_kept = moves_anchor && (g.corners[0] == kept || g.corners[1] == kept);
        if (at_kept || it == before.end() || !(it->second == g)) changed_after.insert(f);
    }
    if (changed_before.empty() && changed_after.empty()) return;
    if (nearest) {
        for (const uint64_t f : changed_after) grid->add(r, f);
    }
    // Barycentric smoothing: every point keeps its segment and coordinates.
    if (e.kind == EditKind::move_vertices && !flatten) return;
    ++m_steps_by_kind[size_t(e.kind)];
    // A collapse along no segment welds two places on the curves into one: the chains may still
    // pair up, but two points now map onto one.
    bool welded = false;
    if (e.kind == EditKind::collapse_edge) {
        bool on_curves = false, spanned = false;
        for (const auto& [f, g] : before) {
            const bool at_removed = g.corners[0] == removed || g.corners[1] == removed;
            const bool at_kept = g.corners[0] == kept || g.corners[1] == kept;
            on_curves = on_curves || at_removed;
            spanned = spanned || (at_removed && at_kept);
        }
        welded = on_curves && !spanned;
    }

    std::map<uint64_t, size_t> changed_at_before, changed_at_after;
    for (const uint64_t f : changed_before) {
        for (const uint64_t v : before.at(f).corners) ++changed_at_before[v];
    }
    for (const uint64_t f : changed_after) {
        for (const uint64_t v : after.at(f).corners) ++changed_at_after[v];
    }
    // A chain ends where the curve does not simply pass through a vertex that moves or goes:
    // at a junction, an end or a feature point, at a vertex with a segment the operation leaves
    // as it is, and at one that stays where it was -- except, before a collapse that moves a
    // junction, an end or a feature point onto it, the survivor, which that one becomes.
    const auto anchor = [&](const uint64_t v, const bool before_side) {
        const VertexState s = state(before_side ? vb : va, v);
        if (ends_chains(s)) return true;
        if (before_side && moves_anchor && v == kept) return false;
        const auto& changed = before_side ? changed_at_before : changed_at_after;
        const auto it = changed.find(v);
        if (it == changed.end() || it->second < s.valence) return true;
        const VertexState o = state(before_side ? va : vb, v);
        return o.alive && o.p == s.p;
    };

    // The chains of one side, each with its ends; kNone ends for a loop through no anchor.
    struct Walked
    {
        Chain chain;
        Segment ends;
    };
    const auto chains_of = [&](const std::set<uint64_t>& segs,
                               const std::map<uint64_t, Geometry>& geom,
                               const bool before_side) {
        std::map<uint64_t, std::vector<uint64_t>> at;
        for (const uint64_t f : segs) {
            for (const uint64_t v : geom.at(f).corners) at[v].push_back(f);
        }
        std::set<uint64_t> done;
        std::vector<Walked> out;
        const auto walk = [&](const uint64_t from, uint64_t f, const bool looped) {
            Walked w;
            uint64_t cur = from;
            while (true) {
                done.insert(f);
                const Geometry& g = geom.at(f);
                const bool fwd = g.corners[0] == cur;
                const double len = length_dd(g);
                w.chain.segments.push_back(f);
                w.chain.forward.push_back(fwd);
                w.chain.start.push_back(w.chain.total);
                w.chain.length.push_back(len);
                w.chain.total += len;
                cur = fwd ? g.corners[1] : g.corners[0];
                if (cur == from || anchor(cur, before_side)) break;
                uint64_t next = kNone;
                for (const uint64_t x : at[cur]) {
                    if (!done.count(x)) {
                        next = x;
                        break;
                    }
                }
                if (next == kNone) break;
                f = next;
            }
            measure(w.chain);
            w.ends = looped ? Segment{{kNone, kNone}} : Segment{{from, cur}};
            out.push_back(std::move(w));
        };
        for (const auto& [v, fs] : at) {
            if (!anchor(v, before_side)) continue;
            for (const uint64_t f : fs) {
                if (!done.count(f)) walk(v, f, false);
            }
        }
        for (const uint64_t f : segs) {
            if (!done.count(f)) walk(geom.at(f).corners[0], f, true);
        }
        return out;
    };
    std::vector<Walked> cb = chains_of(changed_before, before, true);
    std::vector<Walked> ca = chains_of(changed_after, after, false);

    // Each chain from its smaller end, the ends before named as after the operation.
    const auto reverse = [](Chain& c) {
        std::reverse(c.segments.begin(), c.segments.end());
        std::reverse(c.forward.begin(), c.forward.end());
        std::reverse(c.length.begin(), c.length.end());
        for (auto&& f : c.forward) f = !f;
        dd s(0.);
        for (size_t k = 0; k < c.length.size(); ++k) {
            c.start[k] = s;
            s += dd(c.length[k]);
        }
    };
    for (Walked& w : cb) {
        for (uint64_t& x : w.ends) x = x == kNone ? kNone : renamed(x);
    }
    for (std::vector<Walked>* side : {&cb, &ca}) {
        for (Walked& w : *side) {
            if (w.ends[0] > w.ends[1]) {
                reverse(w.chain);
                std::swap(w.ends[0], w.ends[1]);
            }
        }
    }

    // Pairs: by their ends, where those are two vertices only one chain on each side joins;
    // otherwise by a segment both hold, which also says which way round.
    std::vector<int> pair_of(cb.size(), -1);
    std::vector<uint8_t> taken(ca.size(), 0);
    std::map<Segment, std::vector<size_t>> ends_b, ends_a;
    for (size_t k = 0; k < cb.size(); ++k) {
        if (cb[k].ends[0] != kNone && cb[k].ends[0] != cb[k].ends[1])
            ends_b[cb[k].ends].push_back(k);
    }
    for (size_t k = 0; k < ca.size(); ++k) {
        if (ca[k].ends[0] != kNone && ca[k].ends[0] != ca[k].ends[1])
            ends_a[ca[k].ends].push_back(k);
    }
    for (const auto& [ends, bs] : ends_b) {
        const auto it = ends_a.find(ends);
        if (it == ends_a.end() || bs.size() != 1 || it->second.size() != 1) continue;
        pair_of[bs[0]] = int(it->second[0]);
        taken[it->second[0]] = 1;
    }
    for (size_t k = 0; k < cb.size(); ++k) {
        if (pair_of[k] >= 0) continue;
        for (size_t j = 0; j < ca.size() && pair_of[k] < 0; ++j) {
            if (taken[j] || cb[k].ends != ca[j].ends) continue;
            const Chain& b = cb[k].chain;
            for (size_t x = 0; x < b.segments.size() && pair_of[k] < 0; ++x) {
                const auto& a = ca[j].chain.segments;
                const auto it = std::find(a.begin(), a.end(), b.segments[x]);
                if (it == a.end()) continue;
                if (ca[j].chain.forward[size_t(it - a.begin())] != b.forward[x]) {
                    reverse(ca[j].chain);
                }
                pair_of[k] = int(j);
                taken[j] = 1;
            }
        }
    }

    for (size_t k = 0; k < cb.size(); ++k) {
        if (pair_of[k] < 0) continue;
        const uint32_t c = uint32_t(step.chains.size());
        step.chains.push_back({std::move(cb[k].chain), std::move(ca[size_t(pair_of[k])].chain)});
        const auto& [b, a] = step.chains.back();
        for (size_t x = 0; x < b.segments.size(); ++x)
            step.before_at.push_back({b.segments[x], {c, uint32_t(x)}});
        for (size_t x = 0; x < a.segments.size(); ++x)
            step.after_at.push_back({a.segments[x], {c, uint32_t(x)}});
    }

    // The rest changed the topology: each segment onto the one with its corners, if any.
    bool unpaired = false;
    const auto same = [](const Segment& x, const Segment& y) {
        return (x[0] == y[0] && x[1] == y[1]) || (x[0] == y[1] && x[1] == y[0]);
    };
    for (size_t k = 0; k < cb.size(); ++k) {
        if (pair_of[k] >= 0) continue;
        unpaired = true;
        Chain& b = cb[k].chain;
        std::vector<Image> images;
        // The collapsed segment, whose corners are now one: the survivor.
        size_t collapsed = b.segments.size();
        for (size_t x = 0; x < b.segments.size(); ++x) {
            const uint64_t f = b.segments[x];
            const Segment c = {
                {renamed(before.at(f).corners[0]), renamed(before.at(f).corners[1])}};
            Image im{kNone, false};
            const auto it = after.find(f);
            if (it != after.end() && same(it->second.corners, c)) {
                im = {f, it->second.corners[0] != c[0]};
            } else {
                for (const auto& [g, geom] : after) {
                    if (!same(geom.corners, c)) continue;
                    im = {g, geom.corners[0] != c[0]};
                    ++m_build_warnings.merged_segments;
                    break;
                }
            }
            if (c[0] == c[1]) collapsed = x;
            images.push_back(im);
        }
        // The collapsed segment has no image by its corners: they are one now, the survivor. On a
        // chain with a partner it maps by arc length as the rest does. A chain without one that
        // holds it is one the collapse contracted -- two anchors collapsed into one, the segment
        // between them shrunk to the survivor; or a loop of three closed, the rest of the chain
        // merged into the loop's third segment -- and it maps by arc length onto what it became:
        // its other segments' images, end to end, or a chain of no length on a segment at the
        // survivor, where every point goes. A survivor left with no segment has nowhere to put
        // them.
        Chain a;
        bool contracted = collapsed < b.segments.size();
        for (size_t x = 0; x < b.segments.size() && contracted; ++x) {
            if (x == collapsed) continue;
            contracted = images[x].segment != kNone;
            if (!contracted) break;
            const Geometry& g = after.at(images[x].segment);
            a.segments.push_back(images[x].segment);
            a.forward.push_back(bool(b.forward[x]) != images[x].flipped);
            a.length.push_back(length_dd(g));
        }
        if (contracted && !a.segments.empty()) measure(a);
        if (contracted && a.segments.empty()) {
            for (const auto& [g, geom] : after) {
                if (geom.corners[0] != kept && geom.corners[1] != kept) continue;
                a.segments = {g};
                a.forward = {geom.corners[0] == kept};
                a.start = {0};
                a.length = {0};
                break;
            }
        }
        if (!contracted || a.segments.empty()) {
            for (size_t x = 0; x < b.segments.size(); ++x)
                step.forward.push_back({b.segments[x], images[x]});
            continue;
        }
        // Mapped forward only: what it became maps back as it did, onto its own preimage.
        const uint32_t c = uint32_t(step.chains.size());
        for (size_t x = 0; x < b.segments.size(); ++x)
            step.before_at.push_back({b.segments[x], {c, uint32_t(x)}});
        step.chains.push_back({std::move(b), std::move(a)});
    }
    for (size_t j = 0; j < ca.size(); ++j) {
        if (taken[j]) continue;
        unpaired = true;
        for (const uint64_t g : ca[j].chain.segments) {
            const Segment& c = after.at(g).corners;
            Image im{kNone, false};
            const auto it = before.find(g);
            const auto renamed_of = [&](const Geometry& x) {
                return Segment{{renamed(x.corners[0]), renamed(x.corners[1])}};
            };
            if (it != before.end() && same(renamed_of(it->second), c)) {
                im = {g, renamed_of(it->second)[0] != c[0]};
            } else {
                for (const auto& [f, geom] : before) {
                    if (!same(renamed_of(geom), c)) continue;
                    im = {f, renamed_of(geom)[0] != c[0]};
                    break;
                }
            }
            step.backward.push_back({g, im});
        }
    }
    if (unpaired || welded) ++m_build_warnings.topology;

    // CurveAnchors::nearest: by nearest point where an anchor moves along the curves, a weld
    // puts two places on them into one, or a chain folds back (Step::near_before).
    const auto folds_any = [&](const std::map<uint64_t, Geometry>& gb,
                               const std::map<uint64_t, Geometry>& ga) {
        for (size_t q = 0; q < 2 * step.chains.size(); ++q) {
            const Chain& c = q % 2 ? step.chains[q / 2].second : step.chains[q / 2].first;
            const auto& geom = q % 2 ? ga : gb;
            for (size_t k = 1; k < c.segments.size(); ++k) {
                const auto dir = [&](const size_t x) {
                    const auto it = geom.find(c.segments[x]);
                    if (it == geom.end()) return Eigen::Vector3d(Eigen::Vector3d::Zero());
                    const Eigen::Vector3d d = it->second.p[1] - it->second.p[0];
                    return c.forward[x] ? d : Eigen::Vector3d(-d);
                };
                const Eigen::Vector3d u = dir(k - 1), v = dir(k);
                const double n = u.norm() * v.norm();
                if (n > 0 && u.dot(v) < -0.5 * n) return true;
            }
        }
        return false;
    };
    // A junction, an end or a feature point that moves (not only one a collapse removes).
    bool anchor_moves = moves_anchor;
    for (const auto& [v, sb] : vb) {
        if (anchor_moves) break;
        const VertexState sa = state(va, v);
        anchor_moves = ends_chains(sb) && sb.alive && sa.alive && !(sa.p == sb.p);
    }
    if (nearest && (anchor_moves || welded || folds_any(before, after))) {
        // What the changed segments became: the changed ones after, and those left as they were
        // that one of them merged into -- a weld of two curves that meet at the next vertex makes
        // two segments between the same two vertices, and the one with the smaller id stays.
        std::set<uint64_t> became = changed_after;
        for (const uint64_t f : changed_before) {
            if (after.count(f)) continue;
            const Segment c = {
                {renamed(before.at(f).corners[0]), renamed(before.at(f).corners[1])}};
            for (const auto& [g, geom] : after) {
                if (same(geom.corners, c)) became.insert(g);
            }
        }
        for (const uint64_t f : changed_before) step.near_before.push_back({f, before.at(f).p});
        for (const uint64_t g : became) step.near_after.push_back({g, after.at(g).p});
        // The last segment of a curve collapsed, and nothing is left of it: to the rest of the
        // curves, the segments that may hold the nearest point to one of it.
        if (after.empty() && !step.near_before.empty()) {
            const Eigen::Vector3d c =
                (step.near_before.front().second[0] + step.near_before.front().second[1]) / 2;
            double radius = 0;
            for (const auto& [f, ends] : step.near_before) {
                for (const Eigen::Vector3d& x : ends) radius = std::max(radius, (x - c).norm());
            }
            const size_t n = r.faces().size();
            std::vector<double> d(n, std::numeric_limits<double>::infinity());
            for (uint64_t g = 0; g < n; ++g) {
                if (!r.face_alive()[g]) continue;
                const auto [a, b] = geometry(r, g).p;
                const double l2 = (b - a).squaredNorm();
                const double t = l2 > 0 ? std::clamp((c - a).dot(b - a) / l2, 0., 1.) : 0.;
                d[g] = (a + t * (b - a) - c).norm();
            }
            const double reach = *std::min_element(d.begin(), d.end()) + 2 * radius;
            for (uint64_t g = 0; g < n; ++g) {
                if (r.face_alive()[g] && d[g] <= reach) {
                    step.near_after.push_back({g, geometry(r, g).p});
                }
            }
        }
        // A stretch the operation pulled the curve out of, back along itself: the other curves
        // that may be there (Step::near_onto).
        std::set<uint64_t> onto;
        for (const auto& [f, ends] : step.near_before) {
            if (step.near_after.empty() || after.empty()) break;
            const double least = std::max(1e-3 * (ends[1] - ends[0]).norm(), grid->least());
            double pulled = 0;
            for (const Eigen::Vector3d& x : ends) {
                const Eigen::Vector3d y = place_on(step.near_after, nearest_on(step.near_after, x));
                const double d = (y - x).norm();
                if (d > least && pulled_along(ends, x, y)) pulled = std::max(pulled, d);
            }
            if (!(pulled > 0)) continue;
            // Those closer than that to some point of the segment.
            const Eigen::Vector3d mid = (ends[0] + ends[1]) / 2;
            const double half = (ends[1] - ends[0]).norm() / 2;
            for (const uint64_t g : grid->near(r, mid, half + pulled)) {
                if (!became.count(g) && between(ends, geometry(r, g).p) < pulled) onto.insert(g);
            }
        }
        for (const uint64_t g : onto) step.near_onto.push_back({g, geometry(r, g).p});
        if (step.near_before.empty() || step.near_after.empty()) {
            step.near_before.clear();
            step.near_after.clear();
            step.near_onto.clear();
        } else {
            ++m_nearest_steps;
        }
    }

    const auto by_segment = [](const auto& x, const auto& y) { return x.first < y.first; };
    std::sort(step.before_at.begin(), step.before_at.end(), by_segment);
    std::sort(step.after_at.begin(), step.after_at.end(), by_segment);
    std::sort(step.forward.begin(), step.forward.end(), by_segment);
    std::sort(step.backward.begin(), step.backward.end(), by_segment);
}

void CurveMap::build_renumbering(CurveReplay& r, const Edit& e, Step& step)
{
    const std::vector<Segment> old = r.faces();
    const std::vector<uint8_t> alive = r.face_alive();
    r.apply(e);
    ++m_steps_by_kind[size_t(e.kind)];
    const bool relabel = e.kind == EditKind::relabel;
    step.old_to_new.assign(old.size(), {kNone, false});
    step.new_to_old.assign(r.faces().size(), {kNone, false});
    uint64_t rank = 0;
    for (uint64_t f = 0; f < old.size(); ++f) {
        if (!alive[f]) continue;
        Segment c = old[f];
        if (relabel) {
            for (uint64_t& v : c) v = v < e.v.size() ? e.v[v] : kNone;
            if (c[0] == kNone || c[1] == kNone || c[0] == c[1]) continue; // a weld took it
        }
        uint64_t g = rank++;
        if (relabel && !e.faces.empty()) g = f < e.faces.size() ? e.faces[f] : kNone;
        if (g >= r.faces().size()) continue;
        // A consolidation keeps every corner order; a relabel may give a duplicate's.
        const bool flipped = relabel && r.faces()[g][0] != c[0];
        step.old_to_new[f] = {g, flipped};
        if (step.new_to_old[g].segment == kNone) {
            step.new_to_old[g] = {f, flipped};
        } else {
            ++m_build_warnings.merged_segments;
        }
    }
}

void CurveMap::build_embed(CurveReplay& r, const Edit& e, Step& step)
{
    const auto positions = [&r](
                               std::vector<std::array<Eigen::Vector3d, 2>>& out,
                               std::vector<std::array<Eigen::Vector3d, 2>>& out_lo) {
        out.assign(r.faces().size(), {});
        out_lo.assign(r.faces().size(), {{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}});
        bool low = false;
        for (uint64_t f = 0; f < r.faces().size(); ++f) {
            if (!r.face_alive()[f]) continue;
            const Geometry g = geometry(r, f);
            out[f] = g.p;
            out_lo[f] = g.lo;
            low = low || !g.lo[0].isZero(0) || !g.lo[1].isZero(0);
        }
        if (!low) out_lo.clear();
    };
    positions(step.before, step.before_lo);
    const std::vector<uint8_t> alive = r.face_alive();
    r.apply(e);
    ++m_steps_by_kind[size_t(e.kind)];
    positions(step.after, step.after_lo);
    const size_t nf = e.v.size() / 2;
    step.to_before.assign(nf, {});
    step.to_after.assign(step.before.size(), {});
    size_t i = 0;
    for (uint64_t g = 0; g < nf; ++g) {
        const uint64_t n = e.faces[i++];
        for (uint64_t k = 0; k < n; ++k, ++i) {
            const uint64_t f = e.faces[i];
            if (f >= alive.size() || !alive[f]) continue;
            step.to_before[g].push_back(f);
            step.to_after[f].push_back(g);
        }
        if (step.to_before[g].size() > 1) ++m_build_warnings.overlapping;
    }

    // Each segment before and the segments after on it, end to end from its first corner: a
    // chain pair, mapped by arc length like a local map. On collinear pieces that is where a
    // point is in space; it also tells apart pieces of no length, which a position cannot.
    for (uint64_t f = 0; f < step.to_after.size(); ++f) {
        const auto& gs = step.to_after[f];
        if (gs.empty()) continue;
        std::map<uint64_t, std::vector<uint64_t>> at;
        for (const uint64_t g : gs) {
            for (const uint64_t v : r.faces()[g]) at[v].push_back(g);
        }
        uint64_t from = kNone;
        double nearest = std::numeric_limits<double>::infinity();
        size_t n_ends = 0;
        for (const auto& [v, segs] : at) {
            if (segs.size() > 2) n_ends = 3; // not a path
            if (segs.size() != 1) continue;
            ++n_ends;
            const double d = (r.vertices()[v] - step.before[f][0]).squaredNorm();
            if (d < nearest) {
                nearest = d;
                from = v;
            }
        }
        if (n_ends != 2) continue; // projected instead
        Chain a, b;
        std::set<uint64_t> done;
        uint64_t cur = from, g = at[from].front();
        while (true) {
            done.insert(g);
            const Segment& c = r.faces()[g];
            const bool fwd = c[0] == cur;
            a.segments.push_back(g);
            a.forward.push_back(fwd);
            const Vector3dd d =
                end_dd(step.after, step.after_lo, g, 1) - end_dd(step.after, step.after_lo, g, 0);
            a.length.push_back(sqrt(d.dot(d)).to_double());
            cur = fwd ? c[1] : c[0];
            uint64_t next = kNone;
            for (const uint64_t x : at[cur]) {
                if (!done.count(x)) next = x;
            }
            if (next == kNone) break;
            g = next;
        }
        if (done.size() != gs.size()) continue;
        b.segments = {f};
        b.forward = {1};
        b.length = {(step.before[f][1] - step.before[f][0]).norm()};
        measure(a);
        measure(b);
        const uint32_t k = uint32_t(step.chains.size());
        step.before_at.push_back({f, {k, 0}});
        for (size_t x = 0; x < a.segments.size(); ++x) {
            step.after_at.push_back({a.segments[x], {k, uint32_t(x)}});
        }
        step.chains.push_back({std::move(b), std::move(a)});
    }
    // A segment after on more than one before maps back onto the first.
    const auto by_segment = [](const auto& x, const auto& y) { return x.first < y.first; };
    std::stable_sort(step.after_at.begin(), step.after_at.end(), by_segment);
    step.after_at.erase(
        std::unique(
            step.after_at.begin(),
            step.after_at.end(),
            [](const auto& x, const auto& y) { return x.first == y.first; }),
        step.after_at.end());
}

void CurveMap::measure(Chain& c)
{
    const size_t n = c.length.size();
    double total = 0;
    for (const double l : c.length) total += l;
    const double floor = total > 0 ? 1e-9 * total / double(n) : 0;
    c.start.assign(n, dd(0.));
    c.total = dd(0.);
    for (size_t k = 0; k < n; ++k) {
        c.length[k] = total > 0 ? (c.length[k] > 0 ? c.length[k] : floor) : 1;
        c.start[k] = c.total;
        c.total += dd(c.length[k]);
    }
}

void CurveMap::build_replace(CurveReplay& r, const Edit& e, Step& step)
{
    const size_t n_added = e.v.size() / 2, n_removed = e.faces.size() - n_added;
    for (size_t k = 0; k < n_removed; ++k) step.forward.push_back({e.faces[k], {kNone, false}});
    for (size_t k = 0; k < n_added; ++k) {
        step.backward.push_back({e.faces[n_removed + k], {kNone, false}});
    }
    const auto by_segment = [](const auto& x, const auto& y) { return x.first < y.first; };
    std::sort(step.forward.begin(), step.forward.end(), by_segment);
    std::sort(step.backward.begin(), step.backward.end(), by_segment);
    r.apply(e);
    ++m_steps_by_kind[size_t(e.kind)];
    m_build_warnings.replaced += n_removed + n_added;
}

namespace {
/// Maps p by nearest point if the step does (Step::near_before); false if it does not take p.
/// `onto`: the segments of other curves, for the points `to` would take along their own, away from
/// one of those (Step::near_onto).
bool by_nearest(
    const std::vector<Placed>& from,
    const std::vector<Placed>& to,
    const std::vector<Placed>& onto,
    CurvePoint& p)
{
    if (from.empty() || to.empty()) return false;
    const auto it =
        std::lower_bound(from.begin(), from.end(), p.segment, [](const auto& e, uint64_t k) {
            return e.first < k;
        });
    if (it == from.end() || it->first != p.segment) return false;
    const auto& c = it->second;
    const double t = p.bary[1] + p.lo[1];
    const Eigen::Vector3d x = c[0] + (c[1] - c[0]) * t;
    p = nearest_on(to, x);
    if (onto.empty()) return true;
    const Eigen::Vector3d y = place_on(to, p);
    if (!pulled_along(c, x, y)) return true;
    const CurvePoint q = nearest_on(onto, x);
    if ((place_on(onto, q) - x).norm() < (y - x).norm()) p = q;
    return true;
}
} // namespace

CurvePoint CurveMap::along(
    const Chain& from,
    const size_t i,
    const Eigen::Vector2d& bary,
    const Eigen::Vector2d& lo,
    const Chain& to)
{
    // In double-double: a segment 1e-18 long has a stretch of the chain no double can resolve.
    const dd u = from.forward[i] ? dd::sum(bary[1], lo[1]) : dd::sum(bary[0], lo[0]);
    const dd s = from.total.hi > 0 ? (from.start[i] + dd(from.length[i]) * u) / from.total : dd(0.);
    const dd x = s * to.total;
    // The last segment starting at or before x -- of positive length, if there is one there.
    size_t j = size_t(std::upper_bound(to.start.begin(), to.start.end(), x) - to.start.begin());
    j = j == 0 ? 0 : j - 1;
    while (j > 0 && !(to.length[j] > 0)) --j;
    dd v = to.length[j] > 0 ? (x - to.start[j]) / dd(to.length[j]) : dd(0.);
    v = wmtk::min(dd(1.), wmtk::max(dd(0.), v));
    const dd one_minus_v = dd(1.) - v;
    const dd b0 = to.forward[j] ? one_minus_v : v;
    const dd b1 = to.forward[j] ? v : one_minus_v;
    return {to.segments[j], Eigen::Vector2d(b0.hi, b1.hi), Eigen::Vector2d(b0.lo, b1.lo)};
}

bool CurveMap::forward(const Step& s, CurvePoint& p)
{
    switch (s.kind) {
    case EditKind::consolidate:
    case EditKind::relabel: {
        if (p.segment >= s.old_to_new.size()) return false;
        const Image& im = s.old_to_new[p.segment];
        if (im.segment == kNone) return false;
        p.segment = im.segment;
        if (im.flipped) {
            std::swap(p.bary[0], p.bary[1]);
            std::swap(p.lo[0], p.lo[1]);
        }
        return true;
    }
    case EditKind::embed: {
        if (const Place* at = find_in(s.before_at, p.segment)) {
            const auto& [b, a] = s.chains[at->first];
            p = along(b, at->second, p.bary, p.lo, a);
            return true;
        }
        if (p.segment >= s.to_after.size() || s.to_after[p.segment].empty()) return false;
        // The inverse of the map back, which projects onto the segment before: the point of a
        // segment after that projects onto x, in double-double. The one it is inside of, or
        // least far out of, takes it.
        const uint64_t f = p.segment;
        const Vector3dd b0 = end_dd(s.before, s.before_lo, f, 0);
        const Vector3dd b1 = end_dd(s.before, s.before_lo, f, 1);
        const Vector3dd db = b1 - b0;
        const Vector3dd x = b0 + Vector3dd(db * dd::sum(p.bary[1], p.lo[1]));
        dd best(std::numeric_limits<double>::infinity());
        bool placed = false;
        for (const uint64_t g : s.to_after[f]) {
            const Vector3dd a0 = end_dd(s.after, s.after_lo, g, 0);
            const Vector3dd a1 = end_dd(s.after, s.after_lo, g, 1);
            const dd den = (a1 - a0).dot(db);
            if (!(den.hi != 0)) continue;
            const dd t = (x - a0).dot(db) / den;
            const dd out = wmtk::max(-t, t - dd(1.));
            if (isfinite(out) && out < best) {
                best = out;
                placed = true;
                const dd tc = wmtk::min(dd(1.), wmtk::max(dd(0.), t));
                const dd c0 = dd(1.) - tc;
                p = {g, Eigen::Vector2d(c0.hi, tc.hi), Eigen::Vector2d(c0.lo, tc.lo)};
            }
        }
        if (!placed) {
            // No segment after projects onto this one (it has no length, or every candidate is
            // square to it): the nearest takes the point, as it did in doubles. Otherwise the
            // point would keep its segment of before the embed, read as one after it.
            dd nearest(std::numeric_limits<double>::infinity());
            for (const uint64_t g : s.to_after[f]) {
                const Vector3dd a0 = end_dd(s.after, s.after_lo, g, 0);
                const Vector3dd a1 = end_dd(s.after, s.after_lo, g, 1);
                const Vector3dd da = a1 - a0;
                const dd l2 = da.dot(da);
                dd t = l2.hi > 0 ? (x - a0).dot(da) / l2 : dd(0.5);
                t = wmtk::min(dd(1.), wmtk::max(dd(0.), t));
                const Vector3dd y = a0 + Vector3dd(da * t);
                const dd d = (y - x).dot(y - x);
                if (!(d < nearest)) continue;
                nearest = d;
                const dd c0 = dd(1.) - t;
                p = {g, Eigen::Vector2d(c0.hi, t.hi), Eigen::Vector2d(c0.lo, t.lo)};
            }
        }
        return true;
    }
    default: {
        if (by_nearest(s.near_before, s.near_after, s.near_onto, p)) return true;
        if (const Place* at = find_in(s.before_at, p.segment)) {
            const auto& [b, a] = s.chains[at->first];
            p = along(b, at->second, p.bary, p.lo, a);
            return true;
        }
        if (const Image* im = find_in(s.forward, p.segment)) {
            if (im->segment == kNone) return false;
            p.segment = im->segment;
            if (im->flipped) {
                std::swap(p.bary[0], p.bary[1]);
                std::swap(p.lo[0], p.lo[1]);
            }
        }
        return true;
    }
    }
}

bool CurveMap::backward(const Step& s, CurvePoint& p)
{
    switch (s.kind) {
    case EditKind::consolidate:
    case EditKind::relabel: {
        if (p.segment >= s.new_to_old.size()) return false;
        const Image& im = s.new_to_old[p.segment];
        if (im.segment == kNone) return false;
        p.segment = im.segment;
        if (im.flipped) {
            std::swap(p.bary[0], p.bary[1]);
            std::swap(p.lo[0], p.lo[1]);
        }
        return true;
    }
    case EditKind::embed: {
        if (const Place* at = find_in(s.after_at, p.segment)) {
            const auto& [b, a] = s.chains[at->first];
            p = along(a, at->second, p.bary, p.lo, b);
            return true;
        }
        if (p.segment >= s.to_before.size() || s.to_before[p.segment].empty()) return false;
        const uint64_t g = p.segment;
        const Vector3dd a0 = end_dd(s.after, s.after_lo, g, 0);
        const Vector3dd a1 = end_dd(s.after, s.after_lo, g, 1);
        const Vector3dd y = a0 + Vector3dd((a1 - a0) * dd::sum(p.bary[1], p.lo[1]));
        const uint64_t f = s.to_before[g].front();
        const Vector3dd b0 = end_dd(s.before, s.before_lo, f, 0);
        const Vector3dd b1 = end_dd(s.before, s.before_lo, f, 1);
        const Vector3dd db = b1 - b0;
        const dd l2 = db.dot(db);
        dd t = l2.hi > 0 ? (y - b0).dot(db) / l2 : dd(0.);
        t = wmtk::min(dd(1.), wmtk::max(dd(0.), t));
        const dd c0 = dd(1.) - t;
        p = {f, Eigen::Vector2d(c0.hi, t.hi), Eigen::Vector2d(c0.lo, t.lo)};
        return true;
    }
    default: {
        if (by_nearest(s.near_after, s.near_before, {}, p)) return true;
        if (const Place* at = find_in(s.after_at, p.segment)) {
            const auto& [b, a] = s.chains[at->first];
            p = along(a, at->second, p.bary, p.lo, b);
            return true;
        }
        if (const Image* im = find_in(s.backward, p.segment)) {
            if (im->segment == kNone) return false;
            p.segment = im->segment;
            if (im->flipped) {
                std::swap(p.bary[0], p.bary[1]);
                std::swap(p.lo[0], p.lo[1]);
            }
        }
        return true;
    }
    }
}

void CurveMap::map(
    std::vector<CurvePoint>& points,
    const bool to_output,
    CurveMapWarnings& warnings) const
{
    const auto& alive = to_output ? m_in_alive : m_out_alive;
    // The points on each segment.
    std::unordered_map<uint64_t, std::vector<uint32_t>> on;
    const auto index = [&]() {
        on.clear();
        for (uint32_t i = 0; i < points.size(); ++i) {
            if (points[i].segment != kNone) on[points[i].segment].push_back(i);
        }
    };
    for (CurvePoint& p : points) {
        if (p.segment >= alive.size() || !alive[p.segment]) {
            p.segment = kNone;
            ++warnings.unlocated;
        }
    }
    index();
    const size_t n = m_steps.size();
    for (size_t k = 0; k < n; ++k) {
        const Step& s = m_steps[to_output ? k : n - 1 - k];
        const auto move = [&](CurvePoint& p) {
            if (to_output ? forward(s, p) : backward(s, p)) return;
            p.segment = kNone;
            ++warnings.unlocated;
        };
        if (s.kind == EditKind::consolidate || s.kind == EditKind::relabel ||
            s.kind == EditKind::embed) {
            for (CurvePoint& p : points) {
                if (p.segment != kNone) move(p);
            }
            index();
            continue;
        }
        // The segments this step maps; the points on them, taken out, mapped, put back.
        std::vector<uint32_t> moved;
        const auto take = [&](const uint64_t f) {
            const auto it = on.find(f);
            if (it == on.end()) return;
            moved.insert(moved.end(), it->second.begin(), it->second.end());
            on.erase(it);
        };
        for (const auto& [f, at] : to_output ? s.before_at : s.after_at) take(f);
        for (const auto& [f, im] : to_output ? s.forward : s.backward) take(f);
        for (const uint32_t i : moved) {
            move(points[i]);
            if (points[i].segment != kNone) on[points[i].segment].push_back(i);
        }
    }
}

std::vector<CurvePoint> CurveMap::to_output(
    std::vector<CurvePoint> points,
    CurveMapWarnings* warnings) const
{
    CurveMapWarnings w;
    map(points, true, w);
    if (warnings) *warnings = w;
    return points;
}

std::vector<CurvePoint> CurveMap::to_input(
    std::vector<CurvePoint> points,
    CurveMapWarnings* warnings) const
{
    CurveMapWarnings w;
    map(points, false, w);
    if (warnings) *warnings = w;
    return points;
}

} // namespace wmtk::components::tracking
