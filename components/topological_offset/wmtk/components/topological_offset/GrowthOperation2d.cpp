// The cut rules and the offset growth operation on triangle meshes. The 3D twin is
// GrowthOperation3d.cpp.
#include "Growth2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>

namespace wmtk::components::topological_offset {

// The split hook places the new vertex as the engine's split does (place_split_vertex_at()). A
// vertex made takes an id larger than every other: all that is kept by id relies on it.
size_t Growth2d::split_edge(const E2& e, const Rational& t)
{
    const Tuple tuple = m_mesh.get_tuple_from_edge(simplex::Edge(e[0], e[1]));
    const size_t m = m_mesh.vert_capacity();
    m_mesh.reserve_free_slots(m_mesh.cell_slot_bound(tuple), 1);
    m_mesh.m_edge_split_mode = EdgeSplitMode::TSplit;
    auto& split = m_mesh.m_t_split.local();
    split.from = e[0];
    split.fraction = t;
    split.new_vertex = size_t(-1);
    std::vector<Tuple> made;
    if (!m_mesh.split_edge(tuple, made) || m_mesh.vert_capacity() != m + 1 || split.new_vertex != m)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed",
            e[0],
            e[1]);
    m_mesh.m_edge_split_mode = EdgeSplitMode::Midpoint;
    return m;
}

const OptionalCut& Growth2d::rise_or_dip(const E2& e, const bool rise)
{
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    EdgeCuts& k = m_edge_cut_memo[e];
    const std::array<size_t, 2> at{{a.id, b.id}};
    if (k.at != at) k = {at, {}};
    std::optional<OptionalCut>& x = k.cut[rise ? 0 : 1];
    if (!x)
        x = rise ? grow_exact::rise_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp)
                 : grow_exact::dip_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp);
    return *x;
}

const OptionalCut& Growth2d::root_cut_at_contact(const E2& e)
{
    static const OptionalCut none;
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    if (a.contact == b.contact || (a.contact ? b : a).side != grow_exact::Side::Beyond) return none;
    EdgeCuts& k = m_edge_cut_memo[e];
    const std::array<size_t, 2> at{{a.id, b.id}};
    if (k.at != at) k = {at, {}};
    std::optional<OptionalCut>& x = k.cut[2];
    if (!x) {
        const VertexF &from = a.contact ? a : b, &to = a.contact ? b : a;
        x = grow_exact::root_from_contact(m_I0, from.p, to.p, to.f2, m_cp);
        if (*x && b.contact) (*x)->t = Rational(1) - (*x)->t;
    }
    return *x;
}

CutRule Growth2d::edge_rule(const E2& e, const bool dip)
{
    const grow_exact::Side a = f_at(e[0]).side, b = f_at(e[1]).side;
    if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet)
        return CutRule::Root;
    if (root_cut_at_contact(e)) return CutRule::Root;
    return rise_or_dip(e, true)           ? CutRule::Rise
           : dip && rise_or_dip(e, false) ? CutRule::Dip
                                          : CutRule::None;
}

std::pair<double, double> Growth2d::farthest_point(const E2& e)
{
    const auto [it, unread] = m_farthest_memo.try_emplace(e);
    if (unread) {
        const Vector2d a = position(e[0]), u = position(e[1]) - a;
        it->second = grow_exact::farthest_on_edge(
            [&](const double t) { return dist_at(a + t * u) - m_delta; },
            m_I0.lipschitz() * u.norm(),
            farthest_point_accuracy * m_tau);
    }
    return it->second;
}

// The root nearest to the inside end: from a farther one, of an edge that crosses two parts of I,
// the next claim would jump the gap between them. The rise at the farthest point, if the rule
// allows that point, else at the rule's own.
Rational Growth2d::cut_at(const E2& e)
{
    const CutRule rule = edge_rule(e);
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    if (rule == CutRule::Root) {
        const OptionalCut& contact = root_cut_at_contact(e);
        return contact ? contact->t
                       : grow_exact::root_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp, true)->t;
    }
    if (rule == CutRule::Rise) {
        const Rational y(farthest_point(e).second);
        const Vector3r q = a.p + (b.p - a.p) * y;
        if (Rational(0) < y && y < Rational(1) &&
            grow_exact::f_ge(m_I0.sq_dist(q), m_cp.delta + m_cp.max_tol))
            return y;
    }
    return rise_or_dip(e, rule == CutRule::Rise)->t;
}

size_t Growth2d::cut_edge(const E2& e)
{
    return split_edge(e, cut_at(e));
}

// As in 3D, for the triangles of O without a beyond vertex. No 2D run is known that needs it.
std::vector<std::pair<E2, Rational>> Growth2d::give_up_cuts(const std::vector<size_t>& vs)
{
    std::vector<E2> es;
    for (const size_t v : vs)
        for (const size_t f : fids_at(v)) {
            if (label_f(f) != 2) continue;
            for (const E2& e : edges_of(sorted_tri(f))) {
                const grow_exact::Side a = f_at(e[0]).side, b = f_at(e[1]).side;
                if (a != grow_exact::Side::Beyond && b != grow_exact::Side::Beyond &&
                    (a == grow_exact::Side::Inside || b == grow_exact::Side::Inside))
                    es.push_back(e);
            }
        }
    vector_unique(es);
    std::vector<std::pair<E2, Rational>> cuts;
    for (const E2& e : es)
        if (const auto t = cut_beyond(e, m_cp.tau)) cuts.emplace_back(e, *t);
    return cuts;
}

// As in 3D.
bool Growth2d::has_near_vertex(const E2& e, const Rational& t)
{
    Vector3d x = Vector3d::Zero();
    for (size_t v = m_vertex_cubes.size(); v < m_mesh.vert_capacity(); ++v) {
        x.head<2>() = position(v);
        m_vertex_cubes.push_back(x);
    }
    const Vector2d a = position(e[0]);
    x.head<2>() = a + t.to_double() * (position(e[1]) - a);
    return m_vertex_cubes.has_near(x, [&](const size_t v) { return is_live(v); });
}

// In passes: each lists the edges to cut when it starts, and cuts every one still in the mesh. The
// give-up cuts are looked for at the vertices of the root cuts too, and the cuts end, as in 3D.
bool Growth2d::cut_star(const size_t s)
{
    const bool give_up = beyond(s);
    std::vector<size_t> vs{s}; // and the vertices of the root cuts
    for (bool cut = false;; cut = true) {
        std::vector<E2> es;
        for (const size_t f : fids_at(s)) {
            if (!allowed_f(f)) continue;
            for (const E2& e : edges_of(sorted_tri(f))) {
                const CutRule rule = edge_rule(e, false);
                if (rule == CutRule::Root ||
                    (rule == CutRule::Rise && !has_near_vertex(e, cut_at(e))))
                    es.push_back(e);
            }
        }
        std::vector<std::pair<E2, Rational>> between;
        if (give_up) between = give_up_cuts(vs);
        std::erase_if(between, [&](const auto& x) { return has_near_vertex(x.first, x.second); });
        if (es.empty() && between.empty()) return cut;
        vector_unique(es);
        for (const E2& e : es) { // a cut of this pass may be near by now
            if (fids_at(e).empty()) continue;
            const bool root = edge_rule(e, false) == CutRule::Root;
            if (!root && has_near_vertex(e, cut_at(e))) continue;
            const size_t m = cut_edge(e);
            if (root) vs.push_back(m);
        }
        for (const auto& [e, t] : between)
            if (!fids_at(e).empty() && !has_near_vertex(e, t)) split_edge(e, t);
    }
}

// As in 3D.
std::optional<Rational> Growth2d::start_cut_at(const E2& e)
{
    const bool contact = f_at(e[0]).contact || f_at(e[1]).contact;
    return cut_beyond(e, contact ? m_I0.between_tol(m_cp) : m_cp.tau);
}

std::optional<Rational> Growth2d::cut_beyond(const E2& e, const Rational& tol)
{
    const Rational bound = m_cp.delta + tol;
    const double len = m_I0.lipschitz() * (position(e[0]) - position(e[1])).norm();
    if (0.5 * (dist(e[0]) + dist(e[1]) + len) < m_delta) return {}; // f <= that on e
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    const auto t = grow_exact::edge_reaches(m_I0, a.p, b.p, bound);
    if (!t) return {};
    // the farthest point from I, or t if that one is not past the bound
    for (const Rational& x : {Rational(farthest_point(e).second), *t})
        if (Rational(0) < x && x < Rational(1) &&
            grow_exact::f_gt(m_I0.sq_dist(Vector3r(a.p + (b.p - a.p) * x)), bound))
            return x;
    return {};
}

void Growth2d::start_cut()
{
    std::vector<E2> es = all_edges();
    std::sort(es.begin(), es.end());
    // far: no face of I is within c >= delta + tau of the vertex, so it is beyond, and its exact f
    // need not be read. Not with a forbidden set: start_cut_beside_forbidden() has read f at most
    // of them. to_double() cuts off less than 2.3e-16 of c.
    std::vector<char> is_far(m_mesh.vert_capacity(), 0); // not `far`: <windows.h> defines it empty
    const double c = (m_cp.delta + m_cp.tau).to_double() * (1 + 1e-15);
    for (const size_t v : all_vids())
        is_far[v] =
            !m_I0.has_forbidden() &&
            m_I0.faces_within({grow_exact::lift(m_mesh.m_vertex_attribute[v].pos())}, c).empty();
    for (const E2& e : es) {
        if (is_far[e[0]] || is_far[e[1]] || inO_e(e) || beyond(e[0]) || beyond(e[1])) continue;
        if (!m_no_start_cut.insert({e[0], e[1]}).second) continue;
        const auto x = start_cut_at(e);
        if (!x) continue;
        m_no_start_cut.erase({e[0], e[1]});
        split_edge(e, *x);
    }
}

void Growth2d::start_cut_beside_forbidden()
{
    std::vector<E2> es = all_edges();
    std::sort(es.begin(), es.end());
    for (const E2& e : es) {
        if (inO_e(e) || !beyond(e[0]) || !beyond(e[1])) continue;
        if (!m_no_start_cut.insert({e[0], e[1]}).second) continue;
        const auto x = grow_exact::forbidden_dip_on_edge(m_I0, f_at(e[0]).p, f_at(e[1]).p, m_cp);
        if (!x) continue;
        m_no_start_cut.erase({e[0], e[1]});
        split_edge(e, x->t);
    }
}

// At the nearest point of an edge nearer than `spacing` to the crossing, else at the crossing, by
// two edge splits; none with a vertex that near.
void Growth2d::cut_level_set_crossings()
{
    const auto at3 = [](const Vector2d& x) { return Vector3d(x[0], x[1], 0); };
    const double spacing = crossing_spacing(m_tau, m_l);
    std::vector<Vector2d> crossings;
    for (const size_t f : all_fids()) {
        if (inO_f(f) || !allowed_f(f)) continue;
        const F3 q = m_mesh.oriented_tri_vids(f);
        const std::array<Vector3d, 3> p{
            {at3(position(q[0])), at3(position(q[1])), at3(position(q[2]))}};
        if (std::any_of(p.begin(), p.end(), [&](const Vector3d& x) {
                return m_I0.on_crossing(x, m_delta, spacing);
            }))
            continue;
        if (m_no_start_cut.count({q[0], q[1], q[2]})) continue;
        if (const auto w = m_I0.crossing(p, m_delta, crossing_accuracy * m_tau))
            crossings.push_back(
                (*w)[0] * position(q[0]) + (*w)[1] * position(q[1]) + (*w)[2] * position(q[2]));
        else
            m_no_start_cut.insert({q[0], q[1], q[2]});
    }
    for (const Vector2d& x : crossings) {
        const auto [q, w] = triangle_at(x); // the splits before may have cut its triangle
        if (std::any_of(q.begin(), q.end(), [&](const size_t v) {
                return (x - position(v)).norm() < spacing;
            }))
            continue;
        bool on_edge = false;
        size_t k = 0; // the vertex whose line through x cuts its opposite edge nearest its middle
        double from_middle = 2, t = 0; // how near, and where
        for (size_t i = 0; i < 3 && !on_edge; ++i) {
            const size_t i1 = (i + 1) % 3, i2 = (i + 2) % 3;
            const Vector2d a = position(q[i1]), u = position(q[i2]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (s > 0 && s < 1 && (a + s * u - x).norm() < spacing) {
                split_edge({{q[i1], q[i2]}}, Rational(s));
                on_edge = true;
                continue;
            }
            const double y = w[i2] / (w[i1] + w[i2]);
            if (std::abs(y - .5) < from_middle) {
                from_middle = std::abs(y - .5);
                k = i;
                t = y;
            }
        }
        if (on_edge) continue;
        const size_t m = split_edge({{q[(k + 1) % 3], q[(k + 2) % 3]}}, Rational(t));
        split_edge({{q[k], m}}, Rational(1 - w[k]));
    }
}

// s reaches the simplices of Cl St(s) in O that a simplex of O at s holds.
bool Growth2d::touched_v(const size_t s, const size_t v)
{
    return !m_self_touch && v != s && inO_v(v) && !inO_e({{s, v}});
}

bool Growth2d::touched_e(const size_t s, const E2& e)
{
    if (m_self_touch || e[0] == s || e[1] == s || !inO_e(e)) return false;
    const std::vector<size_t> fs = fids_at(e);
    return std::none_of(fs.begin(), fs.end(), [&](const size_t f) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        return inO_f(f) && std::find(q.begin(), q.end(), s) != q.end();
    });
}

bool Growth2d::touched(const size_t s, const size_t f)
{
    const F3 q = sorted_tri(f);
    const auto es = edges_of(q);
    return std::any_of(es.begin(), es.end(), [&](const E2& e) { return touched_e(s, e); }) ||
           std::any_of(q.begin(), q.end(), [&](const size_t v) { return touched_v(s, v); });
}

bool Growth2d::claimable(const size_t s, const size_t f)
{
    return allowed_f(f) && !has_forbidden_face(f) && !touched(s, f);
}

template <size_t N>
bool Growth2d::permission_counts(const std::array<size_t, N>& x)
{
    if (!m_I0.has_forbidden()) return true;
    if (std::any_of(x.begin(), x.end(), [&](const size_t v) { return beyond(v); })) return false;
    const std::vector<size_t> fs = fids_at(x[0]);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        return allowed_f(f) && std::all_of(x.begin(), x.end(), [&](const size_t v) {
                   return std::find(q.begin(), q.end(), v) != q.end();
               });
    });
}

bool Growth2d::forbidden_v(const size_t s, const size_t v)
{
    return touched_v(s, v) || (!allowed_v(v) && permission_counts(std::array<size_t, 1>{{v}}));
}

bool Growth2d::forbidden_e(const size_t s, const E2& e)
{
    return touched_e(s, e) || (!allowed_e(e) && permission_counts(e));
}

bool Growth2d::large(const size_t f)
{
    const F3 q = m_mesh.oriented_tri_vids(f);
    std::array<Vector2r, 3> x;
    for (size_t i = 0; i < 3; ++i) x[i] = m_mesh.m_vertex_attribute[q[i]].pos();
    return grow_exact::size_sign(x, m_l_exact) >= 0;
}

// It counts the allowed simplices of St(s) that are on an allowed triangle, have a face forbidden
// relative to s and are not smaller than l: a triangle's size is the diameter of its inscribed
// circle; an edge is smaller than l if every triangle at it is. For one with such a face through s,
// every edge (s, w) of it is split; for any other, the edges (s, w) to that face, and its edge off
// s if that is allowed and has a forbidden end.
GapCut Growth2d::gap_cut_due(const size_t s)
{
    GapCut g;
    const bool through_s = forbidden_v(s, s);
    for (const size_t x : link(s)) { // the edges (s, x)
        if (!(through_s || forbidden_v(s, x)) || forbidden_e(s, {{s, x}})) continue;
        const std::vector<size_t> fs = fids_at(E2{{s, x}});
        if (std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return large(f); }) ||
            std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return allowed_f(f); }))
            continue;
        ++g.n;
        g.w.insert(x);
    }
    for (const size_t f : fids_at(s)) { // the triangles (s, x, y)
        if (!allowed_f(f)) continue;
        const F3 q = sorted_tri(f);
        E2 e;
        std::copy_if(q.begin(), q.end(), e.begin(), [&](const size_t v) { return v != s; });
        const auto [x, y] = e;
        const bool through = through_s || forbidden_e(s, {{s, x}}) || forbidden_e(s, {{s, y}});
        const bool forb_x = forbidden_v(s, x), forb_y = forbidden_v(s, y),
                   forb_xy = forbidden_e(s, e);
        if (!(through || forb_x || forb_y || forb_xy) || !large(f)) continue;
        ++g.n;
        if (through || forb_x || forb_xy) g.w.insert(x);
        if (through || forb_y || forb_xy) g.w.insert(y);
        if (!forb_xy && (forb_x || forb_y)) g.opposite.insert(e);
    }
    return g;
}

bool Growth2d::gap_cut(const size_t s)
{
    const GapCut g = gap_cut_due(s);
    const Rational at(gap_cut_at);
    for (const size_t w : g.w) split_edge({{s, w}}, at);
    for (const E2& e : g.opposite) split_edge(e, at);
    return g.n > 0;
}

bool Growth2d::operate(const size_t s)
{
    // A new simplex takes the permission of the one it lies in. But a forbidden edge with a beyond
    // end does not count (permission_counts()), and the part of it that its root cut leaves on this
    // side of the level set does, so a gap cut can be due now. Then s claims nothing yet:
    // after_operation() queues it again, and it is taken for the gap cut.
    if (cut_star(s) && gap_cut_due(s).n > 0) return false;
    const bool claim = !beyond(s);
    std::vector<size_t> T;
    for (const size_t f : fids_at(s)) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        const bool changes =
            claim ? !inO_f(f) &&
                        std::none_of(q.begin(), q.end(), [&](const size_t v) { return beyond(v); })
                  : label_f(f) == 2;
        if (changes && claimable(s, f)) T.push_back(f);
    }
    return !T.empty() && relabel(T, claim);
}

// A triangle inverted in its rounded positions only is no failure. After a failure the run stops at
// once; the mesh is written if undoing the trial under way removes the triangle, else the check at
// the end of the component throws.
bool Growth2d::positively_oriented()
{
    std::set<size_t> fs;
    for (size_t v = m_oriented_from; v < m_mesh.vert_capacity(); ++v)
        if (is_live(v))
            for (const size_t f : fids_at(v)) fs.insert(f);
    m_oriented_from = m_mesh.vert_capacity();
    std::vector<size_t> inverted;
    for (const size_t f : fs)
        if (m_mesh.is_inverted(f)) inverted.push_back(f);
    if (inverted.empty()) return true;
    logger().error(
        "\t[grow] round {}: {} triangles not positively oriented, e.g. {}; the run stops",
        m_round,
        inverted.size(),
        fmt::join(m_mesh.oriented_tri_vids(inverted[0]), " "));
    return false;
}

} // namespace wmtk::components::topological_offset
