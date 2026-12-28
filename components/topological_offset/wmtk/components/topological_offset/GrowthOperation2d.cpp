// The cut rules and the offset growth operation on triangle meshes. The 3D twin is
// GrowthOperation3d.cpp.
#include "Growth2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace wmtk::components::topological_offset {

const Vector2d& Growth2d::P(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

double Growth2d::dist(const size_t v)
{
    return dist_at(P(v));
}

double Growth2d::dist_at(const Vector2d& x)
{
    return m_I0.has_forbidden() ? m_I0.value(Vector3d(x[0], x[1], 0))
                                : m_exact_distance->distance(x);
}

grow_exact::InputComplex Growth2d::input_complex()
{
    std::vector<Vector2r> V;
    std::vector<int64_t> at(m_mesh.vert_capacity(), -1);
    std::vector<std::vector<int64_t>> S;
    const auto add = [&](const auto& vs) {
        S.emplace_back();
        for (const size_t v : vs) {
            if (at[v] < 0) {
                at[v] = int64_t(V.size());
                V.push_back(m_mesh.m_vertex_attribute[v].pos());
            }
            S.back().push_back(at[v]);
        }
    };
    for (const Tuple& t : m_mesh.get_faces())
        if (label_f(t.fid(m_mesh)) == 1) add(m_mesh.oriented_tri_vids(t));
    for (const Tuple& t : m_mesh.get_edges())
        if (m_mesh.m_edge_extra[t.eid(m_mesh)].label == 1)
            add(E2{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}});
    for (const size_t v : all_vids())
        if (label_v(v) == 1) add(std::array<size_t, 1>{{v}});
    return grow_exact::InputComplex(V, S);
}

const Growth2d::VertexF& Growth2d::vf(const size_t v)
{
    if (v >= m_vf_memo.size()) m_vf_memo.resize(v + 1);
    VertexF& m = m_vf_memo[v];
    const VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    // Two positions stored as doubles are equal exactly when their doubles are; comparing those
    // makes no rationals.
    const bool in_d = !at.m_exact.stored();
    bool same = m.id != 0;
    if (same && in_d && m.in_d)
        same = at.m_posf == m.pd;
    else
        for (int i = 0; i < 2 && same; ++i) same = at.pos_coord_equals(i, m.p[i]);
    m.in_d = in_d;
    if (in_d) m.pd = at.m_posf;
    if (!same) {
        m.id = ++m_vf_ids;
        m.p = grow_exact::lift(at.pos());
        m.f2 = m_I0.sq_dist(m.p);
        m.side = grow_exact::side(m.f2, m_cp);
        m.contact = label_v(v) == 1 && m_I0.on_touching_part(m.p);
    }
    return m;
}

bool Growth2d::beyond(const size_t v)
{
    return vf(v).side == grow_exact::Side::Beyond;
}

bool Growth2d::fixed_input_vertex(const size_t v)
{
    return m_I0.has_forbidden() && label_v(v) == 1 && beyond(v);
}

bool Growth2d::off_level_set(const size_t v)
{
    if (!inO_v(v) || vf(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v))
        return false;
    const std::vector<size_t> fs = fids_at(v);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !inO_f(f); });
}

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

const Growth2d::OptionalCut& Growth2d::rise_or_dip(const E2& e, const bool rise)
{
    const VertexF &a = vf(e[0]), &b = vf(e[1]);
    EdgeCuts& k = m_edge_cut_memo[e];
    const std::array<size_t, 2> at{{a.id, b.id}};
    if (k.at != at) k = {at, {}};
    std::optional<OptionalCut>& x = k.cut[rise ? 0 : 1];
    if (!x)
        x = rise ? grow_exact::rise_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp)
                 : grow_exact::dip_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp);
    return *x;
}

const Growth2d::OptionalCut& Growth2d::root_cut_at_contact(const E2& e)
{
    static const OptionalCut none;
    const VertexF &a = vf(e[0]), &b = vf(e[1]);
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

CutRule Growth2d::edge_rule(const E2& e)
{
    const grow_exact::Side a = vf(e[0]).side, b = vf(e[1]).side;
    if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet)
        return CutRule::Root;
    if (root_cut_at_contact(e)) return CutRule::Root;
    return rise_or_dip(e, true)    ? CutRule::Rise
           : rise_or_dip(e, false) ? CutRule::Dip
                                   : CutRule::None;
}

bool Growth2d::cut_at_cell(const size_t f)
{
    const F3 q = sorted_tri(f);
    const std::array<size_t, 3> at{{vf(q[0]).id, vf(q[1]).id, vf(q[2]).id}};
    if (f >= m_cell_cut_memo.size()) m_cell_cut_memo.resize(f + 1);
    if (m_cell_cut_memo[f].at != at) {
        const auto es = edges_of(q);
        const bool cut = std::any_of(es.begin(), es.end(), [&](const E2& e) {
            return edge_rule(e) != CutRule::None;
        });
        m_cell_cut_memo[f] = {at, cut};
    }
    return m_cell_cut_memo[f].cut;
}

std::pair<double, double> Growth2d::farthest_point(const E2& e)
{
    const auto [it, unread] = m_farthest_memo.try_emplace(e);
    if (unread) {
        const Vector2d a = P(e[0]), u = P(e[1]) - a;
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
size_t Growth2d::cut_edge(const E2& e)
{
    const CutRule rule = edge_rule(e);
    const VertexF &a = vf(e[0]), &b = vf(e[1]);
    if (rule == CutRule::Root) {
        const OptionalCut& contact = root_cut_at_contact(e);
        return split_edge(
            e,
            contact ? contact->t
                    : grow_exact::root_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp, true)->t);
    }
    if (rule == CutRule::Rise) {
        const Rational y(farthest_point(e).second);
        const Vector3r q = a.p + (b.p - a.p) * y;
        if (Rational(0) < y && y < Rational(1) &&
            grow_exact::f_ge(m_I0.sq_dist(q), m_cp.delta + m_cp.max_tol))
            return split_edge(e, y);
    }
    return split_edge(e, rise_or_dip(e, rule == CutRule::Rise)->t);
}

// In passes: each lists the edges to cut when it starts, and cuts every one still in the mesh.
bool Growth2d::cut_star(const size_t s)
{
    for (int pass = 0; pass < max_cut_passes; ++pass) {
        std::vector<E2> es;
        for (const size_t f : fids_at(s)) {
            if (!cut_at_cell(f)) continue;
            for (const E2& e : edges_of(sorted_tri(f)))
                if (const CutRule r = edge_rule(e); r == CutRule::Root || r == CutRule::Rise)
                    es.push_back(e);
        }
        if (es.empty()) return pass > 0;
        vector_unique(es);
        for (const E2& e : es)
            if (!fids_at(e).empty()) cut_edge(e);
    }
    log_and_throw_error("EXPERIMENTAL_t_ops_grow: the cuts at vertex {} do not end", s);
}

void Growth2d::start_cut()
{
    std::vector<E2> es = all_edges();
    std::sort(es.begin(), es.end());
    bool cut = false;
    for (const E2& e : es) {
        if (inO_e(e) || beyond(e[0]) || beyond(e[1])) continue;
        const double len = m_I0.lipschitz() * (P(e[0]) - P(e[1])).norm();
        if (0.5 * (dist(e[0]) + dist(e[1]) + len) < m_delta) continue; // f <= that on e
        const VertexF &a = vf(e[0]), &b = vf(e[1]);
        const auto t = grow_exact::edge_reaches(m_I0, a.p, b.p, m_cp.delta + m_cp.tau);
        if (!t) continue;
        // the farthest point from I, or t if that one is not beyond
        for (const Rational& x : {Rational(farthest_point(e).second), *t}) {
            const Vector3r q = a.p + (b.p - a.p) * x;
            if (!(Rational(0) < x && x < Rational(1)) ||
                !grow_exact::f_gt(m_I0.sq_dist(q), m_cp.delta + m_cp.tau))
                continue;
            split_edge(e, x);
            cut = true;
            break;
        }
    }
    if (cut) copy_all();
}

void Growth2d::start_cut_beside_forbidden()
{
    std::vector<E2> es = all_edges();
    std::sort(es.begin(), es.end());
    bool cut = false;
    for (const E2& e : es) {
        if (inO_e(e) || !beyond(e[0]) || !beyond(e[1])) continue;
        const auto x = grow_exact::forbidden_dip_on_edge(m_I0, vf(e[0]).p, vf(e[1]).p, m_cp);
        if (!x) continue;
        split_edge(e, x->t);
        cut = true;
    }
    if (cut) copy_all();
}

// At the nearest point of an edge nearer than `near` to the crossing, else at the crossing, by two
// edge splits; none with a vertex that near.
void Growth2d::cut_level_set_crossings()
{
    const auto at3 = [](const Vector2d& x) { return Vector3d(x[0], x[1], 0); };
    const double near = .5 * std::min(m_tau, .5 * m_l);
    std::vector<Vector2d> crossings;
    for (const size_t f : all_fids()) {
        if (inO_f(f) || !allowed_f(f)) continue;
        const F3 q = m_mesh.oriented_tri_vids(f);
        const std::array<Vector3d, 3> p{{at3(P(q[0])), at3(P(q[1])), at3(P(q[2]))}};
        if (std::any_of(p.begin(), p.end(), [&](const Vector3d& x) {
                return m_I0.on_crossing(x, m_delta, near);
            }))
            continue;
        if (const auto w = m_I0.crossing(p, m_delta, crossing_accuracy * m_tau))
            crossings.push_back((*w)[0] * P(q[0]) + (*w)[1] * P(q[1]) + (*w)[2] * P(q[2]));
    }
    bool cut = false;
    for (const Vector2d& x : crossings) {
        const auto [q, w] = triangle_at(x); // the splits before may have cut its triangle
        if (std::any_of(q.begin(), q.end(), [&](const size_t v) {
                return (x - P(v)).norm() < near;
            }))
            continue;
        cut = true;
        bool on_edge = false;
        size_t k = 0; // the vertex whose line through x cuts its opposite edge nearest its middle
        double from_middle = 2, t = 0; // how near, and where
        for (size_t i = 0; i < 3 && !on_edge; ++i) {
            const size_t i1 = (i + 1) % 3, i2 = (i + 2) % 3;
            const Vector2d a = P(q[i1]), u = P(q[i2]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (s > 0 && s < 1 && (a + s * u - x).norm() < near) {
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
    if (cut) copy_all();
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

bool Growth2d::claimable(const size_t s, const size_t f)
{
    if (!allowed_f(f) || has_forbidden_face(f)) return false;
    const F3 q = sorted_tri(f);
    const auto es = edges_of(q);
    return std::none_of(es.begin(), es.end(), [&](const E2& e) { return touched_e(s, e); }) &&
           std::none_of(q.begin(), q.end(), [&](const size_t v) { return touched_v(s, v); });
}

template <size_t N>
bool Growth2d::counts(const std::array<size_t, N>& x)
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

bool Growth2d::large(const size_t f)
{
    const F3 q = m_mesh.oriented_tri_vids(f);
    std::array<Vector2r, 3> x;
    for (size_t i = 0; i < 3; ++i) x[i] = m_mesh.m_vertex_attribute[q[i]].pos();
    return grow_exact::size_sign(x, m_l_exact) >= 0;
}

// The simplices of St(s) that have a forbidden face and are not smaller than l: a triangle's size
// is the diameter of its inscribed circle; an edge is smaller than l if every triangle at it is.
// For one with a forbidden face through s, every edge (s, w) of it is split; for any other, the
// edges (s, w) to that face, and its edge off s if that is allowed and has a forbidden end.
Growth2d::GapCut Growth2d::gap_cut_due(const size_t s)
{
    const auto forb_v = [&](const size_t v) {
        return touched_v(s, v) || (!allowed_v(v) && counts(std::array<size_t, 1>{{v}}));
    };
    const auto forb_e = [&](const E2& e) {
        return touched_e(s, e) || (!allowed_e(e) && counts(e));
    };
    GapCut g;
    const bool forb_s = forb_v(s);
    for (const size_t x : link(s)) { // the edges (s, x)
        if (!(forb_s || forb_v(x)) || forb_e({{s, x}})) continue;
        const std::vector<size_t> fs = fids_at(E2{{s, x}});
        if (std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return large(f); })) continue;
        ++g.n;
        g.w.insert(x);
    }
    for (const size_t f : fids_at(s)) { // the triangles (s, x, y)
        if (!allowed_f(f)) continue;
        const F3 q = sorted_tri(f);
        E2 e;
        std::copy_if(q.begin(), q.end(), e.begin(), [&](const size_t v) { return v != s; });
        const auto [x, y] = e;
        const bool through = forb_s || forb_e({{s, x}}) || forb_e({{s, y}});
        const bool forb_x = forb_v(x), forb_y = forb_v(y), forb_xy = forb_e(e);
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
    const Rational half(0.5);
    for (const size_t w : g.w) split_edge({{s, w}}, half);
    for (const E2& e : g.opposite) split_edge(e, half);
    return g.n > 0;
}

bool Growth2d::operate(const size_t s)
{
    // A new simplex takes the permission of the one it lies in, so the cuts keep the pre-condition.
    if (cut_star(s) && gap_cut_due(s).n > 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the cuts at vertex {} broke the pre-condition",
            s);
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
    if (T.empty()) return false;
    const PreConditionResult r = pre_condition(T, claim);
    if (r.holds) write_labels(r.after);
    return r.holds;
}

// A triangle inverted in its rounded positions only is no failure.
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
