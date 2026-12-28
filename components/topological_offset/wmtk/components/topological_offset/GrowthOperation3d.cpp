// The cut rules and the offset growth operation on tet meshes. The 2D twin is
// GrowthOperation2d.cpp.
#include "Growth3d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace wmtk::components::topological_offset {

const Vector3d& Growth3d::P(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

double Growth3d::dist(const size_t v)
{
    const Vector3d& p = P(v);
    if (m_I0.has_forbidden()) return m_I0.value(p);
    if (v >= m_dist_memo.size()) {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        m_dist_memo.resize(std::max(v + 1, 2 * m_dist_memo.size()), {{nan, nan, nan, nan}});
    }
    std::array<double, 4>& m = m_dist_memo[v];
    if (std::memcmp(m.data(), p.data(), 3 * sizeof(double)) != 0)
        m = {{p[0], p[1], p[2], m_exact_distance->distance(p)}};
    return m[3];
}

double Growth3d::dist_at(const Vector3d& x)
{
    return m_I0.has_forbidden() ? m_I0.value(x) : m_exact_distance->distance(x);
}

grow_exact::InputComplex Growth3d::input_complex()
{
    std::vector<Vector3r> V;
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
    for (const Tuple& t : m_mesh.get_tets())
        if (label_t(t.tid(m_mesh)) == 1) add(m_mesh.oriented_tet_vids(t));
    for (const Tuple& t : m_mesh.get_faces())
        if (m_mesh.m_face_extra[t.fid(m_mesh)].label == 1) add(m_mesh.get_face_vids(t));
    for (const Tuple& t : m_mesh.get_edges())
        if (m_mesh.m_edge_attribute[t.eid(m_mesh)].label == 1)
            add(E2{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}});
    for (const size_t v : all_vids())
        if (label_v(v) == 1) add(std::array<size_t, 1>{{v}});
    return grow_exact::InputComplex(std::move(V), S);
}

const Growth3d::VertexF& Growth3d::vf(const size_t v)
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
        for (int i = 0; i < 3 && same; ++i) same = at.pos_coord_equals(i, m.p[i]);
    m.in_d = in_d;
    if (in_d) m.pd = at.m_posf;
    if (!same) {
        m.id = ++m_vf_ids;
        m.p = at.pos();
        m.f2 = m_I0.sq_dist(m.p);
        m.side = grow_exact::side(m.f2, m_cp);
        m.contact = label_v(v) == 1 && m_I0.on_touching_part(m.p);
    }
    return m;
}

bool Growth3d::beyond(const size_t v)
{
    return vf(v).side == grow_exact::Side::Beyond;
}

bool Growth3d::fixed_input_vertex(const size_t v)
{
    return m_I0.has_forbidden() && label_v(v) == 1 && beyond(v);
}

bool Growth3d::off_level_set(const size_t v)
{
    if (!inO_v(v) || vf(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v))
        return false;
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(v);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return !inO_t(t); });
}

// The split hook places the new vertex as the engine's split does (place_split_vertex_at()). A
// vertex made takes an id larger than every other: all that is kept by id relies on it.
size_t Growth3d::split_edge(const E2& e, const Rational& t)
{
    const Tuple tuple = m_mesh.tuple_from_edge(e);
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
    m_mesh.m_vertex_attribute[m].m_order = m_mesh.compute_vertex_order(m);
    return m;
}

// The engine keeps the edges' feature tags by edge id, which the split can change, so the old edges
// keep theirs through the cache; a new edge lies inside the split, on no curve.
size_t Growth3d::split_face(const F3& f, const Vector3r& x)
{
    std::map<E2, FeatureEdgeAttributes> cache;
    if (m_mesh.m_track_feature_edges) m_mesh.feature_edges_cache(tids_at_face(f), cache);
    const Tuple tuple = std::get<0>(m_mesh.tuple_from_face(f));
    const size_t m = m_mesh.vert_capacity();
    m_mesh.reserve_free_slots(m_mesh.cell_slot_bound(tuple), 1);
    std::vector<Tuple> made;
    if (!m_mesh.split_face(tuple, made) || m_mesh.vert_capacity() != m + 1)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the split of face ({}, {}, {}) failed",
            f[0],
            f[1],
            f[2]);
    if (m_mesh.m_track_feature_edges) m_mesh.feature_edges_restore_region(made, cache);
    m_mesh.m_vertex_attribute[m].m_order = m_mesh.compute_vertex_order(m);
    const auto star = m_mesh.get_one_ring_tets_for_vertex(m_mesh.tuple_from_vertex(m));
    m_mesh.place_split_vertex(m, x, star);
    return m;
}

const Growth3d::OptionalCut& Growth3d::rise_or_dip(const E2& e, const bool rise)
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

const Growth3d::OptionalCut& Growth3d::root_cut_at_contact(const E2& e)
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

CutRule Growth3d::edge_rule(const E2& e)
{
    const grow_exact::Side a = vf(e[0]).side, b = vf(e[1]).side;
    if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet)
        return CutRule::Root;
    if (root_cut_at_contact(e)) return CutRule::Root;
    return rise_or_dip(e, true)    ? CutRule::Rise
           : rise_or_dip(e, false) ? CutRule::Dip
                                   : CutRule::None;
}

const Growth3d::TriangleRule& Growth3d::triangle_rule(const F3& f)
{
    TriangleRule& k = m_triangle_rule_memo[f];
    const std::array<size_t, 3> at{{vf(f[0]).id, vf(f[1]).id, vf(f[2]).id}};
    if (k.at != at) k = read_triangle_rule(f);
    return k;
}

Growth3d::TriangleRule Growth3d::read_triangle_rule(const F3& f)
{
    const VertexF &a = vf(f[0]), &b = vf(f[1]), &c = vf(f[2]);
    TriangleRule k{{{a.id, b.id, c.id}}, CutRule::None, Vector3r()};
    // no vertex on the side `bad`, and no edge that the same rule cuts
    const auto open = [&](const grow_exact::Side bad, const bool rise) {
        const auto es = edges_of_face(f);
        return a.side != bad && b.side != bad && c.side != bad &&
               std::none_of(es.begin(), es.end(), [&](const E2& e) {
                   return rise_or_dip(e, rise).has_value();
               });
    };
    std::optional<Vector3r> x;
    if (open(grow_exact::Side::Beyond, true) &&
        (x = grow_exact::rise_on_triangle(m_I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, m_cp)))
        k.rule = CutRule::Rise;
    else if (
        open(grow_exact::Side::Inside, false) &&
        (x = grow_exact::dip_on_triangle(m_I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, m_cp)))
        k.rule = CutRule::Dip;
    if (x) k.point = *x;
    return k;
}

bool Growth3d::cut_at_cell(const size_t t)
{
    const T4 q = sorted_tet(t);
    const std::array<size_t, 4> at{{vf(q[0]).id, vf(q[1]).id, vf(q[2]).id, vf(q[3]).id}};
    if (t >= m_cell_cut_memo.size()) m_cell_cut_memo.resize(t + 1);
    if (m_cell_cut_memo[t].at != at) {
        const auto es = edges_of_tet(q);
        const auto fs = faces_of(q);
        const bool cut = std::any_of(
                             es.begin(),
                             es.end(),
                             [&](const E2& e) { return edge_rule(e) != CutRule::None; }) ||
                         std::any_of(fs.begin(), fs.end(), [&](const F3& f) {
                             return triangle_rule(f).rule != CutRule::None;
                         });
        m_cell_cut_memo[t] = {at, cut};
    }
    return m_cell_cut_memo[t].cut;
}

std::pair<double, double> Growth3d::farthest_point(const E2& e)
{
    const auto [it, unread] = m_farthest_memo.try_emplace(e);
    if (unread) {
        const Vector3d a = P(e[0]), u = P(e[1]) - a;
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
size_t Growth3d::cut_edge(const E2& e)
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

size_t Growth3d::cut_triangle(const F3& f)
{
    return split_face(f, triangle_rule(f).point);
}

// In passes: each lists the simplices to cut when it starts, edges first, and cuts every one still
// in the mesh, even one that an earlier cut took away from s: else a triangle was cut smaller at
// one point without end.
bool Growth3d::cut_star(const size_t s)
{
    for (int pass = 0; pass < max_cut_passes; ++pass) {
        std::vector<E2> es;
        std::vector<F3> fs;
        for (const size_t t : tids_at(s)) {
            if (!cut_at_cell(t)) continue;
            const T4 q = sorted_tet(t);
            for (const E2& e : edges_of_tet(q))
                if (const CutRule r = edge_rule(e); r == CutRule::Root || r == CutRule::Rise)
                    es.push_back(e);
            for (const F3& f : faces_of(q))
                if (triangle_rule(f).rule == CutRule::Rise) fs.push_back(f);
        }
        if (es.empty() && fs.empty()) return pass > 0;
        vector_unique(es);
        vector_unique(fs);
        for (const E2& e : es)
            if (!tids_at_edge(e[0], e[1]).empty()) cut_edge(e);
        for (const F3& f : fs)
            if (!tids_at_face(f).empty()) cut_triangle(f);
    }
    log_and_throw_error("EXPERIMENTAL_t_ops_grow: the cuts at vertex {} do not end", s);
}

void Growth3d::start_cut()
{
    std::vector<E2> es = all_edges();
    std::sort(es.begin(), es.end());
    bool cut = false;
    for (const E2& e : es) {
        if (inO_e(e[0], e[1]) || beyond(e[0]) || beyond(e[1])) continue;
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

void Growth3d::start_cut_beside_forbidden()
{
    std::vector<E2> es = all_edges();
    std::sort(es.begin(), es.end());
    bool cut = false;
    for (const E2& e : es) {
        if (inO_e(e[0], e[1]) || !beyond(e[0]) || !beyond(e[1])) continue;
        const auto x = grow_exact::forbidden_dip_on_edge(m_I0, vf(e[0]).p, vf(e[1]).p, m_cp);
        if (!x) continue;
        split_edge(e, x->t);
        cut = true;
    }
    if (cut) copy_all();
}

// One cut per triangle of an allowed tet off O: at the nearest point of an edge nearer than `near`
// to the crossing, and none with a vertex that near.
void Growth3d::cut_level_set_crossings()
{
    const double near = .5 * std::min(m_tau, .5 * m_l);
    std::vector<F3> fs;
    for (const size_t t : all_tids())
        if (allowed_t(t))
            for (const F3& f : faces_of(sorted_tet(t))) fs.push_back(f);
    vector_unique(fs);
    std::vector<char> on_crossing(m_mesh.vert_capacity(), 0);
    for (const size_t v : all_vids()) on_crossing[v] = m_I0.on_crossing(P(v), m_delta, near);
    bool cut = false;
    for (const F3& f : fs) {
        if (tids_at_face(f).empty() || inO_f(f)) continue;
        if (on_crossing[f[0]] || on_crossing[f[1]] || on_crossing[f[2]]) continue;
        const std::array<Vector3d, 3> p{{P(f[0]), P(f[1]), P(f[2])}};
        const auto w = m_I0.crossing(p, m_delta, crossing_accuracy * m_tau);
        if (!w) continue;
        const Vector3d x = (*w)[0] * p[0] + (*w)[1] * p[1] + (*w)[2] * p[2];
        if (std::any_of(p.begin(), p.end(), [&](const Vector3d& y) {
                return (x - y).norm() < near;
            }))
            continue;
        cut = true;
        bool on_edge = false;
        for (const E2& e : edges_of_face(f)) {
            const Vector3d a = P(e[0]), u = P(e[1]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (on_edge || !(s > 0 && s < 1 && (a + s * u - x).norm() < near)) continue;
            split_edge(e, Rational(s));
            on_edge = true;
        }
        if (on_edge) continue;
        const Vector3r &a = vf(f[0]).p, &b = vf(f[1]).p, &c = vf(f[2]).p;
        split_face(f, a + (b - a) * Rational((*w)[1]) + (c - a) * Rational((*w)[2]));
    }
    if (cut) copy_all();
}

// s reaches the simplices of Cl St(s) in O that a simplex of O at s holds.
bool Growth3d::touched_v(const size_t s, const size_t v)
{
    return !m_self_touch && v != s && inO_v(v) && !inO_e(s, v);
}

bool Growth3d::touched_e(const size_t s, const E2& e)
{
    return !m_self_touch && e[0] != s && e[1] != s && inO_e(e[0], e[1]) &&
           !inO_f({{s, e[0], e[1]}});
}

bool Growth3d::touched_f(const size_t s, const F3& f)
{
    return !m_self_touch && std::find(f.begin(), f.end(), s) == f.end() && inO_f(f) &&
           !inO_t(tid_of({{s, f[0], f[1], f[2]}}));
}

bool Growth3d::claimable(const size_t s, const size_t t)
{
    if (!allowed_t(t) || has_forbidden_face(t)) return false;
    const T4 q = sorted_tet(t);
    const auto fs = faces_of(q);
    const auto es = edges_of_tet(q);
    return std::none_of(fs.begin(), fs.end(), [&](const F3& f) { return touched_f(s, f); }) &&
           std::none_of(es.begin(), es.end(), [&](const E2& e) { return touched_e(s, e); }) &&
           std::none_of(q.begin(), q.end(), [&](const size_t v) { return touched_v(s, v); });
}

template <size_t N>
bool Growth3d::counts(const std::array<size_t, N>& x)
{
    if (!m_I0.has_forbidden()) return true;
    if (std::any_of(x.begin(), x.end(), [&](const size_t v) { return beyond(v); })) return false;
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(x[0]);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) {
        const T4 q = sorted_tet(t);
        return allowed_t(t) && std::all_of(x.begin(), x.end(), [&](const size_t v) {
                   return std::find(q.begin(), q.end(), v) != q.end();
               });
    });
}

bool Growth3d::large(const size_t t)
{
    const T4 q = m_mesh.oriented_tet_vids(t);
    std::array<Vector3r, 4> x;
    for (size_t i = 0; i < 4; ++i) x[i] = m_mesh.m_vertex_attribute[q[i]].pos();
    return grow_exact::size_sign(x, m_l_exact) >= 0;
}

// The simplices of St(s) that have a forbidden face and are not smaller than l: a tet's size is the
// diameter of its inscribed ball; a lower simplex is smaller than l if every tet at it is. For one
// with a forbidden face through s, every edge (s, w) of it is split; for any other, the edges (s,
// w) to that face, and its edges off s that are allowed and have a forbidden end.
Growth3d::GapCut Growth3d::gap_cut_due(const size_t s)
{
    const auto forb_v = [&](const size_t v) {
        return touched_v(s, v) || (!allowed_v(v) && counts(std::array<size_t, 1>{{v}}));
    };
    const auto forb_e = [&](const E2& e) {
        return touched_e(s, e) || (!allowed_e(e) && counts(e));
    };
    const auto forb_f = [&](const F3& f) {
        return touched_f(s, f) || (!allowed_f(f) && counts(f));
    };
    // The link of s: per vertex x whether x and (s, x) are forbidden, per edge x whether x and the
    // face (s, x) are; per face its tet. Each is in several tets at s, so it is read once.
    struct Forbidden
    {
        bool x, sx;
    };
    std::map<size_t, Forbidden> vs;
    std::map<E2, Forbidden> es;
    struct LinkFace
    {
        F3 f;
        size_t t;
        std::optional<bool> large; // read when needed
    };
    std::vector<LinkFace> fs;
    for (const size_t t : tids_at(s)) {
        const T4 q = sorted_tet(t);
        F3 f;
        std::copy_if(q.begin(), q.end(), f.begin(), [&](const size_t v) { return v != s; });
        fs.push_back({f, t, {}});
        for (const size_t v : f)
            if (!vs.count(v)) vs[v] = {forb_v(v), forb_e(sorted<2>({{s, v}}))};
        for (const E2& e : edges_of_face(f))
            if (!es.count(e)) es[e] = {forb_e(e), forb_f(sorted<3>({{s, e[0], e[1]}}))};
    }
    const auto is_large = [&](LinkFace& l) {
        if (!l.large) l.large = large(l.t);
        return *l.large;
    };
    const auto large_at = [&](const size_t x, const size_t y) { // a tet at the simplex (s, x, y)
        return std::any_of(fs.begin(), fs.end(), [&](LinkFace& l) {
            return std::find(l.f.begin(), l.f.end(), x) != l.f.end() &&
                   std::find(l.f.begin(), l.f.end(), y) != l.f.end() && is_large(l);
        });
    };
    GapCut g;
    const bool forb_s = forb_v(s);
    for (const auto& [x, fx] : vs) { // the edges (s, x)
        if (fx.sx || !(forb_s || fx.x) || !large_at(x, x)) continue;
        ++g.n;
        g.w.insert(x);
    }
    for (const auto& [e, fe] : es) { // the faces (s, x, y)
        const auto [x, y] = e;
        const Forbidden &fx = vs.at(x), &fy = vs.at(y);
        const bool through = forb_s || fx.sx || fy.sx;
        if (fe.sx || !(through || fx.x || fy.x || fe.x) || !large_at(x, y)) continue;
        ++g.n;
        if (through || fx.x || fe.x) g.w.insert(x);
        if (through || fy.x || fe.x) g.w.insert(y);
        if (!fe.x && (fx.x || fy.x)) g.opposite.insert(e);
    }
    for (LinkFace& l : fs) { // the tets (s, x, y, z)
        const F3& f = l.f;
        if (!allowed_t(l.t)) continue;
        std::set<size_t> w; // the vertices of the forbidden faces off s
        if (forb_f(f)) w.insert(f.begin(), f.end());
        bool through = forb_s;
        for (const size_t v : f) {
            through = through || vs.at(v).sx;
            if (vs.at(v).x) w.insert(v);
        }
        for (const E2& e : edges_of_face(f)) {
            through = through || es.at(e).sx;
            if (es.at(e).x) w.insert(e.begin(), e.end());
        }
        if (!(through || !w.empty()) || !is_large(l)) continue;
        ++g.n;
        if (through) w.insert(f.begin(), f.end());
        g.w.insert(w.begin(), w.end());
        for (const E2& e : edges_of_face(f))
            if (!es.at(e).x && (vs.at(e[0]).x || vs.at(e[1]).x)) g.opposite.insert(e);
    }
    return g;
}

bool Growth3d::gap_cut(const size_t s)
{
    const GapCut g = gap_cut_due(s);
    const Rational half(0.5);
    for (const size_t w : g.w) split_edge({{s, w}}, half);
    for (const E2& e : g.opposite) split_edge(e, half);
    return g.n > 0;
}

bool Growth3d::operate(const size_t s)
{
    // A new simplex takes the permission of the one it lies in, so the cuts keep the pre-condition.
    if (cut_star(s) && gap_cut_due(s).n > 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the cuts at vertex {} broke the pre-condition",
            s);
    const bool claim = !beyond(s);
    std::vector<size_t> T;
    for (const size_t t : tids_at(s)) {
        const T4 q = sorted_tet(t);
        const bool changes =
            claim ? !inO_t(t) &&
                        std::none_of(q.begin(), q.end(), [&](const size_t v) { return beyond(v); })
                  : label_t(t) == 2;
        if (changes && claimable(s, t)) T.push_back(t);
    }
    if (T.empty()) return false;
    const PreConditionResult r = pre_condition(T, claim);
    if (r.holds) write_labels(r.after);
    return r.holds;
}

// A tet inverted in its rounded positions only is no failure.
bool Growth3d::positively_oriented()
{
    std::set<size_t> ts;
    for (size_t v = m_oriented_from; v < m_mesh.vert_capacity(); ++v)
        if (is_live(v))
            for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v)) ts.insert(t);
    m_oriented_from = m_mesh.vert_capacity();
    std::vector<size_t> inverted;
    for (const size_t t : ts)
        if (m_mesh.is_inverted(m_mesh.tuple_from_tet(t))) inverted.push_back(t);
    if (inverted.empty()) return true;
    logger().error(
        "\t[grow] round {}: {} tets not positively oriented, e.g. {}; the run stops",
        m_round,
        inverted.size(),
        fmt::join(m_mesh.oriented_tet_vids(inverted[0]), " "));
    return false;
}

} // namespace wmtk::components::topological_offset
