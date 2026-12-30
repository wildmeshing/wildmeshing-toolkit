// The cut rules and the offset growth operation on triangle meshes. The 3D twin is
// GrowthOperation3d.cpp.
#include "GrowthOperation2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace wmtk::components::topological_offset {

GrowthOperation2d::GrowthOperation2d(TopoOffsetTriMesh& mesh, GrowthScaffold2d& scaffold)
    : m_mesh(mesh)
    , m_scaffold(scaffold)
    , m_l(mesh.m_offset_params.t_ops_growth_termination_len)
    , m_delta(mesh.region_delta(-1))
    , m_tau(mesh.m_offset_params.t_ops_grow_tau)
    , m_cp{Rational(m_delta), Rational(m_tau), Rational(mesh.m_offset_params.t_ops_grow_max_tol)}
    , m_I0(input_complex())
{
    if (m_mesh.m_offset_params.offsets.size() == 1)
        m_exact_distances = {m_mesh.band_exact_for(-1)};
    else
        for (size_t r = 0; r < m_mesh.m_region_offset.size(); ++r)
            m_exact_distances.push_back(m_mesh.band_exact_for(int(r)));
    add_forbidden_level_set();
}

void GrowthOperation2d::forget_gone()
{
    // The answers of the cut rules are kept from round to round, but for vertices that are gone:
    // the remeshing leaves most front vertices in place.
    const auto gone = [&](const auto& kept) {
        return std::any_of(kept.first.begin(), kept.first.end(), [&](const size_t v) {
            return !m_scaffold.is_live(v);
        });
    };
    std::erase_if(m_edge_cut_memo, gone);
    m_farthest_memo.clear();
}

void GrowthOperation2d::cut_before_pass()
{
    if (m_I0.has_forbidden()) {
        start_cut_beside_forbidden();
        cut_level_set_crossings();
    }
    start_cut();
}

double GrowthOperation2d::distance_off_v(const size_t v)
{
    return std::abs(dist(v) - m_delta);
}

bool GrowthOperation2d::reaches_beyond(const E2& e)
{
    return grow_exact::edge_reaches(m_I0, f_at(e[0]).p, f_at(e[1]).p, m_cp.delta + m_cp.tau)
        .has_value();
}

std::vector<size_t> GrowthOperation2d::cells_to_relabel(const size_t s, const bool claim)
{
    std::vector<size_t> T;
    for (const size_t f : m_scaffold.fids_at(s)) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        const bool changes =
            claim ? !m_scaffold.inO_f(f) &&
                        std::none_of(q.begin(), q.end(), [&](const size_t v) { return beyond(v); })
                  : m_scaffold.label_f(f) == 2;
        if (changes && m_scaffold.claimable(s, f)) T.push_back(f);
    }
    return T;
}

const OptionalCut& GrowthOperation2d::rise_or_dip(const E2& e, const bool rise)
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

const OptionalCut& GrowthOperation2d::root_cut_at_contact(const E2& e)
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

CutRule GrowthOperation2d::edge_rule(const E2& e, const bool dip)
{
    const grow_exact::Side a = f_at(e[0]).side, b = f_at(e[1]).side;
    if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet)
        return CutRule::Root;
    if (root_cut_at_contact(e)) return CutRule::Root;
    return rise_or_dip(e, true)           ? CutRule::Rise
           : dip && rise_or_dip(e, false) ? CutRule::Dip
                                          : CutRule::None;
}

std::pair<double, double> GrowthOperation2d::farthest_point(const E2& e)
{
    const auto [it, unread] = m_farthest_memo.try_emplace(e);
    if (unread) {
        const Vector2d a = m_scaffold.position(e[0]), u = m_scaffold.position(e[1]) - a;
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
Rational GrowthOperation2d::cut_at(const E2& e)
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

size_t GrowthOperation2d::cut_edge(const E2& e)
{
    return m_scaffold.split_edge(e, cut_at(e));
}

// As in 3D, for the triangles of O without a beyond vertex. No 2D run is known that needs it.
std::vector<std::pair<E2, Rational>> GrowthOperation2d::give_up_cuts(const std::vector<size_t>& vs)
{
    std::vector<E2> es;
    for (const size_t v : vs)
        for (const size_t f : m_scaffold.fids_at(v)) {
            if (m_scaffold.label_f(f) != 2) continue;
            for (const E2& e : m_scaffold.edges_of(m_scaffold.sorted_tri(f))) {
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
bool GrowthOperation2d::near_cut(const E2& e, const Rational& t)
{
    const Vector2d a = m_scaffold.position(e[0]);
    const Vector2d x = a + t.to_double() * (m_scaffold.position(e[1]) - a);
    return m_cut_points.has_near(grow_exact::lift(x));
}

// In passes: each lists the edges to cut when it starts, and cuts every one still in the mesh. The
// give-up cuts are looked for at the vertices of the root cuts too, and the cuts end, as in 3D.
bool GrowthOperation2d::cut_star(const size_t s)
{
    const bool give_up = beyond(s);
    std::vector<size_t> vs{s}; // and the vertices of the root cuts
    for (bool cut = false;; cut = true) {
        std::vector<E2> es;
        for (const size_t f : m_scaffold.fids_at(s)) {
            if (!m_scaffold.allowed_f(f)) continue;
            for (const E2& e : m_scaffold.edges_of(m_scaffold.sorted_tri(f))) {
                const CutRule rule = edge_rule(e, false);
                if (rule == CutRule::Root || (rule == CutRule::Rise && !near_cut(e, cut_at(e))))
                    es.push_back(e);
            }
        }
        std::vector<std::pair<E2, Rational>> between;
        if (give_up) between = give_up_cuts(vs);
        std::erase_if(between, [&](const auto& x) { return near_cut(x.first, x.second); });
        if (es.empty() && between.empty()) return cut;
        vector_unique(es);
        for (const E2& e : es) { // a cut of this pass may be near by now
            if (m_scaffold.fids_at(e).empty()) continue;
            const bool root = edge_rule(e, false) == CutRule::Root;
            if (!root && near_cut(e, cut_at(e))) continue;
            const size_t m = cut_edge(e);
            if (root)
                vs.push_back(m);
            else
                m_cut_points.push_back(grow_exact::lift(m_scaffold.position(m)));
        }
        for (const auto& [e, t] : between) {
            if (m_scaffold.fids_at(e).empty() || near_cut(e, t)) continue;
            const size_t m = m_scaffold.split_edge(e, t);
            m_cut_points.push_back(grow_exact::lift(m_scaffold.position(m)));
        }
    }
}

// As in 3D.
std::optional<Rational> GrowthOperation2d::start_cut_at(const E2& e)
{
    const bool contact = f_at(e[0]).contact || f_at(e[1]).contact;
    return cut_beyond(e, contact ? m_I0.between_tol(m_cp) : m_cp.tau);
}

std::optional<Rational> GrowthOperation2d::cut_beyond(const E2& e, const Rational& tol)
{
    const Rational bound = m_cp.delta + tol;
    const double len =
        m_I0.lipschitz() * (m_scaffold.position(e[0]) - m_scaffold.position(e[1])).norm();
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

void GrowthOperation2d::start_cut()
{
    std::vector<E2> es = m_scaffold.all_edges();
    std::sort(es.begin(), es.end());
    // far: no face of I is within c >= delta + tau of the vertex, so it is beyond, and its exact f
    // need not be read. Not with a forbidden set: start_cut_beside_forbidden() has read f at most
    // of them. to_double() cuts off less than 2.3e-16 of c.
    std::vector<char> is_far(m_mesh.vert_capacity(), 0); // not `far`: <windows.h> defines it empty
    const double c = (m_cp.delta + m_cp.tau).to_double() * (1 + 1e-15);
    for (const size_t v : m_scaffold.all_vids())
        is_far[v] =
            !m_I0.has_forbidden() &&
            m_I0.faces_within({grow_exact::lift(m_mesh.m_vertex_attribute[v].pos())}, c).empty();
    for (const E2& e : es) {
        if (is_far[e[0]] || is_far[e[1]] || m_scaffold.inO_e(e) || beyond(e[0]) || beyond(e[1]))
            continue;
        if (!m_no_start_cut.insert({e[0], e[1]}).second) continue;
        const auto x = start_cut_at(e);
        if (!x) continue;
        m_no_start_cut.erase({e[0], e[1]});
        m_scaffold.split_edge(e, *x);
    }
}

void GrowthOperation2d::start_cut_beside_forbidden()
{
    std::vector<E2> es = m_scaffold.all_edges();
    std::sort(es.begin(), es.end());
    for (const E2& e : es) {
        if (m_scaffold.inO_e(e) || !beyond(e[0]) || !beyond(e[1])) continue;
        if (!m_no_start_cut.insert({e[0], e[1]}).second) continue;
        const auto x = grow_exact::forbidden_dip_on_edge(m_I0, f_at(e[0]).p, f_at(e[1]).p, m_cp);
        if (!x) continue;
        m_no_start_cut.erase({e[0], e[1]});
        m_scaffold.split_edge(e, x->t);
    }
}

// At the nearest point of an edge nearer than `spacing` to the crossing, else at the crossing, by
// two edge splits; none with a vertex that near.
void GrowthOperation2d::cut_level_set_crossings()
{
    const double spacing = crossing_spacing(m_tau, m_l);
    std::vector<Vector2d> crossings;
    for (const size_t f : m_scaffold.all_fids()) {
        if (m_scaffold.inO_f(f) || !m_scaffold.allowed_f(f)) continue;
        const F3 q = m_mesh.oriented_tri_vids(f);
        const std::array<Vector3d, 3> p{
            {grow_exact::lift(m_scaffold.position(q[0])),
             grow_exact::lift(m_scaffold.position(q[1])),
             grow_exact::lift(m_scaffold.position(q[2]))}};
        if (std::any_of(p.begin(), p.end(), [&](const Vector3d& x) {
                return m_I0.on_crossing(x, m_delta, spacing);
            }))
            continue;
        if (m_no_start_cut.count({q[0], q[1], q[2]})) continue;
        if (const auto w = m_I0.crossing(p, m_delta, crossing_accuracy * m_tau))
            crossings.push_back(
                (*w)[0] * m_scaffold.position(q[0]) + (*w)[1] * m_scaffold.position(q[1]) +
                (*w)[2] * m_scaffold.position(q[2]));
        else
            m_no_start_cut.insert({q[0], q[1], q[2]});
    }
    for (const Vector2d& x : crossings) {
        const auto [q, w] =
            m_scaffold.triangles_at({x})[0]; // the splits before may have cut its triangle
        if (std::any_of(q.begin(), q.end(), [&](const size_t v) {
                return (x - m_scaffold.position(v)).norm() < spacing;
            }))
            continue;
        bool on_edge = false;
        size_t k = 0; // the vertex whose line through x cuts its opposite edge nearest its middle
        double from_middle = 2, t = 0; // how near, and where
        for (size_t i = 0; i < 3 && !on_edge; ++i) {
            const size_t i1 = (i + 1) % 3, i2 = (i + 2) % 3;
            const Vector2d a = m_scaffold.position(q[i1]), u = m_scaffold.position(q[i2]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (s > 0 && s < 1 && (a + s * u - x).norm() < spacing) {
                m_scaffold.split_edge({{q[i1], q[i2]}}, Rational(s));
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
        const size_t m = m_scaffold.split_edge({{q[(k + 1) % 3], q[(k + 2) % 3]}}, Rational(t));
        m_scaffold.split_edge({{q[k], m}}, Rational(1 - w[k]));
    }
}

std::optional<std::vector<size_t>> GrowthOperation2d::beyond_in_star(const size_t s)
{
    if (!m_I0.has_forbidden()) return std::nullopt;
    std::vector<size_t> vs = m_scaffold.link(s);
    vs.push_back(s);
    std::erase_if(vs, [&](const size_t v) { return !beyond(v); });
    std::sort(vs.begin(), vs.end());
    return vs;
}

void GrowthOperation2d::add_forbidden_level_set()
{
    std::set<E2> es;
    std::set<size_t> vs;
    for (const size_t f : m_scaffold.all_fids()) {
        if (!m_scaffold.allowed_f(f)) continue;
        const F3 q = m_scaffold.sorted_tri(f);
        for (const E2& e : m_scaffold.edges_of(q))
            if (!m_scaffold.allowed_e(e)) es.insert(e);
        for (const size_t v : q)
            if (!m_scaffold.allowed_v(v)) vs.insert(v);
    }
    std::vector<grow_exact::ForbiddenSimplex> W; // with whether it is in I
    for (const E2& e : es) W.push_back({{e[0], e[1]}, m_scaffold.label_e(e) == 1});
    for (const size_t v : vs) W.push_back({{v}, m_scaffold.label_v(v) == 1});
    if (W.empty()) return;
    m_I0.add_forbidden(
        W,
        [&](const size_t v) { return grow_exact::lift(m_mesh.m_vertex_attribute[v].pos()); },
        [&](const size_t v) { return m_scaffold.label_v(v) == 1; },
        m_l,
        m_cp);
    logger().info(
        "\t[grow] a forbidden set: the front keeps the distance l from it, and its max_tol there "
        "is {:.3g}",
        m_I0.between_tol(m_cp).to_double());
    // a copy, as in 3D
    m_mesh.m_t_ops_grow_toward_forbidden = [i = m_I0](const Vector2d& x, Vector2d& g) {
        Vector3d h = grow_exact::lift(g);
        i.toward_forbidden(grow_exact::lift(x), h);
        g = h.head<2>();
    };
}

Key GrowthOperation2d::key(const size_t v)
{
    return Key{f_at(v).f2, v};
}

double GrowthOperation2d::distance_off_e(const E2& e)
{
    if (!past_max_tol(edge_rule(e))) return 0.;
    double d = rise_or_dip(e, true) ? farthest_point(e).first : 0.;
    if (const OptionalCut& dip = rise_or_dip(e, false))
        d = std::max(d, std::abs(dist_at(to_double(dip->point).head<2>()) - m_delta));
    return d;
}

double GrowthOperation2d::dist(const size_t v)
{
    return dist_at(m_scaffold.position(v));
}

double GrowthOperation2d::dist_at(const Vector2d& x)
{
    if (m_I0.has_forbidden()) return m_I0.value(grow_exact::lift(x));
    double d = std::numeric_limits<double>::infinity();
    for (const auto& part : m_exact_distances) d = std::min(d, part->distance(x));
    return d;
}

grow_exact::InputComplex GrowthOperation2d::input_complex()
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
        if (m_scaffold.label_f(t.fid(m_mesh)) == 1) add(m_mesh.oriented_tri_vids(t));
    for (const Tuple& t : m_mesh.get_edges())
        if (m_mesh.m_edge_extra[t.eid(m_mesh)].label == 1)
            add(E2{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}});
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.label_v(v) == 1) add(std::array<size_t, 1>{{v}});
    return grow_exact::InputComplex(V, S);
}

const GrowthOperation2d::VertexF& GrowthOperation2d::f_at(const size_t v)
{
    if (v >= m_f_memo.size()) m_f_memo.resize(v + 1);
    VertexF& m = m_f_memo[v];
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
        m.id = ++m_f_ids;
        m.p = grow_exact::lift(at.pos());
        m.f2 = m_I0.sq_dist(m.p);
        m.side = grow_exact::side(m.f2, m_cp);
        m.contact = m_scaffold.label_v(v) == 1 && m_I0.on_touching_part(m.p);
    }
    return m;
}

bool GrowthOperation2d::beyond(const size_t v)
{
    return f_at(v).side == grow_exact::Side::Beyond;
}

bool GrowthOperation2d::fixed_input_vertex(const size_t v)
{
    return m_I0.has_forbidden() && m_scaffold.label_v(v) == 1 && beyond(v);
}

bool GrowthOperation2d::off_level_set(const size_t v)
{
    if (!m_scaffold.inO_v(v) || f_at(v).side == grow_exact::Side::OnLevelSet ||
        fixed_input_vertex(v))
        return false;
    const std::vector<size_t> fs = m_scaffold.fids_at(v);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !m_scaffold.inO_f(f); });
}

bool GrowthOperation2d::place_on_level_set(const size_t v)
{
    if (f_at(v).side == grow_exact::Side::OnLevelSet) return false;
    if (m_scaffold.label_v(v) == 1 || m_mesh.vertex_is_on_region(v)) return false;
    const std::vector<E2> es = m_scaffold.front_edges_at({v});
    std::vector<size_t> vs{v}; // the angles of the front that change with v
    for (const E2& e : es) vs.push_back(e[0] == v ? e[1] : e[0]);
    const std::set<size_t> folds = m_scaffold.folds_among(vs);
    const std::vector<size_t> fs = m_scaffold.fids_at(v);

    VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    const VertexAttributes middle = at;
    const Vector2d x = m_scaffold.position(v);
    const Vector2d g = m_I0.gradient(grow_exact::lift(x)).head<2>();
    at.m_posf = x + (m_delta - dist_at(x)) / g.norm() * g;
    at.set_pos_to_posf();
    at.m_is_rounded = true;

    bool ok = f_at(v).side == grow_exact::Side::OnLevelSet;
    for (const size_t f : fs) ok = ok && !m_mesh.is_inverted(m_mesh.tuple_from_tri(f));
    ok = ok && set_includes(folds, m_scaffold.folds_among(vs));
    for (const E2& e : es) ok = ok && !past_max_tol(edge_rule(e));
    if (!ok) {
        at = middle;
        return false;
    }
    for (const size_t f : fs) m_mesh.m_face_attribute[f].m_quality = m_mesh.get_quality(f);
    return true;
}

bool GrowthOperation2d::move_allowed(const size_t v, const Vector2d& from, const Vector2d& to)
{
    if (!m_scaffold.inO_v(v)) return true;
    const Rational q = m_I0.sq_dist(to_rational(to));
    switch (grow_exact::side(q, m_cp)) {
    case grow_exact::Side::Beyond: return q <= m_I0.sq_dist(to_rational(from));
    case grow_exact::Side::Inside:
        return m_scaffold.label_v(v) == 1 || !m_scaffold.on_front(v) ||
               q >= m_I0.sq_dist(to_rational(from));
    default: return true;
    }
}

} // namespace wmtk::components::topological_offset
