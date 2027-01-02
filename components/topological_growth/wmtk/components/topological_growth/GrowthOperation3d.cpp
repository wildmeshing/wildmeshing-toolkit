// The cut rules and the growth operation on tet meshes. The 2D twin is GrowthOperation2d.cpp.
#include "GrowthOperation3d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace wmtk::components::topological_growth {

GrowthOperation3d::GrowthOperation3d(GrowthMesh3d& mesh, GrowthScaffold3d& scaffold)
    : m_mesh(mesh)
    , m_scaffold(scaffold)
    , m_l(mesh.m_offset_params.min_edge_length)
    , m_delta(mesh.m_offset_params.target_distance)
    , m_tau(mesh.m_offset_params.front_conv)
    , m_cp{Rational(m_delta), Rational(m_tau), Rational(mesh.m_offset_params.max_tol)}
    , m_I0(input_complex())
{
    add_forbidden_level_set();
}

void GrowthOperation3d::cut_before_pass()
{
    if (m_I0.has_forbidden()) {
        start_cut_beside_forbidden();
        cut_level_set_crossings();
    }
    start_cut();
}

double GrowthOperation3d::distance_off(const size_t v)
{
    return std::abs(dist(v) - m_delta);
}

bool GrowthOperation3d::reaches_beyond(const E2& e)
{
    return grow_exact::edge_reaches(m_I0, f_at(e[0]).p, f_at(e[1]).p, m_cp.delta + m_cp.tau)
        .has_value();
}

std::vector<size_t> GrowthOperation3d::cells_to_relabel(const size_t s, const bool claim)
{
    std::vector<size_t> T;
    for (const size_t t : m_scaffold.cells_at(s)) {
        const T4 q = m_scaffold.sorted_cell(t);
        const bool changes =
            claim ? !m_scaffold.inO_cell(t) &&
                        std::none_of(q.begin(), q.end(), [&](const size_t v) { return beyond(v); })
                  : m_scaffold.label_cell(t) == 2;
        if (changes && m_scaffold.claimable(s, t)) T.push_back(t);
    }
    return T;
}

GrowthOperation3d::EdgeMemo& GrowthOperation3d::cuts_of(const E2& e)
{
    const E2 ids{{f_at(e[0]).id, f_at(e[1]).id}};
    const auto it = m_edge_cut_memo.find(ids); // which several threads may call at once
    return it != m_edge_cut_memo.end() ? it->second : m_edge_cut_memo[ids];
}

GrowthOperation3d::TriangleCuts& GrowthOperation3d::cuts_of(const F3& f)
{
    const F3 ids{{f_at(f[0]).id, f_at(f[1]).id, f_at(f[2]).id}};
    const auto it = m_triangle_cut_memo.find(ids);
    return it != m_triangle_cut_memo.end() ? it->second : m_triangle_cut_memo[ids];
}

// Each simplex by one thread, which writes only its own answers (no two vertices share a position,
// as no tet is inverted); the edges before the triangles, which read the edges' answers.
void GrowthOperation3d::read_ahead(std::vector<E2> es, std::vector<F3> fs, const bool dip)
{
    if (m_mesh.NUM_THREADS <= 1) return;
    std::vector<size_t> vs;
    for (const E2& e : es) vs.insert(vs.end(), e.begin(), e.end());
    vector_unique(vs);
    read_f(vs);
    vector_unique(es);
    vector_unique(fs);
    std::erase_if(es, [&](const E2& e) {
        const EdgeMemo& x = cuts_of(e);
        return (x.at || x.cut[0]) && (x.cut[1] || !dip);
    });
    std::erase_if(fs, [&](const F3& f) {
        const TriangleCuts& x = cuts_of(f);
        return x[0] && (*x[0] || x[1] || !dip);
    });
    m_mesh.diagnostic_parallel_for(es.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i) {
            if (edge_rule(es[i], dip) != CutRule::None) cuts_of(es[i]).at = cut_at(es[i]);
            if (dip) rise_or_dip(es[i], false);
        }
    });
    m_mesh.diagnostic_parallel_for(fs.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i)
            if (!rise_or_dip(fs[i], true) && dip) rise_or_dip(fs[i], false);
    });
}

void GrowthOperation3d::read_ahead(const std::vector<size_t>& ts)
{
    if (m_mesh.NUM_THREADS <= 1) return;
    std::vector<size_t> vs;
    for (const size_t t : ts)
        for (const size_t v : m_mesh.oriented_tet_vids(t)) vs.push_back(v);
    vector_unique(vs);
    read_f(vs);
    std::vector<E2> es;
    std::vector<F3> fs;
    for (const size_t t : ts) {
        const T4 q = m_scaffold.sorted_cell(t);
        if (!m_scaffold.allowed_cell(t) || m_not_cut_memo.count(ids_of(q))) continue;
        for (const E2& e : m_scaffold.edges_of(q)) es.push_back(e);
        for (const F3& f : m_scaffold.facets_of(q)) fs.push_back(f);
    }
    read_ahead(std::move(es), std::move(fs), false);
}

void GrowthOperation3d::read_ahead_of_pass()
{
    std::vector<size_t> ts = m_scaffold.all_cells();
    std::erase_if(ts, [&](const size_t t) {
        const T4 q = m_mesh.oriented_tet_vids(t);
        return !m_scaffold.allowed_cell(t) || std::none_of(q.begin(), q.end(), [&](const size_t v) {
            return f_is_read(v) && f_at(v).side == grow_exact::Side::Inside;
        });
    });
    read_ahead(ts);
}

GrowthScaffold3d::Front GrowthOperation3d::front_simplices(const std::vector<size_t>& vs)
{
    GrowthScaffold3d::Front front = m_scaffold.front_simplices(vs);
    read_ahead(front.first, front.second, true);
    return front;
}

const OptionalCut& GrowthOperation3d::rise_or_dip(const E2& e, const bool rise)
{
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    std::optional<OptionalCut>& x = cuts_of(e).cut[rise ? 0 : 1];
    if (!x)
        x = rise ? grow_exact::rise_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp)
                 : grow_exact::dip_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp);
    return *x;
}

const OptionalCut& GrowthOperation3d::root_cut_at_contact(const E2& e)
{
    static const OptionalCut none;
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    if (a.contact == b.contact || (a.contact ? b : a).side != grow_exact::Side::Beyond) return none;
    std::optional<OptionalCut>& x = cuts_of(e).cut[2];
    if (!x) {
        const VertexF &from = a.contact ? a : b, &to = a.contact ? b : a;
        x = grow_exact::root_from_contact(m_I0, from.p, to.p, to.f2, m_cp);
        if (*x && b.contact) (*x)->t = Rational(1) - (*x)->t;
    }
    return *x;
}

CutRule GrowthOperation3d::edge_rule(const E2& e, const bool dip)
{
    const grow_exact::Side a = f_at(e[0]).side, b = f_at(e[1]).side;
    if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet)
        return CutRule::Root;
    if (root_cut_at_contact(e)) return CutRule::Root;
    return rise_or_dip(e, true)           ? CutRule::Rise
           : dip && rise_or_dip(e, false) ? CutRule::Dip
                                          : CutRule::None;
}

const GrowthOperation3d::OptionalPoint& GrowthOperation3d::rise_or_dip(const F3& f, const bool rise)
{
    std::optional<OptionalPoint>& x = cuts_of(f)[rise ? 0 : 1];
    if (x) return *x;
    const VertexF &a = f_at(f[0]), &b = f_at(f[1]), &c = f_at(f[2]);
    // no vertex on the side `bad`, and no edge that the same rule cuts
    const grow_exact::Side bad = rise ? grow_exact::Side::Beyond : grow_exact::Side::Inside;
    bool open = a.side != bad && b.side != bad && c.side != bad;
    for (const E2& e : m_scaffold.edges_of(f)) open = open && !rise_or_dip(e, rise);
    const auto rule = rise ? grow_exact::rise_on_triangle : grow_exact::dip_on_triangle;
    x = open ? rule(m_I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, m_cp) : std::nullopt;
    return *x;
}

const GrowthOperation3d::OptionalPoint& GrowthOperation3d::triangle_cut(const F3& f)
{
    const OptionalPoint& x = rise_or_dip(f, true);
    return x ? x : rise_or_dip(f, false);
}

std::pair<double, double> GrowthOperation3d::farthest_point(const E2& e)
{
    std::optional<std::pair<double, double>>& x = cuts_of(e).farthest;
    if (!x) x = find_farthest_point(e);
    return *x;
}

std::pair<double, double> GrowthOperation3d::find_farthest_point(const E2& e)
{
    const Vector3d a = m_scaffold.position(e[0]), u = m_scaffold.position(e[1]) - a;
    return grow_exact::farthest_on_edge(
        [&](const double t) { return dist_at(a + t * u) - m_delta; },
        m_I0.lipschitz() * u.norm(),
        farthest_point_accuracy * m_tau);
}

// The root nearest to the inside end: from a farther one, on an edge across two parts of I, the
// next claim would jump the gap between them.
Rational GrowthOperation3d::find_cut_at(const E2& e)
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

Rational GrowthOperation3d::cut_at(const E2& e)
{
    std::optional<Rational>& t = cuts_of(e).at;
    if (!t) t = find_cut_at(e);
    return *t;
}

size_t GrowthOperation3d::cut(const E2& e)
{
    return m_scaffold.split_edge(e, cut_at(e));
}

size_t GrowthOperation3d::cut(const F3& f)
{
    return m_scaffold.split_face(f, *triangle_cut(f));
}

// O gives up only tets with a beyond vertex: without these cuts, one whose edge runs beyond the
// level set stays as a sliver. Not between two ends on it: that is a chord, judged by max_tol.
std::vector<std::pair<E2, Rational>> GrowthOperation3d::give_up_cuts(const std::vector<size_t>& vs)
{
    std::vector<E2> es;
    for (const size_t v : vs)
        for (const size_t t : m_scaffold.cells_at(v)) {
            if (m_scaffold.label_cell(t) != 2) continue;
            for (const E2& e : m_scaffold.edges_of(m_scaffold.sorted_cell(t))) {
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

bool GrowthOperation3d::near_cut(const E2& e, const Rational& t)
{
    const Vector3d a = m_scaffold.position(e[0]);
    return m_cut_points.has_near(a + t.to_double() * (m_scaffold.position(e[1]) - a));
}

bool GrowthOperation3d::near_cut(const E2& e)
{
    return near_cut(e, cut_at(e));
}

bool GrowthOperation3d::near_cut(const F3& f)
{
    return m_cut_points.has_near(to_double(*triangle_cut(f)));
}

// In passes, each cutting all it listed that is still in the mesh, even what an earlier cut took
// from s: else a triangle is cut smaller at one point without end. Give-up cuts are looked for at
// root cut vertices too: a root cut takes the beyond vertex from tets not at s, which no later
// operation reads. The spacing l to earlier rise and give-up cuts (not to every vertex) makes the
// cuts of a pass or trial end. A trial kept with its vertex unreachable() can come again; only
// max_taken_per_vertex ends that.
bool GrowthOperation3d::cut_star(const size_t s)
{
    const bool give_up = beyond(s);
    std::vector<size_t> vs{s}; // and the vertices of the root cuts
    for (bool has_cut = false;; has_cut = true) {
        const std::vector<size_t> ts = m_scaffold.cells_at(s);
        read_ahead(ts);
        std::vector<E2> es;
        std::vector<F3> fs;
        for (const size_t t : ts) {
            const T4 q = m_scaffold.sorted_cell(t), ids = ids_of(q);
            if (!m_scaffold.allowed_cell(t) || m_not_cut_memo.count(ids)) continue;
            bool none = true; // no rule applies
            for (const E2& e : m_scaffold.edges_of(q)) {
                const CutRule rule = edge_rule(e, false);
                none = none && rule == CutRule::None;
                if (rule == CutRule::Root || (rule == CutRule::Rise && !near_cut(e)))
                    es.push_back(e);
            }
            for (const F3& f : m_scaffold.facets_of(q)) {
                if (!rise_or_dip(f, true)) continue;
                none = false;
                if (!near_cut(f)) fs.push_back(f);
            }
            if (none) m_not_cut_memo.insert(ids);
        }
        std::vector<std::pair<E2, Rational>> between;
        if (give_up) between = give_up_cuts(vs);
        std::erase_if(between, [&](const auto& x) { return near_cut(x.first, x.second); });
        if (es.empty() && fs.empty() && between.empty()) return has_cut;
        vector_unique(es);
        vector_unique(fs);
        for (const E2& e : es) { // a cut of this pass may be near by now
            if (m_scaffold.cells_at(e).empty()) continue;
            const bool root = edge_rule(e, false) == CutRule::Root;
            if (!root && near_cut(e)) continue;
            const size_t m = cut(e);
            if (root)
                vs.push_back(m);
            else
                m_cut_points.push_back(m_scaffold.position(m));
        }
        for (const F3& f : fs)
            if (!m_scaffold.cells_at(f).empty() && !near_cut(f))
                m_cut_points.push_back(m_scaffold.position(cut(f)));
        for (const auto& [e, t] : between)
            if (!m_scaffold.cells_at(e).empty() && !near_cut(e, t))
                m_cut_points.push_back(m_scaffold.position(m_scaffold.split_edge(e, t)));
    }
}

// At a contact with the forbidden set the front may be between_tol() past the level set: a nearer
// cut only makes cells smaller than l. Elsewhere tau, or a claim could jump a gap of the front.
std::optional<Rational> GrowthOperation3d::start_cut_at(const E2& e)
{
    const bool contact = f_at(e[0]).contact || f_at(e[1]).contact;
    return cut_beyond(e, contact ? m_I0.between_tol(m_cp) : m_cp.tau);
}

std::optional<Rational> GrowthOperation3d::cut_beyond(const E2& e, const Rational& tol)
{
    const Rational bound = m_cp.delta + tol;
    const double len =
        m_I0.lipschitz() * (m_scaffold.position(e[0]) - m_scaffold.position(e[1])).norm();
    if (0.5 * (dist(e[0]) + dist(e[1]) + len) < m_delta) return {}; // f <= that on e
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    const auto t = grow_exact::edge_reaches(m_I0, a.p, b.p, bound);
    if (!t) return {};
    // the farthest point from I, or t if that one is not past the bound
    for (const Rational& x : {Rational(find_farthest_point(e).second), *t})
        if (Rational(0) < x && x < Rational(1) &&
            grow_exact::f_gt(m_I0.sq_dist(Vector3r(a.p + (b.p - a.p) * x)), bound))
            return x;
    return {};
}

std::optional<Rational> GrowthOperation3d::forbidden_start_cut_at(const E2& e)
{
    const auto x = grow_exact::forbidden_dip_on_edge(m_I0, f_at(e[0]).p, f_at(e[1]).p, m_cp);
    return x ? std::optional(x->t) : std::nullopt;
}

// A split changes no other edge of es, so all the answers can be read before the first one.
void GrowthOperation3d::start_cuts(
    std::vector<E2> es,
    std::optional<Rational> (GrowthOperation3d::* const at)(const E2&))
{
    std::erase_if(es, [&](const E2& e) { return m_no_start_cut.count({e[0], e[1]}) > 0; });
    std::sort(es.begin(), es.end());
    std::vector<std::optional<Rational>> cuts(es.size());
    m_mesh.diagnostic_parallel_for(es.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i) cuts[i] = (this->*at)(es[i]);
    });
    for (size_t i = 0; i < es.size(); ++i)
        if (cuts[i])
            m_scaffold.split_edge(es[i], *cuts[i]);
        else
            m_no_start_cut.insert({es[i][0], es[i][1]});
}

void GrowthOperation3d::start_cut()
{
    // far: no face of I within c >= delta + tau, so beyond without an exact f. Not with a forbidden
    // set: start_cut_beside_forbidden() has read f. 1e-15: to_double() cuts off < 2.3e-16 of c.
    std::vector<size_t> vs = m_scaffold.all_vids();
    std::vector<char> is_far(m_mesh.vert_capacity(), 0); // not `far`: <windows.h> defines it empty
    const double c = (m_cp.delta + m_cp.tau).to_double() * (1 + 1e-15);
    m_mesh.diagnostic_parallel_for(
        m_I0.has_forbidden() ? 0 : vs.size(),
        GrowthMesh3d::kDiagnosticChunk,
        [&](const size_t begin, const size_t end) {
            for (size_t i = begin; i < end; ++i)
                is_far[vs[i]] =
                    m_I0.faces_within({m_mesh.m_vertex_attribute[vs[i]].pos()}, c).empty();
        });
    std::erase_if(vs, [&](const size_t v) { return is_far[v] != 0; });
    read_f(vs);
    std::vector<E2> es = m_scaffold.all_edges();
    std::erase_if(es, [&](const E2& e) {
        return is_far[e[0]] || is_far[e[1]] || m_scaffold.inO_e(e) || beyond(e[0]) || beyond(e[1]);
    });
    start_cuts(std::move(es), &GrowthOperation3d::start_cut_at);
}

void GrowthOperation3d::start_cut_beside_forbidden()
{
    read_f(m_scaffold.all_vids());
    std::vector<E2> es = m_scaffold.all_edges();
    std::erase_if(es, [&](const E2& e) {
        return m_scaffold.inO_e(e) || !beyond(e[0]) || !beyond(e[1]);
    });
    start_cuts(std::move(es), &GrowthOperation3d::forbidden_start_cut_at);
}

// One cut per triangle of an allowed tet off O: at the nearest point of an edge nearer than
// `spacing` to the crossing, and none with a vertex that near.
void GrowthOperation3d::cut_level_set_crossings()
{
    const double spacing = crossing_spacing(m_tau, m_l);
    std::vector<F3> fs;
    for (const size_t t : m_scaffold.all_cells())
        if (m_scaffold.allowed_cell(t))
            for (const F3& f : m_scaffold.facets_of(m_scaffold.sorted_cell(t))) fs.push_back(f);
    vector_unique(fs);
    const std::vector<size_t> vs = m_scaffold.all_vids();
    std::vector<char> on_crossing(m_mesh.vert_capacity(), 0);
    m_mesh.diagnostic_parallel_for(vs.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i)
            on_crossing[vs[i]] = m_I0.on_crossing(m_scaffold.position(vs[i]), m_delta, spacing);
    });
    std::erase_if(fs, [&](const F3& f) {
        return on_crossing[f[0]] || on_crossing[f[1]] || on_crossing[f[2]] || m_scaffold.inO_f(f) ||
               m_no_start_cut.count({f[0], f[1], f[2]}) > 0;
    });
    // A split takes faces of fs away but changes none, so all the crossings can be read first.
    std::vector<std::optional<Vector3d>> ws(fs.size());
    m_mesh.diagnostic_parallel_for(fs.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i)
            ws[i] = m_I0.crossing(
                {{m_scaffold.position(fs[i][0]),
                  m_scaffold.position(fs[i][1]),
                  m_scaffold.position(fs[i][2])}},
                m_delta,
                crossing_accuracy * m_tau);
    });
    for (size_t i = 0; i < fs.size(); ++i) {
        const F3& f = fs[i];
        const auto& w = ws[i];
        if (m_scaffold.cells_at(f).empty()) continue;
        const std::array<Vector3d, 3> p{
            {m_scaffold.position(f[0]), m_scaffold.position(f[1]), m_scaffold.position(f[2])}};
        const Vector3d x =
            w ? Vector3d((*w)[0] * p[0] + (*w)[1] * p[1] + (*w)[2] * p[2]) : Vector3d();
        if (!w || std::any_of(p.begin(), p.end(), [&](const Vector3d& y) {
                return (x - y).norm() < spacing;
            })) {
            m_no_start_cut.insert({f[0], f[1], f[2]});
            continue;
        }
        bool on_edge = false;
        for (const E2& e : m_scaffold.edges_of(f)) {
            const Vector3d a = m_scaffold.position(e[0]), u = m_scaffold.position(e[1]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (on_edge || !(s > 0 && s < 1 && (a + s * u - x).norm() < spacing)) continue;
            m_scaffold.split_edge(e, Rational(s));
            on_edge = true;
        }
        if (on_edge) continue;
        const Vector3r &a = f_at(f[0]).p, &b = f_at(f[1]).p, &c = f_at(f[2]).p;
        m_scaffold.split_face(f, a + (b - a) * Rational((*w)[1]) + (c - a) * Rational((*w)[2]));
    }
}

std::optional<std::vector<size_t>> GrowthOperation3d::beyond_in_star(const size_t s)
{
    if (!m_I0.has_forbidden()) return std::nullopt;
    std::vector<size_t> vs;
    for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(s))
        for (const size_t v : m_scaffold.sorted_cell(t))
            if (beyond(v)) vs.push_back(v);
    vector_unique(vs);
    return vs;
}

void GrowthOperation3d::add_forbidden_level_set()
{
    std::set<F3> fs;
    std::set<E2> es;
    std::set<size_t> vs;
    for (const size_t t : m_scaffold.all_cells()) {
        if (!m_scaffold.allowed_cell(t)) continue;
        const T4 q = m_scaffold.sorted_cell(t);
        for (const F3& f : m_scaffold.facets_of(q))
            if (!m_scaffold.allowed_facet(f)) fs.insert(f);
        for (const E2& e : m_scaffold.edges_of(q))
            if (!m_scaffold.allowed_e(e)) es.insert(e);
        for (const size_t v : q)
            if (!m_scaffold.allowed_v(v)) vs.insert(v);
    }
    std::vector<grow_exact::ForbiddenSimplex> W; // with whether it is in I
    for (const F3& f : fs) W.push_back({{f[0], f[1], f[2]}, m_scaffold.label_f(f) == 1});
    for (const E2& e : es) W.push_back({{e[0], e[1]}, m_scaffold.label_e(e) == 1});
    for (const size_t v : vs) W.push_back({{v}, m_scaffold.label_v(v) == 1});
    if (W.empty()) return;
    m_I0.add_forbidden(
        W,
        [&](const size_t v) { return m_mesh.m_vertex_attribute[v].pos(); },
        [&](const size_t v) { return m_scaffold.label_v(v) == 1; },
        m_l,
        m_cp);
    logger().info(
        "\t[grow] a forbidden set: the front keeps the distance l from it, and its max_tol there "
        "is {:.3g}",
        m_I0.between_tol(m_cp).to_double());
}

void GrowthOperation3d::forget_gone()
{
    std::vector<char> kept(m_f_ids + 1, 0); // by the id of f_at()
    for (const size_t v : m_scaffold.all_vids())
        if (v < m_f_memo.size()) kept[m_f_memo[v].id] = 1;
    const auto gone = [&](const auto& ids) {
        return std::any_of(ids.begin(), ids.end(), [&](const size_t i) { return !kept[i]; });
    };
    std::erase_if(m_position_memo, [&](const auto& x) { return !kept[x.second.id]; });
    std::erase_if(m_edge_cut_memo, [&](const auto& x) { return gone(x.first); });
    std::erase_if(m_triangle_cut_memo, [&](const auto& x) { return gone(x.first); });
    std::erase_if(m_not_cut_memo, gone);
}

Key GrowthOperation3d::key(const size_t v)
{
    return Key{f_at(v).f2, v};
}

double GrowthOperation3d::distance_off(const E2& e)
{
    if (!past_max_tol(edge_rule(e))) return 0.;
    double d = rise_or_dip(e, true) ? farthest_point(e).first : 0.;
    if (const OptionalCut& dip = rise_or_dip(e, false))
        d = std::max(d, std::abs(dist_at(to_double(dip->point)) - m_delta));
    return d;
}

double GrowthOperation3d::distance_off(const F3& f)
{
    const OptionalPoint& cut = triangle_cut(f);
    if (!cut) return 0.;
    double d = std::abs(dist_at(to_double(*cut)) - m_delta);
    const int n = triangle_grid;
    for (int i = 0; i <= n; ++i)
        for (int j = 0; i + j <= n; ++j) {
            const Vector3d x = (i * m_scaffold.position(f[0]) + j * m_scaffold.position(f[1]) +
                                (n - i - j) * m_scaffold.position(f[2])) /
                               double(n);
            d = std::max(d, std::abs(dist_at(x) - m_delta));
        }
    return d;
}

double GrowthOperation3d::dist(const size_t v)
{
    return dist_at(m_scaffold.position(v));
}

double GrowthOperation3d::dist_at(const Vector3d& x)
{
    return m_I0.has_forbidden() ? m_I0.value(x) : distance_to_inputs(m_mesh.m_inputs, x);
}

Vector3d GrowthOperation3d::gradient(const Vector3d& x) const
{
    Vector3d g = gradient_to_inputs(m_mesh.m_inputs, x);
    m_I0.toward_forbidden(x, g);
    return g;
}

grow_exact::InputComplex GrowthOperation3d::input_complex()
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
        if (m_scaffold.label_cell(t.tid(m_mesh)) == 1) add(m_mesh.oriented_tet_vids(t));
    for (const Tuple& t : m_mesh.get_faces())
        if (m_mesh.m_face_extra[t.fid(m_mesh)].label == 1) add(m_mesh.get_face_vids(t));
    for (const Tuple& t : m_mesh.get_edges())
        if (m_mesh.m_edge_attribute[t.eid(m_mesh)].label == 1)
            add(E2{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}});
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.label_v(v) == 1) add(std::array<size_t, 1>{{v}});
    return grow_exact::InputComplex(std::move(V), S);
}

// Positions stored as doubles are compared as doubles: exact, and no rationals are made.
bool GrowthOperation3d::f_is_read(const size_t v)
{
    if (v >= m_f_memo.size() || m_f_memo[v].id == 0) return false;
    const VertexF& m = m_f_memo[v];
    const VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    if (m.in_d && !at.m_exact.stored()) return at.m_posf == m.pd;
    for (int i = 0; i < 3; ++i)
        if (!at.pos_coord_equals(i, m.p[i])) return false;
    return true;
}

const GrowthOperation3d::VertexF& GrowthOperation3d::f_at(const size_t v, const Rational* const f2)
{
    if (f_is_read(v)) return m_f_memo[v];
    if (v >= m_f_memo.size()) m_f_memo.resize(v + 1);
    VertexF& m = m_f_memo[v];
    const VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    const Vector3r p = at.pos();
    const bool contact = m_scaffold.label_v(v) == 1 && m_I0.on_touching_part(p);
    m.in_d = !at.m_exact.stored();
    m.pd = at.m_posf;
    VertexF* const kept = m.in_d ? &m_position_memo[{{m.pd[0], m.pd[1], m.pd[2]}}] : nullptr;
    if (kept && kept->id != 0 && kept->contact == contact) return m = *kept;
    m.id = ++m_f_ids;
    m.p = p;
    m.f2 = f2 ? *f2 : m_I0.sq_dist(p);
    m.side = grow_exact::side(m.f2, m_cp);
    m.contact = contact;
    if (kept) *kept = m;
    return m;
}

void GrowthOperation3d::read_f(const std::vector<size_t>& vs)
{
    std::vector<std::pair<size_t, Rational>> unread; // with its f^2
    for (const size_t v : vs) {
        if (f_is_read(v)) continue;
        const Vector3d& x = m_scaffold.position(v);
        if (m_position_memo.count({{x[0], x[1], x[2]}}))
            f_at(v);
        else
            unread.push_back({v, Rational()});
    }
    m_mesh.diagnostic_parallel_for(unread.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i)
            unread[i].second = m_I0.sq_dist(m_mesh.m_vertex_attribute[unread[i].first].pos());
    });
    for (const auto& [v, f2] : unread) f_at(v, &f2);
}

bool GrowthOperation3d::beyond(const size_t v)
{
    return f_at(v).side == grow_exact::Side::Beyond;
}

bool GrowthOperation3d::fixed_input_vertex(const size_t v)
{
    return m_I0.has_forbidden() && m_scaffold.label_v(v) == 1 && beyond(v);
}

bool GrowthOperation3d::off_level_set(const size_t v)
{
    if (!m_scaffold.inO_v(v) || f_at(v).side == grow_exact::Side::OnLevelSet ||
        fixed_input_vertex(v))
        return false;
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(v);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) {
        return !m_scaffold.inO_cell(t);
    });
}

std::vector<size_t> GrowthOperation3d::all_off_level_set()
{
    std::vector<size_t> vs = m_scaffold.all_vids();
    std::erase_if(vs, [&](const size_t v) { return !m_scaffold.inO_v(v); });
    read_f(vs);
    std::erase_if(vs, [&](const size_t v) { return !off_level_set(v); });
    return vs;
}

GrowthOperation3d::T4 GrowthOperation3d::ids_of(const T4& t)
{
    return {{f_at(t[0]).id, f_at(t[1]).id, f_at(t[2]).id, f_at(t[3]).id}};
}

bool GrowthOperation3d::place_on_level_set(const size_t v)
{
    if (f_at(v).side == grow_exact::Side::OnLevelSet) return false;
    if (m_scaffold.label_v(v) == 1 || m_mesh.vertex_is_on_region(v)) return false;
    const auto [es, fs] = m_scaffold.front_simplices({v});
    const std::set<E2> folds = m_scaffold.folds_among(es);
    const std::vector<size_t> ts = m_mesh.get_one_ring_tids_for_vertex(v);

    VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    const VertexAttributes middle = at;
    const Vector3d x = m_scaffold.position(v);
    const Vector3d g = m_I0.gradient(x);
    at.m_posf = x + (m_delta - dist_at(x)) / g.norm() * g;
    at.set_pos_to_posf();
    at.m_is_rounded = true;

    bool ok = f_at(v).side == grow_exact::Side::OnLevelSet;
    for (const size_t t : ts) ok = ok && !m_mesh.is_inverted(m_mesh.tuple_from_tet(t));
    ok = ok && set_includes(folds, m_scaffold.folds_among(es));
    for (const E2& e : es) ok = ok && ((e[0] != v && e[1] != v) || !past_max_tol(edge_rule(e)));
    for (const F3& f : fs) ok = ok && !triangle_cut(f);
    if (!ok) {
        at = middle;
        return false;
    }
    for (const size_t t : ts)
        m_mesh.m_tet_attribute[t].m_quality = m_mesh.get_quality(m_mesh.oriented_tet_vids(t));
    return true;
}

bool GrowthOperation3d::move_allowed(const size_t v, const Vector3d& from, const Vector3d& to)
{
    if (!m_scaffold.inO_v(v)) return true;
    const Rational q = m_I0.sq_dist(to_rational(to));
    switch (grow_exact::side(q, m_cp)) {
    case grow_exact::Side::Beyond: return q <= m_I0.sq_dist(to_rational(from));
    case grow_exact::Side::Inside:
        return m_scaffold.label_v(v) == 1 || !m_scaffold.on_front(v) ||
               q >= m_I0.sq_dist(to_rational(from));
    case grow_exact::Side::OnLevelSet:
    default: return true;
    }
}

} // namespace wmtk::components::topological_growth
