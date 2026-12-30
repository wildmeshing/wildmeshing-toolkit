// The cut rules and the offset growth operation on tet meshes. The 2D twin is
// GrowthOperation2d.cpp.
#include "Growth3d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>

namespace wmtk::components::topological_offset {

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
    std::vector<size_t> vs = link(m);
    vs.push_back(m);
    changed_at(vs);
    m_mesh.m_edge_split_mode = EdgeSplitMode::Midpoint;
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
    const auto star = m_mesh.get_one_ring_tets_for_vertex(m_mesh.tuple_from_vertex(m));
    m_mesh.place_split_vertex(m, x, star);
    std::vector<size_t> vs = link(m);
    vs.push_back(m);
    changed_at(vs);
    return m;
}

Growth3d::EdgeMemo& Growth3d::cuts_of(const E2& e)
{
    const E2 ids{{f_at(e[0]).id, f_at(e[1]).id}};
    const auto it = m_edge_cut_memo.find(ids); // which several threads may call at once
    return it != m_edge_cut_memo.end() ? it->second : m_edge_cut_memo[ids];
}

Growth3d::TriangleCuts& Growth3d::cuts_of(const F3& f)
{
    const F3 ids{{f_at(f[0]).id, f_at(f[1]).id, f_at(f[2]).id}};
    const auto it = m_triangle_cut_memo.find(ids);
    return it != m_triangle_cut_memo.end() ? it->second : m_triangle_cut_memo[ids];
}

// An edge is read before the triangles at it, each by one thread, which writes its own answers: no
// two vertices share a position, as no tet is inverted. A triangle asks for the rises and the dips
// of its edges only where they are then read.
void Growth3d::read_ahead(std::vector<E2> es, std::vector<F3> fs, const bool dip)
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

void Growth3d::read_ahead(const std::vector<size_t>& ts)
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
        const T4 q = sorted_tet(t);
        if (!allowed_t(t) || m_not_cut_memo.count(ids_of(q))) continue;
        for (const E2& e : edges_of_tet(q)) es.push_back(e);
        for (const F3& f : faces_of(q)) fs.push_back(f);
    }
    read_ahead(std::move(es), std::move(fs), false);
}

const OptionalCut& Growth3d::rise_or_dip(const E2& e, const bool rise)
{
    const VertexF &a = f_at(e[0]), &b = f_at(e[1]);
    std::optional<OptionalCut>& x = cuts_of(e).cut[rise ? 0 : 1];
    if (!x)
        x = rise ? grow_exact::rise_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp)
                 : grow_exact::dip_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp);
    return *x;
}

const OptionalCut& Growth3d::root_cut_at_contact(const E2& e)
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

CutRule Growth3d::edge_rule(const E2& e, const bool dip)
{
    const grow_exact::Side a = f_at(e[0]).side, b = f_at(e[1]).side;
    if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet)
        return CutRule::Root;
    if (root_cut_at_contact(e)) return CutRule::Root;
    return rise_or_dip(e, true)           ? CutRule::Rise
           : dip && rise_or_dip(e, false) ? CutRule::Dip
                                          : CutRule::None;
}

const Growth3d::OptionalPoint& Growth3d::rise_or_dip(const F3& f, const bool rise)
{
    std::optional<OptionalPoint>& x = cuts_of(f)[rise ? 0 : 1];
    if (x) return *x;
    const VertexF &a = f_at(f[0]), &b = f_at(f[1]), &c = f_at(f[2]);
    // no vertex on the side `bad`, and no edge that the same rule cuts
    const grow_exact::Side bad = rise ? grow_exact::Side::Beyond : grow_exact::Side::Inside;
    bool open = a.side != bad && b.side != bad && c.side != bad;
    for (const E2& e : edges_of_face(f)) open = open && !rise_or_dip(e, rise);
    const auto rule = rise ? grow_exact::rise_on_triangle : grow_exact::dip_on_triangle;
    x = open ? rule(m_I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, m_cp) : std::nullopt;
    return *x;
}

const Growth3d::OptionalPoint& Growth3d::triangle_cut(const F3& f)
{
    const OptionalPoint& x = rise_or_dip(f, true);
    return x ? x : rise_or_dip(f, false);
}

std::pair<double, double> Growth3d::farthest_point(const E2& e)
{
    std::optional<std::pair<double, double>>& x = cuts_of(e).farthest;
    if (!x) x = find_farthest_point(e);
    return *x;
}

std::pair<double, double> Growth3d::find_farthest_point(const E2& e)
{
    const Vector3d a = position(e[0]), u = position(e[1]) - a;
    return grow_exact::farthest_on_edge(
        [&](const double t) { return dist_at(a + t * u) - m_delta; },
        m_I0.lipschitz() * u.norm(),
        farthest_point_accuracy * m_tau);
}

// The root nearest to the inside end: from a farther one, of an edge that crosses two parts of I,
// the next claim would jump the gap between them. The rise at the farthest point, if the rule
// allows that point, else at the rule's own.
Rational Growth3d::find_cut_at(const E2& e)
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

Rational Growth3d::cut_at(const E2& e)
{
    std::optional<Rational>& t = cuts_of(e).at;
    if (!t) t = find_cut_at(e);
    return *t;
}

size_t Growth3d::cut_edge(const E2& e)
{
    return split_edge(e, cut_at(e));
}

size_t Growth3d::cut_triangle(const F3& f)
{
    return split_face(f, *triangle_cut(f));
}

// O gives up only tets with a beyond vertex. One without, whose edge runs beyond the level set
// between its ends, would stay in O as a sliver past the level set. Not between two ends on the
// level set: such an edge can be a chord of the front, which max_tol judges. On a piece of the
// lego-fire model 5 of 5 trials that had brought every front vertex to the level set were undone
// for such a sliver, 14 tau past it. No unit test has one.
std::vector<std::pair<E2, Rational>> Growth3d::give_up_cuts(const std::vector<size_t>& vs)
{
    std::vector<E2> es;
    for (const size_t v : vs)
        for (const size_t t : tids_at(v)) {
            if (label_t(t) != 2) continue;
            for (const E2& e : edges_of_tet(sorted_tet(t))) {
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

bool Growth3d::near_cut(const E2& e, const Rational& t)
{
    const Vector3d a = position(e[0]);
    return m_cut_points.has_near(a + t.to_double() * (position(e[1]) - a));
}

bool Growth3d::near_cut(const E2& e)
{
    return near_cut(e, cut_at(e));
}

bool Growth3d::near_cut(const F3& f)
{
    return m_cut_points.has_near(to_double(*triangle_cut(f)));
}

// In passes: each lists the simplices to cut when it starts, edges first, and cuts every one still
// in the mesh, even one that an earlier cut took away from s: else a triangle was cut smaller at
// one point without end. The give-up cuts are looked for at the vertices of the root cuts too: such
// a cut takes the beyond vertex away from tets that are not at s, and no later operation reads
// them.
//
// The cuts end, here and over the operations of one pass from I or of one trial. The spacing l
// covers just that: the points of the rise and give-up cuts made here in one of them are at least l
// from each other, and a bounded region holds finitely many. A root cut puts a vertex on the level
// set, where no edge needs one, so there are finitely many between two of the others, wherever they
// are. The gap cuts end at l, a max_tol trial has one first cut, and cut_at_new_folds() cuts no
// edge that the trial made. Without the spacing a trial on an input of Thingi10K alternated between
// rise, give-up and root cuts at two places, each nearer to an old vertex than the last, and did
// not end. No other vertex counts: with the spacing to every vertex a mouthguard model at 10 tau
// had not converged when its run was stopped, and with this one it converges. A rise
// left uncut is seen by the max_tol cuts and the exit test, if it is on the front.
//
// The trials of a round are bounded by trial_ok(), but for one open case: a trial is also kept if
// its vertex, still off the level set, can no longer reach it (unreachable()). If a later trial
// opens the way again, that vertex gets another one. No proof ends that: only the limit
// max_taken_per_vertex ends the round then.
bool Growth3d::cut_star(const size_t s)
{
    const bool give_up = beyond(s);
    std::vector<size_t> vs{s}; // and the vertices of the root cuts
    for (bool cut = false;; cut = true) {
        const std::vector<size_t> ts = tids_at(s);
        read_ahead(ts);
        std::vector<E2> es;
        std::vector<F3> fs;
        for (const size_t t : ts) {
            const T4 q = sorted_tet(t), ids = ids_of(q);
            if (!allowed_t(t) || m_not_cut_memo.count(ids)) continue;
            bool none = true; // no rule applies
            for (const E2& e : edges_of_tet(q)) {
                const CutRule rule = edge_rule(e, false);
                none = none && rule == CutRule::None;
                if (rule == CutRule::Root || (rule == CutRule::Rise && !near_cut(e)))
                    es.push_back(e);
            }
            for (const F3& f : faces_of(q)) {
                if (!rise_or_dip(f, true)) continue;
                none = false;
                if (!near_cut(f)) fs.push_back(f);
            }
            if (none) m_not_cut_memo.insert(ids);
        }
        std::vector<std::pair<E2, Rational>> between;
        if (give_up) between = give_up_cuts(vs);
        std::erase_if(between, [&](const auto& x) { return near_cut(x.first, x.second); });
        if (es.empty() && fs.empty() && between.empty()) return cut;
        vector_unique(es);
        vector_unique(fs);
        for (const E2& e : es) { // a cut of this pass may be near by now
            if (tids_at_edge(e[0], e[1]).empty()) continue;
            const bool root = edge_rule(e, false) == CutRule::Root;
            if (!root && near_cut(e)) continue;
            const size_t m = cut_edge(e);
            if (root)
                vs.push_back(m);
            else
                m_cut_points.push_back(position(m));
        }
        for (const F3& f : fs)
            if (!tids_at_face(f).empty() && !near_cut(f))
                m_cut_points.push_back(position(cut_triangle(f)));
        for (const auto& [e, t] : between)
            if (!tids_at_edge(e[0], e[1]).empty() && !near_cut(e, t))
                m_cut_points.push_back(position(split_edge(e, t)));
    }
}

// At a contact of I with the forbidden set the front may be between_tol() past the level set, as it
// leaves the forbidden set there: a cut nearer than that only makes cells smaller than l. Elsewhere
// tau, or a claim could jump a gap of the front.
std::optional<Rational> Growth3d::start_cut_at(const E2& e)
{
    const bool contact = f_at(e[0]).contact || f_at(e[1]).contact;
    return cut_beyond(e, contact ? m_I0.between_tol(m_cp) : m_cp.tau);
}

std::optional<Rational> Growth3d::cut_beyond(const E2& e, const Rational& tol)
{
    const Rational bound = m_cp.delta + tol;
    const double len = m_I0.lipschitz() * (position(e[0]) - position(e[1])).norm();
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

std::optional<Rational> Growth3d::forbidden_start_cut_at(const E2& e)
{
    const auto x = grow_exact::forbidden_dip_on_edge(m_I0, f_at(e[0]).p, f_at(e[1]).p, m_cp);
    return x ? std::optional(x->t) : std::nullopt;
}

// A split changes no other edge of es, so all the answers can be read before the first one.
void Growth3d::start_cuts(
    std::vector<E2> es,
    std::optional<Rational> (Growth3d::* const at)(const E2&))
{
    std::erase_if(es, [&](const E2& e) { return m_no_start_cut.count({e[0], e[1]}) > 0; });
    std::sort(es.begin(), es.end());
    std::vector<std::optional<Rational>> cuts(es.size());
    m_mesh.diagnostic_parallel_for(es.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i) cuts[i] = (this->*at)(es[i]);
    });
    for (size_t i = 0; i < es.size(); ++i)
        if (cuts[i])
            split_edge(es[i], *cuts[i]);
        else
            m_no_start_cut.insert({es[i][0], es[i][1]});
}

void Growth3d::start_cut()
{
    // far: no face of I is within c >= delta + tau of the vertex, so it is beyond, and its exact f
    // need not be read. Not with a forbidden set: start_cut_beside_forbidden() has read f at most
    // of them. to_double() cuts off less than 2.3e-16 of c.
    std::vector<size_t> vs = all_vids();
    std::vector<char> is_far(m_mesh.vert_capacity(), 0); // not `far`: <windows.h> defines it empty
    const double c = (m_cp.delta + m_cp.tau).to_double() * (1 + 1e-15);
    m_mesh.diagnostic_parallel_for(
        m_I0.has_forbidden() ? 0 : vs.size(),
        TopoOffsetTetMesh::kDiagnosticChunk,
        [&](const size_t begin, const size_t end) {
            for (size_t i = begin; i < end; ++i)
                is_far[vs[i]] =
                    m_I0.faces_within({m_mesh.m_vertex_attribute[vs[i]].pos()}, c).empty();
        });
    std::erase_if(vs, [&](const size_t v) { return is_far[v] != 0; });
    read_f(vs);
    std::vector<E2> es = all_edges();
    std::erase_if(es, [&](const E2& e) {
        return is_far[e[0]] || is_far[e[1]] || inO_e(e[0], e[1]) || beyond(e[0]) || beyond(e[1]);
    });
    start_cuts(std::move(es), &Growth3d::start_cut_at);
}

void Growth3d::start_cut_beside_forbidden()
{
    read_f(all_vids());
    std::vector<E2> es = all_edges();
    std::erase_if(es, [&](const E2& e) {
        return inO_e(e[0], e[1]) || !beyond(e[0]) || !beyond(e[1]);
    });
    start_cuts(std::move(es), &Growth3d::forbidden_start_cut_at);
}

// One cut per triangle of an allowed tet off O: at the nearest point of an edge nearer than
// `spacing` to the crossing, and none with a vertex that near.
void Growth3d::cut_level_set_crossings()
{
    const double spacing = crossing_spacing(m_tau, m_l);
    std::vector<F3> fs;
    for (const size_t t : all_tids())
        if (allowed_t(t))
            for (const F3& f : faces_of(sorted_tet(t))) fs.push_back(f);
    vector_unique(fs);
    const std::vector<size_t> vs = all_vids();
    std::vector<char> on_crossing(m_mesh.vert_capacity(), 0);
    m_mesh.diagnostic_parallel_for(vs.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i)
            on_crossing[vs[i]] = m_I0.on_crossing(position(vs[i]), m_delta, spacing);
    });
    std::erase_if(fs, [&](const F3& f) {
        return on_crossing[f[0]] || on_crossing[f[1]] || on_crossing[f[2]] || inO_f(f) ||
               m_no_start_cut.count({f[0], f[1], f[2]}) > 0;
    });
    // A split takes faces of fs away but changes none, so all the crossings can be read first.
    std::vector<std::optional<Vector3d>> ws(fs.size());
    m_mesh.diagnostic_parallel_for(fs.size(), 1, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i)
            ws[i] = m_I0.crossing(
                {{position(fs[i][0]), position(fs[i][1]), position(fs[i][2])}},
                m_delta,
                crossing_accuracy * m_tau);
    });
    for (size_t i = 0; i < fs.size(); ++i) {
        const F3& f = fs[i];
        const auto& w = ws[i];
        if (tids_at_face(f).empty()) continue;
        const std::array<Vector3d, 3> p{{position(f[0]), position(f[1]), position(f[2])}};
        const Vector3d x =
            w ? Vector3d((*w)[0] * p[0] + (*w)[1] * p[1] + (*w)[2] * p[2]) : Vector3d();
        if (!w || std::any_of(p.begin(), p.end(), [&](const Vector3d& y) {
                return (x - y).norm() < spacing;
            })) {
            m_no_start_cut.insert({f[0], f[1], f[2]});
            continue;
        }
        bool on_edge = false;
        for (const E2& e : edges_of_face(f)) {
            const Vector3d a = position(e[0]), u = position(e[1]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (on_edge || !(s > 0 && s < 1 && (a + s * u - x).norm() < spacing)) continue;
            split_edge(e, Rational(s));
            on_edge = true;
        }
        if (on_edge) continue;
        const Vector3r &a = f_at(f[0]).p, &b = f_at(f[1]).p, &c = f_at(f[2]).p;
        split_face(f, a + (b - a) * Rational((*w)[1]) + (c - a) * Rational((*w)[2]));
    }
}

// s reaches the simplices of Cl St(s) in O that a simplex of O at s holds. O is closed: an edge or
// a triangle in O has its vertices in O, which are read first.
bool Growth3d::touched_v(const size_t s, const size_t v)
{
    return !m_self_touch && v != s && inO_v(v) && !inO_e(s, v);
}

bool Growth3d::touched_e(const size_t s, const E2& e)
{
    return !m_self_touch && e[0] != s && e[1] != s && inO_v(e[0]) && inO_v(e[1]) &&
           inO_e(e[0], e[1]) && !inO_f({{s, e[0], e[1]}});
}

bool Growth3d::touched_f(const size_t t, const F3& f)
{
    return !m_self_touch && !inO_t(t) &&
           std::all_of(f.begin(), f.end(), [&](const size_t v) { return inO_v(v); }) && inO_f(f);
}

bool Growth3d::touched(const size_t s, const size_t t)
{
    if (m_self_touch || inO_t(t)) return false;
    const F3 f = face_opposite(s, t);
    const auto es = edges_of_face(f);
    return std::any_of(f.begin(), f.end(), [&](const size_t v) { return touched_v(s, v); }) ||
           std::any_of(es.begin(), es.end(), [&](const E2& e) { return touched_e(s, e); }) ||
           touched_f(t, f);
}

bool Growth3d::claimable(const size_t s, const size_t t)
{
    return allowed_t(t) && !has_forbidden_face(t) && !touched(s, t);
}

template <size_t N>
bool Growth3d::on_allowed_tet(const std::array<size_t, N>& x)
{
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(x[0]);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) {
        const T4 q = sorted_tet(t);
        return allowed_t(t) && std::all_of(x.begin(), x.end(), [&](const size_t v) {
                   return std::find(q.begin(), q.end(), v) != q.end();
               });
    });
}

template <size_t N>
bool Growth3d::permission_counts(const std::array<size_t, N>& x)
{
    if (!m_I0.has_forbidden()) return true;
    return std::none_of(x.begin(), x.end(), [&](const size_t v) { return beyond(v); }) &&
           on_allowed_tet(x);
}

bool Growth3d::forbidden_v(const size_t s, const size_t v)
{
    return touched_v(s, v) || (!allowed_v(v) && permission_counts(std::array<size_t, 1>{{v}}));
}

bool Growth3d::forbidden_e(const size_t s, const E2& e)
{
    return touched_e(s, e) || (!allowed_e(e) && permission_counts(e));
}

bool Growth3d::forbidden_f(const F3& f)
{
    return !allowed_f(f) && permission_counts(f);
}

bool Growth3d::large(const size_t t)
{
    const T4 q = sorted_tet(t);
    const auto [it, unread] = m_large_memo.try_emplace(ids_of(q));
    if (unread)
        it->second = grow_exact::size_sign(
                         {{f_at(q[0]).p, f_at(q[1]).p, f_at(q[2]).p, f_at(q[3]).p}},
                         m_l_exact) >= 0;
    return it->second;
}

// It counts the allowed simplices of St(s) that are on an allowed tet, have a face forbidden
// relative to s and are not smaller than l: a tet's size is the diameter of its inscribed ball; a
// lower simplex is smaller than l if every tet at it is. For one with such a face through s, every
// edge (s, w) of it is split; for any other, the edges (s, w) to that face, and its edges off s
// that are allowed and have a forbidden end.
GapCut Growth3d::gap_cut_due(const size_t s)
{
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(s);
    if (std::none_of(ts.begin(), ts.end(), [&](const size_t t) {
            return has_forbidden_face(t) || touched(s, t);
        }))
        return {};
    // The link of s, sorted: per vertex or edge x whether x and (s, x) are forbidden, and whether a
    // tet at (s, x) is large. Each is in several tets at s, so it is read once.
    struct InLink
    {
        bool x, sx, large;
    };
    struct LinkFace
    {
        size_t t; // its tet
        F3 f;
        bool large;
    };
    std::vector<size_t> vs;
    std::vector<E2> es;
    std::vector<LinkFace> fs;
    for (const size_t t : ts) {
        const F3 f = face_opposite(s, t);
        vs.insert(vs.end(), f.begin(), f.end());
        for (const E2& e : edges_of_face(f)) es.push_back(e);
        fs.push_back({t, f, large(t)});
    }
    vector_unique(vs);
    vector_unique(es);
    std::vector<InLink> of_v, of_e;
    for (const size_t v : vs)
        of_v.push_back({forbidden_v(s, v), forbidden_e(s, sorted<2>({{s, v}})), false});
    for (const E2& e : es)
        of_e.push_back({forbidden_e(s, e), forbidden_f(sorted<3>({{s, e[0], e[1]}})), false});
    const auto at_v = [&](const size_t v) -> InLink& {
        return of_v[size_t(std::lower_bound(vs.begin(), vs.end(), v) - vs.begin())];
    };
    const auto at_e = [&](const E2& e) -> InLink& {
        return of_e[size_t(std::lower_bound(es.begin(), es.end(), e) - es.begin())];
    };
    for (const auto& [t, f, big] : fs) {
        if (!big) continue;
        for (const size_t v : f) at_v(v).large = true;
        for (const E2& e : edges_of_face(f)) at_e(e).large = true;
    }
    GapCut g;
    const bool through_s = forbidden_v(s, s);
    for (const size_t x : vs) { // the edges (s, x)
        const InLink& fx = at_v(x);
        if (fx.sx || !(through_s || fx.x) || !fx.large || !on_allowed_tet(E2{{s, x}})) continue;
        ++g.n;
        g.w.insert(x);
    }
    for (const E2& e : es) { // the faces (s, x, y)
        const auto [x, y] = e;
        const InLink &fx = at_v(x), &fy = at_v(y), &fe = at_e(e);
        const bool through = through_s || fx.sx || fy.sx;
        if (fe.sx || !(through || fx.x || fy.x || fe.x) || !fe.large ||
            !on_allowed_tet(F3{{s, x, y}}))
            continue;
        ++g.n;
        if (through || fx.x || fe.x) g.w.insert(x);
        if (through || fy.x || fe.x) g.w.insert(y);
        if (!fe.x && (fx.x || fy.x)) g.opposite.insert(e);
    }
    for (const auto& [t, f, big] : fs) { // the tets (s, x, y, z)
        if (!allowed_t(t) || !big) continue;
        std::vector<size_t> w; // the vertices of the forbidden faces off s
        if (touched_f(t, f) || forbidden_f(f)) w.assign(f.begin(), f.end());
        bool through = through_s;
        for (const size_t v : f) {
            through = through || at_v(v).sx;
            if (at_v(v).x) w.push_back(v);
        }
        for (const E2& e : edges_of_face(f)) {
            through = through || at_e(e).sx;
            if (at_e(e).x) w.insert(w.end(), e.begin(), e.end());
        }
        if (!(through || !w.empty())) continue;
        ++g.n;
        if (through) w.assign(f.begin(), f.end());
        g.w.insert(w.begin(), w.end());
        for (const E2& e : edges_of_face(f))
            if (!at_e(e).x && (at_v(e[0]).x || at_v(e[1]).x)) g.opposite.insert(e);
    }
    return g;
}

bool Growth3d::gap_cut(const size_t s)
{
    const GapCut g = gap_cut_due(s);
    const Rational at(gap_cut_at);
    for (const size_t w : g.w) split_edge({{s, w}}, at);
    for (const E2& e : g.opposite) split_edge(e, at);
    return g.n > 0;
}

bool Growth3d::operate(const size_t s)
{
    // As in 2D, a root cut of a forbidden edge can make a gap cut due.
    if (cut_star(s) && gap_cut_due(s).n > 0) {
        m_taken[s].at = 0; // it is taken again
        return false;
    }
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
    m_taken[s].at = m_changes; // of no use if this changes a label
    m_taken[s].due = false;
    m_taken[s].claims = !T.empty();
    return !T.empty() && relabel(T, claim);
}

// A tet inverted in its rounded positions only is no failure. After a failure the run stops at
// once; the mesh is written if undoing the trial under way removes the tet, else the check at the
// end of the component throws.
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
