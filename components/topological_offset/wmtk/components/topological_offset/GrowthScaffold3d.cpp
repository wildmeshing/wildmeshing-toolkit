// The framework of the growth loop on tet meshes: the tracked features and their permission, f and
// the input complex, the simplices and their labels, and the test that O keeps its topology. The 2D
// twin is GrowthScaffold2d.cpp.
#include "Growth3d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ManifoldCheck.hpp>

#include <algorithm>

namespace wmtk::components::topological_offset {

namespace {
/// Whether every element of the sorted vector x is in it exactly twice.
template <class T>
bool all_twice(const std::vector<T>& x)
{
    if (x.size() % 2 != 0) return false;
    for (size_t i = 0; i < x.size(); i += 2)
        if (x[i] != x[i + 1] || (i + 2 < x.size() && x[i + 2] == x[i])) return false;
    return true;
}
} // namespace

// The tracked features (TrackedFeatures.hpp), 2D's one dimension up: 0 a region, 1 a surface, 2 a
// curve, 3 a point. A face reads 2D's curve key, an edge 2D's point key, a vertex that with one
// more set. An edge is in a curve if it has edge tags, or lies on one face of a tracked surface (a
// rim), on three or more, or on two of different surfaces; else in its surface or region.
int TopoOffsetTetMesh::tracked_feature_t(TrackedFeatures& tf, const size_t tid)
{
    const auto [it, unread] = tf.of_t.try_emplace(sorted<4>(oriented_tet_vids(tid)));
    if (!unread) return it->second;
    const auto s = tf_cell_set(m_tet_attribute[tid].tag);
    FKey key{0};
    put_set(key, s);
    return it->second =
               tf_id(tf, key, 3, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTetMesh::tracked_feature_f(TrackedFeatures& tf, const std::array<size_t, 3>& f)
{
    const auto [it, unread] = tf.of_f.try_emplace(sorted<3>(f));
    if (!unread) return it->second;
    std::set<std::vector<int64_t>> sides;
    size_t n = 0; // the tets at f
    for (const size_t t : tets_of_face(f)) {
        sides.insert(tf_cell_set(m_tet_attribute[t].tag));
        ++n;
    }
    if (n < 2) sides.insert({-1});
    const std::vector<int64_t> tags =
        tf_cell_set(face_own_tags_held(std::get<1>(tuple_from_face(f))));
    if (tags.empty() && sides.size() == 1) {
        FKey key{0};
        put_set(key, *sides.begin());
        const auto s = *sides.begin();
        return it->second =
                   tf_id(tf, key, 3, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
    }
    FKey key{1};
    put_set(key, tags);
    key.push_back(int64_t(sides.size()));
    for (const auto& s : sides) put_set(key, s);
    return it->second = tf_id(tf, key, 2, [&] {
               return "surface " +
                      (tags.empty() ? std::string()
                                    : tf_set_name(m_tag_id_to_name, tags) + " in ") +
                      tf_names_of(m_tag_id_to_name, sides, " | ");
           });
}

bool TopoOffsetTetMesh::one_tag_set(const std::vector<size_t>& tids) const
{
    const CellTag& tag0 = m_tet_attribute[tids[0]].tag;
    return std::all_of(tids.begin(), tids.end(), [&](const size_t t) {
        return m_tet_attribute[t].tag == tag0;
    });
}

bool TopoOffsetTetMesh::face_has_own_tag(const std::array<size_t, 3>& f) const
{
    if (m_sheet_tag <= 0 && m_face_tag_bit.empty()) return false;
    return !face_own_tags_held(std::get<1>(tuple_from_face(f))).empty();
}

size_t TopoOffsetTetMesh::plain_tet_at_edge(const size_t a, const size_t b) const
{
    const std::vector<size_t> tids = get_incident_tids_for_edge(a, b);
    if (tids.empty() || !one_tag_set(tids)) return size_t(-1);
    std::vector<size_t> cs; // the faces at the edge, by their third vertex
    for (const size_t t : tids)
        for (const size_t c : oriented_tet_vids(t))
            if (c != a && c != b) cs.push_back(c);
    std::sort(cs.begin(), cs.end());
    if (!all_twice(cs)) return size_t(-1);
    if (!m_edge_tag_bit.empty()) {
        const size_t eid = tuple_from_edge({{a, b}}).eid(*this);
        for (const auto& [id, bit] : m_edge_tag_bit)
            if (edge_has_tag(eid, bit)) return size_t(-1);
    }
    for (size_t i = 0; i < cs.size(); i += 2)
        if (face_has_own_tag(sorted<3>({{a, b, cs[i]}}))) return size_t(-1);
    return tids[0];
}

int TopoOffsetTetMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    const auto [it, unread] = tf.of_e.try_emplace(sorted<2>({{a, b}}));
    if (!unread) return it->second;
    if (const size_t t = plain_tet_at_edge(a, b); t != size_t(-1))
        return it->second = tracked_feature_t(tf, t);
    std::vector<int64_t> etags;
    const size_t eid = tuple_from_edge({{a, b}}).eid(*this);
    for (const auto& [id, bit] : m_edge_tag_bit) {
        if (edge_has_tag(eid, bit)) etags.push_back(id);
    }
    std::sort(etags.begin(), etags.end());
    std::set<std::vector<int64_t>> around;
    std::set<std::array<size_t, 3>> faces;
    for (const size_t t : get_incident_tids_for_edge(a, b)) {
        around.insert(tf_cell_set(m_tet_attribute[t].tag));
        for (const size_t c : oriented_tet_vids(t)) {
            if (c == a || c == b) continue;
            faces.insert(sorted<3>({{a, b, c}}));
        }
    }
    std::set<int64_t> ftags;
    std::set<int> surfaces;
    int n = 0, region = -1;
    for (const auto& f : faces) {
        const int ff = tracked_feature_f(tf, f);
        if (tf.dims[size_t(ff)] == 2) {
            ++n;
            surfaces.insert(ff);
            const CellTag own = face_own_tags_held(std::get<1>(tuple_from_face(f)));
            ftags.insert(own.begin(), own.end());
        } else {
            region = ff;
        }
        // on the mesh boundary: a face with one tet
        if (tets_of_face(f).size() < 2) around.insert({-1});
    }
    if (etags.empty() && n == 0 && region >= 0) return it->second = region;
    if (etags.empty() && n == 2 && surfaces.size() == 1) return it->second = *surfaces.begin();
    const std::vector<int64_t> ft(ftags.begin(), ftags.end());
    FKey key{2};
    put_set(key, etags);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, ft);
    key.push_back(n == 1 ? 1 : 0);
    return it->second = tf_id(tf, key, 1, [&] {
               return "curve " +
                      (etags.empty() ? std::string()
                                     : tf_set_name(m_tag_id_to_name, etags) + " in ") +
                      tf_names_of(m_tag_id_to_name, around, " | ") +
                      (ft.empty() ? std::string()
                                  : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
                      (n == 1 ? " (rim)" : "");
           });
}

size_t TopoOffsetTetMesh::plain_tet_at_vertex(const size_t v) const
{
    const std::vector<size_t>& tids = get_one_ring_tids_for_vertex(v);
    for (const auto& [id, bit] : m_point_tag_bit)
        if (vertex_has_point(v, bit)) return size_t(-1);
    if (tids.empty() || !one_tag_set(tids)) return size_t(-1);
    std::vector<std::array<size_t, 2>> fs; // the faces at v, by their other two vertices
    for (const size_t t : tids) {
        std::array<size_t, 3> o;
        size_t j = 0;
        for (const size_t x : oriented_tet_vids(t))
            if (x != v) o[j++] = x;
        o = sorted<3>(o);
        fs.insert(fs.end(), {{{o[0], o[1]}}, {{o[0], o[2]}}, {{o[1], o[2]}}});
    }
    std::sort(fs.begin(), fs.end());
    if (!all_twice(fs)) return size_t(-1);
    for (size_t i = 0; i < fs.size(); i += 2)
        if (face_has_own_tag(sorted<3>({{fs[i][0], fs[i][1], v}}))) return size_t(-1);
    const auto tagged = [&](const size_t eid) {
        for (const auto& [id, bit] : m_edge_tag_bit)
            if (edge_has_tag(eid, bit)) return true;
        return false;
    };
    if (!m_edge_tag_bit.empty() && for_each_incident_edge_eid(v, tagged)) return size_t(-1);
    return tids[0];
}

int TopoOffsetTetMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
    const auto [it, unread] = tf.of_v.try_emplace(v);
    if (!unread) return it->second;
    if (const size_t t = plain_tet_at_vertex(v); t != size_t(-1))
        return it->second = tracked_feature_t(tf, t);
    std::vector<int64_t> pts;
    for (const auto& [id, bit] : m_point_tag_bit) {
        if (vertex_has_point(v, bit)) pts.push_back(id);
    }
    std::sort(pts.begin(), pts.end());
    std::set<std::vector<int64_t>> around;
    for (const size_t t : get_one_ring_tids_for_vertex(v))
        around.insert(tf_cell_set(m_tet_attribute[t].tag));
    std::set<int64_t> etags, ftags;
    std::set<int> curves, surfaces;
    int n = 0, region = -1;
    for (const size_t u : get_one_ring_vids_for_vertex(v)) {
        const int fe = tracked_feature_e(tf, v, u);
        if (tf.dims[size_t(fe)] == 1) {
            ++n;
            curves.insert(fe);
            const size_t eid = tuple_from_edge({{v, u}}).eid(*this);
            for (const auto& [id, bit] : m_edge_tag_bit) {
                if (edge_has_tag(eid, bit)) etags.insert(id);
            }
        } else if (tf.dims[size_t(fe)] == 2) {
            surfaces.insert(fe);
        } else {
            region = fe;
        }
    }
    // The tracked faces at v (their face tags, and v on the mesh boundary).
    for (const auto& [f, fid, ts] : faces_at_vertex(v)) {
        if (ts.size() < 2) around.insert({-1});
        if (tf.dims[size_t(tracked_feature_f(tf, f))] != 2) continue;
        const CellTag own = face_own_tags_held(std::get<1>(tuple_from_face(f)));
        ftags.insert(own.begin(), own.end());
    }
    if (pts.empty() && n == 0 && surfaces.empty() && region >= 0) return it->second = region;
    if (pts.empty() && n == 0 && surfaces.size() == 1) return it->second = *surfaces.begin();
    if (pts.empty() && n == 2 && curves.size() == 1) return it->second = *curves.begin();
    const std::vector<int64_t> et(etags.begin(), etags.end()), ft(ftags.begin(), ftags.end());
    FKey key{3};
    put_set(key, pts);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, et);
    put_set(key, ft);
    key.push_back(n == 1 ? 1 : 0);
    return it->second = tf_id(tf, key, 0, [&] {
               return "point " +
                      (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
                      "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
                      (et.empty() ? std::string()
                                  : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
                      (ft.empty() ? std::string()
                                  : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
                      (n == 1 ? " (end)" : "");
           });
}

const Vector3d& Growth3d::position(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

double Growth3d::dist(const size_t v)
{
    return dist_at(position(v));
}

double Growth3d::dist_at(const Vector3d& x)
{
    if (m_I0.has_forbidden()) return m_I0.value(x);
    double d = std::numeric_limits<double>::infinity();
    for (const auto& part : m_exact_distances) d = std::min(d, part->distance(x));
    return d;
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

// Two positions stored as doubles are equal exactly when their doubles are; comparing those makes
// no rationals.
bool Growth3d::f_is_read(const size_t v)
{
    if (v >= m_f_memo.size() || m_f_memo[v].id == 0) return false;
    const VertexF& m = m_f_memo[v];
    const VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    if (m.in_d && !at.m_exact.stored()) return at.m_posf == m.pd;
    for (int i = 0; i < 3; ++i)
        if (!at.pos_coord_equals(i, m.p[i])) return false;
    return true;
}

const Growth3d::VertexF& Growth3d::f_at(const size_t v, const Rational* const f2)
{
    if (f_is_read(v)) return m_f_memo[v];
    if (v >= m_f_memo.size()) m_f_memo.resize(v + 1);
    VertexF& m = m_f_memo[v];
    const VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    const Vector3r p = at.pos();
    const bool contact = label_v(v) == 1 && m_I0.on_touching_part(p);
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

void Growth3d::read_f(const std::vector<size_t>& vs)
{
    std::vector<std::pair<size_t, Rational>> unread; // with its f^2
    for (const size_t v : vs) {
        if (f_is_read(v)) continue;
        const Vector3d& x = position(v);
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

bool Growth3d::beyond(const size_t v)
{
    return f_at(v).side == grow_exact::Side::Beyond;
}

bool Growth3d::fixed_input_vertex(const size_t v)
{
    return m_I0.has_forbidden() && label_v(v) == 1 && beyond(v);
}

bool Growth3d::off_level_set(const size_t v)
{
    if (!inO_v(v) || f_at(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v))
        return false;
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(v);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return !inO_t(t); });
}

// TetMesh::Tuple::eid(), the lowest tet at both ends times 6 plus the edge's local index there,
// read by merging the ends' sorted tet lists: tuple_from_edge() builds the whole list first.
size_t Growth3d::eid_of(const size_t a, const size_t b)
{
    const std::vector<size_t>& ta = m_mesh.get_one_ring_tids_for_vertex(a);
    const std::vector<size_t>& tb = m_mesh.get_one_ring_tids_for_vertex(b);
    for (size_t i = 0, j = 0; i < ta.size() && j < tb.size();) {
        if (ta[i] < tb[j]) {
            ++i;
        } else if (tb[j] < ta[i]) {
            ++j;
        } else {
            const T4 vs = m_mesh.oriented_tet_vids(ta[i]);
            for (size_t le = 0; le < 6; ++le) {
                const size_t x = vs[size_t(m_mesh.m_local_edges[le][0])];
                const size_t y = vs[size_t(m_mesh.m_local_edges[le][1])];
                if ((x == a && y == b) || (x == b && y == a)) return ta[i] * 6 + le;
            }
            break;
        }
    }
    return m_mesh.tuple_from_edge({{a, b}}).eid(m_mesh);
}

size_t Growth3d::fid_of(const F3& f)
{
    return std::get<1>(m_mesh.tuple_from_face(f));
}

Growth3d::T4 Growth3d::sorted_tet(const size_t tid)
{
    return sorted<4>(m_mesh.oriented_tet_vids(tid));
}

Growth3d::T4 Growth3d::ids_of(const T4& t)
{
    return {{f_at(t[0]).id, f_at(t[1]).id, f_at(t[2]).id, f_at(t[3]).id}};
}

Growth3d::F3 Growth3d::face_opposite(const size_t v, const size_t t)
{
    const T4 q = sorted_tet(t);
    F3 f;
    std::copy_if(q.begin(), q.end(), f.begin(), [&](const size_t x) { return x != v; });
    return f;
}

std::array<Growth3d::F3, 4> Growth3d::faces_of(const T4& t)
{
    return {
        {{{t[0], t[1], t[2]}}, {{t[0], t[1], t[3]}}, {{t[0], t[2], t[3]}}, {{t[1], t[2], t[3]}}}};
}

std::array<E2, 6> Growth3d::edges_of_tet(const T4& t)
{
    return {
        {{{t[0], t[1]}},
         {{t[0], t[2]}},
         {{t[0], t[3]}},
         {{t[1], t[2]}},
         {{t[1], t[3]}},
         {{t[2], t[3]}}}};
}

std::array<E2, 3> Growth3d::edges_of_face(const F3& f)
{
    return {{{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
}

std::vector<size_t> Growth3d::tids_at(const size_t v)
{
    return m_mesh.get_one_ring_tids_for_vertex(v);
}

std::vector<size_t> Growth3d::tids_at_edge(const size_t a, const size_t b)
{
    return m_mesh.get_incident_tids_for_edge(a, b);
}

std::vector<size_t> Growth3d::tids_at_face(const F3& f)
{
    return m_mesh.tets_of_face(f);
}

std::vector<Growth3d::F3> Growth3d::faces_at_edge(const size_t a, const size_t b)
{
    std::set<F3> fs;
    for (const size_t t : tids_at_edge(a, b))
        for (const size_t x : m_mesh.oriented_tet_vids(t))
            if (x != a && x != b) fs.insert(sorted<3>({{a, b, x}}));
    return std::vector<F3>(fs.begin(), fs.end());
}

std::vector<size_t> Growth3d::link(const size_t v)
{
    return m_mesh.get_one_ring_vids_for_vertex(v);
}

std::vector<size_t> Growth3d::all_vids()
{
    return m_mesh.all_vertex_ids();
}

std::vector<E2> Growth3d::all_edges()
{
    std::vector<E2> es;
    for (const Tuple& e : m_mesh.get_edges())
        es.push_back(sorted<2>({{e.vid(m_mesh), e.switch_vertex(m_mesh).vid(m_mesh)}}));
    return es;
}

std::vector<Growth3d::F3> Growth3d::all_faces()
{
    std::vector<F3> fs;
    for (const Tuple& f : m_mesh.get_faces()) fs.push_back(sorted<3>(m_mesh.get_face_vids(f)));
    return fs;
}

std::vector<size_t> Growth3d::all_tids()
{
    std::vector<size_t> ts;
    for (const Tuple& t : m_mesh.get_tets()) ts.push_back(t.tid(m_mesh));
    return ts;
}

bool Growth3d::is_live(const size_t v)
{
    return v < m_mesh.vert_capacity() && m_mesh.tuple_from_vertex(v).is_valid(m_mesh);
}

int& Growth3d::label_t(const size_t t)
{
    return m_mesh.m_tet_attribute[t].label;
}

int& Growth3d::label_f(const F3& f)
{
    return m_mesh.m_face_extra[fid_of(f)].label;
}

int& Growth3d::label_e(const E2& e)
{
    return m_mesh.m_edge_attribute[eid_of(e[0], e[1])].label;
}

int& Growth3d::label_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label;
}

bool Growth3d::inO_t(const size_t t)
{
    return label_t(t) != 0;
}

bool Growth3d::inO_f(const F3& f)
{
    return label_f(f) != 0;
}

bool Growth3d::inO_e(const size_t a, const size_t b)
{
    return label_e({{a, b}}) != 0;
}

bool Growth3d::inO_v(const size_t v)
{
    return label_v(v) != 0;
}

// Read from the tets at v alone: O is closed, so if every tet at v is in O, every simplex at v is.
bool Growth3d::on_front(const size_t v)
{
    if (!inO_v(v)) return false;
    if (m_mesh.vertex_is_on_domain_boundary(v)) return true;
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(v);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return !inO_t(t); });
}

bool Growth3d::front_face(const F3& f)
{
    size_t n = 0;
    for (const size_t t : tids_at_face(f)) n += inO_t(t);
    return n == 1;
}

std::vector<Growth3d::F3> Growth3d::front_faces_at(const size_t v)
{
    return front_simplices({v}).second;
}

std::pair<std::vector<E2>, std::vector<Growth3d::F3>> Growth3d::front_simplices(
    const std::vector<size_t>& vs)
{
    std::vector<size_t> ts; // the tets of O at vs; a front face is in exactly one
    for (const size_t v : vs)
        for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
            if (inO_t(t)) ts.push_back(t);
    vector_unique(ts);
    const auto at_vs = [&](const size_t v) { return std::binary_search(vs.begin(), vs.end(), v); };
    std::vector<F3> all, fs;
    for (const size_t t : ts)
        for (const F3& f : faces_of(sorted_tet(t)))
            if (std::any_of(f.begin(), f.end(), at_vs)) all.push_back(f);
    std::sort(all.begin(), all.end());
    std::vector<E2> es;
    for (size_t i = 0, n; i < all.size(); i += n) {
        n = i + 1 < all.size() && all[i + 1] == all[i] ? 2 : 1;
        if (n == 2) continue;
        fs.push_back(all[i]);
        for (const E2& e : edges_of_face(all[i])) es.push_back(e);
    }
    vector_unique(es);
    return {es, fs};
}

std::pair<std::vector<E2>, std::vector<Growth3d::F3>> Growth3d::front()
{
    auto x = front_simplices(all_vids());
    read_ahead(x.first, x.second, true);
    return x;
}

std::set<E2> Growth3d::folds_among(const std::vector<E2>& es)
{
    std::vector<char> fold(es.size());
    m_mesh.diagnostic_parallel_for(
        es.size(),
        TopoOffsetTetMesh::kDiagnosticChunk,
        [&](const size_t begin, const size_t end) {
            for (size_t i = begin; i < end; ++i) fold[i] = m_mesh.edge_is_fold(es[i][0], es[i][1]);
        });
    std::set<E2> folds;
    for (size_t i = 0; i < es.size(); ++i)
        if (fold[i]) folds.insert(es[i]);
    return folds;
}

std::set<E2> Growth3d::reachable_folds(const std::vector<E2>& es)
{
    std::set<E2> folds = folds_among(es);
    for (auto it = folds.begin(); it != folds.end();) {
        bool out = false;
        for (const size_t v : *it)
            for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
                out = out || forbidden_in_gap(t) ||
                      (open_cell(t) && gap_kind(t) == GapKind::Forbidden);
        it = out ? folds.erase(it) : std::next(it);
    }
    return folds;
}

FoldCounts Growth3d::folds_left()
{
    const auto [es, fs] = front_simplices(all_vids());
    const std::set<E2> all = folds_among(es);
    std::set<E2> made; // the edges of the front triangles that are on no surface of the input
    for (const F3& f : fs)
        if (!m_mesh.face_is_region(fid_of(f)))
            for (const E2& e : edges_of_face(f)) made.insert(e);
    const std::set<E2> counted = reachable_folds({all.begin(), all.end()});
    FoldCounts n;
    for (const E2& e : all) {
        if (!made.count(e))
            ++n.on_input;
        else if (counted.count(e))
            ++n.others;
        else
            ++n.at_forbidden;
    }
    return n;
}

bool Growth3d::allowed(const int feature)
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) > 0);
    return !m_forbidden[size_t(feature)];
}

bool Growth3d::allowed_t(const size_t t)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_t(m_tfs, t));
}

bool Growth3d::allowed_f(const F3& f)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_f(m_tfs, f));
}

bool Growth3d::allowed_e(const E2& e)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_e(m_tfs, e[0], e[1]));
}

bool Growth3d::allowed_v(const size_t v)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_v(m_tfs, v));
}

bool Growth3d::has_forbidden_face(const size_t t)
{
    if (m_forbid_names.empty()) return false;
    const T4 q = sorted_tet(t);
    const auto [it, unread] = m_forbidden_face_memo.try_emplace(q);
    if (!unread) return it->second;
    for (const F3& f : faces_of(q)) it->second = it->second || !allowed_f(f);
    for (const E2& e : edges_of_tet(q)) it->second = it->second || !allowed_e(e);
    for (const size_t v : q) it->second = it->second || !allowed_v(v);
    return it->second;
}

bool Growth3d::in_lower_input_f(const F3& f)
{
    if (label_f(f) != 1) return false;
    for (const size_t t : tids_at_face(f))
        if (label_t(t) == 1) return false;
    return true;
}

bool Growth3d::in_lower_input_e(const E2& e)
{
    if (label_e(e) != 1) return false;
    const std::vector<size_t> ts = tids_at_edge(e[0], e[1]);
    if (std::none_of(ts.begin(), ts.end(), [&](const size_t t) { return label_t(t) == 1; }))
        return true;
    // an edge of a tet of I that is also on a triangle of I_{<k}
    const std::vector<F3> fs = faces_at_edge(e[0], e[1]);
    return std::any_of(fs.begin(), fs.end(), [&](const F3& f) { return in_lower_input_f(f); });
}

bool Growth3d::in_lower_input_v(const size_t v)
{
    if (label_v(v) != 1) return false;
    const std::vector<size_t> ys = link(v);
    return std::any_of(ys.begin(), ys.end(), [&](const size_t y) {
        return in_lower_input_e(sorted<2>({{v, y}}));
    });
}

// At an edge between two vertices of I_{<k} O's link is an arc, a circle or empty: else O could
// touch itself along that edge.
bool Growth3d::links_ok(const std::vector<size_t>& T)
{
    const auto in_O = [&](const size_t t) { return inO_t(t); };
    std::set<size_t> vs, lower;
    for (const size_t t : T)
        for (const size_t v : m_mesh.oriented_tet_vids(t)) vs.insert(v);
    for (const size_t v : vs)
        if (std::optional<bool>& x = m_taken[v].lower; x ? *x : *(x = in_lower_input_v(v)))
            lower.insert(v);
        else if (!utils::vertex_is_manifold(m_mesh, m_mesh.tuple_from_vertex(v), in_O))
            return false;
    for (const size_t t : T)
        for (const E2& e : edges_of_tet(sorted_tet(t)))
            if (lower.count(e[0]) && lower.count(e[1]) && !in_lower_input_e(e) &&
                !utils::edge_is_manifold(m_mesh, m_mesh.tuple_from_edge(e), in_O))
                return false;
    return true;
}

bool Growth3d::acyclic(
    const std::map<size_t, size_t>& nv,
    const std::map<E2, size_t>& ne,
    const std::map<F3, size_t>& nf,
    const std::vector<size_t>& tets)
{
    std::array<std::vector<std::vector<size_t>>, 4> x; // per simplex its facets, by their numbers
    x[0].resize(nv.size()), x[1].resize(ne.size()), x[2].resize(nf.size());
    const auto put = [](std::vector<size_t>& facets, const auto& numbers, const auto& facet) {
        if (const auto it = numbers.find(facet); it != numbers.end()) facets.push_back(it->second);
    };
    for (const auto& [e, i] : ne)
        for (const size_t v : e) put(x[1][i], nv, v);
    for (const auto& [f, i] : nf)
        for (const E2& e : edges_of_face(f)) put(x[2][i], ne, e);
    for (const size_t t : tets) {
        x[3].emplace_back();
        for (const F3& f : faces_of(sorted_tet(t))) put(x[3].back(), nf, f);
    }
    return grow_exact::acyclic(x);
}

// A subcomplex of R^3 is contractible iff it has the homology of a point, that is homology 0
// relative to one of its vertices.
bool Growth3d::meeting_set_ok(const std::vector<size_t>& T)
{
    if (m_self_touch) return true;
    size_t v0 = size_t(-1);
    std::map<size_t, size_t> nv;
    std::map<E2, size_t> ne;
    std::map<F3, size_t> nf;
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        for (const size_t v : q) {
            if (!inO_v(v)) continue;
            if (v0 == size_t(-1)) v0 = v;
            if (v != v0) nv.emplace(v, nv.size());
        }
        for (const E2& e : edges_of_tet(q))
            if (inO_e(e[0], e[1])) ne.emplace(e, ne.size());
        for (const F3& f : faces_of(q))
            if (inO_f(f)) nf.emplace(f, nf.size());
    }
    return v0 != size_t(-1) && acyclic(nv, ne, nf, {});
}

// O stays pure: a face, an edge or a vertex of a tet given up that is not in I goes when no tet of
// O is left at it. The meeting set is read while T is off O.
bool Growth3d::relabel(const std::vector<size_t>& T, const bool claim)
{
    if (claim && !meeting_set_ok(T)) return false;
    const int from = claim ? 0 : 2, to = claim ? 2 : 0;
    std::vector<std::pair<int*, T4>> changed; // with the simplex, its last vertex repeated
    const auto change = [&](int& label, const T4& x) {
        label = to;
        changed.push_back({&label, x});
    };
    const auto none_in_O = [&](const std::vector<size_t>& ts) {
        return std::none_of(ts.begin(), ts.end(), [&](const size_t t) { return inO_t(t); });
    };
    for (const size_t t : T) change(label_t(t), sorted_tet(t));
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        for (const F3& f : faces_of(q))
            if (int& x = label_f(f); x == from && (claim || none_in_O(tids_at_face(f))))
                change(x, {{f[0], f[1], f[2], f[2]}});
        for (const E2& e : edges_of_tet(q))
            if (int& x = label_e(e); x == from && (claim || none_in_O(tids_at_edge(e[0], e[1]))))
                change(x, {{e[0], e[1], e[1], e[1]}});
        for (const size_t v : q)
            if (int& x = label_v(v); x == from && (claim || none_in_O(tids_at(v))))
                change(x, {{v, v, v, v}});
    }
    if (!links_ok(T) || !(claim || meeting_set_ok(T))) {
        for (const auto& [label, x] : changed) *label = from;
        return false;
    }
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        changed_at({q.begin(), q.end()});
    }
    // a changed simplex is in Cl St(v) for every vertex v of a tet at it
    for (const auto& [label, x] : changed)
        for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(x[0]))
            if (const T4 q = m_mesh.oriented_tet_vids(t);
                std::all_of(x.begin(), x.end(), [&](const size_t v) {
                    return std::find(q.begin(), q.end(), v) != q.end();
                }))
                for (const size_t v : q) m_taken[v].star_changed = m_changes;
    return true;
}

} // namespace wmtk::components::topological_offset
