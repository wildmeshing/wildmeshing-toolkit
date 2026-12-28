// The framework of the growth loop on triangle meshes: the tracked features and their permission, f
// and the input complex, the simplices and their labels, and the test that O keeps its topology.
// The 3D twin is GrowthScaffold3d.cpp.
#include "Growth2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ManifoldCheck.hpp>

#include <algorithm>

namespace wmtk::components::topological_offset {

// The tracked features (TrackedFeatures.hpp): 0 a region, 1 a curve, 2 a point.
int TopoOffsetTriMesh::tracked_feature_f(TrackedFeatures& tf, const size_t fid)
{
    const auto [it, unread] = tf.of_f.try_emplace(sorted<3>(oriented_tri_vids(fid)));
    if (!unread) return it->second;
    const auto s = tf_cell_set(tf, m_face_attribute[fid].tags);
    FKey key{0};
    put_set(key, s);
    return it->second =
               tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTriMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    const auto [it, unread] = tf.of_e.try_emplace(sorted<2>({{a, b}}));
    if (!unread) return it->second;
    std::set<std::vector<int64_t>> sides;
    const auto fids = get_incident_fids_for_edge(a, b);
    for (const size_t fid : fids) sides.insert(tf_cell_set(tf, m_face_attribute[fid].tags));
    if (fids.size() < 2) sides.insert({-1});
    std::vector<int64_t> tags;
    for (const int64_t id : edge_own_tags_held(get_tuple_from_edge(simplex::Edge(a, b)))) {
        if (!tf.skip.count(id)) tags.push_back(id);
    }
    if (tags.empty() && sides.size() == 1) {
        const auto s = *sides.begin();
        FKey key{0};
        put_set(key, s);
        return it->second =
                   tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
    }
    FKey key{1};
    put_set(key, tags);
    key.push_back(int64_t(sides.size()));
    for (const auto& s : sides) put_set(key, s);
    return it->second = tf_id(tf, key, 1, [&] {
               return "curve " +
                      (tags.empty() ? std::string()
                                    : tf_set_name(m_tag_id_to_name, tags) + " in ") +
                      tf_names_of(m_tag_id_to_name, sides, " | ");
           });
}

int TopoOffsetTriMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
    const auto [it, unread] = tf.of_v.try_emplace(v);
    if (!unread) return it->second;
    std::vector<int64_t> pts;
    for (const auto& [id, bit] : m_point_tag_bit) {
        if (vertex_has_point(v, bit) && !tf.skip.count(id)) pts.push_back(id);
    }
    std::sort(pts.begin(), pts.end());
    std::set<std::vector<int64_t>> around;
    std::set<int64_t> etags;
    std::set<int> curves;
    int n = 0, region = -1;
    for (const Tuple& e : get_one_ring_edges_for_vertex(v)) {
        const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        const int fe = tracked_feature_e(tf, a, b);
        const auto fids = get_incident_fids_for_edge(a, b);
        for (const size_t fid : fids) around.insert(tf_cell_set(tf, m_face_attribute[fid].tags));
        if (fids.size() < 2) around.insert({-1});
        if (tf.dims[size_t(fe)] == 1) {
            ++n;
            curves.insert(fe);
            for (const int64_t id : edge_own_tags_held(e)) {
                if (!tf.skip.count(id)) etags.insert(id);
            }
        } else {
            region = fe;
        }
    }
    if (pts.empty() && n == 0 && region >= 0) return it->second = region;
    if (pts.empty() && n == 2 && curves.size() == 1) return it->second = *curves.begin();
    const std::vector<int64_t> et(etags.begin(), etags.end());
    FKey key{2};
    put_set(key, pts);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, et);
    key.push_back(n == 1 ? 1 : 0);
    return it->second = tf_id(tf, key, 0, [&] {
               return "point " +
                      (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
                      "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
                      (et.empty() ? std::string()
                                  : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
                      (n == 1 ? " (end)" : "");
           });
}

const Vector2d& Growth2d::position(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

double Growth2d::dist(const size_t v)
{
    return dist_at(position(v));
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

const Growth2d::VertexF& Growth2d::f_at(const size_t v)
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
        m.contact = label_v(v) == 1 && m_I0.on_touching_part(m.p);
    }
    return m;
}

bool Growth2d::beyond(const size_t v)
{
    return f_at(v).side == grow_exact::Side::Beyond;
}

bool Growth2d::fixed_input_vertex(const size_t v)
{
    return m_I0.has_forbidden() && label_v(v) == 1 && beyond(v);
}

bool Growth2d::off_level_set(const size_t v)
{
    if (!inO_v(v) || f_at(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v))
        return false;
    const std::vector<size_t> fs = fids_at(v);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !inO_f(f); });
}

size_t Growth2d::eid_of(const E2& e)
{
    return m_mesh.edge_id_from_simplex(simplex::Edge(e[0], e[1]));
}

Growth2d::F3 Growth2d::sorted_tri(const size_t f)
{
    return sorted<3>(m_mesh.oriented_tri_vids(f));
}

std::array<Growth2d::E2, 3> Growth2d::edges_of(const F3& f)
{
    return {{{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
}

std::vector<size_t> Growth2d::fids_at(const size_t v)
{
    return m_mesh.get_one_ring_fids_for_vertex(v);
}

std::vector<size_t> Growth2d::fids_at(const E2& e)
{
    return m_mesh.get_incident_fids_for_edge(e[0], e[1]);
}

std::vector<size_t> Growth2d::link(const size_t v)
{
    std::vector<size_t> ring = m_mesh.get_one_ring_vids_for_vertex_duplicate(v);
    vector_unique(ring);
    set_erase(ring, v); // the engine's list has v in it
    return ring;
}

std::vector<size_t> Growth2d::all_vids()
{
    std::vector<size_t> vs;
    for (const Tuple& v : m_mesh.get_vertices()) vs.push_back(v.vid(m_mesh));
    return vs;
}

std::vector<Growth2d::E2> Growth2d::all_edges()
{
    std::vector<E2> es;
    for (const Tuple& e : m_mesh.get_edges())
        es.push_back(sorted<2>({{e.vid(m_mesh), e.switch_vertex(m_mesh).vid(m_mesh)}}));
    return es;
}

std::vector<size_t> Growth2d::all_fids()
{
    std::vector<size_t> fs;
    for (const Tuple& f : m_mesh.get_faces()) fs.push_back(f.fid(m_mesh));
    return fs;
}

bool Growth2d::is_live(const size_t v)
{
    return v < m_mesh.vert_capacity() && m_mesh.tuple_from_vertex(v).is_valid(m_mesh);
}

int& Growth2d::label_f(const size_t f)
{
    return m_mesh.m_face_extra[f].label;
}

int& Growth2d::label_e(const E2& e)
{
    return m_mesh.m_edge_extra[eid_of(e)].label;
}

int& Growth2d::label_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label;
}

bool Growth2d::inO_f(const size_t f)
{
    return label_f(f) != 0;
}

bool Growth2d::inO_e(const E2& e)
{
    return label_e(e) != 0;
}

bool Growth2d::inO_v(const size_t v)
{
    return label_v(v) != 0;
}

// Read from the triangles at v alone: O is closed, so if all of them are in O, every edge at v is.
bool Growth2d::on_front(const size_t v)
{
    if (!inO_v(v)) return false;
    if (m_mesh.vertex_is_on_domain_boundary(v)) return true;
    const std::vector<size_t> fs = fids_at(v);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !inO_f(f); });
}

bool Growth2d::front_edge(const E2& e)
{
    size_t n = 0;
    for (const size_t f : fids_at(e)) n += inO_f(f);
    return n == 1;
}

std::vector<Growth2d::E2> Growth2d::front_edges()
{
    std::vector<E2> es = all_edges();
    std::erase_if(es, [&](const E2& e) { return !front_edge(e); });
    return es;
}

std::vector<Growth2d::E2> Growth2d::front_edges_at(const std::vector<size_t>& vs)
{
    std::vector<E2> es;
    for (const size_t v : vs)
        for (const size_t y : link(v))
            if (front_edge({{v, y}})) es.push_back(sorted<2>({{v, y}}));
    vector_unique(es);
    return es;
}

std::set<size_t> Growth2d::folds_among(const std::vector<size_t>& vs)
{
    std::set<size_t> folds;
    for (const size_t v : vs) {
        std::vector<std::pair<E2, Vector2d>>
            es; // the front edges at v, with their normals out of O
        for (const size_t x : link(v)) {
            const Tuple e = m_mesh.get_tuple_from_edge(simplex::Edge(v, x));
            const size_t a = e.vid(m_mesh), b = e.switch_vertex(m_mesh).vid(m_mesh);
            Vector2d n;
            if (m_mesh.edge_is_offset_surface_live(e) && m_mesh.front_edge_out_normal(a, b, n))
                es.push_back({{{a, b}}, n});
        }
        if (es.size() != 2) continue;
        const auto field_angle = [&](const int k) {
            const E2& e = es[size_t(k)].first;
            return m_mesh.front_edge_field_angle(e[0], e[1]);
        };
        const double angle = m_mesh.m_offset_params.foldover_angle;
        if (m_mesh.fold_test(es[0].second, es[1].second, field_angle, angle) == FoldTest::fold)
            folds.insert(v);
    }
    return folds;
}

std::set<size_t> Growth2d::reachable_folds(const std::vector<size_t>& vs)
{
    std::set<size_t> folds = folds_among(vs);
    std::erase_if(folds, [&](const size_t v) {
        const std::vector<size_t> fs = fids_at(v);
        return std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
            return forbidden_in_gap(f) || (open_cell(f) && gap_kind(f) == GapKind::Forbidden);
        });
    });
    return folds;
}

bool Growth2d::allowed(const int feature)
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) > 0);
    return !m_forbidden[size_t(feature)];
}

bool Growth2d::allowed_f(const size_t f)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_f(m_tfs, f));
}

bool Growth2d::allowed_e(const E2& e)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_e(m_tfs, e[0], e[1]));
}

bool Growth2d::allowed_v(const size_t v)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_v(m_tfs, v));
}

bool Growth2d::has_forbidden_face(const size_t f)
{
    const F3 q = sorted_tri(f);
    for (const E2& e : edges_of(q))
        if (!allowed_e(e)) return true;
    return std::any_of(q.begin(), q.end(), [&](const size_t v) { return !allowed_v(v); });
}

bool Growth2d::claimed_forbidden(const size_t f)
{
    return label_f(f) == 2 && (!allowed_f(f) || has_forbidden_face(f));
}

bool Growth2d::in_lower_input_e(const E2& e)
{
    if (label_e(e) != 1) return false;
    const std::vector<size_t> fs = fids_at(e);
    return std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return label_f(f) == 1; });
}

bool Growth2d::in_lower_input_v(const size_t v)
{
    if (label_v(v) != 1) return false;
    const std::vector<size_t> ys = link(v);
    return std::any_of(ys.begin(), ys.end(), [&](const size_t y) {
        return in_lower_input_e({{v, y}});
    });
}

bool Growth2d::links_ok(const std::vector<size_t>& T)
{
    const auto in_O = [&](const size_t f) { return inO_f(f); };
    std::set<size_t> vs;
    for (const size_t f : T)
        for (const size_t v : m_mesh.oriented_tri_vids(f)) vs.insert(v);
    return std::all_of(vs.begin(), vs.end(), [&](const size_t v) {
        return in_lower_input_v(v) ||
               utils::vertex_is_manifold(m_mesh, m_mesh.tuple_from_vertex(v), in_O);
    });
}

// The set is a graph: contractible iff it is connected and V - E = 1.
bool Growth2d::meeting_set_ok(const std::vector<size_t>& T)
{
    if (m_self_touch) return true;
    std::map<size_t, size_t> vs; // each vertex's number
    std::set<E2> es;
    for (const size_t f : T) {
        const F3 q = sorted_tri(f);
        for (const size_t v : q)
            if (inO_v(v)) vs.emplace(v, vs.size());
        for (const E2& e : edges_of(q))
            if (inO_e(e)) es.insert(e);
    }
    if (vs.size() != es.size() + 1) return false;
    label_change::detail::UnionFind parts(vs.size());
    for (const E2& e : es) parts.join(vs.at(e[0]), vs.at(e[1]));
    for (size_t i = 1; i < vs.size(); ++i)
        if (parts.find(i) != parts.find(0)) return false;
    return true;
}

// O stays pure: an edge or a vertex of a triangle given up that is not in I goes when no triangle
// of O is left at it. The meeting set is read while T is off O.
bool Growth2d::relabel(const std::vector<size_t>& T, const bool claim)
{
    if (claim && !meeting_set_ok(T)) return false;
    const int from = claim ? 0 : 2, to = claim ? 2 : 0;
    std::vector<int*> changed;
    const auto change = [&](int& label) {
        label = to;
        changed.push_back(&label);
    };
    const auto none_in_O = [&](const std::vector<size_t>& fs) {
        return std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return inO_f(f); });
    };
    for (const size_t f : T) change(label_f(f));
    for (const size_t f : T) {
        const F3 q = sorted_tri(f);
        for (const E2& e : edges_of(q))
            if (int& x = label_e(e); x == from && (claim || none_in_O(fids_at(e)))) change(x);
        for (const size_t v : q)
            if (int& x = label_v(v); x == from && (claim || none_in_O(fids_at(v)))) change(x);
    }
    if (links_ok(T) && (claim || meeting_set_ok(T))) return true;
    for (int* label : changed) *label = from;
    return false;
}

} // namespace wmtk::components::topological_offset
