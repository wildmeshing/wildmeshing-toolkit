// The framework of the growth loop on tet meshes: the tracked features and their permission, the
// simplices and their labels, and the test that O keeps its topology. The 2D twin is
// GrowthScaffold2d.cpp.
#include "GrowthScaffold3d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ManifoldCheck.hpp>

#include <algorithm>
#include <limits>

namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
} // namespace

namespace wmtk::components::topological_offset {

GrowthScaffold3d::GrowthScaffold3d(TopoOffsetTetMesh& mesh)
    : m_mesh(mesh)
    , m_l_exact(mesh.m_offset_params.t_ops_growth_termination_len)
    , m_group(entry_groups(mesh.m_offset_params.offsets.size(), mesh.m_shared_vertex_entries))
    , m_self_touch(may_touch_itself(mesh.m_offset_params))
    , m_forbid_names(read_forbidden(mesh.m_offset_params, mesh.m_tag_name_to_id))
{}

void GrowthScaffold3d::read_features()
{
    const Parameters& params = m_mesh.m_offset_params;
    // This reads every feature, so a name in the config that no feature has is found here.
    const auto counts = feature_counts();
    check_feature_names("EXPERIMENTAL_t_ops_allow_contact", m_tfs, m_forbid_names);
    if (params.debug_output)
        write_features(params.output_path + "_grow_features.json", m_tfs, m_forbid_names, counts);
}

void GrowthScaffold3d::forget_features()
{
    m_tfs.of_v.clear();
    m_tfs.of_e.clear();
    m_tfs.of_f.clear();
    m_tfs.of_t.clear();
    m_forbidden_face_memo.clear();
    m_large_memo.clear();
}

void GrowthScaffold3d::forget_changes()
{
    m_changed.assign(m_mesh.vert_capacity(), Changed());
}

bool GrowthScaffold3d::may_need_gap_cut(const size_t s)
{
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(s);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) {
        return has_forbidden_face(t) || touched(s, t);
    });
}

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
        const auto s = *sides.begin();
        FKey key{0};
        put_set(key, s);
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

const Vector3d& GrowthScaffold3d::position(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

// TetMesh::Tuple::eid(), the lowest tet at both ends times 6 plus the edge's local index there,
// read by merging the ends' sorted tet lists: tuple_from_edge() builds the whole list first.
size_t GrowthScaffold3d::eid_of(const size_t a, const size_t b)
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

size_t GrowthScaffold3d::fid_of(const F3& f)
{
    return std::get<1>(m_mesh.tuple_from_face(f));
}

GrowthScaffold3d::T4 GrowthScaffold3d::sorted_tet(const size_t tid)
{
    return sorted<4>(m_mesh.oriented_tet_vids(tid));
}

GrowthScaffold3d::F3 GrowthScaffold3d::face_opposite(const size_t v, const size_t t)
{
    const T4 q = sorted_tet(t);
    F3 f;
    std::copy_if(q.begin(), q.end(), f.begin(), [&](const size_t x) { return x != v; });
    return f;
}

std::array<GrowthScaffold3d::F3, 4> GrowthScaffold3d::faces_of(const T4& t)
{
    return {
        {{{t[0], t[1], t[2]}}, {{t[0], t[1], t[3]}}, {{t[0], t[2], t[3]}}, {{t[1], t[2], t[3]}}}};
}

std::array<E2, 6> GrowthScaffold3d::edges_of_tet(const T4& t)
{
    return {
        {{{t[0], t[1]}},
         {{t[0], t[2]}},
         {{t[0], t[3]}},
         {{t[1], t[2]}},
         {{t[1], t[3]}},
         {{t[2], t[3]}}}};
}

std::array<E2, 3> GrowthScaffold3d::edges_of_face(const F3& f)
{
    return {{{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
}

std::vector<size_t> GrowthScaffold3d::tids_at(const size_t v)
{
    return m_mesh.get_one_ring_tids_for_vertex(v);
}

std::vector<size_t> GrowthScaffold3d::tids_at_edge(const size_t a, const size_t b)
{
    return m_mesh.get_incident_tids_for_edge(a, b);
}

std::vector<size_t> GrowthScaffold3d::tids_at_face(const F3& f)
{
    return m_mesh.tets_of_face(f);
}

std::vector<GrowthScaffold3d::F3> GrowthScaffold3d::faces_at_edge(const size_t a, const size_t b)
{
    std::set<F3> fs;
    for (const size_t t : tids_at_edge(a, b))
        for (const size_t x : m_mesh.oriented_tet_vids(t))
            if (x != a && x != b) fs.insert(sorted<3>({{a, b, x}}));
    return std::vector<F3>(fs.begin(), fs.end());
}

std::vector<size_t> GrowthScaffold3d::link(const size_t v)
{
    return m_mesh.get_one_ring_vids_for_vertex(v);
}

std::vector<size_t> GrowthScaffold3d::all_vids()
{
    return m_mesh.all_vertex_ids();
}

std::vector<E2> GrowthScaffold3d::all_edges()
{
    std::vector<E2> es;
    for (const Tuple& e : m_mesh.get_edges())
        es.push_back(sorted<2>({{e.vid(m_mesh), e.switch_vertex(m_mesh).vid(m_mesh)}}));
    return es;
}

std::vector<GrowthScaffold3d::F3> GrowthScaffold3d::all_faces()
{
    std::vector<F3> fs;
    for (const Tuple& f : m_mesh.get_faces()) fs.push_back(sorted<3>(m_mesh.get_face_vids(f)));
    return fs;
}

std::vector<size_t> GrowthScaffold3d::all_tids()
{
    std::vector<size_t> ts;
    for (const Tuple& t : m_mesh.get_tets()) ts.push_back(t.tid(m_mesh));
    return ts;
}

bool GrowthScaffold3d::is_live(const size_t v)
{
    return v < m_mesh.vert_capacity() && m_mesh.tuple_from_vertex(v).is_valid(m_mesh);
}

int& GrowthScaffold3d::label_t(const size_t t)
{
    return m_mesh.m_tet_attribute[t].label;
}

int& GrowthScaffold3d::label_f(const F3& f)
{
    return m_mesh.m_face_extra[fid_of(f)].label;
}

int& GrowthScaffold3d::label_e(const E2& e)
{
    return m_mesh.m_edge_attribute[eid_of(e[0], e[1])].label;
}

int& GrowthScaffold3d::label_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label;
}

bool GrowthScaffold3d::inO_t(const size_t t)
{
    return label_t(t) != 0;
}

bool GrowthScaffold3d::inO_f(const F3& f)
{
    return label_f(f) != 0;
}

bool GrowthScaffold3d::inO_e(const size_t a, const size_t b)
{
    return label_e({{a, b}}) != 0;
}

bool GrowthScaffold3d::inO_v(const size_t v)
{
    return label_v(v) != 0;
}

// Read from the tets at v alone: O is closed, so if every tet at v is in O, every simplex at v is.
bool GrowthScaffold3d::on_front(const size_t v)
{
    if (!inO_v(v)) return false;
    if (m_mesh.vertex_is_on_domain_boundary(v)) return true;
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(v);
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return !inO_t(t); });
}

bool GrowthScaffold3d::front_face(const F3& f)
{
    size_t n = 0;
    for (const size_t t : tids_at_face(f)) n += inO_t(t);
    return n == 1;
}

std::pair<std::vector<E2>, std::vector<GrowthScaffold3d::F3>> GrowthScaffold3d::front_simplices(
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

std::set<E2> GrowthScaffold3d::folds_among(const std::vector<E2>& es)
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

bool GrowthScaffold3d::allowed(const int feature)
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) > 0);
    return !m_forbidden[size_t(feature)];
}

bool GrowthScaffold3d::allowed_t(const size_t t)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_t(m_tfs, t));
}

bool GrowthScaffold3d::allowed_f(const F3& f)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_f(m_tfs, f));
}

bool GrowthScaffold3d::allowed_e(const E2& e)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_e(m_tfs, e[0], e[1]));
}

bool GrowthScaffold3d::allowed_v(const size_t v)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_v(m_tfs, v));
}

bool GrowthScaffold3d::has_forbidden_face(const size_t t)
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

bool GrowthScaffold3d::in_lower_input_f(const F3& f)
{
    if (label_f(f) != 1) return false;
    for (const size_t t : tids_at_face(f))
        if (label_t(t) == 1) return false;
    return true;
}

bool GrowthScaffold3d::in_lower_input_e(const E2& e)
{
    if (label_e(e) != 1) return false;
    const std::vector<size_t> ts = tids_at_edge(e[0], e[1]);
    if (std::none_of(ts.begin(), ts.end(), [&](const size_t t) { return label_t(t) == 1; }))
        return true;
    // an edge of a tet of I that is also on a triangle of I_{<k}
    const std::vector<F3> fs = faces_at_edge(e[0], e[1]);
    return std::any_of(fs.begin(), fs.end(), [&](const F3& f) { return in_lower_input_f(f); });
}

bool GrowthScaffold3d::in_lower_input_v(const size_t v)
{
    if (label_v(v) != 1) return false;
    const std::vector<size_t> ys = link(v);
    return std::any_of(ys.begin(), ys.end(), [&](const size_t y) {
        return in_lower_input_e(sorted<2>({{v, y}}));
    });
}

// At an edge between two vertices of I_{<k} O's link is an arc, a circle or empty: else O could
// touch itself along that edge.
bool GrowthScaffold3d::links_ok(const std::vector<size_t>& T)
{
    const auto in_O = [&](const size_t t) { return inO_t(t); };
    std::set<size_t> vs, lower;
    for (const size_t t : T)
        for (const size_t v : m_mesh.oriented_tet_vids(t)) vs.insert(v);
    for (const size_t v : vs)
        if (std::optional<bool>& x = m_changed[v].lower; x ? *x : *(x = in_lower_input_v(v)))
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

bool GrowthScaffold3d::acyclic(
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
bool GrowthScaffold3d::meeting_set_ok(const std::vector<size_t>& T)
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
bool GrowthScaffold3d::relabel(const std::vector<size_t>& T, const bool claim)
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
                for (const size_t v : q) m_changed[v].star_changed = m_changes;
    return true;
}

void GrowthScaffold3d::label_input()
{
    const auto to_1 = [](int& label) { label = label != 0; };
    for (const size_t v : all_vids()) {
        to_1(m_mesh.m_vertex_extra[v].label);
        if (label_v(v) == 1)
            m_mesh.m_vertex_extra[v].offset = int(m_group[size_t(m_mesh.m_vertex_extra[v].offset)]);
    }
    m_mesh.m_shared_vertex_entries.clear(); // they are one group now
    for (const E2& e : all_edges()) to_1(m_mesh.m_edge_attribute[eid_of(e[0], e[1])].label);
    for (const F3& f : all_faces()) to_1(m_mesh.m_face_extra[fid_of(f)].label);
    for (const size_t t : all_tids()) to_1(m_mesh.m_tet_attribute[t].label);
}

// The engine keeps a tracked face within the envelopes of the start boundaries whose labels it
// carries. So a face of I is kept near I if a label of its own is on no tracked face off I; between
// two tets of I, f = 0 anyway. Any other (I an intersection or a difference of tags) gets the
// label.
void GrowthScaffold3d::add_input_envelope()
{
    const LabelId l_I = LabelId(m_mesh.m_input_envelopes.size());
    std::vector<char> off_I(l_I, 0); // per label: a tracked face off I carries it
    std::vector<size_t> on_I;
    std::vector<Eigen::Vector3i> triangles;
    std::vector<size_t> open;
    for (const bool in_I : {false, true}) {
        for (const F3& f : all_faces()) {
            const size_t fid = fid_of(f);
            if (!m_mesh.m_face_attribute[fid].m_is_surface_fs || (label_f(f) == 1) != in_I)
                continue;
            const LabelIds& ls = m_mesh.m_face_attribute[fid].labels();
            if (!in_I) {
                for (const LabelId l : ls) off_I[l] = 1;
                continue;
            }
            triangles.emplace_back(int(f[0]), int(f[1]), int(f[2]));
            const auto ts = tids_at_face(f);
            if (std::all_of(ls.begin(), ls.end(), [&](const LabelId l) { return off_I[l]; }) &&
                std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return label_t(t) != 1; }))
                open.push_back(fid);
        }
    }
    if (open.empty()) return;
    for (const size_t fid : open) m_mesh.m_face_attribute[fid].labels_mut().insert(l_I);
    std::vector<Vector3d> V(m_mesh.vert_capacity());
    for (size_t v = 0; v < V.size(); ++v) V[v] = position(v);
    std::vector<std::shared_ptr<Envelope>> members;
    for (size_t l = 0; l < l_I; ++l) members.push_back(m_mesh.m_input_envelopes.member(l));
    members.push_back(std::make_shared<Envelope>(/*exact=*/true));
    members.back()->init(V, triangles, m_mesh.m_envelope_eps);
    m_mesh.m_input_envelopes.set(std::move(members));
}

void GrowthScaffold3d::check_input()
{
    for (const size_t v : all_vids())
        if (m_mesh.vertex_is_on_domain_boundary(v) && in_lower_input_v(v))
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: vertex {} at ({:.6g}, {:.6g}, {:.6g}), of an edge or a "
                "triangle of the input complex that is in none of its tetrahedra, lies on the "
                "boundary of the domain; the outside of the domain is forbidden, and the rules are "
                "not stated there",
                v,
                position(v)[0],
                position(v)[1],
                position(v)[2]);
}

void GrowthScaffold3d::changed_at(const std::vector<size_t>& vs)
{
    ++m_changes;
    m_changed.resize(m_mesh.vert_capacity());
    for (const size_t v : vs) m_changed[v].tets_changed = m_changed[v].star_changed = m_changes;
}

std::vector<GrowthScaffold3d::T4> GrowthScaffold3d::tets_at(const std::vector<Vector3d>& xs)
{
    std::vector<double> best(xs.size(), -inf);
    std::vector<T4> at(xs.size());
    for (const size_t t : all_tids()) {
        const T4 q = m_mesh.oriented_tet_vids(t);
        Eigen::Matrix3d M;
        for (int i = 0; i < 3; ++i) M.col(i) = position(q[size_t(i) + 1]) - position(q[0]);
        const Eigen::Matrix3d inverse = M.inverse();
        for (size_t k = 0; k < xs.size(); ++k) {
            const Vector3d b = inverse * (xs[k] - position(q[0]));
            const double m = std::min(b.minCoeff(), 1 - b.sum());
            if (m > best[k]) {
                best[k] = m;
                at[k] = q;
            }
        }
    }
    return at;
}

std::vector<std::array<size_t, 4>> GrowthScaffold3d::feature_counts()
{
    std::vector<std::array<size_t, 4>> counts;
    const auto add = [&](const int feature, const size_t dim) {
        counts.resize(m_tfs.names.size(), {{0, 0, 0, 0}});
        ++counts[size_t(feature)][dim];
    };
    for (const size_t t : all_tids()) add(m_mesh.tracked_feature_t(m_tfs, t), 3);
    for (const F3& f : all_faces()) add(m_mesh.tracked_feature_f(m_tfs, f), 2);
    for (const E2& e : all_edges()) add(m_mesh.tracked_feature_e(m_tfs, e[0], e[1]), 1);
    for (const size_t v : all_vids()) add(m_mesh.tracked_feature_v(m_tfs, v), 0);
    return counts;
}

// The split hook places the new vertex as the engine's split does (place_split_vertex_at()). A
// vertex made takes an id larger than every other: all that is kept by id relies on it.
size_t GrowthScaffold3d::split_edge(const E2& e, const Rational& t)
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
size_t GrowthScaffold3d::split_face(const F3& f, const Vector3r& x)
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

// s reaches the simplices of Cl St(s) in O that a simplex of O at s holds. O is closed: an edge or
// a triangle in O has its vertices in O, which are read first.
bool GrowthScaffold3d::touched_v(const size_t s, const size_t v)
{
    return !m_self_touch && v != s && inO_v(v) && !inO_e(s, v);
}

bool GrowthScaffold3d::touched_e(const size_t s, const E2& e)
{
    return !m_self_touch && e[0] != s && e[1] != s && inO_v(e[0]) && inO_v(e[1]) &&
           inO_e(e[0], e[1]) && !inO_f({{s, e[0], e[1]}});
}

bool GrowthScaffold3d::touched_f(const size_t t, const F3& f)
{
    return !m_self_touch && !inO_t(t) &&
           std::all_of(f.begin(), f.end(), [&](const size_t v) { return inO_v(v); }) && inO_f(f);
}

bool GrowthScaffold3d::touched(const size_t s, const size_t t)
{
    if (m_self_touch || inO_t(t)) return false;
    const F3 f = face_opposite(s, t);
    const auto es = edges_of_face(f);
    return std::any_of(f.begin(), f.end(), [&](const size_t v) { return touched_v(s, v); }) ||
           std::any_of(es.begin(), es.end(), [&](const E2& e) { return touched_e(s, e); }) ||
           touched_f(t, f);
}

bool GrowthScaffold3d::claimable(const size_t s, const size_t t)
{
    return allowed_t(t) && !has_forbidden_face(t) && !touched(s, t);
}

template <size_t N>
bool GrowthScaffold3d::on_allowed_tet(const std::array<size_t, N>& x)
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
bool GrowthScaffold3d::permission_counts(
    const std::array<size_t, N>& x,
    const std::optional<std::vector<size_t>>& beyond)
{
    if (!beyond) return true;
    return std::none_of(
               x.begin(),
               x.end(),
               [&](const size_t v) {
                   return std::binary_search(beyond->begin(), beyond->end(), v);
               }) &&
           on_allowed_tet(x);
}

bool GrowthScaffold3d::forbidden_v(
    const size_t s,
    const size_t v,
    const std::optional<std::vector<size_t>>& beyond)
{
    return touched_v(s, v) ||
           (!allowed_v(v) && permission_counts(std::array<size_t, 1>{{v}}, beyond));
}

bool GrowthScaffold3d::forbidden_e(
    const size_t s,
    const E2& e,
    const std::optional<std::vector<size_t>>& beyond)
{
    return touched_e(s, e) || (!allowed_e(e) && permission_counts(e, beyond));
}

bool GrowthScaffold3d::forbidden_f(const F3& f, const std::optional<std::vector<size_t>>& beyond)
{
    return !allowed_f(f) && permission_counts(f, beyond);
}

bool GrowthScaffold3d::large(const size_t t)
{
    const T4 q = sorted_tet(t);
    const auto [it, unread] = m_large_memo.try_emplace(q);
    if (unread) {
        std::array<Vector3r, 4> x;
        for (size_t i = 0; i < 4; ++i) x[i] = m_mesh.m_vertex_attribute[q[i]].pos();
        it->second = grow_exact::size_sign(x, m_l_exact) >= 0;
    }
    return it->second;
}

// It counts the allowed simplices of St(s) that are on an allowed tet, have a face forbidden
// relative to s and are not smaller than l: a tet's size is the diameter of its inscribed ball; a
// lower simplex is smaller than l if every tet at it is. For one with such a face through s, every
// edge (s, w) of it is split; for any other, the edges (s, w) to that face, and its edges off s
// that are allowed and have a forbidden end.
GapCut GrowthScaffold3d::gap_cut_due(
    const size_t s,
    const std::optional<std::vector<size_t>>& beyond)
{
    if (!may_need_gap_cut(s)) return {};
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(s);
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
        of_v.push_back(
            {forbidden_v(s, v, beyond), forbidden_e(s, sorted<2>({{s, v}}), beyond), false});
    for (const E2& e : es)
        of_e.push_back(
            {forbidden_e(s, e, beyond), forbidden_f(sorted<3>({{s, e[0], e[1]}}), beyond), false});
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
    const bool through_s = forbidden_v(s, s, beyond);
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
        if (touched_f(t, f) || forbidden_f(f, beyond)) w.assign(f.begin(), f.end());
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

bool GrowthScaffold3d::gap_cut(const size_t s, const std::optional<std::vector<size_t>>& beyond)
{
    const GapCut g = gap_cut_due(s, beyond);
    const Rational at(gap_cut_at);
    for (const size_t w : g.w) split_edge({{s, w}}, at);
    for (const E2& e : g.opposite) split_edge(e, at);
    return g.n > 0;
}

void GrowthScaffold3d::write_frame(const std::string& path, const Eigen::VectorXd& f)
{
    const std::vector<size_t> vs = all_vids();
    std::vector<int> row(m_mesh.vert_capacity(), -1);
    Eigen::MatrixXd V(vs.size(), 3);
    for (size_t i = 0; i < vs.size(); ++i) {
        row[vs[i]] = int(i);
        V.row(i) = position(vs[i]);
    }
    std::vector<FrameCell> cells;
    for (const size_t t : all_tids()) {
        const T4 q = m_mesh.oriented_tet_vids(t);
        const int feature = m_mesh.tracked_feature_t(m_tfs, t);
        cells.push_back(
            {{row[q[0]], row[q[1]], row[q[2]], row[q[3]]}, label_t(t), !allowed(feature), feature});
    }
    const auto add = [&](const std::vector<int>& x,
                         const int label,
                         const int feature,
                         const std::vector<size_t>& ts) {
        const bool on_tet =
            std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return inO_t(t); });
        if (label != 0 ? !on_tet : !allowed(feature))
            cells.push_back({x, label, !allowed(feature), feature});
    };
    for (const F3& g : all_faces())
        add({row[g[0]], row[g[1]], row[g[2]]},
            label_f(g),
            m_mesh.tracked_feature_f(m_tfs, g),
            tids_at_face(g));
    for (const E2& e : all_edges())
        add({row[e[0]], row[e[1]]},
            label_e(e),
            m_mesh.tracked_feature_e(m_tfs, e[0], e[1]),
            tids_at_edge(e[0], e[1]));
    for (const size_t v : vs)
        add({row[v]}, label_v(v), m_mesh.tracked_feature_v(m_tfs, v), tids_at(v));
    write_growth_frame(path, V, f, cells);
}

} // namespace wmtk::components::topological_offset
