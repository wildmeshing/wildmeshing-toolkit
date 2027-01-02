// The framework of the growth loop on triangle meshes: the tracked features and their
// permission, the simplices and their labels, and the test that O keeps its topology.
// The 3D twin is GrowthScaffold3d.cpp.
#include "GrowthScaffold2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ManifoldCheck.hpp>

#include <algorithm>
#include <limits>

namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
} // namespace

namespace wmtk::components::topological_offset {

GrowthScaffold2d::GrowthScaffold2d(TopoOffsetTriMesh& mesh)
    : m_mesh(mesh)
    , m_l_exact(mesh.m_offset_params.t_ops_growth_termination_len)
    , m_group(entry_groups(mesh.m_offset_params.offsets.size(), mesh.m_shared_vertex_entries))
    , m_self_touch(may_touch_itself(mesh.m_offset_params))
    , m_forbid_names(read_forbidden(mesh.m_offset_params, mesh.m_tag_name_to_id))
{}

void GrowthScaffold2d::read_features()
{
    const Parameters& params = m_mesh.m_offset_params;
    // This reads every feature, so a name in the config that no feature has is found here.
    const auto counts = feature_counts();
    check_feature_names("EXPERIMENTAL_t_ops_allow_contact", m_tfs, m_forbid_names);
    if (params.debug_output)
        write_features(params.output_path + "_grow_features.json", m_tfs, m_forbid_names, counts);
}

void GrowthScaffold2d::forget_features()
{
    m_tfs.of_v.clear();
    m_tfs.of_e.clear();
    m_tfs.of_f.clear();
}

// The tracked features (TrackedFeatures.hpp): 0 a region, 1 a curve, 2 a point.
int TopoOffsetTriMesh::tracked_feature_f(TrackedFeatures& tf, const size_t fid)
{
    const auto [it, unread] = tf.of_f.try_emplace(sorted<3>(oriented_tri_vids(fid)));
    if (!unread) return it->second;
    const auto s = tf_cell_set(m_face_attribute[fid].tags);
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
    for (const size_t fid : fids) sides.insert(tf_cell_set(m_face_attribute[fid].tags));
    if (fids.size() < 2) sides.insert({-1});
    const std::vector<int64_t> tags =
        tf_cell_set(edge_own_tags_held(get_tuple_from_edge(simplex::Edge(a, b))));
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
        if (vertex_has_point(v, bit)) pts.push_back(id);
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
        for (const size_t fid : fids) around.insert(tf_cell_set(m_face_attribute[fid].tags));
        if (fids.size() < 2) around.insert({-1});
        if (tf.dims[size_t(fe)] == 1) {
            ++n;
            curves.insert(fe);
            const CellTag own = edge_own_tags_held(e);
            etags.insert(own.begin(), own.end());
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

const Vector2d& GrowthScaffold2d::position(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

size_t GrowthScaffold2d::eid_of(const E2& e)
{
    return m_mesh.edge_id_from_simplex(simplex::Edge(e[0], e[1]));
}

GrowthScaffold2d::F3 GrowthScaffold2d::sorted_tri(const size_t f)
{
    return sorted<3>(m_mesh.oriented_tri_vids(f));
}

std::array<E2, 3> GrowthScaffold2d::edges_of(const F3& f)
{
    return {{{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
}

std::vector<size_t> GrowthScaffold2d::fids_at(const size_t v)
{
    return m_mesh.get_one_ring_fids_for_vertex(v);
}

std::vector<size_t> GrowthScaffold2d::fids_at(const E2& e)
{
    return m_mesh.get_incident_fids_for_edge(e[0], e[1]);
}

std::vector<size_t> GrowthScaffold2d::link(const size_t v)
{
    std::vector<size_t> ring = m_mesh.get_one_ring_vids_for_vertex_duplicate(v);
    vector_unique(ring);
    set_erase(ring, v); // the engine's list has v in it
    return ring;
}

std::vector<size_t> GrowthScaffold2d::all_vids()
{
    return m_mesh.all_vertex_ids();
}

std::vector<E2> GrowthScaffold2d::all_edges()
{
    std::vector<E2> es;
    for (const Tuple& e : m_mesh.get_edges())
        es.push_back(sorted<2>({{e.vid(m_mesh), e.switch_vertex(m_mesh).vid(m_mesh)}}));
    return es;
}

std::vector<size_t> GrowthScaffold2d::all_fids()
{
    std::vector<size_t> fs;
    for (const Tuple& f : m_mesh.get_faces()) fs.push_back(f.fid(m_mesh));
    return fs;
}

bool GrowthScaffold2d::is_live(const size_t v)
{
    return v < m_mesh.vert_capacity() && m_mesh.tuple_from_vertex(v).is_valid(m_mesh);
}

int& GrowthScaffold2d::label_f(const size_t f)
{
    return m_mesh.m_face_extra[f].label;
}

int& GrowthScaffold2d::label_e(const E2& e)
{
    return m_mesh.m_edge_extra[eid_of(e)].label;
}

int& GrowthScaffold2d::label_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label;
}

bool GrowthScaffold2d::inO_f(const size_t f)
{
    return label_f(f) != 0;
}

bool GrowthScaffold2d::inO_e(const E2& e)
{
    return label_e(e) != 0;
}

bool GrowthScaffold2d::inO_v(const size_t v)
{
    return label_v(v) != 0;
}

// Read from the triangles at v alone: O is closed, so if all of them are in O, every edge at v is.
bool GrowthScaffold2d::on_front(const size_t v)
{
    if (!inO_v(v)) return false;
    if (m_mesh.vertex_is_on_domain_boundary(v)) return true;
    const std::vector<size_t> fs = fids_at(v);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !inO_f(f); });
}

bool GrowthScaffold2d::front_edge(const E2& e)
{
    size_t n = 0;
    for (const size_t f : fids_at(e)) n += inO_f(f);
    return n == 1;
}

std::vector<E2> GrowthScaffold2d::front_edges()
{
    std::vector<E2> es = all_edges();
    std::erase_if(es, [&](const E2& e) { return !front_edge(e); });
    return es;
}

std::vector<E2> GrowthScaffold2d::front_edges_at(const std::vector<size_t>& vs)
{
    std::vector<E2> es;
    for (const size_t v : vs)
        for (const size_t y : link(v))
            if (front_edge({{v, y}})) es.push_back(sorted<2>({{v, y}}));
    vector_unique(es);
    return es;
}

std::set<size_t> GrowthScaffold2d::folds_among(const std::vector<size_t>& vs)
{
    std::set<size_t> folds;
    for (const size_t v : vs)
        if (m_mesh.vertex_is_fold(v)) folds.insert(v);
    return folds;
}

bool GrowthScaffold2d::allowed(const int feature)
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) > 0);
    return !m_forbidden[size_t(feature)];
}

bool GrowthScaffold2d::allowed_f(const size_t f)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_f(m_tfs, f));
}

bool GrowthScaffold2d::allowed_e(const E2& e)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_e(m_tfs, e[0], e[1]));
}

bool GrowthScaffold2d::allowed_v(const size_t v)
{
    return m_forbid_names.empty() || allowed(m_mesh.tracked_feature_v(m_tfs, v));
}

bool GrowthScaffold2d::has_forbidden_face(const size_t f)
{
    const F3 q = sorted_tri(f);
    for (const E2& e : edges_of(q))
        if (!allowed_e(e)) return true;
    return std::any_of(q.begin(), q.end(), [&](const size_t v) { return !allowed_v(v); });
}

bool GrowthScaffold2d::in_lower_input_e(const E2& e)
{
    if (label_e(e) != 1) return false;
    const std::vector<size_t> fs = fids_at(e);
    return std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return label_f(f) == 1; });
}

bool GrowthScaffold2d::in_lower_input_v(const size_t v)
{
    if (label_v(v) != 1) return false;
    const std::vector<size_t> ys = link(v);
    return std::any_of(ys.begin(), ys.end(), [&](const size_t y) {
        return in_lower_input_e({{v, y}});
    });
}

bool GrowthScaffold2d::links_ok(const std::vector<size_t>& T)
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
bool GrowthScaffold2d::meeting_set_ok(const std::vector<size_t>& T)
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
bool GrowthScaffold2d::relabel(const std::vector<size_t>& T, const bool claim)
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

void GrowthScaffold2d::label_input()
{
    const auto to_1 = [](int& label) { label = label != 0; };
    for (const size_t v : all_vids()) {
        to_1(m_mesh.m_vertex_extra[v].label);
        if (label_v(v) == 1)
            m_mesh.m_vertex_extra[v].offset = int(m_group[size_t(m_mesh.m_vertex_extra[v].offset)]);
    }
    m_mesh.m_shared_vertex_entries.clear(); // they are one group now
    for (const E2& e : all_edges()) to_1(m_mesh.m_edge_extra[eid_of(e)].label);
    for (const size_t f : all_fids()) to_1(m_mesh.m_face_extra[f].label);
}

// The engine keeps a tracked edge within the envelopes of the start boundaries whose labels it
// carries. So an edge of I is kept near I if a label of its own is on no tracked edge off I;
// between two triangles of I, f = 0 anyway. Any other (I an intersection or a difference of tags)
// gets the label.
void GrowthScaffold2d::add_input_envelope()
{
    const LabelId l_I = LabelId(m_mesh.m_tag_label_envelopes.size());
    std::vector<char> off_I(l_I, 0); // per label: a tracked edge off I carries it
    std::vector<Eigen::Vector2i> edges;
    std::vector<E2> open;
    for (const bool in_I : {false, true}) {
        for (const Tuple& t : m_mesh.get_edges()) {
            const E2 e{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}};
            const size_t eid = t.eid(m_mesh);
            if (!m_mesh.m_edge_attribute[eid].m_is_surface_fs || m_mesh.edge_is_offset(eid) ||
                (label_e(e) == 1) != in_I)
                continue;
            const LabelIds ls = m_mesh.held_labels(m_mesh.m_edge_attribute[eid]);
            if (!in_I) {
                for (const LabelId l : ls) off_I[l] = 1;
                continue;
            }
            edges.emplace_back(int(e[0]), int(e[1]));
            const auto fs = fids_at(e);
            if (std::all_of(ls.begin(), ls.end(), [&](const LabelId l) { return off_I[l]; }) &&
                std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return label_f(f) != 1; }))
                open.push_back(e);
        }
    }
    if (open.empty()) return;
    for (const E2& e : open) {
        LabelIds ls = m_mesh.held_labels(m_mesh.m_edge_attribute[eid_of(e)]);
        ls.insert(l_I);
        m_mesh.set_held_labels(m_mesh.m_edge_attribute[eid_of(e)], ls);
        for (const size_t v : e) m_mesh.m_vertex_extra[v].m_boundary_labels.insert(l_I);
    }
    std::vector<Vector2d> V(m_mesh.vert_capacity());
    for (size_t v = 0; v < V.size(); ++v) V[v] = position(v);
    std::vector<std::shared_ptr<Envelope>> members;
    for (size_t l = 0; l < l_I; ++l) members.push_back(m_mesh.m_tag_label_envelopes.member(l));
    members.push_back(std::make_shared<Envelope>(/*exact=*/true));
    members.back()->init(V, edges, m_mesh.m_envelope_eps);
    m_mesh.m_tag_label_envelopes.set(std::move(members));
}

void GrowthScaffold2d::check_input()
{
    for (const size_t v : all_vids())
        if (m_mesh.vertex_is_on_domain_boundary(v) && in_lower_input_v(v))
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: vertex {} at ({:.6g}, {:.6g}), of an edge of the input "
                "complex that is in none of its triangles, lies on the boundary of the domain; the "
                "outside of the domain is forbidden, and the rules are not stated there",
                v,
                position(v)[0],
                position(v)[1]);
}

std::vector<std::pair<GrowthScaffold2d::F3, Vector3d>> GrowthScaffold2d::triangles_at(
    const std::vector<Vector2d>& xs)
{
    std::vector<double> best(xs.size(), -inf);
    std::vector<std::pair<F3, Vector3d>> at(xs.size());
    for (const size_t f : all_fids()) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        Eigen::Matrix2d M;
        for (int i = 0; i < 2; ++i) M.col(i) = position(q[size_t(i) + 1]) - position(q[0]);
        const Eigen::Matrix2d inverse = M.inverse();
        for (size_t k = 0; k < xs.size(); ++k) {
            const Vector2d b = inverse * (xs[k] - position(q[0]));
            const double m = std::min(b.minCoeff(), 1 - b.sum());
            if (m > best[k]) {
                best[k] = m;
                at[k] = {q, {1 - b.sum(), b[0], b[1]}};
            }
        }
    }
    return at;
}

void GrowthScaffold2d::write_frame(const std::string& path, const Eigen::VectorXd& f)
{
    const std::vector<size_t> vs = all_vids();
    std::vector<int> row(m_mesh.vert_capacity(), -1);
    Eigen::MatrixXd V(vs.size(), 2);
    for (size_t i = 0; i < vs.size(); ++i) {
        row[vs[i]] = int(i);
        V.row(i) = position(vs[i]);
    }
    std::vector<FrameCell> cells;
    const auto add = [&](const std::vector<int>& x, const int label, const int feature) {
        cells.push_back({x, label, !allowed(feature), feature});
    };
    for (const size_t t : all_fids()) {
        const F3 q = m_mesh.oriented_tri_vids(t);
        add({row[q[0]], row[q[1]], row[q[2]]}, label_f(t), m_mesh.tracked_feature_f(m_tfs, t));
    }
    for (const E2& e : all_edges())
        add({row[e[0]], row[e[1]]}, label_e(e), m_mesh.tracked_feature_e(m_tfs, e[0], e[1]));
    for (const size_t v : vs) add({row[v]}, label_v(v), m_mesh.tracked_feature_v(m_tfs, v));
    write_growth_frame(path, V, f, cells);
}

std::vector<std::array<size_t, 4>> GrowthScaffold2d::feature_counts()
{
    std::vector<std::array<size_t, 4>> counts;
    const auto add = [&](const int feature, const size_t dim) {
        counts.resize(m_tfs.names.size(), {{0, 0, 0, 0}});
        ++counts[size_t(feature)][dim];
    };
    for (const size_t f : all_fids()) add(m_mesh.tracked_feature_f(m_tfs, f), 2);
    for (const E2& e : all_edges()) add(m_mesh.tracked_feature_e(m_tfs, e[0], e[1]), 1);
    for (const size_t v : all_vids()) add(m_mesh.tracked_feature_v(m_tfs, v), 0);
    return counts;
}

// The split hook places the new vertex as the engine's split does (place_split_vertex_at()). A
// vertex made takes an id larger than every other: all that is kept by id relies on it.
size_t GrowthScaffold2d::split_edge(const E2& e, const Rational& t)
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

// s reaches the simplices of Cl St(s) in O that a simplex of O at s holds.
bool GrowthScaffold2d::touched_v(const size_t s, const size_t v)
{
    return !m_self_touch && v != s && inO_v(v) && !inO_e({{s, v}});
}

bool GrowthScaffold2d::touched_e(const size_t s, const E2& e)
{
    if (m_self_touch || e[0] == s || e[1] == s || !inO_e(e)) return false;
    const std::vector<size_t> fs = fids_at(e);
    return std::none_of(fs.begin(), fs.end(), [&](const size_t f) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        return inO_f(f) && std::find(q.begin(), q.end(), s) != q.end();
    });
}

bool GrowthScaffold2d::touched(const size_t s, const size_t f)
{
    const F3 q = sorted_tri(f);
    const auto es = edges_of(q);
    return std::any_of(es.begin(), es.end(), [&](const E2& e) { return touched_e(s, e); }) ||
           std::any_of(q.begin(), q.end(), [&](const size_t v) { return touched_v(s, v); });
}

bool GrowthScaffold2d::claimable(const size_t s, const size_t f)
{
    return allowed_f(f) && !has_forbidden_face(f) && !touched(s, f);
}

template <size_t N>
bool GrowthScaffold2d::permission_counts(
    const std::array<size_t, N>& x,
    const std::optional<std::vector<size_t>>& beyond)
{
    if (!beyond) return true;
    if (std::any_of(x.begin(), x.end(), [&](const size_t v) {
            return std::binary_search(beyond->begin(), beyond->end(), v);
        }))
        return false;
    const std::vector<size_t> fs = fids_at(x[0]);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        return allowed_f(f) && std::all_of(x.begin(), x.end(), [&](const size_t v) {
                   return std::find(q.begin(), q.end(), v) != q.end();
               });
    });
}

bool GrowthScaffold2d::forbidden_v(
    const size_t s,
    const size_t v,
    const std::optional<std::vector<size_t>>& beyond)
{
    return touched_v(s, v) ||
           (!allowed_v(v) && permission_counts(std::array<size_t, 1>{{v}}, beyond));
}

bool GrowthScaffold2d::forbidden_e(
    const size_t s,
    const E2& e,
    const std::optional<std::vector<size_t>>& beyond)
{
    return touched_e(s, e) || (!allowed_e(e) && permission_counts(e, beyond));
}

bool GrowthScaffold2d::large(const size_t f)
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
GapCut GrowthScaffold2d::gap_cut_due(
    const size_t s,
    const std::optional<std::vector<size_t>>& beyond)
{
    GapCut g;
    const bool through_s = forbidden_v(s, s, beyond);
    for (const size_t x : link(s)) { // the edges (s, x)
        if (!(through_s || forbidden_v(s, x, beyond)) || forbidden_e(s, {{s, x}}, beyond)) continue;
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
        const bool through =
            through_s || forbidden_e(s, {{s, x}}, beyond) || forbidden_e(s, {{s, y}}, beyond);
        const bool forb_x = forbidden_v(s, x, beyond), forb_y = forbidden_v(s, y, beyond),
                   forb_xy = forbidden_e(s, e, beyond);
        if (!(through || forb_x || forb_y || forb_xy) || !large(f)) continue;
        ++g.n;
        if (through || forb_x || forb_xy) g.w.insert(x);
        if (through || forb_y || forb_xy) g.w.insert(y);
        if (!forb_xy && (forb_x || forb_y)) g.opposite.insert(e);
    }
    return g;
}

bool GrowthScaffold2d::gap_cut(const size_t s, const std::optional<std::vector<size_t>>& beyond)
{
    const GapCut g = gap_cut_due(s, beyond);
    const Rational at(gap_cut_at);
    for (const size_t w : g.w) split_edge({{s, w}}, at);
    for (const E2& e : g.opposite) split_edge(e, at);
    return g.n > 0;
}

} // namespace wmtk::components::topological_offset
