// Features, labels and the topology test of O on triangle meshes. The 3D twin is
// GrowthScaffold3d.cpp.
#include "GrowthScaffold2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ManifoldCheck.hpp>
#include <wmtk/utils/SurfaceTopology.hpp>

#include <algorithm>
#include <limits>

namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
} // namespace

namespace wmtk::components::topological_growth {

GrowthScaffold2d::GrowthScaffold2d(GrowthMesh2d& mesh)
    : m_mesh(mesh)
    , m_l_exact(mesh.m_offset_params.min_edge_length)
    , m_group(entry_groups(mesh.m_offset_params.offsets.size(), mesh.m_shared_vertex_entries))
    , m_self_touch(mesh.m_offset_params.self_contact)
    , m_forbid_names(mesh.m_offset_params.forbidden)
{}

void GrowthScaffold2d::read_features()
{
    const Parameters& params = m_mesh.m_offset_params;
    // Reads every feature first, so that a forbidden name no feature has is found.
    const auto counts = feature_counts();
    check_feature_names("forbidden", m_tfs, m_forbid_names);
    if (params.debug_output)
        write_features(params.output_path + "_grow_features.json", m_tfs, m_forbid_names, counts);
}

void GrowthScaffold2d::forget_features()
{
    m_tfs.of_v.clear();
    m_tfs.of_e.clear();
    m_tfs.of_f.clear();
}

// The first entry of a key: 0 a region, 1 a curve, 2 a point.
int GrowthMesh2d::tracked_feature_f(TrackedFeatures& tf, const size_t fid)
{
    const auto [it, unread] = tf.of_f.try_emplace(sorted<3>(oriented_tri_vids(fid)));
    if (!unread) return it->second;
    const auto s = tf_cell_set(region_of(fid));
    FKey key{0};
    put_set(key, s);
    return it->second =
               tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int GrowthMesh2d::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    const auto [it, unread] = tf.of_e.try_emplace(sorted<2>({{a, b}}));
    if (!unread) return it->second;
    std::set<std::vector<int64_t>> sides;
    const auto fids = get_incident_fids_for_edge(a, b);
    for (const size_t fid : fids) sides.insert(tf_cell_set(region_of(fid)));
    if (fids.size() < 2) sides.insert({-1});
    const std::vector<int64_t> tags =
        tf_cell_set(edge_own_tags_held(std::get<1>(tuple_from_edge({{a, b}}))));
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

int GrowthMesh2d::tracked_feature_v(TrackedFeatures& tf, const size_t v)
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
        for (const size_t fid : fids) around.insert(tf_cell_set(region_of(fid)));
        if (fids.size() < 2) around.insert({-1});
        if (tf.dims[size_t(fe)] == 1) {
            ++n;
            curves.insert(fe);
            const CellTag own = edge_own_tags_held(e.eid(*this));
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
    return std::get<1>(m_mesh.tuple_from_edge(e));
}

GrowthScaffold2d::F3 GrowthScaffold2d::vids(const size_t f)
{
    return m_mesh.oriented_tri_vids(f);
}

GrowthScaffold2d::F3 GrowthScaffold2d::sorted_cell(const size_t f)
{
    return sorted<3>(m_mesh.oriented_tri_vids(f));
}

std::array<E2, 3> GrowthScaffold2d::edges_of(const F3& f)
{
    return {{{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
}

std::vector<size_t> GrowthScaffold2d::cells_at(const size_t v)
{
    return m_mesh.get_one_ring_fids_for_vertex(v);
}

std::vector<size_t> GrowthScaffold2d::cells_at(const E2& e)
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

std::vector<size_t> GrowthScaffold2d::all_cells()
{
    std::vector<size_t> fs;
    for (const Tuple& f : m_mesh.get_faces()) fs.push_back(f.fid(m_mesh));
    return fs;
}

size_t GrowthScaffold2d::cell_capacity()
{
    return m_mesh.tri_capacity();
}

bool GrowthScaffold2d::is_live(const size_t v)
{
    return v < m_mesh.vert_capacity() && m_mesh.tuple_from_vertex(v).is_valid(m_mesh);
}

bool GrowthScaffold2d::is_inverted(const size_t f)
{
    return m_mesh.is_inverted(f);
}

int& GrowthScaffold2d::label_cell(const size_t f)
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

bool GrowthScaffold2d::inO_cell(const size_t f)
{
    return label_cell(f) != 0;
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
    const std::vector<size_t> fs = cells_at(v);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !inO_cell(f); });
}

bool GrowthScaffold2d::front_facet(const E2& e)
{
    size_t n = 0;
    for (const size_t f : cells_at(e)) n += inO_cell(f);
    return n == 1;
}

GrowthScaffold2d::Front GrowthScaffold2d::front_simplices(const std::vector<size_t>& vs)
{
    std::vector<size_t> fs; // the triangles of O at vs; a front edge is in exactly one
    for (const size_t v : vs)
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
            if (inO_cell(f)) fs.push_back(f);
    vector_unique(fs);
    const auto at_vs = [&](const size_t v) { return std::binary_search(vs.begin(), vs.end(), v); };
    std::vector<E2> all, es;
    for (const size_t f : fs)
        for (const E2& e : edges_of(sorted_cell(f)))
            if (at_vs(e[0]) || at_vs(e[1])) all.push_back(e);
    std::sort(all.begin(), all.end());
    for (size_t i = 0, n; i < all.size(); i += n) {
        n = i + 1 < all.size() && all[i + 1] == all[i] ? 2 : 1;
        if (n == 1) es.push_back(all[i]);
    }
    return {es, {}};
}

std::vector<GrowthScaffold2d::FoldPlace> GrowthScaffold2d::fold_places(
    std::vector<size_t> vs,
    const Front& front)
{
    for (const E2& e : front.first) vs.insert(vs.end(), e.begin(), e.end());
    vector_unique(vs);
    std::vector<FoldPlace> places;
    for (const size_t v : vs) places.push_back({{v}});
    return places;
}

std::set<GrowthScaffold2d::FoldPlace> GrowthScaffold2d::folds_among(
    const std::vector<FoldPlace>& vs)
{
    std::set<FoldPlace> folds;
    for (const FoldPlace& v : vs)
        if (m_mesh.vertex_is_fold(v[0])) folds.insert(v);
    return folds;
}

std::set<GrowthScaffold2d::FoldPlace> GrowthScaffold2d::places_off_input(const Front& front)
{
    std::set<FoldPlace> places;
    for (const E2& e : front.first)
        if (!m_mesh.edge_is_region(eid_of(e)))
            for (const size_t v : e) places.insert({{v}});
    return places;
}

bool GrowthScaffold2d::allowed(const int feature)
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) > 0);
    return !m_forbidden[size_t(feature)];
}

bool GrowthScaffold2d::allowed_cell(const size_t f)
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
    const F3 q = sorted_cell(f);
    for (const E2& e : edges_of(q))
        if (!allowed_e(e)) return true;
    return std::any_of(q.begin(), q.end(), [&](const size_t v) { return !allowed_v(v); });
}

bool GrowthScaffold2d::in_lower_input_e(const E2& e)
{
    if (label_e(e) != 1) return false;
    const std::vector<size_t> fs = cells_at(e);
    return std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return label_cell(f) == 1; });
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
    const auto in_O = [&](const size_t f) { return inO_cell(f); };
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
    std::map<size_t, size_t> vs;
    std::set<E2> es;
    for (const size_t f : T) {
        const F3 q = sorted_cell(f);
        for (const size_t v : q)
            if (inO_v(v)) vs.emplace(v, vs.size());
        for (const E2& e : edges_of(q))
            if (inO_e(e)) es.insert(e);
    }
    if (vs.size() != es.size() + 1) return false;
    wmtk::utils::detail::DSU parts;
    parts.init(vs.size());
    for (const E2& e : es) parts.unite(vs.at(e[0]), vs.at(e[1]));
    for (size_t i = 1; i < vs.size(); ++i)
        if (parts.find(i) != parts.find(0)) return false;
    return true;
}

// O stays pure: a simplex not in I goes with the last triangle of O at it. The meeting set is
// read while T is off O.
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
        return std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return inO_cell(f); });
    };
    for (const size_t f : T) change(label_cell(f));
    for (const size_t f : T) {
        const F3 q = sorted_cell(f);
        for (const E2& e : edges_of(q))
            if (int& x = label_e(e); x == from && (claim || none_in_O(cells_at(e)))) change(x);
        for (const size_t v : q)
            if (int& x = label_v(v); x == from && (claim || none_in_O(cells_at(v)))) change(x);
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
    for (const size_t f : all_cells()) to_1(m_mesh.m_face_extra[f].label);
}

// The engine keeps a tracked edge in the envelopes of its labels. An edge of I needs the new label
// if each of them is also on a tracked edge off I, and not if every triangle at it is in I.
void GrowthScaffold2d::add_input_envelope()
{
    const LabelId l_I = LabelId(
        std::max(
            m_mesh.m_input_envelopes.size(),
            m_mesh.m_edge_tag_names.size() + size_t(m_mesh.m_tags_count)));
    std::vector<char> off_I(l_I, 0); // per label: a tracked edge off I carries it
    std::vector<Eigen::Vector2i> edges;
    std::vector<size_t> open;
    for (const bool in_I : {false, true}) {
        for (const Tuple& t : m_mesh.get_edges()) {
            const E2 e{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}};
            const size_t eid = t.eid(m_mesh);
            if (!m_mesh.edge_is_region(eid) || (label_e(e) == 1) != in_I) continue;
            const LabelIds& ls = m_mesh.m_edge_attribute[eid].labels();
            if (!in_I) {
                for (const LabelId l : ls) off_I[l] = 1;
                continue;
            }
            edges.emplace_back(int(e[0]), int(e[1]));
            const auto fs = cells_at(e);
            if (std::all_of(ls.begin(), ls.end(), [&](const LabelId l) { return off_I[l]; }) &&
                std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
                    return label_cell(f) != 1;
                }))
                open.push_back(eid);
        }
    }
    if (open.empty()) return;
    for (const size_t eid : open) m_mesh.m_edge_attribute[eid].labels_mut().insert(l_I);
    std::vector<Vector2d> V(m_mesh.vert_capacity());
    for (size_t v = 0; v < V.size(); ++v) V[v] = position(v);
    // With one label the engine has no envelope per label, and the union is its envelope.
    std::vector<std::shared_ptr<Envelope>> members(size_t(l_I), m_mesh.m_envelope);
    for (size_t l = 0; l < m_mesh.m_input_envelopes.size(); ++l)
        members[l] = m_mesh.m_input_envelopes.member(l);
    members.push_back(std::make_shared<Envelope>(/*exact=*/true));
    members.back()->init(V, edges, m_mesh.m_envelope_eps);
    m_mesh.m_input_envelopes.set(std::move(members));
}

void GrowthScaffold2d::check_input()
{
    for (const size_t v : all_vids())
        if (m_mesh.vertex_is_on_domain_boundary(v) && in_lower_input_v(v))
            log_and_throw_error(
                "growth: vertex {} at ({:.6g}, {:.6g}), of an edge of the input "
                "complex that is in none of its triangles, lies on the boundary of the domain; the "
                "outside of the domain is forbidden, and the rules are not stated there",
                v,
                position(v)[0],
                position(v)[1]);
}

size_t GrowthScaffold2d::component(const size_t v0)
{
    if (const auto it = m_component_memo.find(v0); it != m_component_memo.end()) return it->second;
    std::vector<size_t> q{v0};
    std::unordered_set<size_t> seen{v0};
    size_t c = v0;
    for (size_t i = 0; i < q.size(); ++i) {
        if (const auto it = m_component_memo.find(q[i]); it != m_component_memo.end()) {
            c = it->second;
            break;
        }
        for (const size_t v : link(q[i]))
            if (inO_e({{q[i], v}}) && seen.insert(v).second) q.push_back(v);
    }
    for (const size_t v : q) m_component_memo.emplace(v, c);
    return c;
}

std::vector<size_t> GrowthScaffold2d::add_simplices_off(const size_t f, Simplices& off)
{
    std::vector<size_t> beside;
    const auto add = [&](const std::vector<size_t>& fs) {
        beside.insert(beside.end(), fs.begin(), fs.end());
    };
    const F3 q = sorted_cell(f);
    for (const size_t v : q)
        if (inO_v(v))
            off.components.insert(component(v));
        else if (off.v.insert(v).second)
            add(cells_at(v));
    for (const E2& e : edges_of(q))
        if (!inO_e(e) && off.e.insert(e).second) add(cells_at(e));
    return beside;
}

std::vector<GrowthScaffold2d::F3> GrowthScaffold2d::cells_at_points(const std::vector<Vector2d>& xs)
{
    std::vector<F3> cells;
    for (const auto& [f, w] : triangles_at(xs)) cells.push_back(f);
    return cells;
}

std::vector<std::pair<GrowthScaffold2d::F3, Vector3d>> GrowthScaffold2d::triangles_at(
    const std::vector<Vector2d>& xs)
{
    std::vector<double> best(xs.size(), -inf);
    std::vector<std::pair<F3, Vector3d>> at(xs.size());
    for (const size_t f : all_cells()) {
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
    for (const size_t t : all_cells()) {
        const F3 q = m_mesh.oriented_tri_vids(t);
        add({row[q[0]], row[q[1]], row[q[2]]}, label_cell(t), m_mesh.tracked_feature_f(m_tfs, t));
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
    for (const size_t f : all_cells()) add(m_mesh.tracked_feature_f(m_tfs, f), 2);
    for (const E2& e : all_edges()) add(m_mesh.tracked_feature_e(m_tfs, e[0], e[1]), 1);
    for (const size_t v : all_vids()) add(m_mesh.tracked_feature_v(m_tfs, v), 0);
    return counts;
}

// The engine's split at m_edge_split_at. The new vertex's id is larger than every other: what is
// kept by id relies on it.
size_t GrowthScaffold2d::split_edge(const E2& e, const Rational& t)
{
    // The ids the split gives depend on the tuple: the smaller end of e, the smaller triangle.
    const std::vector<size_t> fs = cells_at(e);
    const size_t f = *std::min_element(fs.begin(), fs.end(), [&](const size_t a, const size_t b) {
        return sorted_cell(a) < sorted_cell(b);
    });
    const Tuple tuple = m_mesh.tuple_from_edge(std::min(e[0], e[1]), std::max(e[0], e[1]), f);
    const size_t m = m_mesh.vert_capacity();
    m_mesh.reserve_free_slots(m_mesh.cell_slot_bound(tuple), 1);
    auto& at = m_mesh.m_edge_split_at.local();
    at = {e[0], t};
    std::vector<Tuple> made;
    const bool split = m_mesh.split_edge(tuple, made);
    at.reset();
    if (!split || m_mesh.vert_capacity() != m + 1)
        log_and_throw_error("growth: the split of edge ({}, {}) failed", e[0], e[1]);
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
    const std::vector<size_t> fs = cells_at(e);
    return std::none_of(fs.begin(), fs.end(), [&](const size_t f) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        return inO_cell(f) && std::find(q.begin(), q.end(), s) != q.end();
    });
}

bool GrowthScaffold2d::touched(const size_t s, const size_t f)
{
    const F3 q = sorted_cell(f);
    const auto es = edges_of(q);
    return std::any_of(es.begin(), es.end(), [&](const E2& e) { return touched_e(s, e); }) ||
           std::any_of(q.begin(), q.end(), [&](const size_t v) { return touched_v(s, v); });
}

bool GrowthScaffold2d::may_need_gap_cut(const size_t s)
{
    const std::vector<size_t>& fs = m_mesh.get_one_ring_fids_for_vertex(s);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
        return has_forbidden_face(f) || touched(s, f);
    });
}

bool GrowthScaffold2d::claimable(const size_t s, const size_t f)
{
    return allowed_cell(f) && !has_forbidden_face(f) && !touched(s, f);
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
    const std::vector<size_t> fs = cells_at(x[0]);
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        return allowed_cell(f) && std::all_of(x.begin(), x.end(), [&](const size_t v) {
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

// n counts the allowed simplices of St(s) on an allowed triangle, not smaller than l, with a face
// forbidden relative to s; an edge is smaller than l if every triangle at it is.
GapCut GrowthScaffold2d::gap_cut_due(
    const size_t s,
    const std::optional<std::vector<size_t>>& beyond)
{
    GapCut g;
    const bool through_s = forbidden_v(s, s, beyond);
    for (const size_t x : link(s)) { // the edges (s, x)
        if (!(through_s || forbidden_v(s, x, beyond)) || forbidden_e(s, {{s, x}}, beyond)) continue;
        const std::vector<size_t> fs = cells_at(E2{{s, x}});
        if (std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return large(f); }) ||
            std::none_of(fs.begin(), fs.end(), [&](const size_t f) { return allowed_cell(f); }))
            continue;
        ++g.n;
        g.w.insert(x);
    }
    for (const size_t f : cells_at(s)) { // the triangles (s, x, y)
        if (!allowed_cell(f)) continue;
        const F3 q = sorted_cell(f);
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

} // namespace wmtk::components::topological_growth
