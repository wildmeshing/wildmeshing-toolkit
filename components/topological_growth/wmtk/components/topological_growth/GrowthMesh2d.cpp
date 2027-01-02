#include "GrowthMesh2d.hpp"

#include "Growth.hpp"
#include "GrowthOperation2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/envelope/CompositeEnvelopes.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SimplicialEmbedding.hpp>
#include <wmtk/utils/SizingField.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

// The 3D twin is GrowthMesh3d.cpp, in the same order.

namespace {
// The undo of a trial writes two private members of wmtk::TriMesh, which only an explicit
// instantiation may name from outside.
auto connectivity_2d();
template <auto V, auto T>
struct Connectivity2d
{
    friend auto connectivity_2d() { return std::make_pair(V, T); }
};
template struct Connectivity2d<
    &wmtk::TriMesh::m_vertex_connectivity,
    &wmtk::TriMesh::m_tri_connectivity>;
} // namespace

namespace wmtk::components::topological_growth {

// ---- The input

void GrowthMesh2d::init_from_input(const simwild::InputData& in)
{
    if (in.V_envelope.size() != 0) {
        init_envelope(in.V_envelope, in.F_envelope);
        m_E_envelope_labels = in.F_envelope_labels;
    }
    m_input_point_vids = in.input_point_vids;
    m_point_names = in.point_names;
    m_input_point_labels = in.input_point_labels;
    const auto init = [&](const auto& V) {
        init_from_image(
            V,
            in.T_input,
            in.T_input_tag,
            in.tag_names,
            in.F_tagged,
            in.F_tags,
            in.face_tag_names,
            in.F_orientation);
    };
    if (in.V_input_r.size() == 0)
        init(in.V_input);
    else
        init(in.V_input_r);
    if (m_params.zero_width_envelope) { // simwild gives it to the envelopes of the labels only
        m_envelope = make_input_envelope(/*exact=*/true);
        m_envelope->init(m_V_envelope, m_E_envelope, m_envelope_eps);
    }
    for (const std::string& name : in.overlay_names)
        m_overlay_tag_ids.insert(m_tag_name_to_id.at(name));
    label_background_borders();
    m_output_tags = output_tag_ids(*this, m_offset_params);

    // A name that a triangle tag has is that tag's.
    m_tag_name_to_id["ambient"] = simwild::kAmbient;
    m_tag_id_to_name[simwild::kAmbient] = "ambient";
    int64_t next = int64_t(m_tags_count);
    for (size_t j = 0; j < m_edge_tag_names.size(); ++j) {
        if (!m_tag_name_to_id.try_emplace(m_edge_tag_names[j], next).second) continue;
        m_tag_id_to_name[next] = m_edge_tag_names[j];
        m_edge_tag_bit[next++] = int(j);
    }
    for (size_t j = 0; j < m_point_names.size(); ++j) {
        const auto [it, added] = m_tag_name_to_id.try_emplace(m_point_names[j], next);
        if (added) {
            m_tag_id_to_name[next++] = m_point_names[j];
        } else if (!m_edge_tag_bit.count(it->second)) {
            logger().info(
                "Point label {} is also a triangle tag: its points are held, and the name selects "
                "the region",
                m_point_names[j]);
            continue;
        }
        m_point_tag_bit[it->second] = int(j);
    }

    for (const Tuple& e : get_edges()) {
        if (!m_edge_attribute[e.eid(*this)].m_is_surface_fs) continue;
        for (const size_t v : get_edge_vids(e)) m_vertex_extra[v].m_is_on_region = true;
    }
    build_region_sides();
}

void GrowthMesh2d::label_background_borders()
{
    const LabelId background = LabelId(m_edge_tag_names.size() + size_t(m_tags_count));
    const auto in_background = [&](const Tuple& f) {
        return simwild::is_ambient(m_face_attribute[f.fid(*this)].tags, m_overlay_tag_ids);
    };
    for (const Tuple& e : get_edges()) {
        const std::optional<Tuple> opp = e.switch_face(*this);
        if (opp && in_background(e) != in_background(*opp))
            m_edge_attribute[e.eid(*this)].labels_mut().insert(background);
    }
    init_label_envelopes(m_envelope_eps, /*exact=*/true);
}

CellTag GrowthMesh2d::region_of(const size_t fid) const
{
    CellTag tags = m_face_attribute[fid].tags;
    if (simwild::is_ambient(tags, m_overlay_tag_ids)) tags.insert(simwild::kAmbient);
    return tags;
}

CellTag GrowthMesh2d::edge_own_tags_held(const size_t eid) const
{
    CellTag own;
    for (const auto& [id, bit] : m_edge_tag_bit) {
        if (m_edge_attribute[eid].labels().contains(LabelId(bit))) own.insert(id);
    }
    return own;
}

bool GrowthMesh2d::vertex_has_point(const size_t vid, const int bit) const
{
    if (!m_track_feature_points) return false;
    const size_t f = m_feature_point_attribute[vid].m_feature_point_id;
    return f < m_feature_point_inputs.size() && m_feature_point_inputs[f].contains(LabelId(bit));
}

void GrowthMesh2d::label_tri(const Tuple& f)
{
    m_face_extra[f.fid(*this)].label = 1;
    for (const Tuple& e : {f, f.switch_edge(*this), f.switch_vertex(*this).switch_edge(*this)})
        label_edge(e);
}

void GrowthMesh2d::label_edge(const Tuple& e)
{
    m_edge_extra[e.eid(*this)].label = 1;
    for (const size_t v : get_edge_vids(e)) m_vertex_extra[v].label = 1;
}

void GrowthMesh2d::label_offset(const size_t k)
{
    const std::vector<Tuple> faces = get_faces(), edges = get_edges();
    const Parameters::Offset& offset = m_offset_params.offsets[k];
    if (offset.feature_selection) {
        const std::set<std::string> names = names_in_selection(offset.selection);
        TrackedFeatures tf;
        const auto named = [&](const int id) { return names.count(tf.names[size_t(id)]) > 0; };
        for (const Tuple& f : faces)
            if (named(tracked_feature_f(tf, f.fid(*this)))) label_tri(f);
        for (const Tuple& e : edges) {
            const auto [a, b] = get_edge_vids(e);
            if (named(tracked_feature_e(tf, a, b))) label_edge(e);
        }
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (named(tracked_feature_v(tf, vid))) m_vertex_extra[vid].label = 1;
        }
        check_feature_names(fmt::format("offsets[{}]", k), tf, names);
        return;
    }

    // The tags of a simplex are those of its triangles and those of its own kind on it or on an
    // edge it is an end of: "curve | region" is the curve and the region.
    const simwild::expression_parser::Expression& holds = *offset.expression;
    for (const int64_t tag : holds.tags_involved()) {
        if (!m_tag_id_to_name.count(tag))
            log_and_throw_error("Unknown tag in offsets[{}].selection '{}'", k, offset.selection);
    }
    std::map<size_t, CellTag> own_v;
    for (const Tuple& e : edges) {
        const CellTag own = edge_own_tags_held(e.eid(*this));
        if (own.empty()) continue;
        for (const size_t v : get_edge_vids(e)) own_v[v].insert(own.begin(), own.end());
    }
    const auto tags_at = [&](const std::vector<size_t>& fids, CellTag tags) {
        for (const size_t f : fids) tags.merge(region_of(f));
        return tags;
    };
    for (const Tuple& f : faces)
        if (holds.eval(region_of(f.fid(*this)))) label_tri(f);
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        if (m_edge_extra[eid].label == 1) continue;
        if (holds.eval(tags_at(get_incident_fids_for_edge(e), edge_own_tags_held(eid))))
            label_edge(e);
    }
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (m_vertex_extra[vid].label == 1) continue;
        const auto it = own_v.find(vid);
        CellTag own = it != own_v.end() ? it->second : CellTag();
        for (const auto& [id, bit] : m_point_tag_bit)
            if (vertex_has_point(vid, bit)) own.insert(id);
        if (holds.eval(tags_at(get_one_ring_fids_for_vertex(vid), std::move(own))))
            m_vertex_extra[vid].label = 1;
    }
}

void GrowthMesh2d::label_input_complex()
{
    const std::vector<Parameters::Offset>& offsets = m_offset_params.offsets;
    if (offsets.empty()) log_and_throw_error("offsets: no offset to make");

    const std::vector<Tuple> faces = get_faces(), edges = get_edges(), verts = get_vertices();
    std::vector<size_t> union_e;
    std::vector<int> face_owner(tri_capacity(), -1), owner(vert_capacity(), -1);
    m_shared_vertex_entries.clear();
    m_inputs.clear();
    for (size_t k = 0; k < offsets.size(); ++k) {
        for (const Tuple& f : faces) m_face_extra[f.fid(*this)].label = 0;
        for (const Tuple& e : edges) m_edge_extra[e.eid(*this)].label = 0;
        for (const Tuple& v : verts) m_vertex_extra[v.vid(*this)].label = 0;
        label_offset(k);
        m_inputs.push_back(input_distance());
        std::map<size_t, size_t> faces_with, vertices_with; // how many are of an earlier entry too
        for (const Tuple& f : faces) {
            const size_t fid = f.fid(*this);
            if (m_face_extra[fid].label == 0) continue;
            if (face_owner[fid] < 0)
                face_owner[fid] = int(k);
            else
                ++faces_with[size_t(face_owner[fid])];
        }
        for (const auto& [j, n] : faces_with)
            log_and_throw_error(
                "offsets[{}] ('{}') and offsets[{}] ('{}') share {} faces: two selections may "
                "share no cell",
                j,
                offsets[j].selection,
                k,
                offsets[k].selection,
                n);
        for (const Tuple& e : edges) {
            if (m_edge_extra[e.eid(*this)].label != 0) union_e.push_back(e.eid(*this));
        }
        size_t n = 0;
        for (const Tuple& v : verts) {
            const size_t vid = v.vid(*this);
            if (m_vertex_extra[vid].label == 0) continue;
            ++n;
            if (owner[vid] < 0) {
                owner[vid] = int(k);
                continue;
            }
            ++vertices_with[size_t(owner[vid])];
            std::vector<size_t>& es = m_shared_vertex_entries[vid];
            if (es.empty()) es.push_back(size_t(owner[vid]));
            es.push_back(k);
        }
        for (const auto& [j, m] : vertices_with)
            logger().info(
                "offsets[{}] ('{}') and offsets[{}] ('{}') touch at {} vertices",
                j,
                offsets[j].selection,
                k,
                offsets[k].selection,
                m);
        if (n == 0) logger().warn("offsets[{}] ('{}') selects nothing", k, offsets[k].selection);
    }
    for (const Tuple& f : faces)
        m_face_extra[f.fid(*this)].label = face_owner[f.fid(*this)] >= 0 ? 1 : 0;
    for (const size_t e : union_e) m_edge_extra[e].label = 1;
    for (const Tuple& t : verts) {
        const size_t vid = t.vid(*this);
        VertexExtra2d& v = m_vertex_extra[vid];
        v.label = owner[vid] >= 0 ? 1 : 0;
        v.offset = owner[vid];
        v.m_is_on_input = v.label == 1;
    }
}

bool GrowthMesh2d::empty_input_complex()
{
    const std::vector<Tuple> vs = get_vertices();
    return std::none_of(vs.begin(), vs.end(), [&](const Tuple& v) {
        return m_vertex_extra[v.vid(*this)].label == 1;
    });
}

InputDistance GrowthMesh2d::input_distance() const
{
    // The order decides between equally near simplices (InputDistance::nearer()): the edges of the
    // regions by their vertices, then the other edges.
    InputDistance input;
    std::vector<char> on_edge(vert_capacity(), 0);
    std::vector<std::array<size_t, 2>> segments, others;
    for (const Tuple& t : get_edges()) {
        if (m_edge_extra[t.eid(*this)].label != 1) continue;
        const std::array<size_t, 2> e = sorted(get_edge_vids(t));
        on_edge[e[0]] = on_edge[e[1]] = 1;
        const auto other = t.switch_face(*this);
        const bool a = m_face_extra[t.fid(*this)].label == 1;
        const bool b = other && m_face_extra[other->fid(*this)].label == 1;
        if (!(a && b)) (a || b ? segments : others).push_back(e);
    }
    std::sort(segments.begin(), segments.end());
    segments.insert(segments.end(), others.begin(), others.end());
    const auto& VA = m_vertex_attribute;
    for (const std::array<size_t, 2>& e : segments)
        input.add_segment(grow_exact::lift(VA[e[0]].m_posf), grow_exact::lift(VA[e[1]].m_posf));
    for (const Tuple& t : get_vertices()) {
        const size_t v = t.vid(*this);
        if (m_vertex_extra[v].label != 1 || on_edge[v]) continue;
        const Vector3d p = grow_exact::lift(m_vertex_attribute[v].m_posf);
        input.add_segment(p, p);
    }
    input.build();
    return input;
}

// ---- From the input to Growth

namespace {

utils::TriComplex labelled_complex(const GrowthMesh2d& m)
{
    return {
        [&m](const size_t v) { return m.m_vertex_extra[v].label != 0; },
        [&m](const TriMesh::Tuple& e) { return m.m_edge_extra[e.eid(m)].label != 0; },
        [&m](const TriMesh::Tuple& f) { return m.m_face_extra[f.fid(m)].label != 0; }};
}

} // namespace

void GrowthMesh2d::construct_offset()
{
    // O starts as I. Embedded: a simplex whose vertices are all in I is in I.
    if (utils::count_embedding_violations(*this, labelled_complex(*this)) > 0) {
        const utils::SimplicialEmbeddingStats stats =
            utils::simplicial_embedding(*this, labelled_complex(*this));
        if (stats.refused > 0)
            log_and_throw_error(
                "simplicial embedding of the input: {} splits failed",
                stats.refused);
        logger().info(
            "\tsimplicial embedding of the input: {} triangles and {} edges split",
            stats.faces_split,
            stats.edges_split);
    }
    consolidate_mesh();
    // simwild anchors the input's points and the ends and junctions of its curves at load; what is
    // left is the isolated points of I, its vertices on none of its edges.
    std::vector<char> on_edge(vert_capacity(), 0);
    for (const Tuple& e : get_edges()) {
        if (m_edge_extra[e.eid(*this)].label != 1) continue;
        for (const size_t v : get_edge_vids(e)) on_edge[v] = 1;
    }
    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        if (m_vertex_extra[vid].label != 1 || on_edge[vid]) continue;
        enable_feature_point_tracking();
        anchor_feature_point(vid, m_envelope_eps * m_offset_params.feature_envelope_ratio);
    }
    consolidate_mesh();
}

size_t GrowthMesh2d::flood_fill(std::vector<size_t>* piece)
{
    std::vector<size_t> piece_of(vert_capacity(), size_t(-1));
    size_t n = 0;
    for (const Tuple& t : get_vertices()) {
        const size_t first = t.vid(*this);
        if (m_vertex_extra[first].label == 0 || piece_of[first] != size_t(-1)) continue;
        std::vector<size_t> open = {first};
        piece_of[first] = n;
        while (!open.empty()) {
            const size_t v = open.back();
            open.pop_back();
            for (const VertexEdge& e : edges_at_vertex(v)) {
                if (piece_of[e.other] != size_t(-1) || m_edge_extra[e.eid].label == 0) continue;
                piece_of[e.other] = n;
                open.push_back(e.other);
            }
        }
        ++n;
    }
    if (piece) *piece = std::move(piece_of);
    return n;
}

bool GrowthMesh2d::offset_is_manifold()
{
    // The front: the boundary of O less its edges of I (both ends in I), as I may be non-manifold.
    std::vector<int> front_edges_at(vert_capacity(), 0);
    for (const Tuple& e : get_edges()) {
        const std::optional<Tuple> opp = e.switch_face(*this);
        const bool here = m_face_extra[e.fid(*this)].label != 0;
        const bool there = opp && m_face_extra[opp->fid(*this)].label != 0;
        const auto [a, b] = get_edge_vids(e);
        if (here == there || (m_vertex_extra[a].label == 1 && m_vertex_extra[b].label == 1))
            continue;
        if (++front_edges_at[a] > 2 || ++front_edges_at[b] > 2) return false;
    }
    return true;
}

// ---- The regions

bool GrowthMesh2d::edge_bounds_regions(const Tuple& e) const
{
    if (has_edge_tag(m_edge_attribute[e.eid(*this)].labels())) return true;
    const std::optional<Tuple> opp = e.switch_face(*this);
    if (!opp) return false; // the wall bounds none: the box rule holds it
    const auto regions = [&](const size_t f) {
        CellTag tags = m_face_attribute[f].tags;
        if (face_is_offset_band(f)) simwild::add_tags(tags, {simwild::kAmbient}, m_overlay_tag_ids);
        return tags;
    };
    return regions(e.fid(*this)) != regions(opp->fid(*this));
}

void GrowthMesh2d::set_offset_tags(const std::vector<size_t>& entries)
{
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (!face_is_offset_band(fid)) continue;
        CellTag& tags = m_face_attribute[fid].tags;
        simwild::add_tags(tags, {simwild::kAmbient}, m_overlay_tag_ids);
        simwild::add_tags(tags, m_output_tags[entries[fid]], m_overlay_tag_ids);
    }
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        const std::optional<Tuple> opp = e.switch_face(*this);
        if (!has_edge_tag(m_edge_attribute[eid].labels()) || m_edge_extra[eid].label == 1 || !opp ||
            !face_is_offset_band(e.fid(*this)) || !face_is_offset_band(opp->fid(*this)))
            continue;
        m_edge_attribute[eid].labels_mut().erase_if(
            [&](const LabelId l) { return size_t(l) < m_edge_tag_names.size(); });
    }
}

void GrowthMesh2d::untrack_covered_boundaries()
{
    std::vector<size_t> corners;
    size_t n = 0;
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        if (!edge_is_region(eid) || m_edge_extra[eid].label == 1 || edge_bounds_regions(e))
            continue;
        m_edge_attribute[eid].reset();
        ++n;
        for (const size_t v : get_edge_vids(e)) corners.push_back(v);
    }
    wmtk::vector_unique(corners);
    for (const size_t v : corners) {
        m_vertex_extra[v].m_is_on_region = vertex_has_region_edge(v);
        m_vertex_attribute[v].m_is_on_surface = vertex_has_tracked_edge(v);
    }
    logger().info("\t[tracked edges] {} edges that the band covered no longer bound regions", n);
}

void GrowthMesh2d::warn_if_offset_reaches_domain_boundary() const
{
    size_t n = 0;
    for (const Tuple& e : get_edges())
        n += !e.switch_face(*this) && face_is_offset_band(e.fid(*this));
    if (n == 0) return;
    logger().warn(
        "The offset reaches the domain boundary: {} of its edges lie on the bounding box, where it "
        "cannot be target_distance ({}) from the input. Reduce target_distance, or give the input "
        "a wider background.",
        n,
        m_offset_params.target_distance);
}

void GrowthMesh2d::build_region_sides()
{
    // Each tracked edge between two triangles, once per tag one side has and the other lacks.
    std::map<int64_t, std::pair<std::vector<std::array<size_t, 2>>, std::vector<Vector2d>>> by_tag;
    for (const Tuple& e : get_edges()) {
        if (!m_edge_attribute[e.eid(*this)].m_is_surface_fs) continue;
        const std::optional<Tuple> o = e.switch_face(*this);
        if (!o) continue;
        const std::array<size_t, 2> ev = get_edge_vids(e);
        const Vector2d& p0 = m_vertex_attribute[ev[0]].m_posf;
        const Vector2d dv = m_vertex_attribute[ev[1]].m_posf - p0;
        const Vector2d n(-dv[1], dv[0]);
        if (!(n.squaredNorm() > 0.)) continue;
        const std::array<size_t, 2> faces{{e.fid(*this), o->fid(*this)}};
        for (int k = 0; k < 2; ++k) {
            const CellTag& in = m_face_attribute[faces[size_t(k)]].tags;
            const CellTag& out = m_face_attribute[faces[size_t(1 - k)]].tags;
            // the inside triangle's corner off the edge: the normal points away from it
            Vector2d apex = Vector2d::Zero();
            for (const size_t x : oriented_tri_vids(faces[size_t(k)]))
                if (x != ev[0] && x != ev[1]) apex = m_vertex_attribute[x].m_posf;
            const Vector2d nk = (n.dot(apex - p0) > 0. ? -n : n).normalized();
            for (const int64_t t : in) {
                if (out.count(t)) continue;
                auto& entry = by_tag[t];
                entry.first.push_back(ev);
                entry.second.push_back(nk);
            }
        }
    }
    m_region_sides.clear();
    for (auto& [tag, es] : by_tag) {
        RegionSide R;
        R.tag = tag;
        std::map<size_t, int> local;
        std::vector<Vector2d> V;
        std::vector<Eigen::Vector2i> E;
        for (const auto& ev : es.first) {
            Eigen::Vector2i seg;
            for (int i = 0; i < 2; ++i) {
                const auto [it, fresh] = local.emplace(ev[size_t(i)], int(V.size()));
                if (fresh) V.push_back(m_vertex_attribute[ev[size_t(i)]].m_posf);
                seg[i] = it->second;
            }
            E.push_back(seg);
        }
        R.edge_n = std::move(es.second);
        R.vert_n.assign(V.size(), Vector2d::Zero());
        for (size_t i = 0; i < E.size(); ++i) {
            for (int a = 0; a < 2; ++a) R.vert_n[size_t(E[i][a])] += R.edge_n[i];
        }
        R.env = std::make_shared<Envelope>(/*exact=*/true);
        R.env->init(V, E, m_envelope_eps);
        logger().info(
            "\t[region sides] face tag {}: {} boundary edges, oriented out of the region",
            tag,
            E.size());
        m_region_sides.push_back(std::move(R));
    }
}

double GrowthMesh2d::region_excess(const size_t vid, const Vector2d& p) const
{
    if (m_region_sides.empty() || !m_vertex_extra[vid].m_is_on_offset) return 0.;
    std::vector<const CellTag*> sets;
    for (const size_t f : get_one_ring_fids_for_vertex(vid))
        if (!face_is_offset_band(f)) sets.push_back(&m_face_attribute[f].tags);
    if (sets.empty()) return 0.;
    double worst = 0.;
    for (const RegionSide& R : m_region_sides) {
        Vector2d y, seg_n;
        bool corner = false;
        int id = -1;
        const double dist = std::sqrt(R.env->nearest_point_feature(p, y, corner, seg_n, id));
        if (!(dist > m_envelope_eps)) continue; // on the boundary, to the envelope's width
        const Vector2d N = corner ? R.vert_n[size_t(id)] : R.edge_n[size_t(id)];
        const double s = (p - y).dot(N);
        if (s == 0.) continue;
        const double out = s > 0. ? dist : -dist; // > 0 outside the region
        for (const CellTag* T : sets) {
            const double wrong = T->count(R.tag) ? out : -out;
            worst = std::max(worst, wrong - m_envelope_eps);
        }
    }
    return worst;
}

// ---- The front

size_t GrowthMesh2d::band_tri_at_front(const size_t fa, const size_t fb) const
{
    const int a = m_face_extra[fa].label;
    const int b = fb == size_t(-1) ? 0 : m_face_extra[fb].label;
    if (a == 2 && b == 0) return fa;
    if (a == 0 && b == 2) return fb;
    return size_t(-1);
}

std::vector<GrowthMesh2d::VertexEdge> GrowthMesh2d::edges_at_vertex(const size_t v) const
{
    std::vector<VertexEdge> edges;
    for (const size_t fid : get_one_ring_fids_for_vertex(v)) { // ascending
        for (size_t k = 0; k < 3; ++k) {
            const auto [a, b] = get_edge_vids(tuple_from_edge(fid, k));
            if (a != v && b != v) continue;
            const size_t u = a == v ? b : a;
            const auto e = std::find_if(edges.begin(), edges.end(), [&](const VertexEdge& x) {
                return x.other == u;
            });
            if (e != edges.end())
                e->tris[1] = fid;
            else // its lowest triangle names the edge (Tuple::eid())
                edges.push_back({u, 3 * fid + k, {{fid, size_t(-1)}}});
        }
    }
    return edges;
}

bool GrowthMesh2d::vertex_has_tracked_edge(const size_t vid) const
{
    const std::vector<VertexEdge> edges = edges_at_vertex(vid);
    return std::any_of(edges.begin(), edges.end(), [&](const VertexEdge& e) {
        return m_edge_attribute[e.eid].m_is_surface_fs;
    });
}

bool GrowthMesh2d::vertex_has_region_edge(const size_t vid) const
{
    const std::vector<VertexEdge> edges = edges_at_vertex(vid);
    return std::any_of(edges.begin(), edges.end(), [&](const VertexEdge& e) {
        return e.tris[1] != size_t(-1) && edge_is_region(e.eid);
    });
}

void GrowthMesh2d::label_offset_boundary()
{
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        m_face_attribute[fid].m_quality = get_quality(fid);
    }

    size_t n = 0, n_region = 0;
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        if (m_edge_extra[eid].label != 2) continue;
        const std::optional<Tuple> opp = e.switch_face(*this);
        if (!opp) continue; // on the domain wall: the box rule holds it
        if (m_face_extra[e.fid(*this)].label == m_face_extra[opp->fid(*this)].label) continue;
        ++n;
        if (edge_is_region(eid)) {
            ++n_region;
        } else {
            m_edge_attribute[eid].m_is_surface_fs = true;
            m_edge_attribute[eid].m_surface_class = OFFSET_SURFACE_CLASS;
        }
        for (const size_t vid : get_edge_vids(e)) {
            m_vertex_extra[vid].m_is_on_offset = true;
            m_vertex_attribute[vid].m_is_on_surface = true;
        }
    }
    logger().info("\tfront: {} edges, {} of them on the boundary of a region", n, n_region);
}

void GrowthMesh2d::refresh_offset_membership(const size_t vid)
{
    // Const reads only: a non-const read is written back on rollback, maybe by another thread.
    const auto edges = m_growth_remeshes ? edges_at_vertex(vid) : std::vector<VertexEdge>();
    const auto& EX = std::as_const(m_edge_extra);
    const auto& FX = std::as_const(m_face_extra);
    m_vertex_extra[vid].m_is_on_offset =
        std::any_of(edges.begin(), edges.end(), [&](const VertexEdge& e) {
            return EX[e.eid].label == 2 && e.tris[1] != size_t(-1) &&
                   FX[e.tris[0]].label != FX[e.tris[1]].label;
        });
}

void GrowthMesh2d::build_offset_envelope(const double eps)
{
    std::vector<Eigen::Vector2i> segs;
    for (const Tuple& e : get_edges()) {
        const std::optional<Tuple> opp = e.switch_face(*this);
        if (band_tri_at_front(e.fid(*this), opp ? opp->fid(*this) : size_t(-1)) == size_t(-1))
            continue;
        const auto [a, b] = get_edge_vids(e);
        segs.emplace_back(int(a), int(b));
    }
    m_offset_envelope = nullptr;
    if (segs.empty()) return;
    std::vector<Eigen::Vector2d> verts(vert_capacity());
    for (size_t i = 0; i < vert_capacity(); ++i) verts[i] = m_vertex_attribute[i].m_posf;
    m_offset_envelope = std::make_shared<Envelope>(/*exact=*/true);
    m_offset_envelope->init(verts, segs, eps);
}

void GrowthMesh2d::grow()
{
    Growth<2>(*this).run();
}

// ---- What the loop needs of the mesh

void GrowthMesh2d::copy_vertex(Copy& kept, const size_t v, const bool back)
{
    copy_entry(this->*connectivity_2d().first, kept.vertices, v, back);
    copy_entry(m_vertex_attribute.m_attributes, kept.vertex_attribute, v, back);
    copy_entry(m_vertex_extra.m_attributes, kept.vertex_extra, v, back);
}

// An edge's record is at its lowest triangle.
void GrowthMesh2d::copy_cell(Copy& kept, const size_t c, const bool back)
{
    copy_entry(this->*connectivity_2d().second, kept.cells, c, back);
    copy_entry(m_face_attribute.m_attributes, kept.face_attribute, c, back);
    copy_entry(m_face_extra.m_attributes, kept.face_extra, c, back);
    for (size_t i = 3 * c; i < 3 * c + 3; ++i) {
        copy_entry(m_edge_attribute.m_attributes, kept.edge_attribute, i, back);
        copy_entry(m_edge_extra.m_attributes, kept.edge_extra, i, back);
    }
}

void GrowthMesh2d::remove_from(const size_t first_vertex, const size_t first_cell)
{
    auto& vertices = this->*connectivity_2d().first;
    auto& cells = this->*connectivity_2d().second;
    for (size_t v = first_vertex; v < vert_capacity(); ++v) {
        vertices[v].m_conn_tris.clear();
        vertices[v].m_is_removed = true;
    }
    for (size_t c = first_cell; c < tri_capacity(); ++c) cells[c].m_is_removed = true;
}

double GrowthMesh2d::read_energy(const size_t c)
{
    return m_face_attribute[c].m_quality = get_quality(c);
}

void GrowthMesh2d::prepare_passes()
{
    // Two vertices of one colour may be two edges apart, and the check for folds reads that far.
    m_params.colored_smoothing = false;
    partition_mesh_morton(); // for the threads
}

void GrowthMesh2d::release_front()
{
    m_growth_remeshes = false;
    m_high_valence_claim.reset(); // it is the split pass's: a cut of Growth is not refused
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        if (!edge_is_offset(eid)) continue;
        m_edge_attribute[eid].m_is_surface_fs = false;
        m_edge_attribute[eid].m_surface_class = 0;
    }
    for (const size_t v : all_vertex_ids()) {
        m_vertex_extra[v].m_is_on_offset = false;
        m_vertex_attribute[v].m_is_on_surface = vertex_has_tracked_edge(v);
    }
}

// ---- The folds of the front

std::optional<GrowthMesh2d::FrontEdge> GrowthMesh2d::front_edge(
    const std::array<size_t, 2>& vids,
    const size_t band) const
{
    const Vector2d& p = m_vertex_attribute[vids[0]].m_posf;
    const Vector2d d = m_vertex_attribute[vids[1]].m_posf - p;
    Vector2d n(-d.y(), d.x());
    if (!(n.norm() > 0.)) return std::nullopt;
    for (const size_t v : oriented_tri_vids(band)) {
        if (v == vids[0] || v == vids[1]) continue;
        if (n.dot(p - m_vertex_attribute[v].m_posf) < 0.) n = -n;
    }
    return FrontEdge{vids, n};
}

double GrowthMesh2d::field_angle(const FrontEdge& e) const
{
    const auto& VA = m_vertex_attribute;
    const Vector2d g = m_growth->gradient(0.5 * (VA[e.vids[0]].m_posf + VA[e.vids[1]].m_posf));
    if (!(g.norm() > 0.)) return std::numeric_limits<double>::quiet_NaN();
    // atan2 of the cross and dot products: accurate at every angle, unlike acos near 0 and 180.
    return std::atan2(std::abs(e.n.x() * g.y() - e.n.y() * g.x()), e.n.dot(g)) * 180. / M_PI;
}

bool GrowthMesh2d::is_fold(const FrontEdge& a, const FrontEdge& b) const
{
    const double angle = m_offset_params.foldover_angle;
    if (!(a.n.normalized().dot(b.n.normalized()) < -std::cos(angle * M_PI / 180.))) return false;
    return !(field_angle(a) <= angle && field_angle(b) <= angle);
}

bool GrowthMesh2d::vertex_is_fold(const size_t v) const
{
    std::vector<FrontEdge> es;
    for (const VertexEdge& e : edges_at_vertex(v)) {
        const size_t band = band_tri_at_front(e.tris[0], e.tris[1]);
        if (band == size_t(-1)) continue;
        if (const auto x = front_edge({{v, e.other}}, band)) es.push_back(*x);
    }
    return es.size() == 2 && is_fold(es[0], es[1]);
}

size_t GrowthMesh2d::count_folds() const
{
    const std::vector<Tuple> vs = get_vertices();
    return size_t(std::count_if(vs.begin(), vs.end(), [&](const Tuple& v) {
        return vertex_is_fold(v.vid(*this));
    }));
}

void GrowthMesh2d::front_folds_before(const size_t v)
{
    auto& vs = m_unfolded_before.local();
    vs.clear();
    const std::vector<VertexEdge> edges = edges_at_vertex(v);
    if (std::none_of(edges.begin(), edges.end(), [&](const VertexEdge& e) {
            return band_tri_at_front(e.tris[0], e.tris[1]) != size_t(-1);
        }))
        return;
    vs.push_back(v);
    for (const VertexEdge& e : edges) vs.push_back(e.other);
    std::erase_if(vs, [&](const size_t w) { return vertex_is_fold(w); });
}

bool GrowthMesh2d::front_folds_after()
{
    const auto& vs = m_unfolded_before.local();
    return std::none_of(vs.begin(), vs.end(), [&](const size_t w) { return vertex_is_fold(w); });
}

// ---- The labels through the engine's operations

void GrowthMesh2d::capture_labels(
    const std::vector<size_t>& fids,
    Labels& out,
    const size_t from,
    const size_t to) const
{
    out.clear();
    for (const size_t fid : fids) {
        for (size_t k = 0; k < 3; ++k) {
            const Tuple e = tuple_from_edge(fid, k);
            std::array<size_t, 2> x = get_edge_vids(e);
            std::replace(x.begin(), x.end(), from, to);
            if (x[0] != x[1]) out.emplace_back(sorted(x), m_edge_extra[e.eid(*this)].label);
        }
    }
    combine(out);
}

void GrowthMesh2d::assign_labels(const std::vector<size_t>& fids, const Labels& captured)
{
    for (const size_t fid : fids) {
        for (size_t k = 0; k < 3; ++k) {
            const Tuple e = tuple_from_edge(fid, k);
            m_edge_extra[e.eid(*this)].label = label_of(captured, sorted(get_edge_vids(e)));
        }
    }
}

void GrowthMesh2d::close_labels(const std::vector<size_t>& fids)
{
    for (const size_t fid : fids) {
        for (size_t k = 0; k < 3; ++k) {
            const Tuple e = tuple_from_edge(fid, k);
            int& le = m_edge_extra[e.eid(*this)].label;
            le = closed_label(le, m_face_extra[fid].label);
            for (const size_t v : get_edge_vids(e)) {
                int& lv = m_vertex_extra[v].label;
                lv = closed_label(lv, le);
            }
        }
    }
    for (const size_t fid : fids) {
        for (const size_t v : oriented_tri_vids(fid)) {
            // Written only where it changes: another thread may read it at a neighbour it holds.
            VertexExtra2d& x = m_vertex_extra[v];
            if (x.m_is_on_input != (x.label == 1)) x.m_is_on_input = x.label == 1;
            if (x.label != 1 || x.offset >= 0) continue;
            // A vertex just made on I has the entry of the vertices of I around it.
            for (const VertexEdge& e : edges_at_vertex(v)) {
                const VertexExtra2d& y = m_vertex_extra[e.other];
                if (y.label != 1 || y.offset < 0 || m_edge_extra[e.eid].label != 1) continue;
                x.offset = y.offset;
                break;
            }
        }
    }
}

// ---- The splits

void GrowthMesh2d::split_before(std::vector<size_t> split, const std::vector<size_t>& fids)
{
    SplitCache& cache = m_split_cache.local();
    cache.split = std::move(split);
    cache.on_region = false;
    cache.tris.clear();
    for (const size_t f : fids)
        cache.tris.emplace_back(sorted(oriented_tri_vids(f)), m_face_extra[f].label);
    combine(cache.tris);
    capture_labels(fids, cache.edges);
}

void GrowthMesh2d::split_after(const size_t v_id)
{
    const SplitCache& cache = m_split_cache.local();
    // The whole record: the vertex's slot may hold a dead vertex's.
    m_vertex_extra[v_id] = VertexExtra2d();
    m_vertex_extra[v_id].m_is_on_region = cache.on_region;
    const std::vector<size_t> children = get_one_ring_fids_for_vertex(v_id);
    for (const size_t f : children) {
        m_face_extra[f].label =
            label_of(cache.tris, *before_split(sorted(oriented_tri_vids(f)), v_id, cache.split));
        for (size_t k = 0; k < 3; ++k) {
            const Tuple e = tuple_from_edge(f, k);
            const auto x = before_split(sorted(get_edge_vids(e)), v_id, cache.split);
            m_edge_extra[e.eid(*this)].label = x ? label_of(cache.edges, *x) : 0;
        }
    }
    close_labels(children);
    refresh_offset_membership(v_id);
}

bool GrowthMesh2d::split_edge_before(const Tuple& t)
{
    if (!TriOptimizerMesh::split_edge_before(t)) return false;
    const auto [a, b] = get_edge_vids(t);
    split_before({a, b}, get_incident_fids_for_edge(t));
    m_split_cache.local().on_region = edge_is_region(t.eid(*this));
    return true;
}

bool GrowthMesh2d::split_adjust_position(const size_t v_id, const std::vector<Tuple>& children)
{
    // A cut of Growth (m_edge_split_at): at its double point, computed along the edge in doubles,
    // where the engine's is the rounding of the exact one, another double in the last digits.
    if (const auto& at = m_edge_split_at.local()) {
        const std::vector<size_t>& ends = m_split_cache.local().split;
        const size_t to = at->from == ends[0] ? ends[1] : ends[0];
        const Vector2d& p = m_vertex_attribute[at->from].m_posf;
        const Vector2d x = p + at->fraction.to_double() * (m_vertex_attribute[to].m_posf - p);
        if (!m_vertex_attribute[v_id].m_is_rounded || x != m_vertex_attribute[v_id].m_posf)
            place_split_vertex_at(v_id, at->from, to, at->fraction, children, &x);
    }
    // Here: the one hook before the engine tests the halves of a tracked edge against their
    // envelopes, a test that reads the vertex's flags.
    split_after(v_id);
    return true;
}

bool GrowthMesh2d::split_face_before(const Tuple& t)
{
    const size_t fid = t.fid(*this);
    const std::array<size_t, 3> vs = {
        {t.vid(*this),
         t.switch_vertex(*this).vid(*this),
         t.switch_edge(*this).switch_vertex(*this).vid(*this)}};
    split_before({vs.begin(), vs.end()}, {fid});
    SplitCache& cache = m_split_cache.local();
    cache.tri_tags = m_face_attribute[fid];
    cache.edge_tags.clear();
    for (size_t k = 0; k < 3; ++k) {
        const Tuple e = tuple_from_edge(fid, k);
        cache.edge_tags[sorted(get_edge_vids(e))] = m_edge_attribute[e.eid(*this)];
    }
    return true;
}

bool GrowthMesh2d::split_face_after(const Tuple& t)
{
    const SplitCache& cache = m_split_cache.local();
    const Tuple v_tuple = t.switch_edge(*this).switch_vertex(*this);
    const size_t v_id = v_tuple.vid(*this);
    const VertexAttributes& a = m_vertex_attribute[cache.split[0]];
    const VertexAttributes& b = m_vertex_attribute[cache.split[1]];
    const VertexAttributes& c = m_vertex_attribute[cache.split[2]];
    // At the double centroid if that inverts no child, else at the exact one, un-rounded, which is
    // inside and inverts none.
    const Vector2d posf = (a.m_posf + b.m_posf + c.m_posf) / 3;
    const std::vector<Tuple> children = get_one_ring_tris_for_vertex(v_tuple);
    place_split_vertex(v_id, (a.pos() + b.pos() + c.pos()) / 3, children, &posf);
    VertexAttributes& v = m_vertex_attribute[v_id];
    v.on_bbox_faces.clear();
    v.m_is_on_surface = false;
    v.m_sizing_scalar = (a.m_sizing_scalar + b.m_sizing_scalar + c.m_sizing_scalar) / 3;
    v.partition_id = a.partition_id;
    if (m_track_feature_points)
        m_feature_point_attribute[v_id].m_feature_point_id = NO_FEATURE_POINT;
    split_after(v_id);
    for (const Tuple& f : children) {
        const size_t fid = f.fid(*this);
        m_face_attribute[fid] = cache.tri_tags;
        m_face_attribute[fid].m_quality = get_quality(f);
        for (size_t k = 0; k < 3; ++k) {
            const Tuple e = tuple_from_edge(fid, k);
            const auto it = cache.edge_tags.find(sorted(get_edge_vids(e)));
            if (it != cache.edge_tags.end())
                m_edge_attribute[e.eid(*this)] = it->second;
            else
                m_edge_attribute[e.eid(*this)].reset();
        }
    }
    return true;
}

// ---- The collapse

bool GrowthMesh2d::collapse_edge_before(const Tuple& t)
{
    if (!TriOptimizerMesh::collapse_edge_before(t)) return false;
    // For every collapse: O can be a thin band.
    if (!substructure_link_condition(t)) return false;
    const auto& cc = collapse_cache.local();
    if (!collapse_rules_and_state(cc.v1_id, cc.v2_id)) return false;
    m_collapse_region_pre.local() = std::max(
        region_excess(cc.v1_id, m_vertex_attribute[cc.v1_id].m_posf),
        region_excess(cc.v2_id, m_vertex_attribute[cc.v2_id].m_posf));
    return true;
}

bool GrowthMesh2d::collapse_rules_and_state(const size_t v1_id, const size_t v2_id)
{
    const VertexExtra2d& v1 = m_vertex_extra[v1_id];
    const VertexExtra2d& v2 = m_vertex_extra[v2_id];

    if ((v1.m_is_on_input || v2.m_is_on_input) && (v1.m_is_on_offset || v2.m_is_on_offset))
        return false;
    if (!m_collapse_limit_length && v1.m_is_on_offset) return false;
    if (v1.m_is_on_input && !v2.m_is_on_input) return false;
    if (v1.m_is_on_offset && !v2.m_is_on_offset) return false;
    if (v1.m_is_on_region && !v2.m_is_on_region) return false;

    std::vector<size_t> fids = get_one_ring_fids_for_vertex(v1_id);
    const std::vector<size_t>& ring2 = get_one_ring_fids_for_vertex(v2_id);
    fids.insert(fids.end(), ring2.begin(), ring2.end());
    wmtk::vector_unique(fids);
    capture_labels(fids, m_labels_collapse.local(), v1_id, v2_id);

    std::vector<size_t>& link = m_collapse_edge_link.local();
    link.clear();
    for (const size_t fid : get_incident_fids_for_edge(v1_id, v2_id)) {
        for (const size_t w : oriented_tri_vids(fid)) {
            if (w != v1_id && w != v2_id) link.push_back(w);
        }
    }
    front_folds_before(v1_id);
    return true;
}

void GrowthMesh2d::collapse_after_vertex(size_t, const size_t v2_id)
{
    const std::vector<size_t> ring = get_one_ring_fids_for_vertex(v2_id);
    assign_labels(ring, m_labels_collapse.local());
    close_labels(ring);
    // The flags are read from the edges, not combined from the two vertices'.
    std::vector<size_t> changed = m_collapse_edge_link.local();
    changed.push_back(v2_id);
    for (const size_t w : changed) {
        refresh_offset_membership(w);
        m_vertex_extra[w].m_is_on_region = vertex_has_region_edge(w);
    }
}

bool GrowthMesh2d::collapse_edge_after(const Tuple& t)
{
    const auto& cc = collapse_cache.local();
    if (!m_region_sides.empty() && region_excess(cc.v2_id, m_vertex_attribute[cc.v2_id].m_posf) >
                                       std::max(0., m_collapse_region_pre.local())) {
        return false;
    }
    wmtk::vector_erase(m_unfolded_before.local(), cc.v1_id);
    return front_folds_after() && TriOptimizerMesh::collapse_edge_after(t);
}

// ---- The swap

bool GrowthMesh2d::swap_edge_before(const Tuple& t)
{
    if (!TriOptimizerMesh::swap_edge_before(t)) return false;
    const std::optional<Tuple> opp = t.switch_face(*this);
    if (!opp) return false;
    // (a, b) becomes (c, d).
    const size_t c = t.switch_edge(*this).switch_vertex(*this).vid(*this);
    const size_t d = opp->switch_edge(*this).switch_vertex(*this).vid(*this);
    if (c == d) return false;
    const std::vector<VertexEdge> at_c = edges_at_vertex(c);
    if (std::any_of(at_c.begin(), at_c.end(), [&](const VertexEdge& e) { return e.other == d; }))
        return false;
    if (edge_boundary_labels(get_edge_vids(t)) != edge_boundary_labels({{c, d}})) return false;
    capture_labels(get_incident_fids_for_edge(t), m_labels_swap.local());
    return true;
}

bool GrowthMesh2d::swap_edge_after(const Tuple& t)
{
    if (!TriOptimizerMesh::swap_edge_after(t)) return false;
    const std::vector<size_t> fids = get_incident_fids_for_edge(t);
    assign_labels(fids, m_labels_swap.local());
    close_labels(fids);
    return true;
}

// ---- The other hooks

bool GrowthMesh2d::edge_is_on_surface(const std::array<size_t, 2>& vids) const
{
    const auto found = try_tuple_from_edge(vids);
    if (!found) return false;
    // While Growth remeshes the domain wall counts, as in triwild: O may end on it, and no collapse
    // may close O or the rest of the domain up against it.
    const EdgeAttributes& e = m_edge_attribute[std::get<1>(*found)];
    return e.m_is_surface_fs || (m_growth_remeshes && e.m_is_bbox_fs >= 0);
}

bool GrowthMesh2d::vertex_is_on_surface(const size_t vid) const
{
    const std::vector<VertexEdge> edges = edges_at_vertex(vid);
    return std::any_of(edges.begin(), edges.end(), [&](const VertexEdge& e) {
        return edge_is_on_surface({{vid, e.other}});
    });
}

LabelIds GrowthMesh2d::vertex_boundary_labels(const size_t vid) const
{
    LabelIds labels;
    if (!m_vertex_extra[vid].m_is_on_region) return labels;
    for (const VertexEdge& e : edges_at_vertex(vid)) {
        if (edge_is_region(e.eid)) labels.merge(m_edge_attribute[e.eid].labels());
    }
    return labels;
}

LabelIds GrowthMesh2d::edge_boundary_labels(const std::array<size_t, 2>& vids) const
{
    LabelIds labels = vertex_boundary_labels(vids[0]);
    const LabelIds other = vertex_boundary_labels(vids[1]);
    labels.erase_if([&](const LabelId l) { return !other.contains(l); });
    return labels;
}

std::shared_ptr<Envelope> GrowthMesh2d::surface_envelope_for_edge(
    const std::array<size_t, 2>& vids,
    const EdgeAttributes& attr) const
{
    if (attr.m_is_surface_fs && attr.m_surface_class != OFFSET_SURFACE_CLASS)
        return SimWildMeshTri::surface_envelope_for_edge(vids, attr);
    const bool on_front = m_growth_remeshes && m_vertex_extra[vids[0]].m_is_on_offset &&
                          m_vertex_extra[vids[1]].m_is_on_offset;
    const std::shared_ptr<Envelope> front = on_front ? m_offset_envelope : nullptr;
    if (attr.m_is_surface_fs) return front;
    const LabelIds labels = edge_boundary_labels(vids);
    if (labels.none()) return front;
    const std::shared_ptr<Envelope> region =
        m_input_envelopes.empty() ? m_envelope : m_input_envelopes.containment(labels);
    if (!front) return region;
    return std::make_shared<IntersectionEnvelope>(
        std::vector<std::shared_ptr<Envelope>>{region, front});
}

std::shared_ptr<Envelope> GrowthMesh2d::smoothing_energy_envelope(const size_t vid) const
{
    if (m_vertex_extra[vid].m_is_on_region) return SimWildMeshTri::smoothing_energy_envelope(vid);
    return m_growth_remeshes && m_vertex_extra[vid].m_is_on_offset ? m_offset_envelope : nullptr;
}

bool GrowthMesh2d::smooth_before(const Tuple& t)
{
    const size_t vid = t.vid(*this);
    m_smooth_from.local() = m_vertex_attribute[vid].m_posf;
    m_region_excess_pre.local() = region_excess(vid, m_vertex_attribute[vid].m_posf);
    if (!TriOptimizerMesh::smooth_before(t)) return false;
    front_folds_before(vid);
    return true;
}

bool GrowthMesh2d::smooth_after(const Tuple& t)
{
    return TriOptimizerMesh::smooth_after(t) && front_folds_after();
}

bool GrowthMesh2d::smoothing_position_is_allowed(const size_t vid, const Vector2d& p) const
{
    return TriOptimizerMesh::smoothing_position_is_allowed(vid, p) &&
           (!m_growth || m_growth->move_allowed(vid, m_smooth_from.local(), p)) &&
           (m_region_sides.empty() ||
            region_excess(vid, p) <= std::max(0., m_region_excess_pre.local()));
}

size_t GrowthMesh2d::refine_sizing_around_worst(const double max_metric)
{
    // As TriWildMesh::refine_sizing_around_worst().
    const int n_rings = std::max(0, m_params.stuck_refine_rings);
    const double filter_energy = std::min(std::max(max_metric / 100., m_params.stop_energy), 100.);

    // m_quality is the AMIPS2D energy itself: no cube root, unlike 3D.
    const auto worst = wmtk::utils::select_worst_cells(
        tri_capacity(),
        [this](size_t fid) { return tuple_from_tri(fid).is_valid(*this); },
        [this](size_t fid) { return m_face_attribute[fid].m_quality; },
        filter_energy,
        m_params.stuck_refine_num_worst);
    if (worst.empty()) return 0;

    m_force_split_edges.clear();
    if (m_params.stuck_refine_force_split) {
        for (const auto& [unused_score, fid] : worst) {
            m_force_split_edges.insert(
                wmtk::utils::longest_edge(
                    oriented_tri_vids(fid),
                    [this](size_t vid) -> const Vector2d& {
                        return m_vertex_attribute[vid].m_posf;
                    }));
        }
    }

    std::vector<size_t> seeds;
    seeds.reserve(3 * worst.size());
    for (const auto& [unused_score, fid] : worst) {
        for (const size_t v : oriented_tri_vids(fid)) seeds.push_back(v);
    }
    const auto region = wmtk::utils::grow_vertex_region(seeds, n_rings, [this](size_t v) {
        return get_one_ring_vids_for_vertex_duplicate(v);
    });

    const auto refined = wmtk::utils::apply_sizing_refinement(
        region,
        m_params.stuck_refine_factor,
        m_params.stuck_refine_floor(),
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; });
    gradation_smooth_sizing(m_params.stuck_refine_gradation, refined);

    logger().info(
        "[stuck-refine A] worst {} tris (max energy {:.4}, filter {:.4}), refined {} of {} "
        "region vertices",
        worst.size(),
        max_metric,
        filter_energy,
        refined.size(),
        region.size());
    return refined.size();
}

bool GrowthMesh2d::invariants(const std::vector<Tuple>& tris)
{
    return std::none_of(tris.begin(), tris.end(), [&](const Tuple& t) {
        return is_inverted(oriented_tri_vids(t));
    });
}

} // namespace wmtk::components::topological_growth
