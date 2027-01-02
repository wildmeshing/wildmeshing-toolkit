#include "GrowthMesh3d.hpp"

#include "Growth.hpp"
#include "GrowthOperation3d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/io/ComponentIO.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SimplicialEmbedding.hpp>
#include <wmtk/utils/SizingField.hpp>

#include <igl/boundary_facets.h>
#include <igl/is_edge_manifold.h>
#include <igl/is_vertex_manifold.h>
#include <igl/remove_unreferenced.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
// The undo of a trial writes two private members of wmtk::TetMesh, which only an explicit
// instantiation may name from outside.
auto connectivity_3d();
template <auto V, auto T>
struct Connectivity3d
{
    friend auto connectivity_3d() { return std::make_pair(V, T); }
};
template struct Connectivity3d<
    &wmtk::TetMesh::m_vertex_connectivity,
    &wmtk::TetMesh::m_tet_connectivity>;
} // namespace

namespace wmtk::components::topological_growth {

// ---- The input

void GrowthMesh3d::init_from_input(const simwild::InputData& in)
{
    if (in.envelope_reference) { // as simwild's run_3D()
        const io::HeldRows held = io::held_rows(in.V_envelope, in.F_envelope, in.F_envelope_labels);
        init_envelope(held.V, held.F);
        m_F_envelope_labels = held.labels;
        m_has_reference = true;
        m_reference_curves = in.reference_curves;
        set_reference_points(in.reference_points, in.reference_point_labels);
        std::vector<std::array<size_t, 3>> F;
        for (const Eigen::Vector3i& f : m_F_envelope)
            F.push_back({{size_t(f[0]), size_t(f[1]), size_t(f[2])}});
        set_input_curves(m_V_envelope, F, held.labels, &m_reference_curves);
    } else if (in.V_envelope.size() != 0) {
        init_envelope(in.V_envelope, in.F_envelope);
        m_F_envelope_labels = in.F_envelope_labels;
    }
    m_input_features = in.features;
    m_feature_edge_names = in.feature_edge_names;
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
            in.features.empty() ? nullptr : &in.features,
            &in.features_placed,
            in.F_orientation);
    };
    if (in.V_input_r.size() == 0)
        init(in.V_input);
    else
        init(in.V_input_r);
    if (m_params.zero_width_envelope) { // simwild gives it to the envelopes of the labels only
        m_envelope = make_input_envelope(/*exact=*/true);
        m_envelope->init(m_V_envelope, m_F_envelope, m_envelope_eps);
    }
    for (const std::string& name : in.overlay_names)
        m_overlay_tag_ids.insert(m_tag_name_to_id.at(name));
    m_output_tags = output_tag_ids(*this, m_offset_params);

    // Only an edge tag and a point label (one input's curve and its points) may share a name.
    m_tag_name_to_id["ambient"] = simwild::kAmbient;
    m_tag_id_to_name[simwild::kAmbient] = "ambient";
    int64_t next = int64_t(m_tags_count);
    for (size_t j = 0; j < m_face_tag_names.size(); ++j) {
        if (!m_tag_name_to_id.try_emplace(m_face_tag_names[j], next).second)
            log_and_throw_error("Face tag {} is also a tet tag", m_face_tag_names[j]);
        m_tag_id_to_name[next] = m_face_tag_names[j];
        m_face_tag_bit[next++] = int(j);
    }
    for (size_t j = 0; j < m_feature_edge_names.size(); ++j) {
        if (!m_tag_name_to_id.try_emplace(m_feature_edge_names[j], next).second)
            log_and_throw_error("Edge tag {} is also a tet or face tag", m_feature_edge_names[j]);
        m_tag_id_to_name[next] = m_feature_edge_names[j];
        m_edge_tag_bit[next++] = int(j);
    }
    for (size_t j = 0; j < m_point_names.size(); ++j) {
        const auto [it, added] = m_tag_name_to_id.try_emplace(m_point_names[j], next);
        if (added) {
            m_tag_id_to_name[next++] = m_point_names[j];
        } else if (!m_edge_tag_bit.count(it->second)) {
            log_and_throw_error("Point label {} is also a tet or face tag", m_point_names[j]);
        }
        m_point_tag_bit[it->second] = int(j);
    }

    for (const Tuple& f : get_faces()) {
        if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) continue;
        for (const size_t v : get_face_vids(f)) m_vertex_extra[v].m_is_on_region = true;
    }
}

CellTag GrowthMesh3d::region_of(const size_t tid) const
{
    CellTag tags = m_tet_attribute[tid].tags;
    if (simwild::is_ambient(tags, m_overlay_tag_ids)) tags.insert(simwild::kAmbient);
    return tags;
}

CellTag GrowthMesh3d::face_own_tags_held(const size_t fid) const
{
    CellTag own;
    for (const auto& [id, bit] : m_face_tag_bit) {
        if (m_face_attribute[fid].labels().contains(LabelId(bit))) own.insert(id);
    }
    return own;
}

bool GrowthMesh3d::edge_has_tag(const size_t eid, const int bit) const
{
    return m_track_feature_edges && m_feature_edge_attribute[eid]
                                        .labels(FeatureEdgeAttributes::feature)
                                        .contains(LabelId(bit));
}

bool GrowthMesh3d::vertex_has_point(const size_t vid, const int bit) const
{
    if (!m_track_feature_points) return false;
    const size_t f = m_feature_point_attribute[vid].m_feature_point_id;
    return f < m_feature_point_inputs.size() && m_feature_point_inputs[f].contains(LabelId(bit));
}

void GrowthMesh3d::label_tet(const size_t tid)
{
    m_tet_extra[tid].label = 1;
    for (int j = 0; j < 4; ++j) label_face(tuple_from_face(tid, j));
}

void GrowthMesh3d::label_face(const Tuple& f)
{
    m_face_extra[f.fid(*this)].label = 1;
    for (const Tuple& e : {f, f.switch_edge(*this), f.switch_vertex(*this).switch_edge(*this)})
        label_edge(e);
}

void GrowthMesh3d::label_edge(const Tuple& e)
{
    m_edge_attribute[e.eid(*this)].label = 1;
    m_vertex_extra[e.vid(*this)].label = 1;
    m_vertex_extra[e.switch_vertex(*this).vid(*this)].label = 1;
}

void GrowthMesh3d::label_offset(const size_t k)
{
    const std::vector<Tuple> faces = get_faces(), edges = get_edges();
    const Parameters::Offset& offset = m_offset_params.offsets[k];
    if (offset.feature_selection) {
        const std::set<std::string> names = names_in_selection(offset.selection);
        TrackedFeatures tf;
        const auto named = [&](const int id) { return names.count(tf.names[size_t(id)]) > 0; };
        for (const Tuple& t : get_tets())
            if (named(tracked_feature_t(tf, t.tid(*this)))) label_tet(t.tid(*this));
        for (const Tuple& f : faces)
            if (named(tracked_feature_f(tf, get_face_vids(f)))) label_face(f);
        for (const Tuple& e : edges) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            if (named(tracked_feature_e(tf, a, b))) label_edge(e);
        }
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (named(tracked_feature_v(tf, vid))) m_vertex_extra[vid].label = 1;
        }
        check_feature_names(fmt::format("offsets[{}]", k), tf, names);
        return;
    }

    // A simplex has its tets' tags and those of its kind on it or on a simplex it is a face of:
    // "sheet & solid" is the faces of the sheet that bound the solid.
    const simwild::expression_parser::Expression& holds = *offset.expression;
    for (const int64_t tag : holds.tags_involved()) {
        if (!m_tag_id_to_name.count(tag))
            log_and_throw_error("Unknown tag in offsets[{}].selection '{}'", k, offset.selection);
    }
    std::map<size_t, CellTag> own_e, own_v;
    for (const Tuple& f : faces) {
        const CellTag own = face_own_tags_held(f.fid(*this));
        if (own.empty()) continue;
        for (const Tuple& e : {f, f.switch_edge(*this), f.switch_vertex(*this).switch_edge(*this)})
            own_e[e.eid(*this)].insert(own.begin(), own.end());
        for (const size_t v : get_face_vids(f)) own_v[v].insert(own.begin(), own.end());
    }
    for (const Tuple& e : edges) {
        for (const auto& [id, bit] : m_edge_tag_bit) {
            if (!edge_has_tag(e.eid(*this), bit)) continue;
            own_e[e.eid(*this)].insert(id);
            own_v[e.vid(*this)].insert(id);
            own_v[e.switch_vertex(*this).vid(*this)].insert(id);
        }
    }
    const auto tags_at = [&](const std::vector<size_t>& tids, CellTag tags) {
        for (const size_t t : tids) tags.merge(region_of(t));
        return tags;
    };
    const auto own_of = [](const std::map<size_t, CellTag>& own, const size_t id) {
        const auto it = own.find(id);
        return it != own.end() ? it->second : CellTag();
    };
    for (const Tuple& t : get_tets())
        if (holds.eval(region_of(t.tid(*this)))) label_tet(t.tid(*this));
    for (const Tuple& f : faces) {
        if (m_face_extra[f.fid(*this)].label == 1) continue;
        std::vector<size_t> tids = {f.tid(*this)};
        if (const auto opp = f.switch_tetrahedron(*this)) tids.push_back(opp->tid(*this));
        if (holds.eval(tags_at(tids, face_own_tags_held(f.fid(*this))))) label_face(f);
    }
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        if (m_edge_attribute[eid].label == 1) continue;
        if (holds.eval(tags_at(get_incident_tids_for_edge(e), own_of(own_e, eid)))) label_edge(e);
    }
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (m_vertex_extra[vid].label == 1) continue;
        CellTag own = own_of(own_v, vid);
        for (const auto& [id, bit] : m_point_tag_bit)
            if (vertex_has_point(vid, bit)) own.insert(id);
        if (holds.eval(tags_at(get_one_ring_tids_for_vertex(vid), std::move(own))))
            m_vertex_extra[vid].label = 1;
    }
}

void GrowthMesh3d::label_input_complex()
{
    const std::vector<Parameters::Offset>& offsets = m_offset_params.offsets;
    if (offsets.empty()) log_and_throw_error("offsets: no offset to make");

    const std::vector<Tuple> tets = get_tets(), faces = get_faces(), edges = get_edges(),
                             verts = get_vertices();
    std::vector<size_t> union_f, union_e;
    std::vector<int> cell_owner(tet_capacity(), -1), owner(vert_capacity(), -1);
    m_shared_vertex_entries.clear();
    m_inputs.clear();
    for (size_t k = 0; k < offsets.size(); ++k) {
        for (const Tuple& t : tets) m_tet_extra[t.tid(*this)].label = 0;
        for (const Tuple& f : faces) m_face_extra[f.fid(*this)].label = 0;
        for (const Tuple& e : edges) m_edge_attribute[e.eid(*this)].label = 0;
        for (const Tuple& v : verts) m_vertex_extra[v.vid(*this)].label = 0;
        label_offset(k);
        m_inputs.push_back(input_distance());
        std::map<size_t, size_t> cells_with, vertices_with; // how many are of an earlier entry too
        for (const Tuple& t : tets) {
            const size_t tid = t.tid(*this);
            if (m_tet_extra[tid].label == 0) continue;
            if (cell_owner[tid] < 0)
                cell_owner[tid] = int(k);
            else
                ++cells_with[size_t(cell_owner[tid])];
        }
        for (const auto& [j, n] : cells_with)
            log_and_throw_error(
                "offsets[{}] ('{}') and offsets[{}] ('{}') share {} cells: two selections may "
                "share no cell",
                j,
                offsets[j].selection,
                k,
                offsets[k].selection,
                n);
        for (const Tuple& f : faces) {
            if (m_face_extra[f.fid(*this)].label != 0) union_f.push_back(f.fid(*this));
        }
        for (const Tuple& e : edges) {
            if (m_edge_attribute[e.eid(*this)].label != 0) union_e.push_back(e.eid(*this));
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
    for (const Tuple& t : tets)
        m_tet_extra[t.tid(*this)].label = cell_owner[t.tid(*this)] >= 0 ? 1 : 0;
    for (const size_t f : union_f) m_face_extra[f].label = 1;
    for (const size_t e : union_e) m_edge_attribute[e].label = 1;
    for (const Tuple& t : verts) {
        const size_t vid = t.vid(*this);
        VertexExtra& v = m_vertex_extra[vid];
        v.label = owner[vid] >= 0 ? 1 : 0;
        v.offset = owner[vid];
        v.m_is_on_input = v.label == 1;
    }
}

bool GrowthMesh3d::empty_input_complex()
{
    const std::vector<Tuple> vs = get_vertices();
    return std::none_of(vs.begin(), vs.end(), [&](const Tuple& v) {
        return m_vertex_extra[v.vid(*this)].label == 1;
    });
}

std::vector<char> GrowthMesh3d::edges_on_input_faces() const
{
    std::vector<char> on_face(6 * tet_capacity(), 0);
    for (const Tuple& f : get_faces()) {
        if (m_face_extra[f.fid(*this)].label != 1) continue;
        const Tuple f2 = f.switch_edge(*this);
        const Tuple f3 = f.switch_vertex(*this).switch_edge(*this);
        for (const Tuple& e : {f, f2, f3}) on_face[e.eid(*this)] = 1;
    }
    return on_face;
}

InputDistance GrowthMesh3d::input_distance() const
{
    // The order decides between equally near simplices (InputDistance::nearer()): the faces of the
    // solids by their vertices, then the other faces; the segments by their vertices.
    InputDistance input;
    const std::vector<char> on_face = edges_on_input_faces();
    std::vector<char> on_edge(vert_capacity(), 0);
    std::vector<std::array<size_t, 3>> triangles, others;
    for (const Tuple& t : get_faces()) {
        if (m_face_extra[t.fid(*this)].label != 1) continue;
        const auto other = t.switch_tetrahedron(*this);
        const bool a = m_tet_extra[t.tid(*this)].label == 1;
        const bool b = other && m_tet_extra[other->tid(*this)].label == 1;
        if (!(a && b)) (a || b ? triangles : others).push_back(sorted(get_face_vids(t)));
    }
    std::sort(triangles.begin(), triangles.end());
    triangles.insert(triangles.end(), others.begin(), others.end());
    const auto& VA = m_vertex_attribute;
    for (const std::array<size_t, 3>& f : triangles)
        input.add_triangle(VA[f[0]].m_posf, VA[f[1]].m_posf, VA[f[2]].m_posf);
    std::vector<std::array<size_t, 2>> segments;
    for (const Tuple& t : get_edges()) {
        if (m_edge_attribute[t.eid(*this)].label != 1) continue;
        const auto e =
            sorted(std::array<size_t, 2>{{t.vid(*this), t.switch_vertex(*this).vid(*this)}});
        on_edge[e[0]] = on_edge[e[1]] = 1;
        if (!on_face[t.eid(*this)]) segments.push_back(e);
    }
    std::sort(segments.begin(), segments.end());
    for (const std::array<size_t, 2>& e : segments)
        input.add_segment(VA[e[0]].m_posf, VA[e[1]].m_posf);
    for (const Tuple& t : get_vertices()) {
        const size_t v = t.vid(*this);
        if (m_vertex_extra[v].label != 1 || on_edge[v]) continue;
        input.add_segment(m_vertex_attribute[v].m_posf, m_vertex_attribute[v].m_posf);
    }
    input.build();
    return input;
}

// ---- From the input to Growth

namespace {

utils::TetComplex labelled_complex(const GrowthMesh3d& m)
{
    return {
        [&m](const size_t v) { return m.m_vertex_extra[v].label != 0; },
        [&m](const TetMesh::Tuple& e) { return m.m_edge_attribute[e.eid(m)].label != 0; },
        [&m](const TetMesh::Tuple& f) { return m.m_face_extra[f.fid(m)].label != 0; },
        [&m](const TetMesh::Tuple& t) { return m.m_tet_extra[t.tid(m)].label != 0; }};
}

} // namespace

void GrowthMesh3d::construct_offset()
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
            "\tsimplicial embedding of the input: {} tets, {} faces and {} edges split",
            stats.tets_split,
            stats.faces_split,
            stats.edges_split);
    }
    consolidate_mesh();
    // Again from the split faces: a point projected onto the new triangles differs in the last
    // digits. An envelope that came with the input stays.
    if (!m_F_envelope_face_sets.empty())
        init_input_envelopes({}, {}, {}, m_envelope_eps, /*exact=*/true);
    if (!m_has_reference) build_region_sides();
    hold_curves_and_points();
    // Again after the embedding: its faces and edges still lie in the input's envelope.
    if (m_has_reference) check_reference_containment(m_envelope_eps);
    consolidate_mesh();
}

LabelIds GrowthMesh3d::edge_tags_off_input() const
{
    LabelIds off;
    if (!m_track_feature_edges) return off;
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        if (m_edge_attribute[eid].label != 1)
            off.merge(m_feature_edge_attribute[eid].labels(FeatureEdgeAttributes::feature));
    }
    return off;
}

bool GrowthMesh3d::held_by_edge_tag(const LabelIds& tags, const LabelIds& off)
{
    return std::any_of(tags.begin(), tags.end(), [&](const LabelId t) { return !off.contains(t); });
}

void GrowthMesh3d::hold_curves_and_points()
{
    // An edge tag holds an edge of I only if the whole tag lies in I, as one with an edge off I
    // does not hold I within the tube of its own start.
    const double order2_eps = m_envelope_eps * m_offset_params.order2_envelope_ratio;
    const double feature_eps = m_envelope_eps * m_offset_params.feature_envelope_ratio;
    tag_order2_edges(order2_eps, /*exact=*/true);
    const LabelIds off = edge_tags_off_input();
    const std::vector<char> on_face = edges_on_input_faces();
    utils::FeatureInputs curves = m_has_reference ? m_reference_curves : m_input_features;
    utils::EmbedFeaturesResult placed;
    placed.edge_tiling.resize(curves.edges.size());
    // the tagged edges, each under the first input edge of its tag: only the tag is read of it
    std::vector<std::array<size_t, 2>> own;
    std::vector<char> on_edge(vert_capacity(), 0);
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        const std::array<size_t, 2> vs = {{e.vid(*this), e.switch_vertex(*this).vid(*this)}};
        LabelIds tags;
        if (m_track_feature_edges)
            tags = m_feature_edge_attribute[eid].labels(FeatureEdgeAttributes::feature);
        for (const LabelId t : tags) {
            const auto k = std::find(curves.edge_input.begin(), curves.edge_input.end(), int(t));
            placed.edge_tiling[size_t(k - curves.edge_input.begin())].push_back({{vs[0], vs[1]}});
        }
        if (m_edge_attribute[eid].label != 1) continue;
        on_edge[vs[0]] = on_edge[vs[1]] = 1;
        if (!on_face[eid] && !held_by_edge_tag(tags, off)) own.push_back(vs);
    }
    size_t n_anchors = 0;
    if (!own.empty()) {
        std::map<size_t, size_t> vertex_of;
        for (const std::array<size_t, 2>& vs : own) {
            for (const size_t v : vs) {
                if (vertex_of.emplace(v, curves.edge_vertices.size()).second)
                    curves.edge_vertices.push_back(m_vertex_attribute[v].m_posf);
            }
            curves.edges.push_back({{vertex_of.at(vs[0]), vertex_of.at(vs[1])}});
            curves.edge_input.push_back(int(m_feature_edge_names.size()));
            placed.edge_tiling.push_back({{{vs[0], vs[1]}}});
        }
    }
    if (!m_input_features.edges.empty() || !own.empty()) {
        tag_feature_edges(placed, &curves, feature_eps, /*exact=*/true);
        if (m_has_reference) {
            m_reference_curves = curves;
            init_reference_feature_tubes(feature_eps, /*exact=*/true);
        }
    }
    if (!own.empty()) {
        // Their ends and junctions; the engine labels the input points anew.
        std::vector<size_t> point_vids;
        m_input_point_labels.clear();
        for (const Tuple& t : get_vertices()) {
            for (int j = 0; j < int(m_point_names.size()); ++j) {
                if (!vertex_has_point(t.vid(*this), j)) continue;
                point_vids.push_back(t.vid(*this));
                m_input_point_labels.push_back(j);
            }
        }
        n_anchors = anchor_feature_points(point_vids, order2_eps, feature_eps);
    }
    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        if (m_vertex_extra[vid].label != 1 || on_edge[vid]) continue;
        enable_feature_point_tracking();
        const bool order2 = vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::order2);
        n_anchors +=
            anchor_feature_point(vid, order2 ? std::min(order2_eps, feature_eps) : feature_eps);
    }
    logger().info(
        "\t[curves] {} edges of the input that no tag holds, held as one more curve; {} ends, "
        "junctions and points anchored for them (eps {:.6g})",
        own.size(),
        n_anchors,
        feature_eps);
}

size_t GrowthMesh3d::flood_fill(std::vector<size_t>* piece)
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
            for (const size_t u : get_one_ring_vids_for_vertex(v)) {
                if (piece_of[u] != size_t(-1)) continue;
                if (m_edge_attribute[tuple_from_edge({{v, u}}).eid(*this)].label == 0) continue;
                piece_of[u] = n;
                open.push_back(u);
            }
        }
        ++n;
    }
    if (piece) *piece = std::move(piece_of);
    return n;
}

bool GrowthMesh3d::offset_is_manifold()
{
    std::vector<Vector4i> tets;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (m_tet_extra[tid].label == 0) continue;
        const auto vs = oriented_tet_vids(tid);
        tets.emplace_back(vs[0], vs[1], vs[2], vs[3]);
    }
    MatrixXi T(tets.size(), 4);
    for (size_t i = 0; i < tets.size(); ++i) T.row(i) = tets[i];
    MatrixXi boundary;
    igl::boundary_facets(T, boundary);

    // The front: the boundary of O less its faces of I (all three vertices in I), as I may be
    // non-manifold.
    std::vector<int> rows;
    for (int i = 0; i < boundary.rows(); ++i) {
        for (int j = 0; j < 3; ++j) {
            if (m_vertex_extra[size_t(boundary(i, j))].label == 1) continue;
            rows.push_back(i);
            break;
        }
    }
    if (rows.empty()) return true;
    MatrixXi F(rows.size(), 3);
    for (size_t i = 0; i < rows.size(); ++i) F.row(i) = boundary.row(rows[i]);

    VectorXi I, J;
    igl::remove_unreferenced(F.maxCoeff() + 1, F, I, J);
    F = F.unaryExpr([&](const int v) { return I(v); }).eval();
    VectorXi B;
    return igl::is_edge_manifold(F) && igl::is_vertex_manifold(F, B);
}

// ---- The regions

bool GrowthMesh3d::face_bounds_regions(const Tuple& f) const
{
    if (has_face_tag(m_face_attribute[f.fid(*this)].labels())) return true;
    const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
    if (!opp) return false; // the wall bounds none: the box rule holds it
    const auto regions = [&](const size_t t) {
        CellTag tags = m_tet_attribute[t].tags;
        if (cell_is_offset_band(t)) simwild::add_tags(tags, {simwild::kAmbient}, m_overlay_tag_ids);
        return tags;
    };
    return regions(f.tid(*this)) != regions(opp->tid(*this));
}

void GrowthMesh3d::set_offset_tags(const std::vector<size_t>& entries)
{
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!cell_is_offset_band(tid)) continue;
        CellTag& tags = m_tet_attribute[tid].tags;
        simwild::add_tags(tags, {simwild::kAmbient}, m_overlay_tag_ids);
        simwild::add_tags(tags, m_output_tags[entries[tid]], m_overlay_tag_ids);
    }
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
        if (!has_face_tag(m_face_attribute[fid].labels()) || m_face_extra[fid].label == 1 || !opp ||
            !cell_is_offset_band(f.tid(*this)) || !cell_is_offset_band(opp->tid(*this)))
            continue;
        m_face_attribute[fid].labels_mut().erase_if(
            [&](const LabelId l) { return size_t(l) < m_face_tag_names.size(); });
    }
}

void GrowthMesh3d::untrack_covered_boundaries()
{
    std::vector<size_t> corners;
    std::vector<std::array<size_t, 2>> edges;
    size_t n = 0;
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (!face_is_region(fid) || m_face_extra[fid].label == 1 || face_bounds_regions(f))
            continue;
        m_face_attribute[fid].reset();
        ++n;
        const std::array<size_t, 3> vs = sorted(get_face_vids(f));
        corners.insert(corners.end(), vs.begin(), vs.end());
        for (const auto& [i, j] : {std::pair{0, 1}, {0, 2}, {1, 2}})
            edges.push_back({{vs[size_t(i)], vs[size_t(j)]}});
    }
    wmtk::vector_unique(corners);
    wmtk::vector_unique(edges);
    if (m_track_feature_edges) {
        for (const std::array<size_t, 2>& e : edges) {
            FeatureEdgeAttributes& tags = m_feature_edge_attribute[tuple_from_edge(e).eid(*this)];
            if (tags.has(FeatureEdgeAttributes::order2) && !holds_order2_edge_at(e))
                tags.remove(FeatureEdgeAttributes::order2);
        }
    }
    for (const size_t v : corners) {
        m_vertex_extra[v].m_is_on_region = vertex_has_region_face(v);
        m_vertex_attribute[v].m_is_on_surface = vertex_has_tracked_face(v);
    }
    logger().info("\t[tracked faces] {} faces that the band covered no longer bound regions", n);
}

void GrowthMesh3d::warn_if_offset_reaches_domain_boundary() const
{
    size_t n = 0;
    for (const Tuple& f : get_faces())
        n += !f.switch_tetrahedron(*this) && cell_is_offset_band(f.tid(*this));
    if (n == 0) return;
    logger().warn(
        "The offset reaches the domain boundary: {} of its faces lie on the bounding box, where it "
        "cannot be target_distance ({}) from the input. Reduce target_distance, or give the input "
        "a wider background.",
        n,
        m_offset_params.target_distance);
}

void GrowthMesh3d::build_region_sides()
{
    // Each tracked face between two tets, once per tag one side has and the other lacks.
    std::map<int64_t, std::pair<std::vector<std::array<size_t, 3>>, std::vector<Vector3d>>> by_tag;
    for (const Tuple& f : get_faces()) {
        if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) continue;
        const std::optional<Tuple> o = f.switch_tetrahedron(*this);
        if (!o) continue;
        const std::array<size_t, 3> fv = get_face_vids(f);
        const Vector3d& p0 = m_vertex_attribute[fv[0]].m_posf;
        const Vector3d n =
            (m_vertex_attribute[fv[1]].m_posf - p0).cross(m_vertex_attribute[fv[2]].m_posf - p0);
        if (!(n.squaredNorm() > 0.)) continue;
        const std::array<size_t, 2> cells{{f.tid(*this), o->tid(*this)}};
        for (int k = 0; k < 2; ++k) {
            const CellTag& in = m_tet_attribute[cells[size_t(k)]].tags;
            const CellTag& out = m_tet_attribute[cells[size_t(1 - k)]].tags;
            // the inside cell's corner off the face: the normal points away from it
            Vector3d apex = Vector3d::Zero();
            for (const size_t x : oriented_tet_vids(cells[size_t(k)]))
                if (x != fv[0] && x != fv[1] && x != fv[2]) apex = m_vertex_attribute[x].m_posf;
            const Vector3d nk = (n.dot(apex - p0) > 0. ? -n : n).normalized();
            for (const int64_t t : in) {
                if (out.count(t)) continue;
                auto& e = by_tag[t];
                e.first.push_back(fv);
                e.second.push_back(nk);
            }
        }
    }
    m_region_sides.clear();
    for (auto& [tag, fs] : by_tag) {
        RegionSide R;
        R.tag = tag;
        std::map<size_t, int> local;
        std::vector<Eigen::Vector3d> V;
        std::vector<Eigen::Vector3i> F;
        for (const auto& fv : fs.first) {
            Eigen::Vector3i tri;
            for (int i = 0; i < 3; ++i) {
                const auto [it, fresh] = local.emplace(fv[size_t(i)], int(V.size()));
                if (fresh) V.push_back(m_vertex_attribute[fv[size_t(i)]].m_posf);
                tri[i] = it->second;
            }
            F.push_back(tri);
        }
        R.n_vertices = V.size();
        R.face_n = std::move(fs.second);
        R.vert_n.assign(V.size(), Vector3d::Zero());
        for (size_t i = 0; i < F.size(); ++i) {
            for (int a = 0; a < 3; ++a) {
                const size_t x = size_t(F[i][a]), y = size_t(F[i][(a + 1) % 3]);
                R.vert_n[x] += R.face_n[i];
                // From an explicit zero: with assertions on, Eigen leaves a new vector unset.
                const std::array<size_t, 2> e = {{std::min(x, y), std::max(x, y)}};
                R.edge_n.try_emplace(e, Vector3d::Zero()).first->second += R.face_n[i];
            }
        }
        R.env = std::make_shared<Envelope>(/*exact=*/true);
        R.env->init(V, F, m_envelope_eps);
        logger().info(
            "\t[region sides] tet tag {}: {} boundary faces, oriented out of the region",
            tag,
            F.size());
        m_region_sides.push_back(std::move(R));
    }
}

double GrowthMesh3d::region_excess(const size_t vid, const Vector3d& p) const
{
    if (m_region_sides.empty() || !m_vertex_extra[vid].m_is_on_offset) return 0.;
    std::vector<const CellTag*> sets;
    for (const size_t t : get_one_ring_tids_for_vertex(vid))
        if (!cell_is_offset_band(t)) sets.push_back(&m_tet_attribute[t].tags);
    if (sets.empty()) return 0.;
    double worst = 0.;
    for (const RegionSide& R : m_region_sides) {
        Vector3d y, dir;
        int dim = -1;
        long long id = -1;
        const double dist = std::sqrt(R.env->nearest_point_feature(p, y, dim, dir, id));
        if (!(dist > m_envelope_eps)) continue; // on the boundary, to the envelope's width
        Vector3d N = Vector3d::Zero();
        if (dim == 2) {
            N = R.face_n[size_t(id)];
        } else if (dim == 1) {
            const size_t a = size_t(id) / R.n_vertices, b = size_t(id) % R.n_vertices;
            const auto it = R.edge_n.find({{std::min(a, b), std::max(a, b)}});
            if (it != R.edge_n.end()) N = it->second;
        } else if (dim == 0) {
            N = R.vert_n[size_t(id)];
        }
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

size_t GrowthMesh3d::band_tet_at_front(const size_t ta, const size_t tb) const
{
    const int a = m_tet_extra[ta].label;
    const int b = tb == size_t(-1) ? 0 : m_tet_extra[tb].label;
    if (a == 2 && b == 0) return ta;
    if (a == 0 && b == 2) return tb;
    return size_t(-1);
}

bool GrowthMesh3d::face_is_offset_surface_live(const Tuple& f) const
{
    const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
    return band_tet_at_front(f.tid(*this), opp ? opp->tid(*this) : size_t(-1)) != size_t(-1);
}

std::vector<GrowthMesh3d::EdgeFace> GrowthMesh3d::faces_at_edge(const size_t a, const size_t b)
    const
{
    std::vector<EdgeFace> faces;
    for (const size_t tid : get_one_ring_tids_for_vertex(a)) { // ascending
        const auto vs = oriented_tet_vids(tid);
        if (std::find(vs.begin(), vs.end(), b) == vs.end()) continue;
        for (const size_t c : vs) {
            if (c == a || c == b) continue;
            const auto f = std::find_if(faces.begin(), faces.end(), [&](const EdgeFace& x) {
                return x.c == c;
            });
            if (f != faces.end())
                f->tets[1] = tid;
            else
                faces.push_back({c, {{tid, size_t(-1)}}});
        }
    }
    return faces;
}

bool GrowthMesh3d::vertex_has_tracked_face(const size_t vid) const
{
    const std::vector<VertexFace> faces = faces_at_vertex(vid);
    return std::any_of(faces.begin(), faces.end(), [&](const VertexFace& f) {
        return m_face_attribute[f.fid].m_is_surface_fs;
    });
}

bool GrowthMesh3d::vertex_has_region_face(const size_t vid) const
{
    const std::vector<VertexFace> faces = faces_at_vertex(vid);
    return std::any_of(faces.begin(), faces.end(), [&](const VertexFace& f) {
        return face_is_region(f.fid);
    });
}

bool GrowthMesh3d::vertex_is_held(const size_t vid) const
{
    if (!m_vertex_attribute[vid].m_is_on_surface) return false;
    const std::vector<VertexFace> faces = faces_at_vertex(vid);
    return std::any_of(faces.begin(), faces.end(), [&](const VertexFace& f) {
        if (!m_face_attribute[f.fid].m_is_surface_fs) return false;
        return face_is_region(f.fid) ||
               band_tet_at_front(f.tets[0], f.tets.size() == 2 ? f.tets[1] : size_t(-1)) ==
                   size_t(-1);
    });
}

void GrowthMesh3d::label_offset_boundary()
{
    for (const Tuple& t : get_tets()) m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);

    size_t n = 0, n_region = 0;
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (m_face_extra[fid].label != 2) continue;
        const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
        if (!opp) continue; // on the domain wall: the box rule holds it
        if (m_tet_extra[f.tid(*this)].label == m_tet_extra[opp->tid(*this)].label) continue;
        ++n;
        if (face_is_region(fid)) {
            ++n_region;
        } else {
            m_face_attribute[fid].m_is_surface_fs = true;
            m_face_attribute[fid].m_surface_class = OFFSET_SURFACE_CLASS;
        }
        for (const size_t vid : get_face_vids(f)) {
            m_vertex_extra[vid].m_is_on_offset = true;
            m_vertex_attribute[vid].m_is_on_surface = true;
        }
    }
    logger().info("\tfront: {} faces, {} of them on the boundary of a region", n, n_region);
}

void GrowthMesh3d::init_vertex_order()
{
    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        m_vertex_attribute[vid].m_order = compute_vertex_order(vid);
    }
}

void GrowthMesh3d::refresh_offset_membership(const size_t vid)
{
    // Const reads only: a non-const read records the entry for rollback, and a tet at vid may have
    // corners the operation has not locked, so two threads could write one tet's tags back twice.
    const auto faces = m_growth_remeshes ? faces_at_vertex(vid) : std::vector<VertexFace>();
    const auto& FX = std::as_const(m_face_extra);
    const auto& TX = std::as_const(m_tet_extra);
    m_vertex_extra[vid].m_is_on_offset =
        std::any_of(faces.begin(), faces.end(), [&](const VertexFace& f) {
            return FX[f.fid].label == 2 && f.tets.size() == 2 &&
                   TX[f.tets[0]].label != TX[f.tets[1]].label;
        });
}

void GrowthMesh3d::build_offset_envelope(const double eps)
{
    std::vector<Eigen::Vector3i> tris;
    for (const Tuple& f : get_faces()) {
        if (!face_is_offset_surface_live(f)) continue;
        const auto vs = get_face_vids(f);
        tris.emplace_back(int(vs[0]), int(vs[1]), int(vs[2]));
    }
    m_offset_envelope = nullptr;
    if (tris.empty()) return;
    std::vector<Eigen::Vector3d> verts(vert_capacity());
    for (size_t i = 0; i < vert_capacity(); ++i) verts[i] = m_vertex_attribute[i].m_posf;
    m_offset_envelope = std::make_shared<Envelope>(/*exact=*/true);
    m_offset_envelope->init(verts, tris, eps);
}

void GrowthMesh3d::grow()
{
    Growth<3>(*this).run();
    m_distance_over_target.assign(vert_capacity(), 0.);
    for (const size_t v : all_vertex_ids())
        m_distance_over_target[v] = distance_to_inputs(m_inputs, m_vertex_attribute[v].m_posf) /
                                    m_offset_params.target_distance;
}

// ---- What the loop needs of the mesh

void GrowthMesh3d::copy_vertex(Copy& kept, const size_t v, const bool back)
{
    copy_entry(this->*connectivity_3d().first, kept.vertices, v, back);
    copy_entry(m_vertex_attribute.m_attributes, kept.vertex_attribute, v, back);
    copy_entry(m_vertex_extra.m_attributes, kept.vertex_extra, v, back);
}

// A face's and an edge's record is at its lowest tet.
void GrowthMesh3d::copy_cell(Copy& kept, const size_t c, const bool back)
{
    copy_entry(this->*connectivity_3d().second, kept.cells, c, back);
    copy_entry(m_tet_attribute.m_attributes, kept.tet_attribute, c, back);
    copy_entry(m_tet_extra.m_attributes, kept.tet_extra, c, back);
    for (size_t i = 4 * c; i < 4 * c + 4; ++i) {
        copy_entry(m_face_attribute.m_attributes, kept.face_attribute, i, back);
        copy_entry(m_face_extra.m_attributes, kept.face_extra, i, back);
    }
    for (size_t i = 6 * c; i < 6 * c + 6; ++i) {
        copy_entry(m_edge_attribute.m_attributes, kept.edge_attribute, i, back);
        if (m_track_feature_edges)
            copy_entry(m_feature_edge_attribute.m_attributes, kept.feature_edge_attribute, i, back);
    }
}

void GrowthMesh3d::remove_from(const size_t first_vertex, const size_t first_cell)
{
    auto& vertices = this->*connectivity_3d().first;
    auto& cells = this->*connectivity_3d().second;
    for (size_t v = first_vertex; v < vert_capacity(); ++v) {
        vertices[v].m_conn_tets.clear();
        vertices[v].m_is_removed = true;
    }
    for (size_t c = first_cell; c < tet_capacity(); ++c) cells[c].m_is_removed = true;
}

double GrowthMesh3d::read_energy(const size_t c)
{
    // the engine's quality of a tet is AMIPS cubed
    return std::cbrt(m_tet_attribute[c].m_quality = get_quality(oriented_tet_vids(c)));
}

void GrowthMesh3d::prepare_passes()
{
    m_params.check_surface_folds = true;
    init_vertex_order();
    compute_vertex_partition_morton(); // for the threads
}

void GrowthMesh3d::release_front()
{
    m_growth_remeshes = false;
    m_high_valence_claim.reset(); // it is the split pass's: a cut of Growth is not refused
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (!face_is_offset(fid)) continue;
        m_face_attribute[fid].m_is_surface_fs = false;
        m_face_attribute[fid].m_surface_class = 0;
    }
    for (const size_t v : all_vertex_ids()) {
        m_vertex_extra[v].m_is_on_offset = false;
        m_vertex_attribute[v].m_is_on_surface = vertex_has_tracked_face(v);
    }
}

// ---- The folds of the front

std::optional<GrowthMesh3d::FrontFace> GrowthMesh3d::front_face(
    const std::array<size_t, 3>& vids,
    const size_t band) const
{
    const Vector3d& p = m_vertex_attribute[vids[0]].m_posf;
    Vector3d n =
        (m_vertex_attribute[vids[1]].m_posf - p).cross(m_vertex_attribute[vids[2]].m_posf - p);
    if (!(n.norm() > 0.)) return std::nullopt;
    for (const size_t v : oriented_tet_vids(band)) {
        if (v == vids[0] || v == vids[1] || v == vids[2]) continue;
        if (n.dot(p - m_vertex_attribute[v].m_posf) < 0.) n = -n;
    }
    return FrontFace{vids, n};
}

double GrowthMesh3d::field_angle(const FrontFace& f) const
{
    const auto& VA = m_vertex_attribute;
    const Vector3d g = m_growth->gradient(
        (VA[f.vids[0]].m_posf + VA[f.vids[1]].m_posf + VA[f.vids[2]].m_posf) / 3.);
    if (!(g.norm() > 0.)) return std::numeric_limits<double>::quiet_NaN();
    // atan2 of the cross and dot products: accurate at every angle, unlike acos near 0 and 180.
    return std::atan2(f.n.cross(g).norm(), f.n.dot(g)) * 180. / M_PI;
}

bool GrowthMesh3d::is_fold(const FrontFace& a, const FrontFace& b) const
{
    const double angle = m_offset_params.foldover_angle;
    if (!(a.n.normalized().dot(b.n.normalized()) < -std::cos(angle * M_PI / 180.))) return false;
    return !(field_angle(a) <= angle && field_angle(b) <= angle);
}

bool GrowthMesh3d::edge_is_fold(const size_t a, const size_t b) const
{
    std::vector<FrontFace> fs;
    for (const EdgeFace& f : faces_at_edge(a, b)) {
        const size_t band = band_tet_at_front(f.tets[0], f.tets[1]);
        if (band == size_t(-1)) continue;
        if (const auto x = front_face(sorted<3>({{a, b, f.c}}), band)) fs.push_back(*x);
    }
    return fs.size() == 2 && is_fold(fs[0], fs[1]);
}

size_t GrowthMesh3d::count_folds() const
{
    std::map<std::array<size_t, 2>, std::vector<FrontFace>> by_edge;
    for (const Tuple& t : get_faces()) {
        const std::optional<Tuple> opp = t.switch_tetrahedron(*this);
        const size_t band = band_tet_at_front(t.tid(*this), opp ? opp->tid(*this) : size_t(-1));
        if (band == size_t(-1)) continue;
        const auto f = front_face(get_face_vids(t), band);
        if (!f) continue;
        for (const auto& [i, j] : {std::pair{0, 1}, {0, 2}, {1, 2}})
            by_edge[sorted(std::array<size_t, 2>{{f->vids[size_t(i)], f->vids[size_t(j)]}})]
                .push_back(*f);
    }
    return size_t(std::count_if(by_edge.begin(), by_edge.end(), [&](const auto& e) {
        return e.second.size() == 2 && is_fold(e.second[0], e.second[1]);
    }));
}

std::vector<std::array<size_t, 2>> GrowthMesh3d::folds_around(const std::vector<size_t>& vs) const
{
    std::vector<std::array<size_t, 2>> edges;
    for (const std::array<size_t, 3>& f : tracked_faces_around(vs, false)) {
        for (const auto& [i, j] : {std::pair{0, 1}, {0, 2}, {1, 2}})
            edges.push_back({{f[size_t(i)], f[size_t(j)]}});
    }
    wmtk::vector_unique(edges);
    std::erase_if(edges, [&](const auto& e) { return !edge_is_fold(e[0], e[1]); });
    return edges;
}

void GrowthMesh3d::tracked_surface_before(const std::vector<size_t>& vs, const bool all)
{
    if (all) return;
    auto& folds = m_folds_before.local();
    folds = folds_around(vs);
    for (std::array<size_t, 2>& e : folds) { // vs of a collapse: the removed vertex, the kept one
        std::replace(e.begin(), e.end(), vs.front(), vs.back());
        std::sort(e.begin(), e.end());
    }
}

bool GrowthMesh3d::tracked_surface_after(const std::vector<size_t>& vs, const bool all)
{
    if (all) return true;
    const auto& before = m_folds_before.local();
    const auto folds = folds_around(vs);
    if (std::all_of(folds.begin(), folds.end(), [&](const auto& e) {
            return std::find(before.begin(), before.end(), e) != before.end();
        }))
        return true;
    ++m_surface_fold_refusals;
    return false;
}

// ---- The labels through the engine's operations

void GrowthMesh3d::capture_labels(
    const std::vector<size_t>& tids,
    Labels& out,
    const size_t from,
    const size_t to) const
{
    out.faces.clear();
    out.edges.clear();
    const auto add = [&](auto& labels, auto x, const int label) {
        std::replace(x.begin(), x.end(), from, to);
        std::sort(x.begin(), x.end());
        if (std::adjacent_find(x.begin(), x.end()) == x.end()) labels.emplace_back(x, label);
    };
    for (const size_t tid : tids) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            add(out.faces, get_face_vids(f), m_face_extra[f.fid(*this)].label);
        }
        for (int j = 0; j < 6; ++j) {
            const Tuple e = tuple_from_edge(tid, j);
            add(out.edges,
                std::array<size_t, 2>{{e.vid(*this), e.switch_vertex(*this).vid(*this)}},
                m_edge_attribute[e.eid(*this)].label);
        }
    }
    combine(out.faces);
    combine(out.edges);
}

void GrowthMesh3d::assign_labels(const std::vector<size_t>& tids, const Labels& captured)
{
    for (const size_t tid : tids) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            m_face_extra[f.fid(*this)].label = label_of(captured.faces, sorted(get_face_vids(f)));
        }
        for (int j = 0; j < 6; ++j) {
            const Tuple e = tuple_from_edge(tid, j);
            m_edge_attribute[e.eid(*this)].label = label_of(
                captured.edges,
                sorted<2>({{e.vid(*this), e.switch_vertex(*this).vid(*this)}}));
        }
    }
}

void GrowthMesh3d::close_labels(const std::vector<size_t>& tids)
{
    for (const size_t tid : tids) {
        const int lt = m_tet_extra[tid].label;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            int& lf = m_face_extra[f.fid(*this)].label;
            lf = closed_label(lf, lt);
            for (const Tuple& e :
                 {f, f.switch_edge(*this), f.switch_vertex(*this).switch_edge(*this)}) {
                int& le = m_edge_attribute[e.eid(*this)].label;
                le = closed_label(le, lf);
                for (const size_t v : {e.vid(*this), e.switch_vertex(*this).vid(*this)}) {
                    int& lv = m_vertex_extra[v].label;
                    lv = closed_label(lv, le);
                }
            }
        }
    }
    for (const size_t tid : tids) {
        for (const size_t v : oriented_tet_vids(tid)) {
            // Written only where it changes: another thread may read it at a neighbour it holds.
            VertexExtra& x = m_vertex_extra[v];
            if (x.m_is_on_input != (x.label == 1)) x.m_is_on_input = x.label == 1;
            if (x.label != 1 || x.offset >= 0) continue;
            // A vertex just made on I has the entry of the vertices of I around it.
            for (const size_t u : get_one_ring_vids_for_vertex(v)) {
                const VertexExtra& y = m_vertex_extra[u];
                if (y.label != 1 || y.offset < 0) continue;
                if (m_edge_attribute[tuple_from_edge({{v, u}}).eid(*this)].label != 1) continue;
                x.offset = y.offset;
                break;
            }
        }
    }
}

// ---- The splits

void GrowthMesh3d::split_before(std::vector<size_t> split, const std::vector<size_t>& tids)
{
    SplitCache& cache = m_split_cache.local();
    cache.split = std::move(split);
    cache.on_region = false;
    cache.tets.clear();
    for (const size_t t : tids)
        cache.tets.push_back({sorted(oriented_tet_vids(t)), {m_tet_attribute[t], m_tet_extra[t]}});
    capture_labels(tids, cache.labels);
}

void GrowthMesh3d::split_after(const size_t v_id)
{
    const SplitCache& cache = m_split_cache.local();
    // The whole record: the vertex's slot may hold a dead vertex's.
    m_vertex_extra[v_id] = VertexExtra();
    m_vertex_extra[v_id].m_is_on_region = cache.on_region;
    const std::vector<size_t> children = get_one_ring_tids_for_vertex(v_id);
    for (const size_t t : children) {
        const auto old = before_split(sorted(oriented_tet_vids(t)), v_id, cache.split);
        const auto it = std::find_if(cache.tets.begin(), cache.tets.end(), [&](const auto& x) {
            return x.first == *old;
        });
        std::tie(m_tet_attribute[t], m_tet_extra[t]) = it->second;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            const auto x = before_split(sorted(get_face_vids(f)), v_id, cache.split);
            m_face_extra[f.fid(*this)].label = x ? label_of(cache.labels.faces, *x) : 0;
        }
        for (int j = 0; j < 6; ++j) {
            const Tuple e = tuple_from_edge(t, j);
            const auto x = before_split(
                sorted<2>({{e.vid(*this), e.switch_vertex(*this).vid(*this)}}),
                v_id,
                cache.split);
            m_edge_attribute[e.eid(*this)].label = x ? label_of(cache.labels.edges, *x) : 0;
        }
    }
    close_labels(children);
    refresh_offset_membership(v_id);
}

bool GrowthMesh3d::split_before_cells(const Tuple& edge, const std::vector<Tuple>& parents)
{
    const size_t a = edge.vid(*this), b = edge.switch_vertex(*this).vid(*this);
    std::vector<size_t> tids;
    for (const Tuple& t : parents) tids.push_back(t.tid(*this));
    split_before({a, b}, tids);
    if (m_vertex_extra[a].m_is_on_region && m_vertex_extra[b].m_is_on_region) {
        const std::vector<EdgeFace> faces = faces_at_edge(a, b);
        m_split_cache.local().on_region =
            std::any_of(faces.begin(), faces.end(), [&](const EdgeFace& f) {
                return face_is_region(face_id_in(sorted<3>({{a, b, f.c}}), f.tets[0]));
            });
    }
    return true;
}

bool GrowthMesh3d::split_adjust_position(const size_t v_id, const std::vector<Tuple>& children)
{
    // A cut of Growth (m_edge_split_at): at its double point, computed along the edge in doubles,
    // where the engine's is the rounding of the exact one, another double in the last digits.
    if (const auto& at = m_edge_split_at.local()) {
        const std::vector<size_t>& ends = m_split_cache.local().split;
        const size_t to = at->from == ends[0] ? ends[1] : ends[0];
        const Vector3d& p = m_vertex_attribute[at->from].m_posf;
        const Vector3d x = p + at->fraction.to_double() * (m_vertex_attribute[to].m_posf - p);
        if (!m_vertex_attribute[v_id].m_is_rounded || x != m_vertex_attribute[v_id].m_posf)
            place_split_vertex_at(v_id, at->from, to, at->fraction, children, &x);
    }
    return true;
}

bool GrowthMesh3d::split_after_cells(size_t, size_t, const size_t v_id, const std::vector<Tuple>&)
{
    split_after(v_id);
    return true;
}

void GrowthMesh3d::centroid_split_before(std::vector<size_t> split, const std::vector<size_t>& tids)
{
    split_before(std::move(split), tids);
    SplitCache& cache = m_split_cache.local();
    cache.face_tags.clear();
    for (const size_t t : tids) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            cache.face_tags[sorted(get_face_vids(f))] = m_face_attribute[f.fid(*this)];
        }
    }
    if (m_track_feature_edges) feature_edges_cache(tids, cache.edge_tags);
}

void GrowthMesh3d::centroid_split_after(const size_t v_id)
{
    const SplitCache& cache = m_split_cache.local();
    const int n = int(cache.split.size());
    // At the double centroid if that inverts no child, else at the exact one, un-rounded, which is
    // inside and inverts none.
    Vector3d posf = Vector3d::Zero();
    Vector3r exact = Vector3r::Zero();
    double sizing = 0.;
    std::vector<int> walls = m_vertex_attribute[cache.split[0]].on_bbox_faces;
    for (const size_t u : cache.split) {
        const VertexAttributes& x = m_vertex_attribute[u];
        posf += x.m_posf;
        exact += x.pos();
        sizing += x.m_sizing_scalar;
        walls = wmtk::set_intersection(walls, x.on_bbox_faces);
    }
    posf /= n;
    exact /= Rational(n);
    const std::vector<Tuple> children = get_one_ring_tets_for_vertex(tuple_from_vertex(v_id));
    place_split_vertex(v_id, exact, children, &posf);
    m_vertex_attribute[v_id].m_sizing_scalar = sizing / n;
    m_vertex_attribute[v_id].on_bbox_faces = walls;
    m_vertex_attribute[v_id].m_is_on_surface = cache.on_region;
    if (m_track_feature_points)
        m_feature_point_attribute[v_id].m_feature_point_id = NO_FEATURE_POINT;
    split_after(v_id);
    for (const Tuple& t : children) {
        const size_t tid = t.tid(*this);
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            FaceAttributes& tags = m_face_attribute[f.fid(*this)];
            const std::array<size_t, 3> x = sorted(get_face_vids(f));
            const auto old = before_split(x, v_id, cache.split);
            if (!old) {
                tags.reset();
                continue;
            }
            tags = cache.face_tags.at(*old);
            if (*old == x) continue;
            // the orientation goes by the order of the vertices, v_id in the place of the old one
            std::array<size_t, 3> piece = *old;
            for (size_t& u : piece)
                if (std::find(x.begin(), x.end(), u) == x.end()) u = v_id;
            tags.set_orientation_from(cache.face_tags.at(*old), *old, piece);
        }
        set_cell_quality(tid, get_quality(t));
    }
    if (m_track_feature_edges) feature_edges_restore_region(children, cache.edge_tags);
}

bool GrowthMesh3d::split_face_before(const Tuple& t)
{
    const std::array<size_t, 3> f = get_face_vids(t);
    std::vector<size_t> tids = {t.tid(*this)};
    if (const auto opp = t.switch_tetrahedron(*this)) tids.push_back(opp->tid(*this));
    centroid_split_before({f.begin(), f.end()}, tids);
    m_split_cache.local().on_region = face_is_region(t.fid(*this));
    return true;
}

bool GrowthMesh3d::split_face_after(const Tuple& t)
{
    centroid_split_after(t.switch_vertex(*this).vid(*this));
    return true;
}

bool GrowthMesh3d::split_tet_before(const Tuple& t)
{
    const std::array<size_t, 4> vs = oriented_tet_vids(t);
    centroid_split_before({vs.begin(), vs.end()}, {t.tid(*this)});
    return true;
}

bool GrowthMesh3d::split_tet_after(const Tuple& t)
{
    centroid_split_after(t.switch_vertex(*this).vid(*this));
    return true;
}

// ---- The collapse

bool GrowthMesh3d::collapse_edge_before(const Tuple& t)
{
    if (!TetOptimizerMesh::collapse_edge_before(t)) return false;
    if (!substructure_link_condition(t)) {
        return collapse_reject(CollapseReject::app_substructure_link);
    }
    const auto& cc = collapse_cache.local();
    if (!collapse_rules_and_state(cc.v1_id, cc.v2_id, cc.edge_length)) return false;
    m_collapse_region_pre.local() = std::max(
        region_excess(cc.v1_id, m_vertex_attribute[cc.v1_id].m_posf),
        region_excess(cc.v2_id, m_vertex_attribute[cc.v2_id].m_posf));
    return true;
}

bool GrowthMesh3d::collapse_rules_and_state(
    const size_t v1_id,
    const size_t v2_id,
    const double edge_length)
{
    const VertexExtra& v1 = m_vertex_extra[v1_id];
    const VertexExtra& v2 = m_vertex_extra[v2_id];

    // No vertex is both on I and on the front: at distance 0 and at the target distance.
    if ((v1.m_is_on_input || v2.m_is_on_input) && (v1.m_is_on_offset || v2.m_is_on_offset)) {
        return collapse_reject(CollapseReject::app_both_surfaces);
    }
    // The coarsening, with no limit on the length, removes no vertex of the front.
    if (!m_collapse_limit_length && v1.m_is_on_offset) {
        return collapse_reject(CollapseReject::app_front_unlimited);
    }
    // v1 merges into v2. The engine knows only that both are on some tracked surface; a vertex may
    // not leave the one it is on.
    if (v1.m_is_on_input && !v2.m_is_on_input) {
        return collapse_reject(CollapseReject::app_leaves_input);
    }
    if (v1.m_is_on_offset && !v2.m_is_on_offset) {
        return collapse_reject(CollapseReject::app_leaves_offset);
    }
    if (v1.m_is_on_region && !v2.m_is_on_region) {
        return collapse_reject(CollapseReject::app_leaves_region);
    }
    // Nor may the end of an open boundary, or a point of its edges, merge into the surface.
    if (edge_length > 0 && m_vertex_attribute[v1_id].m_order == 2 &&
        m_vertex_attribute[v2_id].m_order < 2) {
        return collapse_reject(CollapseReject::app_order2);
    }

    std::vector<size_t> tids = get_one_ring_tids_for_vertex(v1_id);
    const std::vector<size_t>& ring2 = get_one_ring_tids_for_vertex(v2_id);
    tids.insert(tids.end(), ring2.begin(), ring2.end());
    wmtk::vector_unique(tids);
    capture_labels(tids, m_labels_collapse.local(), v1_id, v2_id);

    std::vector<size_t>& link = m_collapse_edge_link.local();
    link.clear();
    for (const size_t tid : get_incident_tids_for_edge(v1_id, v2_id)) {
        for (const size_t w : oriented_tet_vids(tid)) {
            if (w != v1_id && w != v2_id) link.push_back(w);
        }
    }
    wmtk::vector_unique(link);
    return true;
}

void GrowthMesh3d::collapse_after_vertex(size_t, const size_t v2_id)
{
    const std::vector<size_t> ring = get_one_ring_tids_for_vertex(v2_id);
    assign_labels(ring, m_labels_collapse.local());
    close_labels(ring);
    // The flags are read from the faces, not combined from the two vertices': with the faces at
    // the collapsed edge a vertex can leave the front or a region's boundary.
    std::vector<size_t> changed = m_collapse_edge_link.local();
    changed.push_back(v2_id);
    for (const size_t w : changed) {
        refresh_offset_membership(w);
        m_vertex_extra[w].m_is_on_region = vertex_has_region_face(w);
    }
}

bool GrowthMesh3d::collapse_edge_after(const Tuple& t)
{
    if (!TetOptimizerMesh::collapse_edge_after(t)) return false;
    // v2 takes the tets of v1, and may not take them, or its own, further past their regions than
    // either vertex was.
    if (m_region_sides.empty()) return true;
    const size_t v2_id = collapse_cache.local().v2_id;
    return region_excess(v2_id, m_vertex_attribute[v2_id].m_posf) <=
           std::max(0., m_collapse_region_pre.local());
}

// ---- The swaps

bool GrowthMesh3d::swap_before_interior(const std::vector<size_t>& tids)
{
    const CellTag& tags = m_tet_attribute[tids[0]].tags;
    const int label = m_tet_extra[tids[0]].label;
    // Tets of two labels have the front between them, of two tag sets a region's boundary.
    for (const size_t t : tids) {
        if (m_tet_extra[t].label != label) return swap_reject(SwapReject::app_capture_label);
    }
    for (const size_t t : tids) {
        if (m_tet_attribute[t].tags != tags) return swap_reject(SwapReject::app_capture_tag);
    }
    m_swap_tag.local() = tags;
    m_swap_label.local() = label;
    capture_labels(tids, m_labels_swap.local());
    return true;
}

bool GrowthMesh3d::swap_before_surface(
    const std::vector<size_t>& tids,
    const size_t a,
    const size_t b,
    const size_t c,
    const size_t d)
{
    SwapSurfaceSides& sides = m_swap_sides.local();
    sides.by_vertex.clear();
    sides.abcd = {{a, b, c, d}};
    for (const size_t tid : tids) {
        const std::pair<CellTag, int> side{m_tet_attribute[tid].tags, m_tet_extra[tid].label};
        for (const size_t v : oriented_tet_vids(tid)) {
            if (v == a || v == b || v == c || v == d) continue;
            const auto [it, inserted] = sides.by_vertex.try_emplace(v, side);
            if (!inserted && it->second != side) return swap_reject(SwapReject::app_capture_label);
        }
    }

    const Tuple f_abc = std::get<0>(tuple_from_face({{a, b, c}}));
    const Tuple f_abd = std::get<0>(tuple_from_face({{a, b, d}}));
    const size_t fid_abc = f_abc.fid(*this), fid_abd = f_abd.fid(*this);
    const int label = m_face_extra[fid_abc].label;
    // A flip of the front, where faces of O (or of I alone) lie beside tets outside O, gives the
    // tet of its four vertices to O or takes it away. Only Growth claims and gives up.
    if (label != 0 && std::any_of(tids.begin(), tids.end(), [&](const size_t t) {
            return m_tet_extra[t].label == 0;
        })) {
        return swap_reject(SwapReject::surface_not_allowed);
    }
    // The two replaced faces are of one surface, and both or neither of I: a mixed flip would move
    // the line where two surfaces meet.
    if (m_face_attribute[fid_abc].m_surface_class != m_face_attribute[fid_abd].m_surface_class) {
        return swap_reject(SwapReject::app_class_mismatch);
    }
    if (tids.size() == 3) {
        // Nor a flip of faces of I onto an edge I already has, which would close a loop of I.
        if (label == 1 && m_edge_attribute[tuple_from_edge({{c, d}}).eid(*this)].label == 1) {
            return swap_reject(SwapReject::flip_cd_nonmanifold);
        }
        // (a, c, d) and (b, c, d) are faces of the tet that goes: one on the domain wall would
        // get the surface's tags over the wall's.
        for (const size_t x : {a, b}) {
            const size_t fid = std::get<1>(tuple_from_face({{x, c, d}}));
            if (m_face_attribute[fid].m_is_bbox_fs >= 0) {
                return swap_reject(SwapReject::app_mask_mismatch);
            }
        }
    }
    // Across a junction of regions the new diagonal would leave one of the boundaries.
    if (m_face_attribute[fid_abc].m_surface_class != OFFSET_SURFACE_CLASS) {
        const auto regions = [&](const Tuple& f) {
            const std::optional<Tuple> o = f.switch_tetrahedron(*this);
            std::pair<CellTag, CellTag> p{
                m_tet_attribute[f.tid(*this)].tags,
                o ? m_tet_attribute[o->tid(*this)].tags : CellTag{}};
            if (o && p.second < p.first) std::swap(p.first, p.second);
            return std::make_pair(bool(o), p);
        };
        if (regions(f_abc) != regions(f_abd)) {
            return swap_reject(SwapReject::app_mask_mismatch);
        }
    }
    if ((label == 1) != (m_face_extra[fid_abd].label == 1)) {
        return swap_reject(SwapReject::app_class_mismatch);
    }
    sides.on_complex = label == 1;
    capture_labels(tids, m_labels_swap.local());
    return true;
}

bool GrowthMesh3d::swap_after_cells(const std::vector<size_t>& tids, const bool is_surface_flip)
{
    assign_labels(tids, m_labels_swap.local());
    if (!is_surface_flip) {
        for (const size_t t : tids) {
            m_tet_attribute[t].tags = m_swap_tag.local();
            m_tet_extra[t].label = m_swap_label.local();
        }
        close_labels(tids);
        return true;
    }

    const SwapSurfaceSides& sides = m_swap_sides.local();
    for (const size_t t : tids) {
        const std::pair<CellTag, int>* side = nullptr;
        for (const size_t v : oriented_tet_vids(t)) {
            const auto it = sides.by_vertex.find(v);
            if (it == sides.by_vertex.end()) continue;
            if (side != nullptr && *side != it->second) {
                return swap_reject(SwapReject::app_after_side_conflict);
            }
            side = &it->second;
        }
        if (side == nullptr) return swap_reject(SwapReject::app_after_no_side);
        m_tet_attribute[t].tags = side->first;
        m_tet_extra[t].label = side->second;
    }
    const auto [a, b, c, d] = sides.abcd;
    if (sides.on_complex) {
        for (const size_t x : {a, b})
            m_face_extra[std::get<1>(tuple_from_face({{x, c, d}}))].label = 1;
    }
    close_labels(tids);
    for (const size_t v : sides.abcd) refresh_offset_membership(v);
    return true;
}

// ---- The other hooks

bool GrowthMesh3d::vertex_is_on_surface(const size_t vid) const
{
    // While simwild reads the mesh, before init_from_input() sets the flags, the engine's is exact.
    if (m_output_tags.empty()) return TetOptimizerMesh::vertex_is_on_surface(vid);
    return m_vertex_extra.at(vid).m_is_on_region || m_vertex_extra.at(vid).m_is_on_offset ||
           (m_growth_remeshes && vertex_is_on_domain_boundary(vid));
}

bool GrowthMesh3d::face_is_on_surface(const size_t fid) const
{
    // While Growth remeshes the domain wall counts, as in triwild: O may end on it, and no collapse
    // may close O or the rest of the domain up against it.
    return m_face_attribute.at(fid).m_is_surface_fs ||
           (m_growth_remeshes && m_face_attribute.at(fid).m_is_bbox_fs >= 0);
}

bool GrowthMesh3d::smooth_before(const Tuple& t)
{
    const size_t vid = t.vid(*this);
    m_smooth_from.local() = m_vertex_attribute[vid].m_posf;
    m_region_excess_pre.local() = region_excess(vid, m_vertex_attribute[vid].m_posf);
    return TetOptimizerMesh::smooth_before(t);
}

bool GrowthMesh3d::smoothing_position_is_allowed(const size_t vid, const Vector3d& p) const
{
    return TetOptimizerMesh::smoothing_position_is_allowed(vid, p) &&
           (!m_growth || m_growth->move_allowed(vid, m_smooth_from.local(), p)) &&
           (m_region_sides.empty() ||
            region_excess(vid, p) <= std::max(0., m_region_excess_pre.local()));
}

size_t GrowthMesh3d::refine_sizing_around_worst(const double max_metric)
{
    // As TetWildMesh::refine_sizing_around_worst().
    const int n_rings = std::max(0, m_params.stuck_refine_rings);
    const double filter_energy = std::min(std::max(max_metric / 100., m_params.stop_energy), 100.);

    // cell_quality is AMIPS^3, so the energy "max energy" refers to is its cube root.
    const auto worst = wmtk::utils::select_worst_cells(
        tet_capacity(),
        [this](size_t tid) { return tuple_from_tet(tid).is_valid(*this); },
        [this](size_t tid) { return std::cbrt(cell_quality(tid)); },
        filter_energy,
        m_params.stuck_refine_num_worst);
    if (worst.empty()) return 0;

    m_force_split_edges.clear();
    if (m_params.stuck_refine_force_split) {
        for (const auto& [unused_score, tid] : worst) {
            m_force_split_edges.insert(
                wmtk::utils::longest_edge(
                    oriented_tet_vids(tid),
                    [this](size_t vid) -> const Vector3d& {
                        return m_vertex_attribute[vid].m_posf;
                    }));
        }
    }

    std::vector<size_t> seeds;
    seeds.reserve(4 * worst.size());
    for (const auto& [unused_score, tid] : worst) {
        for (const size_t v : oriented_tet_vids(tid)) seeds.push_back(v);
    }
    const auto region = wmtk::utils::grow_vertex_region(seeds, n_rings, [this](size_t v) {
        return get_one_ring_vids_for_vertex_adj(v);
    });

    const auto refined = wmtk::utils::apply_sizing_refinement(
        region,
        m_params.stuck_refine_factor,
        m_params.stuck_refine_floor(),
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; });
    gradation_smooth_sizing(m_params.stuck_refine_gradation, refined);

    logger().info(
        "[stuck-refine A] worst {} tets (max energy {:.4}, filter {:.4}), refined {} of {} "
        "region vertices",
        worst.size(),
        max_metric,
        filter_energy,
        refined.size(),
        region.size());
    return refined.size();
}

bool GrowthMesh3d::invariants(const std::vector<Tuple>& tets)
{
    return std::none_of(tets.begin(), tets.end(), [&](const Tuple& t) {
        return is_inverted(oriented_tet_vids(t));
    });
}

} // namespace wmtk::components::topological_growth
