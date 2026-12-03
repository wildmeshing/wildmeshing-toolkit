#include <wmtk/io/ComponentIO.hpp>
#include <wmtk/io/DataWriter.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>

#include <wmtk/utils/FeatureInputs.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SimplicialEmbedding.hpp>
#include <wmtk/utils/WindingNumber.hpp>
#include "SimplicialComplexBVH.hpp"
#include "TopoOffsetTetMesh.h"

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <spdlog/fmt/bundled/format.h>
#include <wmtk/utils/predicates.hpp>
#include <wmtk/utils/EnableWarnings.hpp>
// clang-format on

#include <igl/boundary_facets.h>
#include <igl/is_edge_manifold.h>
#include <igl/is_vertex_manifold.h>
#include <igl/remove_unreferenced.h>
#include <paraviewo/VTUWriter.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <utility>


namespace wmtk::components::topological_offset {

/**
 * Construction and I/O -- the twin of TopoOffsetTriMesh.cpp. The optimization phase lives in
 * Optimize3d.cpp, FrontSmooth3d.cpp and EdgeSplittingTet.cpp.
 */

namespace {
/// The rows of E that are not an edge of any triangle of F. The extraction's E (m_phi_E) holds
/// every triangle edge as well as the isolated segments (init_input_complex_bvh()).
size_t segments_off_triangles(const MatrixXi& E, const MatrixXi& F)
{
    std::set<std::pair<int, int>> tri_edges;
    for (int f = 0; f < F.rows(); ++f) {
        for (int j = 0; j < 3; ++j) {
            const int a = F(f, j), b = F(f, (j + 1) % 3);
            tri_edges.insert({std::min(a, b), std::max(a, b)});
        }
    }
    size_t isolated = 0;
    for (int e = 0; e < E.rows(); ++e) {
        const int a = E(e, 0), b = E(e, 1);
        if (!tri_edges.count({std::min(a, b), std::max(a, b)})) ++isolated;
    }
    return isolated;
}

/// The envelope Phi's euclidean twin queries: triangles where there are any, segments (isolated
/// input points as the degenerate segment (i, i)) otherwise. Mixed construction uses its own
/// complete BVH; optimized fields refuse mixed primitives. Always exact:
/// with eps <= 0 either kind is the query engine alone (the BVH and the copies of the input), the
/// exact build skipped, and its containment queries throw (Envelope::init).
std::shared_ptr<Envelope> euclidean_query_envelope(
    const MatrixXd& V,
    const MatrixXi& E,
    const MatrixXi& F,
    const std::vector<int>& P,
    const double eps)
{
    std::vector<Eigen::Vector3d> verts(size_t(V.rows()));
    for (int i = 0; i < V.rows(); ++i) {
        verts[size_t(i)] = V.row(i).head<3>();
    }
    auto env = std::make_shared<Envelope>();
    env->use_exact = true;
    if (F.rows() > 0) {
        std::vector<Eigen::Vector3i> tris(size_t(F.rows()));
        for (int i = 0; i < F.rows(); ++i) {
            tris[size_t(i)] = Eigen::Vector3i(F(i, 0), F(i, 1), F(i, 2));
        }
        env->init(verts, tris, eps);
    } else {
        std::vector<Eigen::Vector2i> segs;
        segs.reserve(size_t(E.rows()) + P.size());
        for (int i = 0; i < E.rows(); ++i) {
            segs.emplace_back(E(i, 0), E(i, 1));
        }
        for (const int i : P) {
            segs.emplace_back(i, i);
        }
        env->init(verts, segs, eps);
    }
    return env;
}
} // namespace

// assumes tag has been found. won't be called otherwise
void TopoOffsetTetMesh::init_from_image(
    const MatrixXd& V,
    const MatrixXi& T,
    const MatrixSi& T_tags,
    const MatrixXd& V_env,
    const MatrixXi F_env,
    const std::vector<std::string>& tag_names,
    const std::string& sheet_name,
    const MatrixXi& F_tagged,
    const MatrixSi& F_tags,
    const std::vector<std::string>& face_tag_names,
    const MatrixSi& F_orientation,
    const std::vector<std::string>& edge_tag_names,
    const utils::FeatureInputs* features,
    const utils::EmbedFeaturesResult* features_placed,
    const MatrixXr& V_exact)
{
    // assert dimensions
    assert(V.cols() == 3);
    assert(V_exact.size() == 0 || (V_exact.rows() == V.rows() && V_exact.cols() == 3));
    assert(T.cols() == 4);
    assert(T.rows() == T_tags.rows());
    assert((V_env.rows() == 0) || (V_env.cols() == 3));
    assert((F_env.rows() == 0) || (F_env.cols() == 3));
    m_tags_count = T_tags.cols() + 1; // + 1 is for ambient

    // initialize connectivity
    init(T);
    assert(check_mesh_connectivity_validity());
    m_vertex_attribute.resize(V.rows());
    m_edge_attribute.resize(6 * T.rows());
    m_face_attribute.resize(4 * T.rows());
    m_tet_attribute.resize(T.rows());

    // set envelope data
    if (V_env.rows() > 0) {
        logger().info(
            "Envelope ({} vertices, {} faces) found. will be retained in output.",
            V_env.rows(),
            F_env.rows());
        m_has_envelope = true;
        m_V_envelope = V_env;
        m_F_envelope = F_env;
    }

    // set tag string/id maps
    m_tag_id_to_name[0] = "ambient";
    m_tag_name_to_id["ambient"] = 0;
    for (int64_t i = 0; i < tag_names.size(); i++) {
        m_tag_id_to_name[i + 1] = tag_names[i];
        m_tag_name_to_id[tag_names[i]] = i + 1;
    }

    // add potential new tags to maps
    for (const std::string& tag : m_offset_params.offset_output_tag) {
        if (std::find(tag_names.begin(), tag_names.end(), tag) == tag_names.end()) {
            // INFO: creating the requested output tag is the normal path, not a defect.
            logger().info("Tag '{}' does not exist. Adding to mesh.", tag);
            int64_t new_id = m_tag_id_to_name.size();
            m_tag_id_to_name[new_id] = tag;
            m_tag_name_to_id[tag] = new_id;
            m_tags_count++;
        }
    }
    init_overlays();

    // The envelope surface group is registered as a tag so an OPEN sheet can be selected as the
    // input complex; a selection (offsets) is otherwise an expression over tet tags. Membership is
    // decided geometrically below: the .msh carries the sheet with its own vertices, nothing
    // matches by index, so a face inside the sheet's envelope (the eps the tag envelopes use)
    // carries it. The 2D twin is the curve group.
    if (F_env.rows() > 0) {
        m_sheet_V = V_env;
        m_sheet_F = F_env;
        std::string name = sheet_name.empty() ? "surface" : sheet_name;
        while (m_tag_name_to_id.count(name)) name += "_";
        m_sheet_tag = int64_t(m_tag_id_to_name.size());
        m_tag_id_to_name[m_sheet_tag] = name;
        m_tag_name_to_id[name] = m_sheet_tag;
        m_tags_count++;
    }

    // Face tags: selectable by name, carried on the faces' input sets (which every operation
    // carries), and no tet tag, so their ids come after every tet tag and m_tags_count stays.
    m_face_tag_names = face_tag_names;
    for (size_t j = 0; j < face_tag_names.size(); ++j) {
        if (m_tag_name_to_id.count(face_tag_names[j]))
            log_and_throw_error("Face tag {} is also a tet tag", face_tag_names[j]);
        const int64_t id = int64_t(m_tag_id_to_name.size());
        m_tag_id_to_name[id] = face_tag_names[j];
        m_tag_name_to_id[face_tag_names[j]] = id;
        m_face_tag_bit[id] = int(j);
    }
    for (Eigen::Index r = 0; r < F_tagged.rows(); ++r) {
        const std::array<size_t, 3> vids = {
            {size_t(F_tagged(r, 0)), size_t(F_tagged(r, 1)), size_t(F_tagged(r, 2))}};
        const auto face = try_tuple_from_face(vids);
        if (!face) log_and_throw_error("Tagged face {} is not a face of the tet mesh", r);
        LabelIds set;
        for (Eigen::Index j = 0; j < F_tags.cols(); ++j)
            if (F_tags.coeff(r, j) != 0) set.insert(LabelId(j));
        auto& attr = m_face_attribute[std::get<1>(*face)];
        attr.labels_mut().merge(set);
        io::orient_tagged_row(attr, vids, set, F_orientation, r);
    }

    // Edge tags, the feature curves of a tet mesh's edge block, as the face tags: selectable by
    // name (alone, label_input_complex()), ids past every other tag, each edge tiling one
    // carrying its bit (EdgeAttributes::feature_inputs) until hold_curves_and_points() holds
    // them. Until 2026-11 an edge block was refused: the offset held no feature curve, and they
    // would have been dropped.
    m_feature_edge_names = edge_tag_names;
    for (size_t j = 0; j < edge_tag_names.size(); ++j) {
        if (m_tag_name_to_id.count(edge_tag_names[j]))
            log_and_throw_error("Edge tag {} is also a tet or face tag", edge_tag_names[j]);
        const int64_t id = int64_t(m_tag_id_to_name.size());
        m_tag_id_to_name[id] = edge_tag_names[j];
        m_tag_name_to_id[edge_tag_names[j]] = id;
        m_edge_tag_bit[id] = int(j);
    }
    // Point labels, the input points' (a tagged mesh's point block), as the edge tags: bit j is
    // the base's m_point_names[j], set by the caller before this, each name a tag id
    // a selection (offsets) can name (m_point_tag_bit). One name is one input: a curve
    // input's vertices on no segment are its points (utils::read_feature_inputs()), so a label an
    // edge tag also has shares its id, and selecting it selects both. Until 2026-11 a point block
    // was refused: the offset held no point, and they would have been dropped.
    for (size_t j = 0; j < m_point_names.size(); ++j) {
        const std::string& name = m_point_names[j];
        int64_t id;
        if (const auto it = m_tag_name_to_id.find(name); it != m_tag_name_to_id.end()) {
            if (!m_edge_tag_bit.count(it->second))
                log_and_throw_error("Point label {} is also a tet or face tag", name);
            id = it->second;
        } else {
            id = int64_t(m_tag_id_to_name.size());
            m_tag_id_to_name[id] = name;
            m_tag_name_to_id[name] = id;
        }
        m_point_tag_bit[id] = int(j);
    }
    if (features != nullptr && features_placed != nullptr) {
        // Each input point's vertex carries its label (VertexExtra::point_inputs) until
        // hold_curves_and_points() anchors it, as an edge carries its edge tags: the vertex ids
        // change before then (consolidate_mesh()).
        if (m_input_point_labels.size() != features->points.size() ||
            features_placed->point_vertex.size() != features->points.size()) {
            log_and_throw_error(
                "{} input points, {} placed, {} labels",
                features->points.size(),
                features_placed->point_vertex.size(),
                m_input_point_labels.size());
        }
        for (size_t k = 0; k < features->points.size(); ++k) {
            const int bit = m_input_point_labels[k];
            if (bit < 0 || bit >= int(max_labels) || size_t(bit) >= m_point_names.size()) {
                log_and_throw_error(
                    "Input point {}: label {} of {} names, in {} bits",
                    k,
                    bit,
                    m_point_names.size(),
                    max_labels);
            }
            m_vertex_extra[size_t(features_placed->point_vertex[k])].point_inputs.insert(
                LabelId(bit));
        }
        m_input_features = *features;
        for (size_t e = 0; e < features_placed->edge_tiling.size(); ++e) {
            const int bit = features->edge_input[e];
            if (bit < 0 || bit >= int(max_labels)) {
                log_and_throw_error(
                    "Edge tag {}: an edge records its tags in {} bits",
                    bit,
                    max_labels);
            }
            for (const auto& seg : features_placed->edge_tiling[e]) {
                const Tuple t = tuple_from_edge({{seg[0], seg[1]}});
                if (!t.is_valid(*this))
                    log_and_throw_error(
                        "Tagged edge ({}, {}) is not an edge of the tet mesh",
                        seg[0],
                        seg[1]);
                m_edge_attribute[t.eid(*this)].feature_inputs.insert(LabelId(bit));
            }
        }
    }

    // propagate labels to tets
    const auto& tets = get_tets();
    for (const Tuple& t : tets) {
        size_t t_id = t.tid(*this);
        for (int j = 0; j < T_tags.cols(); j++) {
            if (T_tags.coeff(t_id, j) == 1) {
                m_tet_attribute[t_id].tag.insert(j + 1);
            }
        }
        // The background: a tet with no tag but overlays (the input's own ambient column was
        // dropped by the reader, io::read_cell_tags()).
        if (!has_body(m_tet_attribute[t_id].tag)) m_tet_attribute[t_id].tag.insert(0);
    }

    assert(ambient_assert());

    // set vertex positions: the exact ones when an earlier run handed them on (V_exact), so the
    // vertices it could not round start where they are, not at a rounding that can invert tets
    const auto& verts = get_vertices();
    for (const Tuple& v : verts) {
        size_t v_id = v.vid(*this);
        if (V_exact.size() != 0) {
            set_exact_vertex_position(v_id, Vector3r(V_exact.row(v_id)));
        } else {
            set_vertex_position(v_id, V.row(v_id));
        }
    }

    // Once at load too: init_surfaces_and_boundaries() reads on_sheet to track the sheet group's
    // faces. label_input_complex() re-derives it afterwards.
    classify_sheet_faces();
    init_surfaces_and_boundaries();
}

void TopoOffsetTetMesh::init_surfaces_and_boundaries()
{
    const auto faces = get_faces();
    logger().info("F = {}", faces.size());

    // Which faces are tracked region boundaries (face_is_tag_boundary()): an interior face whose
    // two tets carry different tag sets, or a face on the sheet group or with a face tag. Not the
    // wall (no opposite tet): the box rule holds it, as in tetwild and simwild, and the driver
    // refuses a mesh whose boundary is not the box's (require_box_boundary()). These flags are
    // topology the operations maintain. Which of them an envelope holds is face_is_held()'s, and
    // the envelope is build_envelopes()'s.
    size_t n_faces_tracked = 0;
    for (const Tuple& f : faces) {
        if (!face_is_tag_boundary(f)) continue;
        SmartTuple ff(*this, f);
        const size_t fid = ff.fid();
        m_face_attribute[fid].m_is_surface_fs = true;
        ++n_faces_tracked;
        const size_t v1 = ff.vid();
        const size_t v2 = ff.switch_vertex().vid();
        const size_t v3 = ff.switch_edge().switch_vertex().vid();
        // Every tracked face is a region boundary now, the wall being none: until 2026-11-05 a
        // wall face was tracked too, and its vertices were kept off m_is_on_region here.
        for (const size_t v : {v1, v2, v3}) m_vertex_extra[v].m_is_on_region = true;
        m_vertex_attribute[v1].m_is_on_surface = true;
        m_vertex_attribute[v2].m_is_on_surface = true;
        m_vertex_attribute[v3].m_is_on_surface = true;
    }
    logger().info("\tTracked faces (region boundaries, sheet, face tags): {}", n_faces_tracked);

    // track bounding box. box_min/box_max are only set by Parameters::init(), which plenty of
    // unit tests never call -- skip rather than index out of bounds.
    if (m_offset_params.box_min.size() >= 3 && m_offset_params.box_max.size() >= 3) {
        for (size_t i = 0; i < faces.size(); i++) {
            const auto vs = get_face_vertices(faces[i]);
            std::array<size_t, 3> vids = {{vs[0].vid(*this), vs[1].vid(*this), vs[2].vid(*this)}};
            int on_bbox = -1;
            for (int k = 0; k < 3; k++) {
                if (m_vertex_attribute[vids[0]].m_posf[k] == m_offset_params.box_min[k] &&
                    m_vertex_attribute[vids[1]].m_posf[k] == m_offset_params.box_min[k] &&
                    m_vertex_attribute[vids[2]].m_posf[k] == m_offset_params.box_min[k]) {
                    on_bbox = k * 2;
                    break;
                }
                if (m_vertex_attribute[vids[0]].m_posf[k] == m_offset_params.box_max[k] &&
                    m_vertex_attribute[vids[1]].m_posf[k] == m_offset_params.box_max[k] &&
                    m_vertex_attribute[vids[2]].m_posf[k] == m_offset_params.box_max[k]) {
                    on_bbox = k * 2 + 1;
                    break;
                }
            }
            if (on_bbox < 0) {
                continue;
            }
            assert(!faces[i].switch_tetrahedron(*this)); // face must be on boundary

            const size_t fid = faces[i].fid(*this);
            m_face_attribute[fid].m_is_bbox_fs = on_bbox;

            for (const size_t vid : vids) {
                m_vertex_attribute[vid].on_bbox_faces.push_back(on_bbox);
            }
        }
    }

    for_each_vertex(
        [&](auto& v) { wmtk::vector_unique(m_vertex_attribute[v.vid(*this)].on_bbox_faces); });
}

bool TopoOffsetTetMesh::face_is_tag_boundary(const Tuple& f) const
{
    // See the declaration.
    const size_t fid = f.fid(*this);
    const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
    // The wall (no opposite tet) bounds no second region: the box rule holds it.
    if (opp && m_tet_attribute[f.tid(*this)].tag != m_tet_attribute[opp->tid(*this)].tag)
        return true;
    if (m_face_extra[fid].on_sheet) return true;
    // The face tags' bits only: from build_envelopes() on, the input set also carries the labels
    // assign_face_labels() gives every tracked face, which say it WAS tracked, not why.
    const size_t F = m_face_tag_names.size();
    const LabelIds& set = m_face_attribute[fid].labels();
    return !set.none() && size_t(set.lowest()) < F;
}

void TopoOffsetTetMesh::untrack_covered_boundaries()
{
    // See the declaration. m_is_on_region and the base's m_is_on_surface are recomputed for the
    // corners of the faces untracked: a vertex is on a region boundary iff a face of it is still
    // tracked, and the front is not tracked yet (label_offset_boundary() runs later), so the two
    // agree here. m_is_on_surface must be exact: the engine's collapse keeps a flagged vertex on
    // the surface. Until 2026-11-17 it was left a superset. Every corner of a band
    // cell is a complex vertex or a split point of the march; a split point on a face this
    // untracks also lies on the part of that surface the band did not cover (the piece through
    // the marched edge's outer half, whose cells are not band), and so does a vertex of a
    // complex with faces, on its own faces, which are never untracked. A vertex of a curve
    // complex has none: where the band covers every face around it, it is on no region boundary,
    // and TetMesh::compute_vertex_order() throws for a vertex vertex_is_on_surface() admits
    // without a tracked face. MEASURED (the rod where three blocks meet, curve-offset-rod-held,
    // on uday/offset-curves merged with this, 2026-11-05): it threw so before this. The vertex
    // orders come later, from the faces as they are then (init_vertex_order() in
    // optimize_offset()).
    std::vector<Tuple> all = get_faces();
    size_t n_off = 0, n_order2 = 0;
    const size_t n = untrack_unbounding(all, &n_off, &n_order2);
    logger().info(
        "\t[tracked faces] {} faces the band covered no longer bound regions (one tag set on both "
        "sides after its retagging): untracked; {} of their corners on no region boundary now; {} "
        "order-2 tags of their edges dropped",
        n,
        n_off,
        n_order2);
}

bool TopoOffsetTetMesh::face_bounds_regions(const Tuple& f) const
{
    // See the declaration. A cell's regions are its tags, a band cell's its protected tags alone:
    // the band's own tags replaced the rest (set_offset_tags(), joined_tag()), so a face between a
    // band cell and a cell of its old region's complement bounds nothing any more -- the front
    // runs there, and only there. Uday 2026-11-27: growth eats into an unprotected region, and
    // the faces it uncovers are front, not that region's surface, from the flip on.
    const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
    if (opp) {
        const auto regions = [&](const size_t t) {
            const CellTag& g = m_tet_attribute[t].tag;
            return cell_is_offset_band(t) ? m_offset_params.protected_kept(g) : g;
        };
        if (regions(f.tid(*this)) != regions(opp->tid(*this))) return true;
    }
    const size_t fid = f.fid(*this);
    if (m_face_extra[fid].on_sheet) return true;
    const size_t F = m_face_tag_names.size();
    const LabelIds& set = m_face_attribute[fid].labels();
    return !set.none() && size_t(set.lowest()) < F;
}

size_t TopoOffsetTetMesh::untrack_unbounding(
    const std::vector<Tuple>& faces,
    size_t* n_off,
    size_t* n_order2)
{
    // See the declaration.
    size_t n = 0;
    std::vector<size_t> corners;
    std::vector<std::array<size_t, 2>> edges;
    for (const Tuple& f : faces) {
        const size_t fid = f.fid(*this);
        FaceAttributes& attr = m_face_attribute[fid];
        // The front's faces are flip()'s (as 2D's edge_is_offset() here): only region faces, the
        // input complex's excepted, by the regions on their two sides.
        if (!face_is_region(fid) || m_face_extra[fid].label == 1 || face_bounds_regions(f)) {
            continue;
        }
        attr.reset();
        ++n;
        const auto fv = get_face_vids(f);
        for (const size_t v : fv) corners.push_back(v);
        for (int i = 0; i < 3; ++i) {
            std::array<size_t, 2> e{{fv[size_t(i)], fv[size_t((i + 1) % 3)]}};
            std::sort(e.begin(), e.end());
            edges.push_back(e);
        }
    }
    wmtk::vector_unique(corners);
    wmtk::vector_unique(edges);
    // An order-2 tag on an edge of a face untracked here is stale once the edge no longer has an
    // order-2 count of tracked faces: drop it now, as the construction's own change, rather than
    // at the first collapse next to it (drop_stale_order2_tags()), which made the held curves'
    // topology change in the loop. MEASURED (the rod where three blocks meet, DEBUG_held_topology,
    // 2026-11-10): 8 stale tags after the construction, dropped by the collapses of the
    // construction pass and of turn 1.
    size_t n_order2_local = 0;
    if (m_track_feature_edges) {
        for (const std::array<size_t, 2>& e : edges) {
            FeatureEdgeAttributes& tags = m_feature_edge_attribute[tuple_from_edge(e).eid(*this)];
            if (tags.has(FeatureEdgeAttributes::order2) &&
                !holds_order2_edge(get_num_surface_faces_for_edge(e))) {
                tags.remove(FeatureEdgeAttributes::order2);
                ++n_order2_local;
            }
        }
    }
    // A corner is on a region boundary iff a region face (a tracked face not of the offset
    // surface's class) holds it, and on the surface iff any tracked face does. At construction,
    // before label_offset_boundary() classifies the front, the two are the same; label growth
    // calls this after every flip pass, when the front's faces are tracked too, and a corner on
    // the front alone would otherwise take the region flag. MEASURED before (double_sphere,
    // tag_0 offset to 0.2 across the held tag_1, growth alone): a vertex the front then passed was
    // left flagged on a region with no tracked face, and compute_vertex_order() threw ("Vertex
    // must have incindent surface faces").
    size_t n_off_local = 0;
    for (const size_t v : corners) {
        bool on = false, on_region = false;
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            for (int j = 0; j < 4; ++j) {
                const Tuple g = tuple_from_face(tid, j);
                const size_t gid = g.fid(*this);
                if (!m_face_attribute[gid].m_is_surface_fs) continue;
                const auto vs = get_face_vids(g);
                if (vs[0] != v && vs[1] != v && vs[2] != v) continue;
                on = true;
                on_region = on_region || face_is_region(gid);
            }
            if (on_region) break;
        }
        if (!on_region && m_vertex_extra[v].m_is_on_region) ++n_off_local;
        m_vertex_extra[v].m_is_on_region = on_region;
        m_vertex_attribute[v].m_is_on_surface = on;
    }
    if (n_off) *n_off = n_off_local;
    if (n_order2) *n_order2 = n_order2_local;
    return n;
}

bool TopoOffsetTetMesh::face_is_held(const Tuple& f) const
{
    // See the declaration. The caller has a tracked face (m_is_surface_fs); the offset surface
    // is surface_envelope_for_face()'s to answer, and is excluded here for vertex_is_held().
    // Every region boundary, the input complex's included, in the loop as in a TetWild pass.
    return !face_is_offset_surface_live(f);
}

bool TopoOffsetTetMesh::vertex_is_held(const size_t vid) const
{
    // Most vertices are on no tracked face at all; the flag says whether one is (exactly:
    // vertex_has_tracked_face()), so it short-cuts the walk.
    if (!m_vertex_attribute[vid].m_is_on_surface) return false;
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            const size_t fid = f.fid(*this);
            if (!m_face_attribute[fid].m_is_surface_fs) continue;
            const auto vs = get_face_vids(f);
            if (vs[0] != vid && vs[1] != vid && vs[2] != vid) continue;
            if (face_is_held(f)) return true;
        }
    }
    return false;
}

void TopoOffsetTetMesh::build_envelopes()
{
    // See m_envelope's declaration: the envelopes around every held face, built once.
    m_envelope_eps = m_offset_params.envelope_size;
    // Always the exact envelope. An eps that is not a positive length has no exact envelope to
    // build, and is an error, where it used to switch to the sampled envelope.
    if (!(std::isfinite(m_envelope_eps) && m_envelope_eps > 0.)) {
        log_and_throw_error(
            "envelope_size {} is not a valid envelope half-width (finite and > 0); set "
            "envelope_size or envelope_size_rel to a positive length",
            m_envelope_eps);
    }
    // The envelope energy's weight (smoothing_mode "penalty"): 1/eps^2, so the distance enters
    // relative to the envelope, as tetwild and simwild set theirs. Until 2026-11 never set, -1,
    // which turned the penalty into a reward; "projected", the default, does not read it.
    m_s_envelope = 1. / (m_envelope_eps * m_envelope_eps);
    assign_face_labels();
    // No front yet (the march makes it), so this is every tracked face. A face held later is one
    // of these or one the operations made from them, carrying their labels: after this the
    // tracked flag is raised anew only on the front (label_offset_boundary(), the label flip).
    std::vector<Eigen::Vector3i> tris;
    std::vector<LabelIds> sets;
    size_t n_tracked = 0;
    for (const Tuple& f : get_faces()) {
        if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) continue;
        ++n_tracked;
        if (!face_is_held(f)) continue;
        const auto vs = get_face_vids(f);
        tris.emplace_back(int(vs[0]), int(vs[1]), int(vs[2]));
        sets.push_back(m_face_attribute[f.fid(*this)].labels());
    }
    if (m_has_reference) {
        // As simwild's reference route (SimWildMesh::init_surfaces_and_boundaries()): every label
        // the held faces carry in the reference, the envelopes around its rows of this mesh's
        // labels, and every held face received inside its labels' envelopes, exactly, before
        // anything moves. The labels are read here, so the checks are too.
        require_reference_face_labels(m_reference_labels);
        std::vector<Eigen::Vector3d> V(size_t(m_reference_V.rows()));
        for (size_t i = 0; i < V.size(); ++i) V[i] = m_reference_V.row(Eigen::Index(i)).transpose();
        std::vector<Eigen::Vector3i> F(size_t(m_reference_F.rows()));
        for (size_t i = 0; i < F.size(); ++i) F[i] = m_reference_F.row(Eigen::Index(i)).transpose();
        m_envelope = std::make_shared<Envelope>(/*exact=*/true);
        m_envelope->init(V, F, m_envelope_eps);
        init_input_envelopes(V, F, m_reference_labels, m_envelope_eps, /*exact=*/true);
        check_reference_containment(m_envelope_eps);
    } else if (tris.empty()) {
        m_envelope = nullptr;
        m_input_envelopes.set({});
    } else {
        std::vector<Eigen::Vector3d> verts(vert_capacity());
        for (size_t i = 0; i < vert_capacity(); ++i) verts[i] = m_vertex_attribute[i].m_posf;
        m_envelope = std::make_shared<Envelope>(/*exact=*/true);
        m_envelope->init(verts, tris, m_envelope_eps);
        init_input_envelopes(verts, tris, sets, m_envelope_eps, /*exact=*/true);
    }
    if (m_offset_params.star_retreat && !m_has_reference) build_region_sides();
    logger().info(
        "\t[envelope] {} of {} tracked faces held (every region boundary, the input complex's "
        "included), around {}, {} label envelopes, eps {:.6g}, EXACT",
        tris.size(),
        n_tracked,
        m_has_reference ? fmt::format("the reference's {} triangles", m_reference_F.rows())
                        : std::string("themselves"),
        m_input_envelopes.size(),
        m_envelope_eps);
}

void TopoOffsetTetMesh::build_region_sides()
{
    // See the declaration. Every tracked face with a cell on each side (no front yet: the march
    // comes later), once per tag one side carries and the other lacks, oriented out of that side.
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
            const CellTag& in = m_tet_attribute[cells[size_t(k)]].tag;
            const CellTag& out = m_tet_attribute[cells[size_t(1 - k)]].tag;
            // the inside cell's corner off the face: the normal points away from it
            Vector3d apex = Vector3d::Zero();
            for (const size_t x : oriented_tet_vids(cells[size_t(k)]))
                if (x != fv[0] && x != fv[1] && x != fv[2]) apex = m_vertex_attribute[x].m_posf;
            const Vector3d nk = (n.dot(apex - p0) > 0. ? -n : n).normalized();
            for (const int64_t t : in) {
                if (t <= 0 || out.count(t)) continue;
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
                auto [it, fresh] = local.emplace(fv[size_t(i)], int(V.size()));
                if (fresh) V.push_back(m_vertex_attribute[fv[size_t(i)]].m_posf);
                tri[i] = it->second;
            }
            F.push_back(tri);
        }
        R.n_vertices = V.size();
        R.face_n = fs.second;
        R.vert_n.assign(V.size(), Vector3d::Zero());
        for (size_t i = 0; i < F.size(); ++i) {
            for (int a = 0; a < 3; ++a) {
                R.vert_n[size_t(F[i][a])] += R.face_n[i];
                const size_t x = size_t(F[i][a]), y = size_t(F[i][(a + 1) % 3]);
                R.edge_n[{{std::min(x, y), std::max(x, y)}}] += R.face_n[i];
            }
        }
        R.env = std::make_shared<Envelope>(/*exact=*/true);
        R.env->init(V, F, m_envelope_eps);
        R.V = V;
        R.F = F;
        logger().info(
            "\t[region sides] tet tag {}: {} boundary faces, oriented out of the region",
            tag,
            F.size());
        m_region_sides.push_back(std::move(R));
    }
}

double TopoOffsetTetMesh::region_excess(const size_t vid, const Vector3d& p) const
{
    // See the declaration.
    if (m_region_sides.empty() || !m_vertex_extra[vid].m_is_on_offset) return 0.;
    std::vector<const CellTag*> sets;
    for (const size_t t : get_one_ring_tids_for_vertex(vid))
        if (m_tet_attribute[t].label != 2) sets.push_back(&m_tet_attribute[t].tag);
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

bool TopoOffsetTetMesh::smoothing_position_is_allowed(const size_t vid, const Vector3d& p) const
{
    // See the declaration. The excess where the move started, recorded by smooth_before().
    if (!TetOptimizerMesh::smoothing_position_is_allowed(vid, p)) return false;
    if (m_region_sides.empty()) return true;
    if (region_excess(vid, p) > std::max(0., m_region_excess_pre.local())) {
        ++m_region_side_refused;
        return false;
    }
    return true;
}

std::string TopoOffsetTetMesh::label_name(const size_t bit) const
{
    // See the declaration: assign_face_labels()'s bits, named as the output names them.
    const size_t F = m_face_tag_names.size();
    if (bit < F) return m_face_tag_names[bit];
    const std::vector<std::string> labels = io::tag_labels(m_tag_id_to_name, m_tags_count);
    const size_t t = bit - F + 1;
    return t < labels.size() ? labels[t] : fmt::format("label bit {}", bit);
}

void TopoOffsetTetMesh::hold_curves_and_points()
{
    // See the declaration. As simwild after its insertion: the base's rule for which edges are
    // order-2 (1 tracked face, or 3 and more), tagged here once and carried by the operations,
    // each held in a tube around itself, one tube per label; the anchors where they end.
    const double order2_eps = m_envelope_eps * m_offset_params.order2_envelope_ratio;
    const size_t n_order2 = tag_order2_edges(order2_eps, /*exact=*/true);

    // The feature curves, held as tetwild holds its curve inputs (the engine's
    // tag_feature_edges()): the edges tiling each input curve tagged with the feature kind, held
    // in the tube around the curve as read, one tube per input; their ends and junctions anchored
    // below. The inputs: every edge tag (bit j, m_feature_edge_names[j], around its curves as
    // read, m_input_features), selected or not; and a complex of segments a tag expression
    // selected (bit after them, around its segments as extracted, init_input_complex_bvh()),
    // which has no face to derive an order-2 edge from. Nothing else holds a curve: the band
    // integral does not change when a vertex inside the band moves. MEASURED (rod.msh, the rod
    // where three blocks meet, exact rule, 7 turns, before this): none of the rod's 6 to 9 edges
    // tagged at any turn, its vertices 0.43 target_distance off the input by the end, moved by
    // the smoothing passes.
    const double feature_eps = m_envelope_eps * m_offset_params.feature_envelope_ratio;
    size_t n_feature = 0;
    std::vector<size_t> point_vids;
    utils::FeatureInputs input = m_input_features;
    input.points.clear();
    const int n_tags = int(m_feature_edge_names.size());
    // Per entry of offsets: an entry that selects an edge tag is held by the edge tags already;
    // the segments of every other (a tag expression's) are held here, but for those that are
    // edges of an edge tag ("curve | other"), held as that tag's (m_phi_seg_held).
    const auto expression_entry = [&](const size_t k) {
        return k >= m_offset_edge_tag.size() || !m_offset_edge_tag[k];
    };
    const auto row_entry = [&](const int row) {
        const int64_t r = m_phi_seg_region[size_t(row)];
        return r >= 0 && size_t(r) < m_region_offset.size() ? size_t(m_region_offset[size_t(r)])
                                                            : size_t(0);
    };
    bool expression_curve = false;
    const auto own_segment = [&](const int k) {
        return expression_entry(row_entry(k)) &&
               !(size_t(k) < m_phi_seg_held.size() && m_phi_seg_held[size_t(k)]);
    };
    for (int k = 0; k < m_phi_E.rows(); ++k)
        expression_curve = expression_curve || (offset_curves(row_entry(k)) && own_segment(k));
    if (expression_curve) {
        std::map<int, size_t> vertex_of; // m_phi_V row -> input.edge_vertices
        const auto vertex = [&](const int v) {
            const auto [it, added] = vertex_of.emplace(v, input.edge_vertices.size());
            if (added) input.edge_vertices.push_back(m_phi_V.row(v).head<3>().transpose());
            return it->second;
        };
        for (int k = 0; k < m_phi_E.rows(); ++k) {
            if (!offset_curves(row_entry(k)) || !own_segment(k)) continue;
            input.edges.push_back({{vertex(m_phi_E(k, 0)), vertex(m_phi_E(k, 1))}});
            input.edge_input.push_back(n_tags);
        }
    }
    if (!input.edges.empty()) {
        // Each edge on the input segment it lies on, of each input it tiles: the construction
        // keeps the curves where the input put them (its splits are midpoints of their edges),
        // so the nearest segment's distance is a rounding one; beyond the tube is a broken
        // assumption, not a property of the input. The candidates by a box query on the
        // segments.
        std::vector<Eigen::Vector2i> segs;
        for (const auto& e : input.edges) segs.emplace_back(int(e[0]), int(e[1]));
        Envelope boxes(/*exact=*/true);
        boxes.init(input.edge_vertices, segs, 0.);
        const auto seg_dist = [&](const Vector3d& x, const size_t k) {
            const Vector3d& a = input.edge_vertices[input.edges[k][0]];
            const Vector3d& b = input.edge_vertices[input.edges[k][1]];
            const double t = std::clamp((x - a).dot(b - a) / (b - a).squaredNorm(), 0., 1.);
            return (x - a - t * (b - a)).norm();
        };
        utils::EmbedFeaturesResult placed;
        placed.edge_tiling.resize(input.edges.size());
        std::vector<int64_t> ids;
        for (const Tuple& e : get_edges()) {
            const size_t eid = e.eid(*this);
            LabelIds bits = m_edge_attribute[eid].feature_inputs;
            const size_t u = e.vid(*this), v = e.switch_vertex(*this).vid(*this);
            if (expression_curve && bits.none() && m_edge_attribute[eid].label == 1 &&
                offset_curves(complex_edge_entry(u, v)) &&
                expression_entry(complex_edge_entry(u, v)))
                bits.insert(LabelId(n_tags));
            if (bits.none()) continue;
            const Vector3d& pu = m_vertex_attribute[u].m_posf;
            const Vector3d& pv = m_vertex_attribute[v].m_posf;
            boxes.primitives_in_box(
                Vector3d(pu.cwiseMin(pv).array() - feature_eps),
                Vector3d(pu.cwiseMax(pv).array() + feature_eps),
                ids);
            for (int bit = 0; bit <= n_tags; ++bit) {
                if (!bits.contains(LabelId(bit))) continue;
                int64_t best = -1;
                double bd = std::numeric_limits<double>::infinity();
                for (const int64_t k : ids) {
                    if (input.edge_input[size_t(k)] != bit) continue;
                    const double d = std::max(seg_dist(pu, size_t(k)), seg_dist(pv, size_t(k)));
                    if (d < bd) bd = d, best = k;
                }
                if (!(bd <= feature_eps)) {
                    log_and_throw_error(
                        "hold_curves_and_points: the edge ({}, {}) of feature input {} is {} from "
                        "its every segment, beyond the tube's half-width {}",
                        u,
                        v,
                        bit,
                        bd,
                        feature_eps);
                }
                placed.edge_tiling[size_t(best)].push_back({{u, v}});
            }
            m_edge_attribute[eid].feature_inputs.clear(); // the engine's tags from here on
        }
        n_feature = tag_feature_edges(placed, &input, feature_eps, /*exact=*/true);
    }
    if (m_has_reference) {
        // As simwild and tetwild hold a reference's curves: the tubes rebuilt around the
        // reference's feature curves, and every feature edge received inside them, exactly,
        // before anything moves (build_envelopes() checked the faces before the edges were
        // tagged). The curve a tag expression selects is this mesh's, extracted here, with no
        // curve in the reference: its tube stays around it as extracted.
        if (expression_curve) {
            utils::FeatureInputs& c = m_reference_curves;
            const size_t base = c.edge_vertices.size();
            c.edge_vertices.insert(
                c.edge_vertices.end(),
                input.edge_vertices.begin() + m_input_features.edge_vertices.size(),
                input.edge_vertices.end());
            for (size_t k = m_input_features.edges.size(); k < input.edges.size(); ++k) {
                c.edges.push_back(
                    {{input.edges[k][0] - m_input_features.edge_vertices.size() + base,
                      input.edges[k][1] - m_input_features.edge_vertices.size() + base}});
                c.edge_input.push_back(n_tags);
            }
        }
        init_reference_feature_tubes(feature_eps, /*exact=*/true);
        check_reference_containment(m_envelope_eps);
    }
    m_edge_tags_held = true;

    // After both kinds are tagged: every vertex where a tagged curve ends or three or more meet,
    // and the input points, each at the smaller radius of its kinds. The input points: one per
    // vertex and label of VertexExtra::point_inputs, selected or not, with their labels
    // (m_input_point_labels), which their anchors keep and the output's point block writes; with
    // a reference, each centred on the nearest of its points of its label
    // (set_reference_points()). From here on their anchors carry them (vertex_has_point()).
    std::vector<int> point_labels;
    std::vector<char> is_input_point(vert_capacity(), 0);
    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        LabelIds& bits = m_vertex_extra[vid].point_inputs;
        for (int j = 0; j < int(max_labels); ++j) {
            if (!bits.contains(LabelId(j))) continue;
            point_vids.push_back(vid);
            point_labels.push_back(j);
            is_input_point[vid] = 1;
        }
        bits.clear();
    }
    m_input_point_labels = point_labels;
    size_t n_anchors = anchor_feature_points(point_vids, order2_eps, feature_eps);
    if (m_phi_F.rows() == 0 || m_offset_params.offsets.size() > 1) {
        // A complex's isolated points, its vertices on none of its edges, that are no input
        // point: a tag expression's, this mesh's as an expression curve is, which a reference has
        // no point for. Anchored where they are, at an input point's radius.
        std::vector<char> on_edge(vert_capacity(), 0);
        for (const Tuple& e : get_edges()) {
            if (m_edge_attribute[e.eid(*this)].label != 1) continue;
            on_edge[e.vid(*this)] = on_edge[e.switch_vertex(*this).vid(*this)] = 1;
        }
        for (const Tuple& t : get_vertices()) {
            const size_t vid = t.vid(*this);
            if (m_vertex_extra[vid].label != 1 || on_edge[vid] || is_input_point[vid]) continue;
            if (!offset_curves(offset_of(vid))) continue;
            enable_feature_point_tracking();
            double r = feature_eps;
            if (vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::order2)) {
                r = std::min(r, order2_eps);
            }
            n_anchors += anchor_feature_point(vid, r);
        }
    }
    logger().info(
        "\t[curves] {} order-2 edges tagged (eps {:.6g}), {} feature-curve edges tagged (eps "
        "{:.6g}), {} curve ends, junctions and points anchored",
        n_order2,
        order2_eps,
        n_feature,
        feature_eps,
        n_anchors);
}

TopoOffsetTetMesh::InputCurveCounts TopoOffsetTetMesh::input_curve_counts() const
{
    // See the declaration.
    InputCurveCounts c;
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        const bool feature = m_track_feature_edges &&
                             m_feature_edge_attribute[eid].has(FeatureEdgeAttributes::feature);
        if (m_edge_attribute[eid].label == 1 &&
            offset_curves(complex_edge_entry(e.vid(*this), e.switch_vertex(*this).vid(*this)))) {
            ++c.complex;
            c.complex_untagged += !feature;
        }
        if (!feature) continue;
        ++c.tagged;
        FeatureEdgeAttributes only; // the feature kind alone, in its own tubes
        only.add(FeatureEdgeAttributes::feature);
        only.labels(FeatureEdgeAttributes::feature) =
            m_feature_edge_attribute[eid].labels(FeatureEdgeAttributes::feature);
        c.outside += tagged_edge_leaves_tube(
                         only,
                         m_vertex_attribute[e.vid(*this)].m_posf,
                         m_vertex_attribute[e.switch_vertex(*this).vid(*this)].m_posf) != 0;
    }
    return c;
}

void TopoOffsetTetMesh::audit_input_curves() const
{
    // See the declaration.
    if (!m_track_feature_edges) return;
    const InputCurveCounts c = input_curve_counts();
    double worst = 0.;
    const auto [kept, total] = feature_retention(&worst);
    const bool defect = c.outside > 0 || c.complex_untagged > 0 || kept < total;
    logger().log(
        defect ? spdlog::level::warn : spdlog::level::info,
        "\t[curves] after the loop: {} feature-tagged edges, {} outside their tube; {} of the "
        "input complex's {} edges untagged; {} of {} anchors with a vertex in their ball (worst "
        "{:.3g} radii)",
        c.tagged,
        c.outside,
        c.complex_untagged,
        c.complex,
        kept,
        total,
        worst);
}

LabelIds TopoOffsetTetMesh::tag_boundary_labels(const CellTag& a, const CellTag& b) const
{
    // See the declaration. Label ids past the face tags, one per tet tag; refused past LabelId's
    // width rather than wrapped onto another label.
    const size_t F = m_face_tag_names.size();
    LabelIds bits;
    const auto add = [&](const CellTag& x, const CellTag& y) {
        for (const int64_t t : x) {
            if (t <= 0 || y.count(t)) continue; // ambient carries no label
            const size_t bit = F + size_t(t) - 1;
            if (bit >= max_labels) {
                log_and_throw_error(
                    "{} face tags and tet tag {} need more than the {} labels an input set "
                    "holds",
                    F,
                    t,
                    max_labels);
            }
            bits.insert(LabelId(bit));
        }
    };
    add(a, b);
    add(b, a);
    return bits;
}

void TopoOffsetTetMesh::assign_face_labels()
{
    // See the declaration.
    size_t n_labelled = 0;
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (!m_face_attribute[fid].m_is_surface_fs) continue;
        const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
        if (!opp) continue; // a face-tagged boundary face, which the driver refuses
        LabelIds bits = tag_boundary_labels(
            m_tet_attribute[f.tid(*this)].tag,
            m_tet_attribute[opp->tid(*this)].tag);
        // The envelope surface group, when the .msh has one (m_sheet_tag): its faces lie on it,
        // matched geometrically, with the same tags on both sides, so it is a label of its own.
        if (m_sheet_tag > 0 && m_face_extra[fid].on_sheet)
            bits.merge(tag_boundary_labels(CellTag{m_sheet_tag}, CellTag{}));
        if (bits.none()) continue;
        m_face_attribute[fid].labels_mut().merge(bits);
        ++n_labelled;
    }
    logger().info("\t[labels] {} faces carry the tet tags of the regions they bound", n_labelled);
}

void TopoOffsetTetMesh::build_final_envelopes()
{
    // See the declaration: the front's envelope is all a TetWild pass adds.
    build_offset_envelope();
}

void TopoOffsetTetMesh::mark_input_complex_vertices()
{
    // The earliest point at which the input complex is known: label_input_complex() has just
    // evaluated the selection expression. Keys on the vertex label, so a solid complex, a sheet,
    // a wire and an isolated point are all covered. From here the operations maintain it.
    size_t n = 0;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        const bool on_input = m_vertex_extra[vid].label == 1;
        m_vertex_extra[vid].m_is_on_input = on_input;
        n += on_input ? 1 : 0;
    }
    logger().info("\tInput-complex vertices: {}", n);
}

bool TopoOffsetTetMesh::ambient_assert()
{
    // A tet carries ambient (tag 0) iff it carries no body tag: no tag but overlays.
    for (const Tuple& t : get_tets()) {
        const CellTag& tag = m_tet_attribute[t.tid(*this)].tag;
        if ((tag.count(0) != 0) == has_body(tag)) {
            std::string err_str = "";
            for (int64_t id : tag) err_str = err_str + " " + std::to_string(id);
            logger().info(err_str);
            return false;
        }
    }
    return true;
}

bool TopoOffsetTetMesh::has_body(const CellTag& tag) const
{
    for (const int64_t id : tag)
        if (id != 0 && !m_overlay_tag_ids.count(id)) return true;
    return false;
}

void TopoOffsetTetMesh::init_overlays()
{
    m_overlay_tag_ids.clear();
    for (const std::string& name : m_overlay_tag_names) {
        const auto it = m_tag_name_to_id.find(name);
        if (it == m_tag_name_to_id.end() || name == "ambient")
            log_and_throw_error("overlay tag {} is no tag of the mesh's cells", name);
        m_overlay_tag_ids.insert(it->second);
    }
    // Read by protected_kept(): an overlay is a protected tag wherever the offset reads those.
    m_offset_params.overlay_tag_ids = m_overlay_tag_ids;
    // Each entry's output tags name the background (ambient) or bodies, never both, and no
    // overlay: a band keeps the overlays of the cells it covers (set_offset_tet_tags()), so that
    // it keeps the rule. None: a Parameters built by hand: ambient.
    for (size_t k = 0; k < m_offset_params.offsets.size(); ++k) {
        const std::set<std::string>& names = m_offset_params.offsets[k].output_tags;
        if (names.empty()) continue;
        for (const std::string& name : names)
            if (name != "ambient" && m_overlay_tag_ids.count(m_tag_name_to_id.at(name)))
                log_and_throw_error(
                    "offsets[{}]: output_tags {} name the overlay {}; a band keeps the overlays "
                    "of the cells it covers, so name the background (ambient) or bodies",
                    k,
                    names,
                    name);
        if (names.count("ambient") != 0 && names.size() > 1)
            log_and_throw_error(
                "offsets[{}]: output_tags {} name ambient beside a body tag; the background "
                "carries no tag but overlays",
                k,
                names);
    }
}

void TopoOffsetTetMesh::classify_sheet_faces()
{
    // See the declaration. Idempotent: every face is answered, so a stale true is cleared.
    if (m_sheet_tag < 0 || m_sheet_F.rows() == 0) return;
    const double eps = m_offset_params.envelope_size;
    if (!(std::isfinite(eps) && eps > 0.)) {
        logger().warn(
            "\tSurface group '{}': no valid envelope_size to classify faces by; no face carries it",
            m_tag_id_to_name[m_sheet_tag]);
        return;
    }
    std::vector<Eigen::Vector3d> sv(m_sheet_V.rows());
    for (int i = 0; i < m_sheet_V.rows(); ++i) sv[i] = m_sheet_V.row(i).head<3>();
    std::vector<Eigen::Vector3i> sf(m_sheet_F.rows());
    for (int i = 0; i < m_sheet_F.rows(); ++i)
        sf[i] = Eigen::Vector3i(m_sheet_F(i, 0), m_sheet_F(i, 1), m_sheet_F(i, 2));
    Envelope sheet(/*exact=*/true);
    sheet.init(sv, sf, eps);
    size_t n_on = 0;
    for (const Tuple& f : get_faces()) {
        const auto vs = get_face_vids(f);
        const std::array<Vector3d, 3> tri = {
            {m_vertex_attribute[vs[0]].m_posf,
             m_vertex_attribute[vs[1]].m_posf,
             m_vertex_attribute[vs[2]].m_posf}};
        const bool on = !sheet.is_outside(tri);
        m_face_extra[f.fid(*this)].on_sheet = on;
        n_on += on ? 1 : 0;
    }
    logger().info(
        "\tSurface group '{}' (tag {}): {} triangles; {} of the mesh's faces lie inside its "
        "envelope "
        "(eps {:.6g}) and carry the tag",
        m_tag_id_to_name[m_sheet_tag],
        m_sheet_tag,
        m_sheet_F.rows(),
        n_on,
        eps);
}

bool TopoOffsetTetMesh::edge_has_tag(const size_t eid, const int bit) const
{
    // See the declaration.
    if (!m_edge_tags_held) return m_edge_attribute[eid].feature_inputs.contains(LabelId(bit));
    const FeatureEdgeAttributes& tags = m_feature_edge_attribute[eid];
    return m_track_feature_edges && tags.has(FeatureEdgeAttributes::feature) &&
           tags.labels(FeatureEdgeAttributes::feature).contains(LabelId(bit));
}

bool TopoOffsetTetMesh::vertex_has_point(const size_t vid, const int bit) const
{
    // See the declaration.
    if (!m_edge_tags_held) return m_vertex_extra[vid].point_inputs.contains(LabelId(bit));
    if (!m_track_feature_points) return false;
    const size_t f = m_feature_point_attribute[vid].m_feature_point_id;
    return f < m_feature_point_inputs.size() && m_feature_point_inputs[f].contains(LabelId(bit));
}

void TopoOffsetTetMesh::label_input_complex()
{
    classify_sheet_faces(); // the mesh may have been refined since the last call
    const std::vector<Parameters::Offset>& offsets = m_offset_params.offsets;
    if (offsets.empty()) log_and_throw_error("offsets: no offset to make");

    // Each entry is labelled alone, on cleared labels, and the input complex is the union of the
    // entries'. An entry's selection S is what label_offset() labels; its complex is S for Out
    // and S's boundary for In and Both (boundary_of_labels()), so an In entry's complex is the
    // boundary it grows from, not every cell outside it. The entries are independent offsets:
    // two whose selections share a cell are refused; two that share a vertex touch, and each
    // place where their bands meet says which entry it is in (edge_entry(), band_cell_entry(),
    // cell_piece()). A vertex two selections share must be on both complexes: one entry may not
    // reach inside an In or Both entry's selection. Every entry sees on_sheet as
    // classify_sheet_faces() left it, the surface group; a face-tag entry replaces it by its
    // tag's faces (label_offset()), and so does the union, below.
    using Direction = Parameters::Offset::Direction;
    const std::vector<Tuple> tets = get_tets(), faces = get_faces(), edges = get_edges(),
                             verts = get_vertices();
    std::vector<std::pair<size_t, bool>> classified; // (fid, on_sheet) of the surface group
    for (const Tuple& f : faces) {
        classified.emplace_back(f.fid(*this), m_face_extra[f.fid(*this)].on_sheet);
    }
    std::vector<size_t> union_t, union_f, union_e, tag_sheet;
    std::vector<int> owner(vert_capacity(), -1);
    // Per cell and per vertex: the first entry whose whole selection holds it, for the check.
    std::vector<int> cell_sel(tet_capacity(), -1), vertex_sel(vert_capacity(), -1);
    std::map<std::pair<size_t, size_t>, std::array<size_t, 2>> shared; // (j, k) -> cells, verts
    std::map<size_t, std::vector<size_t>> sel_entries; // a vertex several selections hold: those
    bool face_tag_entry = false, group_entry = false;
    m_offset_edge_tag.assign(offsets.size(), false);
    m_offset_has_cells.assign(offsets.size(), false);
    m_offset_dropped.assign(offsets.size(), false);
    m_shared_vertex_entries.clear();
    m_entry_complex.assign(offsets.size(), EntryComplex());
    for (size_t k = 0; k < offsets.size(); ++k) {
        for (const auto& [fid, on] : classified) m_face_extra[fid].on_sheet = on;
        for (const Tuple& t : tets) m_tet_attribute[t.tid(*this)].label = 0;
        for (const Tuple& f : faces) m_face_extra[f.fid(*this)].label = 0;
        for (const Tuple& e : edges) m_edge_attribute[e.eid(*this)].label = 0;
        for (const Tuple& v : verts) m_vertex_extra[v.vid(*this)].label = 0;
        label_offset(k);
        for (const Tuple& t : tets) {
            if (m_tet_attribute[t.tid(*this)].label != 0) m_offset_has_cells[k] = true;
        }
        const Direction direction = m_offset_params.direction(k);
        if (direction == Direction::In && !m_offset_has_cells[k]) {
            // Nothing to grow into. Dropped before the check below, so it touches nothing.
            logger().warn(
                "offsets[{}] ('{}'): direction 'in', but the selection has no cells (a sheet, a "
                "curve or points); the offset is dropped",
                k,
                offsets[k].selection);
            m_offset_dropped[k] = true;
            continue;
        }
        // The whole selection, for the check below.
        for (const Tuple& t : tets) {
            const size_t tid = t.tid(*this);
            if (m_tet_attribute[tid].label == 0) continue;
            if (cell_sel[tid] >= 0) {
                ++shared[{size_t(cell_sel[tid]), k}][0];
            } else {
                cell_sel[tid] = int(k);
            }
        }
        for (const Tuple& v : verts) {
            const size_t vid = v.vid(*this);
            if (m_vertex_extra[vid].label == 0) continue;
            if (vertex_sel[vid] >= 0) {
                ++shared[{size_t(vertex_sel[vid]), k}][1];
                std::vector<size_t>& es = sel_entries[vid];
                if (es.empty()) es.push_back(size_t(vertex_sel[vid]));
                es.push_back(k);
            } else {
                vertex_sel[vid] = int(k);
            }
        }
        // In and Both grow from S's boundary; S itself is read off the cells' tags from here on
        // (cell_in_selection()). A selection without cells is all boundary.
        if (direction != Direction::Out && m_offset_has_cells[k]) {
            const BoundaryFlags b = boundary_of_labels();
            for (const Tuple& t : tets) m_tet_attribute[t.tid(*this)].label = 0;
            for (const Tuple& f : faces) m_face_extra[f.fid(*this)].label = b.face[f.fid(*this)];
            for (const Tuple& e : edges) {
                m_edge_attribute[e.eid(*this)].label = b.edge[e.eid(*this)];
            }
            for (const Tuple& v : verts) {
                m_vertex_extra[v.vid(*this)].label = b.vertex[v.vid(*this)];
            }
        }
        m_offset_edge_tag[k] = m_singlebody && m_edge_tag_bit.count(m_single_tag) > 0;
        if (m_singlebody && m_face_tag_bit.count(m_single_tag)) {
            face_tag_entry = true;
            for (const Tuple& f : faces) {
                if (m_face_extra[f.fid(*this)].on_sheet) tag_sheet.push_back(f.fid(*this));
            }
        }
        group_entry = group_entry || (m_singlebody && m_single_tag == m_sheet_tag);
        for (const Tuple& t : tets) {
            if (m_tet_attribute[t.tid(*this)].label == 1) union_t.push_back(t.tid(*this));
        }
        for (const Tuple& f : faces) {
            if (m_face_extra[f.fid(*this)].label == 1) union_f.push_back(f.fid(*this));
        }
        for (const Tuple& e : edges) {
            if (m_edge_attribute[e.eid(*this)].label == 1) union_e.push_back(e.eid(*this));
        }
        size_t n = 0;
        for (const Tuple& v : verts) {
            const size_t vid = v.vid(*this);
            if (m_vertex_extra[vid].label != 1) continue;
            ++n;
            if (owner[vid] < 0) {
                owner[vid] = int(k);
            } else {
                // two entries that touch (the check below refuses a vertex inside a selection)
                std::vector<size_t>& es = m_shared_vertex_entries[vid];
                if (es.empty()) es.push_back(size_t(owner[vid]));
                es.push_back(k);
            }
        }
        // The entry's own complex, which init_input_complex_bvh() extracts for it alone where
        // entries touch: its label-1 faces, edges and vertices off the closure of its own label-1
        // cells (an In or Both entry has none here, so all its boundary), as that extraction takes
        // the complex's isolated simplices; an Out entry's cells are its own (no two entries share
        // a cell).
        {
            size_t n_faces = 0, n_edges = 0;
            for (const Tuple& f : faces) n_faces = std::max(n_faces, f.fid(*this) + 1);
            for (const Tuple& e : edges) n_edges = std::max(n_edges, e.eid(*this) + 1);
            std::vector<char> in_cell_face(n_faces, 0), in_cell_edge(n_edges, 0),
                in_cell_vert(vert_capacity(), 0);
            for (const Tuple& t : tets) {
                const size_t tid = t.tid(*this);
                if (m_tet_attribute[tid].label != 1) continue;
                for (int j = 0; j < 4; ++j) in_cell_face[tuple_from_face(tid, j).fid(*this)] = 1;
                for (int j = 0; j < 6; ++j) in_cell_edge[tuple_from_edge(tid, j).eid(*this)] = 1;
                for (const size_t v : oriented_tet_vids(tid)) in_cell_vert[v] = 1;
            }
            EntryComplex& c = m_entry_complex[k];
            for (const Tuple& f : faces) {
                const size_t fid = f.fid(*this);
                if (m_face_extra[fid].label != 1 || in_cell_face[fid]) continue;
                std::array<size_t, 3> key = get_face_vids(f);
                std::sort(key.begin(), key.end());
                c.faces.insert(key);
            }
            for (const Tuple& e : edges) {
                const size_t eid = e.eid(*this);
                if (m_edge_attribute[eid].label != 1 || in_cell_edge[eid]) continue;
                std::array<size_t, 2> key{{e.vid(*this), e.switch_vertex(*this).vid(*this)}};
                std::sort(key.begin(), key.end());
                c.edges.insert(key);
            }
            for (const Tuple& v : verts) {
                const size_t vid = v.vid(*this);
                if (m_vertex_extra[vid].label == 1 && !in_cell_vert[vid]) c.vertices.insert(vid);
            }
        }
        if (offsets.size() > 1) {
            if (n == 0) {
                logger().warn("offsets[{}] ('{}') selects nothing", k, offsets[k].selection);
            } else {
                logger().info(
                    "offsets[{}] ('{}'): {} input-complex vertices",
                    k,
                    offsets[k].selection,
                    n);
            }
        }
    }
    // Two selections are permissible together if they share no cell (the spec); the pair checked
    // first is the first that fails. Two that share a vertex touch, there on both complexes.
    for (const auto& [jk, counts] : shared) {
        const auto [j, k] = jk;
        if (counts[0] > 0) {
            log_and_throw_error(
                "offsets[{}] ('{}') and offsets[{}] ('{}') share {} cells: two selections may "
                "share no cell",
                j,
                offsets[j].selection,
                k,
                offsets[k].selection,
                counts[0]);
        }
    }
    // A vertex two selections share is on both complexes: on the boundary of an In or Both
    // selection, not inside it, where the other entry's band would have to grow into its cells.
    // (An Out entry's complex is its whole selection.)
    m_open_touch = false;
    for (const auto& [vid, es] : sel_entries) {
        const auto it = m_shared_vertex_entries.find(vid);
        for (const size_t j : es) {
            const bool on =
                it != m_shared_vertex_entries.end()
                    ? std::find(it->second.begin(), it->second.end(), j) != it->second.end()
                    : owner[vid] == int(j);
            if (on) continue;
            const size_t k = es[0] != j ? es[0] : es[1];
            log_and_throw_error(
                "offsets[{}] ('{}') reaches inside the selection of offsets[{}] ('{}'), which "
                "grows from its boundary ('{}'): two selections may touch only on their "
                "boundaries",
                k,
                offsets[k].selection,
                j,
                offsets[j].selection,
                m_offset_params.direction(j) == Direction::In ? "in" : "both");
        }
        for (const size_t j : es)
            m_open_touch = m_open_touch || m_offset_params.direction(j) != Direction::In;
    }
    // Entries that touch: each grows from its own complex, an edge out of a vertex they share is
    // one entry's (edge_entry()), and so is each band cell (band_cell_entry(), cell_piece()),
    // each on its own pieces of the extraction.
    for (const auto& [jk, counts] : shared) {
        const auto [j, k] = jk;
        logger().info(
            "offsets[{}] ('{}') and offsets[{}] ('{}') touch at {} vertices",
            j,
            offsets[j].selection,
            k,
            offsets[k].selection,
            counts[1]);
    }
    for (const size_t t : union_t) m_tet_attribute[t].label = 1;
    for (const size_t f : union_f) m_face_extra[f].label = 1;
    for (const size_t e : union_e) m_edge_attribute[e].label = 1;
    for (const Tuple& v : verts) {
        const size_t vid = v.vid(*this);
        m_vertex_extra[vid].label = owner[vid] >= 0 ? 1 : 0;
        m_vertex_extra[vid].offset = owner[vid];
    }
    if (face_tag_entry) {
        for (const auto& [fid, on] : classified) m_face_extra[fid].on_sheet = group_entry && on;
        for (const size_t fid : tag_sheet) m_face_extra[fid].on_sheet = true;
    } else {
        for (const auto& [fid, on] : classified) m_face_extra[fid].on_sheet = on;
    }
    // A single body's state (m_singlebody, m_single_tag) is one entry's: several are no single
    // body, which the passes that need one refuse.
    if (offsets.size() > 1) m_singlebody = false;
    mark_input_complex_vertices();
}

void TopoOffsetTetMesh::label_offset(const size_t k)
{
    // ensure all tags exist in map
    const ExpressionPtr& expr = m_offset_params.offsets[k].expression;
    if (!expr) log_and_throw_error("offsets[{}]: the selection is not parsed", k);
    const CellTag tags_involved = expr->tags_involved();
    for (const int64_t& tag : tags_involved) {
        auto it = m_tag_id_to_name.find(tag);
        if (it == m_tag_id_to_name.end()) {
            log_and_throw_error("Unknown tag given in offsets[{}].selection (id {})", k, tag);
        }
    }

    // only true if exactly one tag exists, ie "tag_0" (no &, |, !)
    bool single_body = (tags_involved.size() == 1) && expr->contains_only_or() &&
                       expr->contains_only_and() && expr->contains_only_not();
    m_singlebody = false;

    if (single_body) {
        m_singlebody = true;
        m_single_tag = *tags_involved.begin();
        const auto edge_bit = m_edge_tag_bit.find(m_single_tag);
        const auto point_bit = m_point_tag_bit.find(m_single_tag);
        if (edge_bit != m_edge_tag_bit.end() || point_bit != m_point_tag_bit.end()) {
            // An edge tag, a point label, or both under one name: its edges and its points
            // exactly, and their vertices -- a curve or point offset's input. The band grows all
            // around it.
            size_t n = 0, n_points = 0;
            if (edge_bit != m_edge_tag_bit.end()) {
                for (const Tuple& e : get_edges()) {
                    const size_t eid = e.eid(*this);
                    if (!edge_has_tag(eid, edge_bit->second)) continue;
                    m_edge_attribute[eid].label = 1;
                    m_vertex_extra[e.vid(*this)].label = 1;
                    m_vertex_extra[e.switch_vertex(*this).vid(*this)].label = 1;
                    ++n;
                }
            }
            if (point_bit != m_point_tag_bit.end()) {
                for (const Tuple& v : get_vertices()) {
                    if (!vertex_has_point(v.vid(*this), point_bit->second)) continue;
                    m_vertex_extra[v.vid(*this)].label = 1;
                    ++n_points;
                }
            }
            logger().info(
                "Using '{}' as the complex: {} edges, {} points",
                m_tag_id_to_name[m_single_tag],
                n,
                n_points);
            if (n + n_points == 0)
                log_and_throw_error(
                    "offsets[{}].selection names {} but no mesh edge or vertex carries it",
                    k,
                    m_tag_id_to_name[m_single_tag]);
            return;
        }
        if (is_sheet_tag(m_single_tag)) {
            // The sheet is the complex: its faces, their edges and vertices, no tets. The band
            // then grows on both sides of it. offset_in / offset_out have no meaning for it.
            const auto bit = m_face_tag_bit.find(m_single_tag);
            if (bit != m_face_tag_bit.end()) {
                // A face tag: its faces exactly, by their input set. The optimization holds it
                // as it holds every tracked surface (until 2026-11-05 refused with
                // optimize_offset, from before the loop held face tags).
                for (const Tuple& f : get_faces())
                    m_face_extra[f.fid(*this)].on_sheet =
                        m_face_attribute[f.fid(*this)].labels().contains(LabelId(bit->second));
            }
            size_t n = 0;
            for (const Tuple& f : get_faces()) {
                const size_t f_id = f.fid(*this);
                if (!m_face_extra[f_id].on_sheet) continue;
                m_face_extra[f_id].label = 1;
                m_edge_attribute[f.eid(*this)].label = 1;
                m_edge_attribute[f.switch_edge(*this).eid(*this)].label = 1;
                m_edge_attribute[f.switch_vertex(*this).switch_edge(*this).eid(*this)].label = 1;
                for (const size_t v : get_face_vids(f)) m_vertex_extra[v].label = 1;
                ++n;
            }
            logger().info(
                "Using the surface group '{}' as the complex: {} faces",
                m_tag_id_to_name[m_single_tag],
                n);
            if (n == 0)
                log_and_throw_error(
                    "offsets[{}].selection names the surface group but no mesh face lies on it",
                    k);
            return;
        }
        // A tet tag: its cells and their faces, edges and vertices, whatever the direction --
        // label_input_complex() takes the boundary for In and Both. (Until 2026-11 the run-wide
        // offset_in and offset_out chose here between the cells, their boundary, and every cell
        // outside them, which two inward entries always shared.)
        for (const Tuple& t : get_tets()) {
            const size_t t_id = t.tid(*this);
            if (m_tet_attribute[t_id].tag.count(m_single_tag) == 0) continue;
            m_tet_attribute[t_id].label = 1;
            for (const size_t v_id : oriented_tet_vids(t_id)) m_vertex_extra[v_id].label = 1;
            for (int i = 0; i < 6; i++) {
                m_edge_attribute[tuple_from_edge(t_id, i).eid(*this)].label = 1;
            }
            for (int i = 0; i < 4; i++) {
                m_face_extra[tuple_from_face(t_id, i).fid(*this)].label = 1;
            }
        }
    } else { // not single body mode. must evaluate expression
        // A simplex's tags: its cells' tags, and the tags that sit on lower simplices -- a face's
        // face tags and the surface group (on_sheet), an edge's edge tags, a vertex's point
        // labels -- on it or on a face or edge it bounds. So a face tag, an edge tag or a point
        // label means in an expression what it means alone: "yellow | red" is the sheet and the
        // solid, "curve | other" both curves, "yellow & red" the sheet's faces that bound red
        // cells. Until 2026-11 an edge tag or a point label in an expression was refused, and a
        // face tag or the surface group selected nothing, silently: no cell carries them.
        std::map<size_t, CellTag> own_f, own_e, own_v; // the non-cell tags on each simplex
        {
            const size_t F = m_face_tag_names.size();
            for (const Tuple& f : get_faces()) {
                const size_t fid = f.fid(*this);
                CellTag ids;
                const LabelIds& set = m_face_attribute[fid].labels();
                for (const auto& [id, bit] : m_face_tag_bit) {
                    if (size_t(bit) < F && set.contains(LabelId(bit))) ids.insert(id);
                }
                if (m_sheet_tag > 0 && m_face_extra[fid].on_sheet) ids.insert(m_sheet_tag);
                if (ids.empty()) continue;
                own_f[fid].insert(ids.begin(), ids.end());
                own_e[f.eid(*this)].insert(ids.begin(), ids.end());
                own_e[f.switch_edge(*this).eid(*this)].insert(ids.begin(), ids.end());
                own_e[f.switch_vertex(*this).switch_edge(*this).eid(*this)].insert(
                    ids.begin(),
                    ids.end());
                for (const size_t v : get_face_vids(f)) own_v[v].insert(ids.begin(), ids.end());
            }
            for (const Tuple& e : get_edges()) {
                const size_t eid = e.eid(*this);
                CellTag ids;
                for (const auto& [id, bit] : m_edge_tag_bit) {
                    if (edge_has_tag(eid, bit)) ids.insert(id);
                }
                if (ids.empty()) continue;
                own_e[eid].insert(ids.begin(), ids.end());
                own_v[e.vid(*this)].insert(ids.begin(), ids.end());
                own_v[e.switch_vertex(*this).vid(*this)].insert(ids.begin(), ids.end());
            }
            for (const Tuple& v : get_vertices()) {
                const size_t vid = v.vid(*this);
                for (const auto& [id, bit] : m_point_tag_bit) {
                    if (vertex_has_point(vid, bit)) own_v[vid].insert(id);
                }
            }
        }
        const auto add_own = [](CellTag& tags, const std::map<size_t, CellTag>& own, size_t id) {
            const auto it = own.find(id);
            if (it != own.end()) tags.insert(it->second.begin(), it->second.end());
        };

        // label tets
        auto tets = get_tets();
        for (const Tuple& t : tets) {
            size_t t_id = t.tid(*this);
            if (expr->eval(m_tet_attribute[t_id].tag)) {
                m_tet_attribute[t_id].label = 1;
                // propagate to faces, edges, verts
                auto v_ids = oriented_tet_vids(t_id);
                for (const size_t& v_id : v_ids) {
                    m_vertex_extra[v_id].label = 1;
                }
                for (int i = 0; i < 6; i++) {
                    m_edge_attribute[tuple_from_edge(t_id, i).eid(*this)].label = 1;
                }
                for (int i = 0; i < 4; i++) {
                    m_face_extra[tuple_from_face(t_id, i).fid(*this)].label = 1;
                }
            }
        }

        // label faces
        auto faces = get_faces();
        for (const Tuple& f : faces) {
            size_t f_id = f.fid(*this);
            if (m_face_extra[f_id].label == 1) {
                continue;
            }

            // collect incident tags
            CellTag adj_tags = m_tet_attribute[f.tid(*this)].tag;
            add_own(adj_tags, own_f, f_id);
            auto other = f.switch_tetrahedron(*this);
            if (other) {
                for (const int64_t& tag : m_tet_attribute[other.value().tid(*this)].tag) {
                    adj_tags.insert(tag);
                }
            }

            if (expr->eval(adj_tags)) {
                m_face_extra[f_id].label = 1;
                // propagate to children simplices
                m_edge_attribute[f.eid(*this)].label = 1;
                m_edge_attribute[f.switch_edge(*this).eid(*this)].label = 1;
                m_edge_attribute[f.switch_vertex(*this).switch_edge(*this).eid(*this)].label = 1;
                m_vertex_extra[f.vid(*this)].label = 1;
                m_vertex_extra[f.switch_vertex(*this).vid(*this)].label = 1;
                m_vertex_extra[f.switch_edge(*this).switch_vertex(*this).vid(*this)].label = 1;
            }
        }

        // label edges
        auto edges = get_edges();
        for (const Tuple& e : edges) {
            size_t e_id = e.eid(*this);
            if (m_edge_attribute[e_id].label == 1) {
                continue;
            }

            // collect adjacent tags
            CellTag adj_tags;
            add_own(adj_tags, own_e, e_id);
            auto adj_tets = get_incident_tids_for_edge(e);
            for (const size_t& inc_t_id : adj_tets) {
                for (const int64_t& tag : m_tet_attribute[inc_t_id].tag) {
                    adj_tags.insert(tag);
                }
            }

            if (expr->eval(adj_tags)) {
                m_edge_attribute[e_id].label = 1;
                m_vertex_extra[e.vid(*this)].label = 1;
                m_vertex_extra[e.switch_vertex(*this).vid(*this)].label = 1;
            }
        }

        // label vertices
        auto verts = get_vertices();
        for (const Tuple& v : verts) {
            size_t v_id = v.vid(*this);
            if (m_vertex_extra[v_id].label == 1) {
                continue;
            }

            // collect one ring tags
            CellTag adj_tags;
            add_own(adj_tags, own_v, v_id);
            auto one_ring_t_ids = get_one_ring_tids_for_vertex(v_id);
            for (const size_t& t_id : one_ring_t_ids) {
                for (const int64_t& tag : m_tet_attribute[t_id].tag) {
                    adj_tags.insert(tag);
                }
            }

            if (expr->eval(adj_tags)) {
                m_vertex_extra[v_id].label = 1;
            }
        }
    }
}

TopoOffsetTetMesh::BoundaryFlags TopoOffsetTetMesh::boundary_of_labels() const
{
    // See the declaration. Faces first, then edges, then vertices, each reading the ones above.
    BoundaryFlags b;
    const std::vector<Tuple> faces = get_faces(), edges = get_edges();
    size_t n_faces = 0, n_edges = 0;
    for (const Tuple& f : faces) n_faces = std::max(n_faces, f.fid(*this) + 1);
    for (const Tuple& e : edges) n_edges = std::max(n_edges, e.eid(*this) + 1);
    b.face.assign(n_faces, 0);
    b.edge.assign(n_edges, 0);
    b.vertex.assign(vert_capacity(), 0);
    const auto cell_in = [&](const Tuple& t) { return m_tet_attribute[t.tid(*this)].label != 0; };

    // A face of K: on the boundary unless both its cells are K's (the outside of the mesh is
    // outside K). Neither: a face in no cell of K.
    for (const Tuple& f : faces) {
        const size_t fid = f.fid(*this);
        if (m_face_extra[fid].label == 0) continue;
        const std::optional<Tuple> o = f.switch_tetrahedron(*this);
        b.face[fid] = !(cell_in(f) && o && cell_in(*o));
    }
    // An edge of K: on a boundary face, or in no face of K (a cell's edges are its faces').
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        if (m_edge_attribute[eid].label == 0) continue;
        const size_t v0 = e.vid(*this), v1 = e.switch_vertex(*this).vid(*this);
        bool in_face = false, on_boundary = false;
        for (const size_t t : get_incident_tids_for_edge(e)) {
            for (const size_t c : oriented_tet_vids(t)) {
                if (c == v0 || c == v1) continue;
                const size_t fid = std::get<1>(tuple_from_face({{v0, v1, c}}));
                in_face = in_face || m_face_extra[fid].label != 0;
                on_boundary = on_boundary || b.face[fid];
            }
        }
        b.edge[eid] = on_boundary || !in_face;
    }
    // A vertex of K: on a boundary edge, or in no edge of K (a point).
    std::vector<char> in_edge(vert_capacity(), 0);
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        if (m_edge_attribute[eid].label == 0) continue;
        for (const size_t v : {e.vid(*this), e.switch_vertex(*this).vid(*this)}) {
            in_edge[v] = 1;
            if (b.edge[eid]) b.vertex[v] = 1;
        }
    }
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (m_vertex_extra[vid].label != 0 && !in_edge[vid]) b.vertex[vid] = 1;
    }
    return b;
}

bool TopoOffsetTetMesh::empty_input_complex()
{
    auto verts = get_vertices();
    for (const Tuple& v : verts) {
        size_t v_id = v.vid(*this);
        if (m_vertex_extra[v_id].label == 1) {
            return false;
        }
    }
    return true;
}

void TopoOffsetTetMesh::init_input_complex_bvh()
{
    // used a few times, just collect once
    auto tets = get_tets();
    auto faces = get_faces();
    auto edges = get_edges();
    auto verts = get_vertices();

    // to check if a face is in the closure of input complex tets
    std::map<simplex::Face, bool> face_in_closure;
    for (const Tuple& f : faces) {
        size_t v0 = f.vid(*this);
        size_t v1 = f.switch_vertex(*this).vid(*this);
        size_t v2 = f.switch_edge(*this).switch_vertex(*this).vid(*this);
        face_in_closure[simplex::Face(v0, v1, v2)] = false;
    }

    // to check if an edge is in the closure of input complex tets and faces
    std::map<simplex::Edge, bool> edge_in_closure;
    for (const Tuple& e : edges) {
        size_t v0 = e.vid(*this);
        size_t v1 = e.switch_vertex(*this).vid(*this);
        edge_in_closure[simplex::Edge(v0, v1)] = false;
    }

    // to check if a vertex is in the closure of input complex tets, faces, and edges
    std::map<size_t, bool> vertex_in_closure;
    for (const Tuple& v : verts) {
        vertex_in_closure[v.vid(*this)] = false;
    }

    // collect tets in input complex
    std::vector<simplex::Tet> complex_tets;
    std::vector<size_t> complex_tet_ids;
    for (const Tuple& t : tets) {
        size_t t_id = t.tid(*this);
        if (m_tet_attribute[t_id].label == 1) {
            auto vs = oriented_tet_vids(t_id);
            complex_tets.emplace_back(vs[0], vs[1], vs[2], vs[3]);
            complex_tet_ids.push_back(t_id);
            face_in_closure[simplex::Face(vs[0], vs[1], vs[2])] = true;
            face_in_closure[simplex::Face(vs[1], vs[2], vs[3])] = true;
            face_in_closure[simplex::Face(vs[2], vs[3], vs[0])] = true;
            face_in_closure[simplex::Face(vs[3], vs[0], vs[1])] = true;
            edge_in_closure[simplex::Edge(vs[0], vs[1])] = true;
            edge_in_closure[simplex::Edge(vs[0], vs[2])] = true;
            edge_in_closure[simplex::Edge(vs[0], vs[3])] = true;
            edge_in_closure[simplex::Edge(vs[1], vs[2])] = true;
            edge_in_closure[simplex::Edge(vs[1], vs[3])] = true;
            edge_in_closure[simplex::Edge(vs[2], vs[3])] = true;
            vertex_in_closure[vs[0]] = true;
            vertex_in_closure[vs[1]] = true;
            vertex_in_closure[vs[2]] = true;
            vertex_in_closure[vs[3]] = true;
        }
    }

    // The tets' entries: the Out entry whose selection holds the tet, where a corner is shared.
    std::vector<size_t> tet_entry(complex_tets.size());
    for (size_t i = 0; i < complex_tets.size(); ++i) {
        const auto vs = complex_tets[i].vertices();
        tet_entry[i] = offset_of(vs[0]);
        bool shared = false;
        for (const auto v : vs) shared = shared || m_shared_vertex_entries.count(size_t(v)) > 0;
        if (!shared) continue;
        for (size_t k = 0; k < m_offset_params.offsets.size(); ++k) {
            if (m_offset_params.direction(k) == Parameters::Offset::Direction::Out &&
                cell_in_selection(k, complex_tet_ids[i])) {
                tet_entry[i] = k;
                break;
            }
        }
    }
    // Entries that touch (m_shared_vertex_entries): a simplex of one entry's complex can lie in
    // the closure of another entry's -- an In body's boundary face on an Out body's cell, a curve
    // along a solid's edge -- and is still its own entry's isolated simplex there. So, per
    // simplex, the entries whose collected simplices hold it (held_by), and a simplex in the
    // closure is collected still for an entry whose own complex holds it (m_entry_complex) and
    // whose own simplices do not.
    const bool touching = !m_shared_vertex_entries.empty();
    std::map<simplex::Face, std::set<size_t>> face_held_by;
    std::map<simplex::Edge, std::set<size_t>> edge_held_by;
    std::map<size_t, std::set<size_t>> vertex_held_by;
    if (touching) {
        for (size_t i = 0; i < complex_tets.size(); ++i) {
            const auto vs = complex_tets[i].vertices();
            for (const simplex::Face& f : complex_tets[i].faces())
                face_held_by[f].insert(tet_entry[i]);
            for (int a = 0; a < 4; ++a) {
                vertex_held_by[size_t(vs[size_t(a)])].insert(tet_entry[i]);
                for (int b = a + 1; b < 4; ++b)
                    edge_held_by[simplex::Edge(vs[size_t(a)], vs[size_t(b)])].insert(tet_entry[i]);
            }
        }
    }
    const auto own_entries = [&](const auto& holds) {
        std::vector<size_t> ks;
        for (size_t k = 0; k < m_entry_complex.size(); ++k)
            if (holds(m_entry_complex[k])) ks.push_back(k);
        return ks;
    };
    // Whether a simplex already in the closure is still collected: some entry's own complex holds
    // it and that entry's own collected simplices do not.
    const auto still_taken = [&](const std::vector<size_t>& own,
                                 const std::set<size_t>& held) -> bool {
        for (const size_t k : own)
            if (held.count(k) == 0) return true;
        return false;
    };

    // collect isolated faces in input complex
    std::vector<simplex::Face> complex_faces;
    for (const Tuple& f : faces) {
        size_t f_id = f.fid(*this);
        size_t v0 = f.vid(*this);
        size_t v1 = f.switch_vertex(*this).vid(*this);
        size_t v2 = f.switch_edge(*this).switch_vertex(*this).vid(*this);
        simplex::Face f_simp(v0, v1, v2);
        if (m_face_extra[f_id].label != 1) continue;
        std::vector<size_t> own;
        if (touching) {
            std::array<size_t, 3> key{{v0, v1, v2}};
            std::sort(key.begin(), key.end());
            own = own_entries([&](const EntryComplex& c) { return c.faces.count(key) > 0; });
        }
        if (face_in_closure[f_simp] && !(touching && still_taken(own, face_held_by[f_simp])))
            continue;
        complex_faces.emplace_back(v0, v1, v2);
        face_in_closure[f_simp] = true;
        edge_in_closure[simplex::Edge(v0, v1)] = true;
        edge_in_closure[simplex::Edge(v1, v2)] = true;
        edge_in_closure[simplex::Edge(v2, v0)] = true;
        vertex_in_closure[v0] = true;
        vertex_in_closure[v1] = true;
        vertex_in_closure[v2] = true;
        if (touching) {
            if (own.empty()) own.push_back(offset_of(v0));
            for (const size_t k : own) {
                for (const auto& e :
                     {simplex::Edge(v0, v1), simplex::Edge(v1, v2), simplex::Edge(v2, v0)})
                    edge_held_by[e].insert(k);
                for (const size_t v : {v0, v1, v2}) vertex_held_by[v].insert(k);
            }
        }
    }

    // collect isolated edges in input complex
    std::vector<simplex::Edge> complex_edges;
    for (const Tuple& e : edges) {
        size_t e_id = e.eid(*this);
        size_t v0 = e.vid(*this);
        size_t v1 = e.switch_vertex(*this).vid(*this);
        simplex::Edge e_simp(v0, v1);
        if (m_edge_attribute[e_id].label != 1) continue;
        std::vector<size_t> own;
        if (touching) {
            const std::array<size_t, 2> key{{std::min(v0, v1), std::max(v0, v1)}};
            own = own_entries([&](const EntryComplex& c) { return c.edges.count(key) > 0; });
        }
        if (edge_in_closure[e_simp] && !(touching && still_taken(own, edge_held_by[e_simp])))
            continue;
        complex_edges.emplace_back(v0, v1);
        edge_in_closure[e_simp] = true;
        vertex_in_closure[v0] = true;
        vertex_in_closure[v1] = true;
        if (touching) {
            if (own.empty()) own.push_back(offset_of(v0));
            for (const size_t k : own)
                for (const size_t v : {v0, v1}) vertex_held_by[v].insert(k);
        }
    }

    // collect isolated vertices
    std::vector<size_t> complex_verts;
    for (const Tuple& v : verts) {
        size_t v_id = v.vid(*this);
        if (m_vertex_extra[v_id].label != 1) continue;
        std::vector<size_t> own;
        if (touching)
            own = own_entries([&](const EntryComplex& c) { return c.vertices.count(v_id) > 0; });
        if (vertex_in_closure[v_id] && !(touching && still_taken(own, vertex_held_by[v_id])))
            continue;
        complex_verts.push_back(v_id);
        vertex_in_closure[v_id] = true;
    }

    // extract vertices included in simplicial complex
    std::vector<Vector3d> V_vec;
    std::map<size_t, size_t> v_id_map;
    for (const Tuple& v : verts) {
        size_t v_id = v.vid(*this);
        if (vertex_in_closure[v_id]) {
            v_id_map[v_id] = V_vec.size();
            V_vec.push_back(m_vertex_attribute[v_id].m_posf);
        }
    }
    // Per row of V: its mesh vertex and the entry it is for. Where entries touch
    // (m_shared_vertex_entries), a shared vertex has one row for each of its entries, and each
    // entry's cells, faces, edges and points use its own rows -- a face two entries share once
    // for each (m_entry_complex) -- so the entries' pieces stay apart below: each its own field,
    // distance and band integral, and each copy of a shared face oriented out of its own
    // selection.
    std::vector<size_t> row_vid(V_vec.size());
    std::vector<int> row_entry(V_vec.size(), 0);
    for (const auto& [vid, row] : v_id_map) {
        row_vid[row] = vid;
        row_entry[row] = int(offset_of(vid));
    }
    std::map<std::pair<size_t, size_t>, size_t> entry_row; // (vid, entry) beyond its first
    for (const auto& [vid, entries] : m_shared_vertex_entries) {
        if (v_id_map.count(vid) == 0) continue;
        for (size_t i = 1; i < entries.size(); ++i) {
            entry_row[{vid, entries[i]}] = V_vec.size();
            V_vec.push_back(m_vertex_attribute[vid].m_posf);
            row_vid.push_back(vid);
            row_entry.push_back(int(entries[i]));
        }
    }
    const auto row_of = [&](const size_t vid, const size_t k) {
        const auto it = entry_row.find({vid, k});
        return int(it != entry_row.end() ? it->second : v_id_map.at(vid));
    };
    // The entries of a face, an edge or a point of the complex: its first vertex's, or, where a
    // vertex is shared, the entries whose own complex holds it.
    const auto entries_of = [&](const std::vector<size_t>& vs, const auto& in_entry) {
        bool shared = false;
        for (const size_t v : vs) shared = shared || m_shared_vertex_entries.count(v) > 0;
        std::vector<size_t> ks;
        if (shared) {
            for (size_t k = 0; k < m_entry_complex.size(); ++k) {
                if (in_entry(m_entry_complex[k])) ks.push_back(k);
            }
        }
        if (ks.empty()) ks.push_back(offset_of(vs[0]));
        return ks;
    };
    MatrixXd V(V_vec.size(), 3);
    for (int i = 0; i < V_vec.size(); i++) {
        V.row(i) = V_vec[i];
    }

    // tets (an Out entry's cells: no entry shares them), each on its entry's rows (tet_entry)
    MatrixXi T(complex_tets.size(), 4);
    for (size_t i = 0; i < complex_tets.size(); ++i) {
        const auto vs = complex_tets[i].vertices();
        const size_t k = tet_entry[i];
        T.row(int(i)) << row_of(vs[0], k), row_of(vs[1], k), row_of(vs[2], k), row_of(vs[3], k);
    }

    std::vector<std::array<int, 3>> F_rows; // faces, once per entry
    std::vector<size_t> F_entry;
    std::vector<std::array<size_t, 3>> F_vids;
    for (const simplex::Face& f_simp : complex_faces) {
        const auto vs = f_simp.vertices();
        std::array<size_t, 3> key{{size_t(vs[0]), size_t(vs[1]), size_t(vs[2])}};
        std::sort(key.begin(), key.end());
        for (const size_t k : entries_of({key[0], key[1], key[2]}, [&](const EntryComplex& c) {
                 return c.faces.count(key) > 0;
             })) {
            F_rows.push_back({{row_of(vs[0], k), row_of(vs[1], k), row_of(vs[2], k)}});
            F_entry.push_back(k);
            F_vids.push_back({{size_t(vs[0]), size_t(vs[1]), size_t(vs[2])}});
        }
    }
    MatrixXi F(F_rows.size(), 3);
    for (size_t i = 0; i < F_rows.size(); ++i) {
        F.row(int(i)) << F_rows[i][0], F_rows[i][1], F_rows[i][2];
    }

    std::vector<std::array<int, 2>> E_rows; // edges, once per entry
    for (const simplex::Edge& e_simp : complex_edges) {
        const auto vs = e_simp.vertices();
        std::array<size_t, 2> key{{size_t(vs[0]), size_t(vs[1])}};
        std::sort(key.begin(), key.end());
        for (const size_t k : entries_of({key[0], key[1]}, [&](const EntryComplex& c) {
                 return c.edges.count(key) > 0;
             })) {
            E_rows.push_back({{row_of(vs[0], k), row_of(vs[1], k)}});
        }
    }
    MatrixXi E(E_rows.size(), 2);
    for (size_t i = 0; i < E_rows.size(); ++i) E.row(int(i)) << E_rows[i][0], E_rows[i][1];

    std::vector<int> P_rows; // isolated vertices, once per entry
    for (const size_t& v_id : complex_verts) {
        for (const size_t k : entries_of({v_id}, [&](const EntryComplex& c) {
                 return c.vertices.count(v_id) > 0;
             })) {
            P_rows.push_back(row_of(v_id, k));
        }
    }
    MatrixXi P(P_rows.size(), 1);
    for (size_t i = 0; i < P_rows.size(); ++i) P(int(i), 0) = P_rows[i];

    // One region per connected piece of the input complex -- see m_n_regions and
    // m_region_potentials. A piece is a connected component under vertex connectivity, read off
    // the captured complex so the numbering is fixed for the whole run. As in 2D.
    std::vector<int> comp_of(size_t(V.rows()), -1);
    {
        std::vector<int> parent(size_t(V.rows()));
        for (size_t i = 0; i < parent.size(); ++i) parent[i] = int(i);
        const std::function<int(int)> find = [&](int x) {
            while (parent[size_t(x)] != x) {
                parent[size_t(x)] = parent[size_t(parent[size_t(x)])];
                x = parent[size_t(x)];
            }
            return x;
        };
        const auto unite = [&](const int a, const int b) {
            const int ra = find(a), rb = find(b);
            if (ra != rb) parent[size_t(ra)] = rb;
        };
        for (int i = 0; i < T.rows(); ++i) {
            unite(T(i, 0), T(i, 1));
            unite(T(i, 1), T(i, 2));
            unite(T(i, 2), T(i, 3));
        }
        for (int i = 0; i < F.rows(); ++i) {
            unite(F(i, 0), F(i, 1));
            unite(F(i, 1), F(i, 2));
        }
        for (int i = 0; i < E.rows(); ++i) unite(E(i, 0), E(i, 1));
        std::map<int, int> root_to_region;
        for (int i = 0; i < V.rows(); ++i) {
            const int r = find(i);
            const auto it = root_to_region.find(r);
            if (it == root_to_region.end()) {
                comp_of[size_t(i)] = int(root_to_region.size());
                root_to_region[r] = comp_of[size_t(i)];
            } else {
                comp_of[size_t(i)] = it->second;
            }
        }
        m_n_regions = int(root_to_region.size());
    }
    m_phi_vert_region.assign(comp_of.begin(), comp_of.end());
    logger().info(
        "\tInput complex: {} connected piece(s), one offset field each ({} complex vertices)",
        m_n_regions,
        V.rows());

    // The smooth offset potential's primitives, from the same extraction. Phi's 3D primitives
    // are triangles, segments and points; there is no volume primitive, so a solid input region
    // enters as its boundary -- the faces of the complex's tets with exactly one incident complex
    // tet. Outside the region, the only place an offset exists, distance to the region and
    // distance to its boundary are the same number.
    std::map<simplex::Face, int> boundary_count;
    std::map<simplex::Face, size_t> boundary_opposite; // a boundary face's tet's fourth vertex
    std::map<simplex::Face, size_t> boundary_entry; // and that tet's entry (tet_entry)
    for (size_t i = 0; i < complex_tets.size(); ++i) {
        const simplex::Tet& t_simp = complex_tets[i];
        for (const simplex::Face& f : t_simp.faces()) {
            ++boundary_count[f];
            boundary_entry[f] = tet_entry[i];
            const auto tv = t_simp.vertices();
            const auto fv = f.vertices();
            for (const auto v : tv) {
                if (v != fv[0] && v != fv[1] && v != fv[2]) boundary_opposite[f] = size_t(v);
            }
        }
    }

    std::vector<Vector3i> phi_tris;
    std::vector<int64_t> phi_face_region;
    m_phi_F_inner.clear();
    for (const auto& [f_simp, count] : boundary_count) {
        if (count != 1) continue; // interior to the complex: carries no boundary geometry
        const auto vs = f_simp.vertices();
        const size_t ke = boundary_entry.at(f_simp);
        phi_tris.emplace_back(row_of(vs[0], ke), row_of(vs[1], ke), row_of(vs[2], ke));
        phi_face_region.push_back(comp_of[size_t(phi_tris.back()[0])]);
        // The row's orientation against the solid it bounds (its tet's fourth vertex): the faces'
        // vertex order is the face's, not the solid's, so the side is kept apart.
        const Vector3d o = V.row(v_id_map[boundary_opposite.at(f_simp)]).head<3>().transpose();
        m_phi_F_inner.push_back(int8_t(
            wmtk::utils::predicates::orient3d(
                Vector3d(V.row(v_id_map[vs[0]]).head<3>().transpose()),
                Vector3d(V.row(v_id_map[vs[1]]).head<3>().transpose()),
                Vector3d(V.row(v_id_map[vs[2]]).head<3>().transpose()),
                o)));
    }
    for (int i = 0; i < F.rows(); ++i) { // isolated triangles of the complex
        phi_tris.emplace_back(F(i, 0), F(i, 1), F(i, 2));
        phi_face_region.push_back(comp_of[size_t(F(i, 0))]);
        // An In entry's complex is its selection's boundary: a face of it on a cell of the
        // selection bounds that solid, oriented as a label-1 cell's face above. Any other
        // isolated triangle (a sheet, a Both entry's boundary) bounds no solid.
        int8_t inner = 0;
        const std::array<size_t, 3>& vs = F_vids[size_t(i)];
        const size_t k = F_entry[size_t(i)];
        if (m_offset_params.direction(k) == Parameters::Offset::Direction::In) {
            const auto [ft, fid] = tuple_from_face({{vs[0], vs[1], vs[2]}});
            std::vector<Tuple> cells{ft};
            if (const auto o = ft.switch_tetrahedron(*this)) cells.push_back(*o);
            for (const Tuple& t : cells) {
                if (!cell_in_selection(k, t.tid(*this))) continue;
                for (const size_t o : oriented_tet_vids(t.tid(*this))) {
                    if (o == vs[0] || o == vs[1] || o == vs[2]) continue;
                    inner = int8_t(
                        wmtk::utils::predicates::orient3d(
                            Vector3d(V.row(F(i, 0)).head<3>().transpose()),
                            Vector3d(V.row(F(i, 1)).head<3>().transpose()),
                            Vector3d(V.row(F(i, 2)).head<3>().transpose()),
                            m_vertex_attribute[o].m_posf));
                }
                break;
            }
        }
        m_phi_F_inner.push_back(inner);
    }

    // The edge list must be complete: ipc derives faces_to_edges from it and throws if a
    // triangle edge is missing, and an edge's ESP weight counts the triangles on it.
    std::set<std::pair<int, int>> phi_edge_set;
    const auto add_edge = [&](const int a, const int b) {
        phi_edge_set.emplace(std::min(a, b), std::max(a, b));
    };
    for (const Vector3i& t : phi_tris) {
        add_edge(t[0], t[1]);
        add_edge(t[1], t[2]);
        add_edge(t[2], t[0]);
    }
    for (int i = 0; i < E.rows(); ++i) { // isolated edges (wires) of the complex
        add_edge(E(i, 0), E(i, 1));
    }

    MatrixXi F_phi(phi_tris.size(), 3);
    for (size_t i = 0; i < phi_tris.size(); ++i) {
        F_phi.row(i) = phi_tris[i].transpose();
    }
    MatrixXi E_phi(phi_edge_set.size(), 2);
    std::vector<int64_t> phi_seg_region;
    {
        int i = 0;
        for (const auto& [a, b] : phi_edge_set) {
            E_phi(i, 0) = a;
            E_phi(i, 1) = b;
            phi_seg_region.push_back(comp_of[size_t(a)]);
            ++i;
        }
    }

    std::vector<int> P_phi;
    for (int i = 0; i < P.rows(); ++i) {
        P_phi.push_back(P(i, 0));
    }

    // Kept, not built. The extraction must not diverge from the BVH's, so it is done here and
    // once; the potential itself needs target_distance and offset_dhat_factor.
    m_phi_V = V;
    m_phi_E = E_phi;
    m_phi_F = F_phi;
    m_phi_P = P_phi;
    m_phi_seg_region = phi_seg_region;
    m_phi_face_region = phi_face_region;
    // The segments that are edges of an input's edge tag, which the edge tags hold whether or not
    // an expression selects them (hold_curves_and_points()).
    {
        // by mesh vertices: a row's is row_vid's, whichever entry's copy it is
        std::set<std::pair<size_t, size_t>> tagged;
        for (const Tuple& e : edges) {
            if (m_edge_attribute[e.eid(*this)].feature_inputs.none()) continue;
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            tagged.emplace(std::min(a, b), std::max(a, b));
        }
        m_phi_seg_held.assign(size_t(m_phi_E.rows()), false);
        for (int i = 0; i < m_phi_E.rows(); ++i) {
            const size_t a = row_vid[size_t(m_phi_E(i, 0))], b = row_vid[size_t(m_phi_E(i, 1))];
            m_phi_seg_held[size_t(i)] = tagged.count({std::min(a, b), std::max(a, b)}) > 0;
        }
    }
    m_phi_point_region.clear();
    for (const int p : P_phi) m_phi_point_region.push_back(comp_of[size_t(p)]);

    // The optimized field holds one primitive kind. A construction-only union can use the
    // complete simplicial-complex BVH instead: no segment or point may disappear behind the
    // triangles when the march measures its distance.
    // Several entries of offsets: one kind per entry, checked with the entries' own primitives
    // below; each piece then has its own engine, field and integral (place_piece()).
    m_mixed_construction_bvh.reset();
    m_construction_surface_bvh.reset();
    m_construction_curve_bvh.reset();
    m_construction_curve_scale = 1.;
    m_construction_distance_lipschitz = 1.;
    if (m_phi_F.rows() > 0 && m_offset_params.offsets.size() <= 1) {
        const size_t isolated = segments_off_triangles(m_phi_E, m_phi_F);
        if (isolated > 0 || !m_phi_P.empty()) {
            if (m_offset_params.optimize_offset || m_offset_params.repulsion_smoothing_passes > 0 ||
                m_offset_params.repulsion_rounds > 0) {
                log_and_throw_error(
                    "the input complex mixes primitive kinds: {} triangles, {} segments not on a "
                    "triangle, {} isolated points; a mixed union requires optimize_offset=false, "
                    "repulsion_smoothing_passes=0 and repulsion_rounds=0",
                    m_phi_F.rows(),
                    isolated,
                    m_phi_P.size());
            }
            m_mixed_construction_bvh = std::make_shared<SimplicialComplexBVH>();
            m_mixed_construction_bvh->init(V, T, F, E, P);
            if (m_offset_params.construction_curve_target_distance > 0) {
                // E may contain surface edges too. Only maximal segments get the curve radius;
                // the surface's own boundary edges remain part of its surface-distance query.
                std::set<std::pair<int, int>> surface_edges;
                const auto add_edge = [&](int a, int b) {
                    surface_edges.emplace(std::min(a, b), std::max(a, b));
                };
                for (int f = 0; f < F.rows(); ++f)
                    for (int j = 0; j < 3; ++j) add_edge(F(f, j), F(f, (j + 1) % 3));
                for (int t = 0; t < T.rows(); ++t)
                    for (int a = 0; a < 4; ++a)
                        for (int b = a + 1; b < 4; ++b) add_edge(T(t, a), T(t, b));
                std::vector<Eigen::Vector2i> maximal_edges;
                for (int e = 0; e < E.rows(); ++e)
                    if (!surface_edges.count(
                            {std::min(E(e, 0), E(e, 1)), std::max(E(e, 0), E(e, 1))}))
                        maximal_edges.emplace_back(E(e, 0), E(e, 1));
                MatrixXi curves(maximal_edges.size(), 2);
                for (size_t e = 0; e < maximal_edges.size(); ++e) curves.row(e) = maximal_edges[e];
                m_construction_surface_bvh = std::make_shared<SimplicialComplexBVH>();
                m_construction_curve_bvh = std::make_shared<SimplicialComplexBVH>();
                m_construction_surface_bvh->init(V, T, F, MatrixXi(0, 2), MatrixXi(0, 1));
                m_construction_curve_bvh->init(V, MatrixXi(0, 4), MatrixXi(0, 3), curves, P);
                m_construction_curve_scale = m_offset_params.target_distance /
                                             m_offset_params.construction_curve_target_distance;
                m_construction_distance_lipschitz = std::max(1., m_construction_curve_scale);
                logger().info(
                    "Construction targets: surface distance {}, curve radius {}; {} maximal "
                    "segments, {} points; union-distance Lipschitz bound {}",
                    m_offset_params.target_distance,
                    m_offset_params.construction_curve_target_distance,
                    curves.rows(),
                    P.rows(),
                    m_construction_distance_lipschitz);
            }
            logger().info(
                "Construction-only mixed input: querying the union of triangles, segments and "
                "points in one march");
        }
    }
    if (m_offset_params.construction_curve_target_distance > 0 && !m_construction_curve_bvh)
        log_and_throw_error("construction_curve_target_distance needs one mixed 3D union");
    // A complex of segments and points (a curve offset's input) bounds no volume: an In entry
    // whose selection has no cells was dropped by label_input_complex(), with a warning.

    // The input complex's query engine (m_input_complex_envelope), built here, once, from the
    // final extraction -- a fresh object rather than clear+reinit, so anything still holding the
    // old one keeps a coherent view. The march and the repulsion pass (construct_offset()) read
    // it before init_offset_potential() builds the field on it. A query engine, not a tolerance:
    // nearest_point_feature() supplies the foot point and the feature kind the exact derivatives
    // case on, from the envelope's BVH and its copies of the input. No containment question is
    // asked of it, so its exact structure is unused, and its eps (target_distance) enters no
    // query: a potential built on it at another level (2 delta for the repulsion) reads the same
    // distance as one built at target_distance. Any other field than "euclidean" (refused by the
    // 3D app; the unit tests' meshes have none, nor a target_distance) gets the query engine alone
    // (eps 0).
    m_input_complex_envelope = euclidean_query_envelope(
        m_phi_V,
        m_phi_E,
        m_phi_F,
        m_phi_P,
        m_offset_params.offset_field == "euclidean" ? m_offset_params.target_distance : 0.);
    m_input_complex_pad = input_pad(m_phi_V);

    // input_complex_distance()'s inside test: the winding number with respect to the solid's
    // boundary, the rows of m_phi_F that bound a solid (m_phi_F_inner != 0: an Out entry's
    // label-1 cells, an In entry's selection), each turned so that its normal (b - a) x (c - a)
    // points out of the solid (m_phi_F_inner > 0 already does). The boundary of a union of cells
    // is closed, so the winding number is 1 inside the solid and 0 outside, the domain's walls
    // included where the solid reaches them. Answers against the solid as captured here, as the
    // tet tree of SimplicialComplexBVH did.
    m_input_solid_winding = nullptr;
    {
        std::vector<int> rows;
        for (int f = 0; f < m_phi_F.rows(); ++f) {
            if (m_phi_F_inner[size_t(f)] != 0) rows.push_back(f);
        }
        if (!rows.empty()) {
            MatrixXi F_solid(rows.size(), 3);
            for (size_t k = 0; k < rows.size(); ++k) {
                const int f = rows[k];
                F_solid.row(int(k)) = m_phi_F.row(f);
                if (m_phi_F_inner[size_t(f)] < 0) {
                    std::swap(F_solid(int(k), 1), F_solid(int(k), 2));
                }
            }
            m_input_solid_winding =
                std::make_shared<const wmtk::utils::WindingNumberHierarchy>(m_phi_V, F_solid);
        }
    }

    // Each entry of offsets owns the pieces its rows are in (a vertex two entries share has a row
    // for each, so a piece has one entry), and the march traces each entry's edges on
    // the distance to its own complex alone (offset_distance()): every entry is offset as if it
    // were the only one. One entry: the whole complex's query above, nothing built.
    m_region_offset.assign(size_t(m_n_regions), 0);
    m_offset_queries.clear();
    m_offset_curves.assign(1, m_phi_F.rows() == 0);
    if (m_offset_params.offsets.size() > 1) {
        m_offset_curves.assign(m_offset_params.offsets.size(), false);
        std::vector<int> row_offset(size_t(V.rows()), -1);
        for (size_t row = 0; row < row_entry.size(); ++row) row_offset[row] = row_entry[row];
        for (size_t row = 0; row < row_offset.size(); ++row)
            m_region_offset[size_t(comp_of[row])] = row_offset[row];
        for (size_t k = 0; k < m_offset_params.offsets.size(); ++k) {
            std::vector<int> erows, frows, solid;
            std::vector<int> P_k;
            for (int i = 0; i < m_phi_E.rows(); ++i)
                if (row_offset[size_t(m_phi_E(i, 0))] == int(k)) erows.push_back(i);
            for (int i = 0; i < m_phi_F.rows(); ++i) {
                if (row_offset[size_t(m_phi_F(i, 0))] != int(k)) continue;
                frows.push_back(i);
                if (m_phi_F_inner[size_t(i)] != 0) solid.push_back(i);
            }
            for (const int p : m_phi_P)
                if (row_offset[size_t(p)] == int(k)) P_k.push_back(p);
            MatrixXi E_k(erows.size(), 2), F_k(frows.size(), 3), S_k(solid.size(), 3);
            for (size_t i = 0; i < erows.size(); ++i) E_k.row(int(i)) = m_phi_E.row(erows[i]);
            for (size_t i = 0; i < frows.size(); ++i) F_k.row(int(i)) = m_phi_F.row(frows[i]);
            // One primitive kind per entry, as for one input complex above: the entries of a run
            // may differ (a solid and a curve), the engines being per entry and per piece.
            if (F_k.rows() > 0) {
                const size_t isolated = segments_off_triangles(E_k, F_k);
                if (isolated > 0 || !P_k.empty()) {
                    log_and_throw_error(
                        "offsets[{}] ('{}') mixes primitive kinds: {} triangles, {} segments not "
                        "on a triangle, {} isolated points; an offset takes one primitive kind "
                        "(triangles, or segments and points)",
                        k,
                        m_offset_params.offsets[k].selection,
                        F_k.rows(),
                        isolated,
                        P_k.size());
                }
            }
            m_offset_curves[k] = F_k.rows() == 0;
            for (size_t i = 0; i < solid.size(); ++i) {
                S_k.row(int(i)) = m_phi_F.row(solid[i]);
                if (m_phi_F_inner[size_t(solid[i])] < 0) std::swap(S_k(int(i), 1), S_k(int(i), 2));
            }
            OffsetQuery q;
            if (E_k.rows() + F_k.rows() + Eigen::Index(P_k.size()) > 0) {
                q.envelope = euclidean_query_envelope(m_phi_V, E_k, F_k, P_k, 0.);
            }
            if (S_k.rows() > 0) {
                q.winding =
                    std::make_shared<const wmtk::utils::WindingNumberHierarchy>(m_phi_V, S_k);
            }
            m_offset_queries.push_back(std::move(q));
        }
    }

    // The input complex needs no containment envelopes of its own: every simplex of it lies on
    // tag-region boundaries, so the per-tag envelopes already hold all of it.
}

double TopoOffsetTetMesh::offset_distance(const size_t k, const Vector3d& p) const
{
    // See the declaration.
    if (m_offset_queries.empty()) return input_complex_distance(p);
    const double d = side_distance(k, p);
    return d == std::numeric_limits<double>::infinity() &&
                   m_offset_params.direction(k) == Parameters::Offset::Direction::In
               ? 0.
               : d;
}

double TopoOffsetTetMesh::side_distance(const size_t k, const Vector3d& p) const
{
    // See the declaration. One-sided: inside the solid 0 for Out; outside it +infinity for In
    // (offset_distance() makes it 0). A Both entry's rows bound no solid, so it has no winding.
    // An entry that selects nothing: +infinity.
    const OffsetQuery& q = m_offset_queries[k];
    if (q.winding) {
        const bool inside =
            wmtk::utils::winding_number_inside(q.winding->winding_number(p.transpose()));
        if (m_offset_params.direction(k) == Parameters::Offset::Direction::In) {
            if (!inside) return std::numeric_limits<double>::infinity();
        } else if (inside) {
            return 0.;
        }
    }
    if (!q.envelope) return std::numeric_limits<double>::infinity();
    return std::sqrt(q.envelope->squared_distance(p));
}

bool TopoOffsetTetMesh::inside_selection(const size_t k, const Vector3d& p) const
{
    // See the declaration.
    if (k >= m_offset_queries.size() || !m_offset_queries[k].winding) return true;
    return wmtk::utils::winding_number_inside(
        m_offset_queries[k].winding->winding_number(p.transpose()));
}

double TopoOffsetTetMesh::input_complex_distance(const Vector3d& p) const
{
    // Several entries: the nearest entry's own distance on its side (side_distance()), whatever
    // kinds they hold; m_input_complex_envelope holds one kind (euclidean_query_envelope()). An
    // In entry has no distance outside its selection (+infinity there, not its 0, which would
    // be every entry's 0 there); off every entry's side: 0.
    if (!m_offset_queries.empty()) {
        double d = std::numeric_limits<double>::infinity();
        for (size_t k = 0; k < m_offset_queries.size(); ++k) d = std::min(d, side_distance(k, p));
        return d == std::numeric_limits<double>::infinity() ? 0. : d;
    }
    // One-sided, as offset_distance(): 0 inside the solid for Out, outside it for In.
    if (m_input_solid_winding) {
        const bool inside = wmtk::utils::winding_number_inside(
            m_input_solid_winding->winding_number(p.transpose()));
        if (inside != (m_offset_params.direction(0) == Parameters::Offset::Direction::In))
            return 0.;
    }
    if (m_construction_curve_bvh)
        return std::min(
            m_construction_surface_bvh->dist(p),
            m_construction_curve_scale * m_construction_curve_bvh->dist(p));
    if (m_mixed_construction_bvh) return m_mixed_construction_bvh->dist(p);
    return std::sqrt(m_input_complex_envelope->squared_distance(p));
}

void TopoOffsetTetMesh::init_band_exact()
{
    // EXPERIMENTAL_band_volume_rule "exact" (or "front_flux"): the exact integral's structure,
    // beside the offset field. It also gives the settle loop's max test its exact max of d over a
    // front face (ExactBandIntegral::max_distance()). DEBUG_output builds it too, for the debug
    // frames' band_gap_bars (gather_vtu_frame()), without the value table; nothing else reads it
    // unless one of the other conditions holds.
    const bool exact_rule = m_offset_params.band_volume_rule == "exact" ||
                            m_offset_params.band_volume_rule == "front_flux" ||
                            m_offset_params.band_volume_rule == "exact_swept";
    // EXPERIMENTAL_band_volume_rule "surface" with EXPERIMENTAL_label_cleanup: the clean-up
    // reads d through the integral's searches (distance(), distance_bound()), nothing else.
    const bool surface_cleanup =
        m_offset_params.band_volume_rule == "surface" && m_offset_params.label_cleanup != "off";
    // label_growth: growth's splits and flips read d through the integral's searches
    // (growth_splits(), label_cleanup() under FlipSide::Corners); with it on by default
    // (2026-11-25), a run under "corner_bound" threw at growth's first flip pass.
    if (exact_rule || surface_cleanup || m_offset_params.label_growth ||
        (m_offset_params.settle_refinement && m_offset_params.settle_mark == "max") ||
        m_offset_params.debug_output) {
        // The band is on the offset side of the input only (ExactBandIntegral's class
        // doc). A face's side is its orient3d against the solid it bounds (m_phi_F_inner,
        // positive: the row's normal points out of the solid): an Out entry's label-1 cells,
        // with the band outside them (sigma +1), or an In entry's selection, whose boundary is
        // its complex, with the band inside it (sigma -1); Both: no side. The oriented volume
        // of the boundary must come out positive; it is logged, and a warning if not.
        // MEASURED (Geneva base, offset_in, 2026-10-13): when offset_in's complex was every
        // cell outside the selection, sigma -1 was read against those cells, so the clip kept
        // the far side: the band term at construction was 0 against -7.5046 unclipped (41988
        // band cells, volume 8.55). Since 2026-11 the faces of an In entry are oriented against
        // the selection itself, and sigma -1 keeps its inside.
        // A complex of segments and points bounds no solid (an In entry without cells is
        // dropped): no side, the band all around it.
        const auto sigma_of = [&](const size_t k) {
            const Parameters::Offset::Direction d = m_offset_params.direction(k);
            if (d == Parameters::Offset::Direction::Out) return 1;
            return d == Parameters::Offset::Direction::In ? -1 : 0;
        };
        const bool curves = m_phi_F.rows() == 0;
        const int sigma = curves ? 0 : sigma_of(0);
        if (curves) {
            logger().info(
                "\tExact band integral: {} segments and {} points, no offset side",
                m_phi_E.rows(),
                m_phi_P.size());
        } else {
            double vol6 = 0.;
            for (int f = 0; f < m_phi_F.rows(); ++f) {
                const Vector3d a = m_phi_V.row(m_phi_F(f, 0)).head<3>().transpose();
                const Vector3d b = m_phi_V.row(m_phi_F(f, 1)).head<3>().transpose();
                const Vector3d c = m_phi_V.row(m_phi_F(f, 2)).head<3>().transpose();
                vol6 += double(m_phi_F_inner[size_t(f)]) * a.dot(b.cross(c));
            }
            logger().log(
                vol6 > 0. ? spdlog::level::info : spdlog::level::warn,
                "\tExact band integral: offset side {} (sigma {}), the solid's boundary "
                "oriented by it encloses volume {}",
                sigma > 0 ? "outside the solid" : (sigma < 0 ? "inside the solid" : "none"),
                sigma,
                vol6 / 6.);
        }
        // The value table (ExactBandIntegral::value()) for the band term and the swept
        // changes (EXACT SWEPT CHANGE), which read cells again; twice the constructed
        // mesh's tets, so that its live band cells seldom share a slot. Its box queries are
        // m_input_complex_envelope's, built from the same rows of m_phi_F, or of m_phi_E and
        // m_phi_P.
        const size_t value_slots = exact_rule ? 2 * tet_capacity() : 0;
        auto eb = std::make_shared<ExactBandIntegral>(
            m_phi_V,
            m_phi_F,
            curves ? m_phi_E : MatrixXi(0, 2),
            curves ? m_phi_P : std::vector<int>(),
            m_phi_F_inner,
            sigma,
            value_slots,
            m_input_complex_envelope);
        // "front_flux" and "exact": where bisectors within reach of the input can be, from
        // the input alone (ExactBandIntegral::prepare_front_flux()). The front form reads
        // it, and both rules' band term that cancels (tet_energy()).
        if (exact_rule) {
            const auto t0 = std::chrono::steady_clock::now();
            eb->prepare_front_flux(m_offset_params.target_distance);
            logger().info(
                "\t{}: {} region overlaps within reach {} of the input can hold "
                "bisectors ({:.3g} s)",
                m_offset_params.band_volume_rule,
                eb->front_flux_polytopes(),
                eb->front_flux_reach(),
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        }
        m_band_exact = std::move(eb);
        // Several entries of offsets: one integral per piece, over the piece's own primitives and
        // at its own distance, which a band cell reads (band_exact_for()). Over the whole complex,
        // the band term rewards a band for taking cells near ANOTHER piece, where the distance is
        // that piece's and below its own target. MEASURED (2026-11-09, two boxes a and b 0.5
        // apart, a at 0.1, b at 0.3, 5 turns): b's band reached around a, its front vertices up
        // to 1.05 from b and 0.12 from a.
        m_region_band_exact.clear();
        if (m_offset_params.offsets.size() > 1) {
            for (size_t r = 0; r < m_region_envelopes.size(); ++r) {
                // The rows init_region_potentials() built the piece's envelope from, in its order
                // (the integral's primitive i is the envelope's): a row of unknown piece goes to
                // every piece.
                const auto mine = [&](const int64_t region) {
                    return region < 0 || region == int64_t(r);
                };
                std::vector<int> frows, erows, prows;
                for (int i = 0; i < m_phi_F.rows(); ++i)
                    if (mine(m_phi_face_region[size_t(i)])) frows.push_back(i);
                for (int i = 0; i < m_phi_E.rows(); ++i)
                    if (mine(m_phi_seg_region[size_t(i)])) erows.push_back(i);
                for (size_t i = 0; i < m_phi_P.size(); ++i)
                    if (mine(m_phi_point_region[i])) prows.push_back(int(i));
                const bool piece_curves = frows.empty();
                MatrixXi F_r(frows.size(), 3), E_r(piece_curves ? erows.size() : 0, 2);
                std::vector<int8_t> inner_r;
                for (size_t i = 0; i < frows.size(); ++i) {
                    F_r.row(int(i)) = m_phi_F.row(frows[i]);
                    inner_r.push_back(m_phi_F_inner[size_t(frows[i])]);
                }
                std::vector<int> P_r;
                if (piece_curves) {
                    for (size_t i = 0; i < erows.size(); ++i)
                        E_r.row(int(i)) = m_phi_E.row(erows[i]);
                    for (const int i : prows) P_r.push_back(m_phi_P[size_t(i)]);
                }
                const int sigma_r = piece_curves || r >= m_region_offset.size()
                                        ? 0
                                        : sigma_of(size_t(m_region_offset[r]));
                auto er = std::make_shared<ExactBandIntegral>(
                    m_phi_V,
                    F_r,
                    E_r,
                    P_r,
                    inner_r,
                    sigma_r,
                    value_slots,
                    m_region_envelopes[r]);
                if (exact_rule) er->prepare_front_flux(region_delta(int(r)));
                m_region_band_exact.push_back(std::move(er));
            }
        }
    }
}

void TopoOffsetTetMesh::init_offset_potential()
{
    if (m_phi_V.rows() == 0 || !m_input_complex_envelope) {
        log_and_throw_error("init_offset_potential() called before init_input_complex_bvh()");
    }
    // Which field defines the offset; see OffsetPotential.hpp and the offset_field parameter.
    // Both are built from the same extraction (m_phi_V/E/F/P), so whichever is chosen measures
    // the same geometry the diagnostics do.
    if (m_offset_params.offset_field == "euclidean") {
        // On m_input_complex_envelope, built by init_input_complex_bvh().
        if (m_phi_F.rows() > 0) {
            logger().info(
                "\tOffset field: EUCLIDEAN (exact distance), level d = {}, {} triangles",
                m_offset_params.target_distance,
                m_phi_F.rows());
        } else {
            logger().info(
                "\tOffset field: EUCLIDEAN (exact distance), level d = {}, {} segments and {} "
                "points (no triangles in the input complex)",
                m_offset_params.target_distance,
                m_phi_E.rows(),
                m_phi_P.size());
        }
        m_offset_potential = std::make_shared<EuclideanOffsetPotential3D>(
            m_input_complex_envelope,
            m_offset_params.target_distance);
        init_region_potentials(m_offset_params.target_distance, 0.);
        // The convex pieces of d, which the energy's band term takes its min over (see
        // band_cell_term()) or integrates (ExactBandIntegral), are m_input_complex_envelope's
        // primitives: the input's triangles, or its segments and points (a curve offset's input;
        // a point the degenerate segment (i, i), euclidean_query_envelope()). One kind:
        // init_input_complex_bvh() refuses a complex of both. A segment that is an edge of a
        // triangle adds nothing to d, so a triangle complex's m_phi_E is not among them. Until
        // 2026-11 a complex without triangles was refused here: the exact integral took
        // triangles only.
        // The band term reads one distance, to the whole input, every connected piece at once
        // (until 2026-11 refused for more than one piece unless TESTING_allow_mult_comp).
        if (m_n_regions > 1) {
            logger().info(
                "\tThe input complex has {} connected pieces; the energy's band term reads the "
                "distance to all of them at once",
                m_n_regions);
        }
        init_band_exact();
        return;
    }

    // dhat is sized to the offset it has to hold, not to target_distance alone: construction
    // places the offset at the input tetrahedralization's own cell boundaries. The floor keeps
    // the configured factor authoritative whenever construction was good. As in 2D.
    const double delta = m_offset_params.target_distance;
    const double reach = max_band_vertex_distance();
    const double dhat = std::max(m_offset_params.offset_dhat_factor * delta, 2. * reach);
    const double effective_factor = dhat / delta;
    if (reach > 0.) {
        logger().info(
            "\tdhat sized from the constructed offset: furthest offset vertex {:.6g} = {:.4g}x "
            "delta, so dhat = max({}x delta, 2x that) = {:.6g} = {:.4g}x delta",
            reach,
            reach / delta,
            m_offset_params.offset_dhat_factor,
            dhat,
            effective_factor);
    }
    m_offset_potential = std::make_shared<SmoothOffsetPotential3D>(
        m_phi_V,
        m_phi_E,
        m_phi_F,
        m_phi_P,
        delta,
        effective_factor);
    init_region_potentials(delta, effective_factor);
}

void TopoOffsetTetMesh::init_region_potentials(const double delta, const double effective_factor)
{
    // See m_region_potentials. A connected input complex is one region, and that region's field
    // is the union field itself -- nothing to build.
    m_region_potentials.clear();
    m_region_envelopes.clear();
    // Several entries of offsets: one field per piece at its entry's target distance, one piece
    // included (region_delta(); delta, the run's, is the smallest entry's).
    if (m_n_regions <= 1 && m_offset_params.offsets.size() <= 1) {
        assign_band_regions();
        return;
    }
    const bool euclidean = m_offset_params.offset_field == "euclidean";
    for (size_t r = 0; r < size_t(m_n_regions); ++r) {
        // A primitive whose region is unknown (-1) is given to every field, conservatively.
        std::vector<int> erows, frows, pidx;
        for (int i = 0; i < m_phi_E.rows(); ++i) {
            if (m_phi_seg_region[size_t(i)] < 0 || m_phi_seg_region[size_t(i)] == int64_t(r))
                erows.push_back(i);
        }
        for (int i = 0; i < m_phi_F.rows(); ++i) {
            if (m_phi_face_region[size_t(i)] < 0 || m_phi_face_region[size_t(i)] == int64_t(r))
                frows.push_back(i);
        }
        for (size_t i = 0; i < m_phi_P.size(); ++i) {
            if (m_phi_point_region[i] < 0 || m_phi_point_region[i] == int64_t(r))
                pidx.push_back(int(i));
        }
        MatrixXi E_r(erows.size(), 2);
        for (size_t i = 0; i < erows.size(); ++i) E_r.row(i) = m_phi_E.row(erows[i]);
        MatrixXi F_r(frows.size(), 3);
        for (size_t i = 0; i < frows.size(); ++i) F_r.row(i) = m_phi_F.row(frows[i]);
        std::vector<int> P_r;
        for (const int i : pidx) P_r.push_back(m_phi_P[size_t(i)]);
        // The piece's own envelope, over its boundary primitives: what assign_band_regions() reads
        // a seed's piece off, and the piece's euclidean field's engine (eps as
        // m_input_complex_envelope's).
        const double delta_r = m_offset_params.offsets.size() > 1 ? region_delta(int(r)) : delta;
        m_region_envelopes.push_back(
            euclidean_query_envelope(m_phi_V, E_r, F_r, P_r, euclidean ? delta_r : 0.));
        if (euclidean) {
            m_region_potentials.push_back(
                std::make_shared<EuclideanOffsetPotential3D>(m_region_envelopes.back(), delta_r));
        } else {
            m_region_potentials.push_back(
                std::make_shared<
                    SmoothOffsetPotential3D>(m_phi_V, E_r, F_r, P_r, delta_r, effective_factor));
        }
        logger().info(
            "\tOffset field for region {} (one connected piece of the input complex): {} "
            "segments, {} faces, {} points, level {} -- the band grown from this piece is placed "
            "on this field alone",
            r,
            E_r.rows(),
            F_r.rows(),
            P_r.size(),
            delta_r);
    }
    assign_band_regions();
}

size_t TopoOffsetTetMesh::flood_fill()
{
    size_t current_id = 0;
    auto verts = get_vertices();
    std::map<size_t, bool> visited_verts;

    for (const Tuple& v : verts) {
        size_t v_id = v.vid(*this);
        if (m_vertex_extra[v_id].label == 0) continue; // vertex not in complex
        if (visited_verts.find(v_id) != visited_verts.end()) continue; // vertex already visited

        visited_verts[v_id] = true;
        std::queue<size_t> bfs_queue;

        // initial propagation
        auto onering_verts = connected_components_helper(v_id);
        for (const size_t& other_v_id : onering_verts) {
            if (visited_verts.find(other_v_id) == visited_verts.end()) { // other vertex not visited
                bfs_queue.push(other_v_id);
            }
        }

        while (!bfs_queue.empty()) {
            size_t curr_vid = bfs_queue.front();
            bfs_queue.pop();
            if (visited_verts.find(curr_vid) != visited_verts.end()) continue; // already visited
            visited_verts[curr_vid] = true;

            // propagate
            auto onering_verts_tmp = connected_components_helper(curr_vid);
            for (const size_t& other_v_id : onering_verts_tmp) {
                if (visited_verts.find(other_v_id) == visited_verts.end()) {
                    bfs_queue.push(other_v_id);
                }
            }
        }
        current_id++;
    }

    return current_id;
}

bool TopoOffsetTetMesh::is_order_2_edge(const std::array<size_t, 2>& e) const
{
    return get_order_of_edge(e) == 2;
}

bool TopoOffsetTetMesh::is_order_2_edge(const Tuple& e) const
{
    size_t v1 = e.vid(*this);
    size_t v2 = e.switch_vertex(*this).vid(*this);
    return is_order_2_edge({{v1, v2}});
}

size_t TopoOffsetTetMesh::get_order_of_vertex(const size_t vid) const
{
    return m_vertex_attribute.at(vid).m_order;
}

void TopoOffsetTetMesh::init_vertex_order()
{
    std::array<size_t, 4> count{{0, 0, 0, 0}};

    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        const size_t order = compute_vertex_order(vid);
        m_vertex_attribute[vid].m_order = order;
        count[order]++;
    }

    logger().info("Vertex order count (0,1,2,3): {}", count);
}

double TopoOffsetTetMesh::max_band_vertex_distance() const
{
    // How far the offset surface ended up from the input complex, as a length: the distance to
    // the complex itself, 0 inside its solid (input_complex_distance()). Exact: dhat selects the
    // level c, so an overestimate changes which surface the run solves for. Returns 0 when there
    // is no offset surface yet.
    std::vector<bool> on_band(vert_capacity(), false);
    for (const Tuple& f : get_faces()) {
        if (!face_is_offset_surface_live(f)) continue;
        for (const size_t vid : get_face_vids(f)) on_band[vid] = true;
    }
    double worst = 0.;
    for (size_t vid = 0; vid < vert_capacity(); ++vid) {
        if (!on_band[vid]) continue;
        if (!m_vertex_attribute[vid].m_is_rounded) continue;
        worst = std::max(worst, input_complex_distance(m_vertex_attribute[vid].m_posf));
    }
    return worst;
}

void TopoOffsetTetMesh::construct_offset(const std::filesystem::path& output_file)
{
    // make embedding simplicial (split components per Alg 1)
    logger().info("Creating simplicial embedding...");
    m_edge_split_mode = EdgeSplitMode::Midpoint;
    if (!is_simplicially_embedded()) { // internally prints to console
        simplicial_embedding();
        bool dummy = is_simplicially_embedded(); // internally prints to console
    }
    consolidate_mesh();
    if (stage_frames()) { // intermediate output
        write_debug_frame("simplicial_embedding");
    }

    // THE envelope, once: the complex is labelled and embedded, and nothing has moved yet.
    build_envelopes();
    hold_curves_and_points();
    // The held surfaces' patches, from the input's faces and tags, before the repulsion moves a
    // vertex and the march retags (check_held_patches_reachable(), which only an optimized run
    // asks).
    if (m_offset_params.optimize_offset) record_held_patches();


    // repulsion_smoothing_passes: push the marched edges' outer ends out before the march.
    repulsion_smoothing();


    // initialize offset
    logger().info("Initializing offset...");
    // marching_tets() chooses the placement itself (construction_mode) and leaves the split mode
    // at Midpoint.
    marching_tets();

    m_edge_split_mode = EdgeSplitMode::Midpoint;
    consolidate_mesh();
    if (stage_frames()) { // intermediate output
        write_debug_frame("marching");
    }

    // Must stay outside the branch above and unconditional: consolidating renumbers, which
    // changes the order later passes enumerate operations in, which changes the run.
    consolidate_mesh();
    set_offset_tet_tags();
    // The band's cells carry its tags now: a region boundary it covered no longer bounds anything.
    untrack_covered_boundaries();
    consolidate_mesh();
    if (stage_frames()) { // intermediate output
        write_debug_frame("offset_tagged");
    }

    // The feature curves keep the tags hold_curves_and_points() gave them before the march, and
    // their edges stay in their tubes: the march splits an edge where it crosses the level set,
    // its halves inheriting its tags (marching_split_edge_after()), its new vertex on it. Checked
    // rather than assumed.
    {
        const InputCurveCounts c = input_curve_counts();
        if (c.outside > 0 || c.complex_untagged > 0) {
            log_and_throw_error(
                "construct_offset: of the {} feature-tagged edges {} left their tube, and {} of "
                "the input complex's {} edges lost their feature tag, in the construction",
                c.tagged,
                c.outside,
                c.complex_untagged,
                c.complex);
        }
    }

    assert(ambient_assert());
}

namespace {

/// The input complex as the shared simplicial embedding sees it: the simplices labelled nonzero --
/// the union of the entries' complexes (label_input_complex()), so the mesh is embedded with
/// respect to an Out entry's whole selection and an In or Both entry's boundary. A cell of an In
/// selection whose four corners are on its boundary (a part one cell thick) gets a vertex off it,
/// so the march has an edge into it; an Out solid is split nowhere inside, so an Out offset's
/// output is the one from before 2026-11 (Spencer's rule, 2026-11-18: the spec embeds with
/// respect to every entry's boundary, which split Out solids inside, e.g. a cube's diagonal).
wmtk::utils::TetComplex labelled_complex(const TopoOffsetTetMesh& m)
{
    return {
        [&m](const size_t v) { return m.m_vertex_extra[v].label != 0; },
        [&m](const TetMesh::Tuple& e) { return m.m_edge_attribute[e.eid(m)].label != 0; },
        [&m](const TetMesh::Tuple& f) { return m.m_face_extra[f.fid(m)].label != 0; },
        [&m](const TetMesh::Tuple& t) { return m.m_tet_attribute[t.tid(m)].label != 0; }};
}

} // namespace

bool TopoOffsetTetMesh::is_simplicially_embedded() const
{
    const size_t bad_tets = wmtk::utils::count_embedding_violations(*this, labelled_complex(*this));
    if (bad_tets == 0) {
        logger().info("\tInput complex/offset simplicially embedded: TRUE");
        return true;
    } else {
        logger().info(
            "\tInput complex/offset simplicially embedded: FALSE ({} bad tets)",
            bad_tets);
        return false;
    }
}

bool TopoOffsetTetMesh::tet_is_simp_emb(const Tuple& t) const
{
    return wmtk::utils::cell_keeps_embedding(*this, labelled_complex(*this), t);
}

void TopoOffsetTetMesh::simplicial_embedding()
{
    // the shared embedding (wmtk/utils/SimplicialEmbedding.hpp) with respect to the labelled
    // complex (labelled_complex()): tets outside the complex whose faces are all in it, then faces
    // whose edges are, then edges whose vertices are; the split hooks give the new simplices the
    // label of the simplex split, 0
    const wmtk::utils::SimplicialEmbeddingStats stats =
        wmtk::utils::simplicial_embedding(*this, labelled_complex(*this));
    if (stats.refused > 0) {
        log_and_throw_error("{} splits failed! (simplicial_embedding)", stats.refused);
    }
    logger().info("\tTets split: {}", stats.tets_split);
    logger().info("\tFaces split: {}", stats.faces_split);
    logger().info("\tEdges split: {}", stats.edges_split);
}

void TopoOffsetTetMesh::relabel_input_complex()
{
    // label_input_complex() only ever sets labels to 1; every label goes back to 0 first, so a
    // simplex an operation moved out of the complex is not left marked.
    for (const Tuple& v : get_vertices()) m_vertex_extra[v.vid(*this)].label = 0;
    for (const Tuple& e : get_edges()) m_edge_attribute[e.eid(*this)].label = 0;
    for (const Tuple& f : get_faces()) m_face_extra[f.fid(*this)].label = 0;
    for (const Tuple& t : get_tets()) m_tet_attribute[t.tid(*this)].label = 0;
    label_input_complex();
}

void TopoOffsetTetMesh::repulsion_smoothing()
{
    // The march traces every marched edge to target_distance only if every outer end is farther
    // than it (the maximum marchable distance, see marching_tets()); otherwise it falls back to
    // half that distance and the loop has to carry the front out. These passes push the outer
    // ends out first, under the per-tet energy (tet_energy()): its AMIPS term plus, for each
    // corner v of the cell that is an outer end within it (repulsion_cell_term()), O(v) =
    // (max(0, 2 delta - d(v)) / front_conv)^2 -- one-sided, so an outer end already beyond
    // 2 delta is left to AMIPS, and 2 delta so that the march at delta splits each edge with room
    // to spare (the fallback's "half the maximum marchable distance" run backwards). The smoother
    // minimises its sum over a vertex's ring, and the vetoes and the rounds' collapses and swaps
    // compare its sum over the cells they change, as in the loop. An outer end that an envelope
    // holds carries no term. First up to
    // repulsion_smoothing_passes smoothing passes, then up to repulsion_rounds rounds of the
    // loop's operations (see below); both stop once every outer end is beyond delta + front_conv,
    // outside the tolerance band.
    const int n_passes = m_offset_params.repulsion_smoothing_passes;
    const int n_rounds = m_offset_params.repulsion_rounds;
    if (n_passes <= 0 && n_rounds <= 0) return;
    if (m_offset_params.offsets.size() > 1) {
        log_and_throw_error(
            "repulsion_smoothing_passes / repulsion_rounds: one offset only for now -- the passes "
            "push the outer ends to 2 x one target_distance from one complex, and {} offsets have "
            "one each",
            m_offset_params.offsets.size());
    }
    const double delta = m_offset_params.target_distance;
    const double stop = delta + m_offset_params.front_conv;

    // The outer ends exactly as marching_tets() picks its edges: the two ends differ in "label
    // 0". Recomputed at every report: the rounds' operations change the set. n_held: those an
    // envelope holds, which is_repulsion_vertex() leaves to TetWild's rule.
    std::vector<size_t> outer;
    size_t n_held = 0;
    const auto collect_outer = [&]() {
        outer.clear();
        n_held = 0;
        std::vector<char> seen(vert_capacity(), 0);
        for (const Tuple& e : get_edges()) {
            const size_t v1 = e.vid(*this);
            const size_t v2 = e.switch_vertex(*this).vid(*this);
            if (!is_marched_edge(v1, v2)) continue;
            const size_t v_out = m_vertex_extra[v1].label == 0 ? v1 : v2;
            if (!seen[v_out]) {
                seen[v_out] = 1;
                outer.push_back(v_out);
                if (vertex_is_held(v_out)) ++n_held;
            }
        }
    };
    collect_outer();
    if (outer.empty()) {
        logger().info("\t[repulsion] no edge to march, no pass");
        return;
    }
    // The march's own distance (m_input_complex_envelope), at level 2 delta. Non-null switches
    // the repulsion on (is_repulsion_vertex()).
    m_repulsion_potential =
        std::make_shared<EuclideanOffsetPotential3D>(m_input_complex_envelope, 2. * delta);
    m_repulsion_term = std::make_shared<OffsetEnergy3D>(
        m_repulsion_potential,
        4. * offset_term_weight(),
        true,
        true,
        /*one_sided=*/true);

    // Logs the state and says whether every outer end is beyond delta + front_conv. AMIPS is
    // the cube root of the stored AMIPS^3.
    const auto report = [&](const std::string& when) {
        collect_outer();
        double d_min = std::numeric_limits<double>::infinity();
        size_t n_stop = 0, n_delta = 0, n_2delta = 0;
        double ring_max = 0.;
        for (const size_t v : outer) {
            const double d = input_complex_distance(m_vertex_attribute[v].m_posf);
            d_min = std::min(d_min, d);
            if (d <= stop) ++n_stop;
            if (d <= delta) ++n_delta;
            if (d < 2. * delta) ++n_2delta;
            for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
                ring_max = std::max(ring_max, get_quality(tuple_from_tet(tid)));
            }
        }
        double mesh_max = 0.;
        for (const Tuple& t : get_tets()) mesh_max = std::max(mesh_max, get_quality(t));
        logger().info(
            "\t[repulsion] {}: maximum marchable distance {:.6g} ({:.4g}x target_distance) | "
            "outer ends {} ({} held by an envelope): within delta + front_conv {}, within delta "
            "{}, below 2 delta {} | max AMIPS around them {:.6g}, whole mesh {:.6g}",
            when,
            d_min,
            d_min / delta,
            outer.size(),
            n_held,
            n_stop,
            n_delta,
            n_2delta,
            std::cbrt(ring_max),
            std::cbrt(mesh_max));
        return n_stop == 0;
    };
    const auto log_newton = [&](const std::string& what) {
        const size_t refused = m_repulsion_embed_refused.exchange(0);
        logger().info(
            "\t[repulsion] {}: newton, repulsion: {} | veto: fired {} of {}{}",
            what,
            m_newton_repulsion.to_string(),
            m_repulsion_veto_fired.exchange(0),
            m_repulsion_veto_asked.exchange(0),
            n_rounds > 0
                ? fmt::format(" | operations refused for breaking the embedding: {}", refused)
                : std::string());
        m_newton_repulsion.reset();
    };

    logger().info(
        "\t[repulsion] {} repulsion vertices pushed toward 2 x target_distance = {:.6g}; the "
        "passes stop once every outer end is beyond target_distance + front_conv = {:.6g}, at "
        "most {} pass(es)",
        outer.size() - n_held,
        2. * delta,
        stop,
        n_passes);
    bool done = report("before");
    // The engine's per-pass frames are the loop's numbered series; these passes write their own.
    // m_params and m_offset_params are one object, so the flag is read before it is switched off.
    const bool frames = stage_frames();
    m_params.debug_output = false;
    int k = 0;
    while (!done && k < n_passes) {
        ++k;
        smooth_all_vertices(1);
        log_newton(fmt::format("pass {}", k));
        done = report(fmt::format("after pass {}", k));
        if (frames) write_debug_frame(fmt::format("repulsion_{}", k));
    }
    if (n_passes > 0) {
        if (done) {
            logger().info(
                "\t[repulsion] every outer end is beyond target_distance + front_conv after {} "
                "pass(es)",
                k);
        } else {
            logger().info(
                "\t[repulsion] {} pass(es), the cap: some outer end is still within "
                "target_distance + front_conv",
                k);
        }
    }

    // repulsion_rounds: the loop's turn -- split, collapse and swap, each followed by its
    // smoothing passes (interleaved_smoothing, as optimize_offset_loop() shapes it) -- with no
    // refinement (the sizing field is never lowered, so
    // every operation aims at the base edge length) and no split of a marched edge
    // (split_edge_before()): its midpoint would be a new outer end nearer the input. The
    // repulsion vertices follow every operation, since is_repulsion_vertex() asks the mesh.
    int r = 0;
    if (!done && n_rounds > 0) {
        // simplex_in_input_complex() reads the complex off the cells: exact when it is a body's
        // cells (Out) or that body's boundary (In), read off the cells' tags.
        if (!m_singlebody || is_sheet_tag(m_single_tag) || m_offset_has_cells.size() != 1 ||
            !m_offset_has_cells[0] ||
            m_offset_params.direction(0) == Parameters::Offset::Direction::Both) {
            log_and_throw_error(
                "repulsion_rounds: supported for a single tet tag offset inward or outward only "
                "(not a surface group, a curve, an expression, or direction 'both')");
        }
        m_edge_split_mode = EdgeSplitMode::Optimization;
        init_vertex_order(); // the collapse rules read it; optimize_offset() recomputes it
        compute_vertex_partition_morton();
        const bool interleaved = m_params.interleaved_smoothing;
        const int ks = std::max(
            1,
            interleaved ? m_params.interleaved_smoothing_passes : m_params.num_smoothing_passes);
        const std::vector<std::array<int, 4>> groups =
            interleaved
                ? std::vector<std::array<int, 4>>{{{1, 0, 0, ks}}, {{0, 1, 0, ks}}, {{0, 0, 1, ks}}}
                : std::vector<std::array<int, 4>>{{{1, 1, 1, ks}}};
        logger().info(
            "\t[repulsion] up to {} round(s): split, collapse, swap{}; no refinement, no "
            "marched-edge split",
            n_rounds,
            interleaved ? fmt::format(", each followed by {} smoothing pass(es)", ks)
                        : fmt::format(" back to back, then {} smoothing pass(es)", ks));
        op_accounting_reset(); // the [ops accounting] lines below are per round
        swap_counters_reset();
        while (!done && r < n_rounds) {
            ++r;
            for (const auto& g : groups) {
                // The operations, then the labels from the tags, then the smoothing: the loop's
                // operations carry the tets' tags and labels but not the construction labels of
                // vertices, edges and faces, which say what the input complex is and so which
                // vertices the smoothing pushes.
                local_operations({{g[0], g[1], g[2], 0}});
                relabel_input_complex();
                // A collapse or a swap may have joined two complex vertices by an edge off the
                // complex. The march needs the complex simplicially embedded, so it is embedded
                // here, before the smoothing: the embedding's midpoints are new outer ends, and
                // the smoothing and the stop test must see the mesh the march will get. (Measured
                // without this, on the cylinder inward at 1e-1: one round left a single outer end
                // at 1.37 delta, the embedding after the rounds then split 249 tets' chords and
                // the march fell back to 0.027 delta.)
                if (!is_simplicially_embedded()) {
                    m_edge_split_mode = EdgeSplitMode::Midpoint;
                    simplicial_embedding();
                    bool dummy = is_simplicially_embedded();
                    m_edge_split_mode = EdgeSplitMode::Optimization;
                    init_vertex_order();
                    compute_vertex_partition_morton();
                }
                local_operations({{0, 0, 0, g[3]}});
            }
            // How every split, collapse and swap of the round ended, as the loop logs it per turn.
            // The embedding guard's refusals (repulsion_embedding_kept()) have no reason name in
            // the engine's counters, so these lines count them as unexplained; the guard's own
            // count is in the newton line below. Logged at info for that reason.
            logger().info("\t[repulsion] round {} [swap reject]: {}", r, swap_reject_report());
            swap_counters_reset();
            for (const OpKind k :
                 {OpKind::split,
                  OpKind::collapse,
                  OpKind::swap_32,
                  OpKind::swap_44,
                  OpKind::swap_56,
                  OpKind::swap_face}) {
                logger().info(
                    "\t[repulsion] round {} [ops accounting] {}",
                    r,
                    op_accounting_report(k));
            }
            op_accounting_reset();
            log_newton(fmt::format("round {}", r));
            done = report(fmt::format("after round {}", r));
            if (frames) write_debug_frame(fmt::format("repulsion_round_{}", r));
        }
        // Every group above leaves the complex embedded and smoothing changes no topology, so
        // this finds nothing; it stays as the guard the march relies on.
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        if (!is_simplicially_embedded()) {
            logger().warn(
                "\t[repulsion] the complex is not simplicially embedded after the rounds; "
                "embedding it before the march");
            simplicial_embedding();
            bool dummy = is_simplicially_embedded();
        }
        consolidate_mesh();
        if (done) {
            logger().info(
                "\t[repulsion] every outer end is beyond target_distance + front_conv after {} "
                "round(s)",
                r);
        } else {
            logger().info(
                "\t[repulsion] {} round(s), the cap: some outer end is still within "
                "target_distance + front_conv",
                r);
        }
    }
    m_params.debug_output = frames;
    m_repulsion_potential.reset();
    m_repulsion_term.reset();
}

bool TopoOffsetTetMesh::simplex_in_input_complex(const std::vector<size_t>& c) const
{
    // Out: in a cell of the complex (label 1, a body cell), as label_input_complex() labels them.
    // In: on the body's boundary, the complex -- between a body cell and a cell outside it, or
    // on a domain-boundary face of a body cell (the body read off the cells' tags).
    std::vector<Tuple> cells;
    if (c.size() == 2) {
        cells = get_incident_tets_for_edge(c[0], c[1]);
    } else if (c.size() == 3) {
        const auto [ft, fid] = tuple_from_face({{c[0], c[1], c[2]}});
        cells.push_back(ft);
        if (const auto o = ft.switch_tetrahedron(*this)) cells.push_back(*o);
    } else {
        return false;
    }
    for (const Tuple& t : cells) {
        if (m_tet_attribute[t.tid(*this)].label != 0) return true;
    }
    if (m_offset_params.direction(0) != Parameters::Offset::Direction::In) return false;
    bool body = false, outside = false;
    for (const Tuple& t : cells) {
        (cell_in_selection(0, t.tid(*this)) ? body : outside) = true;
    }
    if (body && outside) return true;
    for (const Tuple& t : cells) {
        const size_t tid = t.tid(*this);
        if (!cell_in_selection(0, tid)) continue;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            if (f.switch_tetrahedron(*this)) continue; // not on the domain boundary
            const auto fv = get_face_vids(f);
            bool contains = true;
            for (const size_t v : c) {
                contains = contains && std::find(fv.begin(), fv.end(), v) != fv.end();
            }
            if (contains) return true;
        }
    }
    return false;
}

bool TopoOffsetTetMesh::repulsion_embedding_kept(const std::vector<size_t>& tids) const
{
    // tet_is_simp_emb() on each cell, with the spanned simplex judged by
    // simplex_in_input_complex(): vertex and cell labels are exact during an operation pass, the
    // edge and face labels of new simplices are not.
    for (const size_t tid : tids) {
        if (m_tet_attribute[tid].label != 0) continue;
        std::vector<size_t> in;
        for (const size_t v : oriented_tet_vids(tid)) {
            if (m_vertex_extra[v].label != 0) in.push_back(v);
        }
        if (in.size() <= 1) continue;
        if (in.size() == 4 || !simplex_in_input_complex(in)) return false;
    }
    return true;
}

void TopoOffsetTetMesh::marching_tets()
{
    m_marching_root_splits = 0;
    m_marching_midpoint_splits = 0;
    m_marching_trace_steps = 0;
    m_marching_trace_steps_max = 0;
    // A protected cell (its tet tags satisfy protected_tags) is marched and taken by the band like
    // any other, and keeps the protected tags beside the band's own (set_offset_tet_tags()), as
    // in 2D (Uday, 2026-11-20). From 2026-11-05 to 2026-11-20 the march split no edge of a
    // protected cell and the band took none, so an earlier band of a chain kept its cells; with
    // a held region protected, the band then stopped at it with no thickness where the region
    // meets the input complex (double_sphere, tag_1 protected: 28 vertices on both the input and
    // the front, the non-band region touching the input along that curve).
    const auto key = [](size_t a, size_t b) {
        return std::array<size_t, 2>{{std::min(a, b), std::max(a, b)}};
    };
    // An edge out of an In entry's complex, its boundary, that leads away from its selection
    // (on_offset_side()) is on the side no band grows on: it is not marched, and no cell around
    // it joins the band. So an In band takes only the selection's cells: after the simplicial
    // embedding every cell outside the selection at a boundary vertex has a vertex off the
    // boundary, and so such an edge.
    std::set<std::array<size_t, 2>> blocked;
    size_t n_far_side = 0;
    // mark edges to split
    std::vector<simplex::Edge> e_to_split;
    auto edges = get_edges();
    for (const Tuple& e : edges) {
        size_t v1 = e.vid(*this);
        size_t v2 = e.switch_vertex(*this).vid(*this);

        // if one background and other in input/offset
        if ((m_vertex_extra[v1].label == 0) != (m_vertex_extra[v2].label == 0)) {
            if (!is_marched_edge(v1, v2)) {
                blocked.insert(key(v1, v2));
                ++n_far_side;
            } else {
                e_to_split.emplace_back(v1, v2);
            }
        }
    }
    const auto takes = [&](const size_t tid) {
        const auto vs = oriented_tet_vids(tid);
        for (int i = 0; i < 4; ++i)
            for (int j = i + 1; j < 4; ++j)
                if (blocked.count(key(vs[i], vs[j]))) return false;
        return true;
    };
    if (n_far_side > 0) {
        logger().info(
            "\t[construction] {} edges out of an inward offset's boundary lead out of its "
            "selection: not marched",
            n_far_side);
    }

    // sort edges (split longest first), should give better output mesh quality
    if (m_offset_params.sorted_marching) {
        logger().info("\tSorting edges by length...");
        sort_edges_by_length(e_to_split);
    }

    // Construction (construction_mode). The maximum marchable distance is the smallest
    // d(outer end) over the marched edges: an edge's inner end is on the complex (d = 0), so by
    // continuity the level set d = D crosses every marched edge for every D up to it, and the
    // sphere trace (edge_split_sphere_trace()) finds it. A target below it is traced to.
    // Otherwise "max_marchable_fallback" traces to half of it, where every edge holds the level
    // set with room to spare, and "midpoint_fallback" splits every marched edge at its midpoint.
    // target_distance itself is untouched: the optimization carries the surface out to it.
    // Per entry of offsets, each on its own marched edges (those out of its complex), its own
    // distance (offset_distance()) and its own target, as if it were the only one: a union of
    // entries under one maximum marchable distance would let the finest-meshed entry decide every
    // entry's fallback. With several entries each line below names its entry.
    const size_t n_off = std::max<size_t>(1, m_offset_params.offsets.size());
    const auto inner_end = [&](const simplex::Edge& e) {
        // Exactly one end carries a zero label: that is how e_to_split was built.
        const size_t va = e.vertices()[0];
        return m_vertex_extra[va].label != 0 ? va : e.vertices()[1];
    };
    std::vector<size_t> n_marched(n_off, 0);
    std::vector<double> d_max(n_off, std::numeric_limits<double>::infinity());
    for (const simplex::Edge& e : e_to_split) {
        const size_t v_in = inner_end(e);
        const size_t v_out = v_in == e.vertices()[0] ? e.vertices()[1] : e.vertices()[0];
        const size_t k = edge_entry(v_in, v_out);
        ++n_marched[k];
        d_max[k] = std::min(d_max[k], offset_distance(k, m_vertex_attribute[v_out].m_posf));
    }
    const std::string& mode = m_offset_params.construction_mode;
    m_construction_distances.assign(n_off, 0.);
    m_construction_traced.assign(n_off, true);
    std::vector<bool> reachable(n_off, false);
    for (size_t k = 0; k < n_off; ++k) {
        const std::string at = n_off > 1 ? fmt::format("offsets[{}]: ", k) : "";
        const double target = offset_target(k);
        reachable[k] = target < d_max[k];
        m_construction_distances[k] = target;
        if (n_marched[k] == 0) {
            logger().info("\t[construction] {}construction_mode {}: no edge to march", at, mode);
        } else if (reachable[k]) {
            logger().info(
                "\t[construction] {}construction_mode {}: maximum marchable distance {:.6g} over "
                "{} marched edges; target_distance {:.6g} is below it, so the march traces to the "
                "target",
                at,
                mode,
                d_max[k],
                n_marched[k],
                target);
        } else if (mode == "per_edge_target") {
            logger().info(
                "\t[construction] {}per_edge_target: tracing each edge to target_distance {}; "
                "maximum common marchable distance {}; only edges without a root fall back "
                "to their own midpoint",
                at,
                target,
                d_max[k]);
        } else if (mode == "max_marchable_fallback" && d_max[k] > 0.) {
            m_construction_distances[k] = 0.5 * d_max[k];
            logger().info(
                "\t[construction] {}construction_mode {}: maximum marchable distance {:.6g} over "
                "{} marched edges; target_distance {:.6g} is not below it, so the march traces to "
                "half of it, {:.6g} ({:.4g}x target_distance)",
                at,
                mode,
                d_max[k],
                n_marched[k],
                target,
                m_construction_distances[k],
                m_construction_distances[k] / target);
        } else {
            m_construction_traced[k] = false;
            if (mode == "max_marchable_fallback") {
                logger().warn(
                    "\t[construction] {}construction_mode {}: maximum marchable distance {} -- a "
                    "marched edge ends on the complex -- so there is nothing to trace to and every "
                    "marched edge is split at its midpoint",
                    at,
                    mode,
                    d_max[k]);
            } else {
                logger().info(
                    "\t[construction] {}construction_mode {}: maximum marchable distance {:.6g} "
                    "over {} marched edges; target_distance {:.6g} is not below it, so every "
                    "marched edge is split at its midpoint",
                    at,
                    mode,
                    d_max[k],
                    n_marched[k],
                    target);
            }
        }
        // optimize_offset false: a target the march does not trace to has no effect on the
        // result. Nothing after the march reads target_distance, so every target from the maximum
        // marchable distance up gives the same offset -- unless the repulsion passes or rounds,
        // which push the outer ends out by target_distance before the march, ran. MEASURED
        // (2026-11-06, a pipeline of two construction-only offsets at 0.05 and 0.1): bit-identical
        // results, with no word in the log but the info line above. label_growth carries the front
        // to the target after the march, so it reads target_distance (it warned on every
        // growth-alone run until 2026-11-20).
        if (!reachable[k] && mode != "per_edge_target" && n_marched[k] > 0 &&
            !m_offset_params.optimize_offset && !m_offset_params.label_growth &&
            m_offset_params.repulsion_smoothing_passes == 0 &&
            m_offset_params.repulsion_rounds == 0) {
            logger().warn(
                "\t[construction] {}optimize_offset false: target_distance {:.6g} has no effect -- "
                "it is not below the maximum marchable distance {:.6g}, and nothing after the "
                "march carries the front to it; every target_distance from {:.6g} up gives this "
                "result",
                at,
                target,
                d_max[k],
                d_max[k]);
        }
    }
    // One mode for the splits: the sphere trace if any entry traces; an entry that does not is
    // split at its midpoints all the same (split_edge_before(), m_construction_traced). The
    // run-level distance is the smallest entry's.
    bool any_traced = false, any_marched = false, any_unreachable = false;
    for (size_t k = 0; k < n_off; ++k) {
        any_traced = any_traced || m_construction_traced[k];
        any_marched = any_marched || n_marched[k] > 0;
        any_unreachable = any_unreachable || (n_marched[k] > 0 && !reachable[k]);
    }
    m_construction_distance =
        *std::min_element(m_construction_distances.begin(), m_construction_distances.end());
    m_edge_split_mode = any_traced ? EdgeSplitMode::SphereTrace : EdgeSplitMode::Midpoint;
    const double target = offset_target(0);

    // init_optimize, only when the target is not below the maximum
    // marchable distance: optimize_offset() opens with a loop without refinement. A target below
    // it is marched to and the run is the ordinary one. Several entries: when one of them is not.
    if (m_offset_params.init_optimize && any_marched) {
        const std::string which = n_off > 1 ? "an entry's " : "";
        if (any_unreachable) {
            m_init_optimize = true;
            logger().info(
                "\t[init_optimize] {}target_distance is not below the maximum marchable distance, "
                "so the loop opens with a stencil_order {} loop without refinement, then the same "
                "stencil with refinement",
                which,
                m_offset_params.stencil_order);
        } else {
            logger().info(
                "\t[init_optimize] not done: target_distance is below the maximum marchable "
                "distance; the offset is marched to the target and the loop runs with refinement "
                "as usual");
        }
    }

    // growth_mode: the loop grows the offset from the distance traced here, when that is below
    // the target (optimize_offset(): linear_growth(), smart_growth()).
    m_growth_start = 0.;
    const std::string& growth = m_offset_params.growth_mode;
    m_growth_starts.clear();
    if (growth != "none" && m_offset_params.optimize_offset && n_off > 1) {
        // Several entries: each entry grows from its own d_0 to its own target, all in one
        // schedule (linear_growth(), smart_growth()): an entry the march traced to its target
        // stays at it, and so does one it could not trace (split at its midpoints: at no single
        // distance to grow from).
        m_growth_starts.assign(n_off, 0.);
        bool grows = false;
        for (size_t k = 0; k < n_off; ++k) {
            const double target_k = offset_target(k);
            const bool from_below = n_marched[k] > 0 && !reachable[k] && m_construction_traced[k];
            m_growth_starts[k] = from_below ? m_construction_distances[k] : target_k;
            grows = grows || from_below;
            if (n_marched[k] > 0 && !reachable[k] && !m_construction_traced[k]) {
                logger().warn(
                    "\t[growth] offsets[{}]: every marched edge is split at its midpoint, so its "
                    "front is at no single distance to grow from; it is held at its "
                    "target_distance {:.6g}",
                    k,
                    target_k);
            }
            logger().info(
                "\t[growth] offsets[{}]: from {:.6g} to its target_distance {:.6g}{}",
                k,
                m_growth_starts[k],
                target_k,
                from_below ? "" : " (no growth: it starts at its target)");
        }
        if (grows) {
            m_growth_start = *std::min_element(m_growth_starts.begin(), m_growth_starts.end());
        } else {
            m_growth_starts.clear();
            logger().info(
                "\t[growth] not done: every entry starts at its target; the loop runs as usual");
        }
    } else if (growth != "none" && m_offset_params.optimize_offset) {
        // "linear" (and "individual_op_reject", one step of it) keeps the log tag of its
        // EXPERIMENTAL_incremental_growth days.
        const bool stepped = growth == "linear" || growth == "individual_op_reject";
        const std::string tag = stepped ? "incremental growth" : "smart growth";
        if (e_to_split.empty()) {
            logger().info(
                "\t[{}] not done: no edge to march; the loop runs at target_distance as usual",
                tag);
        } else if (reachable[0]) {
            logger().info(
                "\t[{}] not done: the march traces to target_distance itself; the loop runs at it "
                "as usual",
                tag);
        } else if (m_edge_split_mode != EdgeSplitMode::SphereTrace) {
            logger().warn(
                "\t[{}] not done: every marched edge is split at its midpoint, so the front is at "
                "no single distance to grow from; the loop runs at target_distance as usual",
                tag);
        } else if (stepped) {
            m_growth_start = m_construction_distance;
            const int n = growth == "linear" ? m_offset_params.linear_growth_steps : 1;
            logger().info(
                "\t[incremental growth] {} loops: at the traced distance {:.6g} first, then in {} "
                "step(s) of {:.6g} to target_distance {:.6g}, each to convergence{}",
                n + 1,
                m_growth_start,
                n,
                (target - m_growth_start) / double(n),
                target,
                growth == "individual_op_reject"
                    ? " (growth_mode individual_op_reject: collapses, offset-surface flips and "
                      "smoothing moves that raise the folded offset faces are refused)"
                    : "");
        } else {
            m_growth_start = m_construction_distance;
            logger().info(
                "\t[smart growth] the loop at the traced distance {:.6g} first (up to max_rounds "
                "{} turns), then attempts toward target_distance {:.6g} of up to "
                "smart_growth_attempts {} turns each, halving the step after each failure (up to "
                "smart_growth_max_fails {} per converged distance)",
                m_growth_start,
                m_offset_params.max_rounds,
                target,
                m_offset_params.smart_growth_attempts,
                m_offset_params.smart_growth_max_fails);
        }
    }

    // actually split edges
    std::vector<Tuple> garbage;
    std::vector<size_t> frontier_verts; // one ring of these verts are in offset
    for (const simplex::Edge& e : e_to_split) {
        // determine which vertex in input/offset
        size_t v_in = e.vertices()[0];
        if (m_vertex_extra[v_in].label == 0) {
            v_in = e.vertices()[1];
        }

        // split edge
        garbage.clear();
        Tuple t = tuple_from_edge(e.vertices());
        reserve_free_slots(cell_slot_bound(t), 1); // serial: grow rather than refuse
        if (split_edge(t, garbage)) { // should never fail
            frontier_verts.push_back(v_in);
        } else {
            log_and_throw_error("edge split failed! (marching_tets)");
        }
    }
    if (m_edge_split_mode == EdgeSplitMode::SphereTrace) {
        logger().info(
            "\t[construction] sphere trace: {} of {} marched edges placed where |d(x) - D| <= {} "
            "x D (D = {}), {} at the midpoint (the trace left the edge) | trace steps: {} "
            "total, {} max, {:.1f} per edge",
            m_marching_root_splits,
            e_to_split.size(),
            m_offset_params.sphere_trace_target_rel_tol,
            n_off > 1 ? std::string("each entry's, above")
                      : fmt::format("{:.6g}", m_construction_distance),
            m_marching_midpoint_splits,
            m_marching_trace_steps,
            m_marching_trace_steps_max,
            e_to_split.empty() ? 0. : double(m_marching_trace_steps) / double(e_to_split.size()));
    } else {
        logger().info("\t[construction] {} marched edges split at the midpoint", e_to_split.size());
    }
    // The march's placement decision is its own; every later split is a midpoint one until the
    // optimization sets its own mode.
    m_edge_split_mode = EdgeSplitMode::Midpoint;

    // mark all offset tets and children. Several entries: a band cell is one entry's. Every edge
    // from a frontier vertex to the background was split above (or lies in a protected cell, or
    // leads out of an In entry's selection, and the cells around it no band takes), so a band
    // cell's vertices are its entry's complex vertices and the new split points; no cell has
    // complex vertices of two entries (the simplicial embedding split every edge between two
    // complexes) but where two In entries touch, and there each band cell is inside its own
    // entry's selection (band_cell_entry()). So two bands share no vertex off the complex.
    for (const size_t& v_id : frontier_verts) {
        auto t_ids = get_one_ring_tids_for_vertex(v_id);
        for (const size_t& t_id : t_ids) {
            if (m_tet_attribute[t_id].label == 0 && takes(t_id)) {
                m_tet_attribute[t_id].label = 2;
                // propagate to children
                for (int i = 0; i < 4; i++) {
                    size_t f_id = tuple_from_face(t_id, i).fid(*this);
                    if (m_face_extra[f_id].label != 1) {
                        m_face_extra[f_id].label = 2;
                    }
                }
                for (int i = 0; i < 6; i++) {
                    size_t e_id = tuple_from_edge(t_id, i).eid(*this);
                    if (m_edge_attribute[e_id].label != 1) {
                        m_edge_attribute[e_id].label = 2;
                    }
                }
                auto vs = oriented_tet_vids(t_id);
                for (const size_t& v_id : vs) {
                    if (m_vertex_extra[v_id].label != 1) {
                        m_vertex_extra[v_id].label = 2;
                    }
                }
            }
        }
    }
}

size_t TopoOffsetTetMesh::band_cell_entry(const size_t tid) const
{
    // See the declaration. The candidates are the entries of the cell's complex corners; an In
    // entry among them is taken only if its selection holds the cell -- by the cell's tags while
    // it still carries them (until set_offset_tet_tags()), then by the winding number of the
    // selection as captured at the centroid -- since a corner on the boundary two In entries
    // share, or one an operation has just made, does not say which side the cell is on. None:
    // any In entry whose selection holds the cell.
    if (m_offset_params.offsets.size() <= 1) return 0;
    if (const auto it = m_band_tags_entry.find(without_overlays(m_tet_attribute[tid].tag));
        it != m_band_tags_entry.end())
        return it->second;
    using Direction = Parameters::Offset::Direction;
    const auto vs = oriented_tet_vids(tid);
    std::set<size_t> candidates;
    for (const size_t v : vs) {
        if (m_vertex_extra[v].label != 1) continue;
        const auto it = m_shared_vertex_entries.find(v);
        if (it != m_shared_vertex_entries.end()) {
            candidates.insert(it->second.begin(), it->second.end());
        } else if (m_vertex_extra[v].offset >= 0) {
            candidates.insert(size_t(m_vertex_extra[v].offset));
        }
    }
    Vector3d c = Vector3d::Zero();
    for (const size_t u : vs) c += m_vertex_attribute[u].m_posf / 4.;
    const auto holds = [&](const size_t k) {
        if (cell_in_selection(k, tid)) return true;
        if (k >= m_offset_queries.size() || !m_offset_queries[k].winding) return false;
        return wmtk::utils::winding_number_inside(
            m_offset_queries[k].winding->winding_number(c.transpose()));
    };
    // A cell inside an In or Both candidate's selection is that entry's (no band enters another
    // entry's cells); else an Out or Both candidate, the one whose level set holds the centroid
    // most deeply, (d - target) / target least, where entries that touch offer several
    // (cell_piece()'s rule).
    const auto grows_in = [&](const size_t k) {
        return m_offset_params.direction(k) != Direction::Out && k < m_offset_has_cells.size() &&
               m_offset_has_cells[k];
    };
    for (const size_t k : candidates)
        if (grows_in(k) && holds(k)) return k;
    size_t other = size_t(-1);
    double other_s = std::numeric_limits<double>::infinity();
    for (const size_t k : candidates) {
        if (m_offset_params.direction(k) == Direction::In) {
            continue;
        } else if (other == size_t(-1)) {
            other = k;
        } else {
            if (other_s == std::numeric_limits<double>::infinity())
                other_s = (side_distance(other, c) - offset_target(other)) / offset_target(other);
            const double s = (side_distance(k, c) - offset_target(k)) / offset_target(k);
            if (s < other_s) {
                other_s = s;
                other = k;
            }
        }
    }
    if (other != size_t(-1)) return other;
    for (size_t k = 0; k < m_offset_params.offsets.size(); ++k) {
        if (grows_in(k) && holds(k)) return k;
    }
    return candidates.empty() ? 0 : *candidates.begin();
}

void TopoOffsetTetMesh::set_offset_tet_tags()
{
    // Each entry's output tags, by id: init_from_image() added the new ones to the mesh.
    const std::vector<Parameters::Offset>& offsets = m_offset_params.offsets;
    std::vector<CellTag> output_ids(offsets.size());
    for (size_t k = 0; k < offsets.size(); ++k) {
        for (const std::string& name : offsets[k].output_tags) {
            const auto it = m_tag_name_to_id.find(name);
            if (it == m_tag_name_to_id.end())
                log_and_throw_error("offsets[{}]: output tag {} is not a tag of the mesh", k, name);
            output_ids[k].insert(it->second);
        }
    }
    auto tets = get_tets();
    for (const Tuple& t : tets) {
        size_t t_id = t.tid(*this);
        if (m_tet_attribute[t_id].label == 2) {
            // A band cell keeps the protected tags it had, those protected_tags names
            // (Parameters::protected_kept()), and takes the output tags of its entry of offsets
            // (band_cell_entry(): the entry of its vertices on the complex -- every band cell has
            // one, the frontier vertex it was taken around -- or, at a vertex two In entries share,
            // the one whose selection holds it).
            const size_t k = band_cell_entry(t_id);
            // No entry (a Parameters built by hand, the unit tests): ambient.
            const CellTag ids = k < output_ids.size() ? output_ids[k] : CellTag();
            CellTag new_tag = m_offset_params.protected_kept(m_tet_attribute[t_id].tag);
            if (ids.size() == 0) {
                if (new_tag.empty()) new_tag.insert(0); // no protected tag: write ambient
            } else {
                for (const int64_t& tag : ids) {
                    new_tag.insert(tag);
                }
            }
            // ... beneath the cell's overlays, which a band keeps (output_tags names no overlay,
            // init_overlays()); the output tags name ambient or bodies, so ambient stays iff no
            // body.
            new_tag = with_overlays_of(new_tag, m_tet_attribute[t_id].tag);

            m_tet_attribute[t_id].tag = new_tag;
        }
    }
    // band_cell_entry() reads the entry off these tags from now on (m_band_tags_entry); a tag set
    // two entries write (shared output tags, or none: ambient) says nothing.
    m_band_tags_entry.clear();
    std::map<CellTag, size_t> writers;
    for (size_t k = 0; k < offsets.size(); ++k) {
        const CellTag written = output_ids[k].empty() ? CellTag{0} : output_ids[k];
        if (++writers[written] == 1) m_band_tags_entry[written] = k;
    }
    for (const auto& [written, n] : writers) {
        if (n > 1) m_band_tags_entry.erase(written);
    }

    release_covered_face_tags();
}

void TopoOffsetTetMesh::release_covered_face_tags()
{
    if (!m_offset_params.release_covered_tags) return; // a carving caller keeps its blocks
    // The faces the band covers -- both tets band cells -- by the same
    // rule: a face tag gives way unless protected, and so does the sheet group (on_sheet, and the
    // label bit assign_face_labels() gave it for the sheet). Never on a face of the input complex
    // (label 1): a face-tag or sheet selection has band cells on both sides of its own faces, and
    // they stay. One rule for cell and face tags (Uday, 2026-11-04); until then a surface input
    // the band covered survived inside the band, tracked and held, pinning the band's vertices on
    // it. untrack_covered_boundaries() then untracks what no longer bounds anything.
    // A face's own tags here are its face tags and the sheet group (on_sheet, or its label bit);
    // its cells' are this run's band tags. A face whose own tags satisfy protected_tags keeps
    // those the expression names (Parameters::protected_kept()); the rest give way. Until 2026-11
    // protected_tags was a list of names, and a face kept each one it carried: the same rule for
    // the names joined by '|'.
    const size_t F = m_face_tag_names.size();
    const size_t sheet_bit = m_sheet_tag > 0 ? F + size_t(m_sheet_tag) - 1 : 0;
    const bool sheet_has_bit = m_sheet_tag > 0 && sheet_bit < max_labels;
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (m_face_extra[fid].label == 1) continue;
        const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
        if (!opp || !cell_is_offset_band(f.tid(*this)) || !cell_is_offset_band(opp->tid(*this)))
            continue;
        FaceAttributes& attr = m_face_attribute[fid];
        const LabelIds& set = attr.labels();
        CellTag own;
        for (const auto& [id, bit] : m_face_tag_bit) {
            if (size_t(bit) < F && set.contains(LabelId(bit))) own.insert(id);
        }
        if (m_sheet_tag > 0 &&
            (m_face_extra[fid].on_sheet || (sheet_has_bit && set.contains(LabelId(sheet_bit)))))
            own.insert(m_sheet_tag);
        const CellTag kept = m_offset_params.protected_kept(own);
        LabelIds gives_way;
        for (const auto& [id, bit] : m_face_tag_bit) {
            if (size_t(bit) < F && !kept.count(id)) gives_way.insert(LabelId(bit));
        }
        const bool sheet_gives_way = m_sheet_tag > 0 && !kept.count(m_sheet_tag);
        if (sheet_gives_way && sheet_has_bit) gives_way.insert(LabelId(sheet_bit));
        LabelIds kept_set = set;
        kept_set.erase_if([&](const LabelId l) { return gives_way.contains(l); });
        attr.labels_mut() = kept_set;
        if (sheet_gives_way) m_face_extra[fid].on_sheet = false;
    }
}

bool TopoOffsetTetMesh::offset_is_manifold()
{
    // collect tets in closed offset (labelled 1 or 2)
    auto tets = get_tets();
    std::vector<Vector4i> offset_tets;
    for (const Tuple& t : tets) {
        size_t t_id = t.tid(*this);
        if (cell_in_region(t_id)) {
            auto vs = oriented_tet_vids(t_id);
            offset_tets.emplace_back(vs[0], vs[1], vs[2], vs[3]);
        }
    }

    // construct tet matrix
    MatrixXi T(offset_tets.size(), 4);
    for (int i = 0; i < offset_tets.size(); i++) {
        T.row(i) = offset_tets[i];
    }

    // extract boundary
    MatrixXi F_all;
    igl::boundary_facets(T, F_all);

    // The front: the region's boundary less its faces on the input complex. The input may be
    // non-manifold; the check judges the surface the offset makes. By the simplicial embedding a
    // face with all three corners on the input is a face of the complex (face_on_input_complex()),
    // and no front vertex is on the input, so what is left is the front and the box faces the
    // region reaches. Until 2026-11-17 an inward offset's complex was every cell outside its body,
    // so the body's surface lay inside the region; since then the complex is the body's surface and
    // has no cell, and the whole boundary of the band included it: MEASURED (2026-11-26), a body of
    // two boxes sharing one edge, and piece01_in (Thingi10K 70565, one such edge), were refused
    // with manifold fronts (offset-direction-in-pinched-body).
    std::vector<int> front_rows;
    for (int i = 0; i < F_all.rows(); i++) {
        const std::array<size_t, 3> fv = {
            {size_t(F_all(i, 0)), size_t(F_all(i, 1)), size_t(F_all(i, 2))}};
        if (!face_on_input_complex(fv)) front_rows.push_back(i);
    }
    if (front_rows.empty()) return true;
    MatrixXi F(front_rows.size(), 3);
    for (int i = 0; i < int(front_rows.size()); i++) F.row(i) = F_all.row(front_rows[size_t(i)]);

    // remove unreferenced
    VectorXi I;
    VectorXi J;
    igl::remove_unreferenced(F.maxCoeff() + 1, F, I, J);
    for (int i = 0; i < F.rows(); i++) {
        for (int j = 0; j < F.cols(); j++) {
            F(i, j) = I(F(i, j));
        }
    }

    // check manifoldness
    bool is_edge_man = igl::is_edge_manifold(F);
    VectorXi B;
    bool is_vert_man = igl::is_vertex_manifold(F, B);
    return (is_edge_man && is_vert_man);
}

bool TopoOffsetTetMesh::invariants(const std::vector<Tuple>& tets)
{
    // is_inverted(): orient3d on m_posf when every corner is rounded, the exact positions when one
    // is not (an un-rounded vertex handed on in V_rational: m_posf is only its rounding, in which
    // its cells can be flat or inverted). A flat tet is refused, as before. Const, so smoothing,
    // which runs this on a ring of neighbours, records no read (TetOptimizerMesh::smooth_after()).
    for (const Tuple& t : tets) {
        if (is_inverted(oriented_tet_vids(t))) return false;
    }
    return true;
}

void TopoOffsetTetMesh::write_input_complex(const std::string& path)
{
    if (!m_params.output_enabled) return;
    logger().info("Write {}.vtu", path);

    std::vector<int> vid_map(vertex_size(), -1); // vid_map[i] gives new vertex id for old id 'i'
    std::vector<paraviewo::CellElement> cells;

    // extract required vertices and populate id map
    std::vector<Eigen::Vector3d> verts_to_offset; // vertices to offset
    auto verts = get_vertices();
    for (const Tuple& v : verts) {
        size_t i = v.vid(*this);
        if (m_vertex_extra[i].label == 1) {
            verts_to_offset.push_back(m_vertex_attribute[i].m_posf);
            vid_map[i] = verts_to_offset.size() - 1;
        }
    }
    Eigen::MatrixXd V(verts_to_offset.size(), 3);
    for (int i = 0; i < V.rows(); i++) {
        V.row(i) = verts_to_offset[i];
    }

    // get all offset input edges
    auto edges = get_edges();
    for (const Tuple& e : edges) {
        if (m_edge_attribute[e.eid(*this)].label == 1) {
            std::vector<int> curr_e;
            curr_e.push_back(vid_map[e.vid(*this)]);
            curr_e.push_back(vid_map[switch_vertex(e).vid(*this)]);
            paraviewo::CellElement curr_e_elem;
            curr_e_elem.vertices = curr_e;
            curr_e_elem.ctype = paraviewo::CellType::Line;
            cells.push_back(curr_e_elem);
        }
    }

    // get all offset input faces
    auto faces = get_faces();
    for (const Tuple& f : faces) {
        if (m_face_extra[f.fid(*this)].label == 1) {
            std::vector<int> curr_f;
            curr_f.push_back(vid_map[f.vid(*this)]);
            Tuple f1 = switch_vertex(f);
            curr_f.push_back(vid_map[f1.vid(*this)]);
            Tuple f2 = switch_vertex(switch_edge(f1));
            curr_f.push_back(vid_map[f2.vid(*this)]);
            paraviewo::CellElement curr_f_elem;
            curr_f_elem.vertices = curr_f;
            curr_f_elem.ctype = paraviewo::CellType::Triangle;
            cells.push_back(curr_f_elem);
        }
    }

    // get all offset input tets
    int num_tets = tet_size();
    for (size_t i = 0; i < num_tets; i++) {
        if (m_tet_attribute[i].label == 1) {
            auto vids = oriented_tet_vids(i);
            std::vector<int> curr_t;
            for (const size_t vid : vids) {
                curr_t.push_back(vid_map[vid]);
            }
            paraviewo::CellElement curr_t_elem;
            curr_t_elem.vertices = curr_t;
            curr_t_elem.ctype = paraviewo::CellType::Tetrahedron;
            cells.push_back(curr_t_elem);
        }
    }

    // output
    paraviewo::VTUWriter writer;
    writer.write_mesh(path + ".vtu", V, cells);
}

void TopoOffsetTetMesh::write_vtu(const std::string& path, MeshMap* output, const bool result)
{
    if (!m_params.output_enabled && !output) return;
    write_vtu_frame(gather_vtu_frame(path), output, result);
}

TopoOffsetTetMesh::VtuFrame TopoOffsetTetMesh::gather_vtu_frame(const std::string& path)
{
    VtuFrame fr;
    fr.path = path;

    // Writing debug output must not change the mesh, so never consolidate here. Only the output
    // is compacted, locally: point arrays stay capacity-sized and slot-indexed, so every vid
    // stays valid and dead slots are unreferenced points; the cell arrays are packed.
    const auto& vs = get_vertices();
    const auto& tets = get_tets();
    // The sections run on the mesh's threads (diagnostic_parallel_for()) read the attributes
    // through these, the const accessors: the non-const operator[] consults the running thread's
    // rollback recording (AttributeCollection).
    const auto& VA = std::as_const(m_vertex_attribute);
    const auto& VX = std::as_const(m_vertex_extra);
    const auto& TA = std::as_const(m_tet_attribute);
    const auto& FA = std::as_const(m_face_attribute);
    // The two surfaces' faces and the order-2 edges, from ONE pass over the faces, so each face's
    // canonical-id lookup (TetMesh::Tuple::fid(), a scan of a vertex's tet fan) is made once.
    // get_faces_by_condition() twice and get_edges() with is_order_2_edge() per edge made it
    // about 12 times per face, plus a face lookup per incident face of every surface edge:
    // MEASURED 2026-10-09 on the cube (22k tets), 23 of the 40 ms the frame spent reading the
    // mesh. The arrays are the same: faces in get_faces() order with get_face_vertices()' vertex
    // order, as get_faces_by_condition() lists them; an edge is listed when get_order_of_edge()
    // makes it order 2 -- both ends vertex_is_on_surface() and a count of face_is_on_surface()
    // faces other than 0 and 2 -- in get_edges()' order, by (min vid, max vid).
    // On the mesh's threads, in blocks of kDiagnosticChunk tets, each block's lists apart; the
    // blocks are then joined in block order, which is the tets' order.
    struct FaceBlock
    {
        std::vector<std::array<size_t, 3>> in, off;
        std::vector<double> in_held_by; // per `in` face, its labels as a sum of 2^label
        std::vector<std::array<size_t, 2>> edges; // per surface face, its three edges
    };
    const size_t n_face_blocks = (tets.size() + kDiagnosticChunk - 1) / kDiagnosticChunk;
    std::vector<FaceBlock> face_blocks(n_face_blocks);
    diagnostic_parallel_for(n_face_blocks, 1, [&](const size_t b, const size_t e) {
        for (size_t bi = b; bi < e; ++bi) {
            FaceBlock& blk = face_blocks[bi];
            const size_t k_end = std::min(tets.size(), (bi + 1) * kDiagnosticChunk);
            for (size_t k = bi * kDiagnosticChunk; k < k_end; ++k) {
                const size_t tid = tets[k].tid(*this);
                for (int j = 0; j < 4; ++j) {
                    const Tuple f = tuple_from_face(tid, j);
                    const size_t fid = f.fid(*this);
                    if (fid != 4 * tid + j) continue; // a lower-numbered tet lists this face
                    const FaceAttributes& fa = FA[fid];
                    const bool in =
                        fa.m_is_surface_fs && fa.m_surface_class != OFFSET_SURFACE_CLASS;
                    // The front by the labels (face_is_offset_surface_live()), not by the class:
                    // a face both held and front keeps its held class (label_offset_boundary(),
                    // flip()), and drawn by the class it went missing from the front frame
                    // (MEASURED 2026-11-27, prism_out_0.01D: 57 such faces at growth's first
                    // frame, the front drawn with holes). As 2D's frames.
                    const bool off = face_is_offset_surface_live(f);
                    const bool surf = face_is_on_surface(fid);
                    if (!in && !off && !surf) continue;
                    const auto fv = get_face_vertices(f);
                    const std::array<size_t, 3> v{
                        {fv[0].vid(*this), fv[1].vid(*this), fv[2].vid(*this)}};
                    if (in) {
                        blk.in.push_back(v);
                        double mask = 0.;
                        for (const LabelId b : fa.labels()) mask += std::ldexp(1., int(b));
                        blk.in_held_by.push_back(mask);
                    }
                    if (off) blk.off.push_back(v);
                    if (!surf) continue;
                    for (int i = 0; i < 3; ++i) {
                        const size_t a = v[i], c = v[(i + 1) % 3];
                        blk.edges.push_back({{std::min(a, c), std::max(a, c)}});
                    }
                }
            }
        }
    });
    std::vector<std::array<size_t, 3>> faces_in, faces_off;
    std::vector<double> held_by;
    std::vector<std::array<size_t, 2>> surface_edges;
    for (const FaceBlock& blk : face_blocks) {
        faces_in.insert(faces_in.end(), blk.in.begin(), blk.in.end());
        held_by.insert(held_by.end(), blk.in_held_by.begin(), blk.in_held_by.end());
        faces_off.insert(faces_off.end(), blk.off.begin(), blk.off.end());
        surface_edges.insert(surface_edges.end(), blk.edges.begin(), blk.edges.end());
    }
    face_blocks.clear();
    std::sort(surface_edges.begin(), surface_edges.end());
    std::vector<std::array<size_t, 2>> edges;
    for (size_t i = 0; i < surface_edges.size();) {
        size_t n = 1; // the edge's surface faces: equal entries are adjacent once sorted
        while (i + n < surface_edges.size() && surface_edges[i + n] == surface_edges[i]) ++n;
        const std::array<size_t, 2>& e = surface_edges[i];
        if (n != 2 && vertex_is_on_surface(e[0]) && vertex_is_on_surface(e[1])) {
            edges.push_back(e);
        }
        i += n;
    }

    fr.V = MatrixXd::Zero(vert_capacity(), 3);
    fr.T = MatrixXi::Zero(tets.size(), 4);
    fr.F_in = MatrixXi::Zero(faces_in.size(), 3);
    // Which envelope holds each held face (surface_envelope_for_face(): the containment of its
    // labels), as the sum of 2^label over its labels, so a frame shows a face held by an
    // envelope it no longer lies on. The names, once per label: the log's [frames] line.
    fr.held_by = Eigen::Map<const VectorXd>(held_by.data(), Eigen::Index(held_by.size()));
    for (const double m : held_by) {
        for (size_t b = 0; b < 52; ++b) {
            if (std::fmod(std::floor(m / std::ldexp(1., int(b))), 2.) == 0.) continue;
            if (!m_frame_label_bits_logged.insert(b).second) continue;
            logger().info(
                "\t[frames] held_by on the _surf frames is the sum of 2^label over a held face's "
                "labels (the envelope that holds it): label {} = {}",
                b,
                label_name(b));
        }
    }
    fr.F_off = MatrixXi::Zero(faces_off.size(), 3);
    fr.E = MatrixXi::Zero(edges.size(), 2);

    // last matrix is offset
    fr.tags.assign(m_tags_count + 1, MatrixXd(tets.size(), 1));
    // Per cell, the energy every operation rule compares (tet_energy()) and its parts. NaN where
    // a field does not apply.
    //   amips            the cell's AMIPS (the cube root of the engine's stored AMIPS^3,
    //                    get_quality()); NaN where the engine cannot score it (MAX_ENERGY).
    //   tet_energy       tet_energy(): the cell's whole energy; NaN at MAX_ENERGY.
    //   amips_term       its AMIPS part: tet_energy minus band_term.
    //   band_term        band_cell_term() of a band cell under the run's
    //                    EXPERIMENTAL_band_volume_rule; NaN outside the band.
    //   band_gap_bars    a band cell's corner bound minus its exact integral, divided by its
    //                    volume: the corner bound's overestimate of the cell's mean of d, in bars
    //                    (front_conv). >= 0 up to rounding outside rule-(a) pieces. NaN outside
    //                    the band or when the exact integral is not built.
    //   plastic          1 for a plastic cell (cell_is_plastic(), use_rest_pose), else 0.
    fr.amips = VectorXd::Constant(tets.size(), std::numeric_limits<double>::quiet_NaN());
    fr.tet_e = fr.amips;
    fr.amips_term = fr.amips;
    fr.band_term = fr.amips;
    fr.band_gap = fr.amips;
    fr.plastic = VectorXd::Zero(tets.size());
    fr.labels = VectorXd::Zero(vert_capacity());
    fr.order = VectorXd::Zero(vert_capacity());
    fr.vid = VectorXd::Zero(vert_capacity());
    // The sizing field, as point data: it drives every split and collapse gate.
    fr.sizing = VectorXd::Zero(vert_capacity());
    // Per vertex, the front's placement. NaN where a field does not apply.
    //   input_distance    d: the exact distance to the input's triangles (band_env below),
    //                     every vertex; NaN before the field exists (the construction frames).
    //   distance_over_target  d / target_distance, the running loop's (a growth stage's own),
    //                     every vertex: the settle loop's vertex test (EXPERIMENTAL_settle_mark
    //                     "vertex") marks a front vertex where |this - 1| > front_conv /
    //                     target_distance. NaN where input_distance is.
    //   front_error_bars  (d - target_distance) / front_conv at a front vertex: signed, in
    //                     bars, so |.| > 1 is what the settle loop's vertex test marks
    //                     (EXPERIMENTAL_settle_mark "vertex") and the sign says beyond (+) or
    //                     inside (-) the level set.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    fr.in_dist = VectorXd::Constant(vert_capacity(), nan);
    fr.dist_ratio = VectorXd::Constant(vert_capacity(), nan);
    fr.front_err = VectorXd::Constant(vert_capacity(), nan);

    //   front_last_change    VertexExtra::m_front_change when recorded in the latest operation
    //                        group, else -1.
    fr.front_change = VectorXd::Constant(vert_capacity(), -1.);
    for (size_t vid = 0; vid < vert_capacity(); ++vid) {
        const VertexExtra& ve = m_vertex_extra[vid];
        if (ve.m_front_change_group == m_smooth_group)
            fr.front_change[int(vid)] = ve.m_front_change;
    }

    const double delta = m_offset_params.target_distance;
    const double front_conv = std::max(m_offset_params.front_conv, 1e-300);
    // The band term's input: m_input_complex_envelope, once init_offset_potential() has built the
    // field (and refused an input the band term cannot take). The construction frames come
    // before it.
    const Envelope* band_env =
        m_offset_potential && m_input_complex_envelope ? m_input_complex_envelope.get() : nullptr;
    const bool energy_fields =
        band_env && (m_offset_params.band_volume_rule != "exact" || m_band_exact);
    // Per cell, on the mesh's threads: each cell writes its own row k.
    std::atomic<size_t> n_gap_threw{0}; // band cells whose exact integral threw: band_gap_bars NaN
    diagnostic_parallel_for(tets.size(), kDiagnosticChunk, [&](const size_t kb, const size_t ke) {
        for (size_t k = kb; k < ke; ++k) {
            const size_t t_id = tets[k].tid(*this);
            for (int i = 0; i < m_tags_count; i++) {
                fr.tags[i](k, 0) = (TA[t_id].tag.count(i) == 1) ? 1 : 0;
            }
            fr.tags[m_tags_count](k, 0) = (TA[t_id].label == 2) ? 1 : 0;
            const double a3 = get_quality(tets[k]);
            if (a3 < MAX_ENERGY) fr.amips[k] = std::cbrt(a3);
            fr.plastic[k] = cell_is_plastic(t_id) ? 1. : 0.;
            // The energy reads the band term, which needs the input's triangles and one region
            // (band_cell_term()); the construction frames are written before they exist.
            if (!energy_fields) continue;
            const double e = tet_energy(t_id);
            if (!(e < MAX_ENERGY)) continue;
            fr.tet_e[k] = e;
            fr.amips_term[k] = e;
            // EXPERIMENTAL_band_volume_rule "surface": no cell carries a band term (the fields
            // band_term and band_gap_bars stay NaN).
            if (surface_energy() || !cell_is_offset_band(t_id)) continue;
            const std::array<size_t, 4> vids = oriented_tet_vids(t_id);
            const double b = band_cell_term(vids);
            fr.band_term[k] = b;
            fr.amips_term[k] = e - b;
            if (!m_band_exact) continue;
            std::array<Vector3d, 4> p;
            for (int j = 0; j < 4; ++j) p[size_t(j)] = VA[vids[size_t(j)]].m_posf;
            const double vol = std::abs((p[1] - p[0]).dot((p[2] - p[0]).cross(p[3] - p[0]))) / 6.;
            if (!(vol > 0.)) continue;
            // A frame never ends the run: a cell whose exact integral throws (its partition
            // failed a check, ExactBandIntegral::check_cell_pieces()) keeps NaN and is counted.
            // At the cell's piece's distance, front_conv and integral (one entry: the run's).
            const int piece = place_piece(vids.data(), 4);
            const double delta_t = region_delta(piece);
            double exact = 0.;
            try {
                exact = band_exact_for(piece)->value(p, delta_t);
            } catch (const std::exception&) {
                ++n_gap_threw;
                continue;
            }
            int64_t best = -1;
            const double gap = band_cell_corner_bound(vids, best) - exact / delta_t;
            fr.band_gap[k] = gap / vol * delta_t / std::max(front_conv_of(piece), 1e-300);
        }
    });
    if (n_gap_threw > 0) {
        logger().warn(
            "\t[frame] {}: band_gap_bars NaN on {} band cell(s), whose exact integral threw (each "
            "logged as an error above); the run goes on",
            path,
            n_gap_threw.load());
    }
    for (int64_t i = 0; i < m_tags_count; i++) {
        fr.tag_names.push_back(m_tag_id_to_name[i]);
    }

    for (size_t i = 0; i < faces_in.size(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            fr.F_in(i, j) = faces_in[i][j];
        }
    }

    for (size_t i = 0; i < faces_off.size(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            fr.F_off(i, j) = faces_off[i][j];
        }
    }

    for (size_t i = 0; i < edges.size(); ++i) {
        fr.E(i, 0) = edges[i][0];
        fr.E(i, 1) = edges[i][1];
    }

    // Per vertex, on the mesh's threads: each vertex writes its own row vid.
    diagnostic_parallel_for(vs.size(), kDiagnosticChunk, [&](const size_t ib, const size_t ie) {
        for (size_t i = ib; i < ie; ++i) {
            const size_t vid = vs[i].vid(*this);
            fr.labels[vid] = VX[vid].label;
            fr.order[vid] = VA[vid].m_order;
            fr.vid[vid] = vid;
            fr.sizing[vid] = VA[vid].m_sizing_scalar;
            if (band_env) {
                // From the vertex's own piece (one entry: the whole complex).
                const int piece = place_piece(&vid, 1);
                const Envelope& env = *envelope_for(piece);
                const Vector3d& x = VA[vid].m_posf;
                fr.in_dist[vid] =
                    env.primitive_distance(nearest_primitive(env, m_input_complex_pad, x), x);
                fr.dist_ratio[vid] = fr.in_dist[vid] / region_delta(piece);
            }
        }
    });

    // MEASURED AGAINST A FRESHLY DERIVED BAND-REGION MAP, as in 2D. The _off file's face measure
    // (face_offset_term()) reads the vertex's own region's field through potential_for(vid) ->
    // m_vertex_region, and that member is rebuilt only once a turn. Between rebuilds it is stale
    // two different ways: a split appends vertices it does not cover (harmless -- vertex_region()
    // bounds-checks and they fall back to the union field), and a base pass consolidates and
    // renumbers every vid mid-pass, after which its entries name the WRONG vertices and the
    // measures come out as residuals of tens of delta and ratios in the thousands. Testing the
    // map's size caught the second case only by also catching the first, and refused the great
    // majority of a run's frames.
    //
    // So the map is re-derived here and put back exactly as it was afterwards: the frame is
    // measured against the regions the mesh has AT THIS MOMENT -- which is what
    // energy_criterion() sees, since the loop rebuilds the map before it measures -- and the run
    // reads the same (possibly stale) map after the frame as before it. face_offset_term() in the
    // _off block below reads it.
    std::vector<int> saved_cell_region, saved_vertex_region;
    const bool region_map_refreshed = !m_region_potentials.empty();
    if (region_map_refreshed) {
        saved_cell_region = m_cell_region;
        saved_vertex_region = m_vertex_region;
        assign_band_regions(/*log=*/false);
    }
    // front_error_bars (see above), per vertex, on the mesh's threads.
    diagnostic_parallel_for(vs.size(), kDiagnosticChunk, [&](const size_t ib, const size_t ie) {
        for (size_t i = ib; i < ie; ++i) {
            const size_t vid = vs[i].vid(*this);
            if (!band_env || !VX[vid].m_is_on_offset || !VA[vid].m_is_rounded) continue;
            const Vector3d& x = VA[vid].m_posf;
            const int piece = place_piece(&vid, 1);
            const Envelope& env = *envelope_for(piece);
            const double d =
                env.primitive_distance(nearest_primitive(env, m_input_complex_pad, x), x);
            const double delta_v = region_delta(piece);
            fr.front_err[vid] = (d - delta_v) / std::max(front_conv_of(piece), 1e-300);
        }
    });

    diagnostic_parallel_for(tets.size(), kDiagnosticChunk, [&](const size_t kb, const size_t ke) {
        for (size_t k = kb; k < ke; ++k) {
            const auto& loc_vs = oriented_tet_vertices(tets[k]);
            for (int j = 0; j < 4; j++) {
                fr.T(k, j) = loc_vs[j].vid(*this);
            }
        }
    });

    for (const Tuple& v : vs) {
        const size_t vid = v.vid(*this);
        fr.V.row(vid) = m_vertex_attribute[vid].m_posf;
    }

    // surface

    // offset faces
    {
        // The front's per-FACE convergence measure, which since 2026-09-24 is THE convergence
        // test rather than the resolution half of it, and which has nowhere to live on the tet
        // frame above. The 2D twin writes the same pair on its `_front.vtu` line mesh.
        //
        //   front_err_ratio  the root of face_offset_term(): the RMS over the
        //                    face's stencil_order stencil of relative_residual() -- the distance
        //                    to the level set along the field over target_distance -- over the
        //                    one bar as a fraction of it.
        //                    > 1 is what makes a face refinable, and the same number at 1 point
        //                    is what makes a vertex placed. -1 unmeasurable, including a face
        //                    with a corner that is not a front vertex. Measured under the same
        //                    re-derived region map as the vertex fields above. REPLACES
        //                    front_sag_ratio, which reported an interpolation error against a
        //                    separate sag bar; a series mixing the two is comparing two
        //                    different quantities under one name, so the field was renamed
        //                    rather than redefined in place.
        //   chord_length     the face's longest edge, so the error can be read against the
        //                    geometry that produced it.
        //   front_ring_ratio point data, in both front_measure modes: the ring measure at each
        //                    front vertex, sqrt(mean of front_err_ratio^2) over its incident
        //                    offset faces with three front corners, every face weighted equally
        //                    -- the exit test under front_measure "vertex_ring"
        //                    (EnergyCriterion::ring_exit), with energy_criterion()'s rules: a
        //                    vertex with an unmeasurable incident face has none. NaN where there
        //                    is no ring measure.
        //   settle_inside_bars   (target_distance - min over the face of d) / front_conv: how
        //                        far the face reaches inside the level set, exact (the settle
        //                        loop's inside_f, settle_refinement_turn()).
        //   settle_outside_bars  (max over the face of d - target_distance) / front_conv: how far
        //                        it reaches beyond, exact up to rounding
        //                        (ExactBandIntegral::max_distance(), which DEBUG_output builds),
        //                        else the corner bound min over P of max d_P at the corners. The
        //                        settle loop's "max" test marks a face with either over 1.
        //   Both NaN before the input's triangles exist.
        //   field_normal_angle  front_face_field_angle(): the angle in degrees between the face's
        //                       normal, out of the band, and grad d at its centroid. NaN where it
        //                       cannot be measured.
        //   offset_foldover     1 on the two faces of every fold (fold_test(), through
        //                       count_folds()), the folds EXPERIMENTAL_exit_no_folds holds the
        //                       exit for. Else 0; a ridge edge's two faces are 0 (until
        //                       2026-11-02 they were 1, every pair of opposite faces).
        //   field_angle_turned  1 where field_normal_angle > foldover_angle, else 0: a face
        //                       turned from the field, the end-of-run [turned faces] count's test
        //                       (field_angle_foldover until 2026-11-02, offset_foldover until
        //                       2026-10-26). MEASURED: it reads a face against grad d at its
        //                       centroid, so the faces of a sharp crease of the target, each on
        //                       its own sheet, read 0 degrees (input1 inward at 0.5 delta_1: 8
        //                       ridge edges, both faces of each within 0.4 front_conv of the
        //                       target), while a face across a crease line can read up to 64
        //                       (cube_in at 0.45, 2026-10-25) with no fold.
        //   dihedral_angle      the band-side dihedral angle (band_side_dihedral(); 180 flat,
        //                       toward 0 or 360 as two faces fold onto each other) across the
        //                       face's most folded edge, the one closest to 0 or 360; edges with
        //                       other than two offset faces, or a neighbour without a normal, are
        //                       not measured. NaN with no measured edge.
        fr.f_err.resize(faces_off.size());
        fr.f_fold = VectorXd::Zero(faces_off.size());
        fr.f_field_turned = VectorXd::Zero(faces_off.size());
        fr.f_field_angle = VectorXd::Constant(faces_off.size(), nan);
        fr.f_dihedral = VectorXd::Constant(faces_off.size(), nan);
        fr.f_len.resize(faces_off.size());
        fr.f_inside = VectorXd::Constant(faces_off.size(), nan);
        fr.f_outside = VectorXd::Constant(faces_off.size(), nan);
        VectorXd v_ring_sum(vert_capacity()), v_ring_n(vert_capacity());
        v_ring_sum.setZero();
        v_ring_n.setZero();
        std::vector<char> ring_bad(vert_capacity(), 0);
        const auto front = [&](const size_t vid) {
            return VX[vid].m_is_on_offset && VA[vid].m_is_rounded;
        };
        // Per face, on the mesh's threads: its own entries, and for the ring sums below whether
        // its three corners are front vertices and its term (face_offset_term()).
        std::vector<double> face_term(faces_off.size(), -1.);
        std::vector<char> face_all_front(faces_off.size(), 0);
        // and for the dihedral angles below: its unit normal out of the band, whether its corners
        // run clockwise seen from it, whether it has one
        std::vector<Vector3d> face_n(faces_off.size(), Vector3d::Zero());
        std::vector<char> face_flip(faces_off.size(), 0), face_has_n(faces_off.size(), 0);
        std::atomic<size_t> n_outside_threw{0}; // faces whose exact max threw: outside_bars NaN
        const size_t n_off = faces_off.size();
        diagnostic_parallel_for(n_off, kDiagnosticChunk, [&](const size_t fb, const size_t fe) {
            for (size_t i = fb; i < fe; ++i) {
                const size_t a = faces_off[i][0], b = faces_off[i][1], c = faces_off[i][2];
                const bool all_front = front(a) && front(b) && front(c);
                const double term = all_front ? face_offset_term(a, b, c) : -1.;
                face_term[i] = term;
                face_all_front[i] = all_front ? 1 : 0;
                fr.f_err[i] = term < 0. ? -1. : std::sqrt(term);
                const Vector3d pa = VA[a].m_posf, pb = VA[b].m_posf, pc = VA[c].m_posf;
                fr.f_len[i] = std::max({(pb - pa).norm(), (pc - pb).norm(), (pa - pc).norm()});
                fr.f_field_angle[i] = front_face_field_angle(a, b, c);
                fr.f_field_turned[i] =
                    fr.f_field_angle[i] > m_offset_params.foldover_angle ? 1. : 0.;
                Vector3d n;
                if (front_face_out_normal(a, b, c, n)) {
                    face_n[i] = n.normalized();
                    face_flip[i] = n.dot((pb - pa).cross(pc - pa)) < 0. ? 1 : 0;
                    face_has_n[i] = 1;
                }
                if (!band_env) continue;
                const std::array<Vector3d, 3> p = {{pa, pb, pc}};
                // The face's piece's distance, bar, engine and integral (one entry: the run's).
                const std::array<size_t, 3> fv{{a, b, c}};
                const int piece = place_piece(fv.data(), 3);
                const double delta_f = region_delta(piece);
                const double fc_f = std::max(front_conv_of(piece), 1e-300);
                const Envelope& env_f = *envelope_for(piece);
                const auto& exact_f = band_exact_for(piece);
                fr.f_inside[i] =
                    (delta_f - min_triangle_distance(env_f, m_input_complex_pad, pa, pb, pc)) /
                    fc_f;
                // A frame never ends the run: a face whose exact max throws (its partition failed
                // a check, ExactBandIntegral::check_face_pieces()) keeps NaN and is counted.
                // MEASURED: 70565 debug1 and debug2 (2026-10-16) each aborted on one such face.
                try {
                    fr.f_outside[i] =
                        ((exact_f
                              ? exact_f->max_distance(p)
                              : min_max_corner_distance(env_f, m_input_complex_pad, p.data(), 3)) -
                         delta_f) /
                        fc_f;
                } catch (const std::exception&) {
                    ++n_outside_threw;
                }
            }
        });
        {
            std::vector<std::array<size_t, 3>> fold_faces;
            count_folds(&fold_faces);
            std::sort(fold_faces.begin(), fold_faces.end());
            for (size_t i = 0; i < n_off; ++i) {
                std::array<size_t, 3> f = faces_off[i];
                std::sort(f.begin(), f.end());
                if (std::binary_search(fold_faces.begin(), fold_faces.end(), f)) fr.f_fold[i] = 1.;
            }
        }
        // The ring sums on this thread, in face order: faces share corners, and the order of the
        // additions is the serial loop's.
        for (size_t i = 0; i < n_off; ++i) {
            if (!face_all_front[i]) continue;
            const double term = face_term[i];
            for (const size_t u : faces_off[i]) {
                if (term < 0.) {
                    ring_bad[u] = 1;
                } else {
                    v_ring_sum[int(u)] += term;
                    v_ring_n[int(u)] += 1.;
                }
            }
        }
        // The dihedral angles: every face's three edges, each run counterclockwise as seen from
        // its normal, sorted so the two faces of an edge are adjacent (and in face order, so the
        // result does not depend on the thread count); the first face's run gives the edge's
        // direction.
        struct EdgeUse
        {
            size_t lo, hi, face, from, to;
        };
        std::vector<EdgeUse> uses;
        uses.reserve(3 * n_off);
        for (size_t i = 0; i < n_off; ++i) {
            if (!face_has_n[i]) continue;
            for (size_t k = 0; k < 3; ++k) {
                size_t u = faces_off[i][k], v = faces_off[i][(k + 1) % 3];
                if (face_flip[i]) std::swap(u, v);
                uses.push_back({std::min(u, v), std::max(u, v), i, u, v});
            }
        }
        std::sort(uses.begin(), uses.end(), [](const EdgeUse& x, const EdgeUse& y) {
            return std::tie(x.lo, x.hi, x.face) < std::tie(y.lo, y.hi, y.face);
        });
        // per face, its most folded edge's distance from a full fold, min(angle, 360 - angle)
        std::vector<double> fold_margin(n_off, std::numeric_limits<double>::infinity());
        for (size_t e = 0; e < uses.size();) {
            size_t m = 1;
            while (e + m < uses.size() && uses[e + m].lo == uses[e].lo &&
                   uses[e + m].hi == uses[e].hi) {
                ++m;
            }
            if (m == 2) {
                const EdgeUse& f1 = uses[e];
                const EdgeUse& f2 = uses[e + 1];
                const Vector3d t = (VA[f1.to].m_posf - VA[f1.from].m_posf).normalized();
                const double ang = band_side_dihedral(face_n[f1.face], face_n[f2.face], t);
                const double margin = std::min(ang, 360. - ang);
                for (const size_t fi : {f1.face, f2.face}) {
                    if (margin < fold_margin[fi]) {
                        fold_margin[fi] = margin;
                        fr.f_dihedral[int(fi)] = ang;
                    }
                }
            }
            e += m;
        }
        fr.ring = VectorXd::Constant(vert_capacity(), std::numeric_limits<double>::quiet_NaN());
        for (size_t vid = 0; vid < vert_capacity(); ++vid) {
            if (ring_bad[vid] || !(v_ring_n[int(vid)] > 0.)) continue;
            fr.ring[int(vid)] = std::sqrt(v_ring_sum[int(vid)] / v_ring_n[int(vid)]);
        }
        if (n_outside_threw > 0) {
            logger().warn(
                "\t[frame] {}: settle_outside_bars NaN on {} offset face(s), whose exact max threw "
                "(each logged as an error above); the run goes on",
                path,
                n_outside_threw.load());
        }
    }

    // stencil points (ported 2026-10-28 from spenbert/offsets-surface-error b185ec9ca5, Spencer:
    // "port the stencil file"): the _stencil file, a point cloud of one vertex cell per stencil
    // point of every offset face (offset_surface_faces() order, face_stencil() at stencil_order:
    // the points the "surface" rule's face term, its O* settle test and every face measure read;
    // under EXPERIMENTAL_stencil_type "interior" no point is shared between faces, under "fem" a
    // corner or edge point appears once per face holding it). Point data, NaN where the field
    // cannot measure:
    //   stencil_error         r^2, r = relative_residual() = (d - target_distance) /
    //                         target_distance on the union field.
    //   error_over_bound      (d - target_distance)^2 / front_conv^2; at or above 1 the point is
    //                         out of the tolerance.
    //   signed_error          r: negative inside the level set, positive beyond it.
    //   distance_over_target  1 + r = d / target_distance.
    //   sq_error              (d - target_distance)^2, a squared length: its max over the file is
    //                         O*, the "surface" rule's settle metric (stencil_max_sq_error()).
    //   face                  the point's face, its index in offset_surface_faces().
    //   point                 its index in the face's stencil.
    // Written only under DEBUG_stencil; not without an offset potential or with no offset face.
    if (m_offset_params.debug_stencil && m_offset_potential) {
        const std::vector<std::array<size_t, 3>> sfaces = offset_surface_faces();
        const auto& stencil = face_stencil();
        const int ns = int(stencil.size());
        const int n = int(sfaces.size()) * ns;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double target = m_offset_params.target_distance;
        const double conv2 = m_offset_params.front_conv * m_offset_params.front_conv;
        fr.S = MatrixXd::Zero(n, 3);
        fr.S_cells = MatrixXi::Zero(n, 1);
        for (VectorXd* x :
             {&fr.s_err,
              &fr.s_over,
              &fr.s_signed,
              &fr.s_dist_ratio,
              &fr.s_sq,
              &fr.s_face,
              &fr.s_point}) {
            *x = VectorXd::Constant(n, nan);
        }
        diagnostic_parallel_for(
            sfaces.size(),
            kDiagnosticChunk,
            [&](const size_t b, const size_t e) {
                for (size_t f = b; f < e; ++f) {
                    const Vector3d& p0 = VA[sfaces[f][0]].m_posf;
                    const Vector3d& p1 = VA[sfaces[f][1]].m_posf;
                    const Vector3d& p2 = VA[sfaces[f][2]].m_posf;
                    for (int k = 0; k < ns; ++k) {
                        const auto& w = stencil[size_t(k)];
                        const int i = int(f) * ns + k;
                        const Vector3d q = w[0] * p0 + w[1] * p1 + w[2] * p2;
                        fr.S.row(i) = q;
                        fr.S_cells(i, 0) = i;
                        fr.s_face[i] = double(f);
                        fr.s_point[i] = double(k);
                        // stencil_max_sq_error()'s own expression, so sq_error's max is O* exactly
                        const double r = m_offset_potential->relative_residual(q);
                        if (!std::isfinite(r)) continue;
                        const double sq = (target * r) * (target * r);
                        fr.s_signed[i] = r;
                        fr.s_err[i] = r * r;
                        fr.s_sq[i] = sq;
                        fr.s_over[i] = sq / conv2;
                        fr.s_dist_ratio[i] = 1. + r;
                    }
                }
            });
    }

    // The band-region map back exactly as the run left it (see the frame diagnostics above).
    if (region_map_refreshed) {
        m_cell_region.swap(saved_cell_region);
        m_vertex_region.swap(saved_vertex_region);
    }
    // edges
    return fr;
}

void TopoOffsetTetMesh::write_vtu_frame(const VtuFrame& fr, MeshMap* output, const bool result)
{
    // What each field is: gather_vtu_frame().
    // A result -- the final mesh, on either route: collect_memory_output(), save_vtu -- carries
    // the tags (here a field per tag, and offset_tag; on the memory route collect_tags() makes
    // them `tags`), the data fields components read (io::ComponentIO::data_fields: vid, labels,
    // offset_tag) and two annotations, amips and distance_over_target; no stencil file. A debug
    // frame carries every field, for watching a run in ParaView. Until 2026-11 the result carried
    // every frame field -- on the mesh eleven besides the tags and the data fields -- and every
    // reader of it had to list them.
    const std::set<std::string> tag_fields(fr.tag_names.begin(), fr.tag_names.end());
    std::function<bool(const std::string&)> kept;
    if (result) {
        kept = [&tag_fields](const std::string& name) {
            return tag_fields.count(name) || io::ComponentIO::data_fields.count(name) ||
                   name == "amips" || name == "distance_over_target";
        };
    }
    const std::string& path = fr.path;
    {
        io::DataWriter writer(output, kept);
        writer.add_cell_field("amips", fr.amips);
        writer.add_cell_field("tet_energy", fr.tet_e);
        writer.add_cell_field("amips_term", fr.amips_term);
        writer.add_cell_field("band_term", fr.band_term);
        writer.add_cell_field("band_gap_bars", fr.band_gap);
        writer.add_cell_field("plastic", fr.plastic);
        for (size_t i = 0; i < fr.tag_names.size(); i++) {
            writer.add_cell_field(fr.tag_names[i], fr.tags[i]);
        }
        writer.add_cell_field("offset_tag", fr.tags.back());
        writer.add_field("labels", fr.labels);
        writer.add_field("vid", fr.vid);
        writer.add_field("sizing_scalar", fr.sizing);
        writer.add_field("input_distance", fr.in_dist);
        writer.add_field("distance_over_target", fr.dist_ratio);
        writer.add_field("front_error_bars", fr.front_err);
        writer.add_field("front_last_change", fr.front_change);
        writer.write_mesh_and_log(path + ".vtu", fr.V, fr.T, paraviewo::CellType::Tetrahedron);
    }

    // surface
    {
        io::DataWriter surf_writer(output, kept);
        surf_writer.add_field("order", fr.order);
        surf_writer.add_field("vid", fr.vid);
        surf_writer.add_field("sizing_scalar", fr.sizing);
        surf_writer.add_cell_field("held_by", fr.held_by);
        surf_writer
            .write_mesh_and_log(path + "_surf.vtu", fr.V, fr.F_in, paraviewo::CellType::Triangle);
    }

    // offset faces
    {
        io::DataWriter off_writer(output, kept);
        off_writer.add_cell_field("front_err_ratio", fr.f_err);
        off_writer.add_cell_field("settle_inside_bars", fr.f_inside);
        off_writer.add_cell_field("settle_outside_bars", fr.f_outside);
        off_writer.add_cell_field("chord_length", fr.f_len);
        off_writer.add_cell_field("field_normal_angle", fr.f_field_angle);
        off_writer.add_cell_field("offset_foldover", fr.f_fold);
        off_writer.add_cell_field("field_angle_turned", fr.f_field_turned);
        off_writer.add_cell_field("dihedral_angle", fr.f_dihedral);
        off_writer.add_field("vid", fr.vid);
        off_writer.add_field("sizing_scalar", fr.sizing);
        off_writer.add_field("input_distance", fr.in_dist);
        off_writer.add_field("distance_over_target", fr.dist_ratio);
        off_writer.add_field("front_error_bars", fr.front_err);
        off_writer.add_field("front_ring_ratio", fr.ring);
        off_writer.add_field("front_last_change", fr.front_change);
        off_writer
            .write_mesh_and_log(path + "_off.vtu", fr.V, fr.F_off, paraviewo::CellType::Triangle);
    }

    // edges
    {
        io::DataWriter edge_writer(output, kept);
        edge_writer.add_field("order", fr.order);
        edge_writer.add_field("vid", fr.vid);
        edge_writer.add_field("sizing_scalar", fr.sizing);
        edge_writer.write_mesh_and_log(path + "_edge.vtu", fr.V, fr.E, paraviewo::CellType::Line);
    }

    // stencil points: a debug frame's only (see above)
    if (!result && fr.S.rows() > 0) {
        io::DataWriter stencil_writer(output);
        stencil_writer.add_field("stencil_error", fr.s_err);
        stencil_writer.add_field("error_over_bound", fr.s_over);
        stencil_writer.add_field("signed_error", fr.s_signed);
        stencil_writer.add_field("distance_over_target", fr.s_dist_ratio);
        stencil_writer.add_field("sq_error", fr.s_sq);
        stencil_writer.add_field("face", fr.s_face);
        stencil_writer.add_field("point", fr.s_point);
        stencil_writer.write_mesh_and_log(
            path + "_stencil.vtu",
            fr.S,
            fr.S_cells,
            paraviewo::CellType::Vertex);
    }
}

void TopoOffsetTetMesh::write_phi_grid(const std::string& path, const int n) const
{
    if (!m_params.output_enabled) return;
    // A plane slice of the offset potential, carrying Phi per grid vertex. A dense volume is
    // unaffordable in 3D, so the slice is the plane through the box centre with the shortest
    // extent removed.
    if (n < 2 || !m_offset_potential) return;

    const Vector3d lo = m_offset_params.box_min, hi = m_offset_params.box_max;
    const Vector3d ext = hi - lo;
    int normal = 0;
    for (int d = 1; d < 3; ++d)
        if (ext[d] < ext[normal]) normal = d;
    const int a0 = (normal + 1) % 3, a1 = (normal + 2) % 3;
    const double at = 0.5 * (lo[normal] + hi[normal]);

    MatrixXd V(n * n, 3);
    MatrixXi F(2 * (n - 1) * (n - 1), 3);
    MatrixXd phi(n * n, 1), residual(n * n, 1), euclid(n * n, 1);
    const double level = m_offset_potential->target_level();

    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const int k = j * n + i;
            Vector3d p;
            p[normal] = at;
            p[a0] = lo[a0] + ext[a0] * i / (n - 1);
            p[a1] = lo[a1] + ext[a1] * j / (n - 1);
            V.row(k) = p.transpose();
            phi(k, 0) = std::min(m_offset_potential->value(p), 8. * level);
            residual(k, 0) = std::min(
                m_offset_potential->residual_length(p),
                8. * m_offset_params.target_distance);
            // The reference Phi (unsigned, no inside test) is viewed against: the distance to the
            // complex itself, 0 inside its solid, where Phi has a false level set.
            euclid(k, 0) = input_complex_distance(p);
        }
    }
    int f = 0;
    for (int j = 0; j + 1 < n; ++j) {
        for (int i = 0; i + 1 < n; ++i) {
            const int a = j * n + i, b = a + 1, c = a + n, d = c + 1;
            F.row(f++) << a, b, d;
            F.row(f++) << a, d, c;
        }
    }
    logger().info(
        "Write {}_phi.vtu ({}x{} samples of the smooth offset potential on the {} = {:.6g} plane; "
        "the offset is the isosurface phi = {})",
        path,
        n,
        n,
        "xyz"[normal],
        at,
        level);
    auto writer = std::make_shared<paraviewo::VTUWriter>();
    writer->add_field("phi", phi);
    writer->add_field("phi_residual_length", residual);
    writer->add_field("euclidean_distance", euclid);
    writer->write_mesh(path + "_phi.vtu", V, F, paraviewo::CellType::Triangle);
}

} // namespace wmtk::components::topological_offset
