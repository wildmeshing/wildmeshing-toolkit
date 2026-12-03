#include "TopoOffsetTriMesh.h"
#include <paraviewo/VTUWriter.hpp>
#include <queue>
#include <utility>
#include <wmtk/io/ComponentIO.hpp>
#include <wmtk/io/DataWriter.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>
#include <wmtk/utils/SimplicialEmbedding.hpp>
#include <wmtk/utils/WindingNumber.hpp>
#include <wmtk/utils/predicates.hpp>


namespace wmtk::components::topological_offset {


void TopoOffsetTriMesh::init_from_image(
    const MatrixXd& V,
    const MatrixXi& F,
    const MatrixSi& F_tags,
    const MatrixXd& V_env,
    const MatrixXi& F_env,
    const std::vector<std::string>& tag_names,
    const std::string& curve_name,
    const MatrixXi& E_tagged,
    const MatrixSi& E_tags,
    const std::vector<std::string>& edge_tag_names,
    const MatrixSi& E_orientation,
    const std::vector<size_t>& point_vids,
    const MatrixXr& V_exact)
{
    // assert dimensions
    assert(V.cols() == 2);
    assert(V_exact.size() == 0 || (V_exact.rows() == V.rows() && V_exact.cols() == 2));
    assert(F.cols() == 3);
    assert(F.rows() == F_tags.rows());
    assert((V_env.rows() == 0) || (V_env.cols() == 2));
    assert((F_env.rows() == 0) || (F_env.cols() == 2)); // edges, envelope
    m_tags_count = F_tags.cols() + 1; // + 1 for ambient

    // initialize connectivity
    init(F);
    assert(check_mesh_connectivity_validity());
    m_vertex_attribute.resize(V.rows());
    m_edge_attribute.resize(3 * F.rows());
    m_face_attribute.resize(F.rows());

    // set envelope data
    if (V_env.rows() > 0) {
        logger().info(
            "Envelope ({} vertices, {} edges) found. will be retained in output.",
            V_env.rows(),
            F_env.rows());
        m_has_envelope = true;
        m_V_envelope = V_env;
        m_F_envelope = F_env;
    }

    // set tag string/id maps. Internally, ambient is explicit
    m_tag_id_to_name[0] = "ambient";
    m_tag_name_to_id["ambient"] = 0;
    for (int64_t i = 0; i < tag_names.size(); i++) {
        m_tag_id_to_name[i + 1] = tag_names[i];
        m_tag_name_to_id[tag_names[i]] = i + 1;
    }

    // add any new tags to map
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

    // The curve group is registered as a tag so an OPEN curve can be selected as the input
    // complex; a selection (offsets) is otherwise an expression over face tags. Membership is
    // decided geometrically below: triwild writes its curves with their own vertices, nothing
    // matches by index, so an edge inside the polyline's tube (the eps the tag envelopes use)
    // carries it.
    if (F_env.rows() > 0) {
        m_curve_V = V_env;
        m_curve_E = F_env;
        std::string name = curve_name.empty() ? "curve" : curve_name;
        while (m_tag_name_to_id.count(name)) name += "_";
        m_curve_tag = int64_t(m_tag_id_to_name.size());
        m_tag_id_to_name[m_curve_tag] = name;
        m_tag_name_to_id[name] = m_curve_tag;
        m_tags_count++;
    }
    // Edge tags (a triangle mesh's edge block): each a tag id past every other, with a boundary
    // label and a tube of its own (build_boundary_envelopes()), as the curve group's -- the 2D twin
    // of 3D's face tags (TopoOffsetTetMesh::init_from_image()), held as every tracked boundary is
    // -- and selectable by its name (m_edge_tag_bit) unless a triangle tag, an output tag or the
    // curve group already has it, as triwild names an input's region and its curve alike: the
    // name then selects the region. No triangle tag (m_tags_count stays).
    m_edge_tag_bit.clear();
    m_edge_tag_id.clear();
    for (size_t j = 0; j < edge_tag_names.size(); ++j) {
        const int64_t id = int64_t(m_tag_id_to_name.size());
        m_tag_id_to_name[id] = edge_tag_names[j];
        m_edge_tag_id.push_back(id);
        if (m_tag_name_to_id.count(edge_tag_names[j])) continue;
        m_tag_name_to_id[edge_tag_names[j]] = id;
        m_edge_tag_bit[id] = int(j);
    }

    // One boundary label per input tag, ambient included, in id order. Assigned here, once the
    // maps are complete and before init_surfaces_and_boundaries() seeds the vertex labels. Tags
    // introduced later (the band's output tag) get no label: boundary membership is a property of
    // the input partition, which is why the labels are propagated rather than recomputed from
    // current tags. Until 2026-11 one bit of a 64-bit mask each, at most 62 input tags.
    if (m_tag_id_to_name.size() > max_labels) {
        log_and_throw_error(
            "Per-tag boundary envelopes support at most {} input tags, got {}",
            max_labels,
            m_tag_id_to_name.size());
    }
    m_tag_label.clear();
    for (const auto& [tag_id, name] : m_tag_id_to_name) {
        const LabelId label = LabelId(m_tag_label.size());
        m_tag_label[tag_id] = label;
    }

    // propagate tags to faces
    auto faces = get_faces();
    for (const Tuple& f : faces) {
        size_t f_id = f.fid(*this);
        for (int j = 0; j < F_tags.cols(); j++) {
            if (F_tags.coeff(f_id, j) == 1) {
                m_face_attribute[f_id].tags.insert(j + 1);
            }
        }
        // The background: a triangle with no tag but overlays (the input's own ambient column was
        // dropped by the reader, io::read_cell_tags()). As in 3D.
        if (!has_body(m_face_attribute[f_id].tags)) m_face_attribute[f_id].tags.insert(0);
    }

    // check for no ambient overlap
    assert(ambient_assert());

    // Set position of verts. Through set_vertex_position(), not by assigning m_posf alone: m_pos
    // and m_is_rounded must be filled too, or is_inverted() takes the rational path against a
    // default (0,0), reports every face incident to an input vertex inverted, and smooth_before()
    // then silently refuses every original input vertex.
    // The exact positions when an earlier run handed them on (V_exact), as in 3D.
    auto verts = get_vertices();
    for (const Tuple& v : verts) {
        size_t v_id = v.vid(*this);
        if (V_exact.size() != 0) {
            set_exact_vertex_position(v_id, Vector2r(V_exact.row(v_id)));
        } else {
            set_vertex_position(v_id, Vector2d(V.row(v_id)));
        }
    }

    // Edge tags, the tagged curves of a triangle mesh's edge block, on the edges' input sets, as
    // the 3D face tags (TopoOffsetTetMesh::init_from_image()): the construction's splits and the
    // optimization's operations carry them, and the output writes them back as its edge block.
    // Tracked and held in their tubes (init_surfaces_and_boundaries()), as 3D's face tags since
    // 2026-11-05. Until 2026-11-11 they were not tracked, no 2D offset running the optimization:
    // MEASURED (p offset to 0.2, edge tags on y = 0.25 and y = 0.5), after 1 turn the curve at
    // 0.25 was 0.043 off its line (15 envelope_size), after 3 turns 0.103 and the other 0.034.
    // Until 2026-11 manifold_extraction refused them, and the 2D mesh took none.
    m_edge_tag_names = edge_tag_names;
    for (Eigen::Index r = 0; r < E_tagged.rows(); ++r) {
        const std::array<size_t, 2> vids = {{size_t(E_tagged(r, 0)), size_t(E_tagged(r, 1))}};
        const auto edge = try_tuple_from_edge(vids);
        if (!edge) log_and_throw_error("Tagged edge {} is not an edge of the triangle mesh", r);
        LabelIds set;
        for (Eigen::Index j = 0; j < E_tags.cols(); ++j)
            if (E_tags.coeff(r, j) != 0) set.insert(LabelId(j));
        auto& attr = m_edge_attribute[std::get<1>(*edge)];
        attr.labels_mut().merge(set);
        io::orient_tagged_row(attr, vids, set, E_orientation, r);
    }
    // Point labels, the input points' (a tagged mesh's point block), as in 3D: bit j is
    // m_point_names[j], set by the caller before this, each name a tag id a selection (offsets)
    // can name (m_point_tag_bit), past every other tag. After m_tag_label, above: a point label
    // bounds no region, and takes no boundary label. A name a triangle tag or the curve group has
    // keeps apart (see m_point_tag_bit; 3D refuses it). Until 2026-11 the 2D offset selected no
    // point. One name is one input, as in 3D: a curve input's vertices on no segment are its
    // points, so a label an edge tag also has shares its id, and selecting it selects both.
    for (size_t j = 0; j < m_point_names.size(); ++j) {
        const std::string& name = m_point_names[j];
        int64_t id;
        if (const auto it = m_tag_name_to_id.find(name); it != m_tag_name_to_id.end()) {
            if (!m_edge_tag_bit.count(it->second)) {
                logger().info(
                    "Point label {} is also a triangle tag or the curve group: its points are "
                    "held, and the name selects the region",
                    name);
                continue;
            }
            id = it->second;
        } else {
            id = int64_t(m_tag_id_to_name.size());
            m_tag_id_to_name[id] = name;
            m_tag_name_to_id[name] = id;
        }
        m_point_tag_bit[id] = int(j);
    }
    // Each input point's vertex carries its label (VertexExtra2d::point_inputs) until
    // hold_curves_and_points() anchors it, as in 3D: the vertex ids change before then
    // (consolidate_mesh()).
    if (m_input_point_labels.size() != point_vids.size()) {
        log_and_throw_error(
            "{} input points, {} labels",
            point_vids.size(),
            m_input_point_labels.size());
    }
    for (size_t k = 0; k < point_vids.size(); ++k) {
        const int bit = m_input_point_labels[k];
        if (bit < 0 || bit >= int(max_labels) || size_t(bit) >= m_point_names.size()) {
            log_and_throw_error(
                "Input point {}: label {} of {} names, in {} bits",
                k,
                bit,
                m_point_names.size(),
                max_labels);
        }
        m_vertex_extra[point_vids[k]].point_inputs.insert(LabelId(bit));
    }

    // Once at load too, before the masks are seeded: init_surfaces_and_boundaries() reads on_curve
    // to put the curve group's edges in its tube, and a curve that bounds no region is held by
    // nothing otherwise. label_input_complex() re-derives it afterwards.
    classify_curve_edges();
    init_surfaces_and_boundaries();
}


void TopoOffsetTriMesh::init_surfaces_and_boundaries()
{
    const auto edges = get_edges();
    logger().info("E = {}", edges.size());

    // Which edges are tracked region boundaries: an interior edge whose two faces carry different
    // tag sets, or an edge on the curve group or of an edge tag. Not the wall (no opposite face):
    // the box rule holds it, as in triwild and simwild, and the driver refuses a mesh whose
    // boundary is not the box's (require_box_boundary()). As 3D's face_is_tag_boundary(). These
    // flags are topology the operations maintain. Which tube holds an edge, and the vertex masks,
    // are build_boundary_envelopes()'s.
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        const bool on_curve = m_edge_extra[eid].on_curve || edge_has_any_tag(eid);
        const std::optional<Tuple> f_opp = e.switch_face(*this);
        // The wall bounds no second region.
        const bool tag_boundary = f_opp && m_face_attribute[e.fid(*this)].tags !=
                                               m_face_attribute[f_opp->fid(*this)].tags;
        if (!tag_boundary && !on_curve) continue;
        m_edge_attribute[eid].m_is_surface_fs = true;
        const size_t v1 = e.vid(*this);
        const size_t v2 = e.switch_vertex(*this).vid(*this);
        // Every tracked edge is a region boundary, the wall being none: until 2026-11-30 a wall
        // edge was tracked too, and its vertices were kept off m_is_on_region here. As in 3D.
        for (const size_t v : {v1, v2}) m_vertex_extra[v].m_is_on_region = true;
        m_vertex_attribute[v1].m_is_on_surface = true;
        m_vertex_attribute[v2].m_is_on_surface = true;
    }
    // Always, as 3D's build_envelopes(), even with no region boundary to hold: it also sets the
    // envelope eps, which the anchors of the input points and curve ends are sized by. Until
    // 2026-11-30 the tracked wall meant there always was a tracked edge.
    build_boundary_envelopes("load");
    // The region sides from the input partition as loaded, before the march, as 3D builds them
    // in build_envelopes().
    if (m_offset_params.star_retreat) build_region_sides();

    // track bounding box. box_min/box_max are only set by Parameters::init(), which a mesh built
    // from a default-constructed Parameters never calls -- skip rather than index out of bounds.
    //
    // on_bbox_faces carries which wall (2k / 2k+1 for the min / max side of axis k), not merely
    // that there is one, so the split's set_intersection of its endpoints can tell a corner vertex
    // from an edge one, exactly as in 3D.
    if (m_offset_params.box_min.size() >= 2 && m_offset_params.box_max.size() >= 2) {
        for (const Tuple& e : edges) {
            if (e.switch_face(*this)) continue; // interior: not on the wall
            const size_t v1 = e.vid(*this);
            const size_t v2 = e.switch_vertex(*this).vid(*this);
            int on_bbox = -1;
            for (int k = 0; k < 2; ++k) {
                if (m_vertex_attribute[v1].m_posf[k] == m_offset_params.box_min[k] &&
                    m_vertex_attribute[v2].m_posf[k] == m_offset_params.box_min[k]) {
                    on_bbox = k * 2;
                    break;
                }
                if (m_vertex_attribute[v1].m_posf[k] == m_offset_params.box_max[k] &&
                    m_vertex_attribute[v2].m_posf[k] == m_offset_params.box_max[k]) {
                    on_bbox = k * 2 + 1;
                    break;
                }
            }
            if (on_bbox < 0) {
                continue;
            }
            m_edge_attribute[e.eid(*this)].m_is_bbox_fs = on_bbox;
            for (const size_t vid : {v1, v2}) {
                m_vertex_attribute[vid].on_bbox_faces.push_back(on_bbox);
            }
        }
        for (const Tuple& v : get_vertices()) {
            wmtk::vector_unique(m_vertex_attribute[v.vid(*this)].on_bbox_faces);
        }
    }
}


std::string TopoOffsetTriMesh::envelope_key_name(const int64_t tag) const
{
    const auto it = m_tag_id_to_name.find(tag);
    return it == m_tag_id_to_name.end() ? fmt::format("tag#{}", tag) : it->second;
}

void TopoOffsetTriMesh::build_boundary_envelopes(const char* when)
{
    m_envelope_eps = m_offset_params.envelope_size;
    // Always the exact envelope, as in 3D (build_envelopes()). An eps that is not a positive
    // length has no exact tube to build, and is an error, where it used to switch to the sampled
    // envelope.
    if (!(std::isfinite(m_envelope_eps) && m_envelope_eps > 0.)) {
        log_and_throw_error(
            "envelope_size {} is not a valid envelope half-width (finite and > 0); set "
            "envelope_size or envelope_size_rel to a positive length",
            m_envelope_eps);
    }

    // Fresh: every vertex's labels from the tracked edges as they stand, nothing carried over.
    for (const Tuple& v : get_vertices()) m_vertex_extra[v.vid(*this)].m_boundary_labels.clear();

    std::map<int64_t, std::vector<Eigen::Vector2i>> buckets;
    size_t n_tracked = 0;
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        // Region-class tracked edges only: the front has its own tube.
        if (!m_edge_attribute[eid].m_is_surface_fs || edge_is_offset(eid)) continue;
        ++n_tracked;
        const std::optional<Tuple> f_opp = e.switch_face(*this);
        CellTag keys;
        // Whose boundary this edge is. Interior edge: every tag on exactly one side (the
        // symmetric difference; a tag present on both sides has no boundary here). The curve
        // group's edges are in its tube too, and an edge tag's in its own. An edge without a
        // second face bounds no region: the wall is the box rule's and never tracked, and a
        // tracked one -- a curve or edge tag on the boundary -- the driver refuses
        // (require_box_boundary()). As 3D's build_envelopes().
        if (m_edge_extra[eid].on_curve) keys.insert(m_curve_tag);
        for (size_t j = 0; j < m_edge_tag_id.size(); ++j) {
            if (edge_has_tag(eid, int(j))) keys.insert(m_edge_tag_id[j]);
        }
        if (f_opp) {
            const auto& tag0 = m_face_attribute[e.fid(*this)].tags;
            const auto& tag1 = m_face_attribute[f_opp->fid(*this)].tags;
            std::set_symmetric_difference(
                tag0.begin(),
                tag0.end(),
                tag1.begin(),
                tag1.end(),
                std::inserter(keys, keys.begin()));
        }
        // An output tag keeps its tube like any tag: the tubes are built once, before the band
        // exists, and the front is skipped above. Until 2026-11-30 the output tags were dropped
        // here (from the late rebuild of bd4f1a492d, since removed), so an input tag the band also
        // writes -- an overlay box the dragon's band writes -- had its boundary held by nothing.
        const size_t v1 = e.vid(*this);
        const size_t v2 = e.switch_vertex(*this).vid(*this);
        const LabelIds labels = tag_label_set(keys);
        for (const size_t v : {v1, v2}) m_vertex_extra[v].m_boundary_labels.merge(labels);
        // ... and the edge's own, which hold it (surface_envelope_for_edge()): the operations
        // carry them with the rest of its attributes, as 3D's face labels (assign_face_labels()).
        set_held_labels(m_edge_attribute[eid], labels);
        for (const int64_t t : keys) buckets[t].emplace_back(int(v1), int(v2));
    }

    std::vector<Eigen::Vector2d> tempV(vert_capacity());
    for (size_t i = 0; i < vert_capacity(); ++i) tempV[i] = m_vertex_attribute[i].m_posf;

    m_tag_envelopes.clear();
    {
        std::lock_guard<std::mutex> lock(m_isect_mutex);
        m_offset_isect_cache.clear();
    }
    std::vector<std::shared_ptr<Envelope>> members;
    std::string per_tag_log;
    for (const auto& [tag, bucket] : buckets) {
        if (bucket.empty()) continue;
        auto env = std::make_shared<Envelope>(/*exact=*/true);
        env->init(tempV, bucket, m_envelope_eps);
        m_tag_envelopes[tag] = env;
        members.push_back(env);
        per_tag_log += fmt::format(" {}:{}", envelope_key_name(tag), bucket.size());
    }
    // The tubes by label, for the per-simplex dispatch (envelope_for_labels()): a tag without a
    // tube is a null member. set() drops the intersections built so far.
    {
        std::vector<std::shared_ptr<Envelope>> by_label(m_tag_label.size());
        for (const auto& [tag, env] : m_tag_envelopes) {
            const auto it = m_tag_label.find(tag);
            if (it != m_tag_label.end()) by_label[it->second] = env;
        }
        m_tag_label_envelopes.set(std::move(by_label));
    }
    // The base's pointer survives as the union of the members -- inside any tube -- because
    // the shared engine's direct uses of it ask exactly that question. Everything else
    // dispatches per simplex through envelope_for_labels().
    m_envelope = members.empty() ? nullptr : std::make_shared<UnionEnvelope>(std::move(members));

    logger().info(
        "\t[envelopes @ {}] per tag: {} region-boundary segments tracked, eps {:.6g}, EXACT |{}",
        when,
        n_tracked,
        m_envelope_eps,
        per_tag_log);
}

void TopoOffsetTriMesh::build_region_sides()
{
    // See the declaration; 3D's, one dimension down: every tracked edge with a triangle on each
    // side, once per tag one side carries and the other lacks, its normal out of that side.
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
                if (t <= 0 || out.count(t)) continue;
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
        for (const auto& ev : es.first) {
            Eigen::Vector2i seg;
            for (int i = 0; i < 2; ++i) {
                auto [it, fresh] = local.emplace(ev[size_t(i)], int(R.V.size()));
                if (fresh) R.V.push_back(m_vertex_attribute[ev[size_t(i)]].m_posf);
                seg[i] = it->second;
            }
            R.E.push_back(seg);
        }
        R.edge_n = es.second;
        R.vert_n.assign(R.V.size(), Vector2d::Zero());
        for (size_t i = 0; i < R.E.size(); ++i) {
            for (int a = 0; a < 2; ++a) R.vert_n[size_t(R.E[i][a])] += R.edge_n[i];
        }
        R.env = std::make_shared<Envelope>(/*exact=*/true);
        R.env->init(R.V, R.E, m_envelope_eps);
        logger().info(
            "\t[region sides] face tag {}: {} boundary segments, oriented out of the region",
            tag,
            R.E.size());
        m_region_sides.push_back(std::move(R));
    }
    // The chart sources: each region side's segments, and those of the curve group and of each
    // edge tag, which bound no region (a held curve with one tag set on both sides).
    m_chart_sources.clear();
    for (const RegionSide& R : m_region_sides) m_chart_sources.push_back({R.env, R.V, R.E});
    std::map<int64_t, std::vector<std::array<size_t, 2>>> curves; // -1: the curve group
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        if (!m_edge_attribute[eid].m_is_surface_fs) continue;
        if (m_edge_extra[eid].on_curve) curves[-1].push_back(get_edge_vids(e));
        for (size_t j = 0; j < m_edge_tag_id.size(); ++j)
            if (edge_has_tag(eid, int(j))) curves[int64_t(j)].push_back(get_edge_vids(e));
    }
    for (const auto& [key, es] : curves) {
        ChartSource C;
        std::map<size_t, int> local;
        for (const auto& ev : es) {
            Eigen::Vector2i seg;
            for (int i = 0; i < 2; ++i) {
                auto [it, fresh] = local.emplace(ev[size_t(i)], int(C.V.size()));
                if (fresh) C.V.push_back(m_vertex_attribute[ev[size_t(i)]].m_posf);
                seg[i] = it->second;
            }
            C.E.push_back(seg);
        }
        C.env = std::make_shared<Envelope>(/*exact=*/true);
        C.env->init(C.V, C.E, m_envelope_eps);
        logger().info(
            "\t[chart sources] {}: {} segments",
            key < 0 ? std::string("the curve group") : fmt::format("edge tag {}", key),
            C.E.size());
        m_chart_sources.push_back(std::move(C));
    }
}

double TopoOffsetTriMesh::region_excess(const size_t vid, const Vector2d& p) const
{
    // See the declaration; 3D's, the nearest feature a polyline vertex or a segment.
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

bool TopoOffsetTriMesh::smoothing_position_is_allowed(const size_t vid, const Vector2d& p) const
{
    // See the declaration. The excess where the move started, recorded by smooth_before().
    if (!TriOptimizerMesh::smoothing_position_is_allowed(vid, p)) return false;
    if (m_region_sides.empty()) return true;
    if (region_excess(vid, p) > std::max(0., m_region_excess_pre.local())) {
        ++m_region_side_refused;
        return false;
    }
    return true;
}

void TopoOffsetTriMesh::mark_input_complex_vertices()
{
    // The only place the input complex is known: this runs after label_input_complex() has
    // evaluated the selection, whereas init_surfaces_and_boundaries() runs earlier and can only
    // see region boundaries -- which is why m_is_on_region, set there, is not this. Keys on the
    // vertex label, so a filled complex, a curve and an isolated point are all covered.
    size_t n = 0;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        const bool on_input = m_vertex_extra[vid].label == 1;
        m_vertex_extra[vid].m_is_on_input = on_input;
        n += on_input ? 1 : 0;
    }
    logger().info("\tInput-complex vertices: {}", n);
}


bool TopoOffsetTriMesh::ambient_assert()
{
    // A triangle carries ambient (tag 0) iff it carries no body tag: no tag but overlays.
    for (const Tuple& f : get_faces()) {
        const CellTag& tags = m_face_attribute[f.fid(*this)].tags;
        if ((tags.count(0) != 0) == has_body(tags)) return false;
    }
    return true;
}

bool TopoOffsetTriMesh::has_body(const CellTag& tag) const
{
    for (const int64_t id : tag)
        if (id != 0 && !m_overlay_tag_ids.count(id)) return true;
    return false;
}

void TopoOffsetTriMesh::init_overlays()
{
    // As in 3D (TopoOffsetTetMesh::init_overlays()).
    m_overlay_tag_ids.clear();
    for (const std::string& name : m_overlay_tag_names) {
        const auto it = m_tag_name_to_id.find(name);
        if (it == m_tag_name_to_id.end() || name == "ambient")
            log_and_throw_error("overlay tag {} is no tag of the mesh's cells", name);
        m_overlay_tag_ids.insert(it->second);
    }
    // Read by protected_kept(): an overlay is a protected tag wherever the offset reads those.
    m_offset_params.overlay_tag_ids = m_overlay_tag_ids;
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


void TopoOffsetTriMesh::classify_curve_edges()
{
    // See the declaration. Idempotent: every edge is answered, so a stale true is cleared.
    if (m_curve_tag < 0 || m_curve_E.rows() == 0) return;
    const double eps = m_offset_params.envelope_size;
    if (!(std::isfinite(eps) && eps > 0.)) {
        logger().warn(
            "\tCurve group '{}': no valid envelope_size to classify edges by; no edge carries it",
            m_tag_id_to_name[m_curve_tag]);
        return;
    }
    std::vector<Eigen::Vector2d> cv(m_curve_V.rows());
    for (int i = 0; i < m_curve_V.rows(); ++i) cv[i] = m_curve_V.row(i).head<2>();
    std::vector<Eigen::Vector2i> ce(m_curve_E.rows());
    for (int i = 0; i < m_curve_E.rows(); ++i)
        ce[i] = Eigen::Vector2i(m_curve_E(i, 0), m_curve_E(i, 1));
    Envelope curve(/*exact=*/true);
    curve.init(cv, ce, eps);
    size_t n_on = 0;
    for (const Tuple& e : get_edges()) {
        const Vector2d p = m_vertex_attribute[e.vid(*this)].m_posf;
        const Vector2d q = m_vertex_attribute[e.switch_vertex(*this).vid(*this)].m_posf;
        const bool on = !curve.is_outside(std::array<Vector2d, 2>{{p, q}});
        m_edge_extra[e.eid(*this)].on_curve = on;
        n_on += on ? 1 : 0;
    }
    logger().info(
        "\tCurve group '{}' (tag {}): {} polyline segments; {} of the mesh's edges lie inside its "
        "tube (eps {:.6g}) and carry the tag",
        m_tag_id_to_name[m_curve_tag],
        m_curve_tag,
        m_curve_E.rows(),
        n_on,
        eps);
}

bool TopoOffsetTriMesh::vertex_has_point(const size_t vid, const int bit) const
{
    // See the declaration.
    if (!m_points_held) return m_vertex_extra[vid].point_inputs.contains(LabelId(bit));
    if (!m_track_feature_points) return false;
    const size_t f = m_feature_point_attribute[vid].m_feature_point_id;
    return f < m_feature_point_inputs.size() && m_feature_point_inputs[f].contains(LabelId(bit));
}

void TopoOffsetTriMesh::label_input_complex()
{
    classify_curve_edges(); // the mesh may have been refined since the last call
    const std::vector<Parameters::Offset>& offsets = m_offset_params.offsets;
    if (offsets.empty()) log_and_throw_error("offsets: no offset to make");

    // Each entry is labelled alone, on cleared labels, and the input complex is the union of the
    // entries'. An entry's selection S is what label_offset() labels; its complex is S for Out
    // and S's boundary for In and Both (boundary_of_labels()), so an In entry's complex is the
    // boundary it grows from, not every face outside it. The entries are independent offsets:
    // two whose selections share a face are refused; two that share a vertex touch, each growing
    // from its own complex, and a vertex two selections share must be on both complexes. As in
    // 3D, whose face-tag entries also replace on_sheet by their tag's faces; 2D's curve group is
    // classified once (classify_curve_edges()) and no entry changes it.
    using Direction = Parameters::Offset::Direction;
    const std::vector<Tuple> faces = get_faces(), edges = get_edges(), verts = get_vertices();
    std::vector<size_t> union_f, union_e;
    std::vector<int> owner(vert_capacity(), -1);
    // Per face and per vertex: the first entry whose whole selection holds it, for the check.
    std::vector<int> face_sel(tri_capacity(), -1), vertex_sel(vert_capacity(), -1);
    std::map<std::pair<size_t, size_t>, std::array<size_t, 2>> shared; // (j, k) -> faces, verts
    std::map<size_t, std::vector<size_t>> sel_entries; // a vertex several selections hold: those
    m_offset_has_faces.assign(offsets.size(), false);
    m_offset_dropped.assign(offsets.size(), false);
    m_shared_vertex_entries.clear();
    m_entry_complex.assign(offsets.size(), EntryComplex());
    for (size_t k = 0; k < offsets.size(); ++k) {
        for (const Tuple& f : faces) m_face_extra[f.fid(*this)].label = 0;
        for (const Tuple& e : edges) m_edge_extra[e.eid(*this)].label = 0;
        for (const Tuple& v : verts) m_vertex_extra[v.vid(*this)].label = 0;
        label_offset(k);
        for (const Tuple& f : faces) {
            if (m_face_extra[f.fid(*this)].label != 0) m_offset_has_faces[k] = true;
        }
        const Direction direction = m_offset_params.direction(k);
        if (direction == Direction::In && !m_offset_has_faces[k]) {
            // Nothing to grow into. Dropped before the check below, so it touches nothing.
            logger().warn(
                "offsets[{}] ('{}'): direction 'in', but the selection has no faces (a curve or "
                "points); the offset is dropped",
                k,
                offsets[k].selection);
            m_offset_dropped[k] = true;
            continue;
        }
        // The whole selection, for the check below.
        for (const Tuple& f : faces) {
            const size_t fid = f.fid(*this);
            if (m_face_extra[fid].label == 0) continue;
            if (face_sel[fid] >= 0) {
                ++shared[{size_t(face_sel[fid]), k}][0];
            } else {
                face_sel[fid] = int(k);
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
        // In and Both grow from S's boundary; S itself is read off the faces' tags from here on
        // (face_in_selection()). A selection without faces is all boundary.
        if (direction != Direction::Out && m_offset_has_faces[k]) {
            const BoundaryFlags b = boundary_of_labels();
            for (const Tuple& f : faces) m_face_extra[f.fid(*this)].label = 0;
            for (const Tuple& e : edges) m_edge_extra[e.eid(*this)].label = b.edge[e.eid(*this)];
            for (const Tuple& v : verts) {
                m_vertex_extra[v.vid(*this)].label = b.vertex[v.vid(*this)];
            }
        }
        for (const Tuple& f : faces) {
            if (m_face_extra[f.fid(*this)].label == 1) union_f.push_back(f.fid(*this));
        }
        for (const Tuple& e : edges) {
            if (m_edge_extra[e.eid(*this)].label == 1) union_e.push_back(e.eid(*this));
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
        // entries touch: its label-1 edges and vertices off the closure of its own label-1 faces.
        // As in 3D.
        {
            size_t n_edges = 0;
            for (const Tuple& e : edges) n_edges = std::max(n_edges, e.eid(*this) + 1);
            std::vector<char> in_face_edge(n_edges, 0), in_face_vert(vert_capacity(), 0);
            for (const Tuple& f : faces) {
                const size_t fid = f.fid(*this);
                if (m_face_extra[fid].label != 1) continue;
                for (int j = 0; j < 3; ++j) {
                    const Tuple e = tuple_from_edge(fid, j);
                    in_face_edge[e.eid(*this)] = 1;
                }
                for (const size_t v : oriented_tri_vids(fid)) in_face_vert[v] = 1;
            }
            EntryComplex& c = m_entry_complex[k];
            for (const Tuple& e : edges) {
                const size_t eid = e.eid(*this);
                if (m_edge_extra[eid].label != 1 || in_face_edge[eid]) continue;
                std::array<size_t, 2> key{{e.vid(*this), e.switch_vertex(*this).vid(*this)}};
                std::sort(key.begin(), key.end());
                c.edges.insert(key);
            }
            for (const Tuple& v : verts) {
                const size_t vid = v.vid(*this);
                if (m_vertex_extra[vid].label == 1 && !in_face_vert[vid]) c.vertices.insert(vid);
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
    // Two selections are permissible together if they share no face (the spec); the pair
    // checked first is the first that fails. As in 3D.
    for (const auto& [jk, counts] : shared) {
        const auto [j, k] = jk;
        if (counts[0] > 0) {
            log_and_throw_error(
                "offsets[{}] ('{}') and offsets[{}] ('{}') share {} faces: two selections may "
                "share no cell",
                j,
                offsets[j].selection,
                k,
                offsets[k].selection,
                counts[0]);
        }
    }
    // A vertex two selections share is on both complexes, not inside an In or Both selection.
    // As in 3D.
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
    // one entry's (edge_entry()), and so is each band face (band_face_entry(), face_piece()).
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
    for (const size_t f : union_f) m_face_extra[f].label = 1;
    for (const size_t e : union_e) m_edge_extra[e].label = 1;
    for (const Tuple& v : verts) {
        const size_t vid = v.vid(*this);
        m_vertex_extra[vid].label = owner[vid] >= 0 ? 1 : 0;
        m_vertex_extra[vid].offset = owner[vid];
    }
    // A single body's state (m_singlebody, m_single_tag) is one entry's: several are no single
    // body, which the passes that need one refuse. As in 3D.
    if (offsets.size() > 1) m_singlebody = false;
    mark_input_complex_vertices();
}

void TopoOffsetTriMesh::label_offset(const size_t k)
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

    if (single_body) { // single body mode
        m_singlebody = true;
        m_single_tag = *tags_involved.begin();
        if (m_single_tag == m_curve_tag) {
            // The curve is the complex: its edges and their vertices, no faces. The band then
            // grows on both sides of it, which is the offset of a curve, open or closed: Out and
            // Both are the same, and In, which has no face to grow into, drops the offset
            // (label_input_complex()).
            size_t n = 0;
            for (const Tuple& e : get_edges()) {
                const size_t e_id = e.eid(*this);
                if (!m_edge_extra[e_id].on_curve) continue;
                m_edge_extra[e_id].label = 1;
                m_vertex_extra[e.vid(*this)].label = 1;
                m_vertex_extra[e.switch_vertex(*this).vid(*this)].label = 1;
                ++n;
            }
            logger().info(
                "Using the curve group '{}' as the complex: {} edges",
                m_tag_id_to_name[m_single_tag],
                n);
            if (n == 0)
                log_and_throw_error(
                    "offsets[{}].selection names the curve group but no mesh edge lies on it",
                    k);
            return;
        }
        const auto edge_bit = m_edge_tag_bit.find(m_single_tag);
        const auto point_bit = m_point_tag_bit.find(m_single_tag);
        if (edge_bit != m_edge_tag_bit.end() || point_bit != m_point_tag_bit.end()) {
            // An edge tag, a point label, or both under one name: its edges and its points
            // exactly, and their vertices -- a curve or point offset's input. The band grows all
            // around it. As in 3D (TopoOffsetTetMesh::label_offset()), whose face tags are 2D's
            // edge tags, selected as the curve group is.
            size_t n = 0, n_points = 0;
            if (edge_bit != m_edge_tag_bit.end()) {
                for (const Tuple& e : get_edges()) {
                    const size_t e_id = e.eid(*this);
                    if (!edge_has_tag(e_id, edge_bit->second)) continue;
                    m_edge_extra[e_id].label = 1;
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
                    "offsets[0].selection names {} but no mesh edge or vertex carries it",
                    m_tag_id_to_name[m_single_tag]);
            mark_input_complex_vertices();
            return;
        }

        // A face tag: its faces and their edges and vertices, whatever the direction --
        // label_input_complex() takes the boundary for In and Both. (Until 2026-11 the run-wide
        // offset_in and offset_out chose here between the faces, their boundary, and every face
        // outside them, which two inward entries always shared.) As in 3D.
        for (const Tuple& f : get_faces()) {
            const size_t f_id = f.fid(*this);
            if (m_face_attribute[f_id].tags.count(m_single_tag) == 0) continue;
            m_face_extra[f_id].label = 1;
            m_edge_extra[f.eid(*this)].label = 1;
            m_edge_extra[f.switch_edge(*this).eid(*this)].label = 1;
            m_edge_extra[f.switch_vertex(*this).switch_edge(*this).eid(*this)].label = 1;
            m_vertex_extra[f.vid(*this)].label = 1;
            m_vertex_extra[f.switch_vertex(*this).vid(*this)].label = 1;
            m_vertex_extra[f.switch_edge(*this).switch_vertex(*this).vid(*this)].label = 1;
        }
    } else { // not single body mode. must evaluate expression
        // A simplex's tags: its triangles' tags, and the tags that sit on lower simplices -- an
        // edge's edge tags and curve group (on_curve), a vertex's point labels -- on it or on an
        // edge it bounds. So an edge tag, the curve group or a point label means in an expression
        // what it means alone: "p | q" is both points, "curve | a" the curve and the region. As
        // in 3D (TopoOffsetTetMesh::label_offset()), one dimension down: 3D's face tags and
        // surface group are 2D's edge tags and curve group, 3D's edge tags and point labels 2D's
        // point labels. Until 2026-11 none of them in an expression selected anything, silently.
        std::map<size_t, CellTag> own_e, own_v; // the non-cell tags on each simplex
        for (const Tuple& e : get_edges()) {
            const size_t e_id = e.eid(*this);
            CellTag ids;
            if (m_curve_tag >= 0 && m_edge_extra[e_id].on_curve) ids.insert(m_curve_tag);
            for (const auto& [id, bit] : m_edge_tag_bit) {
                if (edge_has_tag(e_id, bit)) ids.insert(id);
            }
            if (ids.empty()) continue;
            own_e[e_id].insert(ids.begin(), ids.end());
            own_v[e.vid(*this)].insert(ids.begin(), ids.end());
            own_v[e.switch_vertex(*this).vid(*this)].insert(ids.begin(), ids.end());
        }
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            for (const auto& [id, bit] : m_point_tag_bit) {
                if (vertex_has_point(vid, bit)) own_v[vid].insert(id);
            }
        }
        const auto add_own = [](CellTag& tags, const std::map<size_t, CellTag>& own, size_t id) {
            const auto it = own.find(id);
            if (it != own.end()) tags.insert(it->second.begin(), it->second.end());
        };

        // label faces
        auto faces = get_faces();
        for (const Tuple& f : faces) {
            size_t f_id = f.fid(*this);
            if (expr->eval(m_face_attribute[f_id].tags)) {
                m_face_extra[f_id].label = 1;
                // propagate to edges and verts in tri
                m_edge_extra[f.eid(*this)].label = 1;
                m_edge_extra[f.switch_edge(*this).eid(*this)].label = 1;
                m_edge_extra[f.switch_vertex(*this).switch_edge(*this).eid(*this)].label = 1;
                m_vertex_extra[f.vid(*this)].label = 1;
                m_vertex_extra[f.switch_vertex(*this).vid(*this)].label = 1;
                m_vertex_extra[f.switch_edge(*this).switch_vertex(*this).vid(*this)].label = 1;
            }
        }

        // label edges
        auto edges = get_edges();
        for (const Tuple& e : edges) {
            size_t e_id = e.eid(*this);
            if (m_edge_extra[e_id].label == 1) {
                continue;
            }

            CellTag adj_tags = m_face_attribute[e.fid(*this)].tags;
            add_own(adj_tags, own_e, e_id);
            auto other = e.switch_face(*this);
            if (other) {
                for (const int64_t& tag : m_face_attribute[other.value().fid(*this)].tags) {
                    adj_tags.insert(tag);
                }
            }

            if (expr->eval(adj_tags)) {
                m_edge_extra[e_id].label = 1;
                // propagate to vertices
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

            CellTag adj_tags;
            add_own(adj_tags, own_v, v_id);
            auto one_ring_fids = get_one_ring_fids_for_vertex(v_id);
            for (const size_t& f_id : one_ring_fids) {
                for (const int64_t& tag : m_face_attribute[f_id].tags) {
                    adj_tags.insert(tag);
                }
            }

            if (expr->eval(adj_tags)) {
                m_vertex_extra[v_id].label = 1;
            }
        }
    }
}

TopoOffsetTriMesh::BoundaryFlags TopoOffsetTriMesh::boundary_of_labels() const
{
    // See the declaration. Edges first, then vertices, each reading the ones above. As in 3D,
    // one dimension down.
    BoundaryFlags b;
    const std::vector<Tuple> edges = get_edges();
    size_t n_edges = 0;
    for (const Tuple& e : edges) n_edges = std::max(n_edges, e.eid(*this) + 1);
    b.edge.assign(n_edges, 0);
    b.vertex.assign(vert_capacity(), 0);
    const auto face_in = [&](const Tuple& f) { return m_face_extra[f.fid(*this)].label != 0; };

    // An edge of K: on the boundary unless both its faces are K's (the outside of the mesh is
    // outside K). Neither: an edge in no face of K.
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        if (m_edge_extra[eid].label == 0) continue;
        const std::optional<Tuple> o = e.switch_face(*this);
        b.edge[eid] = !(face_in(e) && o && face_in(*o));
    }
    // A vertex of K: on a boundary edge, or in no edge of K (a point).
    std::vector<char> in_edge(vert_capacity(), 0);
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        if (m_edge_extra[eid].label == 0) continue;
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


bool TopoOffsetTriMesh::empty_input_complex()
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


void TopoOffsetTriMesh::init_input_complex_bvh()
{
    // used a few times. just collect once
    auto faces = get_faces();
    auto edges = get_edges();
    auto verts = get_vertices();

    // to check if an edge is in closure of input complex faces
    std::map<simplex::Edge, bool> edge_in_closure;
    for (const Tuple& e : edges) {
        edge_in_closure[simplex_from_edge(e)] = false;
    }

    // to check if vertex is in closure of input complex faces and edges
    std::map<size_t, bool> vertex_in_closure;
    for (const Tuple& v : verts) {
        vertex_in_closure[v.vid(*this)] = false;
    }

    // Which input region each complex primitive belongs to is decided further down, once the
    // complex has been collected: a region is one connected piece of the input complex, not one
    // tag. See m_n_regions.
    // collect faces in input complex
    std::vector<simplex::Face> complex_faces;
    std::vector<size_t> complex_face_ids;
    for (const Tuple& f : faces) {
        size_t f_id = f.fid(*this);
        if (m_face_extra[f_id].label == 1) {
            size_t v0 = f.vid(*this);
            size_t v1 = f.switch_vertex(*this).vid(*this);
            size_t v2 = f.switch_edge(*this).switch_vertex(*this).vid(*this);
            complex_faces.emplace_back(v0, v1, v2);
            complex_face_ids.push_back(f_id);
            edge_in_closure[simplex::Edge(v0, v1)] = true;
            edge_in_closure[simplex::Edge(v1, v2)] = true;
            edge_in_closure[simplex::Edge(v0, v2)] = true;
            vertex_in_closure[v0] = true;
            vertex_in_closure[v1] = true;
            vertex_in_closure[v2] = true;
        }
    }

    // The faces' entries: the Out entry whose selection holds the face, where a corner is shared.
    std::vector<size_t> face_entry(complex_faces.size());
    for (size_t i = 0; i < complex_faces.size(); ++i) {
        const auto vs = complex_faces[i].vertices();
        face_entry[i] = offset_of(vs[0]);
        bool shared = false;
        for (const auto v : vs) shared = shared || m_shared_vertex_entries.count(size_t(v)) > 0;
        if (!shared) continue;
        for (size_t k = 0; k < m_offset_params.offsets.size(); ++k) {
            if (m_offset_params.direction(k) == Parameters::Offset::Direction::Out &&
                face_in_selection(k, complex_face_ids[i])) {
                face_entry[i] = k;
                break;
            }
        }
    }
    // Entries that touch: a simplex of one entry's complex in the closure of another entry's (an
    // In region's boundary edge on an Out region's face) is still its own entry's isolated
    // simplex there. As in 3D (held_by, m_entry_complex).
    const bool touching = !m_shared_vertex_entries.empty();
    std::map<simplex::Edge, std::set<size_t>> edge_held_by;
    std::map<size_t, std::set<size_t>> vertex_held_by;
    if (touching) {
        for (size_t i = 0; i < complex_faces.size(); ++i) {
            const auto vs = complex_faces[i].vertices();
            for (int a = 0; a < 3; ++a) {
                vertex_held_by[size_t(vs[size_t(a)])].insert(face_entry[i]);
                edge_held_by[simplex::Edge(vs[size_t(a)], vs[size_t((a + 1) % 3)])].insert(
                    face_entry[i]);
            }
        }
    }
    const auto own_entries = [&](const auto& holds) {
        std::vector<size_t> ks;
        for (size_t k = 0; k < m_entry_complex.size(); ++k)
            if (holds(m_entry_complex[k])) ks.push_back(k);
        return ks;
    };
    const auto still_taken = [&](const std::vector<size_t>& own,
                                 const std::set<size_t>& held) -> bool {
        for (const size_t k : own)
            if (held.count(k) == 0) return true;
        return false;
    };

    // collect edges in input complex that are not contained in a face
    std::vector<simplex::Edge> complex_edges;
    for (const Tuple& e : edges) {
        simplex::Edge e_simp = simplex_from_edge(e);
        if (m_edge_extra[e.eid(*this)].label != 1) continue;
        size_t v0 = e.vid(*this);
        size_t v1 = e.switch_vertex(*this).vid(*this);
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

    // collect vertices in input complex not contained in an edge or face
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
    std::vector<Vector2d> V_vec;
    std::map<size_t, size_t> v_index_map; // new = map[old]
    for (const Tuple& v : verts) {
        size_t v_id = v.vid(*this);
        if (vertex_in_closure[v_id]) {
            v_index_map[v_id] = V_vec.size();
            V_vec.push_back(m_vertex_attribute[v_id].m_posf);
        }
    }
    // Per row of V: the entry it is for. Where In entries touch (m_shared_vertex_entries), a
    // shared vertex has one row for each of its entries, and each entry's edges and points use
    // its own rows -- an edge two entries share once for each (m_entry_complex) -- so the
    // entries' pieces stay apart below: each its own field, distance and band integral, and each
    // copy of a shared edge oriented out of its own selection. As in 3D.
    std::vector<int> row_entry(V_vec.size(), 0);
    for (const auto& [vid, row] : v_index_map) row_entry[row] = int(offset_of(vid));
    std::map<std::pair<size_t, size_t>, size_t> entry_row; // (vid, entry) beyond its first
    for (const auto& [vid, entries] : m_shared_vertex_entries) {
        if (v_index_map.count(vid) == 0) continue;
        for (size_t i = 1; i < entries.size(); ++i) {
            entry_row[{vid, entries[i]}] = V_vec.size();
            V_vec.push_back(m_vertex_attribute[vid].m_posf);
            row_entry.push_back(int(entries[i]));
        }
    }
    const auto row_of = [&](const size_t vid, const size_t k) {
        const auto it = entry_row.find({vid, k});
        return int(it != entry_row.end() ? it->second : v_index_map.at(vid));
    };
    // The entries of an edge or a point of the complex: its first vertex's, or, where a vertex is
    // shared, the In entries whose own complex holds it.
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
    MatrixXd V(V_vec.size(), 2);
    for (int i = 0; i < V_vec.size(); i++) {
        V.row(i) = V_vec[i];
    }

    MatrixXi T(0, 4); // no tets

    // faces (an Out entry's: no entry shares them), each on its entry's rows (face_entry). As 3D's
    // tets.
    MatrixXi F(complex_faces.size(), 3);
    for (size_t i = 0; i < complex_faces.size(); ++i) {
        const auto vs = complex_faces[i].vertices();
        const size_t k = face_entry[i];
        F.row(int(i)) << row_of(vs[0], k), row_of(vs[1], k), row_of(vs[2], k);
    }

    std::vector<std::array<int, 2>> E_rows; // isolated edges, once per entry
    std::vector<size_t> E_entry;
    std::vector<std::array<size_t, 2>> E_vids;
    for (const simplex::Edge& e_simp : complex_edges) {
        const auto vs = e_simp.vertices();
        std::array<size_t, 2> key{{size_t(vs[0]), size_t(vs[1])}};
        std::sort(key.begin(), key.end());
        for (const size_t k : entries_of({key[0], key[1]}, [&](const EntryComplex& c) {
                 return c.edges.count(key) > 0;
             })) {
            E_rows.push_back({{row_of(vs[0], k), row_of(vs[1], k)}});
            E_entry.push_back(k);
            E_vids.push_back({{size_t(vs[0]), size_t(vs[1])}});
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
    // m_region_potentials. A region must not be one tag: one tag covering two pieces that never
    // touch makes them share a field, and the smooth potential's barriers then add across the
    // gap, so the level set bridges it and there is none to place a front on.
    //
    // A piece is a connected component under vertex connectivity: pieces meeting at a single point
    // share one offset there, so they must share one field. Read off the captured complex, not the
    // live mesh, so the numbering is fixed for the whole run.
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

    // The boundary curve, derived before the BVH so the one retained structure carries it. Phi's
    // 2D primitives are segments and points, so a solid input region enters as its boundary -- the
    // complex triangles' edges with exactly one incident complex triangle. Outside the region, the
    // only place an offset exists, distance to the region and to its boundary are the same number.
    std::map<simplex::Edge, int> boundary_count;
    std::map<simplex::Edge, size_t> boundary_opposite; // a boundary edge's face's third vertex
    std::map<simplex::Edge, size_t> boundary_entry; // and that face's entry (face_entry)
    for (size_t fi = 0; fi < complex_faces.size(); ++fi) {
        const auto vs = complex_faces[fi].vertices();
        for (int k = 0; k < 3; ++k) {
            const simplex::Edge e(vs[size_t((k + 1) % 3)], vs[size_t((k + 2) % 3)]);
            ++boundary_count[e];
            boundary_opposite[e] = vs[size_t(k)];
            boundary_entry[e] = face_entry[fi];
        }
    }

    // Every primitive's region is its own vertices' region: a primitive cannot span two pieces.
    std::vector<Eigen::Vector2i> phi_segs;
    std::vector<int64_t> phi_seg_region;
    m_phi_E_inner.clear();
    for (const auto& [e_simp, count] : boundary_count) {
        if (count != 1) continue; // interior to the complex: carries no boundary geometry
        const auto vs = e_simp.vertices();
        const size_t ke = boundary_entry.at(e_simp);
        phi_segs.emplace_back(row_of(vs[0], ke), row_of(vs[1], ke));
        phi_seg_region.push_back(comp_of[size_t(phi_segs.back()[0])]);
        // The row's orientation against the region it bounds (its face's third vertex), exact,
        // as 3D's orient3d against the bounding tet's fourth vertex: the row's vertex order is the
        // edge's sorted ids, not the region's.
        m_phi_E_inner.push_back(int8_t(
            wmtk::utils::predicates::orient2d(
                Vector2d(V.row(int(v_index_map[vs[0]])).transpose()),
                Vector2d(V.row(int(v_index_map[vs[1]])).transpose()),
                Vector2d(V.row(int(v_index_map[boundary_opposite.at(e_simp)])).transpose()))));
    }
    m_selection_winding_E.assign(m_offset_params.offsets.size(), MatrixXi(0, 2));
    std::vector<std::vector<std::array<int, 2>>> winding_rows(m_offset_params.offsets.size());
    for (int i = 0; i < E.rows(); ++i) { // isolated edges of the complex
        phi_segs.emplace_back(E(i, 0), E(i, 1));
        phi_seg_region.push_back(comp_of[size_t(E(i, 0))]);
        // An In entry's complex is its selection's boundary: an edge of it on a face of the
        // selection bounds that region, oriented as a label-1 face's edge above. Any other
        // isolated edge (a curve, a Both entry's boundary) bounds no region. As in 3D.
        int8_t inner = 0;
        const std::array<size_t, 2>& vs = E_vids[size_t(i)];
        const size_t k = E_entry[size_t(i)];
        if (m_offset_params.direction(k) == Parameters::Offset::Direction::In) {
            for (const size_t fid : get_incident_fids_for_edge(vs[0], vs[1])) {
                if (!face_in_selection(k, fid)) continue;
                for (const size_t o : oriented_tri_vids(fid)) {
                    if (o == vs[0] || o == vs[1]) continue;
                    inner = int8_t(
                        wmtk::utils::predicates::orient2d(
                            Vector2d(V.row(E(i, 0)).transpose()),
                            Vector2d(V.row(E(i, 1)).transpose()),
                            m_vertex_attribute[o].m_posf));
                }
                break;
            }
            // The selection on the segment's left (inner > 0): its boundary counter-clockwise.
            if (inner > 0) winding_rows[k].push_back({{E(i, 0), E(i, 1)}});
            if (inner < 0) winding_rows[k].push_back({{E(i, 1), E(i, 0)}});
        }
        m_phi_E_inner.push_back(inner);
    }
    for (size_t k = 0; k < winding_rows.size(); ++k) {
        MatrixXi& W = m_selection_winding_E[k];
        W.resize(int(winding_rows[k].size()), 2);
        for (size_t i = 0; i < winding_rows[k].size(); ++i)
            W.row(int(i)) << winding_rows[k][i][0], winding_rows[k][i][1];
    }
    MatrixXi E_phi(phi_segs.size(), 2);
    for (size_t i = 0; i < phi_segs.size(); ++i) {
        E_phi.row(i) = phi_segs[i];
    }

    // Each entry of offsets owns the pieces its vertices are in (a vertex two In entries share has
    // a row for each, above, so a piece has one), and the march traces each entry's edges on
    // the distance to its own complex alone (offset_distance()): every entry is offset as if it
    // were the only one. One entry: the whole complex's BVH below, nothing built. As in 3D.
    // Where 2D differs: no entry is refused for mixing primitive kinds, as 3D refuses one (its
    // euclidean field's envelope takes one kind); 2D's primitives are all segments and points, a
    // face entering as its boundary, and the BVH and the exact integral take a mix (one entry
    // does not refuse one either).
    m_region_offset.assign(size_t(m_n_regions), 0);
    m_offset_queries.clear();
    m_offset_curves.assign(1, F.rows() == 0);
    if (m_offset_params.offsets.size() > 1) {
        m_offset_curves.assign(m_offset_params.offsets.size(), false);
        std::vector<int> row_offset(size_t(V.rows()), -1);
        for (size_t row = 0; row < row_entry.size(); ++row) row_offset[row] = row_entry[row];
        for (size_t row = 0; row < row_offset.size(); ++row)
            m_region_offset[size_t(comp_of[row])] = row_offset[row];
        for (size_t k = 0; k < m_offset_params.offsets.size(); ++k) {
            std::vector<int> erows, frows, P_k;
            for (int i = 0; i < E_phi.rows(); ++i)
                if (row_offset[size_t(E_phi(i, 0))] == int(k)) erows.push_back(i);
            for (int i = 0; i < F.rows(); ++i)
                if (row_offset[size_t(F(i, 0))] == int(k)) frows.push_back(i);
            for (int i = 0; i < P.rows(); ++i)
                if (row_offset[size_t(P(i, 0))] == int(k)) P_k.push_back(P(i, 0));
            MatrixXi E_k(erows.size(), 2), F_k(frows.size(), 3), P_m(P_k.size(), 1);
            for (size_t i = 0; i < erows.size(); ++i) E_k.row(int(i)) = E_phi.row(erows[i]);
            for (size_t i = 0; i < frows.size(); ++i) F_k.row(int(i)) = F.row(frows[i]);
            for (size_t i = 0; i < P_k.size(); ++i) P_m(int(i), 0) = P_k[i];
            m_offset_curves[k] = F_k.rows() == 0;
            std::shared_ptr<SimplicialComplexBVH> q;
            if (E_k.rows() + F_k.rows() + P_m.rows() > 0) {
                q = std::make_shared<SimplicialComplexBVH>();
                q->init(V, T, F_k, E_k, P_m);
            }
            m_offset_queries.push_back(std::move(q));
        }
    }

    // Isolated points: those of the complex, plus any vertex the boundary extraction left with
    // no segment at all (a complex that is a single triangle contributes its three edges, so
    // this only fires for genuinely isolated input vertices).
    std::vector<int> P_phi;
    for (int i = 0; i < P.rows(); ++i) {
        P_phi.push_back(P(i, 0));
    }

    // set BVH -- a fresh object rather than clear+reinit, so anything still holding the old one
    // keeps a coherent view.
    //
    // The edge set is the curve E_phi, not just the isolated edges E: the euclidean potential's
    // nearest_point_feature() runs on the BVH's edges and must see the boundary of a solid
    // complex, which the face set alone cannot answer. Indexing them leaves squared_dist() -- the
    // distance to the solid complex -- unchanged, since every boundary segment lies on a face.
    m_input_complex_bvh = std::make_shared<SimplicialComplexBVH>();
    m_input_complex_bvh->init(V, T, F, E_phi, P);

    // Kept, not built. The extraction must not diverge from the BVH's, so it is done here and
    // once; the potential itself needs target_distance and offset_dhat_factor, which a caller
    // wanting only the distance field has no reason to have set.
    m_phi_V = V;
    m_phi_E = E_phi;
    m_phi_F = F;
    m_phi_P = P_phi;
    m_phi_seg_region = phi_seg_region;
    m_phi_face_region.clear();
    for (int i = 0; i < F.rows(); ++i) m_phi_face_region.push_back(comp_of[size_t(F(i, 0))]);
    m_phi_point_region.clear();
    for (const int p : P_phi) m_phi_point_region.push_back(comp_of[size_t(p)]);

    // A complex of segments and points (a curve or point offset's input) bounds no area: an In
    // entry whose selection has no faces was dropped by label_input_complex(), with a warning.
    // 3D's refusal of a complex mixing primitive kinds has no twin: 2D's field and integral read
    // every kind of the extraction (the BVH and ExactBandIntegral2D take its segments and points
    // beside the faces' boundary), where 3D's input envelope holds one kind.
}

bool TopoOffsetTriMesh::inside_selection(const size_t k, const Vector2d& p) const
{
    // See the declaration.
    if (k >= m_selection_winding_E.size() || m_selection_winding_E[k].rows() == 0) return false;
    return wmtk::utils::winding_number_inside(
        wmtk::utils::winding_number_2d_point(m_phi_V, m_selection_winding_E[k], p.x(), p.y()));
}

double TopoOffsetTriMesh::offset_distance(const size_t k, const Vector2d& p) const
{
    // See the declaration.
    if (m_offset_queries.empty()) return input_complex_distance(p);
    const double d = side_distance(k, p);
    return d == std::numeric_limits<double>::infinity() &&
                   m_offset_params.direction(k) == Parameters::Offset::Direction::In
               ? 0.
               : d;
}

double TopoOffsetTriMesh::side_distance(const size_t k, const Vector2d& p) const
{
    // See the declaration. One-sided: an Out entry's BVH holds its faces, 0 inside them; outside
    // its selection +infinity for In (offset_distance() makes it 0). A Both entry's rows bound no
    // region. An entry that selects nothing: +infinity.
    if (m_offset_params.direction(k) == Parameters::Offset::Direction::In &&
        !inside_selection(k, p))
        return std::numeric_limits<double>::infinity();
    const std::shared_ptr<SimplicialComplexBVH>& q = m_offset_queries[k];
    if (!q) return std::numeric_limits<double>::infinity();
    return q->dist(VectorXd(p));
}

double TopoOffsetTriMesh::input_complex_distance(const Vector2d& p) const
{
    // See the declaration. Several entries: the nearest entry's own distance on its side
    // (side_distance()); an In entry has no distance outside its selection (+infinity there,
    // not its 0, which would be every entry's 0 there); off every entry's side: 0.
    if (!m_offset_queries.empty()) {
        double d = std::numeric_limits<double>::infinity();
        for (size_t k = 0; k < m_offset_queries.size(); ++k) d = std::min(d, side_distance(k, p));
        return d == std::numeric_limits<double>::infinity() ? 0. : d;
    }
    // One-sided, as offset_distance(): 0 inside the faces for Out (the BVH's), outside the
    // selection for In.
    if (m_offset_params.direction(0) == Parameters::Offset::Direction::In &&
        !m_selection_winding_E.empty() && m_selection_winding_E[0].rows() > 0 &&
        !inside_selection(0, p))
        return 0.;
    return m_input_complex_bvh->dist(VectorXd(p));
}


void TopoOffsetTriMesh::init_offset_potential()
{
    if (m_phi_V.rows() == 0 || !m_input_complex_bvh) {
        log_and_throw_error("init_offset_potential() called before init_input_complex_bvh()");
    }
    // Which field defines the offset; see OffsetPotential.hpp and the offset_field parameter.
    // Both are built from the same extraction (m_phi_V/E/P), so whichever is chosen measures the
    // same geometry the diagnostics do. The euclidean one queries m_input_complex_bvh, the only
    // input-complex structure this mesh keeps.
    const size_t n_input_segments = size_t(m_phi_E.rows()) + m_phi_P.size();

    if (m_offset_params.offset_field == "euclidean") {
        m_offset_potential = std::make_shared<EuclideanOffsetPotential2D>(
            m_input_complex_bvh,
            m_offset_params.target_distance);
        logger().info(
            "\tOffset field: EUCLIDEAN (exact distance), level d = {}, {} segments ({} of them "
            "isolated points)",
            m_offset_params.target_distance,
            n_input_segments,
            m_phi_P.size());
        init_region_potentials(m_offset_params.target_distance, 0.);
        init_band_exact();
        return;
    }

    // dhat is sized to the offset it has to hold, not to target_distance alone: construction puts
    // the offset on the input triangulation's own cell boundaries, so how far out it lands is a
    // property of the input mesh, not a multiple of delta, and a fixed factor x delta fails when
    // delta is small relative to the background triangles.
    //
    // The floor keeps the configured factor authoritative whenever construction was good: dhat is
    // not a neutral scaling -- it selects the level c, so a purely data-driven dhat would give the
    // same geometry a different offset depending on how the input was meshed. Same rule as 3D.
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
    m_offset_potential = std::make_shared<SmoothOffsetPotential2D>(
        m_phi_V,
        m_phi_E,
        MatrixXi(0, 3), // no triangle primitive in 2D
        m_phi_P,
        delta,
        effective_factor);
    init_region_potentials(delta, effective_factor);
}

void TopoOffsetTriMesh::init_band_exact()
{
    // See the declaration; the 2D twin of TopoOffsetTetMesh::init_band_exact(), built under the
    // same conditions. The band rules' term reads its value() (the energy step of the 2D
    // lock-step port), the label clean-up its distance() and distance_bound().
    const bool exact_rule = m_offset_params.band_volume_rule == "exact" ||
                            m_offset_params.band_volume_rule == "exact_swept";
    const bool surface_cleanup =
        m_offset_params.band_volume_rule == "surface" && m_offset_params.label_cleanup != "off";
    // "corner_bound": its min over the input's primitives (band_cell_corner_bound()), which 3D
    // takes from its input envelope, built for every rule; 2D has no such envelope. For the same
    // reason EXPERIMENTAL_settle_refinement under every settle_mark: its tests read d through it
    // (settle_refinement_turn(); 3D: through its input envelope, the integral for "max" only).
    const bool corner_bound = m_offset_params.band_volume_rule == "corner_bound";
    // label_growth: growth's splits and flips read d through it, as in 3D.
    if (!(exact_rule || surface_cleanup || corner_bound || m_offset_params.settle_refinement ||
          m_offset_params.label_growth || m_offset_params.debug_output)) {
        return;
    }
    // The band is on the offset side of the input only (ExactBandIntegral2D's class doc). A
    // segment's side is its orient2d against the region it bounds (m_phi_E_inner, positive: the
    // row's normal points out of the region): an Out entry's label-1 faces, with the band outside
    // them (sigma +1), or an In entry's selection, whose boundary is its complex, with the band
    // inside it (sigma -1); Both: no side. A complex with no segment that bounds a region (a
    // curve, a point, a Both entry) has no side: the band all around it. As in 3D, whose oriented
    // volume the area below twins: the region's boundary oriented by it must enclose a positive
    // area. MEASURED in 3D (Geneva base, offset_in, 2026-10-13): when offset_in's complex was
    // every cell outside the selection, sigma -1 was read against those cells, so the clip kept
    // the far side. Since 2026-11 an In entry's segments are oriented against the selection
    // itself, and sigma -1 keeps its inside.
    const auto sigma_of = [&](const size_t k) {
        const Parameters::Offset::Direction d = m_offset_params.direction(k);
        if (d == Parameters::Offset::Direction::Out) return 1;
        return d == Parameters::Offset::Direction::In ? -1 : 0;
    };
    const auto bounds_region = [](const std::vector<int8_t>& inner) {
        return std::any_of(inner.begin(), inner.end(), [](const int8_t s) { return s != 0; });
    };
    const bool curves = !bounds_region(m_phi_E_inner);
    const int sigma = curves ? 0 : sigma_of(0);
    if (curves) {
        logger().info(
            "\tExact band integral: {} segments and {} points, no offset side",
            m_phi_E.rows(),
            m_phi_P.size());
    } else {
        double area2 = 0.;
        for (int i = 0; i < m_phi_E.rows(); ++i) {
            const Vector2d a = m_phi_V.row(m_phi_E(i, 0)).head<2>().transpose();
            const Vector2d b = m_phi_V.row(m_phi_E(i, 1)).head<2>().transpose();
            area2 += double(m_phi_E_inner[size_t(i)]) * (a.x() * b.y() - a.y() * b.x());
        }
        logger().log(
            area2 > 0. ? spdlog::level::info : spdlog::level::warn,
            "\tExact band integral: offset side {} (sigma {}), the region's boundary oriented by "
            "it encloses area {}",
            sigma > 0 ? "outside the region" : (sigma < 0 ? "inside the region" : "none"),
            sigma,
            area2 / 2.);
    }
    m_band_exact =
        std::make_shared<ExactBandIntegral2D>(m_phi_V, m_phi_E, m_phi_P, m_phi_E_inner, sigma);
    // Several entries of offsets: one integral per piece, over the piece's own primitives, which
    // a band cell reads (band_exact_for()). MEASURED in 3D (2026-11-09, two boxes a and b 0.5
    // apart, a at 0.1, b at 0.3, 5 turns): over the whole complex b's band reached around a, its
    // front vertices up to 1.05 from b and 0.12 from a.
    m_region_band_exact.clear();
    if (m_offset_params.offsets.size() > 1) {
        for (size_t r = 0; r < size_t(m_n_regions); ++r) {
            // The rows of the piece, as init_region_potentials() takes them: a row of unknown
            // piece goes to every piece.
            const auto mine = [&](const int64_t region) {
                return region < 0 || region == int64_t(r);
            };
            std::vector<int> erows, prows;
            for (int i = 0; i < m_phi_E.rows(); ++i)
                if (mine(m_phi_seg_region[size_t(i)])) erows.push_back(i);
            for (size_t i = 0; i < m_phi_P.size(); ++i)
                if (mine(m_phi_point_region[i])) prows.push_back(int(i));
            MatrixXi E_r(erows.size(), 2);
            std::vector<int8_t> inner_r;
            for (size_t i = 0; i < erows.size(); ++i) {
                E_r.row(int(i)) = m_phi_E.row(erows[i]);
                inner_r.push_back(m_phi_E_inner[size_t(erows[i])]);
            }
            std::vector<int> P_r;
            for (const int i : prows) P_r.push_back(m_phi_P[size_t(i)]);
            const int sigma_r = !bounds_region(inner_r) || r >= m_region_offset.size()
                                    ? 0
                                    : sigma_of(size_t(m_region_offset[r]));
            m_region_band_exact.push_back(
                std::make_shared<ExactBandIntegral2D>(m_phi_V, E_r, P_r, inner_r, sigma_r));
        }
    }
}

void TopoOffsetTriMesh::init_region_potentials(const double delta, const double effective_factor)
{
    // See m_region_potentials. A connected input complex is one region, and that region's field
    // is the union field itself -- nothing to build, and every lookup falls through to it.
    m_region_potentials.clear();
    // Several entries of offsets: one field per piece at its entry's target distance, one piece
    // included (region_delta(); delta, the run's, is the smallest entry's). As in 3D.
    if (m_n_regions <= 1 && m_offset_params.offsets.size() <= 1) {
        assign_band_regions();
        return;
    }
    const bool euclidean = m_offset_params.offset_field == "euclidean";
    for (size_t r = 0; r < size_t(m_n_regions); ++r) {
        const double delta_r = m_offset_params.offsets.size() > 1 ? region_delta(int(r)) : delta;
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
        if (euclidean) {
            MatrixXi P_m(P_r.size(), 1);
            for (size_t i = 0; i < P_r.size(); ++i) P_m(i, 0) = P_r[i];
            auto bvh = std::make_shared<SimplicialComplexBVH>();
            bvh->init(m_phi_V, MatrixXi(0, 4), F_r, E_r, P_m);
            m_region_potentials.push_back(
                std::make_shared<EuclideanOffsetPotential2D>(bvh, delta_r));
        } else {
            m_region_potentials.push_back(
                std::make_shared<SmoothOffsetPotential2D>(
                    m_phi_V,
                    E_r,
                    MatrixXi(0, 3),
                    P_r,
                    delta_r,
                    effective_factor));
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


double TopoOffsetTriMesh::max_band_vertex_distance() const
{
    // How far the offset boundary actually ended up from the input complex, as a length. Exact
    // (BVH nearest point), not the straddle-edge upper bound: dhat selects the level c, so an
    // overestimate changes which curve the run solves for. Returns 0 when there is no offset
    // boundary yet, which is the signal to fall back to the configured factor.
    std::vector<bool> on_band(vert_capacity(), false);
    for (const Tuple& e : get_edges()) {
        if (!edge_is_offset_surface_live(e)) continue;
        on_band[e.vid(*this)] = true;
        on_band[e.switch_vertex(*this).vid(*this)] = true;
    }
    double worst = 0.;
    for (size_t vid = 0; vid < vert_capacity(); ++vid) {
        if (!on_band[vid]) continue;
        if (!m_vertex_attribute[vid].m_is_rounded) continue;
        const Vector2d p = m_vertex_attribute[vid].m_posf;
        const Vector3d near3 = m_input_complex_bvh->nearest_point(VectorXd(p));
        worst = std::max(worst, (p - Vector2d(near3[0], near3[1])).norm());
    }
    return worst;
}


void TopoOffsetTriMesh::construct_offset(const std::filesystem::path& output_file)
{
    // make embedding simplicial
    logger().info("Creating simplicial embedding...");
    m_edge_split_mode = TopoOffsetTriMesh::EdgeSplitMode::Midpoint;
    if (!is_simplicially_embedded()) {
        simplicial_embedding();
        bool dummy = is_simplicially_embedded();
    }
    consolidate_mesh();
    if (m_offset_params.debug_output) {
        write_debug_frame("simplicial_embedding");
    }

    // The points, once: the complex is labelled and embedded, and nothing has moved yet. As in
    // 3D, after the envelopes (2D's built at load, init_surfaces_and_boundaries()) and before
    // the repulsion and the march.
    hold_curves_and_points();
    // The held curves' patches, before the repulsion and the march. As in 3D.
    if (m_offset_params.optimize_offset) record_held_patches();

    // repulsion_smoothing_passes: push the marched edges' outer ends out before the march.
    repulsion_smoothing();

    // initialize offset
    logger().info("Initializing offset...");
    // marching_tris() chooses the placement itself (construction_mode) and leaves the split mode
    // at Midpoint.
    marching_tris();
    m_edge_split_mode = TopoOffsetTriMesh::EdgeSplitMode::Midpoint;
    consolidate_mesh();
    if (m_offset_params.debug_output) {
        write_debug_frame("marching");
    }

    // Must stay outside the branch above and unconditional: consolidating renumbers, which
    // changes the order later passes enumerate operations in, which changes the run.
    consolidate_mesh();
    set_offset_tri_tags();
    // The band's triangles carry its tags now: a covered edge's edge tags and curve group give way
    // unless protected, and a region boundary it covered no longer bounds anything. As 3D.
    release_covered_edge_tags();
    untrack_covered_boundaries();
    consolidate_mesh();
    if (m_offset_params.debug_output) {
        write_debug_frame("offset_tagged");
    }

    assert(ambient_assert());
}

void TopoOffsetTriMesh::hold_curves_and_points()
{
    // See the declaration; TopoOffsetTetMesh::hold_curves_and_points() one dimension down. 3D's
    // order-2 edges and feature curves are 2D's points, so there are no tubes to build here and
    // no edge to tag: the base's anchor_feature_points() anchors the order-2 vertices of the
    // tracked curves, which init_surfaces_and_boundaries() tracked at load (holds_order2_vertex():
    // one tracked segment or three and more), and the input points. 3D's tubes around a
    // reference's curves (init_reference_feature_tubes()) have no 2D twin: a held point's
    // reference is the base's m_reference_points, which anchor_feature_points() centres the
    // point's ball on, and the 2D offset has no reference route yet.
    const double order2_eps = m_envelope_eps * m_offset_params.order2_envelope_ratio;
    const double feature_eps = m_envelope_eps * m_offset_params.feature_envelope_ratio;

    // The input points: one per vertex and label of VertexExtra2d::point_inputs, selected or not,
    // with their labels (m_input_point_labels), which their anchors keep and the output's point
    // block writes. From here on their anchors carry them. As in 3D.
    std::vector<size_t> point_vids;
    std::vector<int> point_labels;
    std::vector<char> is_input_point(vert_capacity(), 0);
    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        LabelIds& bits = m_vertex_extra[vid].point_inputs;
        for (const LabelId j : bits) {
            point_vids.push_back(vid);
            point_labels.push_back(int(j));
            is_input_point[vid] = 1;
        }
        bits.clear();
    }
    m_input_point_labels = point_labels;
    size_t n_anchors = anchor_feature_points(point_vids, order2_eps, feature_eps);
    if (m_phi_F.rows() == 0 || m_offset_params.offsets.size() > 1) {
        // A complex's isolated points, its vertices on none of its edges, that are no input
        // point: anchored where they are, at an input point's radius, as in 3D (an order-2 vertex
        // among them keeps the smaller radius, anchor_feature_point()). Per entry of offsets: the
        // isolated points of every entry without faces (offset_curves()). As in 3D.
        std::vector<char> on_edge(vert_capacity(), 0);
        for (const Tuple& e : get_edges()) {
            if (m_edge_extra[e.eid(*this)].label != 1) continue;
            on_edge[e.vid(*this)] = on_edge[e.switch_vertex(*this).vid(*this)] = 1;
        }
        for (const Tuple& t : get_vertices()) {
            const size_t vid = t.vid(*this);
            if (m_vertex_extra[vid].label != 1 || on_edge[vid] || is_input_point[vid]) continue;
            if (!offset_curves(offset_of(vid))) continue;
            enable_feature_point_tracking();
            n_anchors += anchor_feature_point(vid, feature_eps);
        }
    }
    m_points_held = true;
    logger().info(
        "\t[curves] the tracked curves' ends and junctions (radius {:.6g}), {} input points and "
        "the complex's isolated points (radius {:.6g}): {} anchored",
        order2_eps,
        point_vids.size(),
        feature_eps,
        n_anchors);
}

void TopoOffsetTriMesh::audit_input_curves() const
{
    // See the declaration. The held curves are the tracked region-class edges, held in their
    // tags' tubes from the load on (3D: the feature-tagged edges in their tubes). A complex
    // without faces is a curve's or a point's: each of its vertices (label 1, kept by the
    // operations, carried_vertex_label()) is on a held curve or anchored, or nothing holds it.
    // 3D counts the complex's edges without the feature tag; 2D's edge label is not carried, so
    // the vertices are counted.
    size_t tracked = 0, outside = 0, complex = 0, complex_free = 0;
    std::vector<char> on_held(vert_capacity(), 0);
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        const EdgeAttributes& attr = m_edge_attribute[eid];
        if (!attr.m_is_surface_fs || edge_is_offset(eid)) continue;
        ++tracked;
        const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        on_held[a] = on_held[b] = 1;
        outside += surface_segment_is_outside(a, b, attr);
    }
    if (m_phi_F.rows() == 0) {
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (m_vertex_extra[vid].label != 1) continue;
            ++complex;
            const bool anchored =
                m_track_feature_points &&
                m_feature_point_attribute[vid].m_feature_point_id != NO_FEATURE_POINT;
            complex_free += !on_held[vid] && !anchored;
        }
    }
    double worst = 0.;
    const auto [kept, total] = feature_retention(&worst);
    const bool defect = outside > 0 || complex_free > 0 || kept < total;
    logger().log(
        defect ? spdlog::level::warn : spdlog::level::info,
        "\t[curves] after the loop: {} held curve edges, {} outside their tube; {} of the input "
        "complex's {} vertices (a complex without faces) on no held curve and no anchor; {} of {} "
        "anchors with a vertex in their ball (worst {:.3g} radii)",
        tracked,
        outside,
        complex_free,
        complex,
        kept,
        total,
        worst);
}

size_t TopoOffsetTriMesh::flood_fill()
{
    size_t current_id = 0;
    std::vector<char> visited(vert_capacity(), 0);
    for (const Tuple& v : get_vertices()) {
        const size_t v_id = v.vid(*this);
        if (m_vertex_extra[v_id].label == 0) continue; // vertex not in complex
        if (visited[v_id]) continue; // vertex already visited

        visited[v_id] = 1;
        std::queue<size_t> bfs_queue;
        for (const size_t other_v_id : connected_components_helper(v_id)) {
            if (!visited[other_v_id]) bfs_queue.push(other_v_id);
        }
        while (!bfs_queue.empty()) {
            const size_t curr_vid = bfs_queue.front();
            bfs_queue.pop();
            if (visited[curr_vid]) continue;
            visited[curr_vid] = 1;
            for (const size_t other_v_id : connected_components_helper(curr_vid)) {
                if (!visited[other_v_id]) bfs_queue.push(other_v_id);
            }
        }
        current_id++;
    }
    return current_id;
}

void TopoOffsetTriMesh::relabel_input_complex()
{
    // label_input_complex() only ever sets labels to 1; every label goes back to 0 first, so a
    // simplex an operation moved out of the complex is not left marked. As in 3D.
    for (const Tuple& v : get_vertices()) m_vertex_extra[v.vid(*this)].label = 0;
    for (const Tuple& e : get_edges()) m_edge_extra[e.eid(*this)].label = 0;
    for (const Tuple& f : get_faces()) m_face_extra[f.fid(*this)].label = 0;
    label_input_complex();
}

void TopoOffsetTriMesh::repulsion_smoothing()
{
    // The march traces every marched edge to target_distance only if every outer end is farther
    // than it (the maximum marchable distance, see marching_tris()); otherwise it falls back to
    // half that distance and the loop has to carry the front out. These passes push the outer
    // ends out first, under one per-tri energy: its AMIPS term plus, for each corner v of the face
    // that is an outer end within it (repulsion_cell_term()), O(v) = (max(0, 2 delta - d(v)) /
    // front_conv)^2 -- one-sided, so an outer end already beyond 2 delta is left to AMIPS, and
    // 2 delta so that the march at delta splits each edge with room to spare (the fallback's "half
    // the maximum marchable distance" run backwards). The smoother minimises its sum over a
    // vertex's ring, the vetoes and the rounds' collapses and swaps compare its sum, as in the
    // loop. An outer end that an envelope holds carries no term. First up to
    // repulsion_smoothing_passes smoothing passes, then up to repulsion_rounds rounds of the
    // loop's operations (see below); both stop once every outer end is beyond delta + front_conv,
    // outside the tolerance band. As in 3D.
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

    // The outer ends exactly as marching_tris() picks its edges: the two ends differ in "label
    // 0". Recomputed at every report: the rounds' operations change the set. n_held: those an
    // envelope holds, which is_repulsion_vertex() leaves to TriWild's rule.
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
                if (!vertex_boundary_labels(v_out).none()) ++n_held;
            }
        }
    };
    collect_outer();
    if (outer.empty()) {
        logger().info("\t[repulsion] no edge to march, no pass");
        return;
    }
    // The march's own distance (the input-complex BVH it traces with), at level 2 delta.
    // Non-null switches the repulsion on (is_repulsion_vertex()).
    m_repulsion_potential =
        std::make_shared<EuclideanOffsetPotential2D>(m_input_complex_bvh, 2. * delta);
    m_repulsion_term = std::make_shared<OffsetEnergy2D>(
        m_repulsion_potential,
        4. * offset_term_weight(),
        true,
        true,
        /*one_sided=*/true);

    // Logs the state and says whether every outer end is beyond delta + front_conv.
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
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                ring_max = std::max(ring_max, get_quality(fid));
            }
        }
        double mesh_max = 0.;
        for (const Tuple& f : get_faces()) mesh_max = std::max(mesh_max, get_quality(f));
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
            ring_max,
            mesh_max);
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
    const bool frames = m_params.debug_output;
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
    // refinement (the sizing field is never lowered, so every operation aims at the base edge
    // length) and no split of a marched edge (split_edge_before()): its midpoint would be a new
    // outer end nearer the input. The repulsion vertices follow every operation, since
    // is_repulsion_vertex() asks the mesh.
    int r = 0;
    if (!done && n_rounds > 0) {
        // simplex_in_input_complex() reads the complex off the faces: exact when it is a body's
        // faces (Out) or that body's boundary (In), read off the faces' tags. The curve group is
        // 2D's surface group: the complex is edges, not faces. As in 3D.
        if (!m_singlebody || m_single_tag == m_curve_tag || m_offset_has_faces.size() != 1 ||
            !m_offset_has_faces[0] ||
            m_offset_params.direction(0) == Parameters::Offset::Direction::Both) {
            log_and_throw_error(
                "repulsion_rounds: supported for a single face tag offset inward or outward only "
                "(not a curve group, a curve, an expression, or direction 'both')");
        }
        m_edge_split_mode = EdgeSplitMode::Optimization;
        partition_mesh_morton(); // optimize_offset() recomputes it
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
        while (!done && r < n_rounds) {
            ++r;
            for (const auto& g : groups) {
                // The operations, then the labels from the tags, then the smoothing: the loop's
                // operations carry the faces' tags and labels but not the construction labels of
                // vertices and edges, which say what the input complex is and so which vertices
                // the smoothing pushes.
                local_operations({{g[0], g[1], g[2], 0}});
                relabel_input_complex();
                // A collapse or a swap may have joined two complex vertices by an edge off the
                // complex. The march needs the complex simplicially embedded, so it is embedded
                // here, before the smoothing: the embedding's midpoints are new outer ends, and
                // the smoothing and the stop test must see the mesh the march will get.
                if (!is_simplicially_embedded()) {
                    m_edge_split_mode = EdgeSplitMode::Midpoint;
                    simplicial_embedding();
                    bool dummy = is_simplicially_embedded();
                    m_edge_split_mode = EdgeSplitMode::Optimization;
                    partition_mesh_morton();
                }
                local_operations({{0, 0, 0, g[3]}});
            }
            // The 2D engine has no [ops accounting] / [swap reject] counters; the embedding
            // guard's refusals are on the newton line.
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

bool TopoOffsetTriMesh::simplex_in_input_complex(const size_t a, const size_t b) const
{
    // Out: an edge of a face of the complex (label 1, a body face), as label_input_complex()
    // labels them. In: on the body's boundary, the complex -- between a body face and a face
    // outside it, or a domain-boundary edge of a body face (the body read off the faces' tags).
    // As in 3D.
    const std::vector<size_t> faces = get_incident_fids_for_edge(a, b);
    for (const size_t fid : faces) {
        if (m_face_extra[fid].label != 0) return true;
    }
    if (m_offset_params.direction(0) != Parameters::Offset::Direction::In) return false;
    bool body = false, outside = false;
    for (const size_t fid : faces) (face_in_selection(0, fid) ? body : outside) = true;
    return body && (outside || faces.size() == 1);
}

bool TopoOffsetTriMesh::repulsion_embedding_kept(const std::vector<size_t>& fids) const
{
    // tri_is_simp_emb() on each face, with the spanned edge judged by
    // simplex_in_input_complex(): vertex and face labels are exact during an operation pass, the
    // edge labels of new edges are not. As in 3D.
    for (const size_t fid : fids) {
        if (m_face_extra[fid].label != 0) continue;
        std::vector<size_t> in;
        for (const size_t v : oriented_tri_vids(fid)) {
            if (m_vertex_extra[v].label != 0) in.push_back(v);
        }
        if (in.size() <= 1) continue;
        if (in.size() == 3 || !simplex_in_input_complex(in[0], in[1])) return false;
    }
    return true;
}


namespace {

/// The input complex as the shared simplicial embedding sees it: the simplices labelled nonzero --
/// the union of the entries' complexes (label_input_complex()), so the mesh is embedded with
/// respect to an Out entry's whole selection and an In or Both entry's boundary. A face of an In
/// selection whose three corners are on its boundary (a part one face thick) gets a vertex off
/// it, so the march has an edge into it; an Out region is split nowhere inside, so an Out
/// offset's output is the one from before 2026-11. As in 3D (Spencer's rule, 2026-11-18).
wmtk::utils::TriComplex labelled_complex(const TopoOffsetTriMesh& m)
{
    return {
        [&m](const size_t v) { return m.m_vertex_extra[v].label != 0; },
        [&m](const TriMesh::Tuple& e) { return m.m_edge_extra[e.eid(m)].label != 0; },
        [&m](const TriMesh::Tuple& f) { return m.m_face_extra[f.fid(m)].label != 0; }};
}

} // namespace

bool TopoOffsetTriMesh::is_simplicially_embedded() const
{
    const size_t bad_tris = wmtk::utils::count_embedding_violations(*this, labelled_complex(*this));
    if (bad_tris == 0) {
        logger().info("\tInput complex/offset simplicially embedded: TRUE");
        return true;
    } else {
        logger().info(
            "\tInput complex/offset simplicially embedded: FALSE ({} bad tris)",
            bad_tris);
        return false;
    }
}


bool TopoOffsetTriMesh::tri_is_simp_emb(const Tuple& t) const
{
    return wmtk::utils::cell_keeps_embedding(*this, labelled_complex(*this), t);
}


void TopoOffsetTriMesh::simplicial_embedding()
{
    // the shared embedding (wmtk/utils/SimplicialEmbedding.hpp): faces outside the complex whose
    // edges are all in it, then edges outside it whose vertices are; the split hooks give the new
    // simplices the label of the simplex split, 0
    const wmtk::utils::SimplicialEmbeddingStats stats =
        wmtk::utils::simplicial_embedding(*this, labelled_complex(*this));
    if (stats.refused > 0) {
        log_and_throw_error("{} splits failed! (simplicial_embedding)", stats.refused);
    }
    logger().info("\tTris split: {}", stats.faces_split);
    logger().info("\tEdges split: {}", stats.edges_split);
}


void TopoOffsetTriMesh::marching_tris()
{
    m_marching_root_splits = 0;
    m_marching_midpoint_splits = 0;
    m_marching_trace_steps = 0;
    m_marching_trace_steps_max = 0;
    const auto key = [](size_t a, size_t b) {
        return std::array<size_t, 2>{{std::min(a, b), std::max(a, b)}};
    };
    // An edge out of an In entry's complex, its boundary, that leads away from its selection
    // (on_offset_side()) is on the side no band grows on: it is not marched, and no face around
    // it joins the band. So an In band takes only the selection's faces: after the simplicial
    // embedding every face outside the selection at a boundary vertex has a vertex off the
    // boundary, and so such an edge. As in 3D.
    std::set<std::array<size_t, 2>> blocked;
    // mark edges to split
    std::vector<simplex::Edge> e_to_split;
    auto edges = get_edges();
    for (const Tuple& e : edges) {
        size_t v1 = e.vid(*this);
        size_t v2 = e.switch_vertex(*this).vid(*this);

        // if one background and the other input/offset
        if ((m_vertex_extra[v1].label == 0) != (m_vertex_extra[v2].label == 0)) {
            if (is_marched_edge(v1, v2)) {
                e_to_split.emplace_back(v1, v2);
            } else {
                blocked.insert(key(v1, v2));
            }
        }
    }
    const auto takes = [&](const size_t fid) {
        const auto vs = oriented_tri_vids(fid);
        for (int i = 0; i < 3; ++i) {
            if (blocked.count(key(vs[i], vs[(i + 1) % 3]))) return false;
        }
        return true;
    };
    if (!blocked.empty()) {
        logger().info(
            "\t[construction] {} edges out of an inward offset's boundary lead out of its "
            "selection: not marched",
            blocked.size());
    }

    // sort edges by length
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
    // entry's fallback. With several entries each line below names its entry. Identical to
    // TopoOffsetTetMesh::marching_tets().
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
            // Each edge traced to the target; one without a root on it is split at its midpoint
            // (marching_split_edge_before()). As in 3D.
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
    }
    // One mode for the splits: the sphere trace if any entry traces; an entry that does not is
    // split at its midpoints all the same (marching_split_edge_before(), m_construction_traced).
    // The run-level distance is the smallest entry's. As in 3D.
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

    // init_optimize, only when the target is not below the maximum marchable distance:
    // optimize_offset() opens with a loop without refinement. A target below it is marched to and
    // the run is the ordinary one. Several entries: when one of them is not. As in 3D.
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
    // the target (optimize_offset(): linear_growth(), smart_growth()). As in 3D.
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
                    ? " (growth_mode individual_op_reject: collapses and smoothing moves that "
                      "raise the offset edges turned from the field are refused)"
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
    std::vector<size_t> frontier_verts; // the one-ring of these verts must be labelled offset
    for (const simplex::Edge& e : e_to_split) {
        // get vert of edge in offset
        size_t v_in = e.vertices()[0];
        if (m_vertex_extra[v_in].label == 0) {
            v_in = e.vertices()[1];
        }

        // split edge
        garbage.clear();
        Tuple t = get_tuple_from_edge(e);
        reserve_free_slots(cell_slot_bound(t), 1); // serial: grow rather than refuse
        if (split_edge(t, garbage)) { // this should never fail
            frontier_verts.push_back(v_in);
        } else {
            log_and_throw_error("edge split failed! (marching_tris)");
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

    // mark all offset tris (incident to any vert with label 1 or 2). Several entries: a band face
    // is one entry's. Every edge from a frontier vertex to the background was split above (or
    // leads out of an In entry's selection, and the faces around it no band takes), so a band
    // face's vertices are its entry's complex vertices and the new split points; no face has
    // complex vertices of two entries (the simplicial embedding split every edge between two
    // complexes) but where two In entries touch, and there each band face is inside its own
    // entry's selection (band_face_entry()). So two bands share no vertex off the complex. As in
    // 3D.
    for (const size_t v_id : frontier_verts) {
        auto tris = get_one_ring_tris_for_vertex(tuple_from_vertex(v_id));
        for (const Tuple& t : tris) {
            size_t f_id = t.fid(*this);
            // dont want to overwrite if in input
            if (m_face_extra[f_id].label == 0 && takes(f_id)) {
                m_face_extra[f_id].label = 2;
                // propagate to children
                auto vs = oriented_tri_vids(f_id);
                for (int i = 0; i < 3; i++) {
                    if (m_vertex_extra[vs[i]].label != 1) {
                        m_vertex_extra[vs[i]].label = 2;
                    }
                    size_t e_id = tuple_from_edge(f_id, i).eid(*this);
                    if (m_edge_extra[e_id].label != 1) {
                        m_edge_extra[e_id].label = 2;
                    }
                }
            }
        }
    }
}


size_t TopoOffsetTriMesh::band_face_entry(const size_t fid) const
{
    // See the declaration. The candidates are the entries of the face's complex corners; an In
    // entry among them is taken only if its selection holds the face -- by the face's tags while
    // it still carries them (until set_offset_tri_tags()), then by the winding number of the
    // selection as captured at the centroid -- since a corner on the boundary two In entries
    // share, or one an operation has just made, does not say which side the face is on. None:
    // any In entry whose selection holds the face. As TopoOffsetTetMesh::band_cell_entry().
    if (m_offset_params.offsets.size() <= 1) return 0;
    if (const auto it = m_band_tags_entry.find(without_overlays(m_face_attribute[fid].tags));
        it != m_band_tags_entry.end())
        return it->second;
    using Direction = Parameters::Offset::Direction;
    const auto vs = oriented_tri_vids(fid);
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
    Vector2d c = Vector2d::Zero();
    for (const size_t u : vs) c += m_vertex_attribute[u].m_posf / 3.;
    const auto holds = [&](const size_t k) {
        return face_in_selection(k, fid) || inside_selection(k, c);
    };
    // A face inside an In or Both candidate's selection is that entry's; else an Out or Both
    // candidate, the one with (d - target) / target least at the centroid. As in 3D.
    const auto grows_in = [&](const size_t k) {
        return m_offset_params.direction(k) != Direction::Out && k < m_offset_has_faces.size() &&
               m_offset_has_faces[k];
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

void TopoOffsetTriMesh::set_offset_tri_tags()
{
    // Each entry's output tags, by id: init_from_image() added the new ones to the mesh. As in 3D.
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
    auto faces = get_faces();
    for (const Tuple& f : faces) {
        size_t f_id = f.fid(*this);
        if (m_face_extra[f_id].label == 2) {
            CellTag new_tag;

            // add existing protected tags: those protected_tags names, on a triangle whose tags
            // satisfy it (Parameters::protected_kept(); until 2026-11 a list's names)
            new_tag = m_offset_params.protected_kept(m_face_attribute[f_id].tags);

            // add actual offset tags: those of the band face's entry of offsets
            // (band_face_entry(): the entry of its vertices on the complex -- every band face has
            // one, the frontier vertex it was taken around -- or, at a vertex two In entries
            // share, the one whose selection holds it). No entry (a Parameters built by hand, the
            // unit tests): ambient. As in 3D.
            const size_t k = band_face_entry(f_id);
            const CellTag ids = k < output_ids.size() ? output_ids[k] : CellTag{0};
            new_tag.insert(ids.begin(), ids.end());
            // ... and the face's overlays: a band keeps them, as it keeps protected tags, laid
            // over whatever it writes beneath (output_tags names no overlay, init_overlays()).
            new_tag = with_overlays_of(new_tag, m_face_attribute[f_id].tags);
            // Then ambient (tag 0) iff no body tag: a protected body kept drops the band's
            // ambient, as an empty output list wrote ambient only on a face with no protected tag
            // until 2026-11.
            if (has_body(new_tag))
                new_tag.erase(0);
            else
                new_tag.insert(0);

            m_face_attribute[f_id].tags = new_tag;
        }
    }
    // band_face_entry() reads the entry off these tags from now on (m_band_tags_entry); a tag set
    // two entries write (shared output tags, or none: ambient) says nothing. As in 3D.
    m_band_tags_entry.clear();
    std::map<CellTag, size_t> writers;
    for (size_t k = 0; k < offsets.size(); ++k) {
        const CellTag written = output_ids[k].empty() ? CellTag{0} : output_ids[k];
        if (++writers[written] == 1) m_band_tags_entry[written] = k;
    }
    for (const auto& [written, n] : writers) {
        if (n > 1) m_band_tags_entry.erase(written);
    }
}


void TopoOffsetTriMesh::release_covered_edge_tags()
{
    if (!m_offset_params.release_covered_tags) return; // a carving caller keeps its blocks
    // See the declaration. 3D's release_covered_face_tags(), one dimension down: 3D's face tags
    // and surface group are 2D's edge tags and curve group (on_curve). The edges the band covers
    // -- both triangles band triangles -- not of the input complex (label 1): an edge tag gives
    // way unless protected_tags keeps it (Parameters::protected_kept()), and so does the curve
    // group, as the triangles' other tags do (set_offset_tri_tags()).
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        if (m_edge_extra[eid].label == 1) continue;
        const std::optional<Tuple> opp = e.switch_face(*this);
        if (!opp || m_face_extra[e.fid(*this)].label != 2 ||
            m_face_extra[opp->fid(*this)].label != 2) {
            continue;
        }
        CellTag own;
        for (const auto& [id, bit] : m_edge_tag_bit) {
            if (edge_has_tag(eid, bit)) own.insert(id);
        }
        if (m_curve_tag >= 0 && m_edge_extra[eid].on_curve) own.insert(m_curve_tag);
        if (own.empty()) continue;
        const CellTag kept = m_offset_params.protected_kept(own);
        LabelIds& labels = m_edge_attribute[eid].labels_mut();
        for (const auto& [id, bit] : m_edge_tag_bit) {
            if (edge_has_tag(eid, bit) && !kept.count(id)) labels.erase(LabelId(bit));
        }
        if (m_curve_tag >= 0 && !kept.count(m_curve_tag)) m_edge_extra[eid].on_curve = false;
    }
}

void TopoOffsetTriMesh::untrack_covered_boundaries()
{
    // See the declaration. 3D's untrack_covered_boundaries(), one dimension down: a tracked edge
    // with the band on both sides, not of the input complex (label 1), whose two triangles carry
    // one tag set and which carries no edge tag and is not on the curve group any more
    // (release_covered_edge_tags()), bounds nothing: untracked, as init_surfaces_and_boundaries()
    // would not have tracked it. Its corners' flags are re-derived: on a region boundary iff a
    // tracked region edge with a second triangle holds it (init_surfaces_and_boundaries()'s rule,
    // the front's edges excluded: label growth calls this after every flip pass, when they are
    // tracked too), on the surface iff any tracked edge does. Until 2026-11-20 2D kept every edge
    // of the input partition tracked for good, so a region boundary the band covered stayed held
    // inside the band (Uday, 2026-11-20: as in 3D).
    size_t n_off = 0;
    const size_t n = untrack_unbounding(get_edges(), &n_off);
    logger().info(
        "\t[tracked edges] {} edges the band covered no longer bound regions (one tag set on both "
        "sides after its retagging): untracked; {} of their corners on no region boundary now",
        n,
        n_off);
}

bool TopoOffsetTriMesh::edge_bounds_regions(const Tuple& e) const
{
    // See the declaration; 3D's face_bounds_regions(), one dimension down. A triangle's regions
    // are its tags, a band triangle's its protected tags alone: the band's own tags replaced the
    // rest, so an edge between a band triangle and one of its old region's complement bounds
    // nothing any more -- the front runs there, and only there. Uday 2026-11-27, as 3D. Until
    // 2026-12-01 two cases kept the edge held where 3D releases the face, with no reason stated:
    // band triangles of two entries on its two sides (their band tags differ), and two non-band
    // triangles with one tag set (always kept).
    const size_t eid = e.eid(*this);
    if (m_edge_extra[eid].on_curve || edge_has_any_tag(eid)) return true;
    const std::optional<Tuple> opp = e.switch_face(*this);
    if (!opp) return false; // the wall bounds none: the box rule holds it, as 3D
    const auto regions = [&](const size_t f) {
        const CellTag& g = m_face_attribute[f].tags;
        return m_face_extra[f].label == 2 ? m_offset_params.protected_kept(g) : g;
    };
    return regions(e.fid(*this)) != regions(opp->fid(*this));
}

size_t TopoOffsetTriMesh::untrack_unbounding(const std::vector<Tuple>& edges, size_t* n_off)
{
    // See the declaration.
    size_t n = 0;
    std::vector<size_t> corners;
    for (const Tuple& e : edges) {
        const size_t eid = e.eid(*this);
        EdgeAttributes& attr = m_edge_attribute[eid];
        if (!attr.m_is_surface_fs || m_edge_extra[eid].label == 1 || edge_is_offset(eid)) continue;
        if (edge_bounds_regions(e)) continue;
        attr.reset();
        ++n;
        corners.push_back(e.vid(*this));
        corners.push_back(e.switch_vertex(*this).vid(*this));
    }
    wmtk::vector_unique(corners);
    size_t n_off_local = 0;
    for (const size_t v : corners) {
        bool on = false, on_region = false;
        for (const Tuple& e : get_one_ring_edges_for_vertex(v)) {
            const size_t eid = e.eid(*this);
            if (!m_edge_attribute[eid].m_is_surface_fs) continue;
            on = true;
            on_region = on_region || (edge_is_region(eid) && e.switch_face(*this).has_value());
        }
        if (!on_region && m_vertex_extra[v].m_is_on_region) ++n_off_local;
        m_vertex_extra[v].m_is_on_region = on_region;
        m_vertex_attribute[v].m_is_on_surface = on;
    }
    if (n_off) *n_off = n_off_local;
    return n;
}

bool TopoOffsetTriMesh::offset_is_manifold()
{
    // 3D's rule one dimension down: the front must be a manifold curve -- the boundary of the
    // closed offset region (face_in_region(): from the tags, which every operation propagates, not
    // from the label derived alongside them) less its edges on the input complex (both corners on
    // the input, edge_on_input_complex(): by the simplicial embedding an edge of the complex), so
    // at most two of its edges at any vertex. The input may be non-manifold: the region itself,
    // tested before 2026-11-26 (one fan of faces at every vertex), is not, where an inward offset's
    // body pinches at a vertex (offset-direction-in-pinched-body-2d); see the 3D definition.
    std::map<size_t, int> front_edges_at;
    for (const Tuple& e : get_edges()) {
        const std::optional<Tuple> opp = e.switch_face(*this);
        const bool here = face_in_region(e.fid(*this));
        const bool there = opp && face_in_region(opp->fid(*this));
        if (here == there) continue; // not on the region's boundary
        const std::array<size_t, 2> ev = get_edge_vids(e);
        if (edge_on_input_complex(ev)) continue;
        ++front_edges_at[ev[0]];
        ++front_edges_at[ev[1]];
    }
    for (const auto& [v, n] : front_edges_at) {
        if (n > 2) return false;
    }
    return true;
}


bool TopoOffsetTriMesh::invariants(const std::vector<Tuple>& tris)
{
    // is_inverted(): orient2d on m_posf when every corner is rounded, the exact positions when one
    // is not (an un-rounded vertex handed on in V_rational: m_posf is only its rounding, in which
    // its cells can be flat or inverted). A flat face is refused, as before. Const, so smoothing,
    // which runs this on a ring of neighbours, records no read (TriOptimizerMesh::smooth_after()).
    for (const Tuple& t : tris) {
        if (is_inverted(oriented_tri_vids(t))) return false;
    }
    return true;
}


void TopoOffsetTriMesh::write_input_complex(const std::string& path)
{
    if (!m_params.output_enabled) return;
    logger().info("Write {}.vtu", path);

    std::vector<int> vid_map(
        get_vertices().size(),
        -1); // vid_map[i] gives new vertex id for old id 'i'
    std::vector<paraviewo::CellElement> cells;

    // extract required vertices and populate id map
    std::vector<Eigen::Vector3d> verts_to_offset;
    auto verts = get_vertices();
    for (const Tuple& v : verts) {
        size_t i = v.vid(*this);
        if (m_vertex_extra[i].label == 1) {
            Eigen::Vector2d p = m_vertex_attribute[i].m_posf;
            verts_to_offset.emplace_back(p(0), p(1), 0.0);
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
        if (m_edge_extra[e.eid(*this)].label == 1) {
            paraviewo::CellElement curr_e;
            curr_e.ctype = paraviewo::CellType::Line;
            curr_e.vertices.push_back(vid_map[e.vid(*this)]);
            curr_e.vertices.push_back(vid_map[e.switch_vertex(*this).vid(*this)]);
            cells.push_back(curr_e);
        }
    }

    // get all offset input triangles
    auto faces = get_faces();
    for (const Tuple& f : faces) {
        size_t f_id = f.fid(*this);
        if (m_face_extra[f_id].label == 1) {
            auto v_ids = oriented_tri_vids(f_id);
            std::vector<int> curr_f;
            for (const size_t v_id : v_ids) {
                curr_f.push_back(vid_map[v_id]);
            }
            paraviewo::CellElement curr_f_elem;
            curr_f_elem.vertices = curr_f;
            curr_f_elem.ctype = paraviewo::CellType::Triangle;
            cells.push_back(curr_f_elem);
        }
    }

    // output
    std::shared_ptr<paraviewo::ParaviewWriter> writer;
    writer = std::make_shared<paraviewo::VTUWriter>();
    writer->write_mesh(path + ".vtu", V, cells);
}


void TopoOffsetTriMesh::write_vtu(const std::string& path, MeshMap* output, const bool result)
{
    if (!m_params.output_enabled && !output) return;
    // A result -- the final mesh, on either route -- carries the tags (here a field per tag, and
    // offset_tag; on the memory route collect_tags() makes them `tags`), the data fields
    // components read (io::ComponentIO::data_fields: vid, labels, offset_tag) and the
    // annotations amips and distance_over_target, which 2D does not write; a debug frame every
    // field. As 3D (TopoOffsetTetMesh::write_vtu_frame()).
    std::set<std::string> tag_fields;
    for (int64_t i = 0; i < m_tags_count; i++) tag_fields.insert(m_tag_id_to_name[i]);
    std::function<bool(const std::string&)> kept;
    if (result) {
        kept = [&tag_fields](const std::string& name) {
            return tag_fields.count(name) || io::ComponentIO::data_fields.count(name) ||
                   name == "amips" || name == "distance_over_target";
        };
    }

    // Writing debug output must not change the mesh: consolidate_mesh() compacts the slot arrays
    // and renumbers every vertex and cell, and under kPartition threading get_partition_id() is
    // keyed on vertex id, so that changes which thread owns which vertex and with it the order
    // operations are applied in.
    //
    // Only the output is compacted, locally below. 2D sizes its arrays by the live count while
    // indexing them by slot id, so it needs a slot -> packed remap where 3D uses capacity-sized
    // point arrays.
    const auto& vs = get_vertices();
    const auto& tris = get_faces();

    std::vector<int> packed(vert_capacity(), -1);
    for (size_t k = 0; k < vs.size(); ++k) packed[vs[k].vid(*this)] = int(k);

    Eigen::MatrixXd V(vs.size(), 2);
    Eigen::MatrixXi F(tris.size(), 3);

    V.setZero();
    F.setZero();

    // last matrix is for offset
    std::vector<MatrixXd> tags(m_tags_count + 1, MatrixXd(tris.size(), 1));
    VectorXd amips(tris.size());

    for (size_t k = 0; k < tris.size(); ++k) {
        const size_t f_id = tris[k].fid(*this);

        // set tri tags -- row k, the packed index, not the slot
        for (int j = 0; j < m_tags_count; j++) {
            tags[j](k, 0) = (m_face_attribute[f_id].tags.count(j) == 1) ? 1 : 0;
        }
        tags[m_tags_count](k, 0) = (m_face_extra[f_id].label == 2) ? 1 : 0;
        amips[k] = m_face_attribute[f_id].m_quality;
    }

    for (size_t k = 0; k < tris.size(); ++k) {
        // set tri verts, remapped through `packed`
        const auto& loc_vs = oriented_tri_vertices(tris[k]);
        for (int j = 0; j < 3; j++) {
            F(k, j) = packed[loc_vs[j].vid(*this)];
        }
    }

    // The sizing field, as point data: it drives every split and collapse gate, and a
    // discontinuity in it is invisible in the geometry until the elements it produces are already
    // degenerate. Two forms: the raw scalar, and the target edge length l * scalar it means.
    Eigen::MatrixXd S(vs.size(), 1), Ltgt(vs.size(), 1), LAB(vs.size(), 1), VID(vs.size(), 1);
    for (size_t k = 0; k < vs.size(); ++k) {
        const size_t vid = vs[k].vid(*this);
        V.row(k) = m_vertex_attribute[vid].m_posf;
        S(k, 0) = m_vertex_attribute[vid].m_sizing_scalar;
        Ltgt(k, 0) = m_params.l * S(k, 0);
        LAB(k, 0) = m_vertex_extra[vid].label;
        VID(k, 0) = double(vid);
    }

    // Front convergence diagnostics, as point data: the vertex measure the loop reports next to
    // what it does not, so the two can be compared at the same vertex.
    //
    //   front_conv_ratio      front_vertex_conv_ratio(): the vertex's own relative error
    //                         |relative_residual()| over the relative bar -- the chord term's
    //                         measure at the vertex alone, its distance to the level set along
    //                         the field over front_conv. <= 1 reads as "placed". The loop
    //                         reports it and does not exit on it (EnergyCriterion::converged()).
    //   front_residual_rel    residual_length() over front_conv: the vertex's actual distance to
    //                         the level set, as a MULTIPLE OF THE BAR, so < 1 is converged. Never
    //                         tested; the same number as front_conv_ratio up to rounding.
    //   front_grad_norm       |grad Phi| at the vertex. The objective's pull is built from this,
    //                         so where it collapses the Newton step collapses with it.
    //   front_complex_distance the plain Euclidean distance from the vertex to the WHOLE input
    //                         complex, straight off the BVH. Not a field measure: it does not go
    //                         through potential_for(), so it is the same number whatever
    //                         offset_field is and whichever region the vertex belongs to, and
    //                         target_distance is what it should equal. For the smooth field it is
    //                         the only Euclidean number on the frame -- residual_length() there is
    //                         the length to the smooth level set, not to the complex. -2 before the
    //                         BVH exists (the construction frames written ahead of it). Several
    //                         entries of offsets: the distance to the vertex's own piece
    //                         (place_piece()), whose target_distance it should equal.
    //
    // Together they separate "placed" from "stationary but wrong": where the field gives the
    // objective no gradient to move along (front_grad_norm near zero, as on the medial axis of
    // the smooth field), the vertex stops while front_conv_ratio stays at whatever error the
    // geometry left. -1 marks a vertex that is not on the front, -2 a value that is not finite.
    // Debug output only. Same fields as 3D.
    // MEASURED AGAINST A FRESHLY DERIVED BAND-REGION MAP. Every one of these reads the vertex's
    // own region's field through potential_for(vid) -> m_vertex_region, and that member is
    // rebuilt only once a turn. Between rebuilds it is stale two different ways: a split appends
    // vertices it does not cover (harmless -- vertex_region() bounds-checks and they fall back to
    // the union field), and a base pass consolidates and renumbers every vid mid-pass, after
    // which its entries name the WRONG vertices and the measures come out as residuals of tens
    // of delta and ratios in the thousands. Testing the map's size caught the second case only
    // by also catching the first, and refused 240 of this model's 281 frames.
    //
    // So the map is re-derived here and put back exactly as it was afterwards: the frame is
    // measured against the regions the mesh has AT THIS MOMENT -- which is what
    // energy_criterion() sees, since the loop rebuilds the map before it measures -- and the run
    // reads the same (possibly stale) map after the frame as before it. Nothing about the
    // optimization changes; only the frame stops being unmeasurable. -1 marks a vertex that is
    // not on the front, -2 a value that is not finite; there is no longer a "not measured" case.
    Eigen::MatrixXd CR(vs.size(), 1), RL(vs.size(), 1), GN(vs.size(), 1), MA(vs.size(), 1),
        CD(vs.size(), 1);
    std::vector<int> saved_face_region, saved_vertex_region;
    const bool region_map_refreshed = !m_region_potentials.empty();
    if (region_map_refreshed) {
        saved_face_region = m_face_region;
        saved_vertex_region = m_vertex_region;
        assign_band_regions(/*log=*/false);
    }
    {
        const auto finite_or = [](const double x) { return std::isfinite(x) ? x : -2.; };
        for (size_t k = 0; k < vs.size(); ++k) {
            CR(k, 0) = RL(k, 0) = GN(k, 0) = MA(k, 0) = CD(k, 0) = -1.;
            const size_t vid = vs[k].vid(*this);
            if (!m_vertex_extra[vid].m_is_on_offset || !m_vertex_attribute[vid].m_is_rounded) {
                continue;
            }
            const Vector2d p = m_vertex_attribute[vid].m_posf;
            const auto& pot = potential_for(vid);
            CR(k, 0) = finite_or(front_vertex_conv_ratio(vid));
            // RELATIVE to the one bar, so < 1 reads as placed at a glance: the vertex's piece's
            // (one entry: the run's). As in 3D.
            RL(k, 0) = finite_or(
                pot.residual_length(p) / std::max(front_conv_of(place_piece(&vid, 1)), 1e-300));
            GN(k, 0) = finite_or(pot.gradient(p).norm());
            MA(k, 0) = finite_or(front_move_alignment(vid));
            // Several entries of offsets: from the vertex's own piece (its integral's distance,
            // band_exact_for(); 3D's envelope_for()), which its piece's target_distance is what it
            // should equal. As in 3D.
            CD(k, 0) = m_offset_params.offsets.size() > 1 && m_band_exact
                           ? finite_or(band_exact_for(place_piece(&vid, 1))->distance(p))
                       : m_input_complex_bvh ? finite_or(input_complex_distance(p))
                                             : -2.;
        }
    }

    // The front solves since the last frame (m_front_solve_log), as point data:
    //   front_newton_iters   the Newton iterations the vertex's solve took; 10 is the cap.
    //   front_newton_status  polysolve's stop status + 1, NewtonCounters::status_name()'s
    //                        numbering: 2 IterationLimit, 6 GradNormTolerance,
    //                        7 RelGradNormTolerance, 12 LineSearchFailed.
    // -1 where the vertex was not solved since the last frame: not on the front, refused before
    // its solve, or the frame closes an operation pass. DEBUG ONLY, as the log is. As in 3D.
    Eigen::MatrixXd NIT(vs.size(), 1), NST(vs.size(), 1);
    NIT.setConstant(-1.);
    NST.setConstant(-1.);
    for (const FrontSolveRecord& r : m_front_solve_log) {
        if (r.vid >= packed.size() || packed[r.vid] < 0) continue;
        NIT(packed[r.vid], 0) = r.iterations;
        NST(packed[r.vid], 0) = r.status;
    }

    // Fold flag, as point data: 1 at every fold's vertex (offset_surface_foldover_labels(), the
    // fold predicate fold_test()), 0 elsewhere. DEBUG ONLY -- computed only under debug_output,
    // so a plain save_vtu run writes it as all 0 rather than paying for the curve walk and its
    // field angles. Packed like every other point field here, through `packed`.
    Eigen::MatrixXd FOLD(vs.size(), 1);
    FOLD.setZero();
    if (m_offset_params.debug_output) {
        const std::vector<char> fold = offset_surface_foldover_labels();
        for (size_t k = 0; k < vs.size(); ++k) {
            const size_t vid = vs[k].vid(*this);
            if (vid < fold.size() && fold[vid]) FOLD(k, 0) = 1.;
        }
    }

    std::shared_ptr<io::DataWriter> writer;
    writer = std::make_shared<io::DataWriter>(output, kept);
    writer->add_cell_field("amips", amips);
    for (int64_t i = 0; i < m_tags_count; i++) {
        writer->add_cell_field(m_tag_id_to_name[i], tags[i]);
    }
    writer->add_cell_field("offset_tag", tags[m_tags_count]); // also hacky but it works.
    writer->add_field("labels", LAB);
    writer->add_field("vid", VID);
    writer->add_field("sizing_scalar", S);
    writer->add_field("target_edge_length", Ltgt);
    writer->add_field("front_conv_ratio", CR);
    writer->add_field("front_residual_rel", RL);
    writer->add_field("front_grad_norm", GN);
    writer->add_field("front_move_align", MA);
    writer->add_field("front_complex_distance", CD);
    writer->add_field("offset_foldover", FOLD);
    writer->add_field("front_newton_iters", NIT);
    writer->add_field("front_newton_status", NST);
    writer->write_mesh_and_log(path + ".vtu", V, F, paraviewo::CellType::Triangle);

    // The front's per-CHORD convergence measure, as a companion line mesh `<path>_front.vtu`: a
    // triangle .vtu has nowhere to put an edge quantity. Same packed vertex indexing as the
    // frame above, so a viewer can key the field onto the offset curve it derives from the
    // triangles, by vertex pair. The 3D twin writes the same fields on its `_off.vtu`.
    //
    //   front_err_ratio   the root of edge_offset_term(): the RMS over the chord's
    //                     stencil_order stencil of relative_residual() -- the distance to the
    //                     level set along the field over target_distance -- over the one bar as
    //                     a fraction of it. > 1 is what makes a chord refinable, and the same
    //                     number at 1 point is what makes a vertex placed. -1 unmeasurable,
    //                     including a chord with an end that is not a front vertex. Measured
    //                     under the same re-derived region map as the vertex fields above.
    //                     REPLACES front_sag_ratio, the midpoint sag against a separate bar; a
    //                     series mixing the two compares two quantities under one name, so the
    //                     field was renamed rather than redefined in place.
    //   chord_length      |b - a|, so the error can be read against the chord that produced it.
    //   front_ring_ratio  point data, in both front_measure modes: the ring measure at each front
    //                     vertex, sqrt(mean of front_err_ratio^2) over its incident chords with
    //                     both ends front vertices, every chord weighted equally -- the exit test
    //                     under front_measure "vertex_ring" (EnergyCriterion::ring_exit), with
    //                     energy_criterion()'s rules: a vertex with an unmeasurable incident
    //                     chord has none. NaN where there is no ring measure.
    {
        const auto front = [&](const size_t vid) {
            return m_vertex_extra[vid].m_is_on_offset && m_vertex_attribute[vid].m_is_rounded;
        };
        std::vector<std::array<int, 2>> fe;
        std::vector<double> fe_term, fe_len;
        std::vector<char> fe_front;
        for (const Tuple& e : get_edges()) {
            if (!edge_is_offset_surface_live(e)) continue;
            const size_t va = e.vid(*this), vb = e.switch_vertex(*this).vid(*this);
            if (packed[va] < 0 || packed[vb] < 0) continue;
            fe.push_back({packed[va], packed[vb]});
            fe_front.push_back(front(va) && front(vb) ? 1 : 0);
            fe_term.push_back(fe_front.back() ? edge_offset_term(va, vb) : -1.);
            fe_len.push_back(
                (m_vertex_attribute[va].m_posf - m_vertex_attribute[vb].m_posf).norm());
        }
        if (!fe.empty()) {
            Eigen::MatrixXi FE(fe.size(), 2);
            Eigen::MatrixXd ERR(fe.size(), 1), LEN(fe.size(), 1);
            std::vector<double> ring_sum(vs.size(), 0.), ring_n(vs.size(), 0.);
            std::vector<char> ring_bad(vs.size(), 0);
            for (size_t k = 0; k < fe.size(); ++k) {
                FE(k, 0) = fe[k][0];
                FE(k, 1) = fe[k][1];
                ERR(k, 0) = fe_term[k] < 0. ? -1. : std::sqrt(fe_term[k]);
                LEN(k, 0) = fe_len[k];
                if (!fe_front[k]) continue;
                for (const int u : fe[k]) {
                    if (fe_term[k] < 0.) {
                        ring_bad[size_t(u)] = 1;
                    } else {
                        ring_sum[size_t(u)] += fe_term[k];
                        ring_n[size_t(u)] += 1.;
                    }
                }
            }
            Eigen::MatrixXd RING(vs.size(), 1);
            for (size_t k = 0; k < vs.size(); ++k) {
                RING(k, 0) = !ring_bad[k] && ring_n[k] > 0.
                                 ? std::sqrt(ring_sum[k] / ring_n[k])
                                 : std::numeric_limits<double>::quiet_NaN();
            }
            const std::string front_path = path + "_front.vtu";
            std::shared_ptr<io::DataWriter> front_writer =
                std::make_shared<io::DataWriter>(output, kept);
            front_writer->add_cell_field("front_err_ratio", ERR);
            front_writer->add_cell_field("chord_length", LEN);
            front_writer->add_field("vid", VID);
            front_writer->add_field("sizing_scalar", S);
            front_writer->add_field("front_conv_ratio", CR);
            front_writer->add_field("front_ring_ratio", RING);
            front_writer->add_field("front_residual_rel", RL);
            front_writer->add_field("front_grad_norm", GN);
            front_writer->add_field("front_move_align", MA);
            front_writer->add_field("front_complex_distance", CD);
            front_writer->add_field("offset_foldover", FOLD);
            front_writer->add_field("front_newton_iters", NIT);
            front_writer->add_field("front_newton_status", NST);
            front_writer->write_mesh_and_log(front_path, V, FE, paraviewo::CellType::Line);
        }
    }

    // The band-region map back exactly as the run left it (see the frame diagnostics above).
    if (region_map_refreshed) {
        m_face_region.swap(saved_face_region);
        m_vertex_region.swap(saved_vertex_region);
    }

    // surface output
    if (m_has_envelope) {
        const auto out_surf_path = path + "_surf.vtu";
        std::shared_ptr<io::DataWriter> surf_writer;
        surf_writer = std::make_shared<io::DataWriter>(output);
        surf_writer->write_mesh_and_log(
            out_surf_path,
            m_V_envelope,
            m_F_envelope,
            paraviewo::CellType::Line);
    }
}


void TopoOffsetTriMesh::write_phi_grid(const std::string& path, const int n) const
{
    if (!m_params.output_enabled) return;
    // A dense triangulated grid over the bounding box carrying Phi as a vertex field, so a viewer
    // can draw the level set Phi = c as an isoline. The offset is a level set of a field that
    // exists everywhere, and the mesh only ever samples it along one curve.
    if (n < 2 || !m_offset_potential) return;

    const Vector2d lo = m_offset_params.box_min.head<2>();
    const Vector2d hi = m_offset_params.box_max.head<2>();

    MatrixXd V(n * n, 2);
    MatrixXi F(2 * (n - 1) * (n - 1), 3);
    MatrixXd phi(n * n, 1), residual(n * n, 1), euclid(n * n, 1);

    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const int k = j * n + i;
            const Vector2d p(
                lo[0] + (hi[0] - lo[0]) * i / (n - 1),
                lo[1] + (hi[1] - lo[1]) * j / (n - 1));
            V.row(k) = p.transpose();
            // Phi diverges on the input complex, which would flatten the colour map everywhere
            // else; clamped to a few times the level value, which is the range that matters.
            phi(k, 0) =
                std::min(m_offset_potential->value(p), 8. * m_offset_potential->target_level());
            residual(k, 0) = std::min(
                m_offset_potential->residual_length(p),
                8. * m_offset_params.target_distance);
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
        "Write {}_phi.vtu ({}x{} samples of the smooth offset potential; the offset is the "
        "isoline phi = {})",
        path,
        n,
        n,
        m_offset_potential->target_level());
    auto writer = std::make_shared<paraviewo::VTUWriter>();
    writer->add_field("phi", phi);
    writer->add_field("phi_residual_length", residual);
    writer->add_field("euclidean_distance", euclid);
    writer->write_mesh(path + "_phi.vtu", V, F, paraviewo::CellType::Triangle);
}


} // namespace wmtk::components::topological_offset
