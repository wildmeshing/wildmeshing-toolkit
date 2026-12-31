#include <wmtk/io/DataWriter.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>

#include "SimWildMesh.h"

#include "QualityStats.hpp"

#include "wmtk/utils/Rational.hpp"

#include <wmtk/utils/AMIPS.h>
#include <wmtk/envelope/KNN.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SizingField.hpp>
#include <wmtk/utils/TetraQualityUtils.hpp>
#include <wmtk/utils/io.hpp>

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <spdlog/fmt/ostr.h>
#include <spdlog/fmt/bundled/format.h>
#include <wmtk/utils/predicates.hpp>
#include <igl/winding_number.h>
#include <igl/write_triangle_mesh.h>
#include <igl/Timer.h>
#include <igl/orientable_patches.h>
#include <wmtk/utils/EnableWarnings.hpp>
#include <wmtk/utils/GeoUtils.h>
// clang-format on

#include <paraviewo/VTMWriter.hpp>
#include <paraviewo/VTUWriter.hpp>

#include <algorithm>
#include <limits>

#include "expression_parser/Parser.hpp"

namespace wmtk::components::simwild {


CellTag wmtk::components::simwild::SimWildMesh::string_set_to_cell_tag(
    const std::set<std::string>& str_set)
{
    CellTag cell_tag;
    for (const auto& str : str_set) {
        // The background is no tag of its own here: an operation writing it (TagSets.hpp).
        if (str == "ambient") {
            cell_tag.insert(kAmbient);
            continue;
        }
        const auto it = m_tag_name_to_id.find(str);
        if (it != m_tag_name_to_id.end()) {
            cell_tag.insert(it->second);
        } else {
            logger().warn("Tag name {} does not exist! Adding new tag.", str);
            int64_t new_id = m_tags_count++;
            m_tag_name_to_id[str] = new_id;
            m_tag_id_to_name[new_id] = str;
            cell_tag.insert(new_id);
        }
    }
    return cell_tag;
}

void SimWildMesh::set_sizing_field(const nlohmann::json& sizing_field_json)
{
    if (!sizing_field_json.is_array()) {
        log_and_throw_error(
            "sizing_field should be an array of objects, each defining a region and its target "
            "length.");
    }

    for (const auto& region_json : sizing_field_json) {
        if (!region_json.contains("tags")) {
            log_and_throw_error("Each sizing_field entry must contain a 'tags' field.");
        }
        const std::string tags_str_set = region_json["tags"];
        auto& [expr, length] = m_sizing_field.emplace_back();
        expr = expression_parser::parse(tags_str_set, m_tag_name_to_id, m_overlay_tag_ids);

        length = region_json["length"];
        double length_rel = region_json["length_rel"];
        if (length < 0 && length_rel < 0) {
            log_and_throw_error(
                "Each sizing_field entry must specify at least one of 'length' or 'length_rel'.");
        }

        if (length < 0) {
            length = length_rel * m_params.diag_l;
        }

        logger().info("Added sizing field: expr = {}, length = {}", expr->to_string(), length);
    }

    // apply sizing fields to vertices
    for (const Tuple& t : get_tets()) {
        const auto tid = t.tid(*this);
        for (const auto& [expr, length] : m_sizing_field) {
            if (!expr->eval(m_tet_attribute[tid].tags)) {
                continue;
            }
            const auto vs = oriented_tet_vids(tid);
            for (const size_t& vid : vs) {
                auto& s = m_vertex_attribute[vid].m_sizing_scalar;
                s = length / m_params.l; // overwrite previous value
            }
        }
    }
    for (const Tuple& t : get_tets()) {
        const auto tid = t.tid(*this);
        double sizing = 1.0; // default
        for (const auto& [expr, length] : m_sizing_field) {
            if (expr->eval(m_tet_attribute[tid].tags)) {
                sizing = length / m_params.l;
            }
        }
        const auto vs = oriented_tet_vids(tid);
        for (const size_t& vid : vs) {
            auto& s = m_vertex_attribute[vid].m_sizing_scalar;
            s = std::min(s, sizing);
        }
    }
}

void SimWildMesh::apply_sizing_mesh(bool overwrite)
{
    if (!m_sizing_mesh || !overwrite) {
        TetOptimizerMesh::apply_sizing_mesh(overwrite);
        return;
    }
    // The regions' sizing at each vertex, without the cap at the global length: a tet takes the
    // last entry it matches, as in set_sizing_field(), and a vertex the smallest of its tets'.
    std::vector<double> region(vert_capacity(), std::numeric_limits<double>::infinity());
    for (const Tuple& t : get_tets()) {
        const auto tid = t.tid(*this);
        double sizing = -1;
        for (const auto& [expr, length] : m_sizing_field) {
            if (expr->eval(m_tet_attribute[tid].tags)) {
                sizing = length / m_params.l;
            }
        }
        if (sizing < 0) continue;
        for (const size_t vid : oriented_tet_vids(tid)) {
            region[vid] = std::min(region[vid], sizing);
        }
    }
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        auto& va = m_vertex_attribute[vid];
        const double length = sizing_mesh_length(va.m_posf);
        if (!(length > 0)) continue; // not covered: set_sizing_field()'s
        va.m_sizing_scalar = std::min(region[vid], length / m_params.l);
    }
}

void SimWildMesh::set_quality_field(const nlohmann::json& quality_field_json)
{
    if (!quality_field_json.is_array()) {
        log_and_throw_error(
            "quality_field should be an array of objects, each defining a region and its "
            "target "
            "quality.");
    }

    for (const auto& region_json : quality_field_json) {
        if (!region_json.contains("tags")) {
            log_and_throw_error("Each quality_field entry must contain a 'tags' field.");
        }
        if (!region_json.contains("quality")) {
            log_and_throw_error("Each quality_field entry must contain a 'quality' field.");
        }
        const std::string tags_str_set = region_json["tags"];
        auto& [expr, quality] = m_quality_field.emplace_back();
        expr = expression_parser::parse(tags_str_set, m_tag_name_to_id, m_overlay_tag_ids);

        quality = region_json["quality"];

        logger().info("Added quality field: expr = {}, quality = {}", expr->to_string(), quality);
    }
}

double SimWildMesh::target_quality(const size_t tid) const
{
    double quality = m_params.stop_energy; // default
    for (const auto& [expr, q] : m_quality_field) {
        if (expr->eval(m_tet_attribute[tid].tags)) {
            quality = q;
        }
    }
    return quality;
}

double SimWildMesh::target_quality(const Tuple& t) const
{
    const auto tid = t.tid(*this);
    return target_quality(tid);
}

double SimWildMesh::quality_rel(const size_t tid) const
{
    return std::cbrt(m_tet_attribute[tid].m_quality) / target_quality(tid);
}

double SimWildMesh::quality_rel(const Tuple& t) const
{
    return quality_rel(t.tid(*this));
}

std::tuple<double, double> SimWildMesh::optimization_quality_stats()
{
    // m_quality is AMIPS cubed, so the cube root is what shares units with the targets.
    const QualityBreakdown breakdown = collect_quality_breakdown(
        tet_capacity(),
        m_quality_field,
        m_params.stop_energy,
        [this](size_t tid) { return tuple_from_tet(tid).is_valid(*this); },
        [this](size_t tid) -> const CellTag& { return m_tet_attribute[tid].tags; },
        [this](size_t tid) { return std::cbrt(m_tet_attribute[tid].m_quality); });

    if (m_sim_params.verbose_quality_stats) {
        log_quality_breakdown(breakdown);
    }

    return {breakdown.max_relative, breakdown.avg_relative};
}

std::array<size_t, 3> SimWildMesh::orient_tracked_face(
    const std::array<size_t, 3>& f,
    const std::vector<size_t>& tets) const
{
    if (tets.size() != 2) return TetOptimizerMesh::orient_tracked_face(f, tets);
    const CellTag& a = m_tet_attribute.at(tets[0]).tags;
    const CellTag& b = m_tet_attribute.at(tets[1]).tags;
    if (a == b) return TetOptimizerMesh::orient_tracked_face(f, tets);
    return face_out_of(a < b ? tets[0] : tets[1], f);
}

std::vector<int64_t> SimWildMesh::tet_tags(const size_t tid) const
{
    const CellTag& t = m_tet_attribute.at(tid).tags;
    return {t.begin(), t.end()};
}

void SimWildMesh::update_attributes()
{
    if (m_params.preserve_topology) {
        // If we are preserving topology, we don't need to update the attributes.
        return;
    }

    // Vertices are accumulated from the faces below, so clear first and OR in afterwards --
    // a vertex is on the surface iff at least one incident face is.
    for (size_t vid = 0; vid < vert_capacity(); ++vid) {
        if (!tuple_from_vertex(vid).is_valid(*this)) {
            continue;
        }
        m_vertex_attribute[vid].m_is_on_surface = false;
    }

    for (size_t tid = 0; tid < tet_capacity(); ++tid) {
        if (!tuple_from_tet(tid).is_valid(*this)) {
            continue;
        }
        for (int j = 0; j < 4; ++j) {
            const Tuple face = tuple_from_face(tid, j);
            const size_t fid = face.fid(*this);
            if (!m_face_attribute[fid].m_is_surface_fs) {
                // only surface faces are of interest
                continue;
            }
            const auto opposite = face.switch_tetrahedron(*this);

            // A hull face has no second tag to differ from, so it is not an interface.
            const bool is_interface =
                opposite.has_value() &&
                m_tet_attribute[tid].tags != m_tet_attribute[opposite->tid(*this)].tags;

            // A tagged face stays surface wherever it lies.
            if (is_interface || has_face_tag(m_face_attribute[fid].labels())) {
                for (const size_t vid : get_face_vids(face)) {
                    m_vertex_attribute[vid].m_is_on_surface = true;
                }
                continue;
            }

            // This face no longer is on the surface, nor bounds any input: its labels go too, as
            // SurfaceTagAttributes::reset() leaves an untracked face. Kept, a collapse merging
            // this face into a tracked one (SurfaceTagAttributes::merge() unites the labels)
            // would hold that face to these inputs' envelopes as well, unchecked: a collapse
            // checks only the faces through the vertex it removes, and the tracked face does not
            // move. The first check to see it is a later split's, which throws.
            auto& attr = m_face_attribute[fid];
            attr.m_is_surface_fs = false;
            attr.labels_mut().clear();
        }
    }

    if (m_params.perform_sanity_checks) {
        check_interface_faces_tagged(true);
    }
}

bool SimWildMesh::face_holds(const Tuple& f, const int label) const
{
    const LabelIds& labels = m_face_attribute.at(f.fid(*this)).labels();
    if (label >= 0 && !labels.contains(LabelId(label))) return false;
    const int n = int(m_face_tag_names.size());
    if (label < 0 ? has_face_tag(labels) : label < n) return true;
    const auto opposite = f.switch_tetrahedron(*this);
    if (!opposite) return false;
    const CellTag& in = m_tet_attribute.at(f.tid(*this)).tags;
    const CellTag& out = m_tet_attribute.at(opposite->tid(*this)).tags;
    return label < 0 ? in != out : in.count(label - n) != out.count(label - n);
}

std::vector<size_t> SimWildMesh::active_vertices() const
{
    // SimWild's quality target is per tag. Normalize each cell by its own target before
    // applying the shared margin; using TetOptimizerMesh's single global threshold silently
    // skips cells whose tag requests a stricter target.
    return utils::active_vertices(
        vert_capacity(),
        tet_capacity(),
        [this](size_t tid) { return tuple_from_tet(tid).is_valid(*this); },
        [this](size_t tid) { return quality_rel(tid); },
        [this](size_t tid) { return oriented_tet_vids(tid); },
        m_params.skip_good_regions_margin,
        [this](size_t vid) { return m_vertex_attribute[vid].m_is_on_surface; });
}

bool SimWildMesh::check_mesh_quality(double& max_rel_quality, const bool verbose) const
{
    bool all_good = true;
    size_t num_bad = 0;
    size_t num_total = 0;
    max_rel_quality = 0;
    for (int i = 0; i < tet_capacity(); i++) {
        const Tuple tup = tuple_from_tet(i);
        if (!tup.is_valid(*this)) {
            continue;
        }
        num_total++;
        double rel_quality = quality_rel(i);
        max_rel_quality = std::max(max_rel_quality, rel_quality);
        if (rel_quality > 1.0) {
            all_good = false;
            num_bad++;
        }
    }
    if (verbose) {
        logger().info(
            "Bad elements: {} of {}, max relative quality: {:.6}",
            num_bad,
            num_total,
            max_rel_quality);
    }
    return all_good;
}


bool SimWildMesh::check_interface_faces_tagged(const bool verbose) const
{
    size_t num_interface = 0; // faces between unlike tags
    size_t num_surface = 0; // faces marked m_is_surface_fs
    size_t num_missing = 0; // unlike tags, not marked
    size_t num_spurious = 0; // marked, but tags are equal
    size_t num_hull = 0; // marked, but only one incident tet
    // Only the first few are worth naming; a systematic failure would otherwise flood the log.
    constexpr size_t max_reported = 10;

    for (const Tuple& face : get_faces()) {
        const size_t tid = face.tid(*this);
        const size_t fid = face.fid(*this);
        const bool marked = m_face_attribute[fid].m_is_surface_fs;
        // A tagged face is surface by its tag, not by the tets around it.
        if (marked && has_face_tag(m_face_attribute[fid].labels())) {
            num_surface++;
            continue;
        }
        const auto opposite = face.switch_tetrahedron(*this);

        if (!opposite.has_value()) {
            // Hull face: it has no second tag to differ from, so it cannot be an
            // interface. Counted apart from the interior faces below -- whether the hull
            // ought to carry the flag is a convention, not a corruption.
            if (marked) {
                num_surface++;
                num_hull++;
                if (verbose && num_hull <= max_reported) {
                    logger().warn("Surface face {} on hull, incident to tet {} only", fid, tid);
                }
            }
            continue;
        }
        const size_t other = opposite->tid(*this);

        if (marked) {
            num_surface++;
        }

        if (m_tet_attribute[tid].tags != m_tet_attribute[other].tags) {
            num_interface++;
            if (!marked) {
                num_missing++;
                if (verbose && num_missing <= max_reported) {
                    logger().error(
                        "Untagged interface face {} between tets {} and {}",
                        fid,
                        tid,
                        other);
                }
            }
        } else if (marked) {
            num_spurious++;
            if (verbose && num_spurious <= max_reported) {
                logger()
                    .error("Surface face {} between like-tagged tets {} and {}", fid, tid, other);
            }
        }
    }

    if (verbose) {
        const auto elided = [](size_t n) {
            if (n > max_reported) {
                logger().error("({} further offending faces not listed)", n - max_reported);
            }
        };
        if (num_missing == 0 && num_spurious == 0) {
            logger().info(
                "Interface faces: {} of {} tagged, {} surface faces, all between unlike tags",
                num_interface,
                num_interface,
                num_surface);
        } else {
            if (num_missing > 0) {
                logger().error(
                    "Interface faces: {} of {} NOT tagged as surface",
                    num_missing,
                    num_interface);
                elided(num_missing);
            }
            if (num_spurious > 0) {
                logger().error(
                    "Surface faces: {} of {} between LIKE-tagged tets",
                    num_spurious,
                    num_surface);
                elided(num_spurious);
            }
        }
        if (num_hull > 0) {
            logger().warn("{} surface faces lie on the hull (not counted as violations)", num_hull);
        }
    }
    return num_missing == 0 && num_spurious == 0;
}


size_t SimWildMesh::refine_sizing_around_worst(double)
{
    const int n_rings = std::max(0, m_params.stuck_refine_rings);

    // m_quality stores AMIPS^3, so the energy the "max energy" refers to is its cube root.
    const auto worst = utils::select_worst_cells(
        tet_capacity(),
        [this](size_t tid) { return tuple_from_tet(tid).is_valid(*this); },
        [this](size_t tid) {
            const double target = target_quality(tid);
            return std::cbrt(m_tet_attribute[tid].m_quality) / target; // relative quality
        },
        1.0,
        m_params.stuck_refine_num_worst);

    if (worst.empty()) {
        return 0;
    }

    // If force-split is on, record the LONGEST edge of each worst tet. split_all_edges
    // force-splits exactly those edges (bypasses the length gate), so a stuck sliver's
    // long edge is split immediately -- WITHOUT changing the sizing field.
    m_force_split_edges.clear();
    if (m_params.stuck_refine_force_split) {
        for (const auto& [_, tid] : worst) {
            const auto e = utils::longest_edge(
                oriented_tet_vids(tid),
                [this](size_t vid) -> const Vector3d& { return m_vertex_attribute[vid].m_posf; });
            m_force_split_edges.insert(e);
        }
    }

    // Seed the region with the worst tets' vertices, then BFS n_rings hops.
    std::vector<size_t> seeds;
    seeds.reserve(4 * worst.size());
    for (const auto& [_, tid] : worst) {
        for (const size_t v : oriented_tet_vids(tid)) {
            seeds.push_back(v);
        }
    }
    const auto region = utils::grow_vertex_region(seeds, n_rings, [this](size_t v) {
        return get_one_ring_vids_for_vertex_adj(v);
    });

    // Apply the multiplicative refinement, clamped at the floor.
    const auto refined = utils::apply_sizing_refinement(
        region,
        m_params.stuck_refine_factor,
        m_params.stuck_refine_floor(),
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; });
    utils::warn_if_sizing_at_floor(
        m_warned_sizing_floor,
        region.size(),
        refined.size(),
        m_params.stuck_refine_floor(),
        m_params.l,
        m_params.eps,
        worst.back().first);

    // Grade the refined region into its surroundings (monotone, only lowers).
    gradation_smooth_sizing(m_params.stuck_refine_gradation, refined);

    // restrict sizing scalar according to sizing field
    for (const Tuple& t : get_tets()) {
        const auto tid = t.tid(*this);
        double sizing = std::numeric_limits<double>::max();
        for (const auto& [expr, length] : m_sizing_field) {
            if (expr->eval(m_tet_attribute[tid].tags)) {
                sizing = std::min(sizing, length / m_params.l);
            }
        }
        const auto vs = oriented_tet_vids(tid);
        for (const size_t& vid : vs) {
            auto& s = m_vertex_attribute[vid].m_sizing_scalar;
            s = std::min(s, sizing);
        }
    }

    logger().info(
        "[stuck-refine] worst {} tets (relE {:.4}), refined {} of {} region vertices",
        worst.size(),
        worst.back().first,
        refined.size(),
        region.size());
    return refined.size();
}


void SimWildMesh::init_label_envelopes(const double eps, const bool exact)
{
    const size_t n =
        init_input_envelopes(m_V_envelope, m_F_envelope, m_F_envelope_labels, eps, exact);
    if (n > 0) {
        logger().info(
            "label envelopes: {} face tags and {} tet tags, each surface face held to its own "
            "(eps {:.6})",
            m_face_tag_names.size(),
            n > m_face_tag_names.size() ? n - m_face_tag_names.size() : 0,
            eps);
    }
}

void SimWildMesh::init_envelope(const MatrixXd& V, const MatrixXi& F)
{
    if (m_envelope) {
        log_and_throw_error("Envelope was already initialized once.");
    }
    if (V.size() == 0 || F.size() == 0) {
        log_and_throw_error("Envelope vertices and faces cannot be empty.");
    }

    assert(m_V_envelope.empty() && m_F_envelope.empty());
    assert(V.cols() == 3); // vertices must be in 3D
    assert(F.cols() == 3); // envelope must be triangles


    m_V_envelope.resize(V.rows());
    for (size_t i = 0; i < m_V_envelope.size(); ++i) {
        m_V_envelope[i] = V.row(i);
    }
    m_F_envelope.resize(F.rows());
    for (size_t i = 0; i < m_F_envelope.size(); ++i) {
        m_F_envelope[i] = F.row(i);
    }

    m_envelope = std::make_shared<Envelope>(!m_sim_params.use_sample_envelope);
    m_envelope->init(m_V_envelope, m_F_envelope, m_envelope_eps);
    logger().info(
        "Envelope: {} (eps {:.6})",
        m_envelope->use_exact ? "EXACT" : "sampled",
        m_envelope_eps);
}

std::string SimWildMesh::label_name(const size_t bit) const
{
    if (bit < m_face_tag_names.size()) return m_face_tag_names[bit];
    const size_t j = bit - m_face_tag_names.size();
    const std::vector<std::string> labels = io::tag_labels(m_tag_id_to_name, m_tags_count);
    return j < labels.size() ? labels[j] : fmt::format("label bit {}", bit);
}

MeshData SimWildMesh::envelope_data(
    const utils::FeatureInputs& curves,
    const std::vector<std::string>& curve_names) const
{
    const std::vector<LabelIds>& sets = m_F_envelope_labels.size() == m_F_envelope.size()
                                            ? m_F_envelope_labels
                                            : m_F_envelope_face_sets;
    MeshData out;
    const MeshData faces = io::geometry_data(m_V_envelope, m_F_envelope, CellType::Triangle);
    if (sets.size() != m_F_envelope.size()) {
        io::append_envelope_block(out, faces, CellType::Triangle, {}, {});
        return out;
    }
    std::vector<std::string> names = m_face_tag_names;
    const std::vector<std::string> tet_labels = io::tag_labels(m_tag_id_to_name, m_tags_count);
    names.insert(names.end(), tet_labels.begin(), tet_labels.end());
    names.resize(std::min(names.size(), max_labels));
    io::append_envelope_block(out, faces, CellType::Triangle, sets, names);
    std::vector<LabelIds> curve_sets;
    for (const int k : curves.edge_input) {
        curve_sets.push_back(k >= 0 && k < max_labels ? LabelIds{LabelId(k)} : LabelIds{});
    }
    io::append_envelope_block(
        out,
        io::geometry_data(curves.edge_vertices, curves.edges, CellType::Edge),
        CellType::Edge,
        curve_sets,
        curve_names);
    io::append_envelope_points(out, curves.points, m_input_point_labels, m_point_names);
    return out;
}

void SimWildMesh::set_envelope_around_tags()
{
    m_V_envelope.clear();
    m_F_envelope.clear();
    m_F_envelope_labels.clear();
    m_F_envelope_face_sets.clear();
    std::vector<int> row(vert_capacity(), -1);
    for (const Tuple& f : get_faces()) {
        LabelIds set = face_tags_of(m_face_attribute[f.fid(*this)].labels());
        if (const auto opp = f.switch_tetrahedron(*this)) {
            const auto& a = m_tet_attribute[f.tid(*this)].tags;
            const auto& b = m_tet_attribute[opp->tid(*this)].tags;
            for (const auto& [x, y] : {std::pair(&a, &b), std::pair(&b, &a)}) {
                for (const int64_t t : *x) {
                    const size_t bit = m_face_tag_names.size() + size_t(t);
                    if (!y->count(t) && bit < max_labels) set.insert(LabelId(bit));
                }
            }
        }
        if (set.none()) continue;
        Vector3i r;
        const auto vids = get_face_vids(f);
        for (int k = 0; k < 3; ++k) {
            int& v = row[vids[k]];
            if (v < 0) {
                v = int(m_V_envelope.size());
                m_V_envelope.push_back(m_vertex_attribute[vids[k]].m_posf);
            }
            r[k] = v;
        }
        m_F_envelope.push_back(r);
        m_F_envelope_labels.push_back(set);
    }
}

// util functions for union find
int find_uf(int v, std::vector<int>& parent)
{
    int root = v;
    while (parent[root] != root) {
        root = parent[root];
    }
    // path compression optimization
    while (parent[v] != root) {
        int next = parent[v];
        parent[v] = root;
        v = next;
    }
    return root;
}

void union_uf(int u, int v, std::vector<int>& parent)
{
    int root_u = find_uf(u, parent);
    int root_v = find_uf(v, parent);
    if (root_u != root_v) {
        parent[root_u] = root_v;
    }
}

void SimWildMesh::write_vtu(
    const std::string& path,
    MeshMap* output,
    const std::vector<std::pair<std::string, std::vector<double>>>& cell_fields,
    const std::vector<std::pair<std::string, std::vector<double>>>& vertex_fields)
{
    if (!m_params.output_enabled && !output) return;
    // consolidate_mesh();
    const std::string out_path = path + ".vtu";
    const auto& vs = get_vertices();
    const auto& tets = get_tets();
    const auto faces = get_faces_by_condition([](auto& f) { return f.m_is_surface_fs; });
    std::vector<simplex::Edge> edges;
    for (const Tuple& t : get_edges()) {
        simplex::Edge e = simplex_from_edge(t);
        if (is_order_2_edge(e.vertices())) {
            edges.push_back(e);
        }
    }

    MatrixXd V(vert_capacity(), 3);
    MatrixXi T(tet_capacity(), 4);
    MatrixXi F(faces.size(), 3);
    MatrixXi E(edges.size(), 2);

    V.setZero();
    T.setZero();
    F.setZero();
    E.setZero();

    VectorXd v_sizing_field(vert_capacity());
    v_sizing_field.setZero();
    VectorXd v_order(vert_capacity());
    v_order.setZero();
    VectorXd v_id(vert_capacity());
    v_id.setZero();
    // A vertex whose exact position has no double representation. V.row(vid) below is its
    // rounding, which is NOT where the vertex is -- so an inverted-looking tet in ParaView is
    // expected here and nowhere else.
    VectorXd v_is_rounded(vert_capacity());
    v_is_rounded.setZero();
    VectorXd v_is_false_surface(vert_capacity());
    v_is_false_surface.setZero();

    std::vector<MatrixXd> tags(m_tags_count, MatrixXd(tet_capacity(), 1));
    VectorXd amips(tet_capacity());
    VectorXd amips_target(tet_capacity());
    VectorXd amips_rel(tet_capacity());
    std::vector<VectorXd> extra(cell_fields.size(), VectorXd::Zero(tet_capacity()));

    int index = 0;
    for (const Tuple& t : tets) {
        size_t tid = t.tid(*this);
        for (size_t k = 0; k < cell_fields.size(); ++k) {
            const std::vector<double>& values = cell_fields[k].second;
            extra[k][index] = tid < values.size() ? values[tid] : 0.;
        }
        for (size_t j = 0; j < m_tags_count; ++j) {
            tags[j](index, 0) = m_tet_attribute[tid].tags.count(j) ? 1 : 0;
        }
        amips[index] = std::cbrt(m_tet_attribute[tid].m_quality);
        amips_target[index] = target_quality(tid);
        amips_rel[index] = quality_rel(tid);

        const auto& tv = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            T(index, j) = tv[j].vid(*this);
        }
        ++index;
    }

    for (size_t i = 0; i < faces.size(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            F(i, j) = faces[i][j];
        }

        const auto [t, fid] = tuple_from_face(faces[i]);
        const size_t tid = t.tid(*this);
        const auto opp = t.switch_tetrahedron(*this);
        if (!opp) {
            continue;
        }
        const size_t other = opp->tid(*this);
        if (m_tet_attribute[tid].tags == m_tet_attribute[other].tags) {
            // mark vertices
            for (size_t j = 0; j < 3; ++j) {
                v_is_false_surface[faces[i][j]] = 1;
            }
        }
    }

    for (size_t i = 0; i < edges.size(); ++i) {
        E(i, 0) = edges[i].vertices()[0];
        E(i, 1) = edges[i].vertices()[1];
    }

    for (const Tuple& v : vs) {
        const size_t vid = v.vid(*this);
        V.row(vid) = m_vertex_attribute[vid].m_posf;
        v_sizing_field[vid] = m_vertex_attribute[vid].m_sizing_scalar;
        v_order[vid] = m_vertex_attribute[vid].m_order;
        v_id[vid] = vid;
        v_is_rounded[vid] = m_vertex_attribute[vid].m_is_rounded ? 1 : 0;
    }

    if (output) T.conservativeResize(tets.size(), 4);
    io::DataWriter writer(output);

    for (size_t j = 0; j < m_tags_count; ++j) {
        if (m_tag_id_to_name.count(j)) {
            writer.add_cell_field(m_tag_id_to_name[j], tags[j]);
        } else {
            writer.add_cell_field(fmt::format("tag_{}", j), tags[j]);
        }
    }
    writer.add_cell_field("quality", amips);
    writer.add_cell_field("quality_target", amips_target);
    writer.add_cell_field("quality_rel", amips_rel);
    for (size_t k = 0; k < cell_fields.size(); ++k) {
        writer.add_cell_field(cell_fields[k].first, extra[k]);
    }
    writer.add_field("sizing_field", v_sizing_field);
    writer.add_field("vid", v_id);
    writer.add_field("is_rounded", v_is_rounded);
    writer.add_field("is_false_surface", v_is_false_surface);
    for (const auto& [name, values] : vertex_fields) {
        VectorXd field = VectorXd::Zero(vert_capacity());
        for (size_t v = 0; v < values.size() && v < size_t(field.size()); ++v) {
            field[v] = values[v];
        }
        writer.add_field(name, field);
    }
    writer.write_mesh_and_log(out_path, V, T, paraviewo::CellType::Tetrahedron);

    // surface
    const std::string surf_out_path = path + "_surf.vtu";
    {
        io::DataWriter surf_writer(output);
        surf_writer.add_field("sizing_field", v_sizing_field);
        surf_writer.add_field("order", v_order);
        surf_writer.add_field("vid", v_id);
        surf_writer.add_field("is_false_surface", v_is_false_surface);

        surf_writer.write_mesh_and_log(surf_out_path, V, F, paraviewo::CellType::Triangle);
    }
    // edges
    const std::string edge_out_path = path + "_edge.vtu";
    {
        io::DataWriter edge_writer(output);
        edge_writer.add_field("sizing_field", v_sizing_field);
        edge_writer.add_field("order", v_order);
        edge_writer.add_field("vid", v_id);


        edge_writer.write_mesh_and_log(edge_out_path, V, E, paraviewo::CellType::Line);
    }

    // VTM
    const std::string vtm_path = path + ".vtm";
    paraviewo::VTMWriter vtm(m_debug_print_counter);
    vtm.add_dataset("tets", "mesh", out_path);
    vtm.add_dataset("faces", "mesh", surf_out_path);
    vtm.add_dataset("edges", "mesh", edge_out_path);
    if (!output) vtm.save(vtm_path);
}

void SimWildMesh::write_surface(const std::string& path) const
{
    if (!m_params.output_enabled) return;
    std::vector<std::array<size_t, 3>> outface;
    for (const Tuple& f : get_faces()) {
        if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) {
            continue;
        }
        const auto verts = get_face_vertices(f);
        std::array<size_t, 3> vids = {
            {verts[0].vid(*this), verts[1].vid(*this), verts[2].vid(*this)}};
        outface.emplace_back(vids);
    }
    Eigen::MatrixXd matV = Eigen::MatrixXd::Zero(vert_capacity(), 3);
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        matV.row(vid) = m_vertex_attribute[vid].m_posf;
    }
    Eigen::MatrixXi matF(outface.size(), 3);
    for (size_t i = 0; i < outface.size(); i++) {
        matF.row(i) << outface[i][0], outface[i][1], outface[i][2];
    }
    igl::write_triangle_mesh(path, matV, matF);

    logger().info("Output face size {}", outface.size());
}

void SimWildMesh::init_vertex_order()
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

double SimWildMesh::tet_volume(const size_t tid) const
{
    const auto vs = oriented_tet_vids(tid);
    const Vector3d& p0 = m_vertex_attribute[vs[0]].m_posf;
    const Vector3d& p1 = m_vertex_attribute[vs[1]].m_posf;
    const Vector3d& p2 = m_vertex_attribute[vs[2]].m_posf;
    const Vector3d& p3 = m_vertex_attribute[vs[3]].m_posf;

    const Vector3d a = (p1 - p0);
    const Vector3d b = (p2 - p0);
    const Vector3d c = (p3 - p0);

    const double v = (1. / 6.) * a.cross(b).dot(c);

    return std::abs(v);
}

} // namespace wmtk::components::simwild
