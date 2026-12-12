#include <set>
#include "SimWildMesh.h"
#include "TightSealGeom.hpp"

#include <wmtk/utils/SimplicialEmbedding.hpp>

#include <array>
#include <map>
#include <numeric>
#include <optional>


#include <unordered_set>

namespace wmtk::components::simwild {

std::vector<ConnectedComponent> SimWildMesh::compute_connected_components(
    const CellTag& tag_in) const
{
    std::vector<int> comp_id(tet_capacity(), -1);
    std::vector<ConnectedComponent> components;

    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (comp_id[tid] != -1) {
            continue;
        }

        const CellTag& tag = m_tet_attribute[tid].tags;

        // check if face contains the tag_in tags
        if (!has_tags(tag, tag_in, m_overlay_tag_ids)) {
            continue;
        }

        const int comp_idx = (int)components.size();
        ConnectedComponent& comp = components.emplace_back();

        comp.cells.push_back(tid);
        comp_id[tid] = comp_idx;

        for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
            const size_t cur = comp.cells[i];
            comp.volume += tet_volume(cur);
            for (int j = 0; j < 4; ++j) {
                const Tuple edge_tup = tuple_from_face(cur, j);
                const auto t_opp = edge_tup.switch_tetrahedron(*this);
                if (!t_opp) {
                    comp.touches_boundary = true;
                    continue;
                }
                const size_t nbr = t_opp->tid(*this);
                if (comp_id[nbr] != -1) {
                    // components should never connect to other components
                    if (comp_id[nbr] != comp_idx) {
                        log_and_throw_error(
                            "Components {} and {} are neighboring.",
                            comp_idx,
                            comp_id[nbr]);
                    }
                    // already in a component
                    continue;
                }
                const CellTag& ntag = m_tet_attribute[nbr].tags;
                if (!has_tags(ntag, tag_in, m_overlay_tag_ids)) {
                    continue;
                }
                comp_id[nbr] = comp_idx;
                comp.cells.push_back(nbr);
            }
        }
    }

    return components;
}

std::vector<ConnectedComponent> SimWildMesh::compute_connected_components(const ExprPtr& expr) const
{
    std::vector<int> comp_id(tet_capacity(), -1);
    std::vector<ConnectedComponent> components;

    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (comp_id[tid] != -1) {
            continue;
        }

        const CellTag& tag = m_tet_attribute[tid].tags;

        // check if face contains the tag_in tags
        if (!expr->eval(tag)) {
            continue;
        }

        const int comp_idx = (int)components.size();
        ConnectedComponent& comp = components.emplace_back();

        comp.cells.push_back(tid);
        comp_id[tid] = comp_idx;

        for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
            const size_t cur = comp.cells[i];
            comp.volume += tet_volume(cur);
            for (int j = 0; j < 4; ++j) {
                const Tuple edge_tup = tuple_from_face(cur, j);
                const auto t_opp = edge_tup.switch_tetrahedron(*this);
                if (!t_opp) {
                    comp.touches_boundary = true;
                    continue;
                }
                const size_t nbr = t_opp->tid(*this);
                if (comp_id[nbr] != -1) {
                    // components should never connect to other components
                    if (comp_id[nbr] != comp_idx) {
                        log_and_throw_error(
                            "Components {} and {} are neighboring.",
                            comp_idx,
                            comp_id[nbr]);
                    }
                    // already in a component
                    continue;
                }
                const CellTag& ntag = m_tet_attribute[nbr].tags;
                if (!expr->eval(ntag)) {
                    continue;
                }
                comp_id[nbr] = comp_idx;
                comp.cells.push_back(nbr);
            }
        }
    }

    return components;
}


std::vector<ConnectedComponent> SimWildMesh::find_holes(const std::vector<CellTag>& tag_in) const
{
    std::vector<int> comp_id(tet_capacity(), -1);
    std::vector<ConnectedComponent> components;

    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (comp_id[tid] != -1) {
            continue;
        }

        const CellTag& tag = m_tet_attribute[tid].tags;

        // check if face contains one of the tag_in tags
        {
            bool is_hole = true;
            for (const CellTag& ti : tag_in) {
                if (has_tags(tag, ti, m_overlay_tag_ids)) {
                    is_hole = false;
                    break;
                }
            }
            if (!is_hole) {
                continue;
            }
        }

        const int comp_idx = (int)components.size();
        ConnectedComponent& comp = components.emplace_back();

        comp.cells.push_back(tid);
        comp_id[tid] = comp_idx;

        for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
            const size_t cur = comp.cells[i];
            comp.volume += tet_volume(cur);
            for (int j = 0; j < 4; ++j) {
                const Tuple edge_tup = tuple_from_face(cur, j);
                const auto t_opp = edge_tup.switch_tetrahedron(*this);
                if (!t_opp) {
                    comp.touches_boundary = true;
                    continue;
                }
                const size_t nbr = t_opp->tid(*this);
                if (comp_id[nbr] != -1) {
                    // holes should never connect to other holes
                    if (comp_id[nbr] != comp_idx) {
                        log_and_throw_error(
                            "Hole componenents {} and {} are neighboring.",
                            comp_idx,
                            comp_id[nbr]);
                    }
                    // already in a component
                    continue;
                }
                const CellTag& ntag = m_tet_attribute[nbr].tags;
                bool n_in_hole = true;
                for (const CellTag& ti : tag_in) {
                    if (has_tags(ntag, ti, m_overlay_tag_ids)) {
                        n_in_hole = false;
                        break;
                    }
                }
                if (!n_in_hole) {
                    continue;
                }
                comp_id[nbr] = comp_idx;
                comp.cells.push_back(nbr);
            }
        }
    }

    return components;
}

void SimWildMesh::fill_holes_topo(const std::vector<CellTag>& fill_holes_tags, double threshold)
{
    if (m_tags_count == 0) {
        logger().warn("fill_holes_topo: no tags, skipping");
        return;
    }

    for (const CellTag& fill_tag : fill_holes_tags) {
        const std::vector<ConnectedComponent> holes = find_holes({fill_tag});

        size_t fill_counter = 0;
        size_t thre_counter = 0;
        size_t bndy_counter = 0;
        for (const ConnectedComponent& comp : holes) {
            if (comp.touches_boundary) {
                ++bndy_counter;
                continue;
            }

            if (threshold >= 0 && comp.volume > threshold) {
                ++thre_counter;
                continue; // only consider holes smaller than the threshold
            }

            ++fill_counter;
            for (const size_t tid : comp.cells) {
                auto& tag = m_tet_attribute[tid].tags;
                add_tags(tag, fill_tag, m_overlay_tag_ids);
            }
        }

        // sanity check
        if (fill_counter + thre_counter + bndy_counter != holes.size()) {
            log_and_throw_error(
                "#holes = {}, #filled = {}, #on_boundary = {}, #too_small = {}",
                holes.size(),
                fill_counter,
                bndy_counter,
                thre_counter);
        }

        logger().info("{} holes filled for tags {}", fill_counter, fill_tag);
    }

    m_F_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMesh::seal_connected_components(
    const std::vector<CellTag>& tag_set,
    const std::vector<ConnectedComponent>& components,
    const std::string& op,
    const CellTag& removed)
{
    // The seal is the march (march_labels) with one label per tag set, two or more, region k
    // being the tets including all of tag_set[k] and a filled tet getting tag_set[k].
    // Every component may take any of them.
    if (tag_set.size() < 2) {
        log_and_throw_error(
            "seal_connected_components needs two or more tag sets, got {}",
            tag_set.size());
    }
    for (const CellTag& tags : tag_set) {
        if (tags.empty()) {
            log_and_throw_error(
                "{}: an empty tag set: every tet includes it, so its region is every tet outside "
                "the tets to fill and tells no side apart",
                op);
        }
    }
    std::vector<size_t> all(tag_set.size());
    std::iota(all.begin(), all.end(), size_t(0));
    const std::vector<std::vector<size_t>> labels(components.size(), all);
    std::vector<char> filled(tet_capacity(), 0);
    std::vector<CellTag> tags_before;
    march_labels(
        components,
        labels,
        tag_set,
        [&](const size_t k, const size_t id) {
            // ambient: TagSets.hpp
            return has_tags(m_tet_attribute[id].tags, tag_set[k], m_overlay_tag_ids);
        },
        removed,
        {},
        filled,
        tags_before,
        op);
}

void SimWildMesh::march_labels(
    const std::vector<ConnectedComponent>& domain,
    const std::vector<std::vector<size_t>>& labels,
    const std::vector<CellTag>& label_tags,
    const std::function<bool(size_t, size_t)>& in_region,
    const CellTag& removed,
    const std::function<double(size_t, size_t)>& field,
    std::vector<char>& filled,
    std::vector<CellTag>& tags_before,
    const std::string& op)
{
    // The one march of resolve_overlaps, tight_seal_topo and tight_seal_geom's fill. Its parts:
    // the field (by default the distance to each label's region outside the domain), the fill
    // (tight_seal_fill, Spencer's PairFill) and the check (tight_seal_topology_check), which warns
    // where a region was left non-manifold: the march leaves it so. Another implementation
    // replaces the fill only.
    //
    // The tets outside the domain are its boundary condition: their tags never change; they
    // may be split (each child keeps its parent's tags) but no vertex moves. They enter the
    // march through the field: the default field is 0 on region k's tets outside the domain, so the
    // vertices the domain shares with region k take k or tie it.
    //
    // The fill used to label a tet by the sign of the distances' difference at its centroid;
    // that difference is not linear, so a tet with every corner on one side could get the
    // other (Geneva, 11-25: a tet with corners 0, 0, +7.6e-4, +1.6e-3 got base at its centroid,
    // -2.8e-4, and base and drive_arm alternated around an edge: both non-manifold there).
    filled.resize(tet_capacity(), 0);
    std::function<double(size_t, size_t)> value = field;
    std::vector<SimpleBVH::BVH> bvhs;
    if (!value) {
        // The default field: the distance to region k's tets outside the domain, through their
        // boundary (tight_seal_boundary_bvh: their faces shared with another tet or on the mesh
        // boundary), each label's built once for every component.
        std::vector<char> in_domain(tet_capacity(), 0);
        for (const ConnectedComponent& comp : domain) {
            for (const size_t id : comp.cells) {
                in_domain[id] = 1;
            }
        }
        std::vector<char> used(label_tags.size(), 0);
        for (const std::vector<size_t>& ls : labels) {
            for (const size_t k : ls) {
                used[k] = 1;
            }
        }
        std::vector<size_t> ids;
        for (const Tuple& t : get_tets()) {
            ids.push_back(t.tid(*this));
        }
        bvhs.resize(label_tags.size());
        for (size_t k = 0; k < label_tags.size(); ++k) {
            if (used[k] && !tight_seal_boundary_bvh(
                               ids,
                               [&](const size_t id) { return !in_domain[id] && in_region(k, id); },
                               bvhs[k])) {
                log_and_throw_error(
                    "{}: no tet of label {} (tags {}) is left outside the tets to fill: "
                    "the distance to them, which decides the fill, is not defined",
                    op,
                    k,
                    label_tags[k]);
            }
        }
        value = [&](const size_t k, const size_t v) {
            return tight_seal::bvh_distance(bvhs[k], m_vertex_attribute[v].m_posf);
        };
    }
    tight_seal_fill(domain, labels, label_tags, value, filled, tags_before, op);
    // the per-tag check against the tags before the operation, the removed ones included
    for (size_t id = 0; id < tags_before.size(); ++id) {
        if (id < filled.size() && filled[id]) {
            tags_before[id].insert(removed.begin(), removed.end());
        }
    }
    tight_seal_topology_check(filled, tags_before, op);
}

void SimWildMesh::keep_largest_connected_component(
    const std::vector<CellTag>& lcc_tags,
    const size_t n_lcc)
{
    for (const CellTag& lcc_tag : lcc_tags) {
        auto components = compute_connected_components(lcc_tag);
        const size_t n = std::min(components.size(), n_lcc);
        logger().info(
            "Found {} components with tag {}, keeping the {} largest.",
            components.size(),
            lcc_tag,
            n);

        if (components.empty()) {
            continue;
        }

        std::multimap<double, size_t> components_by_volume;
        for (size_t i = 0; i < components.size(); ++i) {
            components_by_volume.insert(std::make_pair(components[i].volume, i));
        }

        size_t counter = 0;
        for (const auto& [_, i] : components_by_volume) {
            if (counter + n >= components.size()) {
                break;
            }
            for (const size_t tid : components[i].cells) {
                auto& tag = m_tet_attribute[tid].tags;
                for (const size_t remove_tag : lcc_tag) {
                    tag.erase(remove_tag);
                }
            }
            ++counter;
        }

        // check result
        components = compute_connected_components(lcc_tag);
        if (components.size() != n) {
            log_and_throw_error(
                "Failed to remove components with tag {}. #components = {}",
                lcc_tag,
                components.size());
        }
    }

    m_F_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMesh::tight_seal_topo(
    const std::vector<std::vector<CellTag>>& tight_seal_tag_sets,
    double threshold)
{
    if (m_params.debug_output) {
        write_vtu(fmt::format("debug_{}", m_debug_print_counter++));
    }

    for (const std::vector<CellTag>& tag_set : tight_seal_tag_sets) {
        // Two or more tag sets: the holes next to one alone are fill_holes_topo's.
        if (tag_set.size() < 2) {
            log_and_throw_error(
                "tight_seal_topo needs two or more tags in a tag set (fill_holes_topo fills the "
                "holes of one). Input contains {} tags. Input was {}",
                tag_set.size(),
                tag_set);
        }
        // NOTE (2026-12-09): a tag set is an intersection of tags (an expression of & alone,
        // parsed in simwild.cpp), both what selects its region and what a filled tet gains;
        // tight_seal_geom takes any expression, with fill tags of its own. This may change.

        // The tag sets may not overlap: a tet including two of them would be part of both
        // regions, and the march's distances to both would count it. Checked over every tet,
        // before anything is filled; resolve_overlaps separates them.
        const auto names = [&](const CellTag& tags) {
            std::vector<std::string> out;
            for (const int64_t t : tags) {
                const auto it = m_tag_id_to_name.find(t);
                out.push_back(it != m_tag_id_to_name.end() ? it->second : std::to_string(t));
            }
            return out;
        };
        std::vector<size_t> overlapping;
        for (const Tuple& t : get_tets()) {
            const size_t id = t.tid(*this);
            size_t n_in = 0;
            for (const CellTag& tags : tag_set) {
                n_in += has_tags(m_tet_attribute[id].tags, tags, m_overlay_tag_ids) ? 1 : 0;
            }
            if (n_in > 1) {
                overlapping.push_back(id);
            }
        }
        if (!overlapping.empty()) {
            const size_t id = overlapping.front();
            std::vector<std::vector<std::string>> set_names;
            for (const CellTag& tags : tag_set) {
                set_names.push_back(names(tags));
            }
            Vector3d centroid = Vector3d::Zero();
            for (const size_t v : oriented_tet_vids(id)) {
                centroid += m_vertex_attribute[v].m_posf / 4.;
            }
            log_and_throw_error(
                "tight_seal_topo: the tag sets {} overlap: {} tets include more than one of "
                "them, one with tags {} and its centroid at ({}, {}, {}). Run resolve_overlaps on "
                "them first",
                set_names,
                overlapping.size(),
                names(m_tet_attribute[id].tags),
                centroid[0],
                centroid[1],
                centroid[2]);
        }

        // The holes: the largest face-connected sets of the tets in no tag set. One is sealed if
        // it is enclosed (it does not touch the mesh's boundary), within the threshold, and next
        // to every tag set: a tet of it shares a face with a tet of each. Next to those alone
        // needs no check: a tet sharing a face with a hole is in a tag set, else it would be in
        // the hole.
        const std::vector<ConnectedComponent> holes = find_holes(tag_set);
        std::vector<ConnectedComponent> holes_seal;
        size_t n_boundary = 0;
        size_t n_large = 0;
        size_t n_partial = 0;
        for (const ConnectedComponent& hole : holes) {
            if (hole.touches_boundary) {
                ++n_boundary;
                continue;
            }
            if (threshold >= 0 && hole.volume > threshold) {
                ++n_large;
                continue;
            }
            std::vector<char> next_to(tag_set.size(), 0);
            size_t n_next_to = 0;
            for (const size_t id : hole.cells) {
                for (int j = 0; j < 4; ++j) {
                    const auto t_opp = tuple_from_face(id, j).switch_tetrahedron(*this);
                    if (!t_opp) {
                        continue;
                    }
                    const CellTag& ntag = m_tet_attribute[t_opp->tid(*this)].tags;
                    for (size_t i = 0; i < tag_set.size(); ++i) {
                        if (!next_to[i] && has_tags(ntag, tag_set[i], m_overlay_tag_ids)) {
                            next_to[i] = 1;
                            ++n_next_to;
                        }
                    }
                }
                if (n_next_to == tag_set.size()) {
                    break;
                }
            }
            if (n_next_to == tag_set.size()) {
                holes_seal.push_back(hole);
            } else {
                ++n_partial;
            }
        }

        logger().info(
            "tight_seal_topo: tag sets {}: {} holes, {} of them sealed; left alone: {} touching "
            "the mesh boundary, {} over the threshold, {} not next to every tag set",
            tag_set,
            holes.size(),
            holes_seal.size(),
            n_boundary,
            n_large,
            n_partial);

        if (holes_seal.empty()) {
            continue;
        }

        seal_connected_components(tag_set, holes_seal, "tight_seal_topo");
    }

    m_F_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMesh::tight_seal_geom(
    const std::vector<ExprPtr>& fill_selections,
    const std::vector<CellTag>& fill_tags,
    const double distance,
    const double trace_rel_tol,
    const int64_t min_regions,
    const bool sanity)
{
    if (fill_selections.empty()) {
        log_and_throw_error("tight_seal_geom needs one or more fill selections");
    }
    if (fill_tags.size() != fill_selections.size()) {
        log_and_throw_error(
            "tight_seal_geom needs one fill tag set per fill selection: {} selections, {} tag "
            "sets",
            fill_selections.size(),
            fill_tags.size());
    }
    if (min_regions < 1) {
        log_and_throw_error(
            "tight_seal_geom: min_regions must be at least 1. Input was {}",
            min_regions);
    }
    // the colors of the fill, one per fill selection, and how many a component must border to be
    // filled
    const size_t n = fill_selections.size();
    const size_t needed = size_t(min_regions);
    if (needed > n) {
        logger().warn(
            "tight_seal_geom: min_regions {} is more than the {} fill selections: no part can "
            "border that many colors, so nothing is filled",
            needed,
            n);
    }
    if (!(distance > 0)) {
        log_and_throw_error("tight_seal_geom needs a positive distance. Input was {}", distance);
    }
    if (!(trace_rel_tol > 0 && trace_rel_tol < 1)) {
        log_and_throw_error(
            "tight_seal_geom needs a trace tolerance in (0, 1). Input was {}",
            trace_rel_tol);
    }
    const double radius = distance / 2;

    if (m_params.debug_output) {
        write_vtu(fmt::format("debug_{}", m_debug_print_counter++));
    }

    const auto pos = [&](const size_t vid) -> const Vector3d& {
        return m_vertex_attribute[vid].m_posf;
    };

    // A tet's color for the fill: the one fill selection it satisfies, -1 if none, -2 if several.
    // R, the region closed to find the join region J (the note's input region I, as the log
    // calls it): the tets with a color, the union of the fill selections (since 2026-12-02; until
    // then an expression of its own, tight_seal_geom_input_selection). Both by tag, so they hold
    // for the tets the splits below make.
    const std::function<int(size_t)> color_of = [&](const size_t tid) {
        const CellTag& tag = m_tet_attribute[tid].tags;
        int found = -1;
        for (size_t k = 0; k < n; ++k) {
            if (fill_selections[k]->eval(tag)) {
                if (found >= 0) {
                    return -2;
                }
                found = int(k);
            }
        }
        return found;
    };
    // the overlaps (-2) throw below, before R is read
    const auto in_R = [&](const size_t tid) { return color_of(tid) >= 0; };

    // The fill selections may not overlap: no tet of the mesh may satisfy two of them, so that
    // each color's distance is defined over a region of the mesh no other color shares. Checked
    // on the input, over every tet; a split's children keep their parent's tags, so it holds for
    // the tets the splits below make too.
    std::vector<size_t> overlapping;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (color_of(tid) == -2) {
            overlapping.push_back(tid);
        }
    }
    if (!overlapping.empty()) {
        const size_t tid = overlapping.front();
        const CellTag& tag = m_tet_attribute[tid].tags;
        std::vector<std::string> names;
        for (const int64_t t : tag) {
            const auto it = m_tag_id_to_name.find(t);
            names.push_back(it != m_tag_id_to_name.end() ? it->second : std::to_string(t));
        }
        std::vector<std::string> satisfied;
        for (size_t k = 0; k < n; ++k) {
            if (fill_selections[k]->eval(tag)) {
                satisfied.push_back(fill_selections[k]->to_string());
            }
        }
        Vector3d centroid = Vector3d::Zero();
        for (const size_t v : oriented_tet_vids(tid)) {
            centroid += pos(v) / 4.;
        }
        log_and_throw_error(
            "tight_seal_geom: the fill selections overlap: {} tets satisfy more than one of them; "
            "one, with tags {} and its centroid at ({}, {}, {}), satisfies {}",
            overlapping.size(),
            names,
            centroid[0],
            centroid[1],
            centroid[2],
            satisfied);
    }

    bool can_seal = false;
    for (const Tuple& t : get_tets()) {
        if (in_R(t.tid(*this))) {
            can_seal = true;
            break;
        }
    }

    // 0. R is made simplicially embedded (wmtk/utils/SimplicialEmbedding.hpp): each tet outside R
    // whose four faces lie on R is split at its centroid, then each face outside R whose three
    // edges do, then each edge outside R joining two vertices of R at a third of it, from its
    // lower-id end. Then no tet, face or edge outside R has all its vertices on R: a gap one cell
    // wide between R's vertices gets a vertex inside it, whose label (step 2) decides whether the
    // gap is in J; without it, the labels of R's own vertices alone would decide.
    // It comes before S is traced (step 1) because it changes S. With a small distance, a single
    // edge may join two parts of R across a thin gap: both its ends are on R, so S does not cross
    // it; once it is split, each half can, and S then runs through the gap. Tracing S changes no
    // cell, so R is still embedded for the march back (step 2), and that step's splits keep it
    // so: each child outside R keeps its parent's corner off R.
    // A third, not the midpoint: the midpoint of an edge joining two bodies lies exactly on their
    // bisector wherever its ends are their nearest points, and the fill then splits the edges
    // around it within rounding of it, leaving cells of ulp size. Such cells are tolerated rather
    // than prevented: a vertex the op leaves exact keeps its rational coordinates (the Python
    // route hands them on), and a later remeshing step cleans those cells up. The third only
    // makes them rarer, by not creating such vertices; vertices the mesh already has can still
    // tie (on a mirror plane, say).
    if (can_seal) {
        const wmtk::utils::TetComplex R_complex{
            [&](const size_t vid) {
                for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
                    if (in_R(tid)) {
                        return true;
                    }
                }
                return false;
            },
            [&](const Tuple& e) {
                for (const Tuple& t :
                     get_incident_tets_for_edge(e.vid(*this), switch_vertex(e).vid(*this))) {
                    if (in_R(t.tid(*this))) {
                        return true;
                    }
                }
                return false;
            },
            [&](const Tuple& f) {
                if (in_R(f.tid(*this))) {
                    return true;
                }
                const auto opp = f.switch_tetrahedron(*this);
                return opp.has_value() && in_R(opp->tid(*this));
            },
            [&](const Tuple& t) { return in_R(t.tid(*this)); }};
        // the vertices before the embedding, so that the debug frame marks the ones it makes
        std::vector<char> existed;
        if (m_params.debug_output) {
            existed.assign(vert_capacity(), 0);
            for (const Tuple& t : get_vertices()) {
                existed[t.vid(*this)] = 1;
            }
        }
        m_edge_split_fraction = Rational(1.) / Rational(3.);
        tight_seal::ClearOnExit<std::optional<Rational>> clear_split_fraction{
            m_edge_split_fraction};
        const wmtk::utils::SimplicialEmbeddingStats emb =
            wmtk::utils::simplicial_embedding(*this, R_complex);
        logger().info(
            "tight_seal_geom: simplicial embedding of the regions: split {} tets, {} faces and {} "
            "edges",
            emb.tets_split,
            emb.faces_split,
            emb.edges_split);
        if (emb.refused > 0) {
            logger().warn(
                "tight_seal_geom: {} splits of the simplicial embedding were refused; a tet "
                "outside the regions may still have all its corners on them",
                emb.refused);
        }
        // DEBUG_output: the mesh once R is embedded, before S is traced. Vertex field
        // embedding_vertex: 1 at the vertices the embedding made, 0 elsewhere.
        if (m_params.debug_output) {
            std::vector<double> made(vert_capacity(), 0.);
            for (const Tuple& t : get_vertices()) {
                const size_t vid = t.vid(*this);
                made[vid] = vid >= existed.size() || !existed[vid] ? 1. : 0.;
            }
            write_vtu(
                fmt::format("debug_{}_embedded", m_debug_print_counter++),
                nullptr,
                {},
                {{"embedding_vertex", made}});
        }
    }

    std::vector<size_t> tids;
    std::vector<int> region(tet_capacity(), -1);
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        tids.push_back(tid);
        region[tid] = in_R(tid) ? 0 : -1;
    }

    // m_voronoi_split_fn places the vertex of each split below (split_adjust_position)
    tight_seal::ClearOnExit<std::function<double(const Vector3d&)>> clear_voronoi_split{
        m_voronoi_split_fn};

    // filled[tid]: the fill labelled the tet (added a color's fill tags to it). A split's children
    // inherit it from their parent, so it stays right whichever component's split cuts the tet.
    // For the topology and sanity checks.
    std::vector<char> filled(tet_capacity(), 0);

    std::vector<ConnectedComponent> components_seal;
    // the colors each sealed component is filled with, in increasing order
    std::vector<std::vector<size_t>> components_colors;
    // in_J[id]: the tet is in the join region J (in any component, filled or not)
    std::vector<char> in_J;
    if (!can_seal) {
        logger().warn("tight_seal_geom: no tet satisfies a fill selection, nothing to seal");
    } else {
        // The distance to R: from outside R, the distance to its boundary. dR at every vertex, 0
        // at R's own.
        SimpleBVH::BVH bvh_R;
        tight_seal_boundary_bvh(tids, [&](const size_t tid) { return region[tid] >= 0; }, bvh_R);
        const std::function<double(const Vector3d&)> dist_R = [&](const Vector3d& p) {
            return tight_seal::bvh_distance(bvh_R, p);
        };
        std::vector<bool> on_R(vert_capacity(), false);
        for (const size_t tid : tids) {
            if (region[tid] >= 0) {
                for (const size_t v : oriented_tet_vids(tid)) {
                    on_R[v] = true;
                }
            }
        }
        std::vector<double> dR(vert_capacity(), 0.);
        for (const Tuple& t : get_vertices()) {
            const size_t vid = t.vid(*this);
            dR[vid] = on_R[vid] ? 0. : dist_R(pos(vid));
        }

        // The tolerance of both sphere traces and of the vertices' labels below (whose level the
        // march's splits also take): trace_rel_tol x the mesh's bounding box diagonal,
        // independent of the distance (tight seal v2 note, section 2).
        Vector3d box_lo = Vector3d::Constant(std::numeric_limits<double>::infinity());
        Vector3d box_hi = -box_lo;
        for (const Tuple& t : get_vertices()) {
            box_lo = box_lo.cwiseMin(pos(t.vid(*this)));
            box_hi = box_hi.cwiseMax(pos(t.vid(*this)));
        }
        const double diagonal = (box_hi - box_lo).norm();
        const double tol = trace_rel_tol * diagonal;
        logger().info(
            "tight_seal_geom: tolerance {} ({} x the bounding box diagonal {})",
            tol,
            trace_rel_tol,
            diagonal);

        // 1. The dilation surface S (the note's D), the level set d(x, R) = d/2 (the boundary of
        // R + B), traced on the edges of the tets outside R that cross it and joined in each of
        // those tets. The closing is the part of R + B at least d/2 from S, so J ends where
        // d(x, S) falls to d/2 (to d/2 + tol, with the tolerance of step 2).
        SimpleBVH::BVH bvh_S;
        size_t n_S_traced = 0;
        size_t n_S_failed = 0;
        const bool has_S = tight_seal_dilation_surface_bvh(
            tids,
            region,
            dR,
            dist_R,
            radius,
            tol,
            bvh_S,
            n_S_traced,
            n_S_failed);
        logger().info(
            "tight_seal_geom: dilation surface found on {} edges where d(x, I) = d/2 ({} with no "
            "crossing found, their far end taken)",
            n_S_traced,
            n_S_failed);
        const std::function<double(const Vector3d&)> dist_S = [&](const Vector3d& p) {
            return has_S ? tight_seal::bvh_distance(bvh_S, p)
                         : std::numeric_limits<double>::infinity();
        };

        // 2. The vertices' labels and the marching of J (tight seal v2 note, section 2). Every
        // vertex within d/2 of R, R's own included, is IN if d(v, S) >= d/2 + tol, else OUT; the
        // vertices beyond S are OUT. The tets whose vertices are all IN are marked, R's included.
        // Each edge from an IN vertex to an OUT one is split where d(x, S) falls to d/2 + tol, the
        // labels' level (sphere traced from the IN end, then bisected; tight_seal::level_crossing),
        // and of the tets it makes, those touching its IN end are marked and the others not; the
        // new vertex takes no label. R's tets may thus be split. J is then the marked tets outside
        // R.
        std::vector<char> inside(vert_capacity(), 0);
        size_t n_in = 0;
        // DEBUG_output: each vertex's label, 0 OUT, 1 IN (-1 for a vertex a split makes, which
        // takes none), for the join-region frame
        std::vector<int> label;
        if (m_params.debug_output) {
            label.assign(vert_capacity(), 0);
        }
        for (const Tuple& t : get_vertices()) {
            const size_t vid = t.vid(*this);
            inside[vid] = dR[vid] < radius && dist_S(pos(vid)) >= radius + tol;
            n_in += inside[vid];
            if (m_params.debug_output) {
                label[vid] = inside[vid];
            }
        }
        logger().info(
            "tight_seal_geom: {} vertices within d/2 of I (I's own included) are IN, at least "
            "d/2 + tol from D; the others are OUT",
            n_in);
        std::unordered_set<size_t> marked;
        std::vector<simplex::Edge> split_edges;
        for (const size_t tid : tids) {
            const auto vs = oriented_tet_vids(tid);
            if (inside[vs[0]] && inside[vs[1]] && inside[vs[2]] && inside[vs[3]]) {
                marked.insert(tid);
            }
            for (const auto& [a, b] : tight_seal::tet_edges) {
                if (inside[vs[a]] != inside[vs[b]]) {
                    split_edges.emplace_back(vs[a], vs[b]);
                }
            }
        }
        vector_unique(split_edges);
        const size_t n_marked = marked.size();

        Vector3d trace_point;
        Vector3d trace_dir;
        // linear along the edge, zero at the traced point, so the split lands there, to within
        // 2^-20 of the edge's length (split_adjust_position bisects to the zero; it takes the
        // edge's midpoint instead if that point inverts a tet)
        m_voronoi_split_fn = [&](const Vector3d& p) -> double {
            return (p - trace_point).dot(trace_dir);
        };
        size_t n_split = 0;
        size_t n_not_split = 0;
        std::unordered_set<size_t> unmarked; // the tracked split's set; marks are set below
        for (const simplex::Edge& e : split_edges) {
            const auto [e0, e1] = e.vertices();
            const size_t in_end = inside[e0] ? e0 : e1;
            const Vector3d a = pos(in_end);
            const Vector3d b = pos(in_end == e0 ? e1 : e0);
            trace_dir = (b - a) / (b - a).norm();
            // Split where d(x, S) falls to d/2 + tol, the labels' level: an IN end is at least
            // there, an OUT one below it or beyond S.
            const std::optional<Vector3d> crossing =
                tight_seal::level_crossing(dist_S, a, b, radius + tol, tol, false);
            if (!crossing || !((*crossing - a).dot(trace_dir) > 0.)) {
                ++n_not_split;
                continue;
            }
            trace_point = *crossing;
            const std::vector<size_t> parents = get_incident_tids_for_edge(e0, e1);
            const size_t v_new = tight_seal_split_tracked(e, unmarked, filled);
            if (v_new == size_t(-1)) {
                ++n_not_split; // refused: the tets and their marks are as they were
                continue;
            }
            ++n_split;
            for (const size_t id : parents) {
                marked.erase(id);
            }
            for (const size_t id : get_one_ring_tids_for_vertex(v_new)) {
                const auto vs = oriented_tet_vids(id);
                if (std::find(vs.begin(), vs.end(), in_end) != vs.end()) {
                    marked.insert(id);
                } else {
                    marked.erase(id);
                }
            }
            if (m_params.debug_output) {
                if (v_new >= label.size()) {
                    label.resize(v_new + 1, 0);
                }
                label[v_new] = -1;
            }
        }
        m_voronoi_split_fn = nullptr;

        // J leaves out R's tets, by tag (a split's children keep it)
        size_t n_left_out = 0;
        for (auto it = marked.begin(); it != marked.end();) {
            if (in_R(*it)) {
                it = marked.erase(it);
                ++n_left_out;
            } else {
                ++it;
            }
        }
        std::vector<size_t> J_tets(marked.begin(), marked.end());
        std::sort(J_tets.begin(), J_tets.end());
        in_J.assign(tet_capacity(), 0);
        for (const size_t id : J_tets) {
            in_J[id] = 1;
        }
        logger().info(
            "tight_seal_geom: marked {} tets with every vertex IN (I's included), split {} edges "
            "where d(x, D) falls to d/2 + tol and marked their tets at the IN end ({} not split: "
            "no crossing found, or the split was refused), then left out {} tets of I; J holds "
            "{} tets",
            n_marked,
            n_split,
            n_not_split,
            n_left_out,
            J_tets.size());


        // 3. Connected components of J (through faces). A component borders a color if one of
        // its tets shares a face with a tet outside J of that color (a tet of J is no color,
        // whatever its tags); it is filled, with the colors it borders, if it borders min_regions
        // of them or more.
        std::vector<int> comp_id(tet_capacity(), -1);
        size_t n_components = 0;
        for (const size_t tid : J_tets) {
            if (comp_id[tid] != -1) {
                continue;
            }
            ConnectedComponent comp;
            std::vector<bool> borders(n, false);
            comp.cells.push_back(tid);
            comp_id[tid] = int(n_components);
            for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
                const size_t cur = comp.cells[i];
                comp.volume += tet_volume(cur);
                for (int j = 0; j < 4; ++j) {
                    const auto t_opp = tuple_from_face(cur, j).switch_tetrahedron(*this);
                    if (!t_opp) {
                        comp.touches_boundary = true;
                        continue;
                    }
                    const size_t nbr = t_opp->tid(*this);
                    if (!in_J[nbr]) {
                        const int k = color_of(nbr);
                        if (k >= 0) {
                            borders[size_t(k)] = true;
                        }
                        continue;
                    }
                    if (comp_id[nbr] != -1) {
                        continue;
                    }
                    comp_id[nbr] = int(n_components);
                    comp.cells.push_back(nbr);
                }
            }
            ++n_components;
            std::vector<size_t> comp_colors;
            for (size_t k = 0; k < n; ++k) {
                if (borders[k]) {
                    comp_colors.push_back(k);
                }
            }
            if (comp_colors.size() >= needed) {
                logger().info(
                    "tight_seal_geom: component {} ({} tets) borders colors {}",
                    components_seal.size(),
                    comp.cells.size(),
                    comp_colors);
                std::sort(comp.cells.begin(), comp.cells.end());
                components_seal.push_back(std::move(comp));
                components_colors.push_back(std::move(comp_colors));
            }
        }
        logger().info(
            "tight_seal_geom: J has {} components; {} of them border {} colors or more and "
            "are filled",
            n_components,
            components_seal.size(),
            needed);

        // DEBUG_output: the mesh after J is found, before anything is filled. Vertex field
        // join_label: 0 OUT, 1 IN, -1 made by a split (step 2). Cell fields: join_region marks
        // J's tets, join_component numbers J's components (as above; -1 outside J), and
        // join_filled marks the components that are filled. Written before the boundary check
        // below, which may throw.
        if (m_params.debug_output) {
            std::vector<double> join(tet_capacity(), 0.), component(tet_capacity(), -1.),
                to_fill(tet_capacity(), 0.);
            for (const size_t id : J_tets) {
                join[id] = 1.;
                component[id] = comp_id[id];
            }
            for (const ConnectedComponent& comp : components_seal) {
                for (const size_t id : comp.cells) {
                    to_fill[id] = 1.;
                }
            }
            write_vtu(
                fmt::format("debug_{}_join_regions", m_debug_print_counter++),
                nullptr,
                {{"join_region", join}, {"join_component", component}, {"join_filled", to_fill}},
                {{"join_label", std::vector<double>(label.begin(), label.end())}});
        }

        // J may not touch the mesh's boundary at all, not even at a vertex, in any component: the
        // topology of a region that reaches the boundary is much harder to reason about.
        const size_t n_on_boundary = tight_seal_cells_on_boundary(J_tets);
        if (n_on_boundary > 0) {
            size_t n_to_fill = 0;
            for (const ConnectedComponent& comp : components_seal) {
                n_to_fill += tight_seal_cells_on_boundary(comp.cells);
            }
            log_and_throw_error(
                "tight_seal_geom: the join region touches the mesh boundary: {} of its {} tets "
                "have a vertex on it, {} of them in parts to fill. Keep the regions more than "
                "distance / 2 from the boundary",
                n_on_boundary,
                J_tets.size(),
                n_to_fill);
        }
    }

    // The march (march_labels; tight seal v2 note, section 4.2): each component is cut along
    // the level sets where the distances to two of its colors are equal, until the corners of
    // each tet share a nearest color, whose fill tags the tet then gets added to its own. Color
    // k's distance is march_labels' own, to its tets outside J (a tet of J is no color, whatever
    // its tags). Then it warns per tag the fill changed, before the fill and after it, if the tag
    // gained or lost non-manifold vertices, or the fill made an island of it or merged two of its
    // components, and separately if it split or removed one; it mends none of these.
    std::vector<CellTag> tags_before_fill;
    march_labels(
        components_seal,
        components_colors,
        fill_tags,
        [&](const size_t k, const size_t id) {
            return !(id < in_J.size() && in_J[id]) && color_of(id) == int(k);
        },
        {},
        {},
        filled,
        tags_before_fill,
        "tight_seal_geom");

    // Sanity checks, on the output alone rather than on the components above: no tet is
    // inverted; each filled tet carries one of the fill tag sets; and each part of the filled
    // tets, connected through faces, borders min_regions colors or more, as the parts filled do.
    // With min_regions 1, a part bordering a single color, a concave feature of that body, is
    // filled too.
    if (sanity) {
        tight_seal_geom_sanity(fill_tags, color_of, filled, needed);
    }

    // A vertex left exact is written at its double position, at which a tet can be inverted or
    // flat: the mesh is valid only with the exact positions, which the memory route returns
    // (V_rational) and the next memory call starts from; the end of the run logs such vertices as
    // an error (check_unrounded_output()). Every vertex left exact is tried once more, and the
    // tets each degenerates in doubles are counted for the warning below. Until 2026-11-18 the
    // op threw when one did ("the output would not read back", scan_2 frame 28).
    size_t n_unrounded = 0;
    std::set<size_t> degenerate;
    Vector3d first_degenerate = Vector3d::Zero();
    for (const Tuple& t : get_vertices()) {
        const size_t v = t.vid(*this);
        if (m_vertex_attribute[v].m_is_rounded) continue;
        if (round(t)) {
            for (const size_t id : get_one_ring_tids_for_vertex(v)) {
                m_tet_attribute[id].m_quality = get_quality(tuple_from_tet(id));
            }
            continue;
        }
        ++n_unrounded;
        for (const size_t id : get_one_ring_tids_for_vertex(v)) {
            if (is_inverted_f(tuple_from_tet(id)) && degenerate.insert(id).second &&
                degenerate.size() == 1) {
                first_degenerate = m_vertex_attribute[v].m_posf;
            }
        }
    }
    if (!degenerate.empty()) {
        logger().warn(
            "tight_seal_geom: {} vertices left exact, and in doubles {} tets at them are "
            "inverted or flat (the first at a vertex near ({})): only their exact positions "
            "(V_rational) make the mesh valid",
            n_unrounded,
            degenerate.size(),
            first_degenerate.transpose());
    } else if (n_unrounded > 0) {
        logger().warn(
            "tight_seal_geom: {} vertices left exact; no tet is inverted or flat at their "
            "double positions",
            n_unrounded);
    }

    m_F_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMesh::resolve_overlaps(const std::vector<std::array<ExprPtr, 2>>& intersecting_tags)
{
    for (const auto& expressions : intersecting_tags) {
        for (const auto& expr : expressions) {
            if (!expr->contains_only_and()) {
                log_and_throw_error(
                    "Only AND expressions are supported for resolving intersections. Expression "
                    "is {}",
                    expr->to_string());
            }
        }

        const ExprPtr& expr1 = expressions[0];
        const ExprPtr& expr2 = expressions[1];
        auto intersection_region = std::make_shared<expression_parser::AndExpr>(expr1, expr2);

        std::vector<ConnectedComponent> components =
            compute_connected_components(intersection_region);
        if (components.empty()) {
            logger().info("No cell contains the expression {}", intersection_region->to_string());
            continue;
        }
        logger().info(
            "Resolve {} intersections in region {}",
            components.size(),
            intersection_region->to_string());

        const CellTag tags1 = expr1->tags_involved();
        const CellTag tags2 = expr2->tags_involved();
        const CellTag intersection_tags = intersection_region->tags_involved();

        // remove tags from components
        for (const ConnectedComponent& comp : components) {
            for (const size_t tid : comp.cells) {
                auto& tag = m_tet_attribute[tid].tags;
                for (const size_t tt : intersection_tags) {
                    tag.erase(tt);
                }
            }
        }

        std::vector<CellTag> tag_vec(2);
        tag_vec[0] = tags1;
        tag_vec[1] = tags2;
        // The regions before the operation hold the overlap: the check of the fill counts their
        // vertices as they were then.
        seal_connected_components(tag_vec, components, "resolve_overlaps", intersection_tags);
    }

    // report other intersections
    std::map<size_t, std::set<size_t>> intersections;
    for (const Tuple& t : get_tets()) {
        const auto& tags = m_tet_attribute[t.tid(*this)].tags;
        // Overlays lie over bodies by design: no overlap left to resolve.
        std::set<size_t> bodies;
        for (const int64_t tag : tags)
            if (!m_overlay_tag_ids.count(tag)) bodies.insert(size_t(tag));
        if (bodies.size() < 2) {
            continue;
        }
        for (const size_t tag : bodies) {
            auto& ins = intersections[tag];
            ins.insert(bodies.begin(), bodies.end());
        }
    }
    if (intersections.size() != 0) {
        logger().info("Remaining intersections:");
        for (const auto& [tag, others] : intersections) {
            logger().info("Tag {} intersections: {}", tag, others);
        }
    } else {
        logger().info("Tags are intersection free.");
    }

    m_F_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMesh::replace_tags(
    const std::vector<CellTag>& tags_in,
    const std::vector<CellTag>& tags_out)
{
    if (tags_in.size() != tags_out.size()) {
        log_and_throw_error(
            "replace_tags: tags_in and tags_out must have the same size. Got {} and {}.",
            tags_in.size(),
            tags_out.size());
    }

    for (const Tuple& t : get_tets()) {
        CellTag& tags = m_tet_attribute[t.tid(*this)].tags;
        std::vector<bool> found_tags(tags_in.size(), false);
        for (size_t i = 0; i < tags_in.size(); ++i) {
            if (has_tags(tags, tags_in[i], m_overlay_tag_ids)) {
                found_tags[i] = true;
            }
        }
        // remove "tags_in" from tags
        for (size_t i = 0; i < tags_in.size(); ++i) {
            if (found_tags[i]) {
                for (const int64_t tt : tags_in[i]) {
                    tags.erase(tt);
                }
            }
        }
        // add "tags_out" to tags
        for (size_t i = 0; i < tags_out.size(); ++i) {
            if (found_tags[i]) {
                add_tags(tags, tags_out[i], m_overlay_tag_ids);
            }
        }
    }

    m_F_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMesh::tag_priority(const std::vector<int64_t>& tags_order)
{
    for (const Tuple& t : get_tets()) {
        CellTag& tags = m_tet_attribute[t.tid(*this)].tags;
        for (size_t i = 0; i < tags_order.size(); ++i) {
            if (has_tags(tags, {tags_order[i]}, m_overlay_tag_ids)) {
                // found the highest priority tag, remove all lower priority tags
                for (size_t j = i + 1; j < tags_order.size(); ++j) {
                    tags.erase(tags_order[j]);
                }
                break;
            }
        }
    }

    m_F_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

} // namespace wmtk::components::simwild
