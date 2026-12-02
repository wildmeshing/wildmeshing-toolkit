#include <set>
#include "SimWildMeshTri.hpp"
#include "TightSealGeom.hpp"

#include <wmtk/utils/ManifoldCheck.hpp>

#include <array>
#include <map>
#include <optional>


namespace wmtk::components::simwild::tri {

std::vector<ConnectedComponent> SimWildMeshTri::compute_connected_components(
    const CellTag& tag_in) const
{
    std::vector<int> comp_id(tri_capacity(), -1);
    std::vector<ConnectedComponent> components;

    for (const Tuple& t : get_faces()) {
        const size_t fid = t.fid(*this);
        if (comp_id[fid] != -1) {
            continue;
        }

        const CellTag& tag = m_face_attribute[fid].tags;

        // check if face contains the tag_in tags
        if (!has_tags(tag, tag_in, m_overlay_tag_ids)) {
            continue;
        }

        const int comp_idx = (int)components.size();
        ConnectedComponent& comp = components.emplace_back();

        comp.cells.push_back(fid);
        comp_id[fid] = comp_idx;

        for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
            const size_t cur = comp.cells[i];
            comp.volume += triangle_area(cur);
            for (int j = 0; j < 3; ++j) {
                const Tuple edge_tup = tuple_from_edge(cur, j);
                const auto t_opp = edge_tup.switch_face(*this);
                if (!t_opp) {
                    comp.touches_boundary = true;
                    continue;
                }
                const size_t nbr = t_opp->fid(*this);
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
                const CellTag& ntag = m_face_attribute[nbr].tags;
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

std::vector<ConnectedComponent> SimWildMeshTri::compute_connected_components(
    const ExprPtr& expr) const
{
    std::vector<int> comp_id(tri_capacity(), -1);
    std::vector<ConnectedComponent> components;

    for (const Tuple& t : get_faces()) {
        const size_t fid = t.fid(*this);
        if (comp_id[fid] != -1) {
            continue;
        }

        const CellTag& tag = m_face_attribute[fid].tags;

        // check if face contains the tag_in tags
        if (!expr->eval(tag)) {
            continue;
        }

        const int comp_idx = (int)components.size();
        ConnectedComponent& comp = components.emplace_back();

        comp.cells.push_back(fid);
        comp_id[fid] = comp_idx;

        for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
            const size_t cur = comp.cells[i];
            comp.volume += triangle_area(cur);
            for (int j = 0; j < 3; ++j) {
                const Tuple edge_tup = tuple_from_edge(cur, j);
                const auto t_opp = edge_tup.switch_face(*this);
                if (!t_opp) {
                    comp.touches_boundary = true;
                    continue;
                }
                const size_t nbr = t_opp->fid(*this);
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
                const CellTag& ntag = m_face_attribute[nbr].tags;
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

std::vector<ConnectedComponent> SimWildMeshTri::find_holes(const std::vector<CellTag>& tag_in) const
{
    std::vector<int> comp_id(tri_capacity(), -1);
    std::vector<ConnectedComponent> components;

    for (const Tuple& t : get_faces()) {
        const size_t fid = t.fid(*this);
        if (comp_id[fid] != -1) {
            continue;
        }

        const CellTag& tag = m_face_attribute[fid].tags;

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

        comp.cells.push_back(fid);
        comp_id[fid] = comp_idx;

        for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
            const size_t cur = comp.cells[i];
            comp.volume += triangle_area(cur);
            for (int j = 0; j < 3; ++j) {
                const Tuple edge_tup = tuple_from_edge(cur, j);
                const auto t_opp = edge_tup.switch_face(*this);
                if (!t_opp) {
                    comp.touches_boundary = true;
                    continue;
                }
                const size_t nbr = t_opp->fid(*this);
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
                const CellTag& ntag = m_face_attribute[nbr].tags;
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

void SimWildMeshTri::compute_tag_boundary(
    const std::function<bool(size_t)>& in_set,
    MatrixXd& V,
    MatrixXi& E) const
{
    // extract boundary edges
    std::vector<Vector2i> edges;
    std::vector<Vector2d> vertices;
    for (const Tuple& t : get_faces()) {
        const size_t fid = t.fid(*this);
        if (!in_set(fid)) {
            continue;
        }

        for (int j = 0; j < 3; ++j) {
            const Tuple edge_tup = tuple_from_edge(fid, j);
            const auto t_opp = edge_tup.switch_face(*this);
            if (!t_opp) {
                continue; // boundary
            }
            const size_t nbr = t_opp->fid(*this);
            if (!in_set(nbr)) {
                // found a component boundary, add to BVH
                size_t v0 = edge_tup.vid(*this);
                size_t v1 = edge_tup.switch_vertex(*this).vid(*this);
                size_t nv = vertices.size();
                edges.emplace_back(nv, nv + 1);
                vertices.push_back(m_vertex_attribute.at(v0).m_posf);
                vertices.push_back(m_vertex_attribute.at(v1).m_posf);
            }
        }
    }

    assert(2 * edges.size() == vertices.size());

    V.resize(vertices.size(), 2);
    for (size_t i = 0; i < vertices.size(); ++i) {
        V.row(i) = vertices[i];
    }
    E.resize(edges.size(), 2);
    for (size_t i = 0; i < edges.size(); ++i) {
        E.row(i) = edges[i];
    }
}

void SimWildMeshTri::fill_holes_topo(const std::vector<CellTag>& fill_holes_tags, double threshold)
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
            for (const size_t fid : comp.cells) {
                auto& tag = m_face_attribute[fid].tags;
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

    m_E_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMeshTri::seal_connected_components(
    const std::vector<CellTag>& tag_set,
    const std::vector<ConnectedComponent>& components,
    const std::string& op,
    const CellTag& removed)
{
    // The seal is the march (march_labels) with two labels, region k being the triangles including
    // all of tag_set[k] and a filled triangle getting tag_set[k]. Every component may take either.
    if (tag_set.size() != 2) {
        log_and_throw_error("seal_connected_components needs two tag sets, got {}", tag_set.size());
    }
    for (const CellTag& tags : tag_set) {
        if (tags.empty()) {
            log_and_throw_error(
                "{}: an empty tag set: every triangle includes it, so its region is every triangle "
                "outside the triangles to fill and tells no side apart",
                op);
        }
    }
    const std::vector<std::vector<size_t>> labels(components.size(), {0, 1});
    std::vector<char> filled(tri_capacity(), 0);
    std::vector<CellTag> tags_before;
    march_labels(
        components,
        labels,
        tag_set,
        [&](const size_t k, const CellTag& tags) {
            return has_tags(tags, tag_set[k], m_overlay_tag_ids); // ambient: TagSets.hpp
        },
        removed,
        {},
        filled,
        tags_before,
        op);
}

void SimWildMeshTri::march_labels(
    const std::vector<ConnectedComponent>& domain,
    const std::vector<std::vector<size_t>>& labels,
    const std::vector<CellTag>& label_tags,
    const std::function<bool(size_t, const CellTag&)>& in_region,
    const CellTag& removed,
    const std::function<double(size_t, size_t)>& field,
    std::vector<char>& filled,
    std::vector<CellTag>& tags_before,
    const std::string& op)
{
    // The one march of resolve_overlaps, tight_seal_topo and tight_seal_geom's fill. Its parts:
    // the field (by default the distance to each label's region outside the domain), the
    // implementation (tight_seal_fill, Spencer's PairFill, with its repair seal_keep_manifold),
    // and the check (tight_seal_topology_check). Another implementation replaces the middle part
    // only.
    //
    // The triangles outside the domain are its boundary condition: their tags never change; they
    // may be split (each child keeps its parent's tags) but no vertex moves. They enter the
    // march through the field: the default field is 0 on region k's triangles outside the domain,
    // so the vertices the domain shares with region k take k or tie it.
    //
    // The fill used to label a triangle by the sign of the distances' difference at its centroid;
    // that difference is not linear, so a triangle with every corner on one side could get the
    // other (Geneva, 11-25: a tet with corners 0, 0, +7.6e-4, +1.6e-3 got base at its centroid,
    // -2.8e-4, and base and drive_arm alternated around an edge: both non-manifold there).
    filled.resize(tri_capacity(), 0);
    std::function<double(size_t, size_t)> value = field;
    std::vector<SimpleBVH::BVH> bvhs;
    if (!value) {
        // The default field: the distance to region k's triangles outside the domain, through their
        // edges that border another triangle (compute_tag_boundary, as the seal always took
        // it). Edges on the mesh boundary are left out: on a convex mesh the segment from a point
        // of the domain to its nearest point of region k stays inside the mesh, so that point is
        // on such an edge too (in exact arithmetic).
        std::vector<char> in_domain(tri_capacity(), 0);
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
        bvhs.resize(label_tags.size());
        for (size_t k = 0; k < label_tags.size(); ++k) {
            if (!used[k]) {
                continue;
            }
            MatrixXd V;
            MatrixXi F;
            compute_tag_boundary(
                [&](const size_t id) {
                    return !in_domain[id] && in_region(k, m_face_attribute[id].tags);
                },
                V,
                F);
            if (F.rows() == 0) {
                log_and_throw_error(
                    "{}: no triangle of label {} (tags {}) is left outside the triangles to fill: "
                    "the distance to them, which decides the fill, is not defined",
                    op,
                    k,
                    label_tags[k]);
            }
            bvhs[k].init(V, F, 0);
        }
        value = [&](const size_t k, const size_t v) {
            return tight_seal::bvh_distance(bvhs[k], m_vertex_attribute[v].m_posf);
        };
    }
    // the vertices the mesh had before the fill, for the repair's log
    std::vector<char> original(vert_capacity(), 0);
    for (const Tuple& t : get_vertices()) {
        original[t.vid(*this)] = 1;
    }
    std::vector<std::map<size_t, std::vector<size_t>>> nearest;
    std::vector<int> cell_label, cell_component;
    tight_seal_fill(
        domain,
        labels,
        label_tags,
        value,
        filled,
        tags_before,
        nearest,
        cell_label,
        cell_component,
        op);
    seal_keep_manifold(
        label_tags,
        in_region,
        nearest,
        original,
        removed,
        filled,
        tags_before,
        cell_label,
        cell_component,
        op);
    // the per-tag check against the tags before the operation, the removed ones included
    for (size_t id = 0; id < tags_before.size(); ++id) {
        if (id < filled.size() && filled[id]) {
            tags_before[id].insert(removed.begin(), removed.end());
        }
    }
    tight_seal_topology_check(filled, tags_before, op);
}

void SimWildMeshTri::seal_keep_manifold(
    const std::vector<CellTag>& label_tags,
    const std::function<bool(size_t, const CellTag&)>& in_region,
    const std::vector<std::map<size_t, std::vector<size_t>>>& nearest,
    const std::vector<char>& original,
    const CellTag& removed,
    std::vector<char>& filled,
    std::vector<CellTag>& tags_before,
    std::vector<int>& cell_label,
    std::vector<int>& cell_component,
    const std::string& op)
{
    const size_t K = label_tags.size();
    // The labels nearest at a vertex of the filled triangles, per component whose triangles it is
    // on, as the fill took them (its label sets); a zero: a vertex where two labels or more are
    // nearest in one component. A vertex the fill made for the pair (i, j) is one when i and j are
    // nearest there, not when it lies on a cut between two labels above the nearest (three labels
    // or more). The midpoints made below are none.
    const auto nearest_at = [&](const size_t v) -> const std::map<size_t, std::vector<size_t>>& {
        static const std::map<size_t, std::vector<size_t>> none;
        return v < nearest.size() ? nearest[v] : none;
    };
    const auto is_zero = [&](const size_t v) {
        const auto& sets = nearest_at(v);
        return std::any_of(sets.begin(), sets.end(), [](const auto& set) {
            return set.second.size() >= 2;
        });
    };
    const auto is_filled = [&](const size_t id) { return id < filled.size() && filled[id]; };
    // A filled triangle's tags with label l: its tags before the fill and l's, given as the fill
    // gives them (tight_seal_fill(): add_tags(), ambient taking the body tags and keeping the
    // overlays).
    const auto tags_with = [&](const size_t id, const size_t l) {
        CellTag tags = tags_before[id];
        add_tags(tags, label_tags[l], m_overlay_tag_ids);
        return tags;
    };
    // Region k, now or before the operation. A triangle outside the domain is in it when
    // in_region(k, its tags) holds. A filled triangle now, when its label is k or in_region(k, its
    // tags) holds (it keeps a region its own tags give it); before, when in_region(k, its tags
    // before the fill with the tags the caller removed) holds. `with`, if given, overrides the
    // labels of some filled triangles.
    const auto region = [&](const size_t k,
                            const bool before,
                            const std::map<size_t, size_t>* with =
                                nullptr) -> wmtk::utils::CellTest {
        return [&, k, before, with](const size_t id) {
            if (!is_filled(id)) {
                return in_region(k, m_face_attribute[id].tags);
            }
            if (before) {
                CellTag tags = tags_before[id];
                tags.insert(removed.begin(), removed.end());
                return in_region(k, tags);
            }
            if (with) {
                if (const auto it = with->find(id); it != with->end()) {
                    return it->second == k || in_region(k, tags_with(id, it->second));
                }
            }
            return (id < cell_label.size() && cell_label[id] == int(k)) ||
                   in_region(k, m_face_attribute[id].tags);
        };
    };
    // In 2D every edge is manifold: a vertex already non-manifold before gains a defect when its
    // region's fans (its triangles around it, joined through the edges at it) grow in number.
    // Returns {v} then, as 3D returns the far ends of the edges made non-manifold.
    const auto fans = [&](const size_t v, const wmtk::utils::CellTest& in) {
        std::vector<size_t> fs;
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
            if (in(fid)) {
                fs.push_back(fid);
            }
        }
        std::map<size_t, size_t> root;
        for (const size_t f : fs) {
            root[f] = f;
        }
        const auto find = [&](size_t f) {
            while (root[f] != f) {
                f = root[f] = root[root[f]];
            }
            return f;
        };
        for (const size_t f : fs) {
            for (int j = 0; j < 3; ++j) {
                const Tuple e = tuple_from_edge(f, j);
                if (e.vid(*this) != v && e.switch_vertex(*this).vid(*this) != v) {
                    continue;
                }
                if (const auto opp = e.switch_face(*this); opp && root.count(opp->fid(*this))) {
                    root[find(f)] = find(opp->fid(*this));
                }
            }
        }
        std::set<size_t> roots;
        for (const size_t f : fs) {
            roots.insert(find(f));
        }
        return roots.size();
    };
    const auto edges_made = [&](const size_t v, const size_t k, const wmtk::utils::CellTest& now) {
        return fans(v, now) > fans(v, region(k, true)) ? std::vector<size_t>{v}
                                                       : std::vector<size_t>{};
    };
    // The vertices of the filled triangles that are not manifold in a region now but were before,
    // or that gained a defect.
    const auto made = [&]() {
        std::vector<size_t> cells;
        for (const Tuple& t : get_faces()) {
            if (is_filled(t.fid(*this))) {
                cells.push_back(t.fid(*this));
            }
        }
        std::vector<size_t> out;
        for (size_t k = 0; k < K; ++k) {
            const std::vector<size_t> now =
                wmtk::utils::nonmanifold_vertices(*this, cells, region(k, false));
            const std::vector<size_t> was =
                wmtk::utils::nonmanifold_vertices(*this, cells, region(k, true));
            std::set_difference(
                now.begin(),
                now.end(),
                was.begin(),
                was.end(),
                std::back_inserter(out));
            // a vertex non-manifold already before may have gained a defect
            std::vector<size_t> both;
            std::set_intersection(
                now.begin(),
                now.end(),
                was.begin(),
                was.end(),
                std::back_inserter(both));
            for (const size_t v : both) {
                const std::vector<size_t> ends = edges_made(v, k, region(k, false));
                if (!ends.empty()) {
                    out.push_back(v);
                    out.insert(out.end(), ends.begin(), ends.end());
                }
            }
        }
        vector_unique(out);
        return out;
    };
    // Whether v is manifold in every region, with the labels `with`, or was not before the
    // operation and gained no defect.
    const auto manifold_or_was = [&](const size_t v, const std::map<size_t, size_t>* with) {
        const Tuple t = tuple_from_vertex(v);
        for (size_t k = 0; k < K; ++k) {
            if (wmtk::utils::vertex_is_manifold(*this, t, region(k, false, with))) {
                continue;
            }
            if (wmtk::utils::vertex_is_manifold(*this, t, region(k, true)) ||
                !edges_made(v, k, region(k, false, with)).empty()) {
                return false;
            }
        }
        return true;
    };

    // With two labels the fill can leave a region non-manifold only at an original vertex where the
    // two distances are equal: elsewhere every filled triangle at a vertex takes the vertex's
    // label, and the cut is the zero set of a function linear in each triangle with no zero at a
    // vertex. With three or more, also at a vertex the fill made where three labels tie: on an edge
    // (a, b) with label 2 nearest at a, label 1 at b and label 0 at the far corners of the cells on
    // it, the level sets d_0 = d_1 and d_0 = d_2 can cross the edge at one point, and region 0 is
    // then two cones meeting there (argued; not met: of the zeros mended in 50 random 3-color
    // tight_seal_geom runs, 11-30, none was made by the fill). Both are zeros, vertices where two
    // labels or more are nearest. There the fill's sampling of the distances is unresolved at the
    // scale of a triangle, and the label of the filled triangles around the vertex is chosen for
    // the regions' topology instead, among the labels nearest there. The argument takes every
    // triangle at the vertex outside the domain to be in a region, or in the regions before the
    // operation (resolve_overlaps); a domain that also borders triangles of no region
    // (tight_seal_geom's join region can) may be pinched at a vertex with one nearest label, and
    // there the repair throws (random tight_seal_geom runs with cells of no color in R, 11-30: 3 of
    // 256 2D, 23 of 56 3D; their colors pinched before, with a warning only).
    //
    // The non-manifold zeros joined by edges of filled triangles (a cluster: both ends of an edge
    // that is not manifold) are mended together: their filled triangles, in parts joined through
    // edges holding a zero of the cluster, each take one label nearest at the cluster's zeros, the
    // one that leaves every zero of the cluster and the midpoints below manifold and changes the
    // fewest triangles; each edge from a zero of the cluster to a vertex outside it is split at its
    // midpoint, the one point of an edge that needs no parameter; and the triangles at the
    // cluster's zeros take their part's label. Every other triangle keeps its label, so a midpoint
    // has its zero's part's label on one half and the labels the edge had on the other.
    //
    // (Random seals of manifold regions on Delaunay meshes, 11-28: the fill alone left a vertex
    // non-manifold in 24 of 1455 2D and 40 of 283 3D tight_seal_topo seals, each at a zero; mended,
    // none.)
    std::set<size_t> repaired, midpoints;
    const auto describe = [&](const size_t v) {
        if (midpoints.count(v) > 0) {
            return std::string("a midpoint made to mend another vertex");
        }
        std::string sets;
        for (const auto& [c, ls] : nearest_at(v)) {
            sets += fmt::format("{}{} in component {}", sets.empty() ? "" : ", ", ls, c);
        }
        return fmt::format("a vertex where the labels nearest are {}", sets);
    };
    size_t n_clusters = 0, n_split = 0, n_relabelled = 0, n_made = 0;
    for (std::vector<size_t> bad = made(); !bad.empty(); bad = made()) {
        for (const size_t v : bad) {
            if (!is_zero(v) || repaired.count(v) > 0) {
                log_and_throw_error(
                    "{}: the fill left the tag regions non-manifold at the vertex near ({}), {}{}",
                    op,
                    m_vertex_attribute[v].m_posf.transpose(),
                    describe(v),
                    repaired.count(v) > 0 ? ", after mending it" : "");
            }
        }

        // the cluster of the first vertex left: the non-manifold zeros joined to it by edges of
        // filled triangles
        const std::set<size_t> is_bad(bad.begin(), bad.end());
        std::vector<size_t> cluster{bad.front()};
        std::set<size_t> in_cluster{bad.front()};
        for (size_t i = 0; i < cluster.size(); ++i) { // BFS loop with cluster growing
            for (const size_t fid : get_one_ring_fids_for_vertex(cluster[i])) {
                if (!is_filled(fid)) {
                    continue;
                }
                for (const size_t w : oriented_tri_vids(fid)) {
                    if (is_bad.count(w) > 0 && in_cluster.insert(w).second) {
                        cluster.push_back(w);
                    }
                }
            }
        }

        // its filled triangles, in parts joined through edges holding a zero of the cluster
        std::map<size_t, int> part_of;
        for (const size_t v : cluster) {
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                if (is_filled(fid)) {
                    part_of.emplace(fid, -1);
                }
            }
        }
        int n_parts = 0;
        for (auto& [start, part] : part_of) {
            if (part >= 0) {
                continue;
            }
            part = n_parts;
            std::vector<size_t> queue{start};
            for (size_t i = 0; i < queue.size(); ++i) { // BFS loop with queue growing
                for (int j = 0; j < 3; ++j) {
                    const Tuple e = tuple_from_edge(queue[i], j);
                    if (in_cluster.count(e.vid(*this)) == 0 &&
                        in_cluster.count(e.switch_vertex(*this).vid(*this)) == 0) {
                        continue;
                    }
                    const auto opp = e.switch_face(*this);
                    if (!opp) {
                        continue;
                    }
                    const auto it = part_of.find(opp->fid(*this));
                    if (it != part_of.end() && it->second < 0) {
                        it->second = n_parts;
                        queue.push_back(it->first);
                    }
                }
            }
            ++n_parts;
        }
        // The labels each part may take: those nearest, in its component, at the cluster's zeros
        // among its triangles' corners (each zero's filled triangles hold one of them, unless the
        // fill fell back to a centroid). A part lies in one component: components share no edge.
        std::vector<std::vector<size_t>> candidates(n_parts);
        for (const auto& [id, part] : part_of) {
            for (const size_t v : oriented_tri_vids(id)) {
                if (in_cluster.count(v) == 0) {
                    continue;
                }
                const auto& sets = nearest_at(v);
                if (const auto it = sets.find(size_t(cell_component[id])); it != sets.end()) {
                    candidates[part].insert(
                        candidates[part].end(),
                        it->second.begin(),
                        it->second.end());
                }
            }
        }
        size_t n_assignments = 1;
        for (std::vector<size_t>& ls : candidates) {
            vector_unique(ls);
            n_assignments = std::min<size_t>(n_assignments * ls.size(), size_t(1) << 20);
        }
        if (n_assignments > 4096) {
            log_and_throw_error(
                "{}: a zero cluster of {} vertices near ({}) has {} parts of filled triangles "
                "and {} or more ways to label them, too many to try",
                op,
                cluster.size(),
                m_vertex_attribute[cluster.front()].m_posf.transpose(),
                n_parts,
                n_assignments);
        }

        // Each edge from a zero of the cluster to a vertex outside it is split at its midpoint,
        // whatever label its part takes, so that the choice of labels is checked at the midpoints
        // too: a midpoint has its zero's part's label on one half and the labels the edge had on
        // the other, and two parts around one edge taking different labels can pinch it (review,
        // 11-28).
        std::set<std::pair<size_t, size_t>> to_split; // (zero, other end)
        for (const auto& [fid, part] : part_of) {
            for (const size_t v : oriented_tri_vids(fid)) {
                if (in_cluster.count(v) == 0) {
                    continue;
                }
                for (const size_t w : oriented_tri_vids(fid)) {
                    if (w != v && in_cluster.count(w) == 0) {
                        to_split.emplace(v, w);
                    }
                }
            }
        }
        std::vector<size_t> to_check = cluster;
        {
            tight_seal::ClearOnExit<std::optional<EdgeSplitAt>> clear_split_at{
                m_edge_split_at.local()};
            std::unordered_set<size_t> unused;
            std::vector<std::pair<size_t, size_t>> children;
            for (const auto& [v, w] : to_split) {
                // the parents' states first: a child may take its parent's id
                std::map<size_t, std::tuple<int, CellTag, int, int>> parents;
                for (const size_t fid : get_incident_fids_for_edge(
                         std::get<0>(tuple_from_edge(simplex::Edge(v, w).vertices())))) {
                    const auto it = part_of.find(fid);
                    parents[fid] = {
                        it == part_of.end() ? -1 : it->second,
                        is_filled(fid) ? tags_before[fid] : CellTag{},
                        fid < cell_label.size() ? cell_label[fid] : -1,
                        fid < cell_component.size() ? cell_component[fid] : -1};
                }
                m_edge_split_at.local() = EdgeSplitAt{v, Rational(0.5)};
                const size_t mid =
                    tight_seal_split_tracked(simplex::Edge(v, w), unused, filled, &children);
                m_edge_split_at.local().reset();
                if (mid == size_t(-1)) {
                    log_and_throw_error(
                        "{}: could not split the edge from the zero near ({}) to mend the tag "
                        "regions there",
                        op,
                        m_vertex_attribute[v].m_posf.transpose());
                }
                midpoints.insert(mid);
                to_check.push_back(mid);
                ++n_split;
                tags_before.resize(tri_capacity());
                cell_label.resize(tri_capacity(), -1);
                cell_component.resize(tri_capacity(), -1);
                for (const auto& [parent, _] : parents) {
                    part_of.erase(parent);
                }
                for (const auto& [parent, child] : children) {
                    const auto& [part, before, l, c] = parents.at(parent);
                    if (part >= 0) {
                        part_of[child] = part;
                    }
                    cell_label[child] = l;
                    cell_component[child] = c;
                    if (filled[child]) {
                        tags_before[child] = before;
                    }
                }
            }
        }
        // the filled triangles at the zeros, which take their part's label; every other triangle
        // keeps its label
        std::map<size_t, int> at_zero;
        for (const size_t v : cluster) {
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                if (const auto it = part_of.find(fid); it != part_of.end()) {
                    at_zero.emplace(fid, it->second);
                }
            }
        }

        // The label of each part: every assignment is tried; the valid one changing the tags of
        // fewest triangles. A part is taken whole. That has mended every tight_seal_topo seal
        // tried, though a split of a part could in principle mend more (a part bordering one region
        // in two arcs and the other in two, not alternating). Where it fails (random 3D
        // resolve_overlaps, 11-28: 9 of 577 seals), a brute force over the overlap cells around the
        // vertex found no labelling that keeps the vertex and its neighbours manifold (3 of 3
        // vertices checked): the two regions cross there. Neither parts per zero, nor parts cut
        // where the fill's label changes, nor a search over single triangles did better.
        // assignment a gives part p its candidate (a / stride[p]) % candidates[p].size()
        std::vector<size_t> stride(n_parts, 1);
        for (int p = 1; p < n_parts; ++p) {
            stride[p] = stride[p - 1] * candidates[p - 1].size();
        }
        const auto label_of = [&](const size_t assignment, const int part) {
            return candidates[part][(assignment / stride[part]) % candidates[part].size()];
        };
        size_t best = n_assignments;
        size_t best_changes = std::numeric_limits<size_t>::max();
        for (size_t assignment = 0; assignment < n_assignments; ++assignment) {
            std::map<size_t, size_t> with;
            size_t changes = 0;
            for (const auto& [fid, part] : at_zero) {
                const size_t l = label_of(assignment, part);
                changes += tags_with(fid, l) != m_face_attribute[fid].tags ? 1 : 0;
                with.emplace(fid, l);
            }
            if (changes >= best_changes) {
                continue;
            }
            if (std::all_of(to_check.begin(), to_check.end(), [&](const size_t x) {
                    return manifold_or_was(x, &with);
                })) {
                best = assignment;
                best_changes = changes;
            }
        }
        if (best == n_assignments) {
            log_and_throw_error(
                "{}: no label of each part of the filled triangles around the vertex near ({}) "
                "keeps every region manifold there",
                op,
                m_vertex_attribute[bad.front()].m_posf.transpose());
        }
        for (const auto& [fid, part] : at_zero) {
            const size_t l = label_of(best, part);
            CellTag tags = tags_with(fid, l);
            if (tags != m_face_attribute[fid].tags) {
                m_face_attribute[fid].tags = std::move(tags);
                ++n_relabelled;
            }
            cell_label[fid] = int(l); // read by the regions of the next clusters
        }
        repaired.insert(cluster.begin(), cluster.end());
        n_made += std::count_if(cluster.begin(), cluster.end(), [&](const size_t v) {
            return v >= original.size() || !original[v];
        });
        ++n_clusters;
    }
    if (n_clusters > 0) {
        logger().info(
            "{}: the fill left the tag regions non-manifold at {} clusters of vertices where two "
            "labels or more are nearest ({} of their vertices made by the fill); mended by "
            "splitting {} edges at their midpoints and giving {} triangles another label",
            op,
            n_clusters,
            n_made,
            n_split,
            n_relabelled);
        if (m_params.debug_output) {
            write_vtu(fmt::format("debug_{}", m_debug_print_counter++));
        }
    }
}


void SimWildMeshTri::keep_largest_connected_component(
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
            for (const size_t fid : components[i].cells) {
                auto& tag = m_face_attribute[fid].tags;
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

    m_E_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMeshTri::tight_seal_topo(
    const std::vector<std::vector<CellTag>>& tight_seal_tag_sets,
    double threshold)
{
    if (m_params.debug_output) {
        write_vtu(fmt::format("debug_{}", m_debug_print_counter++));
    }

    for (const std::vector<CellTag>& tag_set : tight_seal_tag_sets) {
        if (tag_set.size() != 2) {
            log_and_throw_error(
                "Can only create a tight seal between two tags. Input contains {} tags. Input was "
                "{}",
                tag_set.size(),
                tag_set);
        }

        const std::vector<ConnectedComponent> holes = find_holes(tag_set);
        // logger().info("Found {} holes in between tags {}", holes.size(), tag_set);

        // find the holes that connect to all tags in tag_set
        std::vector<ConnectedComponent> holes_seal;
        for (const ConnectedComponent& hole : holes) {
            if (hole.touches_boundary) {
                continue;
            }

            if (threshold >= 0 && hole.volume > threshold) {
                continue; // only consider holes smaller than the threshold
            }

            std::vector<bool> found_tag_set(tag_set.size(), false);

            for (const size_t fid : hole.cells) {
                for (int j = 0; j < 3; ++j) {
                    const Tuple edge_tup = tuple_from_edge(fid, j);
                    const auto t_opp = edge_tup.switch_face(*this);
                    if (!t_opp) {
                        // boundary
                        continue;
                    }
                    const size_t nbr = t_opp->fid(*this);
                    const CellTag& ntag = m_face_attribute[nbr].tags;
                    for (size_t i = 0; i < tag_set.size(); ++i) {
                        if (has_tags(ntag, tag_set[i], m_overlay_tag_ids)) {
                            found_tag_set[i] = true;
                        }
                    }
                }

                bool found_all = true;
                for (size_t i = 0; i < tag_set.size(); ++i) {
                    if (!found_tag_set[i]) {
                        found_all = false;
                        break;
                    }
                }
                if (found_all) {
                    holes_seal.push_back(hole);
                    break;
                }
            }
        }

        logger().info("Seal {} holes in between tags {}", holes_seal.size(), tag_set);

        if (holes_seal.empty()) {
            continue;
        }

        seal_connected_components(tag_set, holes_seal, "tight_seal_topo");
    }

    m_E_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMeshTri::tight_seal_geom(
    const ExprPtr& input_selection,
    const std::vector<ExprPtr>& fill_selections,
    const std::vector<CellTag>& fill_tags,
    const double distance,
    const double trace_rel_tol,
    const int64_t min_regions,
    const bool sanity)
{
    if (!input_selection) {
        log_and_throw_error("tight_seal_geom needs an input selection");
    }
    if (fill_selections.size() < 2) {
        log_and_throw_error(
            "tight_seal_geom needs two or more fill selections. Input was {}",
            fill_selections.size());
    }
    if (fill_tags.size() != fill_selections.size()) {
        log_and_throw_error(
            "tight_seal_geom needs one fill tag set per fill selection: {} selections, {} tag "
            "sets",
            fill_selections.size(),
            fill_tags.size());
    }
    if (min_regions < 2) {
        log_and_throw_error(
            "tight_seal_geom: min_regions must be at least 2. Input was {}",
            min_regions);
    }
    // the colors of the fill, one per fill selection, and how many a component must border to be
    // filled
    const size_t n = fill_selections.size();
    const size_t needed = size_t(min_regions);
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

    const auto pos = [&](const size_t vid) -> const Vector2d& {
        return m_vertex_attribute[vid].m_posf;
    };

    // R, the region closed to find the join region J (the note's input region I, as the log
    // calls it): the faces the input selection holds for. A face's color for the fill: the one
    // fill selection it satisfies, -1 if none, -2 if several. Both by tag, so they hold for the
    // faces the splits below make.
    const auto in_R = [&](const size_t fid) {
        return input_selection->eval(m_face_attribute[fid].tags);
    };
    const std::function<int(size_t)> color_of = [&](const size_t fid) {
        const CellTag& tag = m_face_attribute[fid].tags;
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

    // The fill selections may not overlap: no face of the mesh may satisfy two of them, so that
    // each color's distance is defined over a region of the mesh no other color shares. Checked
    // on the input, over every face; a split's children keep their parent's tags, so it holds for
    // the faces the splits below make too.
    std::vector<size_t> overlapping;
    for (const Tuple& t : get_faces()) {
        const size_t fid = t.fid(*this);
        if (color_of(fid) == -2) {
            overlapping.push_back(fid);
        }
    }
    if (!overlapping.empty()) {
        const size_t fid = overlapping.front();
        const CellTag& tag = m_face_attribute[fid].tags;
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
        Vector2d centroid = Vector2d::Zero();
        for (const size_t v : oriented_tri_vids(fid)) {
            centroid += pos(v) / 3.;
        }
        log_and_throw_error(
            "tight_seal_geom: the fill selections overlap: {} faces satisfy more than one of "
            "them; one, with tags {} and its centroid at ({}, {}), satisfies {}",
            overlapping.size(),
            names,
            centroid[0],
            centroid[1],
            satisfied);
    }

    bool can_seal = false;
    for (const Tuple& t : get_faces()) {
        if (in_R(t.fid(*this))) {
            can_seal = true;
            break;
        }
    }

    std::vector<size_t> fids;
    std::vector<int> region(tri_capacity(), -1);
    for (const Tuple& t : get_faces()) {
        const size_t fid = t.fid(*this);
        fids.push_back(fid);
        region[fid] = in_R(fid) ? 0 : -1;
    }

    // m_voronoi_split_fn places the vertex of each split below (split_adjust_position)
    tight_seal::ClearOnExit<std::function<double(const Vector2d&)>> clear_voronoi_split{
        m_voronoi_split_fn};

    // filled[fid]: the fill labelled the face (added a color's fill tags to it). A split's
    // children inherit it from their parent, so it stays right whichever component's split cuts
    // the face. For the topology and sanity checks.
    std::vector<char> filled(tri_capacity(), 0);

    std::vector<SimpleBVH::BVH> color_bvhs(n);
    std::vector<ConnectedComponent> components_seal;
    // the colors each sealed component is filled with, in increasing order
    std::vector<std::vector<size_t>> components_colors;
    // in_J[id]: the face is in the join region J (in any component, filled or not)
    std::vector<char> in_J;
    if (!can_seal) {
        logger().warn(
            "tight_seal_geom: no face satisfies the input selection {}, nothing to seal",
            input_selection->to_string());
    } else {
        // The distance to R: from outside R, the distance to its boundary. dR at every vertex, 0
        // at R's own.
        SimpleBVH::BVH bvh_R;
        tight_seal_boundary_bvh(fids, [&](const size_t fid) { return region[fid] >= 0; }, bvh_R);
        const std::function<double(const Vector2d&)> dist_R = [&](const Vector2d& p) {
            return tight_seal::bvh_distance(bvh_R, p);
        };
        std::vector<bool> on_R(vert_capacity(), false);
        for (const size_t fid : fids) {
            if (region[fid] >= 0) {
                for (const size_t v : oriented_tri_vids(fid)) {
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
        Vector2d box_lo = Vector2d::Constant(std::numeric_limits<double>::infinity());
        Vector2d box_hi = -box_lo;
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
        // R + B), traced on the edges of the faces outside R that cross it and joined in each of
        // those faces. The closing is the part of R + B at least d/2 from S, so J ends where
        // d(x, S) falls to d/2 (to d/2 + tol, with the tolerance of step 2).
        SimpleBVH::BVH bvh_S;
        size_t n_S_traced = 0;
        size_t n_S_failed = 0;
        const bool has_S = tight_seal_dilation_surface_bvh(
            fids,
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
        const std::function<double(const Vector2d&)> dist_S = [&](const Vector2d& p) {
            return has_S ? tight_seal::bvh_distance(bvh_S, p)
                         : std::numeric_limits<double>::infinity();
        };

        // 2. The vertices' labels and the marching of J (tight seal v2 note, section 2). Every
        // vertex within d/2 of R, R's own included, is IN if d(v, S) >= d/2 + tol, else OUT; the
        // vertices beyond S are OUT. The faces whose vertices are all IN are marked, R's included.
        // Each edge from an IN vertex to an OUT one is split where d(x, S) falls to d/2 + tol, the
        // labels' level (sphere traced from the IN end, then bisected; tight_seal::level_crossing),
        // and of the faces it makes, those touching its IN end are marked and the others not; the
        // new vertex takes no label. R's faces may thus be split. J is then the marked faces
        // outside R.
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
        for (const size_t fid : fids) {
            const auto vs = oriented_tri_vids(fid);
            if (inside[vs[0]] && inside[vs[1]] && inside[vs[2]]) {
                marked.insert(fid);
            }
            for (int j = 0; j < 3; ++j) {
                if (inside[vs[j]] != inside[vs[(j + 1) % 3]]) {
                    split_edges.emplace_back(vs[j], vs[(j + 1) % 3]);
                }
            }
        }
        vector_unique(split_edges);
        const size_t n_marked = marked.size();

        Vector2d trace_point;
        Vector2d trace_dir;
        // linear along the edge, zero at the traced point, so the split lands there, to within
        // 2^-20 of the edge's length (split_adjust_position bisects to the zero; it takes the
        // edge's midpoint instead if that point inverts a face)
        m_voronoi_split_fn = [&](const Vector2d& p) -> double {
            return (p - trace_point).dot(trace_dir);
        };
        size_t n_split = 0;
        size_t n_not_split = 0;
        std::unordered_set<size_t> unmarked; // the tracked split's set; marks are set below
        for (const simplex::Edge& e : split_edges) {
            const auto [e0, e1] = e.vertices();
            const size_t in_end = inside[e0] ? e0 : e1;
            const Vector2d a = pos(in_end);
            const Vector2d b = pos(in_end == e0 ? e1 : e0);
            trace_dir = (b - a) / (b - a).norm();
            // Split where d(x, S) falls to d/2 + tol, the labels' level: an IN end is at least
            // there, an OUT one below it or beyond S.
            const std::optional<Vector2d> crossing =
                tight_seal::level_crossing(dist_S, a, b, radius + tol, tol, false);
            if (!crossing || !((*crossing - a).dot(trace_dir) > 0.)) {
                ++n_not_split;
                continue;
            }
            trace_point = *crossing;
            const std::vector<size_t> parents = get_incident_fids_for_edge(e0, e1);
            const size_t v_new = tight_seal_split_tracked(e, unmarked, filled);
            if (v_new == size_t(-1)) {
                ++n_not_split; // refused: the faces and their marks are as they were
                continue;
            }
            ++n_split;
            for (const size_t id : parents) {
                marked.erase(id);
            }
            for (const size_t id : get_one_ring_fids_for_vertex(v_new)) {
                const auto vs = oriented_tri_vids(id);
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

        // J leaves out R's faces, by tag (a split's children keep it)
        size_t n_left_out = 0;
        for (auto it = marked.begin(); it != marked.end();) {
            if (in_R(*it)) {
                it = marked.erase(it);
                ++n_left_out;
            } else {
                ++it;
            }
        }
        std::vector<size_t> J_faces(marked.begin(), marked.end());
        std::sort(J_faces.begin(), J_faces.end());
        in_J.assign(tri_capacity(), 0);
        for (const size_t id : J_faces) {
            in_J[id] = 1;
        }
        logger().info(
            "tight_seal_geom: marked {} faces with every vertex IN (I's included), split {} edges "
            "where d(x, D) falls to d/2 + tol and marked their faces at the IN end ({} not split: "
            "no crossing found, or the split was refused), then left out {} faces of I; J holds "
            "{} faces",
            n_marked,
            n_split,
            n_not_split,
            n_left_out,
            J_faces.size());


        // 3. Connected components of J (through edges). A component borders a color if one of
        // its faces shares an edge with a face outside J of that color (a face of J is no color,
        // whatever its tags); it is filled, with the colors it borders, if it borders min_regions
        // of them or more.
        std::vector<int> comp_id(tri_capacity(), -1);
        size_t n_components = 0;
        for (const size_t fid : J_faces) {
            if (comp_id[fid] != -1) {
                continue;
            }
            ConnectedComponent comp;
            std::vector<bool> borders(n, false);
            comp.cells.push_back(fid);
            comp_id[fid] = int(n_components);
            for (size_t i = 0; i < comp.cells.size(); ++i) { // BFS loop with comp.cells growing
                const size_t cur = comp.cells[i];
                comp.volume += triangle_area(cur);
                for (int j = 0; j < 3; ++j) {
                    const auto t_opp = tuple_from_edge(cur, j).switch_face(*this);
                    if (!t_opp) {
                        comp.touches_boundary = true;
                        continue;
                    }
                    const size_t nbr = t_opp->fid(*this);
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
                    "tight_seal_geom: component {} ({} faces) borders colors {}",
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
        // J's faces, join_component numbers J's components (as above; -1 outside J), and
        // join_filled marks the components that are filled. Written before the boundary check
        // below, which may throw.
        if (m_params.debug_output) {
            std::vector<double> join(tri_capacity(), 0.), component(tri_capacity(), -1.),
                to_fill(tri_capacity(), 0.);
            for (const size_t id : J_faces) {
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
        const size_t n_on_boundary = tight_seal_cells_on_boundary(J_faces);
        if (n_on_boundary > 0) {
            size_t n_to_fill = 0;
            for (const ConnectedComponent& comp : components_seal) {
                n_to_fill += tight_seal_cells_on_boundary(comp.cells);
            }
            log_and_throw_error(
                "tight_seal_geom: the join region touches the mesh boundary: {} of its {} faces "
                "have a vertex on it, {} of them in parts to fill. Keep the regions more than "
                "distance / 2 from the boundary",
                n_on_boundary,
                J_faces.size(),
                n_to_fill);
        }

        // The distance to each color the components to fill border: from outside its faces,
        // the distance to their boundary. A face of J is no color, whatever its tags.
        std::vector<char> color_used(n, 0);
        for (const std::vector<size_t>& colors : components_colors) {
            for (const size_t k : colors) {
                color_used[k] = 1;
            }
        }
        std::vector<size_t> all_ids;
        for (const Tuple& t : get_faces()) {
            all_ids.push_back(t.fid(*this));
        }
        for (size_t k = 0; k < n; ++k) {
            if (color_used[k]) {
                tight_seal_boundary_bvh(
                    all_ids,
                    [&](const size_t id) { return !in_J[id] && color_of(id) == int(k); },
                    color_bvhs[k]);
            }
        }
    }

    // The march (march_labels; tight seal v2 note, section 4.2): each component is cut along
    // the level sets where the distances to two of its colors are equal, until the corners of
    // each face share a nearest color, whose fill tags the face then gets added to its own.
    // Color k's region: its faces by the fill selection, and the faces filled with it. The
    // march mends the vertices where the fill leaves a region non-manifold and throws if it
    // cannot; then it warns per tag the fill changed, before the fill and after it, if the tag
    // gained or lost non-manifold vertices, or the fill made an island of it or merged two of
    // its components, and separately if it split or removed one.
    std::vector<CellTag> tags_before_fill;
    march_labels(
        components_seal,
        components_colors,
        fill_tags,
        [&](const size_t k, const CellTag& tags) { return fill_selections[k]->eval(tags); },
        {},
        [&](const size_t k, const size_t v) {
            return tight_seal::bvh_distance(color_bvhs[k], pos(v));
        },
        filled,
        tags_before_fill,
        "tight_seal_geom");

    // Sanity checks, on the output alone rather than on the components above: no face is
    // inverted; each filled face carries one of the fill tag sets; and each part of the filled
    // faces, connected through edges, borders two colors or more. A part bordering a
    // single color would be a concave feature of that body, filled.
    if (sanity) {
        tight_seal_geom_sanity(fill_tags, color_of, filled);
    }

    // A vertex left exact is written at its double position, at which a triangle can be inverted or
    // flat: the mesh is valid only with the exact positions, which the memory route returns
    // (V_rational) and the next memory call starts from; the end of the run logs such vertices as
    // an error (check_unrounded_output()). Every vertex left exact is tried once more, and the
    // triangles each degenerates in doubles are counted for the warning below. Until 2026-11-18 the
    // op threw when one did ("the output would not read back", scan_2 frame 28).
    size_t n_unrounded = 0;
    std::set<size_t> degenerate;
    Vector2d first_degenerate = Vector2d::Zero();
    for (const Tuple& t : get_vertices()) {
        const size_t v = t.vid(*this);
        if (m_vertex_attribute[v].m_is_rounded) continue;
        if (round(t)) {
            for (const size_t id : get_one_ring_fids_for_vertex(v)) {
                m_face_attribute[id].m_quality = get_quality(tuple_from_tri(id));
            }
            continue;
        }
        ++n_unrounded;
        for (const size_t id : get_one_ring_fids_for_vertex(v)) {
            if (is_inverted_f(id) && degenerate.insert(id).second && degenerate.size() == 1) {
                first_degenerate = m_vertex_attribute[v].m_posf;
            }
        }
    }
    if (!degenerate.empty()) {
        logger().warn(
            "tight_seal_geom: {} vertices left exact, and in doubles {} triangles at them are "
            "inverted or flat (the first at a vertex near ({})): only their exact positions "
            "(V_rational) make the mesh valid",
            n_unrounded,
            degenerate.size(),
            first_degenerate.transpose());
    } else if (n_unrounded > 0) {
        logger().warn(
            "tight_seal_geom: {} vertices left exact; no triangle is inverted or flat at their "
            "double positions",
            n_unrounded);
    }

    m_E_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMeshTri::resolve_overlaps(const std::vector<std::array<ExprPtr, 2>>& intersecting_tags)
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
            for (const size_t fid : comp.cells) {
                auto& tag = m_face_attribute[fid].tags;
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
    std::map<size_t, CellTag> intersections;
    for (const Tuple& t : get_faces()) {
        const auto& tags = m_face_attribute[t.fid(*this)].tags;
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

    m_E_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMeshTri::replace_tags(
    const std::vector<CellTag>& tags_in,
    const std::vector<CellTag>& tags_out)
{
    if (tags_in.size() != tags_out.size()) {
        log_and_throw_error(
            "replace_tags: tags_in and tags_out must have the same size. Got {} and {}.",
            tags_in.size(),
            tags_out.size());
    }

    for (const Tuple& t : get_faces()) {
        CellTag& tags = m_face_attribute[t.fid(*this)].tags;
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

    m_E_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

void SimWildMeshTri::tag_priority(const std::vector<int64_t>& tags_order)
{
    for (const Tuple& t : get_faces()) {
        CellTag& tags = m_face_attribute[t.fid(*this)].tags;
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

    m_E_envelope.clear();
    m_V_envelope.clear();
    m_envelope.reset();
}

} // namespace wmtk::components::simwild::tri
