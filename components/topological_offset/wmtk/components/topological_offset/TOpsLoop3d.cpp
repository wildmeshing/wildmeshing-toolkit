#include "TopoOffsetTetMesh.h"

#include <wmtk/utils/AMIPS.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/RunPass.hpp>
#include <wmtk/utils/SimplicialEmbedding.hpp>

#include <array>
#include <atomic>
#include <cmath>
#include <functional>
#include <map>
#include <numeric>
#include <set>
#include <unordered_map>
#include <vector>

namespace wmtk::components::topological_offset {

// EXPERIMENTAL_t_ops_loop, 3D (12-08): the 3D twin of TopoOffsetTriMesh::t_ops_loop()
// (TOpsLoop2d.cpp), which says what each stage does and why; the comments here say only where 3D
// differs. Cells are tets; the front is the faces with one cell in S.
void TopoOffsetTetMesh::t_ops_loop()
{
    using Direction = Parameters::Offset::Direction;
    if (m_offset_params.offsets.size() != 1 || m_offset_params.direction(0) != Direction::Out) {
        log_and_throw_error("EXPERIMENTAL_t_ops_loop: one entry with direction 'out' only");
    }
    if (!m_band_exact) {
        log_and_throw_error("EXPERIMENTAL_t_ops_loop: the band integral is not built");
    }
    m_t_ops = true;
    const double delta = region_delta(-1);
    const std::shared_ptr<const ExactBandIntegral>& bx = band_exact_for(-1);

    // The band's output tags, which a cell the loop gives the band adds to its own (no overwrite),
    // and a cell leaving it drops. The march wrote them as main does (set_offset_tet_tags(): over a
    // cell's own but the protected ones); protected_tags reaches no further (Uday, 12-08). As
    // 2D's, which measured the overwrite in the loop.
    CellTag out_ids;
    for (const std::string& name : m_offset_params.offsets[0].output_tags) {
        const auto it = m_tag_name_to_id.find(name);
        if (it == m_tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_loop: output tag {} is not a tag", name);
        }
        out_ids.insert(it->second);
    }
    // The front tracked as main tracks it, as 2D's: after each change of a cell's label or tags,
    // main's rule over the cell's closure (label_cleanup()'s), faces first, as the vertex's reads
    // the faces'.
    const auto track_cell = [&](const size_t tid) {
        for (int j = 0; j < 4; ++j) refresh_face_after_relabel(tuple_from_face(tid, j));
        for (int j = 0; j < 6; ++j) refresh_edge_after_relabel(tuple_from_edge(tid, j));
        for (const size_t v : oriented_tet_vids(tid)) refresh_vertex_after_relabel(v);
    };
    // A stored region face whose two cells now carry one tag set is untracked
    // (untrack_unbounding(), face_bounds_regions() reading the tags as stored under m_t_ops): over
    // the faces of v's cells, once a join, split or release is kept, never inside an operation
    // that may be undone. As 2D's, which says why concatenation alone never needs it, where the
    // march's overwrite does, and what untracking inside an undone step did. The sheet group and
    // the face tags are not released where the band covers them (release_covered_face_tags() runs
    // at the march and in label growth only): the loop concatenates, as the cells' tags (Uday,
    // 12-08). OPEN: a face of the sheet the band covers then stays tracked and held inside the
    // band. MEASURED (12-08, double_sphere at delta 0.1, with no release): the engine's smoother,
    // which reads the cells' tags alone, moved one of its vertices 0.018 off the sheet's envelope.
    const auto untrack_covered = [&](const size_t v) {
        std::vector<Tuple> faces;
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            for (int j = 0; j < 4; ++j) faces.push_back(tuple_from_face(tid, j));
        }
        untrack_unbounding(faces);
    };
    // A cell joining the band keeps every tag it has and gains the band's output tags; ambient
    // iff no body tag (ambient_assert()). As 2D's.
    const auto add_band = [&](const size_t tid) {
        m_tet_attribute[tid].label = 2;
        CellTag t = m_tet_attribute[tid].tag;
        t.insert(out_ids.begin(), out_ids.end());
        if (has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_tet_attribute[tid].tag = t;
        track_cell(tid);
    };

    using Cell = std::array<Vector3d, 4>;
    const auto P = [&](const size_t v) -> const Vector3d& { return m_vertex_attribute[v].m_posf; };
    const auto cell_of = [&](const std::array<size_t, 4>& vs) {
        return Cell{{P(vs[0]), P(vs[1]), P(vs[2]), P(vs[3])}};
    };
    // E's AMIPS term, main's (cell_energy()), for the log: w vol (AMIPS / s)^3, w / s^3 =
    // band_amips_weight(), vol AMIPS^3 from the exact AMIPS^3 and the edge lengths; MAX_ENERGY for
    // a cell flat or inverted, as get_quality() reads it.
    const double w_amips = band_amips_weight();
    const auto amips_term = [&](const Cell& p) {
        std::array<double, 12> T;
        for (int k = 0; k < 4; ++k) {
            for (int j = 0; j < 3; ++j) T[size_t(k * 3 + j)] = p[size_t(k)][j];
        }
        const double q = wmtk::AMIPS_energy_stable_p3<wmtk::Rational>(T);
        if (std::isinf(q) || std::isnan(q) || q < 27 - 1e-3) return MAX_ENERGY;
        double tr = 0.;
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) tr += (p[size_t(i)] - p[size_t(j)]).squaredNorm();
        }
        tr *= 0.5;
        return w_amips * std::sqrt(2.) / 12. * tr * std::sqrt(tr) * std::sqrt(q);
    };
    // The AMIPS term over the mesh, for the log; a cell flat in doubles is counted, not summed.
    // No band term in the loop, its log included, unless asked (Uday 12-09; it was 2.9% of a
    // whole ds_0.05 run, profiled).
    const auto energy_parts = [&]() {
        double amips = 0.;
        size_t flat = 0;
        for (const Tuple& t : get_tets()) {
            const size_t tid = t.tid(*this);
            const Cell p = cell_of(oriented_tet_vids(tid));
            const double am = amips_term(p);
            if (am >= MAX_ENERGY) {
                ++flat;
            } else {
                amips += am;
            }
        }
        return std::make_tuple(amips, flat);
    };

    // Vertex, edge and face labels from the cell labels, as 2D's.
    const auto relabel = [&]() {
        for (const Tuple& v : get_vertices()) m_vertex_extra[v.vid(*this)].label = 0;
        for (const Tuple& e : get_edges()) m_edge_attribute[e.eid(*this)].label = 0;
        for (const Tuple& f : get_faces()) m_face_extra[f.fid(*this)].label = 0;
        for (const Tuple& t : get_tets()) {
            const size_t tid = t.tid(*this);
            const int l = m_tet_attribute[tid].label;
            if (l == 0) continue;
            for (const size_t v : oriented_tet_vids(tid)) {
                int& lv = m_vertex_extra[v].label;
                if (lv != 1) lv = l;
            }
            for (int j = 0; j < 6; ++j) {
                int& le = m_edge_attribute[tuple_from_edge(tid, j).eid(*this)].label;
                if (le != 1) le = l;
            }
            for (int j = 0; j < 4; ++j) {
                int& lf = m_face_extra[tuple_from_face(tid, j).fid(*this)].label;
                if (lf != 1) lf = l;
            }
        }
    };

    // Topology per group of cells: (components, Euler characteristic) of the closed complex. A
    // change in either is a topology change (2D logs (components, holes); in 3D chi alone does
    // not tell tunnels from cavities).
    const auto topo = [&](const std::function<bool(size_t)>& member) {
        std::vector<size_t> tids;
        for (const Tuple& t : get_tets()) {
            if (member(t.tid(*this))) tids.push_back(t.tid(*this));
        }
        if (tids.empty()) return std::string("(0, 0)");
        std::set<size_t> V;
        std::set<std::array<size_t, 2>> Ed;
        std::set<std::array<size_t, 3>> Fa;
        for (const size_t tid : tids) {
            std::array<size_t, 4> vs = oriented_tet_vids(tid);
            std::sort(vs.begin(), vs.end());
            for (int i = 0; i < 4; ++i) {
                V.insert(vs[size_t(i)]);
                for (int j = i + 1; j < 4; ++j) {
                    Ed.insert({{vs[size_t(i)], vs[size_t(j)]}});
                    for (int k = j + 1; k < 4; ++k) {
                        Fa.insert({{vs[size_t(i)], vs[size_t(j)], vs[size_t(k)]}});
                    }
                }
            }
        }
        std::map<size_t, size_t> parent;
        for (const size_t v : V) parent[v] = v;
        const std::function<size_t(size_t)> find = [&](size_t v) {
            while (parent[v] != v) v = parent[v] = parent[parent[v]];
            return v;
        };
        for (const auto& e : Ed) parent[find(e[0])] = find(e[1]);
        std::set<size_t> roots;
        for (const size_t v : V) roots.insert(find(v));
        const int64_t chi =
            int64_t(V.size()) - int64_t(Ed.size()) + int64_t(Fa.size()) - int64_t(tids.size());
        return fmt::format("({}, {})", roots.size(), chi);
    };
    // DEBUG_output: the stored face tracking against the tracking rebuilt from the tags, as 2D's;
    // 3D stores one record per face, so 2D's two face-side records have no twin. Also the
    // tracked region faces with no input set, on which the envelope lookup throws (the
    // containment audit below is skipped while there is one).
    const auto stored_tracking = [&]() {
        size_t tracked = 0, untracked = 0, front_untracked = 0, offset_off_front = 0, no_labels = 0;
        std::set<size_t> seen;
        for (const Tuple& t : get_tets()) {
            for (int j = 0; j < 4; ++j) {
                const Tuple f = tuple_from_face(t.tid(*this), j);
                const size_t fid = f.fid(*this);
                if (!seen.insert(fid).second) continue;
                const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                const bool front = face_is_offset_surface_live(f);
                const bool region = o && !front && face_bounds_regions(f);
                const bool stored = face_is_region(fid);
                if (!front && stored && !region) ++tracked;
                if (region && !stored) ++untracked;
                if (front && !face_is_offset(fid) && !stored) ++front_untracked;
                if (!front && face_is_offset(fid)) ++offset_off_front;
                if (stored && m_face_attribute[fid].labels().none()) ++no_labels;
            }
        }
        size_t vertex_flag = 0;
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (m_vertex_attribute[vid].m_is_on_surface != vertex_has_tracked_face(vid))
                ++vertex_flag;
        }
        return std::make_pair(
            fmt::format(
                "stored tracking, mismatches: tracked off a region boundary {}, region boundary "
                "untracked {}, region faces with no input set {}; front untracked {}, offset "
                "faces off the front {}; vertex surface flag off its faces {}",
                tracked,
                untracked,
                no_labels,
                front_untracked,
                offset_off_front,
                vertex_flag),
            no_labels);
    };
    // S's fullness, read only, as 2D's: the edges, faces and cells whose corners are all on S but
    // which are not in S, the simplices the next round's repair splits. Measures which stage
    // breaks it.
    // `list`: those simplices by their vertices, if given (the vertex take's repair log, 12-10).
    const auto not_full = [&](std::vector<std::vector<size_t>>* list = nullptr) {
        std::vector<char> on(vert_capacity(), 0);
        for (const Tuple& t : get_tets()) {
            if (m_tet_attribute[t.tid(*this)].label == 0) continue;
            for (const size_t v : oriented_tet_vids(t.tid(*this))) on[v] = 1;
        }
        size_t edges = 0, faces = 0, cells = 0;
        for (const Tuple& t : get_tets()) {
            const size_t tid = t.tid(*this);
            const auto vs = oriented_tet_vids(tid);
            if (m_tet_attribute[tid].label == 0 && on[vs[0]] && on[vs[1]] && on[vs[2]] &&
                on[vs[3]]) {
                ++cells;
                if (list) list->push_back({vs.begin(), vs.end()});
            }
        }
        for (const Tuple& f : get_faces()) {
            const auto vs = get_face_vids(f);
            if (!on[vs[0]] || !on[vs[1]] || !on[vs[2]]) continue;
            const std::optional<Tuple> o = f.switch_tetrahedron(*this);
            if (m_tet_attribute[f.tid(*this)].label == 0 &&
                (!o || m_tet_attribute[o->tid(*this)].label == 0)) {
                ++faces;
                if (list) list->push_back({vs.begin(), vs.end()});
            }
        }
        for (const Tuple& e : get_edges()) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            if (!on[a] || !on[b]) continue;
            bool in_S = false;
            for (const size_t t : get_incident_tids_for_edge(a, b)) {
                in_S = in_S || m_tet_attribute[t].label != 0;
            }
            if (!in_S) {
                ++edges;
                if (list) list->push_back({a, b});
            }
        }
        return fmt::format("S not full: {} edges, {} faces, {} cells", edges, faces, cells);
    };
    const auto report = [&](const std::string& where, const std::string& counts) {
        std::string groups = fmt::format(
            "S {}, band {}, rest {}",
            topo([&](size_t t) { return m_tet_attribute[t].label != 0; }),
            topo([&](size_t t) { return m_tet_attribute[t].label == 2; }),
            topo([&](size_t t) { return m_tet_attribute[t].label == 0; }));
        for (const auto& [tag_name, tag_id] : m_tag_name_to_id) {
            if (tag_id == 0 || out_ids.count(tag_id)) continue;
            groups += fmt::format(", {} {}", tag_name, topo([&, n = tag_id](size_t t) {
                                      return m_tet_attribute[t].tag.count(n) > 0;
                                  }));
        }
        const auto [ea, flat] = energy_parts();
        logger().info(
            "\t[t_ops] {}: {}; {}; AMIPS term {:.6g} ({} cells flat in doubles); topology "
            "(components, chi): {}",
            where,
            counts,
            not_full(),
            ea,
            flat,
            groups);
        if (m_offset_params.debug_output) {
            const auto [line, no_labels] = stored_tracking();
            logger().info("\t[t_ops] {}: {}", where, line);
            // Every held face inside its envelope, main's audit: 3D has no offline check of the
            // boundaries against the input (2D's), so it is read here.
            if (no_labels == 0) audit_surface_containment("t_ops " + where);
            write_debug_frame(where);
        }
    };

    // Whether v is on S: on a cell of S.
    const auto onS = [&](const size_t v) {
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            if (m_tet_attribute[tid].label != 0) return true;
        }
        return false;
    };
    // Distance, as 2D's: t = 1 takes x iff d(x) <= delta + tol; a collapse may make a vertex part
    // of the front only if |d - delta| <= tol.
    const double tol = sphere_trace_tol(delta);
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    const auto inside_or_on = [&](const size_t v) { return dist(v) <= delta + tol; };
    const auto on_level_set = [&](const size_t v) { return std::abs(dist(v) - delta) <= tol; };

    // The vertices a collapse may not remove: the domain wall's (on a face with one cell), as
    // 2D's.
    const auto frozen = [&](const size_t v) {
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            for (int j = 0; j < 4; ++j) {
                const Tuple f = tuple_from_face(tid, j);
                const auto vs = get_face_vids(f);
                if (vs[0] != v && vs[1] != v && vs[2] != v) continue;
                if (!f.switch_tetrahedron(*this)) return true;
            }
        }
        return false;
    };

    logger().info(
        "\t[t_ops] length gates: l = {:.6g}, split at >= {:.6g} l s, collapse below {:.6g} l s; "
        "AMIPS weight w / s^3 = {:.3g}",
        m_params.l,
        std::sqrt(m_params.splitting_l2) / m_params.l,
        std::sqrt(m_params.collapsing_l2) / m_params.l,
        w_amips);

    // EXPERIMENTAL_t_ops_allow_contact, as 2D's. The tags a vertex lies on the boundary of: per
    // face at it with two cells, the tags the cells differ in.
    // weld_contact (12-10): the pairs of contact type "weld", which only the vertex take reads
    // (weld_tags below), as 2D's; the link condition reads every pair alike, whatever its type.
    std::set<std::array<int64_t, 2>> allowed_contact, weld_contact;
    for (const auto& [n1, n2, type] : m_offset_params.t_ops_allow_contact) {
        const auto i1 = m_tag_name_to_id.find(n1), i2 = m_tag_name_to_id.find(n2);
        if (i1 == m_tag_name_to_id.end() || i2 == m_tag_name_to_id.end()) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_allow_contact: unknown tag in ({}, {})",
                n1,
                n2);
        }
        const std::array<int64_t, 2> pair = {
            {std::min(i1->second, i2->second), std::max(i1->second, i2->second)}};
        allowed_contact.insert(pair);
        if (type == "weld") weld_contact.insert(pair);
    }
    const auto boundary_tags_at = [&](const size_t x) {
        std::set<int64_t> out;
        for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
            for (int j = 0; j < 4; ++j) {
                const Tuple f = tuple_from_face(tid, j);
                const auto vs = get_face_vids(f);
                if (vs[0] != x && vs[1] != x && vs[2] != x) continue;
                const std::optional<Tuple> other = f.switch_tetrahedron(*this);
                if (!other) continue;
                const CellTag t1 = t_ops_tags(tid);
                const CellTag t2 = t_ops_tags(other->tid(*this));
                for (const int64_t id : t1) {
                    if (id != 0 && !t2.count(id)) out.insert(id);
                }
                for (const int64_t id : t2) {
                    if (id != 0 && !t1.count(id)) out.insert(id);
                }
                // ... and the tags the face carries itself, the sheet group and the face tags
                // (face_own_tags_held()), each a boundary of its own. As 2D's.
                const CellTag own = face_own_tags_held(f.fid(*this));
                out.insert(own.begin(), own.end());
            }
        }
        return out;
    };
    // The collapse's link condition, as 2D's. 3D's vertex orders are stored, which the loop does
    // not keep: inside it they are computed and cached (get_order_of_vertex(), m_t_ops_in_link),
    // the cache cleared for each tracked set (m_t_ops_entity).
    // LOG-ONLY (12-08): the last refusal of link_ok() on this thread, for join_chain()'s trace:
    // the tracked set that refused, the orders of the edge and its two ends under it.
    wmtk::threading::enumerable_thread_specific<std::array<int64_t, 4>> link_fail;
    // LOG-ONLY (12-08): join_chain()'s steps on this thread, for the flip check's disagreements.
    wmtk::threading::enumerable_thread_specific<std::string> join_trace;
    const auto link_ok = [&](const Tuple& e) {
        const auto check = [&](const int64_t entity) {
            m_t_ops_entity.local() = entity;
            if (!m_t_ops_keep_orders.local()) m_t_ops_order_cache.local().clear();
            const bool r = substructure_link_condition(e);
            if (!r) {
                const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
                link_fail.local() = {
                    {entity,
                     int64_t(substructure_order_of_edge({{a, b}})),
                     int64_t(substructure_order_of_vertex(a)),
                     int64_t(substructure_order_of_vertex(b))}};
            }
            return r;
        };
        const size_t u = e.vid(*this), v = e.switch_vertex(*this).vid(*this);
        m_t_ops_in_link.local() = 1;
        bool ok = true, decided = false;
        if (!allowed_contact.empty()) {
            const std::set<int64_t> tu = boundary_tags_at(u), tv = boundary_tags_at(v);
            bool any = false, all = true;
            std::set<int64_t> self_free;
            for (const int64_t x : tu) {
                for (const int64_t y : tv) {
                    const bool listed =
                        allowed_contact.count({{std::min(x, y), std::max(x, y)}}) > 0;
                    if (x == y) {
                        if (listed) {
                            self_free.insert(x);
                            any = true;
                        }
                        continue;
                    }
                    any = true;
                    all = all && listed;
                }
            }
            if (any && all) {
                std::set<int64_t> tags = tu;
                tags.insert(tv.begin(), tv.end());
                for (const int64_t x : self_free) tags.erase(x);
                if (tags.empty()) ok = check(-2); // no tag: the mesh alone
                for (const int64_t tag : tags) ok = ok && check(tag);
                decided = true;
            }
        }
        if (!decided) ok = check(-1);
        if (!decided && !ok && m_t_ops_join.local()) {
            // LOG-ONLY (12-08): the first tag whose boundary alone refuses, else -3 (only all the
            // boundaries together refuse). Decides nothing.
            const std::array<int64_t, 4> all = link_fail.local();
            std::set<int64_t> tags = boundary_tags_at(u);
            const std::set<int64_t> tv = boundary_tags_at(v);
            tags.insert(tv.begin(), tv.end());
            bool alone = false;
            for (const int64_t tag : tags) {
                if (!check(tag)) {
                    alone = true;
                    break;
                }
            }
            if (!alone) {
                link_fail.local() = all;
                link_fail.local()[0] = -3;
            }
        }
        m_t_ops_entity.local() = -1;
        m_t_ops_in_link.local() = 0;
        return ok;
    };

    const auto has_all = [](const std::array<size_t, 4>& vs, const std::vector<size_t>& s) {
        for (const size_t v : s) {
            if (std::find(vs.begin(), vs.end(), v) == vs.end()) return false;
        }
        return true;
    };
    // A collapse a -> b keeps S full, as 2D's keeps_full(), read on the closed star of b as the
    // collapse leaves it (2D reads b's open star alone): in 3D an edge (c, d) of the link of
    // (a, b) loses the cells through a and b and can leave S while c and d stay on it.
    const auto keeps_full = [&](const size_t a, const size_t b) {
        const auto renamed = [&](std::array<size_t, 4> vs) {
            for (size_t& u : vs) {
                if (u == a) u = b;
            }
            return vs;
        };
        const auto gone = [&](const std::array<size_t, 4>& vs) {
            return std::find(vs.begin(), vs.end(), a) != vs.end() &&
                   std::find(vs.begin(), vs.end(), b) != vs.end();
        };
        // The cells that contain s after the collapse, by the cells before it.
        const auto cells_after = [&](const std::vector<size_t>& s) {
            std::set<size_t> cand;
            const bool has_b = std::find(s.begin(), s.end(), b) != s.end();
            if (has_b) {
                for (const size_t t : get_one_ring_tids_for_vertex(a)) cand.insert(t);
                for (const size_t t : get_one_ring_tids_for_vertex(b)) cand.insert(t);
            } else {
                for (const size_t t : get_one_ring_tids_for_vertex(s[0])) cand.insert(t);
            }
            std::vector<size_t> out;
            for (const size_t t : cand) {
                const auto vs = oriented_tet_vids(t);
                if (gone(vs)) continue;
                if (has_all(renamed(vs), s)) out.push_back(t);
            }
            return out;
        };
        const auto in_S_after = [&](const std::vector<size_t>& s) {
            for (const size_t t : cells_after(s)) {
                if (m_tet_attribute[t].label != 0) return true;
            }
            return false;
        };
        std::map<size_t, bool> on;
        const auto on_after = [&](const size_t y) {
            const auto it = on.find(y);
            if (it != on.end()) return it->second;
            return on[y] = in_S_after({y});
        };
        std::set<size_t> star;
        for (const size_t t : get_one_ring_tids_for_vertex(a)) star.insert(t);
        for (const size_t t : get_one_ring_tids_for_vertex(b)) star.insert(t);
        for (const size_t t : star) {
            const auto vs0 = oriented_tet_vids(t);
            if (gone(vs0)) continue;
            const auto vs = renamed(vs0);
            std::array<bool, 4> o;
            for (int i = 0; i < 4; ++i) o[size_t(i)] = on_after(vs[size_t(i)]);
            for (int i = 0; i < 4; ++i) {
                for (int j = i + 1; j < 4; ++j) {
                    if (o[size_t(i)] && o[size_t(j)] && !in_S_after({vs[size_t(i)], vs[size_t(j)]}))
                        return false;
                    for (int k = j + 1; k < 4; ++k) {
                        if (o[size_t(i)] && o[size_t(j)] && o[size_t(k)] &&
                            !in_S_after({vs[size_t(i)], vs[size_t(j)], vs[size_t(k)]}))
                            return false;
                    }
                }
            }
            if (o[0] && o[1] && o[2] && o[3] && m_tet_attribute[t].label == 0) return false;
        }
        return true;
    };

    // Each stage's operations through main's scheduler, as 2D's (wmtk::run_pass(),
    // PassLock::EdgeRing, each listed edge tried once, untried neighbours queued again, not
    // screened). 3D: in parallel each operation claims the honest ball of radius `ring` around
    // its edge (try_set_edge_mutex_n_ring()), as the engine's coarsening pass does
    // (exact_ball_lock), not the default lock, which claims about 2-ring(v1) u N(v2) alone
    // (TetMesh.h, "Ring lockers -- NOT balls"): every tet list a stage reads must be claimed. The
    // link condition (link_ok()) reads the lists of vertices two steps from its edge (the
    // neighbours of its link's vertices, TetMesh::compute_vertex_order()): two steps for a length
    // collapse; three for a join (join_chain()), which asks it at (w, s) for each neighbour s of
    // x. MEASURED (12-08, cube at 8 threads): under the default lock, with vertex_is_on_surface()
    // then reading three steps from the edge, a length collapse's link condition read a list
    // another thread's collapse was rewriting: SIGSEGV.
    const auto edge_exists = [&](const size_t a, const size_t b) {
        return tuple_from_vertex(a).is_valid(*this) && tuple_from_vertex(b).is_valid(*this) &&
               !get_incident_tids_for_edge(a, b).empty();
    };
    const auto edge_from = [&](const size_t a, const size_t b) {
        Tuple e = tuple_from_edge({{a, b}});
        if (e.vid(*this) != a) e = e.switch_vertex(*this);
        return e;
    };
    const auto run_each = [&](const std::string& name,
                              const int ring,
                              const std::vector<std::array<size_t, 2>>& list,
                              const std::function<bool(size_t, size_t)>& op) {
        std::unordered_map<uint64_t, size_t> rank;
        rank.reserve(list.size());
        for (size_t k = 0; k < list.size(); ++k) {
            rank.emplace(wmtk::edge_queue_key(list[k][0], list[k][1]), k);
        }
        const auto rank_of = [&](const Tuple& t) {
            const auto it =
                rank.find(wmtk::edge_queue_key(t.vid(*this), t.switch_vertex(*this).vid(*this)));
            return it == rank.end() ? list.size() : it->second;
        };
        std::vector<std::atomic<char>> tried(list.size());
        std::vector<std::pair<wmtk::Op, Tuple>> ops;
        for (const auto& [a, b] : list) {
            if (edge_exists(a, b)) ops.emplace_back(name, edge_from(a, b));
        }
        wmtk::run_pass(
            *this,
            wmtk::PassLock::EdgeRing,
            "",
            [&](wmtk::ExecutePass<wmtk::TetOptimizerMesh>& ex, wmtk::TetOptimizerMesh& m) {
                if (NUM_THREADS > 0) {
                    ex.lock_vertices =
                        [ring](wmtk::TetOptimizerMesh& mm, const Tuple& t, const int task_id) {
                            return mm.try_set_edge_mutex_n_ring(t, task_id, ring);
                        };
                }
                ex.screen_before_commit = false;
                ex.priority = [&](const wmtk::TetOptimizerMesh&, wmtk::Op, const Tuple& t) {
                    return -double(rank_of(t));
                };
                ex.renew_neighbor_tuples =
                    [](const wmtk::TetOptimizerMesh&, wmtk::Op o, const std::vector<Tuple>& ts) {
                        std::vector<std::pair<wmtk::Op, Tuple>> out;
                        for (const Tuple& t : ts) out.emplace_back(o, t);
                        return out;
                    };
                ex.edit_operation_maps[name] =
                    [&](wmtk::TetOptimizerMesh&,
                        const Tuple& t) -> std::optional<std::vector<Tuple>> {
                    const size_t k = rank_of(t);
                    if (k == list.size() || tried[k].exchange(1)) return {};
                    const size_t a = list[k][0], b = list[k][1];
                    if (!op(a, b)) return {};
                    std::set<size_t> around;
                    for (const size_t v : {a, b}) {
                        if (!tuple_from_vertex(v).is_valid(*this)) continue;
                        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
                            for (const size_t q : oriented_tet_vids(tid)) around.insert(q);
                        }
                    }
                    std::set<size_t> cells;
                    std::vector<Tuple> again;
                    for (const size_t v : around) {
                        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
                            if (!cells.insert(tid).second) continue;
                            for (int j = 0; j < 6; ++j) {
                                const Tuple e = tuple_from_edge(tid, j);
                                const size_t r = rank_of(e);
                                if (r < list.size() && !tried[r].load()) again.push_back(e);
                            }
                        }
                    }
                    return again;
                };
                ex(m, std::move(ops));
            });
    };

    // Main's set-up of the front's tracking (prepare_front()), kept from here on by track_cell()
    // at every label change. As 2D's.
    prepare_front();
    report("tops_start", "");
    const int max_rounds = m_offset_params.max_rounds;
    // Step 5's state across rounds, as 2D's.
    double prev_max_q = std::numeric_limits<double>::infinity();
    int refine_cooldown = m_params.stuck_refine_cooldown;
    std::atomic<size_t> flip_logged{0}; // disagreement lines of the direct flip check, capped
    std::atomic<size_t> hint_logged{0}; // lines for x the direct check allows but H_int refuses
    std::atomic<size_t> rule_logged{0}; // lines for x on T where Rule B and per corner differ
    // EXPERIMENTAL_t_ops_vertex_take (12-10, step 3's take_pass()), as 2D's: why a far end of a
    // take is refused (kNoRoot to kWNotOneDisk), and how a take at s ends (kWhole to kBlocked).
    // 3D's own: kWNotOneDisk, a split point refused (DESIGN.md "3D, with the condition at every
    // vertex that joins", 3.; 2D's split points need no rule), and kNotDisk, row s's clause 1
    // failing on the take made (5.; 2D's walk meets it by construction). Counted per pass and
    // per round (TakeCounts); a take that takes nothing is logged, capped.
    enum TakeWhy {
        kKept,
        kNoRoot,
        kWall,
        kOnSigma,
        kXNotOneDisk,
        kXWeld,
        kXOnT,
        kSigmaOneSide,
        kWNotOneDisk,
        kPastLayer,
        kWhole,
        kPartial,
        kWallAtS,
        kNotOneDisk,
        kOffD,
        kSigmaAtS,
        kNotDisk,
        kBlocked,
        kTakeWhyCount
    };
    const std::array<const char*, kTakeWhyCount> take_why_name = {
        {"kept",
         "no root on the edge",
         "on the domain wall",
         "on a tracked set the band may not touch, s off it",
         "x's link meets S' off one disk",
         "a cell x would join in a weld region",
         "a tracked set the band may not touch on x's disk",
         "sigma, some of its cells taken and some not",
         "the split point's link meets S' off one disk",
         "past the layer of Σ (f > 1/2), s off Σ",
         "whole",
         "partial",
         "s on the domain wall",
         "s's cells off S not one disk",
         "S meets s's link off D_s",
         "s on a tracked set the band may not touch, which does not cross the front there",
         "D_s with the cells taken not one disk",
         "every cell blocked"}};
    struct TakeCounts
    {
        std::array<size_t, kTakeWhyCount> n{}; // far ends refused, and takes ended, by why
        size_t splits = 0, cells = 0, row_s = 0, root_differs = 0;
        size_t off_d_vertices = 0; // kOffD: the far ends on S, summed
        size_t off_d_edges = 0; // the edges of L' off D_s in S
        size_t off_d_triangles = 0; // and the triangles of L' in S
        size_t fan_cells = 0; // cells taken with a far end that joined, its front fan
        size_t after_not_one_disk = 0; // LOG-ONLY: s's link not one disk of S after a take
        size_t after_x_not_full = 0; // LOG-ONLY: a joined far end not one disk of S, or not full
        size_t after_w_not_full = 0; // LOG-ONLY: the same at a split point
        size_t resettled = 0; // walks made again with ref the take the last walk made
        size_t after_x_inside = 0; // LOG-ONLY: a joined far end inside S after the take (valid)
        size_t fan_skipped = 0; // LOG-ONLY: fan cells whose face opposite x is off S at the commit
        void add(const TakeCounts& o)
        {
            for (size_t i = 0; i < n.size(); ++i) n[i] += o.n[i];
            splits += o.splits;
            cells += o.cells;
            row_s += o.row_s;
            root_differs += o.root_differs;
            off_d_vertices += o.off_d_vertices;
            off_d_edges += o.off_d_edges;
            off_d_triangles += o.off_d_triangles;
            fan_cells += o.fan_cells;
            after_not_one_disk += o.after_not_one_disk;
            after_x_not_full += o.after_x_not_full;
            after_w_not_full += o.after_w_not_full;
            resettled += o.resettled;
            after_x_inside += o.after_x_inside;
            fan_skipped += o.fan_skipped;
        }
    };
    std::atomic<size_t> take_logged{0}; // lines for takes that take nothing, capped
    // LOG-ONLY (12-10, EXPERIMENTAL_t_ops_vertex_take): where the last converged test found a
    // front vertex that can advance (positions: the round's consolidate_mesh() renumbers the
    // vertices), the first 10, and what the next round's first take pass did there.
    std::vector<Vector3d> can_at_test;
    // From here to take_plan(): read by step 3 and, under EXPERIMENTAL_t_ops_vertex_take, by
    // the round's converged test (12-10) and under EXPERIMENTAL_t_ops_keep_cannot_advance by the
    // remeshing steps (m_t_ops_can_advance below), so before the round loop, as 2D's. They read the
    // mesh alone.
    // Whether the face of cell tid opposite its corner v is on the front: the cell across
    // it is in S.
    const auto front_opposite = [&](const size_t tid, const size_t v) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            const auto vs = get_face_vids(f);
            if (vs[0] == v || vs[1] == v || vs[2] == v) continue;
            const std::optional<Tuple> o = f.switch_tetrahedron(*this);
            return o.has_value() && m_tet_attribute[o->tid(*this)].label != 0;
        }
        return false;
    };
    // Whether faces form a disk: connected through their edges, V - E + F = 1. In x's
    // link, a sphere, a connected proper subcomplex with chi 1 is contractible.
    const auto is_disk = [](const std::vector<std::array<size_t, 3>>& U) {
        if (U.empty()) return true;
        std::set<size_t> V;
        std::map<std::array<size_t, 2>, size_t> E; // edge -> a face of U at it
        std::vector<size_t> root(U.size());
        for (size_t i = 0; i < U.size(); ++i) root[i] = i;
        const std::function<size_t(size_t)> find = [&](const size_t i) {
            return root[i] == i ? i : (root[i] = find(root[i]));
        };
        for (size_t i = 0; i < U.size(); ++i) {
            const auto& f = U[i];
            V.insert(f.begin(), f.end());
            for (const auto& e :
                 {std::array<size_t, 2>{{f[0], f[1]}},
                  std::array<size_t, 2>{{f[0], f[2]}},
                  std::array<size_t, 2>{{f[1], f[2]}}}) {
                const auto [it, fresh] = E.emplace(e, i);
                if (!fresh) root[find(i)] = find(it->second);
            }
        }
        size_t pieces = 0;
        for (size_t i = 0; i < U.size(); ++i) pieces += find(i) == i;
        return pieces == 1 && long(V.size()) - long(E.size()) + long(U.size()) == 1;
    };
    // The tags EXPERIMENTAL_t_ops_allow_contact pairs (of `pairs`) with an output tag of the
    // band, as 2D's.
    const auto paired_with_band = [&](const std::set<std::array<int64_t, 2>>& pairs) {
        CellTag g;
        for (const auto& pr : pairs) {
            if (out_ids.count(pr[0])) g.insert(pr[1]);
            if (out_ids.count(pr[1])) g.insert(pr[0]);
        }
        return g;
    };
    // strict (LOG-ONLY, 12-09): T only the tracked sets the band may not touch.
    const CellTag contact_tags = paired_with_band(allowed_contact);
    // The tags of contact type "weld" with an output tag of the band (12-10): the vertex
    // take takes no cell of theirs (DESIGN.md "Regions and tracked sets"), as 2D's.
    CellTag weld_tags = paired_with_band(weld_contact);
    // EXPERIMENTAL_t_ops_no_march (12-10, Uday: "a region with contact none never has its cells
    // taken"): the cells of a tag the band has no contact entry with are refused as a weld
    // region's are; the band then touches such a region only where the crossing it starts with
    // moves (Rule B). As 2D's, which says what measured it.
    if (m_offset_params.t_ops_no_march) {
        for (const auto& [name, id] : m_tag_name_to_id) {
            if (id != 0 && !out_ids.count(id) && !contact_tags.count(id)) weld_tags.insert(id);
        }
    }
    // A face on a tracked set other than the front, T (flip_direct()'s Rule B, the vertex
    // take's Sigma): its two cells' tags differ in more than the band's output tags and
    // ambient, or it carries tags of its own; strict: T only the tracked sets the band may not
    // touch (12-09). The face of cell tid with local index j.
    const auto rest_tags = [&](const size_t t, const bool strict) {
        CellTag g = m_tet_attribute[t].tag;
        for (const int64_t id : out_ids) g.erase(id);
        if (strict) {
            for (const int64_t id : contact_tags) g.erase(id);
        }
        g.erase(0);
        return g;
    };
    const auto face_on_T = [&](const size_t tid, const int j, const bool strict) {
        const Tuple f = tuple_from_face(tid, j);
        const std::optional<Tuple> o = f.switch_tetrahedron(*this);
        if (!o) return false; // the domain wall
        CellTag own = face_own_tags_held(f.fid(*this));
        if (strict) {
            for (const int64_t id : contact_tags) own.erase(id);
            // EXPERIMENT kca10 (12-10, Uday "yes try"), the vertex take only: a face on the
            // boundary of a region the band may touch (its two cells differ in a contact tag)
            // is no T by tags of its own: contact with the region is contact with what is
            // tracked on its boundary. loop_ds_contact: 13 faces between ambient and tag_1
            // carry the sheet group EnvelopeSurface (the outer surface of tag_0 u tag_1); its
            // 6-8 front vertices short of the level set were all refused there.
            if (m_offset_params.t_ops_vertex_take) {
                const CellTag& g1 = m_tet_attribute[tid].tag;
                const CellTag& g2 = m_tet_attribute[o->tid(*this)].tag;
                for (const int64_t id : contact_tags) {
                    if (g1.count(id) != g2.count(id)) own.clear();
                }
            }
        }
        return rest_tags(tid, strict) != rest_tags(o->tid(*this), strict) || !own.empty();
    };
    // lk_T(v): the edges (p, q) of v's link whose face (v, p, q) is on T; a cycle
    // iff T is a surface with v inside it.
    const auto lkT = [&](const size_t v, const bool strict) {
        std::set<std::array<size_t, 2>> E;
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            for (int j = 0; j < 4; ++j) {
                auto vs = get_face_vids(tuple_from_face(tid, j));
                if (vs[0] != v && vs[1] != v && vs[2] != v) continue;
                if (!face_on_T(tid, j, strict)) continue;
                std::array<size_t, 2> e{};
                size_t k = 0;
                for (const size_t u : vs) {
                    if (u != v) e[k++] = u;
                }
                std::sort(e.begin(), e.end());
                E.insert(e);
            }
        }
        return E;
    };
    // Whether edges form one path (cycle = false) or one cycle (cycle = true).
    const auto one_piece = [](const std::set<std::array<size_t, 2>>& E, const bool cycle) {
        if (E.empty()) return false;
        std::map<size_t, std::vector<size_t>> adj;
        for (const auto& e : E) {
            adj[e[0]].push_back(e[1]);
            adj[e[1]].push_back(e[0]);
        }
        size_t ends = 0;
        for (const auto& [v, n] : adj) {
            if (n.size() > 2) return false;
            ends += n.size() == 1;
        }
        if (cycle ? ends != 0 : ends != 2) return false;
        std::set<size_t> seen{adj.begin()->first};
        std::vector<size_t> todo{adj.begin()->first};
        while (!todo.empty()) {
            const size_t v = todo.back();
            todo.pop_back();
            for (const size_t u : adj[v]) {
                if (seen.insert(u).second) todo.push_back(u);
            }
        }
        return seen.size() == adj.size();
    };
    // trace_root(): the sphere trace from u towards x, see trace_t() in step 3 (hoisted for
    // the vertex take, 12-10, as 2D's).
    const auto trace_root = [&](const size_t u, const size_t x) {
        Vector3d p;
        size_t steps = 0;
        Rational fraction;
        if (!sphere_trace_on_edge(
                [&](const Vector3d& q) { return bx->distance(q); },
                delta,
                P(u),
                P(x),
                p,
                steps,
                fraction))
            return 0.;
        const double t = (p - P(u)).norm() / (P(x) - P(u)).norm();
        return t > 0. && t < 1. ? t : 0.;
    };
    // ---- EXPERIMENTAL_t_ops_vertex_take, 3D (12-10): 2D's vertex take (TOpsLoop2d.cpp, which
    // says what each part is for and the measurements behind it) on s's link, a sphere: the
    // rule of offset-runs/loop_v01_cpp_2026-12-06/vertex_take/DESIGN.md, section "3D, with
    // the condition at every vertex that joins" (its parts cited as 1. to 7.), with
    // "Revision 12-10 night, 03:05" (verdicts settled on the take made; a split far end
    // standing for its split point). Argued on paper, not proven; NOT MEASURED in 3D. The
    // terms are the design's: Lk(s), a triangle per cell of s (the cell's face opposite s);
    // D_s, its triangles whose cell is in S; L', the others, whose cells are K; dL', the
    // cycle where the two meet (s's front neighbours); the far ends, L''s vertices off dL';
    // T, DESIGN.md's Sigma (the tracked sets the band may not touch). Everything is read
    // before any split.
    //
    // The vertices of cell tid but v, sorted: v's link triangle in tid.
    const auto opposite = [&](const size_t tid, const size_t v) {
        std::array<size_t, 3> f{};
        size_t k = 0;
        for (const size_t u : oriented_tet_vids(tid)) {
            if (u != v) f[k++] = u;
        }
        std::sort(f.begin(), f.end());
        return f;
    };
    const auto edges_of = [](const std::array<size_t, 3>& f) {
        return std::array<std::array<size_t, 2>, 3>{
            {{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
    };
    // The cell across the face of cell tid opposite its corner v (none: the domain wall).
    const auto across = [&](const size_t tid, const size_t v) {
        std::optional<size_t> o;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            const auto vs = get_face_vids(f);
            if (vs[0] == v || vs[1] == v || vs[2] == v) continue;
            const std::optional<Tuple> c = f.switch_tetrahedron(*this);
            if (c) o = c->tid(*this);
            break;
        }
        return o;
    };
    // A cell with every vertex of q, if any.
    const auto cell_with = [&](const std::vector<size_t>& q) {
        std::optional<size_t> o;
        for (const size_t t : get_one_ring_tids_for_vertex(q[0])) {
            if (has_all(oriented_tet_vids(t), q)) {
                o = t;
                break;
            }
        }
        return o;
    };
    // Whether the edge (a, b) is a tagged edge on T. EXPERIMENTAL_t_ops_no_march (12-10, Uday
    // "ok"): a tagged edge with a cell of A at it is A's own; the band is welded to A, so to it
    // too, and it is no T (as a face between cells that differ in a contact tag, face_on_T()).
    // With the march A's boundary lies inside S and the take never meets it. MEASURED without it
    // (r2_sphere_convex, no march): the front starts on A's boundary, which carries the input's
    // feature edges; in round 1, 276 front vertices took nothing ("s on a tracked set ... does
    // not cross the front there") and 689 far ends were refused ("a tracked set ... on x's
    // disk"); the band grew with holes (chi -12), and 7 of the 8 r2/r10 cases did not converge.
    const auto tagged_edge_on_T = [&](const size_t a, const size_t b) {
        if (!m_track_feature_edges ||
            !m_feature_edge_attribute[edge_from(a, b).eid(*this)].is_tagged())
            return false;
        if (!m_offset_params.t_ops_no_march) return true;
        for (const size_t t : get_incident_tids_for_edge(a, b)) {
            if (m_tet_attribute[t].label == 1) return false;
        }
        return true;
    };
    // Whether the simplex q (one to three vertices) lies on T, strict (face_on_T()): a face of
    // T has every vertex of q, or, q a vertex, it has a tagged edge on T (as flip_direct()'s
    // Rule B reads a vertex of L; tagged_edge_on_T()).
    const auto on_T = [&](const std::vector<size_t>& q) {
        if (q.size() == 1 && m_track_feature_edges) {
            for (const size_t u : get_one_ring_vids_for_vertex(q[0])) {
                if (tagged_edge_on_T(q[0], u)) return true;
            }
        }
        const std::vector<size_t> tids = q.size() == 1 ? get_one_ring_tids_for_vertex(q[0])
                                                       : get_incident_tids_for_edge(q[0], q[1]);
        for (const size_t t : tids) {
            for (int j = 0; j < 4; ++j) {
                const auto vs = get_face_vids(tuple_from_face(t, j));
                bool all = true;
                for (const size_t u : q) {
                    all = all && (vs[0] == u || vs[1] == u || vs[2] == u);
                }
                if (all && face_on_T(t, j, true)) return true;
            }
        }
        return false;
    };
    // s's link split by S: D (D_s), the triangles whose cell is in S, with its vertices DV and
    // edges DE; L (L'), the others, with their cells L_tid (K). one_disk: L is one disk
    // (is_disk(); on a sphere then so is D, its complement), neither empty, 2D's "s's faces
    // off S one arc". off, the rule at s (1.): S's simplices on Lk(s) off D, by kind: far ends
    // on S, edges of L off D in S, triangles of L in S (the face opposite s on the front, a
    // cell of K closed off by S; 2D's arc has no such simplex); all 0: Lk(s) meets S in D and
    // nothing else. An edge of L' between two vertices of dL' (the design's own example) is
    // in S whenever it exists, S being full, and is counted with the edges.
    struct SLink
    {
        std::vector<std::array<size_t, 3>> D, L;
        std::vector<size_t> L_tid;
        std::set<size_t> DV;
        std::set<std::array<size_t, 2>> DE;
        bool one_disk = false;
        std::array<size_t, 3> off{};
    };
    const auto s_link = [&](const size_t s) {
        SLink k;
        for (const size_t tid : get_one_ring_tids_for_vertex(s)) {
            const auto f = opposite(tid, s);
            if (m_tet_attribute[tid].label != 0) {
                k.D.push_back(f);
                k.DV.insert(f.begin(), f.end());
                for (const auto& e : edges_of(f)) k.DE.insert(e);
            } else {
                k.L.push_back(f);
                k.L_tid.push_back(tid);
            }
        }
        k.one_disk = !k.D.empty() && !k.L.empty() && is_disk(k.L);
        if (!k.one_disk) return k;
        std::set<size_t> far_ends; // not `far`: <windows.h> defines it empty
        std::set<std::array<size_t, 2>> LE;
        for (size_t i = 0; i < k.L.size(); ++i) {
            for (const size_t v : k.L[i]) {
                if (!k.DV.count(v)) far_ends.insert(v);
            }
            for (const auto& e : edges_of(k.L[i])) {
                if (!k.DE.count(e)) LE.insert(e);
            }
            k.off[2] += front_opposite(k.L_tid[i], s);
        }
        for (const size_t x : far_ends) k.off[0] += onS(x);
        for (const auto& e : LE) {
            for (const size_t t : get_incident_tids_for_edge(e[0], e[1])) {
                if (m_tet_attribute[t].label != 0) {
                    ++k.off[1];
                    break;
                }
            }
        }
        return k;
    };
    // The part of x's link on a complex S' given by its cells (in()), x off the domain wall so
    // that Lk(x) is a sphere (6.): a triangle of Lk(x) is on S' where one of its two cells is
    // (x's, or the one across), an edge or a vertex where a cell of S' has it. tri: the
    // triangles on S'; tid: their cells with x. one_disk: S' meets Lk(x) in one disk and
    // nothing else: every vertex and edge on S' lies in a triangle on S' (loose: those that do
    // not), and those triangles are one disk (is_disk(): connected through edges with chi 1,
    // which on a sphere is a disk, with no vertex where two of its fans touch: such a vertex
    // costs chi 1).
    // The take's reading (split(), s; take_plan() below): a split far end y stands for its
    // split point w, the edge (s, y) being split at w before any cell is taken. The split
    // replaces the edge (s, y) of Lk(x) (x a neighbour of y in Lk(s)) by s - w - y, and y
    // never joins. So of the simplices of Lk(x) with y and without s, only those that lie in
    // one cell with s and x (y itself; (y, c) with (s, x, y, c) a cell) are read, as their
    // images w and (w, c), from the cells of S' with y (the cells taken, all with s); every
    // other simplex with y and without s is off S'. 2D's v_in() and e_in(), one dimension up.
    // The part on S' so read is the part after the split, y in w's place (checked simplex by
    // simplex, 12-10; not proven). Elsewhere split() is false everywhere.
    struct LinkOn
    {
        std::vector<std::array<size_t, 3>> tri;
        std::vector<size_t> tid;
        size_t loose = 0;
        bool one_disk = false;
    };
    const auto link_on = [&](const size_t x,
                             const std::function<bool(size_t)>& in,
                             const size_t s,
                             const std::function<bool(size_t)>& split) {
        LinkOn lo;
        const auto split_not_s = [&](const std::vector<size_t>& q) {
            bool sp = false;
            for (const size_t u : q) {
                if (u == s) return false;
                sp = sp || split(u);
            }
            return sp;
        };
        std::set<size_t> V, TV;
        std::set<std::array<size_t, 2>> E, TE;
        for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
            const auto f = opposite(tid, x);
            V.insert(f.begin(), f.end());
            for (const auto& e : edges_of(f)) E.insert(e);
            if (split_not_s({f[0], f[1], f[2]})) continue;
            const std::optional<size_t> o = across(tid, x);
            if (!in(tid) && !(o && in(*o))) continue;
            lo.tri.push_back(f);
            lo.tid.push_back(tid);
            TV.insert(f.begin(), f.end());
            for (const auto& e : edges_of(f)) TE.insert(e);
        }
        for (const size_t y : V) {
            if (TV.count(y)) continue;
            if (split_not_s({y}) && !cell_with({s, x, y})) continue;
            for (const size_t t : get_one_ring_tids_for_vertex(y)) {
                if (in(t)) {
                    ++lo.loose;
                    break;
                }
            }
        }
        for (const auto& e : E) {
            if (TE.count(e)) continue;
            if (split_not_s({e[0], e[1]}) && !cell_with({s, x, e[0], e[1]})) continue;
            for (const size_t t : get_incident_tids_for_edge(e[0], e[1])) {
                if (in(t)) {
                    ++lo.loose;
                    break;
                }
            }
        }
        lo.one_disk = lo.loose == 0 && !lo.tri.empty() && is_disk(lo.tri);
        return lo;
    };
    // The decision at s, read from the mesh alone, as 2D's TakePlan. k: s's link. far_ends: the
    // far ends, breadth first over L''s edges from dL', ties by id (4.: the order the far ends
    // are judged in and their fans added in); at: a far end's place in far_ends. Per far end: kind
    // (0 joins unsplit, its root at t >= 1; 1 split at t; 2 no root found) and why (kKept or what
    // refuses it). Per triangle of k.L: weld, taken. fan: the front fans' cells (their far
    // end, the cell's corners), in the order their far ends were accepted. sig: the edges of
    // sigma (s on T), sigma: the places of its far ends. s_why: why s takes nothing.
    struct TakePlan
    {
        SLink k;
        std::vector<size_t> far_ends; // not `far`: <windows.h> defines it empty
        std::map<size_t, size_t> at;
        std::vector<int> kind, why;
        std::vector<double> t;
        std::vector<char> weld, taken;
        std::vector<std::pair<size_t, std::array<size_t, 4>>> fan;
        std::set<std::array<size_t, 2>> sig;
        std::vector<size_t> sigma;
        int s_why = kKept;
        TakeCounts c;
    };
    const auto take_plan = [&](const size_t s) {
        TakePlan p;
        // s on the domain wall takes nothing (Uday 12-10), as 2D's: its link is no sphere.
        if (frozen(s)) {
            p.s_why = kWallAtS;
            return p;
        }
        // The rule at s (1.): Lk(s) meets S in one disk D_s and nothing else (s_link()). Then
        // the cells taken meet S in the cone from s over their part of dL', and the gluing
        // argument of 2D's take rule holds one dimension up (a ball glued along a disk).
        p.k = s_link(s);
        if (!p.k.one_disk) {
            p.s_why = kNotOneDisk;
            return p;
        }
        if (p.k.off[0] + p.k.off[1] + p.k.off[2] > 0) {
            p.s_why = kOffD;
            p.c.off_d_vertices = p.k.off[0];
            p.c.off_d_edges = p.k.off[1];
            p.c.off_d_triangles = p.k.off[2];
            return p;
        }
        const std::vector<std::array<size_t, 3>>& L = p.k.L;
        const size_t n = L.size();
        // The order (4.): breadth first over L''s edges from dL' (level 0), ties by id.
        std::map<size_t, std::set<size_t>> adj;
        std::set<std::array<size_t, 2>> LE; // L''s edges
        for (const auto& f : L) {
            for (const auto& e : edges_of(f)) {
                adj[e[0]].insert(e[1]);
                adj[e[1]].insert(e[0]);
                LE.insert(e);
            }
        }
        std::map<size_t, int> level;
        std::vector<size_t> queue;
        for (const auto& [v, nb] : adj) {
            if (!p.k.DV.count(v)) continue;
            level[v] = 0;
            queue.push_back(v);
        }
        for (size_t i = 0; i < queue.size(); ++i) {
            const int next = level.at(queue[i]) + 1;
            for (const size_t u : adj[queue[i]]) {
                if (level.emplace(u, next).second) queue.push_back(u);
            }
        }
        std::vector<std::pair<int, size_t>> by_level;
        for (const auto& [v, l] : level) {
            if (l > 0) by_level.push_back({l, v});
        }
        std::sort(by_level.begin(), by_level.end());
        for (const auto& lv : by_level) {
            p.at[lv.second] = p.far_ends.size();
            p.far_ends.push_back(lv.second);
        }
        const size_t m = p.far_ends.size();
        p.kind.assign(m, 0);
        p.why.assign(m, kKept);
        p.t.assign(m, 0.);
        p.weld.assign(n, 0);
        p.taken.assign(n, 0);
        // The roots ("Roots, not inside/outside"), as 2D's: x within tol of the level set
        // joins unsplit; else the trace from s towards x decides: its point on the edge
        // splits (s, x) there, and where it leaves the edge x joins unsplit, x then inside. x
        // beyond with no point found is refused.
        for (size_t j = 0; j < m; ++j) {
            const size_t x = p.far_ends[j];
            if (on_level_set(x)) continue;
            const double t = trace_root(s, x);
            if (t > 0.) {
                p.kind[j] = 1;
                p.t[j] = t;
            } else if (!(dist(x) < delta)) {
                p.kind[j] = 2;
                p.why[j] = kNoRoot;
            }
        }
        // A cell of K that carries a weld tag is refused: its triangle is never taken (7.,
        // "Regions and tracked sets", weld), as 2D's.
        for (size_t i = 0; i < n; ++i) {
            for (const int64_t id : m_tet_attribute[p.k.L_tid[i]].tag) {
                if (weld_tags.count(id)) p.weld[i] = 1;
            }
        }
        const auto split_v = [&](const size_t y) {
            const auto it = p.at.find(y);
            return it != p.at.end() && p.kind[it->second] == 1;
        };
        // T at s (7., "Regions and tracked sets", contact none), read strict as the
        // contact-aware flip check reads it. s on T: T crosses the front at s: lk_T(s) is one
        // cycle (T a surface at s), and sigma, its edges in L', is one path whose two ends lie
        // on dL' and whose other vertices are far ends (an edge of sigma on dL' would be T on
        // the front); T meets L' nowhere else: no other vertex, edge or triangle of L' on T (a
        // split far end left out, as 2D's: it leaves L' for its split point, which is on T only
        // if its edge to s is, on sigma); T is a surface at each unsplit far end of sigma (its
        // lk_T one cycle; 2D's "T a curve at sigma"). Any other T at s (touching the front
        // without crossing it, a junction of T, a tagged edge) and s takes nothing. s off T: a
        // far end on T that would join is judged by Rule B at x (judge(), kca9).
        const bool s_on_T = on_T({s});
        if (s_on_T) {
            const std::set<std::array<size_t, 2>> cyc = lkT(s, true);
            bool ok = one_piece(cyc, true);
            for (const auto& e : cyc) {
                if (LE.count(e)) p.sig.insert(e);
            }
            ok = ok && one_piece(p.sig, false);
            std::map<size_t, int> deg;
            for (const auto& e : p.sig) {
                ok = ok && !p.k.DE.count(e);
                ++deg[e[0]];
                ++deg[e[1]];
            }
            for (const auto& [v, d] : deg) {
                const auto it = p.at.find(v);
                ok = ok && (d == 1 ? p.k.DV.count(v) > 0 : it != p.at.end());
                if (d != 1 && it != p.at.end()) p.sigma.push_back(it->second);
            }
            for (const auto& [v, nb] : adj) {
                if (!split_v(v) && !deg.count(v) && on_T({v})) ok = false;
            }
            for (const auto& e : LE) {
                if (ok && !split_v(e[0]) && !split_v(e[1]) && !p.sig.count(e) && on_T({e[0], e[1]}))
                    ok = false;
            }
            for (size_t i = 0; ok && i < n; ++i) {
                const auto& f = L[i];
                if (split_v(f[0]) || split_v(f[1]) || split_v(f[2])) continue;
                if (on_T({f[0], f[1], f[2]})) ok = false;
            }
            for (const size_t j : p.sigma) {
                if (ok && p.kind[j] != 1 && !one_piece(lkT(p.far_ends[j], true), true)) ok = false;
            }
            if (!ok) {
                p.s_why = kSigmaAtS;
                return p;
            }
        }
        // A far end that would join is refused on the domain wall (Uday 12-10), as 2D's; on T
        // with s off it, by Rule B at x in judge() (kca9).
        // EXPERIMENTAL_t_ops_gap_no_split (12-10), as 2D's (which says what measured it): a far
        // end on T to be split too, s off T.
        for (size_t j = 0; j < m; ++j) {
            if (p.kind[j] == 1 && m_offset_params.t_ops_gap_no_split && !s_on_T &&
                on_T({p.far_ends[j]})) {
                p.why[j] = kOnSigma;
            }
            // EXPERIMENTAL_t_ops_sigma_layer (12-10; a new refusal to be agreed): O stays in
            // f <= 1/2, as 2D's, which says what measured it.
            if (m_offset_params.t_ops_sigma_layer && !s_on_T && p.why[j] == kKept &&
                p.kind[j] != 2) {
                const double fs = m_vertex_extra[s].m_sigma_f;
                const double fx = m_vertex_extra[p.far_ends[j]].m_sigma_f;
                const bool past =
                    p.kind[j] == 1 ? fs + p.t[j] * (fx - fs) > 0.5 : fx > 0.5 && fx < 1.;
                if (past) p.why[j] = kPastLayer;
            }
            if (p.kind[j] != 0) continue;
            if (frozen(p.far_ends[j])) {
                p.why[j] = kWall;
            }
            // A far end on T with s off T that would join is judged by Rule B at x in judge()
            // below (EXPERIMENT kca9, 12-10), not refused here.
        }
        // T, the triangles taken (2., 5.): those of L' whose far ends are all kept and whose
        // cell is no weld cell, in the pieces (by shared edges) that share an edge with dL'.
        // ref: the take the far ends are judged against (its cells), as 2D's; settle() walks
        // again with ref the take the last walk made until the two agree (Revision 12-10
        // night, 03:05; ref only shrinks, so this ends). Judged against every triangle s could
        // take, a far end could join with a fan cell across the far face of a cell the walk
        // then leaves out, glued at x alone (2D's reason). A far end refused leaves ref with
        // all its triangles, for good, and keeps its reason; the others are judged afresh at
        // each walk.
        std::vector<int> why0;
        std::vector<char> in_ref(n, 0);
        // ref's cells; the fans accepted so far; ref's vertices.
        std::set<size_t> ref, acc, refV;
        const auto kept = [&](const size_t v) {
            const auto it = p.at.find(v);
            return it == p.at.end() || p.why[it->second] == kKept;
        };
        const auto all_kept = [&](const size_t i) {
            return kept(L[i][0]) && kept(L[i][1]) && kept(L[i][2]);
        };
        // The pieces of the triangles `in` that share an edge with dL'.
        const auto touching = [&](const std::vector<char>& in) {
            std::vector<size_t> root(n);
            for (size_t i = 0; i < n; ++i) root[i] = i;
            const std::function<size_t(size_t)> find = [&](const size_t i) {
                return root[i] == i ? i : (root[i] = find(root[i]));
            };
            std::map<std::array<size_t, 2>, size_t> first;
            for (size_t i = 0; i < n; ++i) {
                if (!in[i]) continue;
                for (const auto& e : edges_of(L[i])) {
                    const auto [it, fresh] = first.emplace(e, i);
                    if (!fresh) root[find(i)] = find(it->second);
                }
            }
            std::vector<char> base(n, 0), out(n, 0);
            for (size_t i = 0; i < n; ++i) {
                if (!in[i]) continue;
                for (const auto& e : edges_of(L[i])) {
                    if (p.k.DE.count(e)) base[find(i)] = 1;
                }
            }
            for (size_t i = 0; i < n; ++i) out[i] = in[i] && base[find(i)];
            return out;
        };
        // S' (4.): S, ref, and the fans accepted before the far end being judged.
        const auto in_Sp = [&](const size_t tid) {
            return m_tet_attribute[tid].label != 0 || ref.count(tid) > 0 || acc.count(tid) > 0;
        };
        // A split point w on (s, y) (3.), read before the split: w's link is the double cone
        // over C_y (the link of the edge (s, y), a cycle of y's neighbours in Lk(s)) with poles
        // s and y; y never joins. w's cells taken are (s, w, c, c') for the cells (s, y, c, c')
        // of ref, whose edges (c, c') form A; S' meets w's link after the take in A's cone from
        // s. w is kept iff S' is full at w and meets w's link in one disk and nothing else: A
        // is one arc or all of C_y (its cone from s a disk); every vertex of C_y on S' is on A
        // (else the edge from w to it is left out); every edge of C_y with both ends on S' is
        // in A (else the face (w, c, c') is: A all of C_y but that edge, a case DESIGN.md's 3.
        // does not name). A vertex of Lk(s) is on S' iff it is on D_s or on ref (the rule at s;
        // a fan adds no vertex but its far end, a vertex of ref), so the rule reads ref alone,
        // before the fans. Unlike 2D (C_y two points, where it always holds) it can fail:
        // panels (c) and (d) of partial_take_3d_link.png.
        const auto w_ok = [&](const size_t y) {
            std::set<std::array<size_t, 2>> C, A;
            std::set<size_t> AV;
            for (const size_t t : get_incident_tids_for_edge(s, y)) {
                std::array<size_t, 2> e{};
                size_t k = 0;
                for (const size_t u : oriented_tet_vids(t)) {
                    if (u != s && u != y) e[k++] = u;
                }
                std::sort(e.begin(), e.end());
                C.insert(e);
                if (!ref.count(t)) continue;
                A.insert(e);
                AV.insert(e.begin(), e.end());
            }
            if (A.size() != C.size() && !one_piece(A, false)) return false;
            const auto on = [&](const size_t c) {
                return p.k.DV.count(c) > 0 || refV.count(c) > 0;
            };
            for (const auto& e : C) {
                for (const size_t c : e) {
                    if (on(c) && !AV.count(c)) return false;
                }
                if (on(e[0]) && on(e[1]) && !A.count(e)) return false;
            }
            return true;
        };
        // A simplex q of x's link on T, a simplex with a split far end and without s read as
        // its image on the split point's side (link_on()): y as (s, y), (y, c) as (s, y, c).
        const auto on_T_read = [&](std::vector<size_t> q) {
            if (std::find(q.begin(), q.end(), s) == q.end() &&
                std::any_of(q.begin(), q.end(), split_v)) {
                q.push_back(s);
                if (!cell_with(q)) return false;
            }
            return on_T(q);
        };
        const std::function<bool(size_t)> split_fn = split_v;
        // A far end x with its root at t >= 1 (4.) joins with its front fan (its cells off S'
        // whose face opposite x is on S'), iff Lk(x) meets S' in one disk and nothing else
        // (link_on(), with the take's reading of split far ends): its fan is then a cone over
        // the part of that disk not yet in S', glued along it, and S stays full at x. MEASURED
        // in 2D (vtake2, 12-10, FINDINGS_12-10.md): with the rule at s alone, the repair split
        // a gap every round and the take grew into it. Refused too, as 2D's: a fan cell in a
        // weld region; x off T with a simplex of T inside its disk (a triangle, an inner edge
        // or an inner vertex; s and the simplices with s left out, which the rule at s reads);
        // x on T where Rule B fails at x (below).
        const auto judge = [&](const size_t j) {
            const size_t x = p.far_ends[j];
            const LinkOn lo = link_on(x, in_Sp, s, split_fn);
            if (!lo.one_disk) {
                p.why[j] = kXNotOneDisk;
                return;
            }
            std::vector<size_t> fan;
            for (const size_t tid : lo.tid) {
                if (in_Sp(tid)) continue;
                fan.push_back(tid);
                for (const int64_t id : m_tet_attribute[tid].tag) {
                    if (weld_tags.count(id)) p.why[j] = kXWeld;
                }
            }
            if (p.why[j] != kKept) return;
            std::map<std::array<size_t, 2>, int> ne; // x's disk's edges, their triangles
            for (const auto& f : lo.tri) {
                for (const auto& e : edges_of(f)) ++ne[e];
            }
            std::set<size_t> rim, verts; // its vertices on its boundary, all its vertices
            for (const auto& [e, k] : ne) {
                verts.insert(e.begin(), e.end());
                if (k == 1) rim.insert(e.begin(), e.end());
            }
            // x on T (EXPERIMENT kca9, kca11, kca12, 12-10): HEAD's Rule B at x (flip_direct()'s
            // rb), read on x's disk in S' (lo.tri) for HEAD's L: lk_T(x) one cycle; a, its part
            // on the disk, one path of at least one edge; T n disk = a; a's edges inside the
            // disk, its ends on the disk's rim and its other vertices off it; every vertex of a
            // inside T. T then crosses the front at x after the take. With s on T, x is on sigma
            // (the rule at s); 2D's rule for its single sigma vertex says the same on x's arc. In
            // place of two stricter rules, each measured: s off T, every such far end refused
            // (ds_0.15: 162 / 139 front vertices short of the level set); x on sigma, T on x's
            // disk only at s, x's two neighbours on sigma and their edges to s (loop_ds: 2 front
            // neighbours on T refused their common far end every round, the crossing in x's disk
            // running on past the other one). Over the 28 3D runs (kca12) Rule B and that second
            // rule disagree 66 times, every time the old rule refusing.
            if (on_T({x})) {
                const std::set<std::array<size_t, 2>> cyc = lkT(x, true);
                bool ok = one_piece(cyc, true) && cyc.size() >= 3;
                std::set<std::array<size_t, 2>> aE;
                std::set<size_t> aV, aEV;
                for (const auto& e : cyc) {
                    for (const size_t c : e) {
                        if (verts.count(c)) aV.insert(c);
                    }
                    if (ne.count(e)) aE.insert(e);
                }
                for (const auto& e : aE) aEV.insert(e.begin(), e.end());
                ok = ok && one_piece(aE, false) && aEV == aV;
                for (const auto& f : lo.tri) {
                    if (ok && on_T_read({f[0], f[1], f[2]})) ok = false;
                }
                for (const auto& [e, k] : ne) {
                    if (ok && on_T_read({e[0], e[1]}) != (aE.count(e) > 0)) ok = false;
                }
                for (const size_t y : verts) {
                    if (ok && on_T_read({y}) != (aV.count(y) > 0)) ok = false;
                }
                std::map<size_t, int> deg;
                for (const auto& e : aE) {
                    ++deg[e[0]];
                    ++deg[e[1]];
                    if (ne.at(e) != 2) ok = false;
                }
                for (const auto& [v, d] : deg) {
                    if ((d == 1) != (rim.count(v) > 0)) ok = false;
                }
                // A split far end of a stands for its split point on (s, v), on T only with s on
                // T (else on_T_read() left it out of a, above): inside T, (s, v) being an edge of
                // T where T is a surface (lk_T(s) one cycle, the rule at s). EXPERIMENT kca12
                // (12-10): kca11 refused it, 1 to 2 far ends per double-sphere case that the rule
                // for x on sigma it replaced had allowed.
                for (const size_t v : aV) {
                    if (ok && (split_v(v) ? !s_on_T : !one_piece(lkT(v, true), true))) ok = false;
                }
                if (!ok) {
                    p.why[j] = s_on_T ? kXOnT : kOnSigma;
                    return;
                }
                for (const size_t tid : fan) {
                    std::array<size_t, 4> vs = oriented_tet_vids(tid);
                    std::sort(vs.begin(), vs.end());
                    acc.insert(tid);
                    p.fan.push_back({x, vs});
                }
                return;
            }
            bool hit = false;
            for (const auto& f : lo.tri) {
                const bool with_s = f[0] == s || f[1] == s || f[2] == s;
                if (!with_s && on_T_read({f[0], f[1], f[2]})) hit = true;
            }
            for (const auto& [e, k] : ne) {
                const bool with_s = e[0] == s || e[1] == s;
                if (!with_s && k == 2 && on_T_read({e[0], e[1]})) hit = true;
            }
            for (const size_t y : verts) {
                if (y != s && !rim.count(y) && on_T_read({y})) hit = true;
            }
            if (hit) {
                p.why[j] = kXOnT;
                return;
            }
            for (const size_t tid : fan) {
                std::array<size_t, 4> vs = oriented_tet_vids(tid);
                std::sort(vs.begin(), vs.end());
                acc.insert(tid);
                p.fan.push_back({x, vs});
            }
        };
        // The walk: the split points of ref (3.; they read ref alone), then its unsplit far
        // ends in the order (4.), each judged as the walk reaches it, against S' = S, ref and
        // the fans accepted before it. The take it makes: the triangles of ref whose far ends
        // were all kept, in the pieces that share an edge with dL' (2D's walks from a and b,
        // which stop at the first refused far end).
        const auto walk = [&]() {
            ref.clear();
            refV.clear();
            for (size_t i = 0; i < n; ++i) {
                if (!in_ref[i]) continue;
                ref.insert(p.k.L_tid[i]);
                refV.insert(L[i].begin(), L[i].end());
            }
            acc.clear();
            p.fan.clear();
            for (size_t j = 0; j < m; ++j) {
                if (refV.count(p.far_ends[j])) p.why[j] = why0[j];
            }
            for (size_t j = 0; j < m; ++j) {
                if (p.kind[j] == 1 && p.why[j] == kKept && refV.count(p.far_ends[j]) &&
                    !w_ok(p.far_ends[j]))
                    p.why[j] = kWNotOneDisk;
            }
            for (size_t j = 0; j < m; ++j) {
                if (p.kind[j] == 0 && p.why[j] == kKept && refV.count(p.far_ends[j])) judge(j);
            }
            std::vector<char> made(n, 0);
            for (size_t i = 0; i < n; ++i) made[i] = in_ref[i] && all_kept(i);
            return touching(made);
        };
        const auto settle = [&]() {
            p.why = why0;
            std::vector<char> all(n, 0);
            for (size_t i = 0; i < n; ++i) all[i] = !p.weld[i] && all_kept(i);
            in_ref = touching(all);
            for (;;) {
                const std::vector<char> made = walk();
                if (made == in_ref) break;
                in_ref = made;
                ++p.c.resettled;
            }
            p.taken = in_ref;
        };
        why0 = p.why;
        settle();
        // sigma read per edge (EXPERIMENT kca10, 12-10, Uday "yes try"; in place of 7.'s "all
        // taken or none", which left loop_ds's last 3 front vertices short of the level set, all
        // on tag_1's boundary, where HEAD moves the crossing one far end at a time): after the
        // take, T crosses the front in s's star in one arc. (i) No face of T on the front: the
        // two triangles of L' at an edge e of sigma are both taken (the face (s, e) in S') or
        // neither. (ii) The faces (s, e), e in lk_T(s), in S' (D_s's all) form one path of
        // lk_T(s), or all of it with the take whole (s then off the front). (iii) An edge
        // (s, y), y on lk_T(s), is on the front (Lk(s)'s triangles at y some in S', some not) iff
        // y ends that path (its two faces on T differ). 2D's sigma is one vertex, where (i) is
        // "both or neither". Else, as before: sigma's far ends refused, the take settled again.
        if (!p.sigma.empty()) {
            std::map<std::array<size_t, 2>, int> st; // (s, e) in S' 1, off 0, mixed -1, unread 2
            for (const auto& e : lkT(s, true)) st[e] = p.sig.count(e) ? 2 : 1;
            std::map<size_t, std::array<bool, 2>> at; // y: a triangle at y in S', one off it
            for (const auto& f : p.k.D) {
                for (const size_t y : f) at[y][0] = true;
            }
            size_t whole = 0;
            for (size_t i = 0; i < n; ++i) {
                whole += p.taken[i];
                for (const size_t y : L[i]) at[y][p.taken[i] ? 0 : 1] = true;
                for (const auto& e : edges_of(L[i])) {
                    if (!p.sig.count(e)) continue;
                    int& v = st[e];
                    const int b = p.taken[i] ? 1 : 0;
                    v = v == 2 ? b : (v == b ? b : -1);
                }
            }
            bool ok = true, all = true;
            std::map<size_t, std::vector<int>> inc;
            for (const auto& [e, v] : st) {
                ok = ok && (v == 0 || v == 1);
                all = all && v == 1;
                inc[e[0]].push_back(v);
                inc[e[1]].push_back(v);
            }
            size_t ends = 0;
            for (const auto& [y, vs] : inc) {
                const bool end = vs.size() == 2 && vs[0] != vs[1];
                ends += end;
                if ((at[y][0] && at[y][1]) != end) ok = false;
            }
            if (!(ends == 2 || (ends == 0 && all && whole == n))) ok = false;
            if (!ok) {
                for (const size_t j : p.sigma) {
                    if (why0[j] == kKept) why0[j] = kSigmaOneSide;
                }
                settle();
            }
        }
        // Row s, clause 1 (5.): D_s with the triangles taken is one disk, or the take is whole
        // (all of Lk(s); s then inside S). Then each piece of T meets dL' in one arc, and its
        // cells are a ball glued to S along the cone from s over that arc. Else s takes nothing
        // ("cannot advance", agreed 12-10): T meeting dL' in two arcs would glue a handle, or
        // touching it at a vertex alone a ball along a disk and a point.
        const size_t k = size_t(std::count(p.taken.begin(), p.taken.end(), char(1)));
        if (k > 0 && k < n) {
            std::vector<std::array<size_t, 3>> U = p.k.D;
            for (size_t i = 0; i < n; ++i) {
                if (p.taken[i]) U.push_back(L[i]);
            }
            if (!is_disk(U)) p.s_why = kNotDisk;
        }
        for (size_t i = 0; i < n; ++i) p.c.row_s += !p.weld[i] && all_kept(i) && !p.taken[i];
        for (size_t j = 0; j < m; ++j) {
            if (p.why[j] != kKept) ++p.c.n[p.why[j]];
        }
        return p;
    };
    // EXPERIMENTAL_t_ops_keep_cannot_advance (12-10, Uday away; to be agreed), as 2D's (which
    // says what measured it): the length collapses and the swaps, the front flips included, keep
    // every front vertex that cannot advance next to a region so; not the length splits. Next to a
    // region (region_at()): s on the domain wall, or on T where T does not cross the front there;
    // a far end on the wall, on T with s off it, at a weld region, or a far end of sigma reached
    // from one side; a cell in a weld region.
    const bool keep_cannot_advance =
        m_offset_params.t_ops_vertex_take && m_offset_params.t_ops_keep_cannot_advance;
    const auto front_inside = [&](const size_t x) {
        bool in = false, out = false;
        for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
            (m_tet_attribute[tid].label != 0 ? in : out) = true;
        }
        return in && out && delta - dist(x) > tol;
    };
    const auto advances = [&](const TakePlan& p) {
        return p.s_why == kKept && std::count(p.taken.begin(), p.taken.end(), char(1)) > 0;
    };
    const auto region_at = [&](const TakePlan& p) {
        if (p.s_why == kWallAtS || p.s_why == kSigmaAtS) return true;
        for (const int w : p.why) {
            if (w == kWall || w == kOnSigma || w == kXWeld || w == kXOnT || w == kSigmaOneSide ||
                w == kPastLayer)
                return true;
        }
        return std::count(p.weld.begin(), p.weld.end(), char(1)) > 0;
    };
    // The hooks read beyond the pass lock, as 2D's (which says why and what measured it): while
    // a vertex is marked the step runs serially.
    const int threads = NUM_THREADS;
    const auto mark_cannot_advance = [&]() {
        m_t_ops_cannot_advance_refused = 0;
        if (!keep_cannot_advance) return;
        m_t_ops_cannot_advance.assign(vert_capacity(), 0);
        for (const Tuple& t : get_vertices()) {
            const size_t x = t.vid(*this);
            if (!front_inside(x)) continue;
            const TakePlan p = take_plan(x);
            if (!advances(p) && region_at(p)) m_t_ops_cannot_advance[x] = 1;
        }
        // none marked: the hooks return at once, and the step keeps its threads
        if (std::count(m_t_ops_cannot_advance.begin(), m_t_ops_cannot_advance.end(), char(1)) == 0)
            m_t_ops_cannot_advance.clear();
        else
            NUM_THREADS = 0;
    };
    const auto unmark_cannot_advance = [&]() {
        m_t_ops_cannot_advance.clear();
        NUM_THREADS = threads;
    };
    const auto kept_note = [&]() {
        return keep_cannot_advance
                   ? fmt::format(
                         ", {} refused for letting a front vertex next to a region advance",
                         m_t_ops_cannot_advance_refused.load())
                   : std::string();
    };
    if (keep_cannot_advance) {
        m_t_ops_can_advance = [&](const size_t x) {
            return front_inside(x) && advances(take_plan(x));
        };
    }
    // EXPERIMENTAL_t_ops_sigma_layer (12-10), as 2D's, which says why: Σ, the cells of the tags
    // the band has no contact entry with and the tracked sets the band may not touch
    // (rest_tags(), on_T(), strict; a vertex with a tagged edge as on_T() reads it, so the
    // tagged edges with it), made simplicially embedded (the shared embedding), f set to 1 on Σ
    // and 0 on the vertices the embedding made (VertexExtra::m_sigma_f), then every edge with
    // f > 1/2 at one end and f < 1/2 at the other split where f = 1/2. The cut skips an edge
    // whose f > 1/2 end is in S, where S already crosses Σ (Rule B). The cells with no vertex on
    // Σ are then f <= 1/2. Returns the vertices added.
    const auto sigma_layer = [&]() {
        const auto sigma_cell = [&](const size_t tid) { return !rest_tags(tid, true).empty(); };
        const auto sigma_vertex = [&](const size_t v) {
            for (const size_t t : get_one_ring_tids_for_vertex(v)) {
                if (sigma_cell(t)) return true;
            }
            return on_T({v});
        };
        const auto sigma_edge = [&](const Tuple& e) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            for (const size_t t : get_incident_tids_for_edge(a, b)) {
                if (sigma_cell(t)) return true;
            }
            if (tagged_edge_on_T(a, b)) return true;
            return on_T({a, b});
        };
        const auto sigma_face = [&](const Tuple& f) {
            if (sigma_cell(f.tid(*this))) return true;
            const std::optional<Tuple> o = f.switch_tetrahedron(*this);
            if (o && sigma_cell(o->tid(*this))) return true;
            const auto vs = get_face_vids(f);
            return on_T({vs[0], vs[1], vs[2]});
        };
        const wmtk::utils::TetComplex K{sigma_vertex, sigma_edge, sigma_face, [&](const Tuple& t) {
                                            return sigma_cell(t.tid(*this));
                                        }};
        const size_t before = get_vertices().size();
        std::vector<char> alive(vert_capacity(), 0);
        for (const Tuple& v : get_vertices()) alive[v.vid(*this)] = 1;
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        const wmtk::utils::SimplicialEmbeddingStats st =
            wmtk::utils::simplicial_embedding(*this, K);
        if (st.refused > 0) log_and_throw_error("sigma_layer: {} splits failed", st.refused);
        // The vertices the embedding made are off Σ (f = 0), whatever the split hook carried
        // from the two vertices of Σ they lie between; Σ's own vertices are f = 1.
        for (const Tuple& v : get_vertices()) {
            const size_t x = v.vid(*this);
            if (x >= alive.size() || !alive[x]) m_vertex_extra[x].m_sigma_f = 0.;
            if (sigma_vertex(x)) m_vertex_extra[x].m_sigma_f = 1.;
        }
        const auto f = [&](const size_t x) { return m_vertex_extra[x].m_sigma_f; };
        std::vector<std::array<size_t, 2>> cut; // (f < 1/2, f > 1/2)
        for (const Tuple& e : get_edges()) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            if (!((f(a) < 0.5 && f(b) > 0.5) || (f(a) > 0.5 && f(b) < 0.5))) continue;
            const size_t x = f(a) < 0.5 ? a : b, y = x == a ? b : a;
            if (m_vertex_extra[y].label != 0) continue; // no cut at a vertex of S, as 2D's
            cut.push_back({{x, y}});
        }
        m_edge_split_mode = EdgeSplitMode::TSplit;
        for (const auto& [x, y] : cut) {
            const Tuple e = edge_from(x, y);
            reserve_free_slots(cell_slot_bound(e), 1);
            m_t_split.local().from = x;
            m_t_split.local().fraction = Rational((0.5 - f(x)) / (f(y) - f(x)));
            m_t_split.local().new_vertex = size_t(-1);
            std::vector<Tuple> made;
            if (!split_edge(e, made) || m_t_split.local().new_vertex == size_t(-1)) {
                log_and_throw_error("sigma_layer: the split of edge ({}, {}) failed", x, y);
            }
            m_vertex_extra[m_t_split.local().new_vertex].m_sigma_f = 0.5;
        }
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        if (st.tets_split + st.faces_split + st.edges_split + cut.size() > 0) {
            logger().info(
                "\t[t_ops] sigma layer: the embedding of Σ split {} cells, {} faces and {} edges; "
                "{} edges cut where f = 1/2",
                st.tets_split,
                st.faces_split,
                st.edges_split,
                cut.size());
        }
        return get_vertices().size() - before;
    };
    for (int round = 1; round <= max_rounds; ++round) {
        compute_vertex_partition_morton(); // ids change at consolidate_mesh(); as 2D's
        // ---- smoothing, as 2D's: one pass of the engine's (smooth_all_vertices()) under
        // TetWild's rules (m_op_rules), AMIPS; the band's and the outside's vertices kept on
        // their sides of the level set to tol, the front on the level set ("level_set") or free
        // ("free"); its moves are not changes for the stop at the round's end.
        if (m_offset_params.t_ops_smooth != "off") {
            const auto front_off = [&]() {
                size_t n = 0;
                for (const Tuple& v : get_vertices()) {
                    const size_t x = v.vid(*this);
                    bool in = false, out = false;
                    for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                        (m_tet_attribute[tid].label != 0 ? in : out) = true;
                    }
                    if (in && out && std::abs(dist(x) - delta) > tol) ++n;
                }
                return n;
            };
            const size_t off_before = front_off();
            std::vector<Vector3d> was(vert_capacity());
            for (const Tuple& v : get_vertices()) {
                was[v.vid(*this)] = m_vertex_attribute[v.vid(*this)].m_posf;
            }
            // The engine's veto reads the stored cell quality, which the loop's other operations
            // do not keep (as for the swaps below).
            for (const Tuple& t : get_tets()) {
                m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
            }
            const OpRules saved_rules = m_op_rules;
            m_op_rules = OpRules::TetWild;
            const bool frames = m_params.debug_output;
            m_params.debug_output = false;
            smooth_all_vertices(1);
            m_params.debug_output = frames;
            m_op_rules = saved_rules;
            size_t moved = 0, moved_front = 0;
            for (const Tuple& v : get_vertices()) {
                const size_t x = v.vid(*this);
                if (m_vertex_attribute[x].m_posf == was[x]) continue;
                ++moved;
                if (t_ops_side(x) == TOpsSide::Front) ++moved_front;
            }
            report(
                fmt::format("tops_r{}_0_smooth", round),
                fmt::format(
                    "{} vertices moved, {} of them on the front; front vertices off the level set "
                    "by more than tol {} -> {}",
                    moved,
                    moved_front,
                    off_before,
                    front_off()));
        }
        // ---- t_split, repair S: the simplicial embedding of S, as 2D's. Also at the end of step
        // 3's growth step under EXPERIMENTAL_t_ops_vertex_take (12-10), as 2D's. Returns the
        // vertices added.
        const auto repair_s = [&]() {
            relabel();
            m_edge_split_mode = EdgeSplitMode::Midpoint;
            size_t added = 0;
            if (!is_simplicially_embedded()) {
                const size_t before = get_vertices().size();
                simplicial_embedding();
                added = get_vertices().size() - before;
            }
            if (m_offset_params.t_ops_sigma_layer) added += sigma_layer();
            relabel();
            return added;
        };
        const size_t repaired = repair_s();
        report(fmt::format("tops_r{}_1_repair", round), fmt::format("{} vertices added", repaired));

        // ---- t_split, length splits: the engine's pass (split_all_edges()) at the midpoint, as
        // 2D's.
        std::atomic<size_t> length_splits{0};
        {
            m_edge_split_mode = EdgeSplitMode::Midpoint;
            const size_t before = get_vertices().size();
            split_all_edges();
            length_splits = get_vertices().size() - before;
            relabel();
        }
        report(
            fmt::format("tops_r{}_2_length_split", round),
            fmt::format("{} splits", length_splits.load()));

        // ---- t_split, split, as 2D's: releases, then over every edge from S to x, t = 1 if x may
        // enter, else 0 < t < 1 where the edge crosses the level set; again until a pass keeps
        // none. 3D also refuses a step that leaves S not full (t_ops_full_at()).
        std::atomic<size_t> candidates{0}, lowered{0}, splits{0}, joins{0}, refused_s{0},
            refused_split{0}, refused_into_x{0}, refused_not_full{0}, refused_full{0}, released{0},
            refused_release{0}, release_splits{0}, join_step_not_full{0}, hint_fail{0},
            hint_fail_pc_yes{0};
        // The direct flip check against the per-corner chain (flip_direct() below), per x handed
        // to join_chain(), as 2D's: both yes, both no, per corner yes / direct no, per corner no /
        // direct yes, not covered.
        std::array<std::atomic<size_t>, 5> flip_cmp{};
        // The same with Rule B's clause at x off T added to the direct check (FlipCheck::t),
        // LOG-ONLY (12-08).
        std::array<std::atomic<size_t>, 5> flip_cmp_t{};
        // LOG-ONLY (12-08 night), as 2D's, each against the per-corner chain (both yes, both no,
        // per corner yes / check no, per corner no / check yes), L on the domain wall left out
        // (wall_out; Uday 12-08: wall cases set aside): x off T, the direct check with H_int and
        // Rule B's clause (cmp_off_b); x on T, Rule A (cmp_ra) and Rule B (cmp_rb), each with
        // (a), (b) and H_int; and x on T, (a), (b) and H_int alone (cmp_on_c), the check with no
        // term on T, which is what is left when the band may touch every other region
        // (EXPERIMENTAL_t_ops_allow_contact).
        std::array<std::atomic<size_t>, 4> cmp_off_b{}, cmp_ra{}, cmp_rb{}, cmp_on_c{};
        // LOG-ONLY (12-09), as 2D's: T only the tracked sets the band may not touch (every tag
        // but those EXPERIMENTAL_t_ops_allow_contact pairs with an output tag of the band): x off
        // such a T, (a), (b), H_int and Rule B's clause on them (cmp_ca_off); x on one, Rule B
        // (cmp_ca_on).
        std::array<std::atomic<size_t>, 4> cmp_ca_off{}, cmp_ca_on{};
        std::atomic<size_t> ca_logged{0};
        std::atomic<size_t> wall_out{0};
        // EXPERIMENTAL_t_ops_direct_join (12-09): t = 1's the contact-aware check decided
        // (dj_decided); of them entered (dj_entered); entered, but S not full at x after the
        // relabel, so undone ((b') says never: dj_not_full); and t = 1's left to per corner, where
        // the check does not decide (dj_per_corner).
        std::atomic<size_t> dj_decided{0}, dj_entered{0}, dj_not_full{0}, dj_per_corner{0};
        // Its second part, the 0 < t < 1 splits (split_take_direct()): the same four counts.
        std::atomic<size_t> ds_decided{0}, ds_entered{0}, ds_not_full{0}, ds_link{0};
        size_t join_passes = 0;
        TakeCounts take_total; // EXPERIMENTAL_t_ops_vertex_take, this round's
        size_t take_repaired = 0; // and its repair's vertices, at the end of the growth step
        {
            const auto collapse = [&](const size_t a, const size_t b) {
                std::vector<Tuple> made;
                if (!collapse_edge(edge_from(a, b), made)) {
                    log_and_throw_error("t_split: the collapse {} -> {} failed", a, b);
                }
            };
            // The split of (s, x) at w = s + t (x - s), the cells' labels and tags carried, as
            // 2D's. Returns w.
            const auto split_at = [&](const size_t s, const size_t x, const double t) {
                const Tuple e = edge_from(s, x);
                if (NUM_THREADS == 0) reserve_free_slots(cell_slot_bound(e), 1);
                m_t_split.local().from = s;
                m_t_split.local().fraction = Rational(t);
                m_t_split.local().new_vertex = size_t(-1);
                std::vector<Tuple> made;
                if (!split_edge(e, made) || m_t_split.local().new_vertex == size_t(-1)) {
                    log_and_throw_error("t_split: the split of edge ({}, {}) failed", s, x);
                }
                return m_t_split.local().new_vertex;
            };
            // The step, as 2D's: split (s, x) at w, the band takes each cell (s, a, b, w) whose
            // face (s, a, b) is on the front; kept if it took a cell, the link condition allows
            // w -> s, and S stays full at w (3D, t_ops_full_at()), else undone. Returns w, or
            // size_t(-1) if undone.
            const auto split_take = [&](const size_t s, const size_t x, const double t) {
                const size_t w = split_at(s, x, t);
                bool took = false;
                for (const size_t tid : get_one_ring_tids_for_vertex(w)) {
                    const auto vs = oriented_tet_vids(tid);
                    if (std::find(vs.begin(), vs.end(), s) == vs.end()) continue;
                    if (front_opposite(tid, w)) {
                        add_band(tid);
                        took = true;
                    }
                }
                if (m_t_ops_join.local() && !took)
                    join_trace.local() += fmt::format(" s {}: none", s);
                if (took && !link_ok(edge_from(w, s))) {
                    ++refused_s;
                    took = false;
                    if (m_t_ops_join.local()) {
                        const auto& f = link_fail.local();
                        join_trace.local() += fmt::format(
                            " s {}: no at s (set {}, orders edge {} w {} s {})",
                            s,
                            f[0],
                            f[1],
                            f[2],
                            f[3]);
                    }
                }
                // Inside a whole join (m_t_ops_join) S may be not full at w for a while: w then
                // goes into x (the end check, t_ops_full_at(x), reads what it leaves) or back into
                // s (the step undone). As 2D, which has no such refusal. MEASURED (12-08, port
                // of a6ec5701f8, 3D cube, round 1): with the refusal inside joins too, per corner
                // refused 16 of 23 x the direct check allowed, every one outcome 2.
                if (took && !t_ops_full_at(w)) {
                    if (m_t_ops_join.local()) {
                        ++join_step_not_full;
                    } else {
                        ++refused_full;
                        took = false;
                    }
                }
                if (!took) {
                    collapse(w, s);
                    return size_t(-1);
                }
                return w;
            };
            const auto corners = [&](const size_t tid) {
                std::array<size_t, 4> k = oriented_tet_vids(tid);
                std::sort(k.begin(), k.end());
                return k;
            };
            // x joins whole one corner at a time, all or nothing, as 2D's join_chain(), which says
            // why each part is there. For each neighbour s of x on S, in id order, while a cell
            // (s, x, a, b) off S has its face (s, a, b), opposite x, on the front: the step at s
            // (split_take(s, x, 1/2)), then at once the collapse of its split point into x if the
            // link condition allows it, else back into s; sweeps repeat until one keeps no step. A
            // refused step skips that corner. The end check: x whole (no cell of x off S has its
            // face opposite x on the front) and S full at x (t_ops_full_at()). 0 if both hold; 1 if
            // no step was kept; 2 if one was but x is not whole; 3 if whole but S not full at x; on
            // 1-3 x's cells get back their labels and tags. The outcome is read before that undo,
            // which leaves x off S either way. The cells at x end as they began, by their corners:
            // each step's collapse undoes its own split, so the mesh's own link condition always
            // holds there and only the tracked structures decide (MEASURED with every split first,
            // 3D sphere overlay r10 cube, round 1: 14 of 15 joins kept out of x were refused by the
            // mesh alone). Before (12-06): every step first, then the split points into x, newest
            // first, with the steps ordered so that the front faces opposite x with a corner among
            // the neighbours collapsed so far formed a disk (part_is_disk(), 3D's twin of 2D's
            // arc). That order served only the steps-first sequence; here the link condition alone
            // decides which corner goes next, so it is gone, as in 2D.
            const auto join_chain = [&](const size_t x) {
                std::map<std::array<size_t, 4>, std::pair<int, CellTag>> was;
                std::set<size_t> nbrs;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    was[corners(tid)] = {m_tet_attribute[tid].label, m_tet_attribute[tid].tag};
                    for (const size_t v : oriented_tet_vids(tid)) {
                        if (v != x && onS(v)) nbrs.insert(v);
                    }
                }
                m_t_ops_join.local() = 1;
                join_trace.local().clear();
                for (bool progress = true; progress;) {
                    progress = false;
                    for (const size_t s : nbrs) {
                        // split_take() counts a cell already in the band as taken (front_opposite()
                        // reads the cell across, not the cell itself), so a corner is stepped only
                        // while it has a cell to take. As 2D's, which measured the endless re-take.
                        bool open = false;
                        for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                            if (m_tet_attribute[tid].label != 0) continue;
                            const auto vs = oriented_tet_vids(tid);
                            if (std::find(vs.begin(), vs.end(), s) == vs.end()) continue;
                            if (front_opposite(tid, x)) open = true;
                        }
                        if (!open) continue;
                        const size_t w = split_take(s, x, 0.5);
                        if (w == size_t(-1)) continue;
                        if (link_ok(edge_from(w, x))) {
                            collapse(w, x);
                            progress = true;
                            join_trace.local() += fmt::format(" s {}: into x", s);
                        } else {
                            collapse(w, s);
                            const auto& f = link_fail.local();
                            join_trace.local() += fmt::format(
                                " s {}: no into x (set {}, orders edge {} w {} x {})",
                                s,
                                f[0],
                                f[1],
                                f[2],
                                f[3]);
                        }
                    }
                }
                m_t_ops_join.local() = 0;
                bool whole = true;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    if (m_tet_attribute[tid].label == 0 && front_opposite(tid, x)) whole = false;
                }
                const bool kept = onS(x); // x is off S on entry (pass(), release()): a step went in
                const bool not_full = whole && kept && !t_ops_full_at(x);
                if (not_full) whole = false;
                if (!whole) {
                    for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                        const auto it = was.find(corners(tid));
                        if (it == was.end()) {
                            log_and_throw_error("t_split: undoing the join of {}: a new cell", x);
                        }
                        m_tet_attribute[tid].label = it->second.first;
                        m_tet_attribute[tid].tag = it->second.second;
                        track_cell(tid);
                    }
                }
                if (not_full) return 3;
                if (!kept) return 1;
                return whole ? 0 : 2;
            };
            // EXPERIMENTAL_t_ops_direct_join (12-09, Uday: try the direct check once): x enters by
            // relabelling. Per corner's steps leave the cells at x as they were, by their corners
            // (each step's collapse undoes its own split), and change one thing: each cell (x, f)
            // off S whose face f opposite x is on the front goes to the band (add_band(), in
            // split_take()). Relabelling those cells is that end state without the steps. Which
            // cells they are does not change as they are relabelled: the cell across f does not
            // contain x. Of the end check, x whole holds by construction; S full at x is (b'),
            // checked here too, the relabel undone if it fails. 0 entered, 1 nothing to take, 3 S
            // not full at x, as join_chain().
            const auto direct_join = [&](const size_t x) {
                std::vector<std::pair<size_t, std::pair<int, CellTag>>> was;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    if (m_tet_attribute[tid].label == 0 && front_opposite(tid, x)) {
                        was.push_back(
                            {tid, {m_tet_attribute[tid].label, m_tet_attribute[tid].tag}});
                    }
                }
                for (const auto& [tid, lt] : was) add_band(tid);
                if (!was.empty() && t_ops_full_at(x)) return 0;
                for (const auto& [tid, lt] : was) {
                    m_tet_attribute[tid].label = lt.first;
                    m_tet_attribute[tid].tag = lt.second;
                    track_cell(tid);
                }
                return was.empty() ? 1 : 3;
            };
            // The direct flip check, LOG-ONLY, as 2D's flip_direct(), which says what it is for: it
            // decides nothing; pass() compares it with join_chain() at every x handed to it. On x's
            // link, a sphere: L = the triangles of Lk(x) in S (exactly the front faces opposite x,
            // x being off S); (a) L is one disk (is_disk(), and not empty: 2D's path of at least
            // one edge); (b) nothing loose: Lk(x) n S = L, every vertex of Lk(x) on S a vertex of L
            // and every edge of Lk(x) in S an edge of L (2D's (b) has the vertices alone, the
            // edges of its link cycle being L's kind). Covered: x off S, not frozen (the domain
            // wall's), on no tracked face and no tagged edge; else not covered.
            struct FlipCheck
            {
                bool covered = false, a = false, b = false, h = false, t = false;
                // LOG-ONLY (12-08 night), as 2D's: w, no vertex of L on the domain wall; at x on
                // T (on_t: x off S, not on the wall, on no tagged edge, T a surface through x:
                // its faces at x give x's link one cycle), ra, Rule A (a = the cycle's part on S
                // is one path of at least one edge) and rb, Rule B (Rule A, T n L = a, a meets
                // L's boundary in a's two ends alone, every vertex of a interior to T).
                bool w = false, on_t = false, ra = false, rb = false;
                size_t nv = 0, ne = 0, nt = 0; // L's vertices, edges, triangles
                std::vector<size_t> loose_v;
                std::vector<std::string> loose_e;
            };
            // strict (LOG-ONLY, 12-09): T only the tracked sets the band may not touch
            // (contact_tags, at the round's scope).
            const auto flip_direct = [&](const size_t x, const bool strict) {
                FlipCheck c;
                if (onS(x) || frozen(x) || (m_track_feature_edges && vertex_has_tagged_edge(x)))
                    return c;
                bool x_on_T = vertex_has_tracked_face(x); // strict: set below
                std::vector<std::array<size_t, 3>> L;
                std::set<size_t> link_v, LV;
                std::set<std::array<size_t, 2>> link_e, LE;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    std::array<size_t, 3> f{};
                    size_t k = 0;
                    for (const size_t v : oriented_tet_vids(tid)) {
                        if (v != x) f[k++] = v;
                    }
                    std::sort(f.begin(), f.end());
                    const bool in_L = front_opposite(tid, x);
                    if (in_L) L.push_back(f);
                    for (const size_t v : f) {
                        link_v.insert(v);
                        if (in_L) LV.insert(v);
                    }
                    for (const auto& e :
                         {std::array<size_t, 2>{{f[0], f[1]}},
                          std::array<size_t, 2>{{f[0], f[2]}},
                          std::array<size_t, 2>{{f[1], f[2]}}}) {
                        link_e.insert(e);
                        if (in_L) LE.insert(e);
                    }
                }
                c.nv = LV.size();
                c.ne = LE.size();
                c.nt = L.size();
                for (const size_t v : link_v) {
                    if (onS(v) && !LV.count(v)) c.loose_v.push_back(v);
                }
                for (const auto& e : link_e) {
                    if (LE.count(e)) continue;
                    for (const size_t t : get_incident_tids_for_edge(e[0], e[1])) {
                        if (m_tet_attribute[t].label == 0) continue;
                        c.loose_e.push_back(fmt::format("{}-{}", e[0], e[1]));
                        break;
                    }
                }
                c.a = !L.empty() && is_disk(L);
                c.b = c.loose_v.empty() && c.loose_e.empty();
                // H_int (12-08, LOG-ONLY; offset-runs/loop_v01_cpp_2026-12-06/flip_proof_draft.md,
                // checked independently in flip_proof_check.md): at every simplex of L off L's
                // boundary (a vertex or an edge of L in two of L's triangles), every vertex of its
                // link but x is on S. The draft shows (a) + (b) do not keep S's topology without
                // it: S touching itself at an interior vertex of L.
                std::map<std::array<size_t, 2>, int> in_tris; // edge of L -> its triangles in L
                for (const auto& f : L) {
                    ++in_tris[{{f[0], f[1]}}];
                    ++in_tris[{{f[0], f[2]}}];
                    ++in_tris[{{f[1], f[2]}}];
                }
                std::set<size_t> on_boundary;
                for (const auto& [e, n] : in_tris) {
                    if (n == 1) on_boundary.insert(e.begin(), e.end());
                }
                const auto all_on_S =
                    [&](const std::vector<size_t>& tids, const size_t a, const size_t b) {
                        for (const size_t t : tids) {
                            for (const size_t u : oriented_tet_vids(t)) {
                                if (u != a && u != b && u != x && !onS(u)) return false;
                            }
                        }
                        return true;
                    };
                c.h = true;
                for (const size_t v : LV) {
                    if (!on_boundary.count(v) && !all_on_S(get_one_ring_tids_for_vertex(v), v, v))
                        c.h = false;
                }
                for (const auto& [e, n] : in_tris) {
                    if (n == 2 && !all_on_S(get_incident_tids_for_edge(e[0], e[1]), e[0], e[1]))
                        c.h = false;
                }
                // Rule B at x off T (12-08, LOG-ONLY; flip_proof_draft.md, Proposition 4): no
                // simplex of L off L's boundary lies on a tracked set other than the front. Off
                // it, the flip keeps every T n S, but takes such a simplex off T n R and T n front.
                // A face is on such a set if its two cells' tags differ in more than the band's
                // output tags and ambient, or it carries tags of its own; a vertex or an edge if a
                // face through it is (a vertex also if it has a tagged edge): face_on_T(), at the
                // round's scope.
                if (strict) {
                    x_on_T = false;
                    for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                        for (int j = 0; j < 4; ++j) {
                            const auto vs = get_face_vids(tuple_from_face(tid, j));
                            if ((vs[0] == x || vs[1] == x || vs[2] == x) &&
                                face_on_T(tid, j, strict))
                                x_on_T = true;
                        }
                    }
                }
                c.covered = !x_on_T;
                const auto through_on_T =
                    [&](const std::vector<size_t>& tids, const size_t a, const size_t b) {
                        for (const size_t t : tids) {
                            for (int j = 0; j < 4; ++j) {
                                const auto vs = get_face_vids(tuple_from_face(t, j));
                                const bool ha = vs[0] == a || vs[1] == a || vs[2] == a;
                                const bool hb = vs[0] == b || vs[1] == b || vs[2] == b;
                                if (ha && hb && face_on_T(t, j, strict)) return true;
                            }
                        }
                        return false;
                    };
                c.t = true;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    if (!front_opposite(tid, x)) continue;
                    for (int j = 0; j < 4; ++j) {
                        const auto vs = get_face_vids(tuple_from_face(tid, j));
                        if (vs[0] != x && vs[1] != x && vs[2] != x && face_on_T(tid, j, strict))
                            c.t = false;
                    }
                }
                for (const size_t v : LV) {
                    if (on_boundary.count(v)) continue;
                    if (through_on_T(get_one_ring_tids_for_vertex(v), v, v) ||
                        (m_track_feature_edges && vertex_has_tagged_edge(v)))
                        c.t = false;
                }
                for (const auto& [e, n] : in_tris) {
                    if (n == 2 && through_on_T(get_incident_tids_for_edge(e[0], e[1]), e[0], e[1]))
                        c.t = false;
                }
                c.w = true;
                for (const size_t v : LV) {
                    if (frozen(v)) c.w = false;
                }
                if (!x_on_T) return c;
                // lk_T (lkT()) and one_piece(), at the round's scope.
                const std::set<std::array<size_t, 2>> cyc = lkT(x, strict);
                if (!one_piece(cyc, true) || cyc.size() < 3) return c; // out of scope
                c.on_t = true;
                std::set<std::array<size_t, 2>> aE;
                std::set<size_t> aV;
                for (const auto& e : cyc) {
                    if (onS(e[0])) aV.insert(e[0]);
                    if (onS(e[1])) aV.insert(e[1]);
                    if (onS(e[0]) && onS(e[1])) aE.insert(e);
                }
                // a one path of at least one edge, every vertex of a on an edge of a.
                std::set<size_t> aEV;
                for (const auto& e : aE) aEV.insert(e.begin(), e.end());
                c.ra = one_piece(aE, false) && aEV == aV;
                if (!c.ra) return c;
                bool ok = true;
                // T n L = a: no face of L on T, the edges of L on T exactly a's, the vertices
                // of L on T exactly a's.
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    if (!front_opposite(tid, x)) continue;
                    for (int j = 0; j < 4; ++j) {
                        const auto vs = get_face_vids(tuple_from_face(tid, j));
                        if (vs[0] != x && vs[1] != x && vs[2] != x && face_on_T(tid, j, strict))
                            ok = false;
                    }
                }
                std::set<std::array<size_t, 2>> LT_E;
                for (const auto& [e, n] : in_tris) {
                    if (through_on_T(get_incident_tids_for_edge(e[0], e[1]), e[0], e[1]))
                        LT_E.insert(e);
                }
                std::set<size_t> LT_V;
                for (const size_t v : LV) {
                    if (through_on_T(get_one_ring_tids_for_vertex(v), v, v)) LT_V.insert(v);
                }
                if (LT_E != aE || LT_V != aV) ok = false;
                // a n dL = da: a's edges inside L (in two of L's triangles), a's ends on dL,
                // a's other vertices off it.
                std::map<size_t, int> deg;
                for (const auto& e : aE) {
                    ++deg[e[0]];
                    ++deg[e[1]];
                    const auto it = in_tris.find(e);
                    if (it == in_tris.end() || it->second != 2) ok = false;
                }
                for (const auto& [v, d] : deg) {
                    if ((d == 1) != (on_boundary.count(v) > 0)) ok = false;
                }
                // Every vertex of a inside T (its own lk_T one cycle).
                for (const size_t v : aV) {
                    if (!one_piece(lkT(v, strict), true)) ok = false;
                }
                c.rb = ok;
                return c;
            };

            // The split point of (u, x), as 2D's: where main's sphere trace from u stops, as a
            // fraction of the edge from u; 0 if it has none.
            // trace_root(): the trace alone, from u towards x, at any d(x), as 2D's; trace_t()
            // asks it only for u more than tol inside and x more than tol beyond. The vertex take
            // reads trace_root() on every edge from s (12-10, DESIGN.md "Roots, not
            // inside/outside").
            const auto trace_t = [&](const size_t u, const size_t x) {
                if (!(delta - dist(u) > tol) || !(dist(x) - delta > tol)) return 0.;
                return trace_root(u, x);
            };
            // Whether the band can take a cell at (u, x): a cell at the edge whose face opposite x
            // is on the front.
            const auto takes = [&](const size_t u, const size_t x) {
                for (const size_t tid : get_incident_tids_for_edge(u, x)) {
                    if (front_opposite(tid, x)) return true;
                }
                return false;
            };

            // Release, as 2D's: x, on the front, off A, more than tol past the level set, leaves
            // S; x's whole t = 1 back must give exactly its band cells back. A cell leaving the
            // band drops the band's output tags and keeps every other tag it has (Uday, 12-08),
            // add_band()'s inverse.
            const auto remove_band = [&](const size_t tid) {
                m_tet_attribute[tid].label = 0;
                CellTag t = m_tet_attribute[tid].tag;
                for (const int64_t id : out_ids) t.erase(id);
                if (has_body(t)) {
                    t.erase(0);
                } else {
                    t.insert(0);
                }
                m_tet_attribute[tid].tag = t;
                track_cell(tid);
            };
            const auto release_wins = [&](const size_t x) {
                bool in = false, off = false;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    const int l = m_tet_attribute[tid].label;
                    if (l == 1) return false;
                    (l == 0 ? off : in) = true;
                }
                return in && off && dist(x) - delta > tol;
            };
            const auto release = [&](const size_t x) {
                std::map<std::array<size_t, 4>, std::pair<int, CellTag>> was;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    was[corners(tid)] = {m_tet_attribute[tid].label, m_tet_attribute[tid].tag};
                    if (m_tet_attribute[tid].label == 2) remove_band(tid);
                }
                bool back = join_chain(x) == 0;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    const auto it = was.find(corners(tid));
                    if (it == was.end()) {
                        log_and_throw_error("t_release: the t = 1 back of {} left a new cell", x);
                    }
                    back = back && m_tet_attribute[tid].label == it->second.first;
                }
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    const auto& [label, tags] = was.at(corners(tid));
                    m_tet_attribute[tid].label = label;
                    m_tet_attribute[tid].tag = tags;
                    track_cell(tid);
                    if (back && label == 2) remove_band(tid);
                }
                return back;
            };
            // One pass of releases, as 2D's: each x listed with an edge no other entry has.
            const auto release_pass = [&]() {
                std::vector<std::array<size_t, 2>> cand;
                std::set<uint64_t> keys;
                for (const Tuple& v : get_vertices()) {
                    const size_t x = v.vid(*this);
                    if (!release_wins(x)) continue;
                    size_t pick = size_t(-1), first = size_t(-1);
                    for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                        for (const size_t y : oriented_tet_vids(tid)) {
                            if (y == x) continue;
                            if (first == size_t(-1)) first = y;
                            if (pick == size_t(-1) && !keys.count(wmtk::edge_queue_key(x, y)))
                                pick = y;
                        }
                    }
                    if (pick == size_t(-1)) pick = first; // every edge taken: a later pass
                    keys.insert(wmtk::edge_queue_key(x, pick));
                    cand.push_back({{x, pick}});
                }
                const size_t before = released.load();
                run_each("t_release", 3, cand, [&](const size_t x, const size_t) {
                    if (!tuple_from_vertex(x).is_valid(*this) || !release_wins(x)) return false;
                    // Split, then release, as 2D's: each edge (u, x) with u more than tol inside
                    // split where d = delta first.
                    std::set<size_t> nbrs;
                    for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                        for (const size_t v : oriented_tet_vids(tid)) {
                            if (v != x) nbrs.insert(v);
                        }
                    }
                    for (const size_t u : nbrs) {
                        const double t = trace_t(u, x);
                        if (t > 0.) {
                            split_at(u, x, t);
                            ++release_splits;
                        }
                    }
                    if (release(x)) {
                        ++released;
                        untrack_covered(x);
                    } else {
                        ++refused_release;
                    }
                    return true; // split and collapsed either way
                });
                return released.load() - before;
            };

            // EXPERIMENTAL_t_ops_direct_join, its second part (12-09, Uday: "yes, let's try"): the
            // level-set split's take decided by the direct check at its split point. After
            // split_at(s, x, t) the split point w is off S, and its faces opposite it on the front
            // are exactly the faces (s, a, b) of the cells (s, w, a, b) whose face (s, a, b) is on
            // the front: a face opposite w through x is not on the front, x being off S. So
            // split_take()'s take is the t = 1 of w: where the contact-aware check at w decides,
            // it decides in place of the link condition on (w, s), and w enters by direct_join(w).
            // Elsewhere split_take(), the split undone first (its own undo, the collapse into s).
            const auto split_take_direct = [&](const size_t s, const size_t x, const double t) {
                if (!m_offset_params.t_ops_direct_join) return split_take(s, x, t);
                const size_t w = split_at(s, x, t);
                const FlipCheck fs = flip_direct(w, true);
                if (!((fs.covered || fs.on_t) && fs.w)) {
                    ++ds_link;
                    collapse(w, s);
                    return split_take(s, x, t);
                }
                ++ds_decided;
                if (!(fs.a && fs.b && fs.h && (fs.covered ? fs.t : fs.rb))) {
                    ++refused_s;
                    collapse(w, s);
                    return size_t(-1);
                }
                const int outcome = direct_join(w);
                if (outcome == 0) {
                    ++ds_entered;
                    return w;
                }
                if (outcome == 3) {
                    ++ds_not_full;
                    ++refused_full;
                }
                collapse(w, s);
                return size_t(-1);
            };

            // One pass over the edges (u, x) with u on S and x off it, as 2D's.
            const auto pass = [&](const bool split) {
                std::atomic<size_t> joined{0};
                std::vector<char> refused_x(vert_capacity(), 0);
                std::vector<std::array<size_t, 2>> cand;
                for (const Tuple& e : get_edges()) {
                    const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
                    const bool sa = onS(a), sb = onS(b);
                    if (sa != sb)
                        cand.push_back(
                            sa ? std::array<size_t, 2>{{a, b}} : std::array<size_t, 2>{{b, a}});
                }
                run_each(
                    split ? "t_split" : "t_join",
                    3,
                    cand,
                    [&](const size_t u, const size_t x) {
                        if (!edge_exists(u, x)) return false;
                        if (!onS(u) || onS(x)) return false;
                        if (!refused_x[x] && inside_or_on(x)) {
                            const FlipCheck fc = flip_direct(x, false); // before join_chain()
                            const FlipCheck fs = flip_direct(x, true); // LOG-ONLY, 12-09
                            // EXPERIMENTAL_t_ops_direct_join: where the contact-aware check
                            // decides (x off the tracked sets the band may not touch, or on one;
                            // L off the domain wall), its decision is the t = 1's, and x enters by
                            // direct_join(); elsewhere per corner. Where it decides, the
                            // comparisons below compare the check with its own decision.
                            const bool decides = m_offset_params.t_ops_direct_join &&
                                                 (fs.covered || fs.on_t) && fs.w;
                            int outcome;
                            if (decides) {
                                ++dj_decided;
                                const bool yes =
                                    fs.a && fs.b && fs.h && (fs.covered ? fs.t : fs.rb);
                                outcome = yes ? direct_join(x) : 1;
                                if (outcome == 0) ++dj_entered;
                                if (outcome == 3) ++dj_not_full;
                            } else {
                                if (m_offset_params.t_ops_direct_join) ++dj_per_corner;
                                outcome = join_chain(x);
                            }
                            const bool pc_ok = outcome == 0, direct_ok = fc.a && fc.b;
                            if (fc.covered && direct_ok && !fc.h) {
                                ++hint_fail;
                                if (pc_ok) ++hint_fail_pc_yes;
                                if (hint_logged++ < 20) {
                                    logger().info(
                                        "\t[t_ops] flip check H_int fails: x {} at ({:.6g}, "
                                        "{:.6g}, {:.6g}), round {}, pass {}: per corner outcome {}",
                                        x,
                                        P(x)[0],
                                        P(x)[1],
                                        P(x)[2],
                                        round,
                                        join_passes + 1,
                                        outcome);
                                }
                            }
                            ++flip_cmp
                                [!fc.covered          ? 4
                                 : pc_ok == direct_ok ? (pc_ok ? 0 : 1)
                                 : pc_ok              ? 2
                                                      : 3];
                            const bool direct_t = direct_ok && fc.t;
                            ++flip_cmp_t
                                [!fc.covered         ? 4
                                 : pc_ok == direct_t ? (pc_ok ? 0 : 1)
                                 : pc_ok             ? 2
                                                     : 3];
                            const auto tally = [&](std::array<std::atomic<size_t>, 4>& t,
                                                   const bool ok) {
                                ++t[pc_ok == ok ? (pc_ok ? 0 : 1) : pc_ok ? 2 : 3];
                            };
                            if ((fs.covered || fs.on_t) && fs.w) {
                                const bool ca = direct_ok && fs.h && (fs.covered ? fs.t : fs.rb);
                                tally(fs.covered ? cmp_ca_off : cmp_ca_on, ca);
                                if (pc_ok != ca && ca_logged++ < 30) {
                                    logger().info(
                                        "\t[t_ops] contact-aware flip check disagrees: x {} at "
                                        "({:.6g}, {:.6g}, {:.6g}), round {}, pass {}: per corner "
                                        "outcome {}, x on T {}, (a) {} (b) {} H_int {} clause {} "
                                        "Rule B {}",
                                        x,
                                        P(x)[0],
                                        P(x)[1],
                                        P(x)[2],
                                        round,
                                        join_passes + 1,
                                        outcome,
                                        fs.on_t,
                                        fs.a,
                                        fs.b,
                                        fs.h,
                                        fs.t,
                                        fs.rb);
                                }
                            }
                            if ((fc.covered || fc.on_t) && !fc.w) {
                                ++wall_out;
                            } else if (fc.covered) {
                                tally(cmp_off_b, direct_ok && fc.h && fc.t);
                            } else if (fc.on_t) {
                                tally(cmp_ra, direct_ok && fc.h && fc.ra);
                                tally(cmp_rb, direct_ok && fc.h && fc.rb);
                                tally(cmp_on_c, direct_ok && fc.h);
                                if (pc_ok != (direct_ok && fc.h && fc.rb) && rule_logged++ < 30) {
                                    logger().info(
                                        "\t[t_ops] flip check at x on T: x {} at ({:.6g}, "
                                        "{:.6g}, {:.6g}), round {}, pass {}: per corner outcome "
                                        "{}, (a) {} (b) {} H_int {} Rule A {} Rule B {}",
                                        x,
                                        P(x)[0],
                                        P(x)[1],
                                        P(x)[2],
                                        round,
                                        join_passes + 1,
                                        outcome,
                                        fc.a,
                                        fc.b,
                                        fc.h,
                                        fc.ra,
                                        fc.rb);
                                }
                            }
                            if (fc.covered && pc_ok != direct_ok && flip_logged++ < 50) {
                                logger().info(
                                    "\t[t_ops] flip check disagrees: x {} at ({:.6g}, {:.6g}, "
                                    "{:.6g}), round {}, pass {}: per corner outcome {}, direct (a) "
                                    "{} (b) {} H_int {} clause {}; L triangles {}, edges {}, "
                                    "vertices {}; "
                                    "loose vertices [{}], loose edges [{}]; steps:{}",
                                    x,
                                    P(x)[0],
                                    P(x)[1],
                                    P(x)[2],
                                    round,
                                    join_passes + 1,
                                    outcome,
                                    fc.a,
                                    fc.b,
                                    fc.h,
                                    fc.t,
                                    fc.nt,
                                    fc.ne,
                                    fc.nv,
                                    fmt::join(fc.loose_v, ", "),
                                    fmt::join(fc.loose_e, ", "),
                                    join_trace.local());
                            }
                            if (outcome == 0) {
                                untrack_covered(x);
                                ++joined;
                                return true;
                            }
                            refused_x[x] = 1;
                            ++(outcome == 3   ? refused_not_full
                               : outcome == 1 ? refused_split
                                              : refused_into_x);
                            return true; // split and undone
                        }
                        if (!split) return false;
                        if (!takes(u, x)) return false;
                        ++candidates;
                        const double t = trace_t(u, x);
                        if (!(t > 0.)) return false;
                        ++lowered;
                        const size_t w = split_take_direct(u, x, t);
                        if (w != size_t(-1)) {
                            untrack_covered(w);
                            ++splits;
                        }
                        return true;
                    });
                return joined.load();
            };

            // The take, as 2D's take_commit() (no edge split for a cell not taken): each edge
            // from s to a far end of a triangle taken with its root on the edge split there
            // (split_at(), labels and tags carried), then the cells (s, T) into the band
            // (add_band(): each keeps its tags and gains the band's output tags), each found by
            // its corners with each split far end replaced by its split point; then the front
            // fans of the far ends that joined unsplit, in the order take_plan() accepted them,
            // each cell added where its face opposite its far end is in S as it stands then
            // (front_opposite(); always, argued: a fan cell has no edge from s, so no split
            // touches it); then the region faces it covers untracked (untrack_covered() at s and
            // at each joined far end; their cells hold every cell taken). No check after it: the
            // rules decide before any split. LOG-ONLY, the rules' claims on the S the take
            // leaves, counted where not: s's link meets S in one disk and nothing else
            // (s_link(), as the rule at s reads it) or s is inside S; each joined far end's link,
            // and each split point's (3D's own rule, 3.), meets S in one disk and nothing else
            // (link_on()), and S is full there (t_ops_full_at()). took_by: per vertex the take
            // (its s) that put it on S this round, for the repair's log. Serially at any
            // num_threads: split_at() reserves storage at num_threads 0 alone, so here it is
            // reserved before each split at any other, as 2D's.
            std::vector<size_t> took_by;
            const auto take_commit = [&](const size_t s, const TakePlan& p, TakeCounts& c) {
                const std::vector<std::array<size_t, 3>>& L = p.k.L;
                std::set<size_t> TV; // the vertices of the triangles taken
                for (size_t i = 0; i < L.size(); ++i) {
                    if (p.taken[i]) TV.insert(L[i].begin(), L[i].end());
                }
                std::map<size_t, size_t> r; // a split far end -> its split point
                for (size_t j = 0; j < p.far_ends.size(); ++j) {
                    const size_t y = p.far_ends[j];
                    if (p.kind[j] != 1 || !TV.count(y)) continue;
                    if (NUM_THREADS != 0) reserve_free_slots(cell_slot_bound(edge_from(s, y)), 1);
                    r[y] = split_at(s, y, p.t[j]);
                    ++c.splits;
                    c.root_differs += dist(y) < delta; // y inside, which HEAD's rule joins
                }
                const auto R = [&](const size_t v) {
                    const auto it = r.find(v);
                    return it == r.end() ? v : it->second;
                };
                for (size_t i = 0; i < L.size(); ++i) {
                    if (!p.taken[i]) continue;
                    add_band(tuple_from_vids(s, R(L[i][0]), R(L[i][1]), R(L[i][2])).tid(*this));
                    ++c.cells;
                }
                for (const auto& [x, vs] : p.fan) {
                    const size_t tid =
                        tuple_from_vids(R(vs[0]), R(vs[1]), R(vs[2]), R(vs[3])).tid(*this);
                    if (m_tet_attribute[tid].label != 0) continue;
                    if (!front_opposite(tid, x)) {
                        ++c.fan_skipped;
                        continue;
                    }
                    add_band(tid);
                    ++c.fan_cells;
                }
                std::vector<size_t> joined;
                for (size_t j = 0; j < p.far_ends.size(); ++j) {
                    if (p.kind[j] == 0 && TV.count(p.far_ends[j])) joined.push_back(p.far_ends[j]);
                }
                untrack_covered(s);
                for (const size_t x : joined) untrack_covered(x);
                if (took_by.size() < vert_capacity()) took_by.resize(vert_capacity(), size_t(-1));
                took_by[s] = s;
                for (const size_t y : TV) {
                    if (p.at.count(y)) took_by[R(y)] = s;
                }
                const auto inS = [&](const size_t tid) { return m_tet_attribute[tid].label != 0; };
                const std::function<bool(size_t)> none = [](const size_t) { return false; };
                bool off = false;
                for (const size_t tid : get_one_ring_tids_for_vertex(s)) {
                    off = off || m_tet_attribute[tid].label == 0;
                }
                if (off) {
                    const SLink k = s_link(s);
                    if (!k.one_disk || k.off[0] + k.off[1] + k.off[2] > 0) ++c.after_not_one_disk;
                }
                // A far end inside S after the take (later fans closed its link) is valid: its
                // link is all on S, a sphere, not a disk (as 2D's, 12-10: counted apart).
                for (const size_t x : joined) {
                    bool inside = true;
                    for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                        inside = inside && inS(tid);
                    }
                    if (inside) {
                        ++c.after_x_inside;
                        continue;
                    }
                    if (!link_on(x, inS, s, none).one_disk || !t_ops_full_at(x)) {
                        ++c.after_x_not_full;
                    }
                }
                for (const auto& yw : r) {
                    if (!link_on(yw.second, inS, s, none).one_disk || !t_ops_full_at(yw.second)) {
                        ++c.after_w_not_full;
                    }
                }
            };
            // A vertex with a cell of S and one off it, the front's (as the exit test reads it).
            const auto front_vertex = [&](const size_t x) {
                bool in = false, out = false;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    (m_tet_attribute[tid].label != 0 ? in : out) = true;
                }
                return in && out;
            };
            // One pass of takes, as 2D's take_pass() ("The growth step", 2.): every front vertex
            // more than tol inside the level set at the pass's start, in id order, each at its
            // turn on the mesh as the ones before left it, and asked again then. Serially at any
            // num_threads (Uday 12-10; in parallel the lock would have to cover each far end's
            // star, DESIGN.md "Open"). take_why: how the take at each vertex ended in the pass,
            // for the count at the exit; kKept at a vertex the pass did not try. Each take that
            // takes nothing is logged with what refused it (DESIGN.md "Partial takes (3D)": log
            // every failure with the clause), capped.
            std::vector<int> take_why;
            const auto take_pass = [&]() {
                TakeCounts c;
                const auto inside = [&](const size_t x) {
                    return front_vertex(x) && delta - dist(x) > tol;
                };
                std::vector<size_t> cand;
                for (const Tuple& t : get_vertices()) {
                    if (inside(t.vid(*this))) cand.push_back(t.vid(*this));
                }
                take_why.assign(vert_capacity(), kKept);
                for (const size_t s : cand) {
                    if (!inside(s)) continue;
                    const TakePlan p = take_plan(s);
                    c.add(p.c);
                    int why = p.s_why;
                    if (why == kKept) {
                        const size_t k =
                            size_t(std::count(p.taken.begin(), p.taken.end(), char(1)));
                        if (k == 0) {
                            why = kBlocked;
                        } else {
                            take_commit(s, p, c);
                            why = k == p.taken.size() ? kWhole : kPartial;
                        }
                    }
                    ++c.n[why];
                    take_why[s] = why;
                    if (std::find(can_at_test.begin(), can_at_test.end(), P(s)) !=
                        can_at_test.end()) {
                        logger().info(
                            "\t[t_ops] round {} pass {} LOG-ONLY: s {} ({:.6g}, {:.6g}, {:.6g}), "
                            "which could "
                            "advance at the last test: {}",
                            round,
                            join_passes + 1,
                            s,
                            P(s)[0],
                            P(s)[1],
                            P(s)[2],
                            take_why_name[why]);
                    }
                    if (why < kWallAtS || take_logged++ >= 50) continue;
                    std::string ends;
                    for (size_t j = 0; j < p.why.size(); ++j) {
                        if (p.why[j] == kKept) continue;
                        ends += fmt::format(" {} ({})", p.far_ends[j], take_why_name[p.why[j]]);
                    }
                    logger().info(
                        "\t[t_ops] vertex take at s {} ({:.6g}, {:.6g}, {:.6g}), (d - delta) / "
                        "delta {:.3g}, round {}, pass {}: nothing taken, {}{}; far ends refused:{}",
                        s,
                        P(s)[0],
                        P(s)[1],
                        P(s)[2],
                        (dist(s) - delta) / delta,
                        round,
                        join_passes + 1,
                        take_why_name[why],
                        why == kOffD ? fmt::format(
                                           " ({} far ends on S, {} edges and {} triangles of L' "
                                           "in S)",
                                           p.c.off_d_vertices,
                                           p.c.off_d_edges,
                                           p.c.off_d_triangles)
                                     : std::string(),
                        ends.empty() ? " none" : ends);
                }
                return c;
            };
            const auto take_text = [&](const TakeCounts& c) {
                return fmt::format(
                    "vertex takes: {} whole, {} partial, {} nothing (s on the domain wall {}, s's "
                    "cells off S not one disk {}, S meets s's link off D_s {} ({} far ends on S, "
                    "{} edges and {} triangles of L' in S), s on a tracked set the band may not "
                    "touch which does not cross the front there {}, D_s with the cells taken not "
                    "one disk {}, every cell blocked {}); far ends refused: no root on the edge "
                    "{}, on the domain wall {}, on a tracked set the band may not touch with s off "
                    "it {}, x's link meets S' off one disk {}, a cell x would join in a weld "
                    "region {}, a tracked set the band may not touch on x's disk {}, sigma with "
                    "some of its cells taken and some not {}, the split point's link meets S' off "
                    "one disk {}, past the layer of Σ, s off Σ {}; cells left out by row s {}; "
                    "walks made again with the take made "
                    "{}; {} splits, {} cells taken at s and {} in the front fans of far ends that "
                    "joined; {} of the splits at a far end inside the level set, which HEAD's "
                    "rule (d at the far end alone) joins unsplit; LOG-ONLY, takes after which s's "
                    "link does not meet S in one disk, s not inside S: {}; far ends joined whose "
                    "link does not meet S in one disk, or where S is not full: {} (and {} inside "
                    "S, valid); split points whose link does not meet S in one disk, or where S is "
                    "not full: {}; fan cells whose face opposite their far end is off S at the "
                    "commit: {}",
                    c.n[kWhole],
                    c.n[kPartial],
                    c.n[kWallAtS] + c.n[kNotOneDisk] + c.n[kOffD] + c.n[kSigmaAtS] + c.n[kNotDisk] +
                        c.n[kBlocked],
                    c.n[kWallAtS],
                    c.n[kNotOneDisk],
                    c.n[kOffD],
                    c.off_d_vertices,
                    c.off_d_edges,
                    c.off_d_triangles,
                    c.n[kSigmaAtS],
                    c.n[kNotDisk],
                    c.n[kBlocked],
                    c.n[kNoRoot],
                    c.n[kWall],
                    c.n[kOnSigma],
                    c.n[kXNotOneDisk],
                    c.n[kXWeld],
                    c.n[kXOnT],
                    c.n[kSigmaOneSide],
                    c.n[kWNotOneDisk],
                    c.n[kPastLayer],
                    c.row_s,
                    c.resettled,
                    c.splits,
                    c.cells,
                    c.fan_cells,
                    c.root_differs,
                    c.after_not_one_disk,
                    c.after_x_not_full,
                    c.after_x_inside,
                    c.after_w_not_full,
                    c.fan_skipped);
            };
            // Step 3, as 2D's: releases, then one pass, again until a pass keeps none.
            m_edge_split_mode = EdgeSplitMode::TSplit;
            refused_s = refused_split = refused_into_x = refused_full = 0; // over every pass
            refused_not_full = join_step_not_full = hint_fail = hint_fail_pc_yes = 0;
            for (size_t kept = 1; kept > 0;) {
                // EXPERIMENTAL_t_ops_repair_each_pass (12-10): a repair before the first pass and
                // after every pass that advanced, as 2D's.
                if (m_offset_params.t_ops_repair_each_pass) {
                    const size_t added = repair_s();
                    m_edge_split_mode = EdgeSplitMode::TSplit;
                    if (added > 0) {
                        report(
                            fmt::format("tops_r{}_3_take_repair{}", round, join_passes + 1),
                            fmt::format("{} vertices added", added));
                    }
                }
                const size_t r = release_pass(); // the inverse case first, its edges split next
                // EXPERIMENTAL_t_ops_vertex_take: the takes in place of pass(), again until a pass
                // makes no release and no take ("The growth step"), as 2D's.
                if (m_offset_params.t_ops_vertex_take) {
                    const TakeCounts c = take_pass();
                    take_total.add(c);
                    ++join_passes;
                    kept = r + c.n[kWhole] + c.n[kPartial];
                    if (kept > 0) {
                        report(
                            fmt::format("tops_r{}_3_take_pass{}", round, join_passes),
                            fmt::format("{} releases; {}", r, take_text(c)));
                    }
                    continue;
                }
                const size_t before = splits.load();
                std::array<size_t, 5> cmp_before;
                for (size_t i = 0; i < 5; ++i) cmp_before[i] = flip_cmp[i].load();
                const size_t j = pass(true);
                joins += j;
                ++join_passes;
                kept = r + j + (splits.load() - before);
                if (kept > 0) {
                    report(
                        fmt::format("tops_r{}_3_split_pass{}", round, join_passes),
                        fmt::format(
                            "{} releases, {} t = 1 (x entered), {} splits; flip check (per "
                            "corner / direct): {} both yes, {} both no, {} yes / no, {} no / "
                            "yes, {} not covered",
                            r,
                            j,
                            splits.load() - before,
                            flip_cmp[0].load() - cmp_before[0],
                            flip_cmp[1].load() - cmp_before[1],
                            flip_cmp[2].load() - cmp_before[2],
                            flip_cmp[3].load() - cmp_before[3],
                            flip_cmp[4].load() - cmp_before[4]));
                }
            }
            m_edge_split_mode = EdgeSplitMode::Midpoint;
            // EXPERIMENTAL_t_ops_vertex_take, at the exit ("The growth step", 3.), as 2D's: each
            // front vertex off the level set, by how its take in the last pass ended, which holds
            // for the mesh as it is (that pass changed nothing): cannot advance, by why; more than
            // tol past the level set (no take; its release refused); other (inside, not tried: a
            // defect). The round's converged test reads the takes again, on the mesh the round
            // leaves. Then step 1's repair (repair_s()), with S's fullness (not_full()) before it
            // and, in report(), after it. The takes keep S full (the front fans, the split points'
            // rule), so it should add nothing: each simplex it would split is logged with its
            // vertices (the first 20), a case the rules miss.
            if (m_offset_params.t_ops_vertex_take) {
                std::array<size_t, kTakeWhyCount> stuck{};
                size_t past = 0, other = 0;
                for (const Tuple& t : get_vertices()) {
                    const size_t x = t.vid(*this);
                    if (!front_vertex(x) || on_level_set(x)) continue;
                    if (dist(x) > delta) {
                        ++past;
                        continue;
                    }
                    const int why = x < take_why.size() ? take_why[x] : int(kKept);
                    if (why >= kWallAtS) {
                        ++stuck[why];
                    } else {
                        ++other;
                    }
                }
                logger().info(
                    "\t[t_ops] round {} vertex take: {}; at the exit, front vertices off the level "
                    "set: {} cannot advance (s on the domain wall {}, s's cells off S not one disk "
                    "{}, S meets s's link off D_s {}, s on a tracked set the band may not touch "
                    "which does not cross the front there {}, D_s with the cells taken not one "
                    "disk {}, every cell blocked {}), {} more than tol past it, {} other",
                    round,
                    take_text(take_total),
                    stuck[kWallAtS] + stuck[kNotOneDisk] + stuck[kOffD] + stuck[kSigmaAtS] +
                        stuck[kNotDisk] + stuck[kBlocked],
                    stuck[kWallAtS],
                    stuck[kNotOneDisk],
                    stuck[kOffD],
                    stuck[kSigmaAtS],
                    stuck[kNotDisk],
                    stuck[kBlocked],
                    past,
                    other);
                std::vector<std::vector<size_t>> gaps;
                const std::string before = not_full(&gaps);
                const auto end_text = [&](const size_t y) {
                    const size_t t = y < took_by.size() ? took_by[y] : size_t(-1);
                    return fmt::format(
                        "{} ((d - delta) / delta {:.3g}, {})",
                        y,
                        (dist(y) - delta) / delta,
                        t == size_t(-1) ? std::string("on S before this round's takes")
                                        : fmt::format("put on S by the take at {}", t));
                };
                for (size_t i = 0; i < gaps.size() && i < 20; ++i) {
                    std::vector<std::string> ends;
                    for (const size_t y : gaps[i]) ends.push_back(end_text(y));
                    logger().info(
                        "\t[t_ops] round {} vertex take, before the repair: {} {} has all its "
                        "vertices on S and is not in S",
                        round,
                        gaps[i].size() == 2   ? "edge"
                        : gaps[i].size() == 3 ? "face"
                                              : "cell",
                        fmt::join(ends, " - "));
                }
                take_repaired = repair_s();
                report(
                    fmt::format("tops_r{}_3_take_repair", round),
                    fmt::format("before it, {}; {} vertices added", before, take_repaired));
            }
        }
        report(
            fmt::format("tops_r{}_3_split", round),
            fmt::format(
                "{} releases ({} edges split first), {} refused; {} passes; t = 1 by the chain: "
                "{} x entered, {} undone at a split, {} for a split point kept out of x, {} for S "
                "not full at x; then {} edges where the band can take a cell, {} with u more than "
                "tol inside and x more than tol beyond: {} splits; {} splits (t = 1's or these) "
                "refused at s by the link condition, {} for S not full at the split point; flip "
                "check (per corner / direct): {} both yes, {} both no, {} yes / no, {} no / yes, "
                "{} not covered; direct yes but H_int fails {} (per corner yes {}); {} steps of a "
                "join left S not full at the split point (left to the end check); with Rule B's "
                "clause at x off T (per corner / direct and clause): {} both yes, {} both no, {} "
                "yes / no, {} no / yes; L off the wall: x off T, direct + H_int + clause: {} {} "
                "{} {}; x on T, Rule A: {} {} {} {}, Rule B: {} {} {} {} (both yes, both no, per "
                "corner yes / check no, per corner no / check yes); x on T, (a) + (b) + H_int "
                "alone: {} {} {} {}; {} with L on the wall left out; T only where the band may "
                "not touch (L off the wall): x off T, + clause: {} {} {} {}, x on T, Rule B: {} "
                "{} {} {}",
                released.load(),
                release_splits.load(),
                refused_release.load(),
                join_passes,
                joins.load(),
                refused_split.load(),
                refused_into_x.load(),
                refused_not_full.load(),
                candidates.load(),
                lowered.load(),
                splits.load(),
                refused_s.load(),
                refused_full.load(),
                flip_cmp[0].load(),
                flip_cmp[1].load(),
                flip_cmp[2].load(),
                flip_cmp[3].load(),
                flip_cmp[4].load(),
                hint_fail.load(),
                hint_fail_pc_yes.load(),
                join_step_not_full.load(),
                flip_cmp_t[0].load(),
                flip_cmp_t[1].load(),
                flip_cmp_t[2].load(),
                flip_cmp_t[3].load(),
                cmp_off_b[0].load(),
                cmp_off_b[1].load(),
                cmp_off_b[2].load(),
                cmp_off_b[3].load(),
                cmp_ra[0].load(),
                cmp_ra[1].load(),
                cmp_ra[2].load(),
                cmp_ra[3].load(),
                cmp_rb[0].load(),
                cmp_rb[1].load(),
                cmp_rb[2].load(),
                cmp_rb[3].load(),
                cmp_on_c[0].load(),
                cmp_on_c[1].load(),
                cmp_on_c[2].load(),
                cmp_on_c[3].load(),
                wall_out.load(),
                cmp_ca_off[0].load(),
                cmp_ca_off[1].load(),
                cmp_ca_off[2].load(),
                cmp_ca_off[3].load(),
                cmp_ca_on[0].load(),
                cmp_ca_on[1].load(),
                cmp_ca_on[2].load(),
                cmp_ca_on[3].load()));
        if (m_offset_params.t_ops_direct_join) {
            logger().info(
                "\t[t_ops] round {} direct join (EXPERIMENTAL_t_ops_direct_join): {} t = 1's "
                "decided by the contact-aware check, {} entered, {} undone for S not full at x; "
                "{} left to per corner; 0 < t < 1 splits: {} takes decided by the check at the "
                "split point, {} entered, {} undone for S not full there; {} left to the link "
                "condition",
                round,
                dj_decided.load(),
                dj_entered.load(),
                dj_not_full.load(),
                dj_per_corner.load(),
                ds_decided.load(),
                ds_entered.load(),
                ds_not_full.load(),
                ds_link.load());
        }

        // ---- t_collapse, length collapses, as 2D's: main's gate, the max-AMIPS rule (on the
        // engine's cell quality, get_quality(), MAX_ENERGY flat or inverted), shortest first,
        // never a frozen a (the domain wall's), the front rule, S kept full (keeps_full(), 3D),
        // the link condition, every tracked face it leaves inside its envelope (m_t_ops_hold) and
        // no inversion (invariants()).
        std::atomic<size_t> length_collapses{0}, refused_keep_full{0}, refused_quality{0},
            refused_engine{0}, refused_front{0};
        {
            mark_cannot_advance();
            std::vector<std::pair<double, std::array<size_t, 2>>> short_edges;
            for (const Tuple& e : get_edges()) {
                const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
                const double sr = 0.5 * (m_vertex_attribute[a].m_sizing_scalar +
                                         m_vertex_attribute[b].m_sizing_scalar);
                const double l2 = (P(a) - P(b)).squaredNorm();
                if (l2 < m_params.collapsing_l2 * sr * sr) short_edges.push_back({l2, {{a, b}}});
            }
            std::sort(short_edges.begin(), short_edges.end());
            std::vector<std::array<size_t, 2>> list;
            for (const auto& [l2, ab] : short_edges) list.push_back(ab);
            // Serial: the orders the link condition reads are kept from one collapse to the next
            // (m_t_ops_keep_orders), and each collapse clears them at the vertices whose star it
            // changes, a's one-ring (b's included): no other vertex has a cell with a in it. Per
            // thread, so not with threads, where another thread's collapse would leave them stale.
            const bool keep_orders = NUM_THREADS == 0;
            m_t_ops_order_cache.local().clear();
            m_t_ops_keep_orders.local() = keep_orders;
            run_each("t_length_collapse", 2, list, [&](const size_t a0, const size_t b0) {
                for (int dir = 0; dir < 2; ++dir) {
                    const size_t a = dir == 0 ? a0 : b0, b = dir == 0 ? b0 : a0;
                    if (!edge_exists(a, b)) return false;
                    if (frozen(a)) continue;
                    // The front rule, as 2D's.
                    {
                        bool in_before = false, out_before = false, in_after = false,
                             out_after = false;
                        for (const size_t tid : get_one_ring_tids_for_vertex(b)) {
                            const bool s_cell = m_tet_attribute[tid].label != 0;
                            (s_cell ? in_before : out_before) = true;
                            const auto vs = oriented_tet_vids(tid);
                            if (std::find(vs.begin(), vs.end(), a) != vs.end()) continue;
                            (s_cell ? in_after : out_after) = true;
                        }
                        for (const size_t tid : get_one_ring_tids_for_vertex(a)) {
                            const auto vs = oriented_tet_vids(tid);
                            if (std::find(vs.begin(), vs.end(), b) != vs.end()) continue;
                            (m_tet_attribute[tid].label != 0 ? in_after : out_after) = true;
                        }
                        const bool front_before = in_before && out_before,
                                   front_after = in_after && out_after;
                        if (front_after && !front_before && !on_level_set(b)) continue;
                    }
                    // EXPERIMENTAL_t_ops_vertex_take (12-10), as 2D's (which says what measured
                    // it): with b off the level set, the collapse moves no front vertex away from
                    // the level set: no front vertex nearer it than b (on it, or less far off it,
                    // on either side) leaves the front for b. Only a, b and the vertices c of the
                    // cells at (a, b) change their place on the front: a goes, b gains a's cells,
                    // c loses the cells with (a, b). The rule above is b newly on the front; this
                    // adds a on the front (b takes its place) and such a c whose last cells in S
                    // are those at (a, b) (the front leaves c for b). A vertex the collapse takes
                    // into S is free, and every vertex when b is on the level set.
                    if (m_offset_params.t_ops_vertex_take && !on_level_set(b)) {
                        const double gap_b = std::abs(dist(b) - delta);
                        const auto nearer = [&](const size_t v) {
                            return on_level_set(v) || std::abs(dist(v) - delta) < gap_b;
                        };
                        bool in_a = false, out_a = false;
                        for (const size_t tid : get_one_ring_tids_for_vertex(a)) {
                            (m_tet_attribute[tid].label != 0 ? in_a : out_a) = true;
                        }
                        bool sinks = in_a && out_a && nearer(a);
                        std::set<size_t> cs;
                        for (const size_t tid : get_incident_tids_for_edge(a, b)) {
                            for (const size_t u : oriented_tet_vids(tid)) {
                                if (u != a && u != b) cs.insert(u);
                            }
                        }
                        for (const size_t c : cs) {
                            if (sinks) break;
                            if (!nearer(c)) continue;
                            bool in = false, out = false, kept = false;
                            for (const size_t tid : get_one_ring_tids_for_vertex(c)) {
                                const bool s_cell = m_tet_attribute[tid].label != 0;
                                (s_cell ? in : out) = true;
                                const auto vs = oriented_tet_vids(tid);
                                const bool gone = std::find(vs.begin(), vs.end(), a) != vs.end() &&
                                                  std::find(vs.begin(), vs.end(), b) != vs.end();
                                kept = kept || (s_cell && !gone);
                            }
                            sinks = in && out && !kept;
                        }
                        if (sinks) {
                            ++refused_front;
                            continue;
                        }
                    }
                    // The max-AMIPS rule, as 2D's.
                    double worst_before = 0., worst_after = 0.;
                    for (const size_t tid : get_one_ring_tids_for_vertex(a)) {
                        std::array<size_t, 4> vs = oriented_tet_vids(tid);
                        worst_before = std::max(worst_before, get_quality(vs));
                        if (std::find(vs.begin(), vs.end(), b) != vs.end()) continue;
                        for (size_t& u : vs) {
                            if (u == a) u = b;
                        }
                        worst_after = std::max(worst_after, get_quality(vs));
                    }
                    if (worst_after >= MAX_ENERGY) continue;
                    if (worst_after > worst_before) {
                        ++refused_quality;
                        continue;
                    }
                    if (!keeps_full(a, b)) {
                        ++refused_keep_full;
                        continue;
                    }
                    const Tuple e = edge_from(a, b);
                    if (!link_ok(e)) continue;
                    std::vector<Tuple> made;
                    const std::vector<size_t> ring =
                        keep_orders ? get_one_ring_vids_for_vertex(a) : std::vector<size_t>{};
                    m_t_ops_hold.local() = 1;
                    const size_t kept_before = m_t_ops_cannot_advance_refused.load();
                    const bool done = collapse_edge(e, made);
                    m_t_ops_hold.local() = 0;
                    if (done) {
                        auto& cache = m_t_ops_order_cache.local();
                        cache.erase(a);
                        for (const size_t v : ring) cache.erase(v);
                        ++length_collapses;
                        return true;
                    }
                    // the rollback of EXPERIMENTAL_t_ops_keep_cannot_advance is counted apart
                    if (m_t_ops_cannot_advance_refused.load() == kept_before) ++refused_engine;
                }
                return false;
            });
            m_t_ops_keep_orders.local() = 0;
            m_t_ops_order_cache.local().clear();
            unmark_cannot_advance();
        }
        report(
            fmt::format("tops_r{}_4_length_collapse", round),
            fmt::format(
                "{} collapses, {} refused for breaking S's fullness, {} for the worst AMIPS "
                "rising, {} by the engine (a tracked face outside its envelope, or an inverted "
                "cell){}",
                length_collapses.load(),
                refused_keep_full.load(),
                refused_quality.load(),
                refused_engine.load(),
                (m_offset_params.t_ops_vertex_take
                     ? fmt::format(
                           ", {} for taking a front vertex off the front for a b farther from "
                           "the level set",
                           refused_front.load())
                     : std::string()) +
                    kept_note()));

        // ---- swaps, one pass, as main's single swap step: the engine's swap pass
        // (swap_all_edges_all() and swap_all_faces(), as its optimization runs them) under
        // TetWild's rules (m_op_rules: its AMIPS rule, the worst AMIPS of the new cells strictly
        // below the old cells'), the stored cell quality set first. No interior swap crosses a
        // label or tag: its ring has one label and one tag set (swap_capture_tag()). A swap that
        // leaves S not full at a vertex of its new cells is refused (swap_after_cells()), as 2D's.
        // With EXPERIMENTAL_t_ops_front_flips (12-09; see the spec) the same pass flips the front
        // edges too, by the same rule: the engine's surface swap (3-2, 4-4 or 5-6) of a front edge
        // (a, b) whose two tracked faces are front faces alone, its inside all band
        // (front_flip()), no new cell inverted and S kept full. No distance test: a flip moves no
        // vertex, and the loop judges the front by its vertices alone for now (Uday 12-09: vertex
        // convergence first, the front's faces at the very last). It replaces the pass of front
        // flips before the swaps, judged by main's energy rule with the band term (12-09, 4b; no
        // band term in the loop unless asked, Uday 12-09). The loop tracks faces live
        // (face_is_on_surface()) and the engine routes a swap on the stored flag (m_is_surface_fs),
        // so for the pass every front face carries a clean attribute of the offset surface; after
        // it, each front face on the same three vertices as one of those gets its stored attribute
        // back, and no other face: a face the pass removed can come back on the same vertices
        // inside the band, and its stored attribute there is a tracked face of no input, whose
        // envelope the engine's splits and the length collapses throw on (MEASURED 12-09: 2 such
        // faces at r2_cube_0.05D, 3 at screw15_out, round 1, "a tracked simplex has no labels"
        // at the quality refinement and at round 2's length collapses). Each front face the
        // flips made keeps the engine's (flagged, of the offset surface, no labels), as the loop's
        // tracking writes a front face (refresh_face_after_relabel()): the stored flag matches the
        // live tracking on every face before the pass (MEASURED 12-09, loop_cube, the counts in
        // the report below).
        size_t swaps = 0, flagged_untracked = 0, tracked_unflagged = 0;
        {
            for (const Tuple& t : get_tets()) {
                m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
            }
            const OpRules saved_rules = m_op_rules;
            m_op_rules = OpRules::TetWild;
            m_t_ops_swap_not_full = 0;
            m_t_ops_flip_not_full = 0;
            m_t_ops_front_flips_done = 0;
            const bool flips = m_offset_params.t_ops_front_flips;
            const auto rest_of = [&](const size_t t) {
                CellTag g = m_tet_attribute[t].tag;
                for (const int64_t id : out_ids) g.erase(id);
                g.erase(0);
                return g;
            };
            // a face between the band and a cell off S
            const auto front_face = [&](const Tuple& f) {
                const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                if (!o) return false;
                const int l1 = m_tet_attribute[f.tid(*this)].label,
                          l2 = m_tet_attribute[o->tid(*this)].label;
                return (l1 == 2 && l2 == 0) || (l1 == 0 && l2 == 2);
            };
            // (a, b)'s apexes {c, d} if its flip is a front flip: a ring of 3 to 5 cells, exactly
            // two tracked faces at (a, b), both between the band and off S, of one rest tag set
            // across, on no other tracked set; one label and tag set on each side.
            const auto front_flip = [&](const size_t a, const size_t b) {
                std::optional<std::array<size_t, 2>> out;
                const std::vector<size_t> tids = get_incident_tids_for_edge(a, b);
                if (tids.size() < 3 || tids.size() > 5) return out;
                std::vector<size_t> apex;
                std::set<size_t> seen;
                for (const size_t t : tids) {
                    for (int j = 0; j < 4; ++j) {
                        const Tuple f = tuple_from_face(t, j);
                        const auto vs = get_face_vids(f);
                        const bool ha = vs[0] == a || vs[1] == a || vs[2] == a;
                        const bool hb = vs[0] == b || vs[1] == b || vs[2] == b;
                        if (!ha || !hb || !seen.insert(f.fid(*this)).second) continue;
                        if (!face_is_on_surface(f.fid(*this))) continue;
                        const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                        if (!o || !front_face(f)) return out;
                        if (rest_of(t) != rest_of(o->tid(*this))) return out;
                        if (!face_own_tags_held(f.fid(*this)).empty()) return out;
                        for (const size_t v : vs) {
                            if (v != a && v != b) apex.push_back(v);
                        }
                    }
                }
                if (apex.size() != 2) return out;
                std::optional<CellTag> in_tag, out_tag;
                for (const size_t t : tids) {
                    const int l = m_tet_attribute[t].label;
                    if (l != 0 && l != 2) return out;
                    std::optional<CellTag>& side = l == 2 ? in_tag : out_tag;
                    if (side && *side != m_tet_attribute[t].tag) return out;
                    side = m_tet_attribute[t].tag;
                }
                if (!in_tag || !out_tag) return out;
                out = std::array<size_t, 2>{{apex[0], apex[1]}};
                return out;
            };
            const auto face_key = [](std::array<size_t, 3> v) {
                std::sort(v.begin(), v.end());
                return v;
            };
            std::map<std::array<size_t, 3>, FaceAttributes> saved;
            for (const Tuple& f : get_faces()) {
                const size_t fid = f.fid(*this);
                const bool live = face_is_on_surface(fid);
                // LOG-ONLY: the stored flag against the live tracking
                if (m_face_attribute[fid].m_is_surface_fs && !live) ++flagged_untracked;
                if (!m_face_attribute[fid].m_is_surface_fs && live) ++tracked_unflagged;
                if (!flips || !live || !front_face(f)) continue;
                saved.emplace(face_key(get_face_vids(f)), m_face_attribute[fid]);
                FaceAttributes clean;
                clean.m_is_surface_fs = true;
                clean.m_surface_class = OFFSET_SURFACE_CLASS;
                m_face_attribute[fid] = clean;
            }
            if (flips) {
                swap_counters_reset(); // LOG-ONLY: the engine's refusals, below
                m_t_ops_front_flip_ok =
                    [&](const size_t a, const size_t b, const size_t c, const size_t d) {
                        const std::optional<std::array<size_t, 2>> cd = front_flip(a, b);
                        return cd && (((*cd)[0] == c && (*cd)[1] == d) ||
                                      ((*cd)[0] == d && (*cd)[1] == c));
                    };
                m_t_ops_flip = true;
            }
            mark_cannot_advance();
            swaps = swap_all_edges_all() + swap_all_faces();
            unmark_cannot_advance();
            m_t_ops_flip = false;
            m_t_ops_front_flip_ok = nullptr;
            if (flips) {
                for (const Tuple& f : get_faces()) {
                    const size_t fid = f.fid(*this);
                    if (!face_is_on_surface(fid) || !front_face(f)) continue;
                    const auto it = saved.find(face_key(get_face_vids(f)));
                    if (it != saved.end()) m_face_attribute[fid] = it->second;
                }
                logger().info("\t[t_ops] r{} swaps [swap reject]: {}", round, swap_reject_report());
            }
            m_op_rules = saved_rules;
        }
        report(
            fmt::format("tops_r{}_5_swap", round),
            fmt::format(
                "{} swaps ({} front flips), {} refused for leaving S not full ({} front flips); "
                "LOG-ONLY stored surface flag vs live tracking before the pass: {} faces flagged "
                "but not tracked, {} tracked but not flagged{}",
                swaps,
                m_t_ops_front_flips_done.load(),
                m_t_ops_swap_not_full.load() + m_t_ops_flip_not_full.load(),
                m_t_ops_flip_not_full.load(),
                flagged_untracked,
                tracked_unflagged,
                kept_note()));

        // ---- quality refinement, the engine's, as 2D's. The worst cell's AMIPS:
        // optimization_quality_stats() takes the cube root of the largest stored AMIPS^3, which
        // stop_energy bounds, as in main.
        bool converged = false, refined_now = false;
        {
            for (const Tuple& t : get_tets()) {
                m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
            }
            const double max_q = std::get<0>(optimization_quality_stats());
            size_t n_front = 0, n_off = 0;
            double worst = 0.;
            // EXPERIMENTAL_t_ops_vertex_take (Uday 12-10, "The growth step", 3.), as 2D's: the
            // design's exit. Each front vertex more than tol inside the level set either can
            // advance (its take, take_plan() read on the mesh as it is, takes a cell) or cannot;
            // the loop has converged when none can advance, none is more than tol past the level
            // set (the releases' case, as without the take) and the max AMIPS is under
            // stop_energy. The refinement is as without the take, at every worst cell (2D's says
            // why the exclusion of the vertices that cannot advance was removed, 12-10).
            size_t can = 0, cannot = 0, past = 0;
            can_at_test.clear();
            for (const Tuple& v : get_vertices()) {
                const size_t x = v.vid(*this);
                bool in = false, out = false;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    (m_tet_attribute[tid].label != 0 ? in : out) = true;
                }
                if (!(in && out)) continue;
                ++n_front;
                const double e = std::abs(dist(x) - delta);
                worst = std::max(worst, e / delta);
                if (e > tol) ++n_off;
                if (!m_offset_params.t_ops_vertex_take || !(e > tol)) continue;
                if (dist(x) > delta) {
                    ++past;
                    continue;
                }
                const TakePlan p = take_plan(x);
                if (p.s_why == kKept && std::count(p.taken.begin(), p.taken.end(), char(1)) > 0) {
                    ++can;
                    if (can_at_test.size() < 10) {
                        can_at_test.push_back(P(x));
                        logger().info(
                            "\t[t_ops] round {} LOG-ONLY: front vertex {} ({:.6g}, {:.6g}, "
                            "{:.6g}), (d - delta) / "
                            "delta {:.3g}, can advance at the test",
                            round,
                            x,
                            P(x)[0],
                            P(x)[1],
                            P(x)[2],
                            (dist(x) - delta) / delta);
                    }
                    continue;
                }
                ++cannot;
            }
            const double stop = optimization_stop_metric();
            converged = n_off == 0 && max_q < stop;
            if (m_offset_params.t_ops_vertex_take) {
                converged = can == 0 && past == 0 && max_q < stop;
            }
            size_t refined = 0;
            bool refine = false;
            if (!converged) {
                if (refine_cooldown > 0) {
                    --refine_cooldown;
                } else if (round > 1 && max_q > stop && optimization_stalled(prev_max_q, max_q)) {
                    refine = true;
                    refined = refine_sizing_around_worst(max_q);
                    refine_cooldown = m_params.stuck_refine_cooldown;
                    refined_now = refined > 0 || !m_force_split_edges.empty();
                }
            }
            logger().info(
                "\t[t_ops] round {} quality: max AMIPS {:.6g} (stop_energy {:.6g}); front vertices "
                "{}, off the level set by more than tol {} (worst {:.3g} delta){}{}{}",
                round,
                max_q,
                stop,
                n_front,
                n_off,
                worst,
                m_offset_params.t_ops_vertex_take
                    ? fmt::format(
                          "; vertex take: {} of them can advance, {} cannot, {} more than tol past "
                          "the level set",
                          can,
                          cannot,
                          past)
                    : std::string(),
                converged ? "; converged" : "",
                refine ? fmt::format(
                             "; refined: {} vertices' sizing lowered, {} edges to "
                             "force-split",
                             refined,
                             m_force_split_edges.size())
                       : std::string());
            prev_max_q = max_q;
        }
        if (converged) {
            consolidate_mesh();
            break;
        }

        // A round that changed nothing stops the loop, as 2D's: a vertex take and the repair
        // after the takes change the mesh too (12-10).
        if (!refined_now && repaired == 0 && length_splits == 0 && splits == 0 && joins == 0 &&
            released == 0 && release_splits == 0 && length_collapses == 0 && swaps == 0 &&
            take_total.n[kWhole] + take_total.n[kPartial] == 0 && take_repaired == 0) {
            logger().info("\t[t_ops] round {} changed nothing: stop", round);
            break;
        }
        consolidate_mesh();
    }
    relabel();
    consolidate_mesh();
    m_t_ops_cannot_advance.clear();
    m_t_ops_can_advance = nullptr;
    m_t_ops = false;
}

TopoOffsetTetMesh::TOpsSide TopoOffsetTetMesh::t_ops_side(const size_t vid) const
{
    bool band = false, off = false;
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        const auto label = m_tet_attribute[tid].label;
        if (label == 1) return TOpsSide::Input;
        (label == 2 ? band : off) = true;
    }
    return band && off ? TOpsSide::Front : band ? TOpsSide::Band : TOpsSide::Off;
}

bool TopoOffsetTetMesh::t_ops_full_at(const size_t v) const
{
    // See the declaration. Read on v's closed star (2D reads v's open star): 3D asked it at every
    // step and whole join from the start, as an edge (a, b) of Lk(v), a sphere, can join two
    // neighbours that take cells while the face (v, a, b) is in none: checked, not argued. 2D,
    // whose link is a cycle, first argued it needless, then measured it needed at its whole join
    // and its swaps (12-08). In a swap it reads the lists of vertices two steps from the swap's
    // edge, inside what the engine's swap lock claims (about 2-ring(v1) u N(v2)).
    const auto onS = [&](const size_t y) { return t_ops_side(y) != TOpsSide::Off; };
    const auto in_S = [&](const std::vector<size_t>& s) {
        for (const size_t t : get_one_ring_tids_for_vertex(s[0])) {
            if (m_tet_attribute[t].label == 0) continue;
            const auto vs = oriented_tet_vids(t);
            bool all = true;
            for (const size_t y : s) all = all && std::find(vs.begin(), vs.end(), y) != vs.end();
            if (all) return true;
        }
        return false;
    };
    for (const size_t t : get_one_ring_tids_for_vertex(v)) {
        const auto vs = oriented_tet_vids(t);
        std::array<bool, 4> on;
        for (int i = 0; i < 4; ++i) on[size_t(i)] = onS(vs[size_t(i)]);
        if (on[0] && on[1] && on[2] && on[3] && m_tet_attribute[t].label == 0) return false;
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) {
                if (!on[size_t(i)] || !on[size_t(j)]) continue;
                if (!in_S({vs[size_t(i)], vs[size_t(j)]})) return false;
                for (int k = j + 1; k < 4; ++k) {
                    if (on[size_t(k)] && !in_S({vs[size_t(i)], vs[size_t(j)], vs[size_t(k)]}))
                        return false;
                }
            }
        }
    }
    return true;
}

double TopoOffsetTetMesh::t_ops_side_excess(const size_t vid, const Vector3d& p) const
{
    const TOpsSide side = t_ops_side(vid);
    if (side != TOpsSide::Band && side != TOpsSide::Off) return 0.;
    const double delta = region_delta(-1);
    const double tol = sphere_trace_tol(delta);
    const double d = band_exact_for(-1)->distance(p);
    return side == TOpsSide::Band ? d - (delta + tol) : (delta - tol) - d;
}

bool TopoOffsetTetMesh::smooth_front_on_level_set(const Tuple& t)
{
    // See the declaration; as 2D's, which says why one step reaches the level set. The gradient
    // of d at p, (p - y) / d with y p's foot, from the input's envelope as the offset's settle
    // test reads it (face_mean_sq_cos()): 3D's band integral gives d alone.
    const size_t vid = t.vid(*this);
    const double delta = region_delta(-1);
    const double tol = sphere_trace_tol(delta);
    const ExactBandIntegral& bx = *band_exact_for(-1);
    const Envelope& env = *envelope_for(-1);
    const std::vector<Tuple> ring = get_one_ring_tets_for_vertex(t);
    VertexAttributes& va = m_vertex_attribute[vid];
    const Vector3d x = va.m_posf;
    const double before = smoothing_ring_energy(ring, false);
    // The engine's solve, for y; its checks are of y and do not decide here (its "smooth:" line
    // counts them).
    // EXPERIMENTAL env WMTK_SLIDE_ENERGY=1 (12-18, prototype), the grow loop's slides only
    // (m_t_ops_grow_smooth_role set: role 2): y is main's front solve instead, the minimum of
    // the energy's two terms at vid (front_objective(): the AMIPS term over the ring and the
    // band term, under "exact_swept" the exact swept change) from x, as smooth_vertex_3d() solves
    // it for a front vertex with no envelope (one Newton solve, a throw keeping the point reached,
    // none from a ring inverted in floats) with main's stopping rule (smoothing_solver() outside
    // TetWild's rules: kSmoothRelGradNormTol). The projection and every check below are
    // unchanged. Why: the grow loop places a slide along the level set by AMIPS alone; main's
    // band term places it so the front faces follow the level set at the input's notches and
    // creases. Counted in the pass's "newton, front" line. MEASURED (t100033_in, its one R3d
    // pass): slides accepted 497 -> 667 of 1028, R3d 0.61 -> 2.90 s; rounds 2 and the worst front
    // vertex error (1.00 tol) unchanged.
    // Task E2 (12-21): WMTK_GROW_ENERGY=slide is this switch under its new name, and =all is slide
    // plus the band-term conjunct (TOpsGrow3d.cpp, WMTK_GROW_ENERGY); WMTK_SLIDE_ENERGY=1 stays a
    // synonym of slide.
    static const bool slide_energy = [] {
        const char* e = std::getenv("WMTK_SLIDE_ENERGY");
        const char* g = std::getenv("WMTK_GROW_ENERGY");
        return (e != nullptr && std::string(e) == "1") ||
               (g != nullptr && (std::string(g) == "slide" || std::string(g) == "all"));
    }();
    static const bool ge_all = [] {
        const char* g = std::getenv("WMTK_GROW_ENERGY");
        return g != nullptr && std::string(g) == "all";
    }();
    // EXPERIMENTAL env WMTK_SLIDE_MAIN_MOVE=1 (12-18, prototype, Uday), the grow loop's slides
    // only: main's own move in place of the slide. The same solve; the solved point stands iff
    // it is a position smoothing_position_is_allowed() passes, no cell of the ring inverts, main's
    // energy over the ring does not rise (swept_accept(): the AMIPS terms plus the exact swept
    // band change, halving the step toward x up to kSweptHalvings times, as main's front move
    // in smooth_vertex_under_energy()), and (C) holds where it lands (m_t_ops_grow_check); else
    // the vertex stays. No projection onto the level set, no front-face zone rule
    // (m_t_ops_grow_front_ok), no worst-AMIPS test. Why: under the slide the band term only
    // picked the target, and the projection and the worst-AMIPS test decided the move. Counted
    // in the pass's "[exact_swept] front moves" line.
    static const bool slide_main_move = [] {
        const char* e = std::getenv("WMTK_SLIDE_MAIN_MOVE");
        return e != nullptr && std::string(e) == "1";
    }();
    const bool main_move = slide_main_move && bool(m_t_ops_grow_smooth_role);
    Vector3d y = x;
    bool inverted_f = false;
    if ((slide_energy || main_move) && m_t_ops_grow_smooth_role) {
        for (const Tuple& loc : ring) inverted_f = inverted_f || is_inverted_f(loc);
        if (!inverted_f) {
            polysolve::nonlinear::Solver& solver = smoothing_solver();
            const double rel = solver.stop_criteria().relGradNorm;
            solver.stop_criteria().relGradNorm = kSmoothRelGradNormTol;
            Eigen::VectorXd z = x;
            bool threw = false;
            // front_objective()'s two terms, the band term left out where vid's ring has none
            // (band_volume_energy_at() null): front_energy() then returns an empty EnergySum, whose
            // gradient reads its first term. Main smooths no front vertex without a band cell; the
            // grow loop's O need not be full, and after releases a front vertex can have none.
            // MEASURED (t100033_in, WMTK_SLIDE_MAIN_MOVE=1): a segfault in round 3's R3d
            // (EnergySum::gradient under smooth_front_on_level_set()). The same values otherwise.
            auto objective = std::make_shared<optimization::EnergySum>();
            objective->add_energy(amips3_energy(vid));
            if (const auto bv = band_volume_energy_at(vid)) objective->add_energy(bv);
            try {
                solver.minimize(*objective, z);
            } catch (const std::exception&) {
                threw = true;
            }
            solver.stop_criteria().relGradNorm = rel;
            m_newton_front.record(solver, threw);
            y = z;
        }
    } else {
        TetOptimizerMesh::smooth_after(t);
        y = va.m_posf;
    }
    if (main_move) {
        const auto stay = [&]() {
            va.m_posf = x;
            va.set_pos_to_posf();
            return false;
        };
        if (inverted_f) return false; // no solve, as smooth_vertex_3d()
        const std::vector<size_t> tids = get_one_ring_tids_for_vertex(vid);
        const double amips_before = tet_energy_sum(tids, false);
        va.m_posf = y;
        va.set_pos_to_posf();
        if (!smoothing_position_is_allowed(vid, y)) return stay();
        for (const Tuple& loc : ring) {
            if (is_inverted(loc)) return stay();
        }
        for (const Tuple& loc : ring) set_cell_quality(loc.tid(*this), get_quality(loc));
        if (!swept_accept(vid, tids, x, amips_before, m_swept_front)) return stay();
        if (m_t_ops_grow_check) {
            if (!m_t_ops_grow_check(ring)) return stay();
            m_t_ops_grow_checked = true;
        }
        return true;
    }
    for (int k = 0; k < m_params.project_line_search_steps; ++k) {
        const Vector3d p = x + std::pow(0.5, k) * (y - x);
        Vector3d g;
        const double d =
            env.primitive_distance(nearest_primitive(env, m_input_complex_pad, p), p, &g);
        const Vector3d q = p + (delta - d) * g;
        if (!(std::abs(bx.distance(q) - delta) <= tol)) continue;
        va.m_posf = q;
        va.set_pos_to_posf();
        bool inverted = false;
        for (const Tuple& loc : ring) inverted = inverted || is_inverted(loc);
        if (inverted || !(smoothing_ring_energy(ring, false) < before) ||
            !smoothing_position_is_allowed(vid, q)) {
            continue;
        }
        // The grow loop's band rule on the front faces at the vertex (m_t_ops_grow_front_ok).
        if (m_t_ops_grow_front_ok && !m_t_ops_grow_front_ok(vid, x, q)) continue;
        // m_t_ops_grow_slide_tries (12-16 night; the grow loop's R3d sets it, the only path since
        // 12-17, before it env WMTK_GROW_SLIDE_TRIES=1): the grow loop's after-check
        // (m_t_ops_grow_check) on every try, as 2D's tries ask every test of every try; the
        // invariants do not ask again of the try that passed. MEASURED (n53, r10_sphere_convex_c,
        // rounds 7-14): the last tet above stop_energy (101.9) has two level-set vertices whose
        // first passing try (C) refused after the slide had returned.
        // Task E2, WMTK_GROW_ENERGY=all: the band term's change of the move from x to q, which the
        // grow loop's after-check reads as its last refusal (so only tries that every present test
        // accepts are refused by it).
        if (ge_all && m_t_ops_grow_smooth_role) {
            m_ge_slide_dB = band_swept_change(vid, x, q);
            m_ge_slide_pending = true;
        }
        if (m_t_ops_grow_slide_tries && m_t_ops_grow_check) {
            const bool c_ok = m_t_ops_grow_check(ring);
            m_ge_slide_pending = false;
            if (!c_ok) continue;
            m_t_ops_grow_checked = true;
        }
        for (const Tuple& loc : ring) m_tet_attribute[loc.tid(*this)].m_quality = get_quality(loc);
        return true;
    }
    va.m_posf = x;
    va.set_pos_to_posf();
    return false;
}

bool TopoOffsetTetMesh::smooth_front_to_forbidden(const Tuple& t)
{
    // See the declaration. The quality bound is the quality exit's (stop_energy), or the ring's
    // worst where it is already above it: a layer l_k / 2 thick at the forbidden set is thin
    // against the cells, so a rule of no worse quality would refuse every move.
    const size_t vid = t.vid(*this);
    const Vector3d y = m_t_ops_grow_contact_target(vid);
    const std::vector<Tuple> ring = get_one_ring_tets_for_vertex(t);
    VertexAttributes& va = m_vertex_attribute[vid];
    const Vector3d x = va.m_posf;
    double bound = m_params.stop_energy;
    for (const Tuple& loc : ring) bound = std::max(bound, std::cbrt(get_quality(loc)));
    // EXPERIMENTAL step 8, seventh try: a vertex on a tracked surface or curve takes the
    // engine's held move (smooth_vertex_3d()'s projected step): each try projected onto its pull
    // envelope (smoothing_energy_envelope()), its tracked edges kept in their tubes
    // (feature_edges_at_vertex_inside()) and its tracked faces in their envelopes
    // (smoothing_containment_envelope()); a refusal there counts as the position's.
    const bool on_curve = m_track_feature_edges && vertex_has_tagged_edge(vid);
    const bool on_surface = va.m_is_on_surface;
    const std::shared_ptr<Envelope> pull =
        on_surface || on_curve ? smoothing_energy_envelope(vid) : nullptr;
    const auto contained = [&]() {
        if (on_curve && !feature_edges_at_vertex_inside(vid)) return false;
        if (!on_surface) return true;
        const simplex::SimplexCollection surf = get_surface_faces_for_vertex(vid);
        for (const simplex::Face& f : surf.faces()) {
            const auto& fv = f.vertices();
            const size_t fid = std::get<1>(tuple_from_face(fv));
            const std::shared_ptr<Envelope> env =
                smoothing_containment_envelope(vid, fv, m_face_attribute[fid]);
            if (env && env->is_outside(
                           std::array<Vector3d, 3>{
                               {m_vertex_attribute[fv[0]].m_posf,
                                m_vertex_attribute[fv[1]].m_posf,
                                m_vertex_attribute[fv[2]].m_posf}}))
                return false;
        }
        return true;
    };
    int mask = 0;
    for (int k = 0; k < m_params.project_line_search_steps; ++k) {
        Vector3d p = x + std::ldexp(1., -k) * (y - x);
        if (pull) {
            Vector3d q;
            pull->nearest_point(p, q);
            p = q;
        }
        va.m_posf = p;
        va.set_pos_to_posf();
        int why = -1;
        for (size_t i = 0; why < 0 && i < ring.size(); ++i) why = is_inverted(ring[i]) ? 0 : -1;
        for (size_t i = 0; why < 0 && i < ring.size(); ++i)
            why = std::cbrt(get_quality(ring[i])) <= bound ? -1 : 1;
        if (why < 0 && (!smoothing_position_is_allowed(vid, p) || !contained())) why = 2;
        if (why < 0 && m_t_ops_grow_front_ok && !m_t_ops_grow_front_ok(vid, x, p)) why = 3;
        if (why < 0 && m_t_ops_grow_check && !m_t_ops_grow_check(ring)) why = 4;
        if (why >= 0) {
            if (k == 0) ++m_grow_contact_why[size_t(why)];
            mask |= 1 << why;
            continue;
        }
        if (m_t_ops_grow_check) m_t_ops_grow_checked = true;
        for (const Tuple& loc : ring) m_tet_attribute[loc.tid(*this)].m_quality = get_quality(loc);
        return true;
    }
    if (m_t_ops_grow_contact_refused) m_t_ops_grow_contact_refused(vid, mask);
    va.m_posf = x;
    va.set_pos_to_posf();
    return false;
}

} // namespace wmtk::components::topological_offset
