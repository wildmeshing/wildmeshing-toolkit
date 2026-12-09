#include "TopoOffsetTetMesh.h"

#include <wmtk/utils/AMIPS.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/RunPass.hpp>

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
    const auto not_full = [&]() {
        std::vector<char> on(vert_capacity(), 0);
        for (const Tuple& t : get_tets()) {
            if (m_tet_attribute[t.tid(*this)].label == 0) continue;
            for (const size_t v : oriented_tet_vids(t.tid(*this))) on[v] = 1;
        }
        size_t edges = 0, faces = 0, cells = 0;
        for (const Tuple& t : get_tets()) {
            const size_t tid = t.tid(*this);
            const auto vs = oriented_tet_vids(tid);
            if (m_tet_attribute[tid].label == 0 && on[vs[0]] && on[vs[1]] && on[vs[2]] && on[vs[3]])
                ++cells;
        }
        for (const Tuple& f : get_faces()) {
            const auto vs = get_face_vids(f);
            if (!on[vs[0]] || !on[vs[1]] || !on[vs[2]]) continue;
            const std::optional<Tuple> o = f.switch_tetrahedron(*this);
            if (m_tet_attribute[f.tid(*this)].label == 0 &&
                (!o || m_tet_attribute[o->tid(*this)].label == 0))
                ++faces;
        }
        for (const Tuple& e : get_edges()) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            if (!on[a] || !on[b]) continue;
            bool in_S = false;
            for (const size_t t : get_incident_tids_for_edge(a, b)) {
                in_S = in_S || m_tet_attribute[t].label != 0;
            }
            if (!in_S) ++edges;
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
    std::set<std::array<int64_t, 2>> allowed_contact;
    for (const auto& [n1, n2] : m_offset_params.t_ops_allow_contact) {
        const auto i1 = m_tag_name_to_id.find(n1), i2 = m_tag_name_to_id.find(n2);
        if (i1 == m_tag_name_to_id.end() || i2 == m_tag_name_to_id.end()) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_allow_contact: unknown tag in ({}, {})",
                n1,
                n2);
        }
        allowed_contact.insert(
            {{std::min(i1->second, i2->second), std::max(i1->second, i2->second)}});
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
        // ---- t_split, repair S: the simplicial embedding of S, as 2D's.
        relabel();
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        size_t repaired = 0;
        if (!is_simplicially_embedded()) {
            const size_t before = get_vertices().size();
            simplicial_embedding();
            repaired = get_vertices().size() - before;
        }
        relabel();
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
        {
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
            // strict (LOG-ONLY, 12-09): T only the tracked sets the band may not touch.
            CellTag contact_tags;
            for (const auto& pr : allowed_contact) {
                if (out_ids.count(pr[0])) contact_tags.insert(pr[1]);
                if (out_ids.count(pr[1])) contact_tags.insert(pr[0]);
            }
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
                // face through it is (a vertex also if it has a tagged edge).
                const auto rest_tags = [&](const size_t t) {
                    CellTag g = m_tet_attribute[t].tag;
                    for (const int64_t id : out_ids) g.erase(id);
                    if (strict) {
                        for (const int64_t id : contact_tags) g.erase(id);
                    }
                    g.erase(0);
                    return g;
                };
                const auto face_on_T = [&](const size_t tid, const int j) {
                    const Tuple f = tuple_from_face(tid, j);
                    const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                    if (!o) return false; // the domain wall
                    CellTag own = face_own_tags_held(f.fid(*this));
                    if (strict) {
                        for (const int64_t id : contact_tags) own.erase(id);
                    }
                    return rest_tags(tid) != rest_tags(o->tid(*this)) || !own.empty();
                };
                if (strict) {
                    x_on_T = false;
                    for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                        for (int j = 0; j < 4; ++j) {
                            const auto vs = get_face_vids(tuple_from_face(tid, j));
                            if ((vs[0] == x || vs[1] == x || vs[2] == x) && face_on_T(tid, j))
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
                                if (ha && hb && face_on_T(t, j)) return true;
                            }
                        }
                        return false;
                    };
                c.t = true;
                for (const size_t tid : get_one_ring_tids_for_vertex(x)) {
                    if (!front_opposite(tid, x)) continue;
                    for (int j = 0; j < 4; ++j) {
                        const auto vs = get_face_vids(tuple_from_face(tid, j));
                        if (vs[0] != x && vs[1] != x && vs[2] != x && face_on_T(tid, j))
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
                // lk_T(v): the edges (p, q) of v's link whose face (v, p, q) is on T; a cycle
                // iff T is a surface with v inside it.
                const auto lkT = [&](const size_t v) {
                    std::set<std::array<size_t, 2>> E;
                    for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
                        for (int j = 0; j < 4; ++j) {
                            auto vs = get_face_vids(tuple_from_face(tid, j));
                            if (vs[0] != v && vs[1] != v && vs[2] != v) continue;
                            if (!face_on_T(tid, j)) continue;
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
                const auto one_piece = [](const std::set<std::array<size_t, 2>>& E,
                                          const bool cycle) {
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
                const std::set<std::array<size_t, 2>> cyc = lkT(x);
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
                        if (vs[0] != x && vs[1] != x && vs[2] != x && face_on_T(tid, j)) ok = false;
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
                    if (!one_piece(lkT(v), true)) ok = false;
                }
                c.rb = ok;
                return c;
            };

            // The split point of (u, x), as 2D's: where main's sphere trace from u stops, as a
            // fraction of the edge from u; 0 if it has none.
            const auto trace_t = [&](const size_t u, const size_t x) {
                if (!(delta - dist(u) > tol) || !(dist(x) - delta > tol)) return 0.;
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
            // Step 3, as 2D's: releases, then one pass, again until a pass keeps none.
            m_edge_split_mode = EdgeSplitMode::TSplit;
            refused_s = refused_split = refused_into_x = refused_full = 0; // over every pass
            refused_not_full = join_step_not_full = hint_fail = hint_fail_pc_yes = 0;
            for (size_t kept = 1; kept > 0;) {
                const size_t r = release_pass(); // the inverse case first, its edges split next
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
            refused_engine{0};
        {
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
                    const bool done = collapse_edge(e, made);
                    m_t_ops_hold.local() = 0;
                    if (done) {
                        auto& cache = m_t_ops_order_cache.local();
                        cache.erase(a);
                        for (const size_t v : ring) cache.erase(v);
                        ++length_collapses;
                        return true;
                    }
                    ++refused_engine;
                }
                return false;
            });
            m_t_ops_keep_orders.local() = 0;
            m_t_ops_order_cache.local().clear();
        }
        report(
            fmt::format("tops_r{}_4_length_collapse", round),
            fmt::format(
                "{} collapses, {} refused for breaking S's fullness, {} for the worst AMIPS "
                "rising, {} by the engine (a tracked face outside its envelope, or an inverted "
                "cell)",
                length_collapses.load(),
                refused_keep_full.load(),
                refused_quality.load(),
                refused_engine.load()));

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
            swaps = swap_all_edges_all() + swap_all_faces();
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
                "but not tracked, {} tracked but not flagged",
                swaps,
                m_t_ops_front_flips_done.load(),
                m_t_ops_swap_not_full.load() + m_t_ops_flip_not_full.load(),
                m_t_ops_flip_not_full.load(),
                flagged_untracked,
                tracked_unflagged));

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
            }
            const double stop = optimization_stop_metric();
            converged = n_off == 0 && max_q < stop;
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
                "{}, off the level set by more than tol {} (worst {:.3g} delta){}{}",
                round,
                max_q,
                stop,
                n_front,
                n_off,
                worst,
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

        // A round that changed nothing stops the loop, as 2D's.
        if (!refined_now && repaired == 0 && length_splits == 0 && splits == 0 && joins == 0 &&
            released == 0 && release_splits == 0 && length_collapses == 0 && swaps == 0) {
            logger().info("\t[t_ops] round {} changed nothing: stop", round);
            break;
        }
        consolidate_mesh();
    }
    relabel();
    consolidate_mesh();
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
    TetOptimizerMesh::smooth_after(t);
    const Vector3d y = va.m_posf;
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
        for (const Tuple& loc : ring) m_tet_attribute[loc.tid(*this)].m_quality = get_quality(loc);
        return true;
    }
    va.m_posf = x;
    va.set_pos_to_posf();
    return false;
}

} // namespace wmtk::components::topological_offset
