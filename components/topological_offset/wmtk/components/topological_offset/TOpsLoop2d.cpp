#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/AMIPS2D.h>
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

// EXPERIMENTAL_t_ops_loop: the offset loop v0.1 (2026-12-06). See the declaration of t_ops_loop()
// for the loop; the Python illustration of the same loop is offset-runs/loop_v01_sim_2026-12-06.
void TopoOffsetTriMesh::t_ops_loop()
{
    using Direction = Parameters::Offset::Direction;
    if (m_offset_params.offsets.size() != 1 || m_offset_params.direction(0) != Direction::Out) {
        log_and_throw_error("EXPERIMENTAL_t_ops_loop: one entry with direction 'out' only (v0.1)");
    }
    if (!m_band_exact) {
        log_and_throw_error("EXPERIMENTAL_t_ops_loop: the band integral is not built");
    }
    m_t_ops = true;
    const double delta = region_delta(-1);
    const std::shared_ptr<const ExactBandIntegral2D>& bx = band_exact_for(-1);

    // The band's output tags, which a face the loop gives the band adds to its own (no overwrite),
    // and a face leaving it drops. The march wrote them as main does (set_offset_tri_tags(): over a
    // face's own but the protected ones); protected_tags reaches no further (Uday, 12-08: the march
    // never meets the scene's R2, every other operation concatenates). MEASURED (02a42b0307, the
    // loop writing over too, R1 protected): the scene at delta 1.0 stopped converging; the band cut
    // R2 back, and 3 front vertices were held off the level set.
    CellTag out_ids;
    for (const std::string& name : m_offset_params.offsets[0].output_tags) {
        const auto it = m_tag_name_to_id.find(name);
        if (it == m_tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_loop: output tag {} is not a tag", name);
        }
        out_ids.insert(it->second);
    }
    // Tracking reads every face's tags as stored (t_ops_tags()), so the boundary between A and the
    // band is tracked (12-07).
    // The front tracked as main tracks it (12-07): after each change of a face's label or tags,
    // main's rule over the face's closure (refresh_edge_after_relabel(),
    // refresh_vertex_after_relabel(), label_cleanup()'s): a front edge takes the offset class, an
    // offset edge no longer on the front is released, a region edge keeps its class. Tracked, not
    // held: the loop holds no offset edge to an envelope (containment_for() outside a remesh
    // pass). Exact after each change: an edge whose front status changes has a face whose label
    // changed, refreshed after that change.
    const auto track_face = [&](const size_t fid) {
        for (int j = 0; j < 3; ++j) refresh_edge_after_relabel(tuple_from_edge(fid, size_t(j)));
        for (const size_t v : oriented_tri_vids(fid)) refresh_vertex_after_relabel(v);
    };
    // A stored region edge whose two faces now carry one tag set is untracked
    // (untrack_unbounding(), edge_bounds_regions() reading the tags as stored under m_t_ops): over
    // the edges of v's faces, once a join, split or release is kept, never inside an operation that
    // may be undone. Concatenation alone never makes two different tag sets equal: adding the
    // output tags to one side, or to both, or dropping them, keeps them apart. The march does: it
    // wrote over the faces it took, but kept a region boundary along the front tracked (main's
    // reading, a band face's regions its protected tags, differs from any non-band face's). Where
    // a face it wrote over (R2 -> band) meets an ambient face, the loop's join of that face (band
    // on both sides) or release of the march's (ambient on both sides) leaves a tracked R2 edge
    // inside one tag set, which the engine's collapse would still hold to R2's envelope. Never
    // inside an operation that may be undone: an undo restores labels and tags and track_face()
    // derives the front's tracking from them, but an untracked edge cannot be derived back.
    // MEASURED (02a42b0307, the scene at delta 1.0 to 1.5, 4 and 8 threads): untracked inside the
    // step chain of a t = 1 the link condition then undid, an edge between an R2 face and an
    // ambient face stayed untracked, and the collapses moved it 36 eps off R2's boundary.
    const auto untrack_covered = [&](const size_t v) {
        std::vector<Tuple> edges;
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
            for (int j = 0; j < 3; ++j) edges.push_back(tuple_from_edge(fid, size_t(j)));
        }
        untrack_unbounding(edges);
    };
    const auto add_band = [&](const size_t fid) {
        m_face_extra[fid].label = 2;
        CellTag t = m_face_attribute[fid].tags;
        t.insert(out_ids.begin(), out_ids.end());
        if (has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_face_attribute[fid].tags = t;
        track_face(fid);
    };

    const auto P = [&](const size_t v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; };
    // E's AMIPS term, main's (cell_energy()): w area (AMIPS / s)^3, w / s^3 = band_amips_weight(),
    // from the corners; MAX_ENERGY for a face flat or inverted in doubles, as get_quality() reads
    // it.
    const double w_amips = band_amips_weight();
    const auto amips_term = [&](const Vector2d& a, const Vector2d& b, const Vector2d& c) {
        const std::array<double, 6> T = {{a.x(), a.y(), b.x(), b.y(), c.x(), c.y()}};
        const double q = wmtk::AMIPS2D_energy(T);
        if (std::isinf(q) || std::isnan(q) || q < 2 - 1e-3) return MAX_ENERGY;
        const double tr =
            2. / 3. * ((a - b).squaredNorm() + (b - c).squaredNorm() + (c - a).squaredNorm());
        return w_amips * std::sqrt(3.) / 4. * tr * q * q;
    };
    // A face's AMIPS (2 for an equilateral face); MAX_ENERGY flat or inverted in doubles, as
    // get_quality() reads it.
    const auto amips_q = [&](const Vector2d& a, const Vector2d& b, const Vector2d& c) {
        const std::array<double, 6> T = {{a.x(), a.y(), b.x(), b.y(), c.x(), c.y()}};
        const double q = wmtk::AMIPS2D_energy(T);
        if (std::isinf(q) || std::isnan(q) || q < 2 - 1e-3) return MAX_ENERGY;
        return q;
    };
    // The AMIPS term over the mesh, for the log; a face flat in doubles is counted, not summed.
    // No band term in the loop, its log included, unless asked (Uday 12-09).
    const auto energy_parts = [&]() {
        double amips = 0.;
        size_t flat = 0;
        for (const Tuple& f : get_faces()) {
            const size_t fid = f.fid(*this);
            const auto vs = oriented_tri_vids(fid);
            const double am = amips_term(P(vs[0]), P(vs[1]), P(vs[2]));
            if (am >= MAX_ENERGY) {
                ++flat;
            } else {
                amips += am;
            }
        }
        return std::make_tuple(amips, flat);
    };

    // Vertex and edge labels from the face labels: 1 on a face of A, else 2 on a band face, else
    // 0. The simplicial embedding reads them (labelled_complex()); the operations do not carry
    // them, so they are re-derived before every read.
    const auto relabel = [&]() {
        for (const Tuple& v : get_vertices()) m_vertex_extra[v.vid(*this)].label = 0;
        for (const Tuple& e : get_edges()) m_edge_extra[e.eid(*this)].label = 0;
        for (const Tuple& f : get_faces()) {
            const size_t fid = f.fid(*this);
            const int l = m_face_extra[fid].label;
            if (l == 0) continue;
            const auto vs = oriented_tri_vids(fid);
            for (int j = 0; j < 3; ++j) {
                int& lv = m_vertex_extra[vs[j]].label;
                if (lv != 1) lv = l;
                int& le = m_edge_extra[tuple_from_edge(fid, j).eid(*this)].label;
                if (le != 1) le = l;
            }
        }
    };

    // Topology per group of faces: (components, holes) of the closed region, holes =
    // components - (V - E + F). Logged after every substep; a change is a topology change.
    const auto topo = [&](const std::function<bool(size_t)>& member) {
        std::vector<size_t> fids;
        for (const Tuple& f : get_faces()) {
            if (member(f.fid(*this))) fids.push_back(f.fid(*this));
        }
        if (fids.empty()) return std::string("(0, 0)");
        std::set<size_t> V;
        std::set<std::array<size_t, 2>> Ed;
        for (const size_t fid : fids) {
            const auto vs = oriented_tri_vids(fid);
            for (int j = 0; j < 3; ++j) {
                V.insert(vs[j]);
                Ed.insert({{std::min(vs[j], vs[(j + 1) % 3]), std::max(vs[j], vs[(j + 1) % 3])}});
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
        const int64_t comp = int64_t(roots.size());
        const int64_t chi = int64_t(V.size()) - int64_t(Ed.size()) + int64_t(fids.size());
        return fmt::format("({}, {})", comp, comp - chi);
    };
    // DEBUG_output: the stored edge tracking the engine's split reads (it holds a tracked edge's
    // halves to that edge's envelope), against the tracking rebuilt from the tags: an edge off
    // the front is a region edge iff it bounds regions (edge_bounds_regions(): under m_t_ops, the
    // faces' tags as stored differ); a front edge is tracked, as an offset edge or as a region
    // edge the front lies along (held and front, which the tags no longer tell apart). Also the
    // edges whose two face-side records differ, and the vertices whose stored surface flag
    // (m_is_on_surface, which the engine's collapse reads before it holds a vertex's tracked
    // edges to their envelopes) disagrees with their edges.
    const auto stored_tracking = [&]() {
        size_t tracked = 0, untracked = 0, sides = 0, front_untracked = 0, offset_off_front = 0;
        for (const Tuple& f : get_faces()) {
            const size_t fid = f.fid(*this);
            for (int j = 0; j < 3; ++j) {
                const Tuple e = tuple_from_edge(fid, j);
                const size_t eid = e.eid(*this);
                const std::optional<Tuple> o = e.switch_face(*this);
                const bool front = edge_is_offset_surface_live(e);
                const bool region = o && !front && edge_bounds_regions(e);
                const bool stored = edge_is_region(eid);
                if (!front && stored && !region) ++tracked;
                if (region && !stored) ++untracked;
                if (front && !edge_is_offset(eid) && !stored) ++front_untracked;
                if (!front && edge_is_offset(eid)) ++offset_off_front;
                if (o &&
                    (m_edge_attribute[o->eid(*this)].m_is_surface_fs !=
                         m_edge_attribute[eid].m_is_surface_fs ||
                     !(m_edge_attribute[o->eid(*this)].m_labels == m_edge_attribute[eid].m_labels)))
                    ++sides;
            }
        }
        size_t vertex_flag = 0;
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (m_vertex_attribute[vid].m_is_on_surface != vertex_has_tracked_edge(vid))
                ++vertex_flag;
        }
        return fmt::format(
            "stored tracking, mismatches: tracked off a region boundary {}, region boundary "
            "untracked {}, two sides differ {}; front untracked {}, offset edges off the front {}; "
            "vertex surface flag off its edges {}",
            tracked / 2 + tracked % 2,
            untracked / 2 + untracked % 2,
            sides / 2,
            front_untracked / 2 + front_untracked % 2,
            offset_off_front / 2 + offset_off_front % 2,
            vertex_flag);
    };
    // S's fullness, read only (12-08): the edges and faces whose corners are all on S but which
    // are not in S, the simplices the next round's repair splits. Measures which stage breaks it.
    // `list`: those edges, if given (the vertex take's repair log, 12-10).
    const auto not_full = [&](std::vector<std::array<size_t, 2>>* list = nullptr) {
        std::vector<char> on(vert_capacity(), 0);
        for (const Tuple& f : get_faces()) {
            if (m_face_extra[f.fid(*this)].label == 0) continue;
            for (const size_t v : oriented_tri_vids(f.fid(*this))) on[v] = 1;
        }
        size_t edges = 0, faces = 0;
        for (const Tuple& f : get_faces()) {
            const auto vs = oriented_tri_vids(f.fid(*this));
            if (m_face_extra[f.fid(*this)].label == 0 && on[vs[0]] && on[vs[1]] && on[vs[2]])
                ++faces;
        }
        for (const Tuple& e : get_edges()) {
            if (!on[e.vid(*this)] || !on[e.switch_vertex(*this).vid(*this)]) continue;
            const std::optional<Tuple> o = e.switch_face(*this);
            if (m_face_extra[e.fid(*this)].label == 0 &&
                (!o || m_face_extra[o->fid(*this)].label == 0)) {
                ++edges;
                if (list) list->push_back({{e.vid(*this), e.switch_vertex(*this).vid(*this)}});
            }
        }
        return fmt::format("S not full: {} edges, {} faces", edges, faces);
    };
    const auto report = [&](const std::string& where, const std::string& counts) {
        std::string groups = fmt::format(
            "S {}, band {}, rest {}",
            topo([&](size_t f) { return m_face_extra[f].label != 0; }),
            topo([&](size_t f) { return m_face_extra[f].label == 2; }),
            topo([&](size_t f) { return m_face_extra[f].label == 0; }));
        for (const auto& [tag_name, tag_id] : m_tag_name_to_id) {
            if (tag_id == 0 || out_ids.count(tag_id)) continue;
            groups += fmt::format(", {} {}", tag_name, topo([&, n = tag_id](size_t f) {
                                      return m_face_attribute[f].tags.count(n) > 0;
                                  }));
        }
        const auto [ea, flat] = energy_parts();
        logger().info(
            "\t[t_ops] {}: {}; {}; AMIPS term {:.6g} ({} faces flat in doubles); topology "
            "(components, holes): {}",
            where,
            counts,
            not_full(),
            ea,
            flat,
            groups);
        if (m_offset_params.debug_output) {
            logger().info("\t[t_ops] {}: {}", where, stored_tracking());
            write_debug_frame(where);
        }
    };

    // Whether v is on S: on a face of S.
    const auto onS = [&](const size_t v) {
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
            if (m_face_extra[fid].label != 0) return true;
        }
        return false;
    };
    // Distance (experiment on v0.3, 12-07): the t_split at t = 1 takes a vertex into S only if it
    // is inside the level set or on it, d <= delta + tol, tol the march's trace's
    // (sphere_trace_tol()), main's rule (label growth's corner rule); a collapse may make a vertex
    // part of the front only if it is on the level set, |d - delta| <= tol.
    const double tol = sphere_trace_tol(delta);
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    const auto inside_or_on = [&](const size_t v) { return dist(v) <= delta + tol; };
    const auto on_level_set = [&](const size_t v) { return std::abs(dist(v) - delta) <= tol; };

    // The vertices a collapse may not remove: the domain wall's (Uday, 12-07). A's interior
    // vertices collapse as any interior vertex; the vertices of A's boundary and of region
    // boundaries collapse with every tracked edge they leave inside its envelope (m_t_ops_hold,
    // collapse_edge_after()). Before (12-06), A's and every region boundary's were frozen too.
    const auto frozen = [&](const size_t v) {
        for (const Tuple& e : get_one_ring_edges_for_vertex(v)) {
            if (!e.switch_face(*this)) return true;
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

    // EXPERIMENTAL_t_ops_allow_contact (v0.2): the tag pairs whose boundaries may touch. The tags a
    // vertex lies on the boundary of: per tracked edge at it, the tags its two faces differ in.
    // weld_contact (12-10): the pairs of contact type "weld", which only the vertex take reads
    // (weld_tags below); the link condition reads every pair alike, whatever its type.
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
        for (const Tuple& e : get_one_ring_edges_for_vertex(x)) {
            const std::optional<Tuple> other = e.switch_face(*this);
            if (!other) continue;
            const CellTag t1 = t_ops_tags(e.fid(*this));
            const CellTag t2 = t_ops_tags(other->fid(*this));
            for (const int64_t id : t1) {
                if (id != 0 && !t2.count(id)) out.insert(id);
            }
            for (const int64_t id : t2) {
                if (id != 0 && !t1.count(id)) out.insert(id);
            }
            // ... and the tags the edge carries itself, the curve group and the edge tags
            // (edge_own_tags_held()), each a boundary of its own. As 3D's.
            const CellTag own = edge_own_tags_held(e);
            out.insert(own.begin(), own.end());
        }
        return out;
    };
    // The collapse's link condition: where every pair of different tags, one bounding at each end,
    // is an allowed contact, once per tag at either end with that tag's boundary alone tracked;
    // else once with every boundary tracked (main's).
    const auto link_ok = [&](const Tuple& e) {
        const size_t u = e.vid(*this), v = e.switch_vertex(*this).vid(*this);
        if (!allowed_contact.empty()) {
            const std::set<int64_t> tu = boundary_tags_at(u), tv = boundary_tags_at(v);
            // A pair of different tags is opted out if listed; a tag paired with itself (listed as
            // (x, x), 12-06 for curiosity) means its boundary may touch itself: it is then not
            // checked at all, only the mesh and the other tags.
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
                bool ok = true;
                if (tags.empty()) {
                    m_t_ops_entity.local() = -2; // no tag: the mesh alone
                    ok = substructure_link_condition(e);
                }
                for (const int64_t tag : tags) {
                    m_t_ops_entity.local() = tag;
                    ok = ok && substructure_link_condition(e);
                }
                m_t_ops_entity.local() = -1;
                return ok;
            }
        }
        return substructure_link_condition(e);
    };

    // A collapse keeps S full (v0.3, 12-06). S is full where every edge and face whose corners are
    // all on S is in S: Lk(k) n S = Lk(k, S) at each vertex k of S, the link condition of the edge
    // (k, c) in the mesh coned over S from c (12-06). Main's link condition reads the front, not
    // S, so it cannot see this. A collapse a -> b changes only b's star (a vertex elsewhere can
    // only leave S), so it is read there, as the collapse leaves it. Without it a collapse can
    // bring back an edge off S with both ends on S, which the next repair splits again, round
    // after round (v0.2, delta = 1.0, 12-06).
    const auto keeps_full = [&](const size_t a, const size_t b) {
        const auto gone = [&](const auto& vs) {
            return std::find(vs.begin(), vs.end(), a) != vs.end() &&
                   std::find(vs.begin(), vs.end(), b) != vs.end();
        };
        // b's star after the collapse: each face's two corners besides b, and whether it is in S.
        std::set<size_t> fids;
        for (const size_t fid : get_one_ring_fids_for_vertex(a)) fids.insert(fid);
        for (const size_t fid : get_one_ring_fids_for_vertex(b)) fids.insert(fid);
        std::vector<std::pair<std::array<size_t, 2>, bool>> star;
        bool b_on_S = false;
        for (const size_t fid : fids) {
            const auto vs = oriented_tri_vids(fid);
            if (gone(vs)) continue;
            std::array<size_t, 2> yz;
            int k = 0;
            for (const size_t v : vs) {
                if (v != a && v != b) yz[k++] = v;
            }
            const bool in_S = m_face_extra[fid].label != 0;
            star.push_back({yz, in_S});
            b_on_S = b_on_S || in_S;
        }
        if (!b_on_S) return true;
        // A vertex y of b's link is on S after the collapse iff a face at y that it keeps is in S;
        // the edge (b, y) is in S iff a face of b's star at y is.
        std::map<size_t, bool> y_on_S, edge_in_S;
        for (const auto& [yz, in_S] : star) {
            for (const size_t y : yz) {
                if (!y_on_S.count(y)) {
                    bool on = false;
                    for (const size_t fid : get_one_ring_fids_for_vertex(y)) {
                        if (m_face_extra[fid].label != 0 && !gone(oriented_tri_vids(fid))) {
                            on = true;
                            break;
                        }
                    }
                    y_on_S[y] = on;
                }
                edge_in_S[y] = edge_in_S[y] || in_S;
            }
        }
        for (const auto& [yz, in_S] : star) {
            if (!in_S && y_on_S[yz[0]] && y_on_S[yz[1]]) return false;
        }
        for (const auto& [y, in_S] : edge_in_S) {
            if (!in_S && y_on_S[y]) return false;
        }
        return true;
    };

    // Each stage's operations run through main's scheduler (wmtk::run_pass()) with main's lock
    // for an operation that changes connections (PassLock::EdgeRing: the two-rings of both ends
    // of its edge). No operation here reads or writes further: the link condition reads the
    // stars of its edge's ends; a whole join of x writes x's star and its S neighbours' and
    // reads their stars and the faces across their edges, all in x's two-ring; keeps_full()
    // reads the stars of b's neighbours. num_threads 0: serially, in the list's order (priority
    // minus the rank), the order of the loop this replaced. Each listed edge is tried at most
    // once (`tried`). An operation that changed connections, kept or undone, retired every
    // operation queued on a face it touched (TriMesh bumps the face's hash): the untried listed
    // edges on the faces at its ends and their neighbours are queued again. Not screened
    // (ExecutePass::screen_before_commit): an operation here changes the mesh before it knows it
    // stands (a refused join is undone), which a lock-free dry run may not. op(a, b) returns
    // whether it changed connections.
    const auto run_each = [&](const std::string& name,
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
            const auto e = try_tuple_from_edge({{a, b}});
            if (e.has_value()) ops.emplace_back(name, std::get<0>(e.value()));
        }
        wmtk::run_pass(
            *this,
            wmtk::PassLock::EdgeRing,
            "",
            [&](wmtk::ExecutePass<wmtk::TriOptimizerMesh>& ex, wmtk::TriOptimizerMesh& m) {
                ex.screen_before_commit = false;
                ex.priority = [&](const wmtk::TriOptimizerMesh&, wmtk::Op, const Tuple& t) {
                    return -double(rank_of(t));
                };
                ex.renew_neighbor_tuples =
                    [](const wmtk::TriOptimizerMesh&, wmtk::Op o, const std::vector<Tuple>& ts) {
                        std::vector<std::pair<wmtk::Op, Tuple>> out;
                        for (const Tuple& t : ts) out.emplace_back(o, t);
                        return out;
                    };
                ex.edit_operation_maps[name] =
                    [&](wmtk::TriOptimizerMesh&,
                        const Tuple& t) -> std::optional<std::vector<Tuple>> {
                    const size_t k = rank_of(t);
                    if (k == list.size() || tried[k].exchange(1)) return {};
                    const size_t a = list[k][0], b = list[k][1];
                    if (!op(a, b)) return {};
                    std::set<size_t> around;
                    for (const size_t v : {a, b}) {
                        if (!tuple_from_vertex(v).is_valid(*this)) continue;
                        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                            for (const size_t q : oriented_tri_vids(fid)) around.insert(q);
                        }
                    }
                    std::set<size_t> faces;
                    std::vector<Tuple> again;
                    for (const size_t v : around) {
                        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                            if (!faces.insert(fid).second) continue;
                            for (int j = 0; j < 3; ++j) {
                                const Tuple e = tuple_from_edge(fid, j);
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

    // Main's set-up of the front's tracking (prepare_front(): label_offset_boundary()), kept from
    // here on by track_face() at every label change.
    prepare_front();
    report("tops_start", "");
    const int max_rounds = m_offset_params.max_rounds;
    // Step 5's state across rounds (the engine's across iterations, as TriOptimizerMesh::optimize()
    // starts it): the last round's max AMIPS and the rounds left before refining again.
    double prev_max_q = std::numeric_limits<double>::infinity();
    int refine_cooldown = m_params.stuck_refine_cooldown;
    std::atomic<size_t> flip_logged{0}; // disagreement lines of the direct flip check, capped
    std::atomic<size_t> hint_logged{0}; // lines for x the direct check allows but H_int refuses
    std::atomic<size_t> rule_logged{0}; // lines for x on T where Rule B and per corner differ
    std::atomic<size_t> ca_logged{0}; // the same for the contact-aware check (LOG-ONLY, 12-09)
    // EXPERIMENTAL_t_ops_vertex_take (12-10, step 3's take_pass()): why a far end of a take is
    // refused (kNoRoot to kSigmaOneSide), and how a take at s ends (kWhole to kBlocked). Counted
    // per pass and per round (TakeCounts); a take that takes nothing is logged, capped.
    enum TakeWhy {
        kKept,
        kNoRoot,
        kWall,
        kOnSigma,
        kXNotOneArc,
        kXWeld,
        kXOnT,
        kSigmaOneSide,
        kPastLayer,
        kWhole,
        kPartial,
        kWallAtS,
        kNotOneArc,
        kOffE,
        kSigmaAtS,
        kBlocked,
        kTakeWhyCount
    };
    const std::array<const char*, kTakeWhyCount> take_why_name = {
        {"kept",
         "no root on the edge",
         "on the domain wall",
         "on a tracked set the band may not touch, s off it",
         "x's link meets S' off one arc",
         "a face x would join in a weld region",
         "a tracked set the band may not touch on x's arc",
         "sigma, its faces reached from one side",
         "past the layer of Σ (f > 1/2), s off Σ",
         "whole",
         "partial",
         "s on the domain wall",
         "s's faces off S not one arc",
         "S meets s's link off E",
         "s on a tracked set the band may not touch, which does not cross the front there",
         "every face blocked"}};
    struct TakeCounts
    {
        std::array<size_t, kTakeWhyCount> n{}; // far ends refused, and takes ended, by why
        size_t splits = 0, faces = 0, row_s = 0, root_differs = 0;
        size_t off_e_vertices = 0; // kOffE: the far ends on S, summed
        size_t off_e_edges = 0; // and the edges of s's outside arc in S
        size_t fan_faces = 0; // faces taken with a far end that joined, its front fan
        size_t after_not_one_arc = 0; // LOG-ONLY: s's link not one arc of S after a take
        size_t after_x_not_full = 0; // LOG-ONLY: a joined far end not one arc of S, or not full
        size_t resettled = 0; // walks made again with ref the take the last walk made
        size_t after_x_inside = 0; // LOG-ONLY: a joined far end inside S after the take (valid)
        size_t fan_skipped = 0; // LOG-ONLY: fan faces whose far edge is off S at the commit
        void add(const TakeCounts& o)
        {
            for (size_t i = 0; i < n.size(); ++i) n[i] += o.n[i];
            splits += o.splits;
            faces += o.faces;
            row_s += o.row_s;
            root_differs += o.root_differs;
            off_e_vertices += o.off_e_vertices;
            off_e_edges += o.off_e_edges;
            fan_faces += o.fan_faces;
            after_not_one_arc += o.after_not_one_arc;
            after_x_not_full += o.after_x_not_full;
            resettled += o.resettled;
            after_x_inside += o.after_x_inside;
            fan_skipped += o.fan_skipped;
        }
    };
    std::atomic<size_t> take_logged{0}; // lines for takes that take nothing, capped
    // LOG-ONLY (12-10, EXPERIMENTAL_t_ops_vertex_take): where the last converged test found a
    // front vertex that can advance (positions: the round's consolidate_mesh() renumbers the
    // vertices), the first 10, and what the next round's first take pass did there.
    std::vector<Vector2d> can_at_test;
    // From here to take_plan(): read by step 3 and, under EXPERIMENTAL_t_ops_vertex_take, by
    // the round's converged test (12-10) and under EXPERIMENTAL_t_ops_keep_cannot_advance by the
    // remeshing steps (m_t_ops_can_advance below), so before the round loop. They read the mesh
    // alone. Whether the edge (p, q) of face fid is on the front: the face across it is in S.
    const auto on_front = [&](const size_t fid, const size_t p, const size_t q) {
        for (const size_t g : get_one_ring_fids_for_vertex(p)) {
            if (g == fid) continue;
            const auto vs = oriented_tri_vids(g);
            if (std::find(vs.begin(), vs.end(), q) != vs.end()) return m_face_extra[g].label != 0;
        }
        return false;
    };
    const auto edge_from = [&](const size_t a, const size_t b) {
        Tuple e = get_tuple_from_edge(simplex::Edge(a, b));
        if (e.vid(*this) != a) e = e.switch_vertex(*this);
        return e;
    };
    // A tracked edge other than the front: its two faces' tags differ in more than the
    // band's output tags and ambient, or it carries tags of its own. LOG-ONLY (12-08).
    // strict (LOG-ONLY, 12-09): T only the tracked sets the band may not touch, the tags
    // EXPERIMENTAL_t_ops_allow_contact pairs with an output tag of the band left out.
    const auto paired_with_band = [&](const std::set<std::array<int64_t, 2>>& pairs) {
        CellTag g;
        for (const auto& pr : pairs) {
            if (out_ids.count(pr[0])) g.insert(pr[1]);
            if (out_ids.count(pr[1])) g.insert(pr[0]);
        }
        return g;
    };
    const CellTag contact_tags = paired_with_band(allowed_contact);
    // The tags of contact type "weld" with an output tag of the band (12-10): the vertex
    // take takes no face of theirs (DESIGN.md "Regions and tracked sets").
    CellTag weld_tags = paired_with_band(weld_contact);
    // EXPERIMENTAL_t_ops_no_march (12-10, Uday 17:00: "a region with contact none never has its
    // cells taken"): the faces of a tag the band has no contact entry with are refused as a weld
    // region's are; the band then touches such a region only where the crossing it starts with
    // moves (Rule B). MEASURED before (dd_regions, no march): 53 band faces inside tag_1, grown
    // from the part of the input inside it.
    if (m_offset_params.t_ops_no_march) {
        for (const auto& [name, id] : m_tag_name_to_id) {
            if (id != 0 && !out_ids.count(id) && !contact_tags.count(id)) weld_tags.insert(id);
        }
    }
    const auto rest_tags = [&](const size_t fid, const bool strict) {
        CellTag g = m_face_attribute[fid].tags;
        for (const int64_t id : out_ids) g.erase(id);
        if (strict) {
            for (const int64_t id : contact_tags) g.erase(id);
        }
        g.erase(0);
        return g;
    };
    const auto edge_on_T = [&](const size_t a, const size_t b, const bool strict) {
        const std::vector<size_t> fs = get_incident_fids_for_edge(a, b);
        if (fs.size() != 2) return false; // the domain wall
        CellTag own = edge_own_tags_held(edge_from(a, b));
        if (strict) {
            for (const int64_t id : contact_tags) own.erase(id);
            // EXPERIMENT kca10 (12-10), the vertex take only, as 3D's (which says what measured
            // it): an edge on the boundary of a region the band may touch (its two faces differ
            // in a contact tag) is no T by tags of its own.
            if (m_offset_params.t_ops_vertex_take) {
                const CellTag& g1 = m_face_attribute[fs[0]].tags;
                const CellTag& g2 = m_face_attribute[fs[1]].tags;
                for (const int64_t id : contact_tags) {
                    if (g1.count(id) != g2.count(id)) own.clear();
                }
            }
        }
        return rest_tags(fs[0], strict) != rest_tags(fs[1], strict) || !own.empty();
    };
    const auto T_nbrs = [&](const size_t v, const bool strict) {
        std::set<size_t> ring;
        for (const size_t g : get_one_ring_fids_for_vertex(v)) {
            for (const size_t u : oriented_tri_vids(g)) {
                if (u != v) ring.insert(u);
            }
        }
        std::vector<size_t> n;
        for (const size_t u : ring) {
            if (edge_on_T(v, u, strict)) n.push_back(u);
        }
        return n;
    };
    // trace_root(): the sphere trace from u towards x, see trace_t() in step 3 (hoisted for
    // the vertex take's converged test, 12-10).
    const auto trace_root = [&](const size_t u, const size_t x) {
        Vector2d p;
        size_t steps = 0;
        Rational fraction;
        if (!sphere_trace_on_edge(
                [&](const Vector2d& q) { return bx->distance(q); },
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
    // ---- EXPERIMENTAL_t_ops_vertex_take (12-10): the vertex take, the agreed 2D design of
    // offset-runs/loop_v01_cpp_2026-12-06/vertex_take/DESIGN.md, the part above its `---`
    // line, whose sections are cited by name below; argued on paper, not proven or
    // measured. It replaces pass() in the loop below; the releases stay. A front vertex s
    // more than tol inside the level set takes all or part of K, its faces off S, in one
    // decision read from the mesh before any split (the take rule, "Revision 12-10"), where
    // pass() decides edge by edge. The front is the code's, as pass()'s: the edges
    // between S and the faces off it (Uday 12-10).
    //
    // s's outside arc: the vertices a = v[0], ..., v[n] = b of s's link in K, in order,
    // f[i] (1 <= i <= n) the face (s, v[i - 1], v[i]). a and b are s's front neighbours,
    // on S; v[1..n-1] are the far ends. Empty where K is not one arc: no face (s inside
    // S), all of s's star (s off S), or several arcs (S touching itself at s, which the
    // march does not make and the take rule below keeps out).
    struct Arc
    {
        std::vector<size_t> v, f; // f[0] unused
    };
    const auto outside_arc = [&](const size_t s) {
        std::map<size_t, std::vector<size_t>> at; // a link vertex -> its faces in K
        size_t nf = 0;
        for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
            if (m_face_extra[fid].label != 0) continue;
            ++nf;
            for (const size_t v : oriented_tri_vids(fid)) {
                if (v != s) at[v].push_back(fid);
            }
        }
        std::vector<size_t> ends;
        for (const auto& [v, fs] : at) {
            if (fs.size() > 2) return Arc{};
            if (fs.size() == 1) ends.push_back(v);
        }
        if (ends.size() != 2) return Arc{};
        Arc arc{{ends[0]}, {size_t(-1)}};
        while (arc.v.back() != ends[1] && arc.f.size() <= nf) {
            const std::vector<size_t>& fs = at[arc.v.back()];
            const size_t fid = fs[0] != arc.f.back() ? fs[0] : fs[1];
            for (const size_t v : oriented_tri_vids(fid)) {
                if (v != s && v != arc.v.back()) {
                    arc.v.push_back(v);
                    break;
                }
            }
            arc.f.push_back(fid);
        }
        if (arc.f.size() != nf + 1) return Arc{};
        return arc;
    };
    // The take rule's count (DESIGN.md "Revision 12-10", take_rule_2d.png): S's simplices
    // on s's link off E, E the arc of s's link in S's faces at s (from a to b): the far
    // ends on S, and the edges (v[i - 1], v[i]) in S (the face across from f[i] in S,
    // on_front()). Both 0: s's link meets S in E alone.
    const auto off_e = [&](const Arc& arc) {
        std::array<size_t, 2> n{}; // far ends, edges
        for (size_t j = 1; j + 1 < arc.v.size(); ++j) n[0] += onS(arc.v[j]);
        for (size_t i = 1; i < arc.v.size(); ++i) {
            n[1] += on_front(arc.f[i], arc.v[i - 1], arc.v[i]);
        }
        return n;
    };
    // Whether a face of F (in()) has the vertices p and q (q = p: has p), i.e. whether
    // the edge (p, q), or the vertex p, lies in F's closure.
    const auto in_closure =
        [&](const size_t p, const size_t q, const std::function<bool(size_t)>& in) {
            for (const size_t g : get_one_ring_fids_for_vertex(p)) {
                if (!in(g)) continue;
                const auto vs = oriented_tri_vids(g);
                if (std::find(vs.begin(), vs.end(), q) != vs.end()) return true;
            }
            return false;
        };
    // The edge of face fid opposite x: x's link edge in fid.
    const auto opposite = [&](const size_t fid, const size_t x) {
        std::array<size_t, 2> e{};
        size_t k = 0;
        for (const size_t y : oriented_tri_vids(fid)) {
            if (y != x) e[k++] = y;
        }
        return e;
    };
    // The part of x's link in the closure of F (in()), x off the domain wall: its
    // vertices, each with its number of edges in that part, and its edges; m, the link's
    // size (a cycle of m vertices and m edges). One arc: one more vertex than edges, and
    // fewer edges than m; the whole cycle: m edges.
    struct LinkPart
    {
        std::map<size_t, int> deg;
        std::vector<std::array<size_t, 2>> edges;
        size_t m = 0;
        bool one_arc() const { return deg.size() == edges.size() + 1 && edges.size() < m; }
    };
    const auto link_part = [&](const size_t x, const std::function<bool(size_t)>& in) {
        LinkPart lp;
        for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
            ++lp.m;
            const std::array<size_t, 2> e = opposite(fid, x);
            for (const size_t y : e) {
                if (in_closure(y, y, in)) lp.deg.emplace(y, 0);
            }
            if (!in_closure(e[0], e[1], in)) continue;
            lp.edges.push_back(e);
            ++lp.deg[e[0]];
            ++lp.deg[e[1]];
        }
        return lp;
    };
    // The decision at s, read from the mesh alone. Per far end j: kind[j], 0 joins unsplit
    // (its root at t >= 1), 1 split at t[j], 2 no root found; why[j], kKept or what refuses
    // it. Per face i: weld[i], taken[i]. fan: the front fans' faces (x, and x's link edge in
    // the face), in the order their far ends were accepted. sigma: the place on the arc of
    // s's vertex on a tracked set the band may not touch (0: s on none). s_why: why s takes
    // nothing before any walk. c: the plan's counts.
    struct TakePlan
    {
        Arc arc;
        std::vector<int> kind, why;
        std::vector<double> t;
        std::vector<char> weld, taken;
        std::vector<std::array<size_t, 3>> fan;
        size_t sigma = 0;
        int s_why = kKept;
        TakeCounts c;
    };
    const auto take_plan = [&](const size_t s) {
        TakePlan p;
        // s on the domain wall takes nothing (Uday 12-10): its link is no cycle, and the
        // design sets the wall aside.
        if (frozen(s)) {
            p.s_why = kWallAtS;
            return p;
        }
        p.arc = outside_arc(s);
        if (p.arc.v.size() < 2) {
            p.s_why = kNotOneArc;
            return p;
        }
        // The take rule (DESIGN.md "Revision 12-10", take_rule_2d.png; Uday 12-10): s
        // takes its faces off S only if s's link meets S in one arc E and in nothing else
        // (off_e()). Then the faces taken meet S exactly in the arc a-s-b, a disk glued
        // along an arc, and the topology of S, O and the outside is unchanged. S stays full
        // at the far ends that join by the rule for them below (their front fans); a far
        // end next to another part of S is refused there: the front stops one edge from
        // that part. Read before any split.
        const std::array<size_t, 2> oe = off_e(p.arc);
        if (oe[0] + oe[1] > 0) {
            p.s_why = kOffE;
            p.c.off_e_vertices = oe[0];
            p.c.off_e_edges = oe[1];
            return p;
        }
        const std::vector<size_t>& v = p.arc.v;
        const size_t n = v.size() - 1;
        std::map<size_t, size_t> place; // an arc vertex -> its place on the arc
        for (size_t m = 0; m <= n; ++m) place[v[m]] = m;
        const auto far_end = [&](const size_t y) { // y's place if a far end, else 0
            const auto it = place.find(y);
            return it == place.end() || it->second == n ? size_t(0) : it->second;
        };
        p.kind.assign(n + 1, 0);
        p.why.assign(n + 1, kKept);
        p.t.assign(n + 1, 0.);
        p.weld.assign(n + 1, 0);
        p.taken.assign(n + 1, 0);
        // The roots ("Roots, not inside/outside"; Uday 12-10: trace every edge for the
        // first exit, with HEAD's tolerance): x within tol of the level set joins unsplit,
        // as in pass(); else the trace from s towards x (trace_root()) decides: its point
        // on the edge splits (s, x) there, and where it leaves the edge x joins unsplit, x
        // then inside. x beyond with no point found is refused. HEAD's rule reads d at x
        // alone (inside_or_on()) and joins an x inside whose edge the trace finds reaching
        // the level set first: the splits made so are counted (take_commit(),
        // root_differs).
        for (size_t j = 1; j < n; ++j) {
            if (on_level_set(v[j])) continue;
            const double t = trace_root(s, v[j]);
            if (t > 0.) {
                p.kind[j] = 1;
                p.t[j] = t;
            } else if (!(dist(v[j]) < delta)) {
                p.kind[j] = 2;
                p.why[j] = kNoRoot;
            }
        }
        // A face of K that carries a weld tag is refused: the band may touch that region's
        // boundary but takes none of its faces ("Regions and tracked sets", weld).
        for (size_t i = 1; i <= n; ++i) {
            for (const int64_t id : m_face_attribute[p.arc.f[i]].tags) {
                if (weld_tags.count(id)) p.weld[i] = 1;
            }
        }
        // T (DESIGN.md's Sigma): the tracked sets the band may not touch, as one set, as
        // flip_direct() reads them (T_nbrs(), edge_on_T(), strict: every tag but those
        // EXPERIMENTAL_t_ops_allow_contact pairs with an output tag of the band),
        // "Regions and tracked sets", contact none. s on T: Rule B of flip_proof_draft.md
        // with s and x swapped. T crosses the front at s: of its two edges at s one goes
        // into S and one into K, to sigma, a far end inside the arc (not a or b) or the
        // split point on its edge; T is a curve at sigma and meets the arc nowhere else (a
        // split far end leaves the arc for its split point, on T only if s is); sigma's
        // two faces are both taken or neither (the walk below). Any other T at s, touching
        // the front without crossing it or a junction of T, and s takes nothing. s off T:
        // a far end on T that would join is refused.
        const std::vector<size_t> sT = T_nbrs(s, true);
        if (!sT.empty()) {
            bool ok = sT.size() == 2;
            for (const size_t y : sT) {
                if (!place.count(y)) continue; // its edge from s goes into S
                if (p.sigma != 0 || far_end(y) == 0) ok = false;
                p.sigma = far_end(y);
            }
            ok = ok && p.sigma != 0;
            if (ok && p.kind[p.sigma] != 1) ok = T_nbrs(v[p.sigma], true).size() == 2;
            for (size_t m = 0; ok && m <= n; ++m) {
                if (m != p.sigma && p.kind[m] != 1 && !T_nbrs(v[m], true).empty()) ok = false;
            }
            if (!ok) {
                p.s_why = kSigmaAtS;
                return p;
            }
        }
        // A far end that would join is refused on the domain wall (Uday 12-10); on T with s
        // off it, by Rule B at x in judge() (kca9).
        // EXPERIMENTAL_t_ops_gap_no_split (12-10, Uday away; a new split refusal to be agreed): a
        // far end on T to be split too, s off T. Its split point w is placed by the level set
        // alone, and the face (w, x, y) off S beside it is what keeps the band off T there. x is
        // held (a region boundary) and may not join, so no step can reshape that face.
        // MEASURED (vtake4, kca3, kca5; scene 1.2, both smoothing settings): the take split
        // (156, 170) at its root 0.015 delta from 170 on R3's boundary; the face (366, 155, 170)
        // had AMIPS 35, to the end. With the refusal the band stops one face short of T there, as
        // where it meets itself (contact none), and that face is the mesh's. The length splits
        // are not refused (gap1 refused them too: refusing a due split can keep the split pass
        // from ending, kca2's hang).
        for (size_t j = 1; j < n; ++j) {
            if (p.kind[j] == 1 && m_offset_params.t_ops_gap_no_split && sT.empty() &&
                !T_nbrs(v[j], true).empty()) {
                p.why[j] = kOnSigma;
            }
            // EXPERIMENTAL_t_ops_sigma_layer (12-10, Uday away; a new refusal to be agreed): O
            // stays in f <= 1/2 (VertexExtra2d::m_sigma_f). With s off Σ, the point a far end adds
            // to S, x joining or the split point w = s + t (x - s), has f <= 1/2; x on Σ (f = 1)
            // joining is Rule B's (judge()). MEASURED without it (scene 1.2): the take split
            // (199, 149), 149 on R3, at w 0.03 from R3, past the layer; remeshing undid it every
            // round (rounds 7-15, not converged); with the take's refusals all read, S reached
            // 0.0003 from R3 and max AMIPS 59.7.
            if (m_offset_params.t_ops_sigma_layer && sT.empty() && p.why[j] == kKept &&
                p.kind[j] != 2) {
                const double fs = m_vertex_extra[s].m_sigma_f, fx = m_vertex_extra[v[j]].m_sigma_f;
                const bool past =
                    p.kind[j] == 1 ? fs + p.t[j] * (fx - fs) > 0.5 : fx > 0.5 && fx < 1.;
                if (past) p.why[j] = kPastLayer;
            }
            if (p.kind[j] != 0) continue;
            if (frozen(v[j])) {
                p.why[j] = kWall;
            }
            // A far end on T with s off T that would join is judged by Rule B at x in judge()
            // below (EXPERIMENT kca9, 12-10), not refused here.
        }
        const auto kept = [&](const size_t m) { return m == 0 || m == n || p.why[m] == kKept; };
        const auto takeable = [&](const size_t i) { return !p.weld[i] && kept(i - 1) && kept(i); };
        // A far end x that joins unsplit joins with its front fan (12-10): every face of x
        // off S' whose edge opposite x is in S'. x may join only if its link meets S' in one
        // arc and nothing else (link_part_in()): then its fan meets S' in an arc of its
        // boundary, a disk glued along an arc, and S stays full at x. S' is S as it stands
        // when x joins, the gluing argument being sequential: first s's faces taken (ref),
        // each piece a disk glued along (s, a) or (s, b) (the rule at s above), then the
        // fans in walk order (judge(), from a first, then from b; take_commit() adds them in
        // that order). So S' = S, ref and the fans accepted before x (acc), and ref is the
        // take made, not every face of K takeable: settle() walks again with ref the faces the
        // last walk took until the two agree (ref only shrinks: the walk takes no face off
        // ref). Read with every takeable face, a far end whose face beyond it is then left out
        // could join with a fan face across that face's far edge, glued at x alone (12-10).
        // Read without the fans, two far ends next to one vertex u on S could each pass and
        // leave the face (x, x', u) out of S with its three edges in S (argued 12-10).
        // MEASURED (vtake2, 12-10), with the rule at s alone: a far end joined next to
        // another part of S, the repair split the edge between them, the next take took the
        // split point, and the gap halved every round; the repair added more vertices each
        // round (c_shape 22, 26, ... 208 by round 15; disks 43 ... 297).
        // A split far end v[m] stands for its split point w, read before the split: w lies
        // between s and v[m], adjacent to s, v[m - 1], v[m + 1] and v[m]. Of a face of ref
        // at v[m] only the edge (s, v[m]) counts (for (s, w)), and v[m] is on S' only in the
        // links of v[m - 1] and v[m + 1], which hold w between s and v[m]; v[m] itself never
        // joins. Split points need no rule: w's link is the cycle s, v[m - 1], v[m], v[m + 1];
        // v[m] is never on S', and a neighbour on S' has its edge to s on S' (S' full), so w's
        // link meets S' in an arc through s, and w's star in S' is the cone over it.
        // Refused too: a face x would join in a weld region; x off T with a simplex of T
        // inside its arc (its two ends left out, and s with its edges, which the rule at s
        // above reads); x on T (x is sigma) with a vertex of T on its arc other than s. A
        // split far end stands for its split point, off T.
        std::vector<int> why0; // p.why before this rule
        std::vector<char> judged;
        std::set<size_t> ref, acc; // s's take; the fans accepted so far
        const auto in_ref = [&](const size_t fid) {
            return m_face_extra[fid].label != 0 || ref.count(fid) > 0 || acc.count(fid) > 0;
        };
        const auto split_place = [&](const size_t y) { // y's place if a split far end, else 0
            const size_t m = far_end(y);
            return m != 0 && p.kind[m] == 1 ? m : size_t(0);
        };
        // y on S', read in the link of x.
        const auto v_in = [&](const size_t x, const size_t y) {
            const size_t m = split_place(y);
            for (const size_t g : get_one_ring_fids_for_vertex(y)) {
                if (m_face_extra[g].label != 0 || acc.count(g) > 0) return true;
                if (ref.count(g) == 0) continue;
                if (m == 0 || x == v[m - 1] || x == v[m + 1]) return true;
            }
            return false;
        };
        // The edge (q0, q1) on S'.
        const auto e_in = [&](const size_t q0, const size_t q1) {
            const size_t m0 = split_place(q0), m1 = split_place(q1);
            for (const size_t g : get_one_ring_fids_for_vertex(q0)) {
                const auto vs = oriented_tri_vids(g);
                if (std::find(vs.begin(), vs.end(), q1) == vs.end()) continue;
                if (m_face_extra[g].label != 0 || acc.count(g) > 0) return true;
                if (ref.count(g) == 0) continue;
                if (m0 == 0 && m1 == 0) return true;
                if ((q0 == s && m0 == 0) || (q1 == s && m1 == 0)) return true;
            }
            return false;
        };
        // link_part() with S' read by v_in() and e_in().
        const auto link_part_in = [&](const size_t x) {
            LinkPart lp;
            for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                ++lp.m;
                const std::array<size_t, 2> e = opposite(fid, x);
                for (const size_t y : e) {
                    if (v_in(x, y)) lp.deg.emplace(y, 0);
                }
                if (!e_in(e[0], e[1])) continue;
                lp.edges.push_back(e);
                ++lp.deg[e[0]];
                ++lp.deg[e[1]];
            }
            return lp;
        };
        const auto on_T = [&](const size_t y) {
            return split_place(y) == 0 && !T_nbrs(y, true).empty();
        };
        const auto judge = [&](const size_t j) {
            if (p.kind[j] != 0 || p.why[j] != kKept || judged[j]) return;
            judged[j] = 1;
            const size_t x = v[j];
            const LinkPart lp = link_part_in(x);
            if (!lp.one_arc()) {
                p.why[j] = kXNotOneArc;
                return;
            }
            std::vector<size_t> fan;
            for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                if (in_ref(fid)) continue;
                const std::array<size_t, 2> o = opposite(fid, x);
                if (!e_in(o[0], o[1])) continue;
                fan.push_back(fid);
                for (const int64_t id : m_face_attribute[fid].tags) {
                    if (weld_tags.count(id)) p.why[j] = kXWeld;
                }
            }
            if (p.why[j] != kKept) return;
            // EXPERIMENT kca9 (12-10): x on T, s off T: HEAD's Rule B at x (flip_direct()'s rb),
            // read on x's arc in S' for HEAD's L: of x's two neighbours on T exactly one, y, on
            // the arc, inside it, T a curve at y, and nothing else of the arc on T (no edge, no
            // other vertex). T then crosses the front at x after the take. Else refused as before
            // (kOnSigma).
            if (sT.empty() && !T_nbrs(x, true).empty()) {
                const std::vector<size_t> xT = T_nbrs(x, true);
                std::vector<size_t> y;
                for (const size_t u : xT) {
                    if (lp.deg.count(u)) y.push_back(u);
                }
                bool ok = xT.size() == 2 && y.size() == 1 && lp.deg.at(y[0]) == 2 && on_T(y[0]) &&
                          T_nbrs(y[0], true).size() == 2;
                for (const auto& e : lp.edges) {
                    if (ok && edge_on_T(e[0], e[1], true)) ok = false;
                }
                for (const auto& [u, d] : lp.deg) {
                    if (ok && u != y[0] && on_T(u)) ok = false;
                }
                if (!ok) {
                    p.why[j] = kOnSigma;
                    return;
                }
                for (const size_t fid : fan) {
                    const std::array<size_t, 2> o = opposite(fid, x);
                    acc.insert(fid);
                    p.fan.push_back({{x, o[0], o[1]}});
                }
                return;
            }
            for (const auto& [y, d] : lp.deg) {
                if (y != s && (j == p.sigma || d == 2) && on_T(y)) p.why[j] = kXOnT;
            }
            for (const auto& e : lp.edges) {
                if (j != p.sigma && e[0] != s && e[1] != s && edge_on_T(e[0], e[1], true))
                    p.why[j] = kXOnT;
            }
            if (p.why[j] != kKept) return;
            for (const size_t fid : fan) {
                const std::array<size_t, 2> o = opposite(fid, x);
                acc.insert(fid);
                p.fan.push_back({{x, o[0], o[1]}});
            }
        };
        // The walk ("Partial takes (2D)"): from a, the faces of K in order while both
        // their far ends are kept and the face is no weld face and in ref, up to the first
        // refused, each far end judged as the walk reaches it; the same from b. A face
        // reached from neither stays outside (taking it would leave s's taken faces in two
        // pieces, row s), counted. sigma with one of its two faces taken is refused and the
        // walk made again from the start (Uday 12-10): the crossing stays at s.
        const auto walk = [&]() {
            // A far end is read again only while a face of ref is at it; one whose faces ref has
            // dropped keeps the refusal that dropped them, as 3D's walk keeps it. The take is the
            // same either way (the walk takes no face off ref); region_at(), the counts and the
            // log read the refusal. MEASURED (runs2d_nmLR, scene 1.2, 12-10): front vertex 199's
            // far end 139 was refused, the walk made again without it read it kept, so 199 was
            // not kept by the length collapse and the swap; they undid its partial take every
            // round (rounds 7-15) and the loop did not converge.
            const std::vector<int> before = p.why;
            p.why = why0;
            for (size_t j = 1; j < n; ++j) {
                if (!ref.count(p.arc.f[j]) && !ref.count(p.arc.f[j + 1])) p.why[j] = before[j];
            }
            judged.assign(n + 1, 0);
            acc.clear();
            p.fan.clear();
            std::fill(p.taken.begin(), p.taken.end(), 0);
            for (size_t i = 1; i <= n && !p.weld[i] && kept(i - 1) && ref.count(p.arc.f[i]) > 0;
                 ++i) {
                if (i < n) judge(i);
                if (!kept(i)) break;
                p.taken[i] = 1;
            }
            for (size_t i = n; i >= 1 && !p.weld[i] && kept(i) && ref.count(p.arc.f[i]) > 0; --i) {
                if (i > 1) judge(i - 1);
                if (!kept(i - 1)) break;
                p.taken[i] = 1;
            }
        };
        const auto settle = [&]() {
            p.why = why0;
            ref.clear();
            for (size_t i = 1; i <= n; ++i) {
                if (takeable(i)) ref.insert(p.arc.f[i]);
            }
            for (;;) {
                walk();
                std::set<size_t> made;
                for (size_t i = 1; i <= n; ++i) {
                    if (p.taken[i]) made.insert(p.arc.f[i]);
                }
                if (made == ref) break;
                ref = std::move(made);
                ++p.c.resettled;
            }
        };
        why0 = p.why;
        settle();
        if (p.sigma != 0 && p.taken[p.sigma] != p.taken[p.sigma + 1]) {
            why0[p.sigma] = kSigmaOneSide;
            settle();
        }
        for (size_t i = 1; i <= n; ++i) p.c.row_s += takeable(i) && !p.taken[i];
        for (size_t j = 1; j < n; ++j) {
            if (p.why[j] != kKept) ++p.c.n[p.why[j]];
        }
        return p;
    };
    // EXPERIMENTAL_t_ops_keep_cannot_advance (12-10, Uday away; to be agreed): the length
    // collapses and the swaps keep every front vertex that cannot advance next to a region so. A
    // front vertex more than tol inside the level set can advance when its take takes a face (the
    // converged test's reading); the loop has converged when none can. It is next to a region when
    // its take refuses something for a region (region_at()): s on the domain wall, or on T where
    // T does not cross the front there; a far end on the wall, on T with s off it, at a weld
    // region, or sigma reached from one side; a face in a weld region. Regions are fixed by
    // construction and no remeshing step moves one: what a step opens to the take there is a new
    // vertex or edge between the vertex and the region, or a take a collapse has just undone, which
    // the take makes again and the collapse undoes again. Each step marks those vertices as it
    // starts (mark_cannot_advance()); an operation after which a marked vertex within two edges of
    // the faces it made can advance is rolled back (t_ops_cannot_advance_kept()). MEASURED (gap1,
    // scene 1.5, smoothing off, rounds 10-15): front vertex 22 (0.22 delta inside, its other faces
    // at the domain wall) took part of its link every round, splitting (22, 11) at w on the level
    // set; the length collapse w -> 223 (both on the level set) removed the face taken, and a swap
    // of two faces off S made the edge (22, 11) again: 22 could advance at every test, and the loop
    // never converged. MEASURED (kca3, the rule only where every refusal comes from a region, 3D
    // ds_0.15, smoothing off): the same at vertex 2326 (0.33 delta inside; far ends refused at T
    // twice and for their links twice), its cells in S 12 after its take and 11 after the length
    // collapse, then the swaps let it advance; 15 rounds, not converged (2 with this rule).
    // A vertex with no refusal from a region is not kept: its stop is the mesh's, which remeshing
    // is there to clear. MEASURED (kca1, every vertex that cannot advance kept, 3D smoothing off):
    // screw15_out (no region) stopped converging (7 vertices 0.97 delta inside, max AMIPS 241; 3
    // rounds without the rule), as the swaps that let the 13 vertices round 1 left unable to
    // advance (far ends whose link meets S' in two pieces) advance were refused.
    // Not a rule against the collapse that undoes the take: it is a quality repair the take cannot
    // see. MEASURED (kca4, a collapse with both ends on the level set refused when it removed a
    // face of S at a front vertex off it): scene 1.5, smoothing off, kept max AMIPS at 11.5 (stop
    // 10) for 15 rounds, 8 such refusals a round; refusing the swap instead, 7.8 in 2 rounds.
    // Not the length splits. The split pass runs longest edge first and ends because each
    // triangle's longest due edge is split. With that edge refused, the other edges of its
    // triangles are split instead: each split halves the triangle at the refused edge, and the
    // two edges from its ends to the triangle's third vertex still sum to more than the refused
    // edge, so one of them stays due while the refused edge is more than twice the length gate,
    // and the pass need not end (argued). MEASURED (kca2, the rule at the length splits alone,
    // scene 1.2, smoothing off): round 5's length split did not end (killed after 11 minutes at
    // 100% CPU; sampled: splits in progress, each reading the rule's takes; the process growing),
    // after round 4's refinement lowered the sizing at 3 vertices and queued a forced split. The
    // length split's own cycle (a midpoint between a stopped vertex and its stop, joined by the
    // take) is the collapse rule's: the collapse that removed it moved the front away from the
    // level set.
    const bool keep_cannot_advance =
        m_offset_params.t_ops_vertex_take && m_offset_params.t_ops_keep_cannot_advance;
    const auto front_inside = [&](const size_t x) {
        bool in = false, out = false;
        for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
            (m_face_extra[fid].label != 0 ? in : out) = true;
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
    // The hooks read beyond the pass lock (PassLock::EdgeRing: the two-rings of the edge's ends):
    // take_plan() at a marked vertex up to two edges from what the operation made reads that
    // vertex's two-ring. So while a vertex is marked the step runs serially (NUM_THREADS 0 for its
    // pass); at num_threads 0 nothing changes. MEASURED (kca7, num_threads 4, scene 1.0, smoothing
    // off): "Invalid Tuple ... vertices 180, 180" in round 1's length collapse.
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
    // EXPERIMENTAL_t_ops_sigma_layer (12-10, Uday; DESIGN.md revision 17:41): the repair's part
    // for Σ, the cells of the tags the band has no contact entry with and the tracked edges of
    // those tags (rest_tags(), edge_on_T(), strict). Σ is made simplicially embedded (the shared
    // embedding), f set to 1 on Σ and 0 on the vertices the embedding made (VertexExtra2d::
    // m_sigma_f), then every edge with f > 1/2 at one end and f < 1/2 at the other is split where
    // f = 1/2, the layer. After the first repair that is each edge from Σ at its midpoint. The
    // cells with no vertex on Σ are then f <= 1/2, which has the connectivity of the domain minus
    // Σ (Σ full: f >= 1/2 is a derived neighbourhood of Σ; ARGUED), so a take can pass between two
    // parts of Σ one edge apart (gap2d: every cell between two squares had its vertices on them).
    // An edge from Σ to a layer vertex crosses no level and is not split again: embedding S ∪ Σ
    // instead halves O's distance to Σ at every repair (sigma_repair_2d.png, top row). Returns the
    // vertices added.
    const auto sigma_layer = [&]() {
        const auto sigma_face = [&](const size_t fid) { return !rest_tags(fid, true).empty(); };
        const auto sigma_vertex = [&](const size_t v) {
            for (const size_t f : get_one_ring_fids_for_vertex(v)) {
                if (sigma_face(f)) return true;
            }
            return !T_nbrs(v, true).empty();
        };
        const auto sigma_edge = [&](const size_t a, const size_t b) {
            for (const size_t f : get_incident_fids_for_edge(a, b)) {
                if (sigma_face(f)) return true;
            }
            return edge_on_T(a, b, true);
        };
        const wmtk::utils::TriComplex K{
            sigma_vertex,
            [&](const Tuple& e) {
                return sigma_edge(e.vid(*this), e.switch_vertex(*this).vid(*this));
            },
            [&](const Tuple& f) { return sigma_face(f.fid(*this)); }};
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
            // No cut at a vertex of S (12-10, Uday "ok"): there S already crosses Σ, and the
            // crossing moves with the front (Rule B). MEASURED (dd_regions, the input disk across
            // tag_1's boundary): cutting there stopped the crossing 0.72 δ short of the level set
            // (3 front vertices short, 0 without the layer); without it, 0 short, and the other
            // 23 2D cases unchanged from the layer that cuts everywhere.
            if (m_vertex_extra[y].label != 0) continue;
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
        if (st.faces_split + st.edges_split + cut.size() > 0) {
            logger().info(
                "\t[t_ops] sigma layer: the embedding of Σ split {} faces and {} edges; {} edges "
                "cut where f = 1/2",
                st.faces_split,
                st.edges_split,
                cut.size());
        }
        return get_vertices().size() - before;
    };
    for (int round = 1; round <= max_rounds; ++round) {
        partition_mesh_morton(); // ids change at consolidate_mesh(); a no-op at num_threads 0
        // ---- smoothing (12-08; Uday 12-07: on, with a key to turn it off), first in the round:
        // one pass of the engine's (smooth_all_vertices()) under TriWild's rules (m_op_rules),
        // AMIPS. A vertex in the band alone stays inside the level set and one off S alone outside
        // it, to tol (t_ops_side_excess()); a front vertex slides on the level set ("level_set",
        // smooth_front_on_level_set()) or moves as any other ("free"), and the round's releases
        // and splits put the front back on the level set before the round's check reads it. Its
        // moves are not changes for the stop at the round's end: a pass moves some vertex a
        // little nearly always, and that stop is for a round that leaves the operations nothing
        // to do. The engine's per-pass frame is off, as in the repulsion passes: report() writes
        // this stage's. MEASURED (12-08, the 24 cases at 0 / 4 / 8 threads): "level_set" converges
        // in 19 / 18 / 19 (none: 19 each), the same band topology, the worst AMIPS at convergence
        // lower in 13 / 14 / 13 (median 7.8 -> 4.9 serial); the four small shapes take 2 to 6
        // rounds more, the engine's stall test (optimization_stalled()) taking each round's
        // smoothing for progress and refining later. "free" converges in 13 / 9 / 13: 201 of its
        // 217 serial passes put front vertices off the level set, and the splits that bring them
        // back add vertices (median 1.15x) and slivers (max AMIPS above 20 in 3 / 6 / 3 runs).
        if (m_offset_params.t_ops_smooth != "off") {
            const auto front_off = [&]() {
                size_t n = 0;
                for (const Tuple& v : get_vertices()) {
                    const size_t x = v.vid(*this);
                    bool in = false, out = false;
                    for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                        (m_face_extra[fid].label != 0 ? in : out) = true;
                    }
                    if (in && out && std::abs(dist(x) - delta) > tol) ++n;
                }
                return n;
            };
            const size_t off_before = front_off();
            std::vector<Vector2d> was(vert_capacity());
            for (const Tuple& v : get_vertices()) {
                was[v.vid(*this)] = m_vertex_attribute[v.vid(*this)].m_posf;
            }
            // The engine's veto reads the stored face quality, which the loop's other operations
            // do not keep (as for the swaps below).
            for (const Tuple& f : get_faces()) {
                m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
            }
            const OpRules saved_rules = m_op_rules;
            m_op_rules = OpRules::TriWild;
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
        // ---- t_split, repair S: the simplicial embedding of S. Also at the end of step 3's
        // growth step under EXPERIMENTAL_t_ops_vertex_take (12-10). Returns the vertices added.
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

        // ---- t_split, length splits: main's gate (split_edge_is_due(): length >= 4/3 l s, s the
        // mean of the ends' sizing scalars), at the midpoint, tags carried, no energy rule (main's
        // "split: no rule"). After the repair a midpoint split keeps S full.
        // The engine's own pass (split_all_edges(), 12-07): longest edge first, the new edges
        // queued again until no edge is due, a split waiting while a longer due edge of its
        // triangles is still queued (never, serially), and step 5's forced splits (which it
        // consumes). MEASURED before, with one pass over the edges in the mesh's order: in the
        // small circle at stop_energy 10, A's worst AMIPS rose only at the length splits after each
        // refinement, 2.3 -> 3.9 -> 6.9 -> 16.3 -> 31.2 (rounds 3, 5, 7, 10): a triangle's shorter
        // edge split before its longest leaves thinner pieces.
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

        // ---- t_split, split (v0.3, 12-06): one operation per edge (u, x) with u on S and x off
        // it, taken in turn on the mesh as the ones before left it. 12-07: every t = 1 is the step
        // chain (join_chain(), pass() below), and x's end-state test is gone. The options:
        //   t < 1: the split of (u, x) at w = u + t (x - u); the band takes each face (u, f, w)
        //          whose edge (u, f) is on the front; t where d = delta on the edge (trace_t());
        //   t = 1: x joins whole: the band takes each face (x, a, b) of x whose edge (a, b) is on
        //          the front;
        // x joins whole if it is inside the level set or on it (inside_or_on(), by distance,
        // 12-07); else each edge from S to x that crosses the level set is split where d = delta.
        // Both are made of one step, the split of an edge (s, x), s on S, after which the band
        // takes each face (s, f, w) with (s, f) on the front: each joins S along (s, f), or (s, f)
        // and (s, w), its third corner new, so S's topology holds (12-06). The collapse w -> s
        // gives back the mesh and labels as they were (it removes exactly the faces taken), so the
        // step stands only if the link condition allows that collapse (the t = 0 end; it refuses an
        // s leaving the front while on a boundary the front may not leave). x joins whole by that
        // step on each edge (s, x), s on S, then the collapses of the split points into x, each
        // where the link condition allows it (the t = 1 end), retried until none is allowed; all or
        // nothing: a step that takes no face or is refused, or a split point kept out of x, undoes
        // the join. One link condition at both ends. In part (the first version of the whole join,
        // delta 0.6), x joined one of two arcs of its S neighbours (a notch's mouth before its
        // inside) and kept edges off S with both ends on S to the other: slits of outside faces
        // from A's notches to the front, the repair's additions 2 -> 202 over 10 rounds. All or
        // nothing, S stays full. Whole, not the faces at (u, x) alone: those left x joined to its
        // other S neighbours across edges off S, faces off S with every corner on S that no
        // operation reaches, which the repair split and the next joins left again, 1.65 per join
        // (v0.3 first run, delta 0.6: the band in 4 pieces after round 1, A's notches left out; the
        // repair's additions 2 -> 14062 over 15 rounds). The split goes at its best t, where E is
        // read and where w stays (no vertex moves in v0.3). In v0.2 the best t sat at t ~ 0.98, a
        // sliver beyond it: E fell all the way to t = 1 where x lay inside the target, and x joined
        // later by a collapse of its own;
        // here that is the whole join. Deciding between t = 1/2 and t = 1 alone (v0.3 at first)
        // joined a vertex at d = 0.78 (delta 0.6) from an edge whose t = 1 beat t = 1/2 though its
        // best t was 0.78, before its other edge, whose best t (0.66) beat the join, had its turn.
        std::atomic<size_t> candidates{0}, lowered{0}, splits{0}, joins{0}, refused_s{0},
            refused_split{0}, refused_into_x{0}, refused_not_full{0}, released{0},
            refused_release{0}, release_splits{0}, hint_fail{0}, hint_fail_pc_yes{0};
        // The direct flip check against the per-corner chain (flip_direct() below), per x handed
        // to join_chain(): both yes, both no, per corner yes / direct no, per corner no / direct
        // yes, not covered.
        std::array<std::atomic<size_t>, 5> flip_cmp{};
        // LOG-ONLY (12-08), each against the per-corner chain as flip_cmp (both yes, both no, per
        // corner yes / check no, per corner no / check yes): x off T, the direct check with H_int
        // and L off the wall (cmp_off), and with Rule B's clause too (cmp_off_b); x on T, Rule A
        // (cmp_ra) and Rule B (cmp_rb), each with (a), (b), H_int and L off the wall.
        std::array<std::atomic<size_t>, 4> cmp_off{}, cmp_off_b{}, cmp_ra{}, cmp_rb{};
        // LOG-ONLY (12-09), the same with T only the tracked sets the band may not touch (every
        // tag but those EXPERIMENTAL_t_ops_allow_contact pairs with an output tag of the band):
        // x off such a T, + Rule B's clause on them (cmp_ca_off); x on one, Rule B (cmp_ca_on).
        std::array<std::atomic<size_t>, 4> cmp_ca_off{}, cmp_ca_on{};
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
            // The split of (s, x) at w = s + t (x - s), the faces' labels and tags carried. Returns
            // w.
            const auto split_at = [&](const size_t s, const size_t x, const double t) {
                const Tuple e = edge_from(s, x);
                // Serially the storage grows here (a join splits several edges, the scheduler
                // reserved for one); in parallel the round's slots were reserved before it.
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
            // The step: split (s, x) at w = s + t (x - s), the band takes each (s, f, w) with (s,
            // f) on the front; kept if it took a face and the link condition allows w -> s, else
            // undone. Returns w, or size_t(-1) if undone.
            const auto split_take = [&](const size_t s, const size_t x, const double t) {
                const size_t w = split_at(s, x, t);
                bool took = false;
                for (const size_t fid : get_one_ring_fids_for_vertex(w)) {
                    const auto vs = oriented_tri_vids(fid);
                    if (std::find(vs.begin(), vs.end(), s) == vs.end()) continue;
                    size_t f = 0;
                    for (const size_t v : vs) {
                        if (v != s && v != w) f = v;
                    }
                    if (on_front(fid, s, f)) {
                        add_band(fid);
                        took = true;
                    }
                }
                if (took && !link_ok(edge_from(w, s))) {
                    ++refused_s;
                    took = false;
                }
                if (!took) {
                    collapse(w, s);
                    return size_t(-1);
                }
                return w;
            };
            // EXPERIMENT (12-08, per_corner): x joins whole one corner at a time, all or nothing.
            // For each neighbour s of x on S, in id order, the step at s (split_take(s, x, 1/2)),
            // then at once the collapse of its split point into x if the link condition allows it,
            // else back into s; sweeps repeat until one keeps no step. Each step's collapse undoes
            // its own split, so any order is allowed: the link condition alone decides which corner
            // goes next. A refused split skips that corner. split_take() with x on S counts a face
            // already in the band as taken (on_front() reads the face across, not the face itself),
            // so a corner is stepped only while a face (s, x, a) off S has (s, a) on the front.
            // MEASURED (scene delta 1.0, round 1, x 69): without that, the steps at 258 and 259
            // each re-took face (258, x, 259), kept, forever.
            // 0 if x ends whole (no face of x off S has its opposite edge on the front) and on S;
            // 1 if no step was kept (x off S: no face of x has its opposite edge on the front, or
            // every step was refused); else 2 and x's faces get back their labels and tags. The
            // outcome is read before that undo, which leaves x off S either way.
            // MEASURED (scene delta 1.0, round 2): with whole alone, an x with no such face passed
            // as entered with nothing taken, and the pass found it again, 21832 passes in 60 s. The
            // faces at x end as they began, by their corners: a join only relabels them.
            const auto join_chain = [&](const size_t x) {
                const auto corners = [&](const size_t fid) {
                    const auto vs = oriented_tri_vids(fid);
                    std::array<size_t, 3> k = {{vs[0], vs[1], vs[2]}};
                    std::sort(k.begin(), k.end());
                    return k;
                };
                std::map<std::array<size_t, 3>, std::pair<int, CellTag>> was;
                std::set<size_t> nbrs;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    was[corners(fid)] = {m_face_extra[fid].label, m_face_attribute[fid].tags};
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v != x && onS(v)) nbrs.insert(v);
                    }
                }
                m_t_ops_join.local() = 1;
                for (bool progress = true; progress;) {
                    progress = false;
                    for (const size_t s : nbrs) {
                        bool open = false;
                        for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                            if (m_face_extra[fid].label != 0) continue;
                            const auto vs = oriented_tri_vids(fid);
                            if (std::find(vs.begin(), vs.end(), s) == vs.end()) continue;
                            for (const size_t a : vs) {
                                if (a != s && a != x && on_front(fid, s, a)) open = true;
                            }
                        }
                        if (!open) continue;
                        const size_t w = split_take(s, x, 0.5);
                        if (w == size_t(-1)) continue;
                        if (link_ok(edge_from(w, x))) {
                            collapse(w, x);
                            progress = true;
                        } else {
                            collapse(w, s);
                        }
                    }
                }
                m_t_ops_join.local() = 0;
                bool whole = true;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    if (m_face_extra[fid].label != 0) continue;
                    std::array<size_t, 2> f{};
                    size_t k = 0;
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v != x) f[k++] = v;
                    }
                    if (on_front(fid, f[0], f[1])) whole = false;
                }
                // EXPERIMENT (12-08, per_corner_full): a whole x must also leave S full at x
                // (t_ops_full_at()), else it is undone as above and returns 3, as 3D's
                // join_chain(). MEASURED (per_corner, repair vertices over all rounds against the
                // current loop: disks 285 vs 1, c_shape 134 vs 28): skipping corners with nothing
                // to take let x enter across an edge off S with both ends on S, which the next
                // repair split.
                const bool kept = onS(x); // x is off S on entry (pass()): a step went into x
                const bool not_full = whole && kept && !t_ops_full_at(x);
                if (not_full) whole = false;
                if (!whole) {
                    for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                        const auto it = was.find(corners(fid));
                        if (it == was.end()) {
                            log_and_throw_error("t_split: undoing the join of {}: a new face", x);
                        }
                        m_face_extra[fid].label = it->second.first;
                        m_face_attribute[fid].tags = it->second.second;
                        track_face(fid);
                    }
                }
                if (not_full) return 3;
                if (!kept) return 1;
                return whole ? 0 : 2;
            };
            // The direct flip check (12-08), LOG-ONLY: it decides nothing; pass() compares it with
            // join_chain() at every x handed to it (Uday 12-08: keep both; it becomes the default
            // once enough testing, 2D now and 3D later, shows they agree). The flip condition: x's
            // faces over F (the front edges opposite x) join S directly iff x's link part in S, L,
            // is one path and nothing else. On x's link cycle: L_E = the link edges (a, b) in a
            // face of S (exactly F, x being off S), L_V = the link vertices on S; (a) L_E is one
            // piece with |vertices on L_E| - |L_E| = 1 (a path of at least one edge; a cycle has
            // 0); (b) every vertex of L_V is on an edge of L_E (no loose vertex: the end check, S
            // full at x after the flip). Covered: x off S, not frozen (the domain wall's), on no
            // tracked edge; else not covered. Reference with figures:
            // offset-runs/loop_v01_cpp_2026-12-06/defect3_flip_check_example.py (link_part()).
            struct FlipCheck
            {
                bool covered = false, a = false, b = false, h = false;
                size_t pieces = 0, nv = 0, ne = 0;
                std::vector<size_t> loose;
                // LOG-ONLY (12-08, flip_proof_draft.md + flip_proof_check.md): w, no vertex of L
                // on the domain wall; t, at x off T, no edge or interior vertex of L on a
                // tracked set T other than the front (Rule B's clause, Proposition 4). At x on
                // T (on_t: x off S, not on the wall, on exactly two tracked edges, T a curve
                // through x): ra, Rule A (exactly one of x's two T neighbours on S, y); rb, Rule
                // B (Rule A, no other simplex of L on T, y interior to L and to T).
                bool w = false, t = false, on_t = false, ra = false, rb = false;
            };
            // Clause (b) of the direct check (flip_direct() below) on its own: the vertices of x's
            // link on S (`on`) that are not on L (`in_L`), as flip_direct() reads it with S and L
            // as they are.
            const auto loose_at = [&](const size_t x,
                                      const std::function<bool(size_t)>& on,
                                      const std::function<bool(size_t)>& in_L) {
                std::set<size_t> link;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v != x) link.insert(v);
                    }
                }
                std::vector<size_t> loose;
                for (const size_t v : link) {
                    if (on(v) && !in_L(v)) loose.push_back(v);
                }
                return loose;
            };
            const auto flip_direct = [&](const size_t x, const bool strict) {
                FlipCheck c;
                if (onS(x) || frozen(x)) return c;
                const std::vector<size_t> xT = T_nbrs(x, strict);
                if (strict ? !xT.empty() : vertex_has_tracked_edge(x)) {
                    if (xT.size() != 2) return c; // x at a junction of T or an end: out of scope
                    c.on_t = true;
                } else {
                    c.covered = true;
                }
                std::map<size_t, size_t> root; // vertex on L_E -> vertex
                const auto find = [&](size_t v) {
                    while (root[v] != v) v = root[v];
                    return v;
                };
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    std::array<size_t, 2> f{};
                    size_t k = 0;
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v != x) f[k++] = v;
                    }
                    if (!on_front(fid, f[0], f[1])) continue;
                    ++c.ne;
                    root.emplace(f[0], f[0]);
                    root.emplace(f[1], f[1]);
                    root[find(f[0])] = find(f[1]);
                }
                c.nv = root.size();
                for (const auto& [v, r] : root) c.pieces += find(v) == v;
                c.loose = loose_at(x, onS, [&](const size_t v) { return root.count(v) > 0; });
                c.a = c.pieces == 1 && c.nv - c.ne == 1;
                c.b = c.loose.empty();
                // H_int (12-08, LOG-ONLY; offset-runs/loop_v01_cpp_2026-12-06/flip_proof_draft.md,
                // checked independently in flip_proof_check.md): every neighbour but x of an
                // interior vertex of the path L_E (a vertex on two of its edges) is on S. The draft
                // shows (a) + (b) do not keep S's topology without it: S touching itself at an
                // interior vertex.
                std::map<size_t, int> on_edges;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    std::array<size_t, 2> f{};
                    size_t k = 0;
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v != x) f[k++] = v;
                    }
                    if (!on_front(fid, f[0], f[1])) continue;
                    ++on_edges[f[0]];
                    ++on_edges[f[1]];
                }
                c.h = true;
                for (const auto& [v, n] : on_edges) {
                    if (n != 2) continue;
                    for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                        for (const size_t u : oriented_tri_vids(fid)) {
                            if (u != v && u != x && !onS(u)) c.h = false;
                        }
                    }
                }
                c.w = true;
                for (const auto& [v, n] : on_edges) {
                    if (frozen(v)) c.w = false;
                }
                // T n L: the edges of L on T, and the vertices of L on T.
                std::vector<size_t> L_on_T;
                bool L_edge_on_T = false;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    std::array<size_t, 2> f{};
                    size_t k = 0;
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v != x) f[k++] = v;
                    }
                    if (on_front(fid, f[0], f[1]) && edge_on_T(f[0], f[1], strict))
                        L_edge_on_T = true;
                }
                for (const auto& [v, n] : on_edges) {
                    if (!T_nbrs(v, strict).empty()) L_on_T.push_back(v);
                }
                if (c.covered) {
                    c.t = !L_edge_on_T;
                    for (const size_t v : L_on_T) {
                        if (on_edges[v] == 2) c.t = false; // an interior vertex of L on T
                    }
                }
                if (c.on_t) {
                    std::vector<size_t> y;
                    for (const size_t u : xT) {
                        if (onS(u)) y.push_back(u);
                    }
                    c.ra = y.size() == 1;
                    c.rb = c.ra && !L_edge_on_T && on_edges.count(y[0]) && on_edges[y[0]] == 2 &&
                           T_nbrs(y[0], strict).size() == 2;
                    for (const size_t v : L_on_T) {
                        if (c.ra && v != y[0]) c.rb = false;
                    }
                }
                return c;
            };

            // Distance-decided splits (experiment on v0.3, 12-07, not in the chain): x enters S at
            // t = 1 iff it is inside the level set or on it, d(x) <= delta + tol; an edge (u, x) is
            // split at 0 < t < 1 iff u is more than tol inside and x more than tol beyond, at the
            // point where the march's sphere trace from u stops. Main's rule and tolerance (label
            // growth's corner rule and growth_splits(); tol = sphere_trace_tol(delta)). E no longer
            // decides a split; it still guards the length collapses.
            // The split point of (u, x), as a fraction of the edge from u; 0 if it has none.
            // trace_root(): the trace alone, from u towards x, at any d(x): the first point where
            // it comes within tol of the level set, 0 if it leaves the edge first; trace_t() asks
            // it only for u more than tol inside and x more than tol beyond. The vertex take reads
            // trace_root() on every edge from s (12-10, DESIGN.md "Roots, not inside/outside").
            const auto trace_t = [&](const size_t u, const size_t x) {
                if (!(delta - dist(u) > tol) || !(dist(x) - delta > tol)) return 0.;
                return trace_root(u, x);
            };
            // Whether the band can take a face at (u, x): a face (u, x, o) with (u, o) on the
            // front.
            const auto takes = [&](const size_t u, const size_t x) {
                for (const size_t fid : get_one_ring_fids_for_vertex(u)) {
                    const auto vs = oriented_tri_vids(fid);
                    if (std::find(vs.begin(), vs.end(), x) == vs.end()) continue;
                    for (const size_t o : vs) {
                        if (o != u && o != x && on_front(fid, u, o)) return true;
                    }
                }
                return false;
            };

            // Release (12-07): x leaves S, the inverse of x's t = 1. Only step 2 can put a vertex
            // of S past the level set (a length split's midpoint of a front edge whose chord runs
            // past it; the repair's points are off S, the splits' on the level set, t = 1 takes
            // only vertices inside or within tol, collapses move no vertex); step 3 only adds to S.
            // So x, on the front, off A, more than tol past the level set, leaves S: its band faces
            // leave the band, and x's whole t = 1 back (join_chain(), under the link condition)
            // must give exactly those faces back, so S keeps its topology and stays full. A
            // released x lies more than tol past the level set and never re-enters (t = 1 takes
            // only x inside or within tol); the splits that follow put the front where d = delta.
            // MEASURED (delta 0.6, trace tolerance 0.0001%, round 3): the midpoint of front edge
            // 260-263 (both ends on the level set) landed 1.96% past it, and stayed for 12 rounds.
            // A face leaving the band drops the band's output tags and keeps every other tag it
            // has (Uday, 12-08), add_band()'s inverse.
            const auto remove_band = [&](const size_t fid) {
                m_face_extra[fid].label = 0;
                CellTag t = m_face_attribute[fid].tags;
                for (const int64_t id : out_ids) t.erase(id);
                if (has_body(t)) {
                    t.erase(0);
                } else {
                    t.insert(0);
                }
                m_face_attribute[fid].tags = t;
                track_face(fid);
            };
            const auto release_wins = [&](const size_t x) {
                bool in = false, off = false;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    const int l = m_face_extra[fid].label;
                    if (l == 1) return false;
                    (l == 0 ? off : in) = true;
                }
                return in && off && dist(x) - delta > tol;
            };
            const auto release = [&](const size_t x) {
                const auto corners = [&](const size_t fid) {
                    const auto vs = oriented_tri_vids(fid);
                    std::array<size_t, 3> k = {{vs[0], vs[1], vs[2]}};
                    std::sort(k.begin(), k.end());
                    return k;
                };
                std::map<std::array<size_t, 3>, std::pair<int, CellTag>> was;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    was[corners(fid)] = {m_face_extra[fid].label, m_face_attribute[fid].tags};
                    if (m_face_extra[fid].label == 2) remove_band(fid);
                }
                bool back = join_chain(x) == 0;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    const auto it = was.find(corners(fid));
                    if (it == was.end()) {
                        log_and_throw_error("t_release: the t = 1 back of {} left a new face", x);
                    }
                    back = back && m_face_extra[fid].label == it->second.first;
                }
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    const auto& [label, tags] = was.at(corners(fid));
                    m_face_extra[fid].label = label;
                    m_face_attribute[fid].tags = tags;
                    track_face(fid);
                    if (back && label == 2) remove_band(fid);
                }
                return back;
            };
            // One pass of releases over S's front vertices that pass the test, each once, as the
            // mesh is at its start (the test is asked again when its turn comes). run_each() keys
            // an entry by its edge, either way round: each x is listed with an edge no other entry
            // has, else the second entry of a shared edge was never tried. MEASURED (delta 0.6,
            // round 3): the old list paired both ends of an edge with each other, and vertex
            // 285, 1.96% past the level set, was the end left out, every round.
            const auto release_pass = [&]() {
                std::vector<std::array<size_t, 2>> cand;
                std::set<uint64_t> keys;
                for (const Tuple& v : get_vertices()) {
                    const size_t x = v.vid(*this);
                    if (!release_wins(x)) continue;
                    size_t pick = size_t(-1), first = size_t(-1);
                    for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                        for (const size_t y : oriented_tri_vids(fid)) {
                            if (y == x) continue;
                            if (first == size_t(-1)) first = y;
                            if (pick == size_t(-1) && !keys.count(wmtk::edge_queue_key(x, y)))
                                pick = y;
                        }
                    }
                    if (pick == size_t(-1)) pick = first; // every edge taken: tried in a later pass
                    keys.insert(wmtk::edge_queue_key(x, pick));
                    cand.push_back({{x, pick}});
                }
                const size_t before = released.load();
                run_each("t_release", cand, [&](const size_t x, const size_t) {
                    if (!tuple_from_vertex(x).is_valid(*this) || !release_wins(x)) return false;
                    // Split, then release (12-07, Uday): each edge (u, x) with u more than tol
                    // inside is split where d = delta (trace_t(), the t < 1 split's point), labels
                    // and tags carried, so taking x's faces out puts no vertex more than tol inside
                    // on the front. MEASURED (small plus, delta 0.0057): without it every release
                    // was refused; x had an edge to a vertex s of A, x's faces out put s on the
                    // front, and the t = 1 back's split from s failed the link condition (its undo
                    // would join the front to A's boundary).
                    std::set<size_t> nbrs;
                    for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                        for (const size_t v : oriented_tri_vids(fid)) {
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

            // One pass over the edges (u, x) with u on S and x off it, as the mesh is at its
            // start, each at its turn on the mesh as the ones before left it; splits only if
            // `split`. Returns the joins made.
            const auto pass = [&](const bool split) {
                std::atomic<size_t> joined{0};
                // t = 1 refused in this pass, not tried again in it; x's entry is read and written
                // only under x's lock.
                std::vector<char> refused_x(vert_capacity(), 0);
                std::vector<std::array<size_t, 2>> cand;
                for (const Tuple& e : get_edges()) {
                    const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
                    const bool sa = onS(a), sb = onS(b);
                    if (sa != sb)
                        cand.push_back(
                            sa ? std::array<size_t, 2>{{a, b}} : std::array<size_t, 2>{{b, a}});
                }
                run_each(split ? "t_split" : "t_join", cand, [&](const size_t u, const size_t x) {
                    if (!tuple_from_vertex(u).is_valid(*this) ||
                        !tuple_from_vertex(x).is_valid(*this))
                        return false;
                    if (!try_tuple_from_edge({{u, x}}).has_value()) return false;
                    if (!onS(u) || onS(x)) return false;
                    // t = 1 (12-07): x enters by the step chain alone (join_chain(): split every
                    // edge from x's neighbours on S, then every split point into x, each under the
                    // link condition; all or nothing). Before: x's end state decided where every
                    // region around x may touch the band (one arc of front edges opposite x, no
                    // link condition), the chain elsewhere; then (12-07, measured on the scene at
                    // delta 1.0) one edge at a time, split at the midpoint and the split point into
                    // x: it left edges off S with both ends on S, the repair split them, their
                    // midpoints entered the same way, the repair's additions 0, 99, 164, ..., 86464
                    // by round 15. The link condition keeps the topology, not the simplicial
                    // embedding. A refused x gets no t < 1 split: it lies within tol (trace_t()).
                    if (!refused_x[x] && inside_or_on(x)) {
                        const FlipCheck fc = flip_direct(x, false); // before join_chain()
                        const FlipCheck fs = flip_direct(x, true); // LOG-ONLY, 12-09
                        const int outcome = join_chain(x);
                        const bool pc_ok = outcome == 0, direct_ok = fc.a && fc.b;
                        if (fc.covered && direct_ok && !fc.h) {
                            ++hint_fail;
                            if (pc_ok) ++hint_fail_pc_yes;
                            if (hint_logged++ < 20) {
                                logger().info(
                                    "\t[t_ops] flip check H_int fails: x {} at ({:.6g}, {:.6g}), "
                                    "round {}, pass {}: per corner outcome {}",
                                    x,
                                    P(x)[0],
                                    P(x)[1],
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
                        const auto tally = [&](std::array<std::atomic<size_t>, 4>& t,
                                               const bool ok) {
                            ++t[pc_ok == ok ? (pc_ok ? 0 : 1) : pc_ok ? 2 : 3];
                        };
                        const bool full = direct_ok && fc.h && fc.w;
                        if (fc.covered) {
                            tally(cmp_off, full);
                            tally(cmp_off_b, full && fc.t);
                        }
                        if (fs.covered) tally(cmp_ca_off, full && fs.t);
                        if (fs.on_t) tally(cmp_ca_on, full && fs.rb);
                        const bool ca = fs.covered ? full && fs.t : full && fs.rb;
                        if ((fs.covered || fs.on_t) && pc_ok != ca && ca_logged++ < 30) {
                            logger().info(
                                "\t[t_ops] contact-aware flip check disagrees: x {} at ({:.6g}, "
                                "{:.6g}), round {}, pass {}: per corner outcome {}, x on T {}, "
                                "(a) {} (b) {} H_int {} wall-free {} clause {} Rule B {}",
                                x,
                                P(x)[0],
                                P(x)[1],
                                round,
                                join_passes + 1,
                                outcome,
                                fs.on_t,
                                fs.a,
                                fs.b,
                                fs.h,
                                fs.w,
                                fs.t,
                                fs.rb);
                        }
                        if (fc.on_t) {
                            tally(cmp_ra, full && fc.ra);
                            tally(cmp_rb, full && fc.rb);
                            if (pc_ok != (full && fc.rb) && rule_logged++ < 30) {
                                logger().info(
                                    "\t[t_ops] flip check at x on T: x {} at ({:.6g}, {:.6g}), "
                                    "round {}, pass {}: per corner outcome {}, (a) {} (b) {} "
                                    "H_int {} wall-free {} Rule A {} Rule B {}",
                                    x,
                                    P(x)[0],
                                    P(x)[1],
                                    round,
                                    join_passes + 1,
                                    outcome,
                                    fc.a,
                                    fc.b,
                                    fc.h,
                                    fc.w,
                                    fc.ra,
                                    fc.rb);
                            }
                        }
                        if (fc.covered && pc_ok != direct_ok && flip_logged++ < 50) {
                            logger().info(
                                "\t[t_ops] flip check disagrees: x {} at ({:.6g}, {:.6g}), round "
                                "{}, pass {}: per corner outcome {}, direct (a) {} (b) {}; L_E "
                                "pieces {}, vertices {}, edges {}; loose [{}]",
                                x,
                                P(x)[0],
                                P(x)[1],
                                round,
                                join_passes + 1,
                                outcome,
                                fc.a,
                                fc.b,
                                fc.pieces,
                                fc.nv,
                                fc.ne,
                                fmt::join(fc.loose, ", "));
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
                    const size_t w = split_take(u, x, t);
                    if (w != size_t(-1)) {
                        untrack_covered(w);
                        ++splits;
                    }
                    return true;
                });
                return joined.load();
            };

            // The take (no edge split for a face not taken, "Partial takes (2D)"): each edge from
            // s to a far end of a taken face with its root on the edge split there (split_at(),
            // labels and tags carried), then the taken faces into the band (add_band(): each keeps
            // its tags and gains the band's output tags), then the front fans of the far ends
            // that joined unsplit, in the order take_plan() accepted them, each face added where
            // its edge opposite its far end is in S as it stands then (always, but where s's whole
            // take, which take_plan() reads, has a face the take made has not); then the region
            // edges it covers untracked (untrack_covered(); s's faces and the joined far ends'
            // hold every face taken). No check after it: the rules decide before any split
            // (DESIGN.md "Revision 12-10"). LOG-ONLY (Uday 12-10), the rules' claims on the S the
            // take leaves, counted where not: s's link meets S in one arc (outside_arc() with
            // off_e() 0, as the rule reads it) or s is inside S (no face off S left); each joined
            // far end's link meets S in one arc, and S is full at it (t_ops_full_at()). took_by:
            // per vertex the take (its s) that put it on S this round, for the repair's log.
            // Serially at any num_threads: split_at() reserves storage at num_threads 0 alone (a
            // parallel pass reserved its slots before), so here it is reserved before each split
            // at any other.
            std::vector<size_t> took_by;
            const auto take_commit = [&](const size_t s, const TakePlan& p, TakeCounts& c) {
                const std::vector<size_t>& v = p.arc.v;
                const size_t n = v.size() - 1;
                std::vector<size_t> r = v; // each arc vertex, or its split point
                for (size_t j = 1; j < n; ++j) {
                    if (p.kind[j] != 1 || !(p.taken[j] || p.taken[j + 1])) continue;
                    if (NUM_THREADS != 0) {
                        reserve_free_slots(cell_slot_bound(edge_from(s, v[j])), 1);
                    }
                    r[j] = split_at(s, v[j], p.t[j]);
                    ++c.splits;
                    c.root_differs += dist(v[j]) < delta; // x inside, which HEAD's rule joins
                }
                for (size_t i = 1; i <= n; ++i) {
                    if (!p.taken[i]) continue;
                    add_band(tuple_from_simplex(simplex::Face(s, r[i - 1], r[i])).fid(*this));
                    ++c.faces;
                }
                const auto inS = [&](const size_t fid) { return m_face_extra[fid].label != 0; };
                for (const auto& f : p.fan) {
                    const size_t fid =
                        tuple_from_simplex(simplex::Face(f[0], f[1], f[2])).fid(*this);
                    if (inS(fid)) continue;
                    if (!in_closure(f[1], f[2], inS)) {
                        ++c.fan_skipped;
                        continue;
                    }
                    add_band(fid);
                    ++c.fan_faces;
                }
                std::vector<size_t> joined;
                for (size_t j = 1; j < n; ++j) {
                    if (p.kind[j] == 0 && (p.taken[j] || p.taken[j + 1])) joined.push_back(v[j]);
                }
                untrack_covered(s);
                for (const size_t x : joined) untrack_covered(x);
                if (took_by.size() < vert_capacity()) took_by.resize(vert_capacity(), size_t(-1));
                took_by[s] = s;
                for (size_t j = 1; j < n; ++j) {
                    if (p.taken[j] || p.taken[j + 1]) took_by[r[j]] = s;
                }
                bool off = false;
                for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
                    off = off || m_face_extra[fid].label == 0;
                }
                if (off) {
                    const Arc arc = outside_arc(s);
                    const std::array<size_t, 2> e = off_e(arc);
                    if (arc.v.size() < 2 || e[0] + e[1] > 0) ++c.after_not_one_arc;
                }
                // A far end inside S after the take (later fans closed its link) is valid: its
                // link is all on S, a cycle, not an arc (12-10: counted apart; with it in the
                // failures, vtake4-6 showed 30 / 26 per suite set where vtake3 showed 0).
                for (const size_t x : joined) {
                    bool inside = true;
                    for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                        inside = inside && inS(fid);
                    }
                    if (inside) {
                        ++c.after_x_inside;
                        continue;
                    }
                    if (!link_part(x, inS).one_arc() || !t_ops_full_at(x)) ++c.after_x_not_full;
                }
            };
            // A vertex with a face of S and one off it, the front's (as the exit test reads it).
            const auto front_vertex = [&](const size_t x) {
                bool in = false, out = false;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    (m_face_extra[fid].label != 0 ? in : out) = true;
                }
                return in && out;
            };
            // One pass of takes ("The growth step", 2.): every front vertex more than tol inside
            // the level set at the pass's start, in id order, each at its turn on the mesh as the
            // ones before left it, and asked again then. Serially at any num_threads (Uday 12-10;
            // in parallel the lock would have to cover each far end's star, DESIGN.md "Open").
            // take_why: how the take at each vertex ended in the pass, for the count at the exit;
            // kKept at a vertex the pass did not try. Each take that takes nothing is logged with
            // what refused it (DESIGN.md "Partial takes (3D)": log every failure), capped.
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
                            why = k + 1 == p.taken.size() ? kWhole : kPartial;
                            if (m_offset_params.debug_output && m_offset_params.debug_take_frames) {
                                write_debug_frame(
                                    fmt::format(
                                        "tops_r{}_3_take_pass{}_s{}_{}",
                                        round,
                                        join_passes + 1,
                                        s,
                                        why == kWhole ? "whole" : "partial"));
                            }
                        }
                    }
                    ++c.n[why];
                    take_why[s] = why;
                    if (std::find(can_at_test.begin(), can_at_test.end(), P(s)) !=
                        can_at_test.end()) {
                        logger().info(
                            "\t[t_ops] round {} pass {} LOG-ONLY: s {} ({:.6g}, {:.6g}), which "
                            "could "
                            "advance at the last test: {}",
                            round,
                            join_passes + 1,
                            s,
                            P(s)[0],
                            P(s)[1],
                            take_why_name[why]);
                    }
                    if (why < kWallAtS || take_logged++ >= 50) continue;
                    std::string ends;
                    for (size_t j = 1; j + 1 < p.why.size(); ++j) {
                        if (p.why[j] == kKept) continue;
                        ends += fmt::format(" {} ({})", p.arc.v[j], take_why_name[p.why[j]]);
                    }
                    logger().info(
                        "\t[t_ops] vertex take at s {} ({:.6g}, {:.6g}), (d - delta) / delta "
                        "{:.3g}, round {}, pass {}: nothing taken, {}{}; far ends refused:{}",
                        s,
                        P(s)[0],
                        P(s)[1],
                        (dist(s) - delta) / delta,
                        round,
                        join_passes + 1,
                        take_why_name[why],
                        why == kOffE ? fmt::format(
                                           " ({} far ends on S, {} edges of the outside arc in S)",
                                           p.c.off_e_vertices,
                                           p.c.off_e_edges)
                                     : std::string(),
                        ends.empty() ? " none" : ends);
                }
                return c;
            };
            const auto take_text = [&](const TakeCounts& c) {
                return fmt::format(
                    "vertex takes: {} whole, {} partial, {} nothing (s on the domain wall {}, s's "
                    "faces off S not one arc {}, S meets s's link off E {} ({} far ends on S, {} "
                    "edges of the outside arc in S), s on a tracked set the band may not touch "
                    "which does not cross the front there {}, every face blocked {}); far ends "
                    "refused: no root on the edge {}, on the domain wall {}, on a tracked set the "
                    "band may not touch with s off it {}, x's link meets S' off one arc {}, a face "
                    "x would join in a weld region {}, a tracked set the band may not touch on x's "
                    "arc {}, sigma with its faces reached from one side {}, past the layer of Σ, s "
                    "off Σ {}; faces left out by row "
                    "s {}; walks made again with the take made {}; {} splits, {} faces taken at s "
                    "and {} in the front fans of far ends that joined; {} of the splits at a far "
                    "end inside the level set, which HEAD's "
                    "rule (d at the far end alone) joins unsplit; LOG-ONLY, takes after which s's "
                    "link does not meet S in one arc, s not inside S: {}; far ends joined whose "
                    "link does not meet S in one arc, or where S is not full: {} (and {} inside S, "
                    "valid); fan faces whose far edge is off S at the commit: {}",
                    c.n[kWhole],
                    c.n[kPartial],
                    c.n[kWallAtS] + c.n[kNotOneArc] + c.n[kOffE] + c.n[kSigmaAtS] + c.n[kBlocked],
                    c.n[kWallAtS],
                    c.n[kNotOneArc],
                    c.n[kOffE],
                    c.off_e_vertices,
                    c.off_e_edges,
                    c.n[kSigmaAtS],
                    c.n[kBlocked],
                    c.n[kNoRoot],
                    c.n[kWall],
                    c.n[kOnSigma],
                    c.n[kXNotOneArc],
                    c.n[kXWeld],
                    c.n[kXOnT],
                    c.n[kSigmaOneSide],
                    c.n[kPastLayer],
                    c.row_s,
                    c.resettled,
                    c.splits,
                    c.faces,
                    c.fan_faces,
                    c.root_differs,
                    c.after_not_one_arc,
                    c.after_x_not_full,
                    c.after_x_inside,
                    c.fan_skipped);
            };
            // Step 3, one loop of one pass (12-07): releases (above), then over every edge from S
            // to x, t = 1 if x may enter, else 0 < t < 1 where the edge crosses the level set;
            // again until a pass keeps neither a t = 1 nor a split. Ends: a t = 1 adds a vertex to
            // S, and a kept split replaces a crossing edge by two that do not cross (its point is
            // on the level set) with no crossing edge from it. Before: passes of t = 1 alone in
            // between (v0.3's), first until none, then one each time round.
            m_edge_split_mode = EdgeSplitMode::TSplit;
            refused_s = refused_split = refused_into_x = 0; // counted in the last pass alone
            refused_not_full = hint_fail = hint_fail_pc_yes = 0;
            for (size_t kept = 1; kept > 0;) {
                // EXPERIMENTAL_t_ops_repair_each_pass (12-10, Uday: "repair, sub-loop, exit"): a
                // repair before the first pass and after every pass that advanced, so every pass
                // reads an embedded mesh and the loop ends when a pass right after a repair
                // advances nothing ("The growth step" in DESIGN.md).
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
                // makes no release and no take ("The growth step").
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
            // EXPERIMENTAL_t_ops_vertex_take, at the exit ("The growth step", 3.): each front
            // vertex off the level set, by how its take in the last pass ended, which holds for
            // the mesh as it is (that pass changed nothing): cannot advance, by why; more than tol
            // past the level set (no take; its release refused); other (inside, not tried: a
            // defect). The round's converged test reads the takes again, on the mesh the round
            // leaves (below, at the quality refinement). Then step 1's repair
            // (repair_s(); Uday 12-10), with S's fullness (not_full()) before it and, in report(),
            // after it. The takes keep S full (the front fans), so it should add nothing: each
            // edge it would split is logged with its two ends (the first 20), a case the rules
            // miss.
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
                    "set: {} cannot advance (s on the domain wall {}, s's faces off S not one arc "
                    "{}, S meets s's link off E {}, s on a tracked set the band may not touch "
                    "which does not cross the front there {}, every face blocked {}), {} more than "
                    "tol past it, {} other",
                    round,
                    take_text(take_total),
                    stuck[kWallAtS] + stuck[kNotOneArc] + stuck[kOffE] + stuck[kSigmaAtS] +
                        stuck[kBlocked],
                    stuck[kWallAtS],
                    stuck[kNotOneArc],
                    stuck[kOffE],
                    stuck[kSigmaAtS],
                    stuck[kBlocked],
                    past,
                    other);
                std::vector<std::array<size_t, 2>> gaps;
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
                    logger().info(
                        "\t[t_ops] round {} vertex take, before the repair: edge {} - {} has both "
                        "ends on S and is not in S",
                        round,
                        end_text(gaps[i][0]),
                        end_text(gaps[i][1]));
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
                "{} x entered, {} undone at a split, {} for a split point kept out of x, {} for "
                "S not full at x; then {} "
                "edges where the band can "
                "take a face, {} with u more than tol inside and x more than tol beyond: {} "
                "splits; {} splits (t = 1's or these) refused at s by the link condition; flip "
                "check (per corner / direct): {} both yes, {} both no, {} yes / no, {} no / yes, "
                "{} not covered; direct yes but H_int fails {} (per corner yes {}); x off T, "
                "direct + H_int + wall-free: {} {} {} {}, + Rule B's clause: {} {} {} {}; x on T, "
                "Rule A: {} {} {} {}, Rule B: {} {} {} {} (both yes, both no, per corner yes / "
                "check no, per corner no / check yes); T only where the band may not touch: x "
                "off T, + clause: {} {} {} {}, x on T, Rule B: {} {} {} {}",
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
                flip_cmp[0].load(),
                flip_cmp[1].load(),
                flip_cmp[2].load(),
                flip_cmp[3].load(),
                flip_cmp[4].load(),
                hint_fail.load(),
                hint_fail_pc_yes.load(),
                cmp_off[0].load(),
                cmp_off[1].load(),
                cmp_off[2].load(),
                cmp_off[3].load(),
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
                cmp_ca_off[0].load(),
                cmp_ca_off[1].load(),
                cmp_ca_off[2].load(),
                cmp_ca_off[3].load(),
                cmp_ca_on[0].load(),
                cmp_ca_on[1].load(),
                cmp_ca_on[2].load(),
                cmp_ca_on[3].load()));

        // ---- t_collapse, length collapses: main's gate (length < 4/5 l s), E-free with a
        // max-AMIPS rule (12-07; before, E over the faces the collapse changes might not rise),
        // shortest first; a -> b keeps b's
        // place, never removing a frozen a (the domain wall's); S kept full (keeps_full()), the
        // link condition, every tracked edge it leaves inside its envelope (m_t_ops_hold) and no
        // inversion (invariants()).
        std::atomic<size_t> length_collapses{0}, refused_full{0}, refused_quality{0},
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
            run_each("t_length_collapse", list, [&](const size_t a0, const size_t b0) {
                for (int dir = 0; dir < 2; ++dir) {
                    const size_t a = dir == 0 ? a0 : b0, b = dir == 0 ? b0 : a0;
                    if (!tuple_from_vertex(a).is_valid(*this) ||
                        !tuple_from_vertex(b).is_valid(*this))
                        return false;
                    const auto e_opt = try_tuple_from_edge({{a, b}});
                    if (!e_opt.has_value()) return false;
                    if (frozen(a)) continue;
                    // b keeps its place: a collapse that makes b part of the front (b has a face of
                    // S and one off S after it, and did not before) needs b on the level set
                    // (12-07). MEASURED (delta 1.0, round 1): a split point on the level set
                    // collapsed into a vertex off S 1.49% past it, keeping that place; the front
                    // stayed there 14 rounds. The same holds for a b of S inside, which would sink
                    // the front.
                    {
                        bool in_before = false, out_before = false, in_after = false,
                             out_after = false;
                        for (const size_t fid : get_one_ring_fids_for_vertex(b)) {
                            const bool s_face = m_face_extra[fid].label != 0;
                            (s_face ? in_before : out_before) = true;
                            const auto vs = oriented_tri_vids(fid);
                            if (std::find(vs.begin(), vs.end(), a) != vs.end()) continue;
                            (s_face ? in_after : out_after) = true;
                        }
                        for (const size_t fid : get_one_ring_fids_for_vertex(a)) {
                            const auto vs = oriented_tri_vids(fid);
                            if (std::find(vs.begin(), vs.end(), b) != vs.end()) continue;
                            (m_face_extra[fid].label != 0 ? in_after : out_after) = true;
                        }
                        const bool front_before = in_before && out_before,
                                   front_after = in_after && out_after;
                        if (front_after && !front_before && !on_level_set(b)) continue;
                    }
                    // EXPERIMENTAL_t_ops_vertex_take (12-10): with b off the level set, the
                    // collapse moves no front vertex away from the level set: no front vertex
                    // nearer it than b (on it, or less far off it, on either side) leaves the
                    // front for b. Only a, b and the vertices c opposite (a, b) change their place
                    // on the front: a goes, b gains a's faces, c loses the faces with (a, b). The
                    // rule above is b newly on the front; this adds a on the front (b takes its
                    // place) and such a c whose last faces in S are those at (a, b) (the front
                    // leaves c for b). A vertex the collapse takes into S is free, and every
                    // vertex when b is on the level set. Of the two directions of a front edge
                    // with neither end on the level set one always passes, so a front that cannot
                    // advance is still remeshed (v3d1's lesson below). MEASURED (vtake4, c_shape,
                    // smoothing off, rounds 8-15): a partial take at s (d 0.85 delta, its other
                    // side blocked) split one edge, its split point w on the level set; the
                    // collapse w -> s undid it, and the same take and collapse repeated every
                    // round (2 per round; disks, scene 1.5 the same), the loop never converged;
                    // HEAD the same in c_shape (4 splits, 4 collapses per round). MEASURED (v3d2,
                    // the rule read with the vertices on the level set alone, scene 1.5,
                    // smoothing off, round 15): front vertices 134 and 135 could not advance,
                    // their far end 146 on R3's boundary (no contact); the length split cut
                    // (134, 146) at 331, the take joined 331, and the length collapse 331 -> 134
                    // (331 the nearer, neither on the level set) removed it; the same three every
                    // round. MEASURED (v3d1, 12-10, 3D, smoothing off): the rule read on the front
                    // faces instead (every new one with all its vertices on the level set; edges
                    // here) refused every collapse at a front that cannot advance, so the repair of
                    // the worst cells there: ds_0.15's max AMIPS stayed at 529 for 15 rounds
                    // (HEAD's fell to 99); with no rule it fell to 45, but the cycle came back (20
                    // vertices that can advance at round 15).
                    if (m_offset_params.t_ops_vertex_take && !on_level_set(b)) {
                        const double gap_b = std::abs(dist(b) - delta);
                        const auto nearer = [&](const size_t v) {
                            return on_level_set(v) || std::abs(dist(v) - delta) < gap_b;
                        };
                        bool in_a = false, out_a = false;
                        std::set<size_t> cs;
                        for (const size_t fid : get_one_ring_fids_for_vertex(a)) {
                            (m_face_extra[fid].label != 0 ? in_a : out_a) = true;
                            const auto vs = oriented_tri_vids(fid);
                            if (std::find(vs.begin(), vs.end(), b) == vs.end()) continue;
                            for (const size_t u : vs) {
                                if (u != a && u != b) cs.insert(u);
                            }
                        }
                        bool sinks = in_a && out_a && nearer(a);
                        for (const size_t c : cs) {
                            if (sinks) break;
                            if (!nearer(c)) continue;
                            bool in = false, out = false, kept = false;
                            for (const size_t fid : get_one_ring_fids_for_vertex(c)) {
                                const bool s_face = m_face_extra[fid].label != 0;
                                (s_face ? in : out) = true;
                                const auto vs = oriented_tri_vids(fid);
                                const bool gone = std::find(vs.begin(), vs.end(), a) != vs.end() &&
                                                  std::find(vs.begin(), vs.end(), b) != vs.end();
                                kept = kept || (s_face && !gone);
                            }
                            sinks = in && out && !kept;
                        }
                        if (sinks) {
                            ++refused_front;
                            continue;
                        }
                    }
                    // E-free (12-07): the worst AMIPS of the faces the collapse makes may not
                    // exceed the worst of the faces at a it replaces or removes (a face flat or
                    // inverted after it refuses it). Stricter than the engine's rule
                    // (collapse_quality_allowed()), which also admits any face under stop_energy.
                    // MEASURED with the engine's (12-07, 21 2D cases at stop_energy 20, 10, 5):
                    // about twice the collapses, and 8 cases more not converged at stop_energy 5
                    // without swaps, 3 more with them.
                    double worst_before = 0., worst_after = 0.;
                    for (const size_t fid : get_one_ring_fids_for_vertex(a)) {
                        const auto vs = oriented_tri_vids(fid);
                        worst_before =
                            std::max(worst_before, amips_q(P(vs[0]), P(vs[1]), P(vs[2])));
                        if (std::find(vs.begin(), vs.end(), b) != vs.end()) continue;
                        std::array<Vector2d, 3> p;
                        for (int j = 0; j < 3; ++j) p[j] = P(vs[j] == a ? b : vs[j]);
                        worst_after = std::max(worst_after, amips_q(p[0], p[1], p[2]));
                    }
                    if (worst_after >= MAX_ENERGY) continue;
                    if (worst_after > worst_before) {
                        ++refused_quality;
                        continue;
                    }
                    if (!keeps_full(a, b)) {
                        ++refused_full;
                        continue;
                    }
                    Tuple e = std::get<0>(e_opt.value());
                    if (e.vid(*this) != a) e = e.switch_vertex(*this);
                    if (!link_ok(e)) continue;
                    std::vector<Tuple> made;
                    m_t_ops_hold.local() = 1;
                    const size_t kept_before = m_t_ops_cannot_advance_refused.load();
                    const bool done = collapse_edge(e, made);
                    m_t_ops_hold.local() = 0;
                    if (done) {
                        ++length_collapses;
                        return true;
                    }
                    // the rollback of EXPERIMENTAL_t_ops_keep_cannot_advance is counted apart
                    if (m_t_ops_cannot_advance_refused.load() == kept_before) ++refused_engine;
                }
                return false;
            });
            unmark_cannot_advance();
        }
        report(
            fmt::format("tops_r{}_4_length_collapse", round),
            fmt::format(
                "{} collapses, {} refused for breaking S's fullness, {} for the worst AMIPS "
                "rising, {} by the engine (a tracked edge outside its envelope, or an inverted "
                "face){}",
                length_collapses.load(),
                refused_full.load(),
                refused_quality.load(),
                refused_engine.load(),
                (m_offset_params.t_ops_vertex_take
                     ? fmt::format(
                           ", {} for taking a front vertex off the front for a b farther from "
                           "the level set",
                           refused_front.load())
                     : std::string()) +
                    kept_note()));

        // ---- swaps, the engine's (12-07): swap_all_edges(), longest edge first, under TriWild's
        // rules (m_op_rules), which turn the offset's E rule off and the engine's AMIPS rule on
        // (swap_quality_allowed(): the worst AMIPS of the two new faces strictly below that of the
        // two old ones). Nothing else reads m_op_rules in the loop: its collapses return before the
        // hooks that do, and it does not smooth. A tracked edge is never swapped (the base's
        // swap_edge_before()), and in the loop an edge is tracked where its faces' tags differ
        // with S's as one (edge_is_on_surface()): the front, the region boundaries. The engine's
        // rule reads the stored face quality, which the loop's other operations do not keep.
        size_t swaps = 0;
        {
            for (const Tuple& f : get_faces()) {
                m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
            }
            const OpRules saved_rules = m_op_rules;
            m_op_rules = OpRules::TriWild;
            m_t_ops_swap_not_full = 0;
            mark_cannot_advance();
            swaps = swap_all_edges();
            unmark_cannot_advance();
            m_op_rules = saved_rules;
        }
        report(
            fmt::format("tops_r{}_5_swap", round),
            fmt::format(
                "{} swaps, {} refused for leaving S not full{}",
                swaps,
                m_t_ops_swap_not_full.load(),
                kept_note()));

        // ---- quality refinement, the engine's (12-07): TriOptimizerMesh::optimize()'s stuck
        // refinement, a round of this loop for one of the engine's iterations, through the
        // engine's own functions. When the max AMIPS (optimization_quality_stats()) is above
        // stop_energy (optimization_stop_metric()) and stalled (optimization_stalled()) and the
        // cooldown is over, refine_sizing_around_worst() lowers the sizing around the worst faces
        // and queues each one's longest edge for the next round's length splits. The loop stops
        // on a round that ends with every front vertex within tol of the level set and the max
        // AMIPS under stop_energy. Fidelity stays the operations' (by construction); this acts on
        // quality alone.
        bool converged = false, refined_now = false;
        {
            // The stored face quality (m_face_attribute[].m_quality), which those functions read,
            // set here: in the loop the offset's split and collapse hooks return before the
            // engine's, which keep it in the optimization. MEASURED with it set once before the
            // first round: up to 3952 faces stale by round 15 (disks), the read max AMIPS 2.26
            // against 72.0 (small circle, round 1), and the loop stopped there as converged.
            for (const Tuple& f : get_faces()) {
                m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
            }
            const double max_q = std::get<0>(optimization_quality_stats());
            size_t n_front = 0, n_off = 0;
            double worst = 0.;
            // EXPERIMENTAL_t_ops_vertex_take (Uday 12-10, "The growth step", 3.): the design's
            // exit. Each front vertex more than tol inside the level set either can advance (its
            // take, take_plan() read on the mesh as it is, takes a face) or cannot; the loop has
            // converged when none can advance, none is more than tol past the level set (the
            // releases' case, as without the take) and the max AMIPS is under stop_energy. The
            // refinement is as without the take, at every worst face. From vtake4 (12-10) to kca6
            // it left the faces at the vertices that cannot advance alone: refining there crept the
            // front toward where it stops (vtake4b, scene 1.2: 3 -> 57 vertices off), because a
            // face no step could fix (the take's split point next to a held vertex) kept the max
            // AMIPS high. EXPERIMENTAL_t_ops_gap_no_split removes that face. MEASURED (12-10, all
            // three keys on): without the exclusion 2D is unchanged (24/24 at both smoothing
            // settings, each case the same), and 3D at smoothing off goes from 13/14 to 14/14:
            // loop_ds_contact's worst cell (AMIPS 292) is at a front vertex the keep rule holds,
            // and the exclusion kept the refinement from it.
            size_t can = 0, cannot = 0, past = 0;
            can_at_test.clear();
            for (const Tuple& v : get_vertices()) {
                const size_t x = v.vid(*this);
                bool in = false, out = false;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    (m_face_extra[fid].label != 0 ? in : out) = true;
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
                            "\t[t_ops] round {} LOG-ONLY: front vertex {} ({:.6g}, {:.6g}), (d - "
                            "delta) / "
                            "delta {:.3g}, can advance at the test",
                            round,
                            x,
                            P(x)[0],
                            P(x)[1],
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

        // A round that refined changed the sizing (or queued forced splits): the next round's
        // length splits act on it. MEASURED (small circle, stop_energy 20): round 2 refined,
        // changed nothing else, and the loop stopped there, max AMIPS still 72. A release, and the
        // splits before it, change the mesh as well (12-07); so does a vertex take, its splits
        // and its faces (12-10, a take of faces alone splitting nothing), and the repair after
        // the takes.
        if (!refined_now && repaired == 0 && length_splits == 0 && splits == 0 && joins == 0 &&
            released == 0 && release_splits == 0 && length_collapses == 0 && swaps == 0 &&
            take_total.n[kWhole] + take_total.n[kPartial] == 0 && take_repaired == 0) {
            logger().info("\t[t_ops] round {} changed nothing: stop", round);
            break;
        }
        consolidate_mesh();
    }
    m_t_ops_cannot_advance.clear();
    m_t_ops_can_advance = nullptr;
    relabel();
    consolidate_mesh();
    m_t_ops = false;
}

TopoOffsetTriMesh::TOpsSide TopoOffsetTriMesh::t_ops_side(const size_t vid) const
{
    bool band = false, off = false;
    for (const size_t fid : get_one_ring_fids_for_vertex(vid)) {
        const auto label = m_face_extra[fid].label;
        if (label == 1) return TOpsSide::Input;
        (label == 2 ? band : off) = true;
    }
    return band && off ? TOpsSide::Front : band ? TOpsSide::Band : TOpsSide::Off;
}

bool TopoOffsetTriMesh::t_ops_full_at(const size_t v) const
{
    const auto onS = [&](const size_t y) { return t_ops_side(y) != TOpsSide::Off; };
    if (!onS(v)) return true;
    std::map<size_t, bool> edge_in_S; // y -> whether the edge (v, y) is in S
    for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
        const bool in_S = m_face_extra[fid].label != 0;
        bool all = true;
        for (const size_t y : oriented_tri_vids(fid)) {
            if (y == v) continue;
            edge_in_S[y] = edge_in_S[y] || in_S;
            all = all && onS(y);
        }
        if (all && !in_S) return false;
    }
    for (const auto& [y, in_S] : edge_in_S) {
        if (!in_S && onS(y)) return false;
    }
    return true;
}

double TopoOffsetTriMesh::t_ops_side_excess(const size_t vid, const Vector2d& p) const
{
    const TOpsSide side = t_ops_side(vid);
    if (side != TOpsSide::Band && side != TOpsSide::Off) return 0.;
    const double delta = region_delta(-1);
    const double tol = sphere_trace_tol(delta);
    const double d = band_exact_for(-1)->distance(p);
    return side == TOpsSide::Band ? d - (delta + tol) : (delta - tol) - d;
}

bool TopoOffsetTriMesh::smooth_front_on_level_set(const Tuple& t)
{
    // See the declaration. A candidate goes to the level set in one step, p + (delta - d) g, g =
    // (p - y) / d the distance's gradient, y p's foot: exact while the foot stays y, which holds
    // inward and outward up to the medial axis; the check of d at the result decides either way.
    const size_t vid = t.vid(*this);
    const double delta = region_delta(-1);
    const double tol = sphere_trace_tol(delta);
    const ExactBandIntegral2D& bx = *band_exact_for(-1);
    const std::vector<size_t> ring = get_one_ring_fids_for_vertex(vid);
    const Vector2d x = smoothing_position(vid);
    const double before = smoothing_ring_energy(ring, false);
    // The engine's solve, for y; its checks are of y and do not decide here (its "smooth:" line
    // counts them).
    TriOptimizerMesh::smooth_after(t);
    const Vector2d y = smoothing_position(vid);
    for (int k = 0; k < m_params.project_line_search_steps; ++k) {
        const Vector2d p = x + std::pow(0.5, k) * (y - x);
        Vector2d g;
        const double d = bx.distance(p, g);
        const Vector2d q = p + (delta - d) * g;
        if (!(std::abs(bx.distance(q) - delta) <= tol)) continue;
        set_smoothing_position(vid, q);
        bool inverted = false;
        for (const size_t fid : ring) inverted = inverted || is_inverted(fid);
        if (inverted || !(smoothing_ring_energy(ring, false) < before) ||
            !smoothing_position_is_allowed(vid, q)) {
            continue;
        }
        // The grow loop's band rule on the front edges at the vertex (m_t_ops_grow_front_ok).
        if (m_t_ops_grow_front_ok && !m_t_ops_grow_front_ok(vid, x, q)) continue;
        // m_t_ops_grow_slide_tries (the grow loop's R3d sets it): the grow loop's after-check
        // (m_t_ops_grow_check) on every try; the invariants do not ask again of the try that
        // passed. As 3D's (TOpsLoop3d.cpp, which says what measured it there: a level-set vertex
        // whose first passing try (C) refused after the slide had returned).
        if (m_t_ops_grow_slide_tries && m_t_ops_grow_check) {
            std::vector<Tuple> locs;
            locs.reserve(ring.size());
            for (const size_t fid : ring) locs.push_back(tuple_from_tri(fid));
            if (!m_t_ops_grow_check(locs)) continue;
            m_t_ops_grow_checked = true;
        }
        for (const size_t fid : ring) m_face_attribute[fid].m_quality = get_quality(fid);
        return true;
    }
    set_smoothing_position(vid, x);
    return false;
}

bool TopoOffsetTriMesh::smooth_front_to_forbidden(const Tuple& t)
{
    // See the declaration; 3D's says why the quality bound is max(stop_energy, the ring's worst).
    const size_t vid = t.vid(*this);
    const Vector2d y = m_t_ops_grow_contact_target(vid);
    const std::vector<size_t> ring = get_one_ring_fids_for_vertex(vid);
    std::vector<Tuple> locs;
    locs.reserve(ring.size());
    for (const size_t fid : ring) locs.push_back(tuple_from_tri(fid));
    const Vector2d x = smoothing_position(vid);
    double bound = m_params.stop_energy;
    for (const size_t fid : ring) bound = std::max(bound, get_quality(fid));
    // EXPERIMENTAL step 8, seventh try, as 3D's: a vertex the engine pulls
    // (smoothing_energy_envelope()) takes its held move, each try projected onto that envelope
    // and its tracked edges kept in their containment envelopes, as smooth_vertex_2d()'s
    // projected step; a refusal there counts as the position's.
    const std::shared_ptr<Envelope> pull = smoothing_energy_envelope(vid);
    const auto contained = [&]() {
        if (!m_vertex_attribute[vid].m_is_on_surface) return true;
        const simplex::SimplexCollection es = get_surface_edges_for_vertex(vid);
        for (const simplex::Edge& e : es.edges()) {
            const auto& evs = e.vertices();
            const size_t eid = std::get<1>(tuple_from_edge(evs));
            const std::shared_ptr<Envelope> env =
                smoothing_containment_envelope(vid, evs, m_edge_attribute[eid]);
            const size_t u = evs[0] != vid ? evs[0] : evs[1];
            if (env && env->is_outside(
                           std::array<Eigen::Vector2d, 2>{
                               {smoothing_position(vid), smoothing_position(u)}}))
                return false;
        }
        return true;
    };
    int mask = 0;
    for (int k = 0; k < m_params.project_line_search_steps; ++k) {
        Vector2d p = x + std::ldexp(1., -k) * (y - x);
        if (pull) {
            Vector2d q;
            pull->nearest_point(p, q);
            p = q;
        }
        set_smoothing_position(vid, p);
        int why = -1;
        for (size_t i = 0; why < 0 && i < ring.size(); ++i) why = is_inverted(ring[i]) ? 0 : -1;
        for (size_t i = 0; why < 0 && i < ring.size(); ++i)
            why = get_quality(ring[i]) <= bound ? -1 : 1;
        if (why < 0 && (!smoothing_position_is_allowed(vid, p) || !contained())) why = 2;
        if (why < 0 && m_t_ops_grow_front_ok && !m_t_ops_grow_front_ok(vid, x, p)) why = 3;
        // The grow check on each try, as 3D's (step 10 brought 2D the flag that tells the
        // invariants the check already passed, m_t_ops_grow_checked).
        if (why < 0 && m_t_ops_grow_check && !m_t_ops_grow_check(locs)) why = 4;
        if (why >= 0) {
            if (k == 0) ++m_grow_contact_why[size_t(why)];
            mask |= 1 << why;
            continue;
        }
        if (m_t_ops_grow_check) m_t_ops_grow_checked = true;
        for (const size_t fid : ring) m_face_attribute[fid].m_quality = get_quality(fid);
        return true;
    }
    if (m_t_ops_grow_contact_refused) m_t_ops_grow_contact_refused(vid, mask);
    set_smoothing_position(vid, x);
    return false;
}

} // namespace wmtk::components::topological_offset
