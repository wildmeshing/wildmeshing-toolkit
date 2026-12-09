#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/AMIPS2D.h>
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
    const auto not_full = [&]() {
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
                (!o || m_face_extra[o->fid(*this)].label == 0))
                ++edges;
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
        // ---- t_split, repair S: the simplicial embedding of S.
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
        {
            // Whether the edge (p, q) of face fid is on the front: the face across it is in S.
            const auto on_front = [&](const size_t fid, const size_t p, const size_t q) {
                for (const size_t g : get_one_ring_fids_for_vertex(p)) {
                    if (g == fid) continue;
                    const auto vs = oriented_tri_vids(g);
                    if (std::find(vs.begin(), vs.end(), q) != vs.end())
                        return m_face_extra[g].label != 0;
                }
                return false;
            };
            const auto edge_from = [&](const size_t a, const size_t b) {
                Tuple e = get_tuple_from_edge(simplex::Edge(a, b));
                if (e.vid(*this) != a) e = e.switch_vertex(*this);
                return e;
            };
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
            // A tracked edge other than the front: its two faces' tags differ in more than the
            // band's output tags and ambient, or it carries tags of its own. LOG-ONLY (12-08).
            // strict (LOG-ONLY, 12-09): T only the tracked sets the band may not touch, the tags
            // EXPERIMENTAL_t_ops_allow_contact pairs with an output tag of the band left out.
            CellTag contact_tags;
            for (const auto& pr : allowed_contact) {
                if (out_ids.count(pr[0])) contact_tags.insert(pr[1]);
                if (out_ids.count(pr[1])) contact_tags.insert(pr[0]);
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
                std::set<size_t> link;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    std::array<size_t, 2> f{};
                    size_t k = 0;
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v != x) f[k++] = v;
                    }
                    link.insert(f.begin(), f.end());
                    if (!on_front(fid, f[0], f[1])) continue;
                    ++c.ne;
                    root.emplace(f[0], f[0]);
                    root.emplace(f[1], f[1]);
                    root[find(f[0])] = find(f[1]);
                }
                c.nv = root.size();
                for (const auto& [v, r] : root) c.pieces += find(v) == v;
                for (const size_t v : link) {
                    if (onS(v) && !root.count(v)) c.loose.push_back(v);
                }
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
            const auto trace_t = [&](const size_t u, const size_t x) {
                if (!(delta - dist(u) > tol) || !(dist(x) - delta > tol)) return 0.;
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
                    const bool done = collapse_edge(e, made);
                    m_t_ops_hold.local() = 0;
                    if (done) {
                        ++length_collapses;
                        return true;
                    }
                    ++refused_engine;
                }
                return false;
            });
        }
        report(
            fmt::format("tops_r{}_4_length_collapse", round),
            fmt::format(
                "{} collapses, {} refused for breaking S's fullness, {} for the worst AMIPS "
                "rising, {} by the engine (a tracked edge outside its envelope, or an inverted "
                "face)",
                length_collapses.load(),
                refused_full.load(),
                refused_quality.load(),
                refused_engine.load()));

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
            swaps = swap_all_edges();
            m_op_rules = saved_rules;
        }
        report(
            fmt::format("tops_r{}_5_swap", round),
            fmt::format(
                "{} swaps, {} refused for leaving S not full",
                swaps,
                m_t_ops_swap_not_full.load()));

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

        // A round that refined changed the sizing (or queued forced splits): the next round's
        // length splits act on it. MEASURED (small circle, stop_energy 20): round 2 refined,
        // changed nothing else, and the loop stopped there, max AMIPS still 72. A release, and the
        // splits before it, change the mesh as well (12-07).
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
        for (const size_t fid : ring) m_face_attribute[fid].m_quality = get_quality(fid);
        return true;
    }
    set_smoothing_position(vid, x);
    return false;
}

} // namespace wmtk::components::topological_offset
