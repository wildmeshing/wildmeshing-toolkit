#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/AMIPS2D.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/RunPass.hpp>

#include <array>
#include <atomic>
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

    // The band's output tags, which a band face adds to its own (no overwrite).
    CellTag out_ids;
    for (const std::string& name : m_offset_params.offsets[0].output_tags) {
        const auto it = m_tag_name_to_id.find(name);
        if (it == m_tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_loop: output tag {} is not a tag", name);
        }
        out_ids.insert(it->second);
    }
    // S's tags for tracking (m_t_ops_S_tags): A's own, the tags no face off A carries at the
    // start, and the band's output tags; read as one, the band's first output tag.
    {
        CellTag on_A, off_A;
        for (const Tuple& f : get_faces()) {
            const size_t fid = f.fid(*this);
            for (const int64_t id : m_face_attribute[fid].tags) {
                (m_face_extra[fid].label == 1 ? on_A : off_A).insert(id);
            }
        }
        m_t_ops_S_tags = out_ids;
        for (const int64_t id : on_A) {
            if (id != 0 && !off_A.count(id)) m_t_ops_S_tags.insert(id);
        }
        m_t_ops_S_id = *out_ids.begin();
        std::string names;
        for (const auto& [name, id] : m_tag_name_to_id) {
            if (m_t_ops_S_tags.count(id)) names += (names.empty() ? "" : ", ") + name;
        }
        logger().info("\t[t_ops] S's tags, tracked as one: {}", names);
    }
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
    };

    const auto P = [&](const size_t v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; };
    const auto J = [&](const Vector2d& a, const Vector2d& b, const Vector2d& c) {
        return bx->value({{a, b, c}}, delta) / delta;
    };
    const auto face_J = [&](const size_t fid) {
        const auto vs = oriented_tri_vids(fid);
        return J(P(vs[0]), P(vs[1]), P(vs[2]));
    };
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
    // A face's part of E: its AMIPS term, and its band term if it is a band face.
    const auto face_energy =
        [&](const Vector2d& a, const Vector2d& b, const Vector2d& c, bool band) {
            const double am = amips_term(a, b, c);
            if (am >= MAX_ENERGY) return MAX_ENERGY;
            return am + (band ? J(a, b, c) : 0.);
        };
    // E's two terms over the mesh, for the log; a face flat in doubles is counted, not summed.
    const auto energy_parts = [&]() {
        double band = 0., amips = 0.;
        size_t flat = 0;
        for (const Tuple& f : get_faces()) {
            const size_t fid = f.fid(*this);
            const auto vs = oriented_tri_vids(fid);
            if (m_face_extra[fid].label == 2) band += face_J(fid);
            const double am = amips_term(P(vs[0]), P(vs[1]), P(vs[2]));
            if (am >= MAX_ENERGY) {
                ++flat;
            } else {
                amips += am;
            }
        }
        return std::make_tuple(band, amips, flat);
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
        const auto [eb, ea, flat] = energy_parts();
        logger().info(
            "\t[t_ops] {}: {}; E = {:.6g} (band {:.6g}, AMIPS {:.6g}, {} faces flat in doubles); "
            "topology (components, holes): {}",
            where,
            counts,
            eb + ea,
            eb,
            ea,
            flat,
            groups);
        if (m_offset_params.debug_output) write_debug_frame(where);
    };

    // The vertices a collapse may not remove: A's, those on a boundary between different region
    // tags (the band's output tags aside), and the domain wall's.
    const auto frozen = [&](const size_t v) {
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
            if (m_face_extra[fid].label == 1) return true;
        }
        for (const Tuple& e : get_one_ring_edges_for_vertex(v)) {
            const std::optional<Tuple> other = e.switch_face(*this);
            if (!other) return true;
            CellTag a = m_face_attribute[e.fid(*this)].tags,
                    b = m_face_attribute[other->fid(*this)].tags;
            for (const int64_t id : out_ids) {
                a.erase(id);
                b.erase(id);
            }
            a.erase(0);
            b.erase(0);
            if (a != b) return true;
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

    report("tops_start", "");
    const int max_rounds = m_offset_params.max_rounds;
    for (int round = 1; round <= max_rounds; ++round) {
        partition_mesh_morton(); // ids change at consolidate_mesh(); a no-op at num_threads 0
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
        std::atomic<size_t> length_splits{0};
        {
            std::vector<std::array<size_t, 2>> due;
            for (const Tuple& e : get_edges()) {
                if (split_edge_is_due(e))
                    due.push_back({{e.vid(*this), e.switch_vertex(*this).vid(*this)}});
            }
            m_edge_split_mode = EdgeSplitMode::Midpoint;
            run_each("t_length_split", due, [&](const size_t u, const size_t v) {
                if (!try_tuple_from_edge({{u, v}}).has_value()) return false;
                std::vector<Tuple> made;
                if (!split_edge(get_tuple_from_edge(simplex::Edge(u, v)), made)) {
                    log_and_throw_error("length split: the split of edge ({}, {}) failed", u, v);
                }
                ++length_splits;
                return true;
            });
            relabel();
        }
        report(
            fmt::format("tops_r{}_2_length_split", round),
            fmt::format("{} splits", length_splits.load()));

        // ---- t_split, split (v0.3, 12-06): one operation per edge (u, x) with u on S and x off
        // it, taken in turn on the mesh as the ones before left it. The options:
        //   t < 1: the split of (u, x) at w = u + t (x - u); the band takes each face (u, f, w)
        //          whose edge (u, f) is on the front; t is E's best on (0, 1) (best_cut());
        //   t = 1: x joins whole: the band takes each face (x, a, b) of x whose edge (a, b) is on
        //          the front;
        // x joins whole if that lowers E more than the best t < 1 on every edge from x to S (one
        // comparison per vertex, whichever of its edges comes first); else each such edge is split
        // at its best t where that lowers E. Both are made of one step, the split of an edge
        // (s, x), s on S, after which the band takes each face (s, f, w) with (s, f) on the front:
        // each joins S along (s, f), or (s, f) and (s, w), its third corner new, so S's topology
        // holds (12-06). The collapse w -> s gives back the mesh and labels as they were (it
        // removes exactly the faces taken), so the step stands only if the link condition allows
        // that collapse (the t = 0 end; it refuses an s leaving the front while on a boundary the
        // front may not leave). x joins whole by that step on each edge (s, x), s on S, then the
        // collapses of the split points into x, each where the link condition allows it (the t = 1
        // end), retried until none is allowed; all or nothing: a step that takes no face or is
        // refused, or a split point kept out of x, undoes the join. One link condition at both
        // ends. In part (the first version of the whole join, delta 0.6), x joined one of two arcs
        // of its S neighbours (a notch's mouth before its inside) and kept edges off S with both
        // ends on S to the other: slits of outside faces from A's notches to the front, the
        // repair's additions 2 -> 202 over 10 rounds. All or nothing, S stays full. Whole, not the
        // faces at (u, x) alone: those left x joined to its other S neighbours across edges off S,
        // faces off S with every corner on S that no operation reaches, which the repair split and
        // the next joins left again, 1.65 per join (v0.3 first run, delta 0.6: the band in 4
        // pieces after round 1, A's notches left out; the repair's additions 2 -> 14062 over 15
        // rounds). The split goes at its best t, where E is read and where w stays (no vertex
        // moves in v0.3). In v0.2 the best t sat at t ~ 0.98, a sliver beyond it: E fell all the
        // way to t = 1 where x lay inside the target, and x joined later by a collapse of its own;
        // here that is the whole join. Deciding between t = 1/2 and t = 1 alone (v0.3 at first)
        // joined a vertex at d = 0.78 (delta 0.6) from an edge whose t = 1 beat t = 1/2 though its
        // best t was 0.78, before its other edge, whose best t (0.66) beat the join, had its turn.
        std::atomic<size_t> candidates{0}, lowered{0}, splits{0}, joins{0}, refused_s{0},
            refused_join{0}, refused_split{0}, refused_into_x{0};
        size_t join_passes = 0;
        {
            const auto onS = [&](const size_t v) {
                for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                    if (m_face_extra[fid].label != 0) return true;
                }
                return false;
            };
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
            // The step: split (s, x) at w = s + t (x - s), the band takes each (s, f, w) with (s,
            // f) on the front; kept if it took a face and the link condition allows w -> s, else
            // undone. Returns w, or size_t(-1) if undone.
            const auto split_take = [&](const size_t s, const size_t x, const double t) {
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
                const size_t w = m_t_split.local().new_vertex;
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
            // x joins whole (see above), all or nothing: true if every split point went into x;
            // else every step is undone and x's faces get back their labels and tags. Either way
            // the faces at x end as they began, by their corners (each split is undone by a
            // collapse, into x or back into its s): a join only relabels them.
            const auto join_whole = [&](const size_t x) {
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
                std::vector<std::array<size_t, 2>> pts; // (w, s)
                bool whole = true;
                for (const size_t s : nbrs) {
                    const size_t w = split_take(s, x, 0.5); // where w goes cannot matter
                    if (w == size_t(-1)) {
                        whole = false;
                        break;
                    }
                    pts.push_back({{w, s}});
                }
                if (whole) {
                    for (bool progress = true; progress;) {
                        progress = false;
                        for (size_t k = 0; k < pts.size(); ++k) {
                            if (!link_ok(edge_from(pts[k][0], x))) continue;
                            collapse(pts[k][0], x);
                            pts.erase(pts.begin() + k);
                            progress = true;
                            break;
                        }
                    }
                    if (!pts.empty()) {
                        whole = false;
                        ++refused_into_x;
                    }
                } else {
                    ++refused_split;
                }
                for (const auto& [w, s] : pts) collapse(w, s);
                m_t_ops_join.local() = 0;
                if (!whole) {
                    for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                        const auto it = was.find(corners(fid));
                        if (it == was.end()) {
                            log_and_throw_error("t_split: undoing the join of {}: a new face", x);
                        }
                        m_face_extra[fid].label = it->second.first;
                        m_face_attribute[fid].tags = it->second.second;
                    }
                }
                return whole;
            };

            // E's best cut of the edge (u, x): w = u + t (x - u), t in (0, 1), the band taking each
            // (u, f, w) with (u, f) on the front; dE, E's change over the faces at the edge. On a
            // grid of kGrid steps, then a golden-section search between the neighbours of the best
            // grid point (dE grows without bound as a sub-face flattens near either end). takes
            // false: the band can take no face there.
            struct Cut
            {
                bool takes = false;
                double t = 0.5, dE = MAX_ENERGY;
            };
            constexpr int kGrid = 64, kGolden = 40;
            constexpr double kTol = 1e-12;
            const auto best_cut = [&](const size_t u, const size_t x) {
                Cut c;
                struct Face
                {
                    std::array<Vector2d, 3> p;
                    int iu = 0, ix = 0;
                    bool take = false;
                };
                std::vector<Face> fs;
                double e0 = 0.;
                for (const size_t fid : get_one_ring_fids_for_vertex(u)) {
                    const auto vs = oriented_tri_vids(fid);
                    if (std::find(vs.begin(), vs.end(), x) == vs.end()) continue;
                    Face f;
                    size_t o = 0;
                    for (int j = 0; j < 3; ++j) {
                        f.p[j] = P(vs[j]);
                        if (vs[j] == u) {
                            f.iu = j;
                        } else if (vs[j] == x) {
                            f.ix = j;
                        } else {
                            o = vs[j];
                        }
                    }
                    f.take = on_front(fid, u, o);
                    c.takes = c.takes || f.take;
                    e0 += face_energy(f.p[0], f.p[1], f.p[2], false);
                    fs.push_back(f);
                }
                if (!c.takes || e0 >= MAX_ENERGY) {
                    c.takes = false;
                    return c;
                }
                const Vector2d pu = P(u), d = P(x) - P(u);
                const auto phi = [&](const double t) {
                    const Vector2d w = pu + t * d;
                    double e = 0.;
                    for (const Face& f : fs) {
                        std::array<Vector2d, 3> a = f.p, b = f.p;
                        a[f.ix] = w;
                        b[f.iu] = w;
                        const double ea = face_energy(a[0], a[1], a[2], f.take);
                        const double eb = face_energy(b[0], b[1], b[2], false);
                        if (ea >= MAX_ENERGY || eb >= MAX_ENERGY) return MAX_ENERGY;
                        e += ea + eb;
                    }
                    return e - e0;
                };
                int ii = 1;
                c.dE = phi(1. / kGrid);
                for (int i = 2; i < kGrid; ++i) {
                    const double v = phi(double(i) / kGrid);
                    if (v < c.dE) {
                        c.dE = v;
                        ii = i;
                    }
                }
                c.t = double(ii) / kGrid;
                if (c.dE < MAX_ENERGY) {
                    double lo = double(ii - 1) / kGrid, hi = double(ii + 1) / kGrid;
                    const double gr = 0.5 * (std::sqrt(5.) - 1.);
                    double p1 = hi - gr * (hi - lo), p2 = lo + gr * (hi - lo);
                    double f1 = phi(p1), f2 = phi(p2);
                    for (int it = 0; it < kGolden; ++it) {
                        if (f1 < f2) {
                            hi = p2;
                            p2 = p1;
                            f2 = f1;
                            p1 = hi - gr * (hi - lo);
                            f1 = phi(p1);
                        } else {
                            lo = p1;
                            p1 = p2;
                            f1 = f2;
                            p2 = lo + gr * (hi - lo);
                            f2 = phi(p2);
                        }
                    }
                    const double tm = 0.5 * (lo + hi), fm = phi(tm);
                    if (fm < c.dE) {
                        c.t = tm;
                        c.dE = fm;
                    }
                }
                return c;
            };
            // E's change when x joins whole: each face (x, a, b) with (a, b) on the front joins.
            const auto whole_dE = [&](const size_t x) {
                double dE = 0.;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    const auto vs = oriented_tri_vids(fid);
                    std::array<size_t, 2> ab;
                    int k = 0;
                    for (const size_t v : vs) {
                        if (v != x) ab[k++] = v;
                    }
                    if (!on_front(fid, ab[0], ab[1])) continue;
                    dE += face_energy(P(vs[0]), P(vs[1]), P(vs[2]), true) -
                          face_energy(P(vs[0]), P(vs[1]), P(vs[2]), false);
                }
                return dE;
            };
            // Whether x should join whole: that lowers E, and more than the best cut of every edge
            // from x to S where the band can take a face.
            const auto join_wins = [&](const size_t x) {
                const double dw = whole_dE(x);
                if (!(dw < -kTol)) return false;
                std::set<size_t> seen;
                for (const size_t fid : get_one_ring_fids_for_vertex(x)) {
                    for (const size_t v : oriented_tri_vids(fid)) {
                        if (v == x || !seen.insert(v).second || !onS(v)) continue;
                        const Cut c = best_cut(v, x);
                        if (c.takes && !(dw < c.dE)) return false;
                    }
                }
                return true;
            };

            // One pass over the edges (u, x) with u on S and x off it, as the mesh is at its
            // start, each at its turn on the mesh as the ones before left it; splits only if
            // `split`. Returns the joins made.
            const auto pass = [&](const bool split) {
                std::atomic<size_t> joined{0};
                // Joins refused in this pass, not tried again in it; x's entry is read and written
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
                    bool changed = false;
                    if (!refused_x[x] && join_wins(x)) {
                        if (join_whole(x)) {
                            ++joined;
                            return true;
                        }
                        changed = true; // split and undone
                        refused_x[x] = 1;
                        if (split) ++refused_join;
                    }
                    if (!split) return changed;
                    const Cut c = best_cut(u, x);
                    if (!c.takes) return changed;
                    ++candidates;
                    if (!(c.dE < -kTol)) return changed;
                    ++lowered;
                    if (split_take(u, x, c.t) != size_t(-1)) ++splits;
                    return true;
                });
                return joined.load();
            };
            // Joins first, pass after pass until one makes none, then one pass with the splits. A
            // join changes no connection and adds faces to S, so this ends. In one pass an edge
            // whose turn came before its neighbours joined was passed over (no front edge at u
            // yet), and its x waited a round: round 1 left 4 of A's vertices on the front (delta
            // 0.6, 12-06).
            m_edge_split_mode = EdgeSplitMode::TSplit;
            for (size_t made = 1; made > 0; ++join_passes) {
                made = pass(false);
                joins += made;
                if (made > 0) {
                    report(
                        fmt::format("tops_r{}_3_split_joins{}", round, join_passes + 1),
                        fmt::format("{} joins (x whole)", made));
                }
            }
            refused_s = refused_split = refused_into_x = 0; // counted in the last pass alone
            joins += pass(true);
            m_edge_split_mode = EdgeSplitMode::Midpoint;
        }
        report(
            fmt::format("tops_r{}_3_split", round),
            fmt::format(
                "{} join passes; then {} edges where the band can take a face, {} where a cut "
                "lowers E: {} splits; {} joins (x whole) in all; {} splits refused at s by the "
                "link "
                "condition; {} joins undone: {} "
                "for a split that took no face or was refused, {} for a split point the link "
                "condition kept out of x",
                join_passes,
                candidates.load(),
                lowered.load(),
                splits.load(),
                joins.load(),
                refused_s.load(),
                refused_join.load(),
                refused_split.load(),
                refused_into_x.load()));

        // ---- t_collapse, length collapses: main's gate (length < 4/5 l s) and rule (E over the
        // faces the collapse changes may not rise, a tie passes), shortest first; a -> b keeps b's
        // place, never removing a frozen a; S kept full (keeps_full()), the link condition and no
        // inversion (invariants()).
        std::atomic<size_t> length_collapses{0}, refused_full{0};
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
                    double before = 0., after = 0.;
                    bool bad = false;
                    for (const size_t fid : get_one_ring_fids_for_vertex(a)) {
                        const auto vs = oriented_tri_vids(fid);
                        const bool band = m_face_extra[fid].label == 2;
                        before += face_energy(P(vs[0]), P(vs[1]), P(vs[2]), band);
                        if (std::find(vs.begin(), vs.end(), b) != vs.end()) continue;
                        std::array<Vector2d, 3> p;
                        for (int j = 0; j < 3; ++j) p[j] = P(vs[j] == a ? b : vs[j]);
                        const double fe = face_energy(p[0], p[1], p[2], band);
                        if (fe >= MAX_ENERGY) bad = true;
                        after += fe;
                    }
                    if (bad || after > before) continue;
                    if (!keeps_full(a, b)) {
                        ++refused_full;
                        continue;
                    }
                    Tuple e = std::get<0>(e_opt.value());
                    if (e.vid(*this) != a) e = e.switch_vertex(*this);
                    if (!link_ok(e)) continue;
                    std::vector<Tuple> made;
                    if (collapse_edge(e, made)) {
                        ++length_collapses;
                        return true;
                    }
                }
                return false;
            });
        }
        report(
            fmt::format("tops_r{}_4_length_collapse", round),
            fmt::format(
                "{} collapses, {} refused for breaking S's fullness",
                length_collapses.load(),
                refused_full.load()));

        if (repaired == 0 && length_splits == 0 && splits == 0 && joins == 0 &&
            length_collapses == 0) {
            logger().info("\t[t_ops] round {} changed nothing: stop", round);
            break;
        }
        consolidate_mesh();
    }
    relabel();
    consolidate_mesh();
    m_t_ops = false;
}

} // namespace wmtk::components::topological_offset
