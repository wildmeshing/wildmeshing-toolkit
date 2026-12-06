#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/AMIPS2D.h>
#include <wmtk/utils/Logger.hpp>

#include <array>
#include <map>
#include <numeric>
#include <set>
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

    // The best t on [0, 1] for f (12-06, with the AMIPS term): f on a grid of kGrid steps, then a
    // golden-section search between the neighbours of the best inner grid point. f is finite at
    // t = 0 (nothing happens) and t = 1 (the join or the collapse) and grows without bound as a
    // sub-face flattens near either end, so the ends are compared as they are. t_best: 0 unless
    // some t lowers f; t_inner: the best t in (0, 1), the fallback where t = 1 is refused.
    constexpr int kGrid = 64, kGolden = 40;
    struct BestT
    {
        double t_best = 0., f_best = 0., t_inner = 0.5, f_inner = MAX_ENERGY, f0 = 0.;
    };
    const auto best_t = [&](const std::function<double(double)>& f, const bool with_one) {
        BestT r;
        std::vector<double> v(kGrid + 1);
        for (int i = 0; i <= kGrid; ++i) v[i] = f(double(i) / kGrid);
        r.f0 = v[0];
        int ii = 1;
        for (int i = 2; i < kGrid; ++i) {
            if (v[i] < v[ii]) ii = i;
        }
        r.t_inner = double(ii) / kGrid;
        r.f_inner = v[ii];
        if (v[ii] < MAX_ENERGY) {
            double lo = double(ii - 1) / kGrid, hi = double(ii + 1) / kGrid;
            const double g = 0.5 * (std::sqrt(5.) - 1.);
            double c = hi - g * (hi - lo), d = lo + g * (hi - lo), fc = f(c), fd = f(d);
            for (int it = 0; it < kGolden; ++it) {
                if (fc < fd) {
                    hi = d;
                    d = c;
                    fd = fc;
                    c = hi - g * (hi - lo);
                    fc = f(c);
                } else {
                    lo = c;
                    c = d;
                    fc = fd;
                    d = lo + g * (hi - lo);
                    fd = f(d);
                }
            }
            const double tm = 0.5 * (lo + hi), fm = f(tm);
            if (fm < r.f_inner) {
                r.t_inner = tm;
                r.f_inner = fm;
            }
        }
        r.t_best = 0.;
        r.f_best = r.f0;
        const double tol = 1e-12 * (1. + std::abs(r.f0));
        if (r.f_inner < r.f_best - tol) {
            r.t_best = r.t_inner;
            r.f_best = r.f_inner;
        }
        if (with_one && v[kGrid] < r.f_best - tol) {
            r.t_best = 1.;
            r.f_best = v[kGrid];
        }
        return r;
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
            const CellTag& t1 = m_face_attribute[e.fid(*this)].tags;
            const CellTag& t2 = m_face_attribute[other->fid(*this)].tags;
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
                    m_t_ops_entity = -2; // no tag: the mesh alone
                    ok = substructure_link_condition(e);
                }
                for (const int64_t tag : tags) {
                    m_t_ops_entity = tag;
                    ok = ok && substructure_link_condition(e);
                }
                m_t_ops_entity = -1;
                return ok;
            }
        }
        return substructure_link_condition(e);
    };

    report("tops_start", "");
    const int max_rounds = m_offset_params.max_rounds;
    for (int round = 1; round <= max_rounds; ++round) {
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
        size_t length_splits = 0;
        {
            std::vector<std::array<size_t, 2>> due;
            for (const Tuple& e : get_edges()) {
                if (split_edge_is_due(e))
                    due.push_back({{e.vid(*this), e.switch_vertex(*this).vid(*this)}});
            }
            m_edge_split_mode = EdgeSplitMode::Midpoint;
            for (const auto& [u, v] : due) {
                const Tuple e = get_tuple_from_edge(simplex::Edge(u, v));
                reserve_free_slots(cell_slot_bound(e), 1);
                std::vector<Tuple> made;
                if (!split_edge(e, made)) {
                    log_and_throw_error("length split: the split of edge ({}, {}) failed", u, v);
                }
                ++length_splits;
            }
            relabel();
        }
        report(
            fmt::format("tops_r{}_2_length_split", round),
            fmt::format("{} splits", length_splits));

        // ---- t_split, split.
        std::vector<char> inS(vert_capacity(), 0);
        for (const Tuple& v : get_vertices())
            inS[v.vid(*this)] = m_vertex_extra[v.vid(*this)].label != 0;
        struct Cross
        {
            size_t u, x;
            double t = 0.;
            std::vector<size_t> cells; // the faces off S at the edge
        };
        std::vector<Cross> cross;
        std::map<std::array<size_t, 2>, size_t> cross_of;
        for (const Tuple& e : get_edges()) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            if (inS[a] == inS[b]) continue;
            Cross c;
            c.u = inS[a] ? a : b;
            c.x = inS[a] ? b : a;
            for (const size_t fid : get_one_ring_fids_for_vertex(c.u)) {
                const auto vs = oriented_tri_vids(fid);
                if (m_face_extra[fid].label == 0 &&
                    std::find(vs.begin(), vs.end(), c.x) != vs.end())
                    c.cells.push_back(fid);
            }
            cross_of[{{std::min(a, b), std::max(a, b)}}] = cross.size();
            cross.push_back(c);
        }
        const auto cross_index = [&](const size_t a, const size_t b) {
            return cross_of.at({{std::min(a, b), std::max(a, b)}});
        };
        // The faces a crossing edge's split changes, as the march makes them: each face off S at
        // the edge, subdivided by the splits of its crossing edges in their order in `cross` (the
        // order the splits are applied in), t in [0, 1), at t = 0 none. A sub-face is band iff
        // each corner is on S or a split point. Its energy: E's terms (face_energy()).
        struct LP
        {
            Vector2d p;
            int64_t id; // >= 0 a vertex, -(k + 1) the split point of cross[k]
        };
        const auto cell_energy_now = [&](const size_t fid) {
            const auto vs = oriented_tri_vids(fid);
            std::vector<std::array<LP, 3>> tris = {
                {{LP{P(vs[0]), int64_t(vs[0])},
                  LP{P(vs[1]), int64_t(vs[1])},
                  LP{P(vs[2]), int64_t(vs[2])}}}};
            std::vector<size_t> ks;
            for (int j = 0; j < 3; ++j) {
                if (inS[vs[j]] != inS[vs[(j + 1) % 3]])
                    ks.push_back(cross_index(vs[j], vs[(j + 1) % 3]));
            }
            std::sort(ks.begin(), ks.end());
            for (const size_t k : ks) {
                const Cross& c = cross[k];
                if (c.t <= 0.) continue;
                const LP w{P(c.u) + c.t * (P(c.x) - P(c.u)), -int64_t(k) - 1};
                std::vector<std::array<LP, 3>> out;
                for (const auto& t : tris) {
                    int iu = -1, ix = -1;
                    for (int j = 0; j < 3; ++j) {
                        if (t[j].id == int64_t(c.u)) iu = j;
                        if (t[j].id == int64_t(c.x)) ix = j;
                    }
                    if (iu < 0 || ix < 0) {
                        out.push_back(t);
                        continue;
                    }
                    const LP& r1 = t[(iu + 1) % 3];
                    const LP& r2 = t[(iu + 2) % 3];
                    if (r1.id == int64_t(c.x)) {
                        out.push_back({{t[iu], w, r2}});
                        out.push_back({{w, r1, r2}});
                    } else {
                        out.push_back({{t[iu], r1, w}});
                        out.push_back({{w, r1, r2}});
                    }
                }
                tris = out;
            }
            double e = 0.;
            for (const auto& t : tris) {
                bool band = true;
                for (const LP& q : t) {
                    band = band && (q.id < 0 || (size_t(q.id) < inS.size() && inS[size_t(q.id)]));
                }
                const double fe = face_energy(t[0].p, t[1].p, t[2].p, band);
                if (fe >= MAX_ENERGY) return MAX_ENERGY;
                e += fe;
            }
            return e;
        };
        const auto phi_k = [&](const size_t k, const double t) {
            const double keep = cross[k].t;
            cross[k].t = t;
            double sum = 0.;
            for (const size_t fid : cross[k].cells) {
                const double e = cell_energy_now(fid);
                if (e >= MAX_ENERGY) {
                    sum = MAX_ENERGY;
                    break;
                }
                sum += e;
            }
            cross[k].t = keep;
            return sum;
        };
        // Each edge's t: the best on [0, 1] (best_t()), the other t held; sweeps until no t moves.
        constexpr int kSweeps = 40;
        int sweeps = 0;
        while (sweeps < kSweeps) {
            ++sweeps;
            size_t moved = 0;
            for (size_t k = 0; k < cross.size(); ++k) {
                const BestT r = best_t([&](const double t) { return phi_k(k, t); }, false);
                // Moved only where E drops by more than best_t()'s tolerance: the golden-section
                // search pins t to about 1e-10, and coupled edges nudge each other's t by up to
                // 4e-7 with E unchanged to 7 digits (MEASURED 12-06, the sweeps that hit kSweeps).
                const double f_now = phi_k(k, cross[k].t);
                if (r.f_best < f_now - 1e-12 * (1. + std::abs(f_now))) {
                    cross[k].t = r.t_best;
                    ++moved;
                }
            }
            if (moved == 0) break;
        }
        // Apply: t > 0 splits the edge, at its midpoint (v0.2, 12-06). E decides whether the band
        // grows across the edge, not where its split point goes: that is left to the length
        // collapses and the t moves, the join (t = 1) included. Placed at the best t, the split
        // point sat at t ~ 0.98: along every crossing edge the band term falls up to t = 1 and the
        // AMIPS term only rises once the face left between the split point and x is nearly flat,
        // so each such face was a sliver (round 1 of the scene with A, R1, R2, R3: 49 of 50 split
        // points at t > 0.95, 74 faces of quality < 0.05). Where two of them met across an
        // outside edge they left a strip only a front-onto-front collapse could close, which the
        // link condition refuses. At the midpoint (same scene): 0 such faces after round 1, front-
        // onto-front refusals 31 -> 2, outside faces with every corner on S at the end 5 -> 0, E
        // unchanged (-2.1957); the faces of quality < 0.05 left (19) all lie where the front meets
        // R1 or R2 and contact is refused (MEASURED 12-06).
        std::vector<char> new_pt(vert_capacity() + 2 * cross.size() + 8, 0);
        size_t splits = 0;
        m_edge_split_mode = EdgeSplitMode::TSplit;
        for (size_t k = 0; k < cross.size(); ++k) {
            const Cross& c = cross[k];
            if (c.t <= 0.) continue;
            const Tuple e = get_tuple_from_edge(simplex::Edge(c.u, c.x));
            reserve_free_slots(cell_slot_bound(e), 1);
            m_t_split.from = c.u;
            m_t_split.fraction = Rational(0.5);
            m_t_split.new_vertex = size_t(-1);
            std::vector<Tuple> made;
            if (!split_edge(e, made) || m_t_split.new_vertex == size_t(-1)) {
                log_and_throw_error("t_split: the split of edge ({}, {}) failed", c.u, c.x);
            }
            const size_t w = m_t_split.new_vertex;
            if (w >= new_pt.size()) new_pt.resize(w + 1, 0);
            new_pt[w] = 1;
            ++splits;
        }
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        size_t taken = 0;
        for (const Tuple& f : get_faces()) {
            const size_t fid = f.fid(*this);
            if (m_face_extra[fid].label != 0) continue;
            const auto vs = oriented_tri_vids(fid);
            bool all = true;
            for (const size_t v : vs) {
                all = all && ((v < inS.size() && inS[v]) || (v < new_pt.size() && new_pt[v]));
            }
            if (all) {
                add_band(fid);
                ++taken;
            }
        }
        report(
            fmt::format("tops_r{}_3_split", round),
            fmt::format(
                "{} crossing edges, {} sweeps, {} splits, {} faces to the band",
                cross.size(),
                sweeps,
                splits,
                taken));

        // ---- t_collapse.
        std::set<std::array<size_t, 2>> candidates;
        {
            std::vector<char> front(vert_capacity(), 0);
            for (const Tuple& e : get_edges()) {
                const std::optional<Tuple> other = e.switch_face(*this);
                if (!other) continue;
                if ((m_face_extra[e.fid(*this)].label != 0) !=
                    (m_face_extra[other->fid(*this)].label != 0)) {
                    front[e.vid(*this)] = front[e.switch_vertex(*this).vid(*this)] = 1;
                }
            }
            for (const Tuple& e : get_edges()) {
                const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
                if (front[a] || front[b]) candidates.insert({{std::min(a, b), std::max(a, b)}});
            }
        }
        // t_collapse with a t of its own (12-06): along an edge (a, b) with an end on the front, a
        // slides to a + t (b - a), t the best on [0, 1] of E over a's ring (best_t(); the faces at
        // b gone at t = 1); t = 1 is the collapse a -> b, if the link condition allows it (refused:
        // the best inner t); 0 < t < 1 moves a, no label or connection changing. A frozen a does
        // not move. Before the length collapses (12-06): a split point the energy splits put at the
        // midpoint is slid to its best t first, so a length collapse that would undo it raises E
        // and its own rule refuses it. In the other order the length collapses removed every
        // energy split point before the t moves saw it (80 rounds of the scene with A, R1, R2, R3,
        // rounds 10-80: 55 of 55, one edge split again in 13 consecutive rounds), and no round
        // ever changed nothing.
        size_t collapsed = 0, moves = 0, refused_collapse = 0;
        for (const auto& cand : candidates) {
            for (int dir = 0; dir < 2; ++dir) {
                const size_t a = cand[dir], b = cand[1 - dir];
                if (!tuple_from_vertex(a).is_valid(*this) || !tuple_from_vertex(b).is_valid(*this))
                    break;
                const auto e_opt = try_tuple_from_edge({{a, b}});
                if (!e_opt.has_value()) break;
                if (frozen(a)) continue;
                const Vector2d pa = P(a), pb = P(b), d = pb - pa;
                const std::vector<size_t> ring = get_one_ring_fids_for_vertex(a);
                const auto phi = [&](const double t) {
                    const Vector2d pt = pa + t * d;
                    double sum = 0.;
                    for (const size_t fid : ring) {
                        const auto vs = oriented_tri_vids(fid);
                        if (t >= 1. && std::find(vs.begin(), vs.end(), b) != vs.end()) continue;
                        std::array<Vector2d, 3> p;
                        for (int j = 0; j < 3; ++j) p[j] = vs[j] == a ? pt : P(vs[j]);
                        const double fe =
                            face_energy(p[0], p[1], p[2], m_face_extra[fid].label == 2);
                        if (fe >= MAX_ENERGY) return MAX_ENERGY;
                        sum += fe;
                    }
                    return sum;
                };
                const BestT r = best_t(phi, true);
                double t = r.t_best;
                if (!(t > 0.)) continue;
                if (t >= 1.) {
                    Tuple e = std::get<0>(e_opt.value());
                    if (e.vid(*this) != a) e = e.switch_vertex(*this);
                    if (link_ok(e)) {
                        std::vector<Tuple> made;
                        if (collapse_edge(e, made)) {
                            ++collapsed;
                            break;
                        }
                    }
                    ++refused_collapse;
                    if (!(r.f_inner < r.f0 - 1e-12 * (1. + std::abs(r.f0)))) continue;
                    t = r.t_inner;
                }
                // Undone in full on an inversion: an un-rounded a keeps its exact position.
                const auto saved = m_vertex_attribute[a];
                set_vertex_position(a, pa + t * d);
                bool inverted = false;
                for (const size_t fid : get_one_ring_fids_for_vertex(a)) {
                    inverted = inverted || is_inverted(oriented_tri_vids(fid));
                }
                if (inverted) {
                    m_vertex_attribute[a] = saved;
                    continue;
                }
                ++moves;
                break;
            }
        }
        report(
            fmt::format("tops_r{}_4_t_move", round),
            fmt::format(
                "{} collapses, {} moves, {} collapses refused by the link condition or an "
                "inversion",
                collapsed,
                moves,
                refused_collapse));

        // ---- t_collapse, length collapses: main's gate (length < 4/5 l s) and rule (E over the
        // faces the collapse changes may not rise, a tie passes), shortest first; a -> b keeps b's
        // place, never removing a frozen a; the link condition and no inversion (invariants()).
        size_t length_collapses = 0;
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
            for (const auto& [l2, ab] : short_edges) {
                for (int dir = 0; dir < 2; ++dir) {
                    const size_t a = ab[dir], b = ab[1 - dir];
                    if (!tuple_from_vertex(a).is_valid(*this) ||
                        !tuple_from_vertex(b).is_valid(*this))
                        break;
                    const auto e_opt = try_tuple_from_edge({{a, b}});
                    if (!e_opt.has_value()) break;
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
                    Tuple e = std::get<0>(e_opt.value());
                    if (e.vid(*this) != a) e = e.switch_vertex(*this);
                    if (!link_ok(e)) continue;
                    std::vector<Tuple> made;
                    if (collapse_edge(e, made)) {
                        ++length_collapses;
                        break;
                    }
                }
            }
        }
        report(
            fmt::format("tops_r{}_5_length_collapse", round),
            fmt::format("{} collapses", length_collapses));

        if (repaired == 0 && length_splits == 0 && splits == 0 && length_collapses == 0 &&
            collapsed == 0 && moves == 0) {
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
