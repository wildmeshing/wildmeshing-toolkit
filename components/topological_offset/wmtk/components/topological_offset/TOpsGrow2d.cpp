#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SimplicialEmbedding.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <tuple>
#include <vector>

namespace wmtk::components::topological_offset {

// EXPERIMENTAL_t_ops_grow (12-11): the growth loop of
// offset-runs/loop_v01_cpp_2026-12-06/vertex_take/DESIGN.md, "THE DESIGN, 12-11 evening" (rules
// 1-9; argued, not proven). Cited below by rule number. Remeshing is out of this loop.
//
// Terms (DESIGN.md's table): O = the band's simplices, I = where it starts (the input complex,
// label 1), D / D' = the allowed / forbidden simplices, full = every simplex whose vertices are
// all in the set is in the set, front = the vertices of O whose star holds a simplex not in O.
//
// Membership in O is per simplex (rule 1: O may hold an allowed simplex without its forbidden
// faces, e.g. the edge between two forbidden points, or a hair edge with no triangle): the
// vertex, edge and face labels, 1 on I, 2 on the rest of O, 0 off O. Every split carries a
// simplex's label to its pieces (the marching split hooks, EdgeSplittingTri.cpp), which is rule
// 4's "a new simplex keeps the membership of the simplex it splits": the embedding of D or D'
// may split a simplex of O (the edge between two forbidden points, full_and_passage_2d.png: its
// midpoint is then a front vertex), and the embedding of O splits only simplices off O, whose
// pieces stay off O. Permission is read from the tags (allowed_vertex() etc. below), which the
// same hooks carry: a face's region tags go to its pieces, an edge's curve tags to its halves,
// a split's new interior edge has none, a new vertex is no input point; so a new simplex takes
// the permission of the simplex it splits, as rule 4 asks, without a stored flag.
void TopoOffsetTriMesh::t_ops_grow()
{
    using Direction = Parameters::Offset::Direction;
    // Several bands (DESIGN.md rule 8; the rules below PROVISIONAL, 12-11 night, Uday to decide):
    // band k per entry k of offsets, grown from its own input I_k to its own delta_k on f_k, the
    // distance to I_k alone. A simplex is in at most one band: a take claims only simplices in
    // no band, and a face in another band is left out of the join test and of the claim, as a
    // forbidden face is, so bands touch but share no simplex. Each band's join test reads its own
    // band only. One order over all bands: (f_k(s) / delta_k, k, f_k(s), vertex id). One entry is
    // the one-band loop unchanged.
    const size_t nb = m_offset_params.offsets.size();
    for (size_t k = 0; k < nb; ++k) {
        if (m_offset_params.direction(k) != Direction::Out) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: entries with direction 'out' only");
        }
    }
    if (nb > 1 &&
        !(m_offset_params.t_ops_grow_no_band_splits && m_offset_params.t_ops_grow_claim_joinable)) {
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: several entries need EXPERIMENTAL_t_ops_grow_no_band_splits "
            "and EXPERIMENTAL_t_ops_grow_claim_joinable");
    }
    if (!m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    // Rule 7 (PROVISIONAL): batches are built and run serially, so the result does not depend on
    // the thread count.
    if (NUM_THREADS != 0) log_and_throw_error("EXPERIMENTAL_t_ops_grow: num_threads 0 only");
    const auto t_start = std::chrono::steady_clock::now();
    const auto elapsed = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    };
    const double delta = region_delta(-1);
    const std::shared_ptr<const ExactBandIntegral2D>& bx = band_exact_for(-1);
    // The metric (rule 9): f = the exact distance to I, read at vertices and traced along an
    // edge. "f <= delta" is read with the trace's own tolerance (sphere_trace_tol(), the loop's
    // inside_or_on()): a cut vertex lies within tol of the level set, in doubles either side.
    const double tol = sphere_trace_tol(delta);
    const auto P = [&](const size_t v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; };
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    // Per band: delta_k, its tolerance, and f_k, the minimum over the pieces of I that entry k
    // owns (m_region_offset) of their exact distances. One entry: f_0 is f.
    std::vector<double> deltas(nb), tols(nb);
    std::vector<std::vector<int>> pieces(nb);
    for (size_t k = 0; k < nb; ++k) {
        deltas[k] = nb == 1 ? delta : m_offset_params.offsets[k].target_distance;
        tols[k] = sphere_trace_tol(deltas[k]);
    }
    if (nb > 1) {
        for (size_t r = 0; r < m_region_band_exact.size() && r < m_region_offset.size(); ++r) {
            if (m_region_offset[r] >= 0 && size_t(m_region_offset[r]) < nb)
                pieces[size_t(m_region_offset[r])].push_back(int(r));
        }
        for (size_t k = 0; k < nb; ++k) {
            if (pieces[k].empty())
                log_and_throw_error("EXPERIMENTAL_t_ops_grow: entry {} has no input", k);
        }
    }
    const auto dist_k = [&](const int k, const Vector2d& q) {
        if (nb == 1) return bx->distance(q);
        double d = std::numeric_limits<double>::infinity();
        for (const int r : pieces[size_t(k)]) d = std::min(d, band_exact_for(r)->distance(q));
        return d;
    };
    const auto within_k = [&](const int k, const size_t v) {
        return dist_k(k, P(v)) <= deltas[size_t(k)] + tols[size_t(k)];
    };

    std::vector<CellTag> out_ids_k(nb);
    CellTag out_ids; // every band's
    for (size_t k = 0; k < nb; ++k) {
        for (const std::string& name : m_offset_params.offsets[k].output_tags) {
            const auto it = m_tag_name_to_id.find(name);
            if (it == m_tag_name_to_id.end()) {
                log_and_throw_error("EXPERIMENTAL_t_ops_grow: output tag {} is not a tag", name);
            }
            out_ids_k[k].insert(it->second);
            out_ids.insert(it->second);
        }
    }
    // Rule 2 (PROVISIONAL), two permissions. A tag is allowed if EXPERIMENTAL_t_ops_allow_contact
    // pairs it with an output tag of the band, whatever the contact type (through or weld; the
    // selection's weld pair is added by EXPERIMENTAL_t_ops_no_march), else forbidden (contact
    // none). A wall the band may lie on is an allowed curve on a forbidden region's boundary.
    // Per band, by its own output tags; every band's output tags are no permission tag.
    std::vector<std::set<int64_t>> allowed_tags(nb);
    for (const auto& [n1, n2, type] : m_offset_params.t_ops_allow_contact) {
        const auto i1 = m_tag_name_to_id.find(n1), i2 = m_tag_name_to_id.find(n2);
        if (i1 == m_tag_name_to_id.end() || i2 == m_tag_name_to_id.end()) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_allow_contact: unknown tag in ({}, {})",
                n1,
                n2);
        }
        for (size_t k = 0; k < nb; ++k) {
            if (out_ids_k[k].count(i1->second)) allowed_tags[k].insert(i2->second);
            if (out_ids_k[k].count(i2->second)) allowed_tags[k].insert(i1->second);
        }
    }
    for (size_t k = 0; k < nb; ++k) {
        std::string a, f;
        for (const auto& [id, name] : m_tag_id_to_name) {
            if (id == 0 || out_ids.count(id)) continue;
            (allowed_tags[k].count(id) ? a : f) += " " + name;
        }
        logger().info(
            "\t[grow] {}allowed tags:{}; forbidden tags:{}",
            nb == 1 ? "" : fmt::format("band {}: ", k + 1),
            a,
            f);
    }
    // The tagged objects of one dimension containing a simplex: tagged if any, forbidden if any
    // of them is (the simplest reading where two of one dimension disagree, e.g. an edge between
    // an allowed and a forbidden region: a forbidden region is closed, its boundary forbidden).
    struct Perm
    {
        bool tagged = false, forbidden = false;
    };
    const auto add_tag = [&](Perm& p, const int k, const int64_t id) {
        if (id == 0 || out_ids.count(id)) return;
        p.tagged = true;
        if (!allowed_tags[size_t(k)].count(id)) p.forbidden = true;
    };
    const auto add_region = [&](Perm& p, const int k, const size_t fid) {
        for (const int64_t id : m_face_attribute[fid].tags) add_tag(p, k, id);
    };
    const auto add_curve = [&](Perm& p, const int k, const Tuple& e) {
        for (const int64_t id : edge_own_tags_held(e)) add_tag(p, k, id);
    };
    const auto edge_tuple = [&](const size_t a, const size_t b) {
        return get_tuple_from_edge(simplex::Edge(a, b));
    };
    // Rule "permission": the lowest-dimensional tagged object containing the simplex (point,
    // then curve, then region); untagged = allowed. For band k.
    const auto allowed_face_k = [&](const int k, const size_t fid) {
        Perm r;
        add_region(r, k, fid);
        return !r.forbidden;
    };
    const auto allowed_edge_k = [&](const int k, const size_t a, const size_t b) {
        Perm c;
        add_curve(c, k, edge_tuple(a, b));
        if (c.tagged) return !c.forbidden;
        Perm r;
        for (const size_t fid : get_incident_fids_for_edge(a, b)) add_region(r, k, fid);
        return !r.forbidden;
    };
    const auto allowed_vertex_k = [&](const int k, const size_t v) {
        Perm p;
        for (const auto& [id, bit] : m_point_tag_bit) {
            if (vertex_has_point(v, bit)) add_tag(p, k, id);
        }
        if (p.tagged) return !p.forbidden;
        Perm c;
        for (const Tuple& e : get_one_ring_edges_for_vertex(v)) add_curve(c, k, e);
        if (c.tagged) return !c.forbidden;
        Perm r;
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) add_region(r, k, fid);
        return !r.forbidden;
    };

    // Membership in O (labels, see the top).
    const auto eid_of = [&](const size_t a, const size_t b) {
        return edge_id_from_simplex(simplex::Edge(a, b));
    };
    const auto fid_of = [&](const size_t a, const size_t b, const size_t c) {
        return tuple_from_simplex(simplex::Face(a, b, c)).fid(*this);
    };
    const auto inO_v = [&](const size_t v) { return m_vertex_extra[v].label != 0; };
    const auto inO_e = [&](const size_t a, const size_t b) {
        return m_edge_extra[eid_of(a, b)].label != 0;
    };
    const auto inO_f = [&](const size_t fid) { return m_face_extra[fid].label != 0; };
    // The band of a simplex of O, kept here by vertex ids (the labels say "in a band", these say
    // which): set from the entries at the start and by each claim. -1 off O; -2 in O with no band
    // recorded, which a split of a simplex of O would leave (none is split after the initial
    // embedding with no band splits: counted each round, must stay 0).
    std::vector<int> vband;
    std::map<std::array<size_t, 2>, int> eband;
    std::map<std::array<size_t, 3>, int> fband;
    const auto ekey = [](const size_t a, const size_t b) {
        return std::array<size_t, 2>{{std::min(a, b), std::max(a, b)}};
    };
    const auto fkey = [&](const size_t fid) {
        const auto vs = oriented_tri_vids(fid);
        std::array<size_t, 3> k{{vs[0], vs[1], vs[2]}};
        std::sort(k.begin(), k.end());
        return k;
    };
    const auto band_v = [&](const size_t v) {
        if (m_vertex_extra[v].label == 0) return -1;
        return v < vband.size() && vband[v] >= 0 ? vband[v] : -2;
    };
    const auto band_e = [&](const size_t a, const size_t b) {
        if (!inO_e(a, b)) return -1;
        const auto it = eband.find(ekey(a, b));
        return it == eband.end() ? -2 : it->second;
    };
    const auto band_f = [&](const size_t fid) {
        if (!inO_f(fid)) return -1;
        const auto it = fband.find(fkey(fid));
        return it == fband.end() ? -2 : it->second;
    };
    // Permission of a simplex as the frames show it: for its band if in one, else forbidden to
    // every band.
    const auto allowed_vertex = [&](const size_t v) {
        const int k = band_v(v);
        if (k >= 0) return allowed_vertex_k(k, v);
        for (size_t j = 0; j < nb; ++j) {
            if (allowed_vertex_k(int(j), v)) return true;
        }
        return false;
    };
    const auto allowed_edge = [&](const size_t a, const size_t b) {
        const int k = band_e(a, b);
        if (k >= 0) return allowed_edge_k(k, a, b);
        for (size_t j = 0; j < nb; ++j) {
            if (allowed_edge_k(int(j), a, b)) return true;
        }
        return false;
    };
    const auto allowed_face = [&](const size_t fid) {
        const int k = band_f(fid);
        if (k >= 0) return allowed_face_k(k, fid);
        for (size_t j = 0; j < nb; ++j) {
            if (allowed_face_k(int(j), fid)) return true;
        }
        return false;
    };

    // A set of simplices by membership tests: D_k, D'_k and O (every band's).
    struct SetDef
    {
        std::string name;
        std::function<bool(size_t)> v;
        std::function<bool(size_t, size_t)> e;
        std::function<bool(size_t)> f; // by face id
    };
    std::vector<SetDef> setD, setDp;
    for (size_t j = 0; j < nb; ++j) {
        const int k = int(j);
        setD.push_back(
            {"D",
             [&, k](const size_t v) { return allowed_vertex_k(k, v); },
             [&, k](const size_t a, const size_t b) { return allowed_edge_k(k, a, b); },
             [&, k](const size_t f) { return allowed_face_k(k, f); }});
        setDp.push_back(
            {"D'",
             [&, k](const size_t v) { return !allowed_vertex_k(k, v); },
             [&, k](const size_t a, const size_t b) { return !allowed_edge_k(k, a, b); },
             [&, k](const size_t f) { return !allowed_face_k(k, f); }});
    }
    const SetDef setO{"O", inO_v, inO_e, inO_f};

    // Fullness by the definition (rule 3): the edges and faces whose vertices are all in S but
    // which are not in S. Over the mesh, or over the closed star of one vertex (what a take
    // reads).
    struct NotFull
    {
        size_t edges = 0, faces = 0;
        size_t total() const { return edges + faces; }
    };
    const auto not_full_in = [&](const SetDef& S,
                                 const std::vector<std::array<size_t, 2>>& edges,
                                 const std::vector<size_t>& fids) {
        NotFull n;
        for (const auto& [a, b] : edges) {
            if (S.v(a) && S.v(b) && !S.e(a, b)) ++n.edges;
        }
        for (const size_t fid : fids) {
            const auto vs = oriented_tri_vids(fid);
            if (S.v(vs[0]) && S.v(vs[1]) && S.v(vs[2]) && !S.f(fid)) ++n.faces;
        }
        return n;
    };
    const auto all_edges = [&]() {
        std::vector<std::array<size_t, 2>> es;
        for (const Tuple& e : get_edges())
            es.push_back({{e.vid(*this), e.switch_vertex(*this).vid(*this)}});
        return es;
    };
    const auto all_fids = [&]() {
        std::vector<size_t> fs;
        for (const Tuple& f : get_faces()) fs.push_back(f.fid(*this));
        return fs;
    };
    const auto not_full = [&](const SetDef& S) { return not_full_in(S, all_edges(), all_fids()); };
    const auto closed_star = [&](const size_t s) {
        const std::vector<size_t> fids = get_one_ring_fids_for_vertex(s);
        std::set<std::array<size_t, 2>> es;
        for (const size_t fid : fids) {
            const auto vs = oriented_tri_vids(fid);
            for (int j = 0; j < 3; ++j) {
                es.insert({{std::min(vs[j], vs[(j + 1) % 3]), std::max(vs[j], vs[(j + 1) % 3])}});
            }
        }
        return std::make_pair(std::vector<std::array<size_t, 2>>(es.begin(), es.end()), fids);
    };
    const auto link = [&](const size_t s) {
        std::set<size_t> ring;
        for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
            for (const size_t u : oriented_tri_vids(fid)) {
                if (u != s) ring.insert(u);
            }
        }
        return std::vector<size_t>(ring.begin(), ring.end());
    };

    // The split of edge (s, x) at s + fraction (x - s), exact (the loop's split_at(), with the
    // trace's rational fraction rather than its double). Returns the new vertex.
    const auto split_from = [&](const size_t s, const size_t x, const Rational& fraction) {
        const Tuple e = edge_tuple(s, x);
        reserve_free_slots(cell_slot_bound(e), 1);
        m_edge_split_mode = EdgeSplitMode::TSplit;
        m_t_split.local().from = s;
        m_t_split.local().fraction = fraction;
        m_t_split.local().new_vertex = size_t(-1);
        std::vector<Tuple> made;
        if (!split_edge(e, made) || m_t_split.local().new_vertex == size_t(-1)) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed", s, x);
        }
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        return m_t_split.local().new_vertex;
    };
    const auto dist_at = [&](const Vector2d& q) { return bx->distance(q); };

    // Rule 4: the embedding, today's repair (the shared simplicial_embedding(): faces outside S
    // whose edges are all in S, then edges outside S whose vertices are, midpoint splits),
    // applied to D, D' and O. Applied to D and D' both: on the one that is open near an object
    // it splits nothing (an open set is full, and the shared passes then find no face or edge to
    // split), so this is "whichever is closed" without deciding which. Returns the splits.
    const auto embed = [&](const SetDef& S) {
        const wmtk::utils::TriComplex K{
            [&](const size_t v) { return S.v(v); },
            [&](const Tuple& e) { return S.e(e.vid(*this), e.switch_vertex(*this).vid(*this)); },
            [&](const Tuple& f) { return S.f(f.fid(*this)); }};
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        const wmtk::utils::SimplicialEmbeddingStats st =
            wmtk::utils::simplicial_embedding(*this, K);
        if (st.refused > 0) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: {} splits refused embedding {}",
                st.refused,
                S.name);
        }
        return st.faces_split + st.edges_split;
    };
    // EXPERIMENTAL_t_ops_grow_farthest (rule 9's "later", an EXPERIMENT): O's edges with both
    // ends in O and not in O (notches) are split where f peaks along the edge, not at the
    // midpoint. The peak: f sampled at 64 points of the edge, then a ternary search between the
    // best sample's neighbours (f is the lower envelope of distances to I's simplices, each
    // convex along the edge, so a peak inside lies where two meet: on I's medial axis). Where f
    // has no peak inside the edge, more than tol (the trace's tolerance) above both ends, the
    // farthest point is an end and there is no split ("the next split has nowhere to go",
    // DESIGN.md's open problem): the notch stays, and O is not full there (logged as such; a
    // deviation from rule 3 this option makes on purpose). Returns the fraction from a, or none.
    const auto farthest_fraction = [&](const size_t a, const size_t b) -> std::optional<Rational> {
        const int n = 64;
        int best = 1;
        double bestf = -1.;
        for (int i = 1; i < n; ++i) {
            const double fv = dist_at(P(a) + (double(i) / n) * (P(b) - P(a)));
            if (fv > bestf) {
                bestf = fv;
                best = i;
            }
        }
        if (bestf <= std::max(dist(a), dist(b)) + tol) return std::nullopt;
        double lo = double(best - 1) / n, hi = double(best + 1) / n;
        for (int it = 0; it < 60; ++it) {
            const double m1 = lo + (hi - lo) / 3., m2 = hi - (hi - lo) / 3.;
            if (dist_at(P(a) + m1 * (P(b) - P(a))) < dist_at(P(a) + m2 * (P(b) - P(a)))) {
                lo = m1;
            } else {
                hi = m2;
            }
        }
        return Rational(0.5 * (lo + hi));
    };
    std::set<std::array<size_t, 2>> unsplit; // farthest: notches left whole (no peak inside)
    // The O embedding, logged: its edge splits and the shortest edge split (where a band meets
    // itself the gap halves every round, DESIGN.md "Known open problem").
    double shortest_split = std::numeric_limits<double>::infinity();
    std::map<size_t, std::array<size_t, 2>> notch_vertex; // LOG-ONLY: notch split vertex -> ends
    size_t notch_by_end = 0, notch_by_other = 0; // LOG-ONLY: per round, who claimed one
    // EXPERIMENTAL_t_ops_grow_apex_splits: an apex of notch (a, b), a triangle (a, b, y) on it
    // with y, (a, y) and (b, y) in O. A take at y can claim the triangle (it meets O along two
    // edges) and the notch with it; a notch with no apex lies between two parts of O that only
    // a change of topology could join.
    const auto has_apex = [&](const size_t a, const size_t b) {
        for (const size_t fid : get_incident_fids_for_edge(a, b)) {
            for (const size_t y : oriented_tri_vids(fid)) {
                if (y != a && y != b && inO_v(y) && inO_e(a, y) && inO_e(b, y)) return true;
            }
        }
        return false;
    };
    const auto embed_O = [&]() -> size_t {
        // EXPERIMENTAL_t_ops_grow_no_band_splits: O is never embedded; a notch waits for a take
        // at its apex to claim it whole as a free face.
        if (m_offset_params.t_ops_grow_no_band_splits) return 0;
        std::vector<std::array<size_t, 2>> notch;
        for (const auto& [a, b] : all_edges()) {
            if (inO_v(a) && inO_v(b) && !inO_e(a, b)) {
                notch.push_back({{a, b}});
                shortest_split = std::min(shortest_split, (P(a) - P(b)).norm());
            }
        }
        // LOG-ONLY (12-11): the 12 shortest notches of each embedding, with f at their ends.
        if (std::getenv("WMTK_GROW_LOG_NOTCH")) {
            std::vector<std::array<size_t, 2>> shortest = notch;
            std::sort(shortest.begin(), shortest.end(), [&](const auto& p, const auto& q) {
                return (P(p[0]) - P(p[1])).squaredNorm() < (P(q[0]) - P(q[1])).squaredNorm();
            });
            for (size_t k = 0; k < shortest.size() && k < 12; ++k) {
                const auto [a, b] = shortest[k];
                logger().info(
                    "\t[grow] notch ({}, {}): ({:.4g}, {:.4g}) f {:.4g}, ({:.4g}, {:.4g}) f "
                    "{:.4g}, "
                    "length {:.4g}",
                    a,
                    b,
                    P(a)[0],
                    P(a)[1],
                    dist(a),
                    P(b)[0],
                    P(b)[1],
                    dist(b),
                    (P(a) - P(b)).norm());
            }
        }
        size_t n = 0;
        const bool apex = m_offset_params.t_ops_grow_apex_splits;
        if (m_offset_params.t_ops_grow_farthest || apex) {
            unsplit.clear();
            for (const auto& [a, b] : notch) {
                if (apex) {
                    if (!has_apex(a, b)) unsplit.insert({{std::min(a, b), std::max(a, b)}});
                    continue;
                }
                const std::optional<Rational> t = farthest_fraction(a, b);
                if (!t) {
                    unsplit.insert({{std::min(a, b), std::max(a, b)}});
                    continue;
                }
                split_from(a, b, *t);
                ++n;
            }
            // The shared embedding for the rest (faces outside O whose edges are all in O; with
            // apex splits, the notches that have an apex, at midpoints), the notches left whole
            // counted in O so that it does not split them at midpoints, and a face with such an
            // edge left alone with it. With apex splits a face outside O whose three edges are in
            // O is left alone too: no take can claim it (its edges in O form a cycle).
            const auto kept = [&](const size_t a, const size_t b) {
                return unsplit.count({{std::min(a, b), std::max(a, b)}}) > 0;
            };
            const SetDef setOk{
                "O (notches left whole)",
                inO_v,
                [&](const size_t a, const size_t b) { return inO_e(a, b) || kept(a, b); },
                [&](const size_t f) {
                    const auto vs = oriented_tri_vids(f);
                    if (apex && inO_e(vs[0], vs[1]) && inO_e(vs[1], vs[2]) && inO_e(vs[0], vs[2]))
                        return true;
                    return inO_f(f) || kept(vs[0], vs[1]) || kept(vs[1], vs[2]) ||
                           kept(vs[0], vs[2]);
                }};
            n += embed(setOk);
        } else {
            n += embed(setO);
        }
        // LOG-ONLY (12-11): each notch's new vertex (the common neighbour of its two ends on the
        // segment between them), for the takes' count of who claims it.
        for (const auto& [a, b] : notch) {
            const std::vector<size_t> la = link(a), lb = link(b);
            for (const size_t m : la) {
                if (!std::binary_search(lb.begin(), lb.end(), m)) continue;
                const Vector2d d = P(m) - P(a), e = P(b) - P(a);
                if (std::abs(d.x() * e.y() - d.y() * e.x()) <= 1e-12 * e.squaredNorm()) {
                    notch_vertex[m] = {{a, b}};
                }
            }
        }
        return n;
    };

    struct Splits
    {
        size_t d = 0, dp = 0, o = 0;
    };
    const auto embed_all = [&](Splits& sp) {
        for (size_t k = 0; k < nb; ++k) {
            sp.d += embed(setD[k]);
            sp.dp += embed(setDp[k]);
        }
        sp.o += embed_O();
    };
    const auto not_full_sum = [&](const std::vector<SetDef>& Ss) {
        NotFull n;
        for (const SetDef& S : Ss) {
            const NotFull m = not_full(S);
            n.edges += m.edges;
            n.faces += m.faces;
        }
        return n;
    };

    // The band never holds a forbidden simplex (rule 1): O's simplices that are forbidden to
    // their band (and those with no band recorded, see vband).
    const auto forbidden_in_O = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) {
            if (inO_v(t.vid(*this)) && !allowed_vertex(t.vid(*this))) ++n;
        }
        for (const auto& [a, b] : all_edges()) {
            if (inO_e(a, b) && !allowed_edge(a, b)) ++n;
        }
        for (const size_t fid : all_fids()) {
            if (inO_f(fid) && !allowed_face(fid)) ++n;
        }
        return n;
    };
    // O with no band recorded (see vband).
    const auto no_band = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) n += band_v(t.vid(*this)) == -2;
        for (const auto& [a, b] : all_edges()) n += band_e(a, b) == -2;
        for (const size_t fid : all_fids()) n += band_f(fid) == -2;
        return n;
    };
    // Each simplex of I to its entry's band: a vertex's entry (VertexExtra2d::offset), an edge's
    // or a face's from its first vertex (the complexes of entries out share no vertex). A vertex
    // of I with no entry recorded goes to the nearest input (counted).
    size_t band_fallbacks = 0;
    const auto assign_bands = [&]() {
        vband.assign(vert_capacity(), -1);
        eband.clear();
        fband.clear();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!inO_v(v)) continue;
            int k = nb == 1 ? 0 : m_vertex_extra[v].offset;
            if (k < 0 || size_t(k) >= nb) {
                ++band_fallbacks;
                k = 0;
                for (size_t j = 1; j < nb; ++j) {
                    if (dist_k(int(j), P(v)) < dist_k(k, P(v))) k = int(j);
                }
            }
            vband[v] = k;
        }
        // An edge or a face of I with no vertex in O (its vertices forbidden): the nearest input
        // to its centroid (counted).
        const auto first_band = [&](const std::vector<size_t>& vs) {
            Vector2d c = Vector2d::Zero();
            for (const size_t v : vs) {
                if (vband[v] >= 0) return vband[v];
                c += P(v) / double(vs.size());
            }
            if (nb == 1) return 0;
            ++band_fallbacks;
            int k = 0;
            for (size_t j = 1; j < nb; ++j) {
                if (dist_k(int(j), c) < dist_k(k, c)) k = int(j);
            }
            return k;
        };
        for (const auto& [a, b] : all_edges()) {
            if (inO_e(a, b)) eband[ekey(a, b)] = first_band({a, b});
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            if (inO_f(fid)) fband[fkey(fid)] = first_band({vs[0], vs[1], vs[2]});
        }
    };
    // Topology of a set of simplices that need not be closed (O may lack forbidden faces): its
    // order complex (the chains of its face poset), which has the homotopy type of the set's
    // open cells when the forbidden set is closed (the full subcomplex of the barycentric
    // subdivision off it) and is the subdivided complex when the set is closed. (components,
    // Euler characteristic); O against I each round: every take is meant to be an elementary
    // expansion, so the two must agree.
    // member(band, label) of each simplex.
    const auto topology = [&](const std::function<bool(int, int)>& member) {
        std::map<std::vector<size_t>, size_t> node;
        const auto key = [](std::vector<size_t> s) {
            std::sort(s.begin(), s.end());
            return s;
        };
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (member(band_v(v), m_vertex_extra[v].label)) node.emplace(key({v}), node.size());
        }
        for (const auto& [a, b] : all_edges()) {
            if (member(band_e(a, b), m_edge_extra[eid_of(a, b)].label))
                node.emplace(key({a, b}), node.size());
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            if (member(band_f(fid), m_face_extra[fid].label))
                node.emplace(key({vs[0], vs[1], vs[2]}), node.size());
        }
        std::vector<size_t> parent(node.size());
        std::iota(parent.begin(), parent.end(), 0);
        const std::function<size_t(size_t)> find = [&](size_t i) {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        };
        int64_t arcs = 0, chains = 0;
        const auto has = [&](const std::vector<size_t>& s) {
            const auto it = node.find(s);
            return it == node.end() ? size_t(-1) : it->second;
        };
        for (const auto& [s, i] : node) {
            if (s.size() == 1) continue;
            // the faces of s in the set
            std::vector<std::vector<size_t>> sub;
            for (size_t a = 0; a < s.size(); ++a) sub.push_back({s[a]});
            if (s.size() == 3) {
                for (size_t a = 0; a < 3; ++a) {
                    for (size_t b = a + 1; b < 3; ++b) sub.push_back({s[a], s[b]});
                }
            }
            for (const auto& u : sub) {
                const size_t j = has(u);
                if (j == size_t(-1)) continue;
                ++arcs;
                parent[find(i)] = find(j);
                if (u.size() == 2) {
                    for (const size_t w : u) {
                        if (has({w}) != size_t(-1)) ++chains;
                    }
                }
            }
        }
        std::set<size_t> roots;
        for (size_t i = 0; i < node.size(); ++i) roots.insert(find(i));
        const int64_t chi = int64_t(node.size()) - arcs + chains;
        return std::make_pair(roots.size(), chi);
    };
    // Per band: O_k against I_k.
    const auto topo_str = [&]() {
        std::string s;
        for (size_t j = 0; j < nb; ++j) {
            const int k = int(j);
            const auto o = topology([k](const int b, const int l) { return b == k && l != 0; });
            const auto i = topology([k](const int b, const int l) { return b == k && l == 1; });
            s += fmt::format(
                "{}{}O ({}, {}), I ({}, {}){}",
                j == 0 ? "" : " | ",
                nb == 1 ? "" : fmt::format("band {}: ", j + 1),
                o.first,
                o.second,
                i.first,
                i.second,
                o == i ? "" : " DIFFERENT");
        }
        return s;
    };
    const auto counts_str = [&]() {
        size_t nv = 0, ne = 0, nf = 0;
        for (const Tuple& t : get_vertices()) nv += inO_v(t.vid(*this));
        for (const auto& [a, b] : all_edges()) ne += inO_e(a, b);
        for (const size_t fid : all_fids()) nf += inO_f(fid);
        return fmt::format("O holds {} vertices, {} edges, {} faces", nv, ne, nf);
    };

    // DEBUG_output: frames as small .vtu files of our own (the loop's write_debug_frame() writes
    // the whole mesh each time): O per round (label 1 on I, 2 on the rest; dim), and at the start
    // and end the whole mesh with each simplex's membership in O and its permission. Point data:
    // f.
    std::vector<std::string> band_frames;
    const auto write_cells = [&](const std::string& path,
                                 const std::vector<
                                     std::pair<std::vector<size_t>, std::array<int, 4>>>& cells) {
        std::map<size_t, size_t> idx;
        std::vector<size_t> vids;
        for (const Tuple& t : get_vertices()) {
            idx[t.vid(*this)] = vids.size();
            vids.push_back(t.vid(*this));
        }
        std::ofstream o(path);
        o << "<?xml version=\"1.0\"?>\n<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" "
             "byte_order=\"LittleEndian\">\n<UnstructuredGrid>\n";
        o << fmt::format(
            "<Piece NumberOfPoints=\"{}\" NumberOfCells=\"{}\">\n",
            vids.size(),
            cells.size());
        o << "<PointData Scalars=\"f\"><DataArray type=\"Float64\" Name=\"f\" format=\"ascii\">\n";
        for (const size_t v : vids) o << fmt::format("{:.17g}\n", dist(v));
        // Several bands: f_k per band, f1, f2, ...
        for (size_t k = 0; nb > 1 && k < nb; ++k) {
            o << fmt::format(
                "</DataArray><DataArray type=\"Float64\" Name=\"f{}\" format=\"ascii\">\n",
                k + 1);
            for (const size_t v : vids) o << fmt::format("{:.17g}\n", dist_k(int(k), P(v)));
        }
        o << "</DataArray></PointData>\n<Points><DataArray type=\"Float64\" "
             "NumberOfComponents=\"3\" "
             "format=\"ascii\">\n";
        for (const size_t v : vids) o << fmt::format("{:.17g} {:.17g} 0\n", P(v)[0], P(v)[1]);
        o << "</DataArray></Points>\n<Cells>\n<DataArray type=\"Int64\" Name=\"connectivity\" "
             "format=\"ascii\">\n";
        for (const auto& [vs, d] : cells) {
            for (const size_t v : vs) o << idx.at(v) << " ";
            o << "\n";
        }
        o << "</DataArray>\n<DataArray type=\"Int64\" Name=\"offsets\" format=\"ascii\">\n";
        size_t off = 0;
        for (const auto& [vs, d] : cells) o << (off += vs.size()) << "\n";
        o << "</DataArray>\n<DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">\n";
        for (const auto& [vs, d] : cells)
            o << (vs.size() == 1 ? 1 : vs.size() == 2 ? 3 : 5) << "\n";
        o << "</DataArray>\n</Cells>\n<CellData Scalars=\"band\">\n";
        const std::array<const char*, 4> names = {{"band", "forbidden", "dim", "band_id"}};
        for (int k = 0; k < 4; ++k) {
            o << fmt::format("<DataArray type=\"Int32\" Name=\"{}\" format=\"ascii\">\n", names[k]);
            for (const auto& [vs, d] : cells) o << d[k] << "\n";
            o << "</DataArray>\n";
        }
        o << "</CellData>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
    };
    // whole: every simplex; else O's alone. band_id: the band + 1, 0 off O.
    const auto frame = [&](const std::string& path, const bool whole) {
        std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>> cells;
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            const int l = m_face_extra[fid].label;
            if (whole || l != 0)
                cells.push_back(
                    {{vs[0], vs[1], vs[2]}, {{l, allowed_face(fid) ? 0 : 1, 2, band_f(fid) + 1}}});
        }
        for (const auto& [a, b] : all_edges()) {
            const int l = m_edge_extra[eid_of(a, b)].label;
            if (whole || l != 0)
                cells.push_back({{a, b}, {{l, allowed_edge(a, b) ? 0 : 1, 1, band_e(a, b) + 1}}});
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            const int l = m_vertex_extra[v].label;
            if (whole || l != 0)
                cells.push_back({{v}, {{l, allowed_vertex(v) ? 0 : 1, 0, band_v(v) + 1}}});
        }
        write_cells(path, cells);
    };
    const bool frames = m_offset_params.debug_output;
    const std::string& out = m_offset_params.output_path;
    const auto band_frame = [&](const int round) {
        if (!frames) return;
        const std::string p = fmt::format("{}_grow_r{:03d}.vtu", out, round);
        frame(p, false);
        band_frames.push_back(p.substr(p.find_last_of("/\\") + 1));
        std::ofstream f(out + "_grow_band.pvd");
        f << "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\" "
             "byte_order=\"LittleEndian\">\n  <Collection>\n";
        for (size_t i = 0; i < band_frames.size(); ++i) {
            f << fmt::format(
                "    <DataSet timestep=\"{}\" group=\"\" part=\"0\" file=\"{}\"/>\n",
                i,
                band_frames[i]);
        }
        f << "  </Collection>\n</VTKFile>\n";
    };

    // ---- start: O = I (labels 1 from label_input_complex(), as the construction left them).
    for (const Tuple& t : get_vertices()) {
        int& l = m_vertex_extra[t.vid(*this)].label;
        if (l != 0) l = 1;
    }
    for (const auto& [a, b] : all_edges()) {
        int& l = m_edge_extra[eid_of(a, b)].label;
        if (l != 0) l = 1;
    }
    for (const size_t fid : all_fids()) {
        if (m_face_extra[fid].label != 0) m_face_extra[fid].label = 1;
    }
    assign_bands();
    std::string bands_str;
    for (size_t k = 0; nb > 1 && k < nb; ++k) {
        bands_str += fmt::format(
            "{}band {} delta {:.6g} ({} pieces of I)",
            k == 0 ? "; " : ", ",
            k + 1,
            deltas[k],
            pieces[k].size());
    }
    logger().info(
        "\t[grow] start: delta {:.6g}, tol {:.3g}{}, max_rounds {}, farthest-point split {}, no "
        "band splits {}, apex splits {}, claim every joinable {}, ids descending {}; {}; "
        "topology {}; forbidden simplices in O {}",
        delta,
        tol,
        bands_str,
        m_offset_params.max_rounds,
        m_offset_params.t_ops_grow_farthest,
        m_offset_params.t_ops_grow_no_band_splits,
        m_offset_params.t_ops_grow_apex_splits,
        m_offset_params.t_ops_grow_claim_joinable,
        m_offset_params.t_ops_grow_ids_descending,
        counts_str(),
        topo_str(),
        forbidden_in_O());
    if (frames) frame(out + "_grow_mesh_start.vtu", true);
    {
        // Rule 3 before the first take: embed every set.
        const NotFull d0 = not_full_sum(setD), dp0 = not_full_sum(setDp), o0 = not_full(setO);
        Splits sp;
        shortest_split = std::numeric_limits<double>::infinity();
        embed_all(sp);
        assign_bands(); // the embedding's splits of I
        const NotFull d1 = not_full_sum(setD), dp1 = not_full_sum(setDp), o1 = not_full(setO);
        logger().info(
            "\t[grow] initial embedding: not full before (edges + faces) D {}+{}, D' {}+{}, O "
            "{}+{}; splits D {}, D' {}, O {}; not full after D {}, D' {}, O {}; {}",
            d0.edges,
            d0.faces,
            dp0.edges,
            dp0.faces,
            o0.edges,
            o0.faces,
            sp.d,
            sp.dp,
            sp.o,
            d1.total(),
            dp1.total(),
            o1.total(),
            counts_str());
        if (nb > 1 || band_fallbacks > 0) {
            logger().info(
                "\t[grow] bands from the entries: vertices of I with no entry recorded {}",
                band_fallbacks);
        }
    }
    band_frame(0);

    // ---- rounds (rules 5-7).
    const int max_rounds = m_offset_params.max_rounds;
    bool converged = false;
    int round = 0;
    size_t refusal_lines = 0;
    size_t claim_lines = 0; // LOG-ONLY, WMTK_GROW_LOG_NOTCH
    size_t in_two_bands = 0; // claims of a simplex already in a band (rule 2: must stay 0)
    // The take at s (rules 5a-5c, its band's), counted into st; returns what it claimed (empty
    // if nothing).
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, n_ref_e = 0, n_ref_f = 0, simplices = 0, cuts = 0,
               n_left = 0, n_left_cands = 0;
        NotFull before_take; // summed over takes
    };
    const auto take = [&](const size_t s, TakeStats& st) -> std::set<std::vector<size_t>> {
        const int k = band_v(s); // the take's band
        const auto within = [&](const size_t v) { return within_k(k, v); };
        const auto ok_edge = [&](const size_t a, const size_t b) {
            return allowed_edge_k(k, a, b);
        };
        const auto ok_face = [&](const size_t f) { return allowed_face_k(k, f); };
        // Rule 3, read where the take reads: D, D' and O full in s's closed star.
        {
            const auto [es, fs] = closed_star(s);
            for (const SetDef* S :
                 std::array<const SetDef*, 3>{{&setD[size_t(k)], &setDp[size_t(k)], &setO}}) {
                const NotFull n = not_full_in(*S, es, fs);
                st.before_take.edges += n.edges;
                st.before_take.faces += n.faces;
            }
        }
        // Rule 5a, the metric cut: each allowed edge from s not in O whose far end is
        // more than tol past the level set is split where f crosses delta (the exact
        // sphere trace from s, the march's; none if s is on the level set).
        if (within(s)) {
            for (const size_t x : link(s)) {
                if (inO_e(s, x) || !ok_edge(s, x) || within(x)) continue;
                Vector2d p;
                size_t steps = 0;
                Rational fraction;
                if (!sphere_trace_on_edge(
                        [&](const Vector2d& q) { return dist_k(k, q); },
                        deltas[size_t(k)],
                        P(s),
                        P(x),
                        p,
                        steps,
                        fraction))
                    continue;
                if (!(fraction > Rational(0)) || !(fraction < Rational(1))) continue;
                split_from(s, x, fraction);
                ++st.cuts;
            }
        }
        // Rule 5a, the candidates: the simplices of s's star allowed to band k and in no
        // band ("not in O") with every vertex at f_k <= delta_k.
        std::vector<std::vector<size_t>> cand;
        if (within(s)) {
            for (const size_t x : link(s)) {
                if (!inO_e(s, x) && ok_edge(s, x) && within(x)) {
                    cand.push_back({std::min(s, x), std::max(s, x)});
                }
            }
            std::vector<std::vector<size_t>> tris;
            for (const size_t fid : std::vector<size_t>(get_one_ring_fids_for_vertex(s))) {
                const auto vs = oriented_tri_vids(fid);
                if (inO_f(fid) || !ok_face(fid)) continue;
                if (!within(vs[0]) || !within(vs[1]) || !within(vs[2])) continue;
                std::vector<size_t> t{vs[0], vs[1], vs[2]};
                std::sort(t.begin(), t.end());
                tris.push_back(t);
            }
            std::sort(tris.begin(), tris.end());
            cand.insert(cand.end(), tris.begin(), tris.end());
        }
        if (cand.empty()) {
            ++st.n_nothing;
            return {};
        }
        // Rule 5b: each candidate (edges first) joins if the faces of it already in O,
        // or claimed before it in this take, have a contractible order complex: for a
        // triangle, one edge, or two edges sharing a vertex of theirs in the set (two
        // edges meeting at a forbidden vertex are two pieces: the band would close
        // around that vertex); for an edge, one end. That is, it meets the band along a
        // ball of its own faces one dimension lower and nowhere else, with forbidden
        // faces left out (rule 1). It then brings its allowed faces not in O (its free
        // faces). Order among the edges, or among the triangles, does not matter: two
        // edges of s's star share only s, and two triangles share only an edge from s.
        std::set<std::vector<size_t>> C;
        // In band k (the join test reads band k alone), and in any band.
        const auto inO_s = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return band_v(t[0]) == k;
            if (t.size() == 2) return band_e(t[0], t[1]) == k;
            return band_f(fid_of(t[0], t[1], t[2])) == k;
        };
        const auto in_any = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return inO_v(t[0]);
            if (t.size() == 2) return inO_e(t[0], t[1]);
            return inO_f(fid_of(t[0], t[1], t[2]));
        };
        const auto allowed_s = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return allowed_vertex_k(k, t[0]);
            if (t.size() == 2) return ok_edge(t[0], t[1]);
            return ok_face(fid_of(t[0], t[1], t[2]));
        };
        const auto in_OC = [&](const std::vector<size_t>& t) { return inO_s(t) || C.count(t) > 0; };
        const auto proper_faces = [](const std::vector<size_t>& t) {
            std::vector<std::vector<size_t>> fs;
            for (const size_t v : t) fs.push_back({v});
            if (t.size() == 3) {
                fs.push_back({t[0], t[1]});
                fs.push_back({t[1], t[2]});
                fs.push_back({t[0], t[2]});
            }
            return fs;
        };
        const auto joins = [&](const std::vector<size_t>& sigma) {
            std::vector<std::vector<size_t>> A;
            for (const auto& f : proper_faces(sigma)) {
                if (in_OC(f)) A.push_back(f);
            }
            if (A.empty()) return false;
            std::vector<size_t> parent(A.size());
            std::iota(parent.begin(), parent.end(), 0);
            const std::function<size_t(size_t)> find = [&](size_t i) {
                while (parent[i] != i) i = parent[i] = parent[parent[i]];
                return i;
            };
            size_t arcs = 0;
            for (size_t i = 0; i < A.size(); ++i) {
                for (size_t j = 0; j < A.size(); ++j) {
                    if (A[i].size() != 1 || A[j].size() != 2) continue;
                    if (A[j][0] != A[i][0] && A[j][1] != A[i][0]) continue;
                    ++arcs;
                    parent[find(i)] = find(j);
                }
            }
            std::set<size_t> roots;
            for (size_t i = 0; i < A.size(); ++i) roots.insert(find(i));
            return roots.size() == 1 && A.size() == arcs + 1;
        };
        const auto claim = [&](const std::vector<size_t>& sigma) {
            C.insert(sigma);
            for (const auto& f : proper_faces(sigma)) {
                if (!in_OC(f) && allowed_s(f) && !in_any(f)) C.insert(f);
            }
        };
        bool all = true;
        if (m_offset_params.t_ops_grow_claim_joinable) {
            // EXPERIMENTAL_t_ops_grow_claim_joinable, in place of rule 5c: passes over the
            // candidates in their order (edges, then triangles), each claiming every
            // candidate that passes the join test, until a pass claims nothing. Each claim
            // is the join test's elementary expansion, so the claims in any number stay
            // one; what is left over stays out of O.
            for (bool progress = true; progress;) {
                progress = false;
                for (const auto& sigma : cand) {
                    if (C.count(sigma) || !joins(sigma)) continue;
                    claim(sigma);
                    progress = true;
                }
            }
            size_t left = 0;
            for (const auto& sigma : cand) {
                if (C.count(sigma)) continue;
                ++left;
                if (refusal_lines < 40) {
                    ++refusal_lines;
                    std::string in;
                    for (const auto& f : proper_faces(sigma)) {
                        if (in_OC(f)) in += fmt::format(" {}", fmt::join(f, "-"));
                    }
                    logger().info(
                        "\t[grow] round {} take at {} ({:.4g}, {:.4g}) leaves candidate "
                        "{}: "
                        "meets O at{}",
                        round,
                        s,
                        P(s)[0],
                        P(s)[1],
                        fmt::join(sigma, "-"),
                        in);
                }
            }
            if (left > 0) {
                ++st.n_left;
                st.n_left_cands += left;
            }
            if (C.empty()) return {};
        }
        if (!m_offset_params.t_ops_grow_claim_joinable) {
            for (const auto& sigma : cand) {
                if (!joins(sigma)) {
                    // Rule 5c (PROVISIONAL): all or nothing.
                    all = false;
                    (sigma.size() == 2 ? st.n_ref_e : st.n_ref_f) += 1;
                    if (refusal_lines < 40) {
                        ++refusal_lines;
                        std::string in;
                        for (const auto& f : proper_faces(sigma)) {
                            if (in_OC(f)) in += fmt::format(" {}", fmt::join(f, "-"));
                        }
                        logger().info(
                            "\t[grow] round {} take at {} ({:.4g}, {:.4g}) claims nothing: "
                            "candidate {} meets O at{}",
                            round,
                            s,
                            P(s)[0],
                            P(s)[1],
                            fmt::join(sigma, "-"),
                            in);
                    }
                    break;
                }
                claim(sigma);
            }
        }
        if (!all) return {};
        for (const auto& t : C) {
            if (t.size() == 1) {
                if (const auto it = notch_vertex.find(t[0]); it != notch_vertex.end()) {
                    (s == it->second[0] || s == it->second[1] ? notch_by_end : notch_by_other) += 1;
                    // LOG-ONLY (12-11 follow-up): who claims a notch's split vertex m, and
                    // the other neighbours of m (an apex is one of them) with f.
                    if (std::getenv("WMTK_GROW_LOG_NOTCH") && claim_lines < 80) {
                        ++claim_lines;
                        std::string nbrs;
                        for (const size_t y : link(t[0])) {
                            if (y == it->second[0] || y == it->second[1]) continue;
                            nbrs += fmt::format(
                                " {}{} f {:.5g};",
                                y,
                                inO_v(y) ? "(in O)" : "",
                                dist(y));
                        }
                        logger().info(
                            "\t[grow] round {} take at {} (f {:.5g}) claims split vertex "
                            "{} of "
                            "notch ({}, {}) (f {:.5g}, {:.5g}); other neighbours of it:{}",
                            round,
                            s,
                            dist(s),
                            t[0],
                            it->second[0],
                            it->second[1],
                            dist(it->second[0]),
                            dist(it->second[1]),
                            nbrs);
                    }
                }
                if (inO_v(t[0])) ++in_two_bands;
                m_vertex_extra[t[0]].label = 2;
                if (t[0] >= vband.size()) vband.resize(vert_capacity(), -1);
                vband[t[0]] = k;
            } else if (t.size() == 2) {
                if (inO_e(t[0], t[1])) ++in_two_bands;
                m_edge_extra[eid_of(t[0], t[1])].label = 2;
                eband[ekey(t[0], t[1])] = k;
            } else {
                const size_t fid = fid_of(t[0], t[1], t[2]);
                if (inO_f(fid)) ++in_two_bands;
                m_face_extra[fid].label = 2;
                fband[fkey(fid)] = k;
            }
        }
        ++st.n_claimed;
        st.simplices += C.size();
        return C;
    };
    // EXPERIMENTAL_t_ops_grow_queue (an EXPERIMENT, 12-11 night): one queue of takes in place of
    // rounds and batches. With rounds each band advanced one ring of edges per round, so the order
    // decided only contests inside a round (12-11, two segments as two bands at delta 0.5 and
    // 1.5: band 1's top at -0.625, -0.5, -0.375, -0.25 in rounds 1-4, and the seam at y = -0.19,
    // not at f_1 / 0.5 = f_2 / 1.5, y = -0.44). The queue holds front vertices of every band by
    // the key (f_k / delta_k, k, f_k, vertex id); the least is popped and skipped if it is no
    // longer a front of its band (stale), else it takes as with rounds; after a take that claims,
    // every vertex of the closed stars of the claimed simplices' vertices that is a front of some
    // band is pushed. A vertex's key is fixed (vertices do not move), so it is in the queue at
    // most once at a time. It ends: a push follows a claim, a claim is permanent, and the
    // simplices are finite once the metric cuts stop (each cut puts a vertex on the level set,
    // within tol); a cap of 100 x the vertex count at the start in takes checks it. After a take
    // that splits (a metric cut) every set is re-embedded, as rounds do after each batch.
    const bool use_queue = m_offset_params.t_ops_grow_queue;
    size_t q_takes = 0, q_stale = 0, q_claims = 0, q_reembed = 0, q_reembed_splits = 0;
    size_t q_cap = 0;
    bool q_capped = false;
    if (use_queue) {
        using Key = std::tuple<double, int, double, size_t>;
        std::set<Key> Q;
        const auto is_front = [&](const size_t v, const int k) {
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                if (band_f(fid) != k) return true;
            }
            for (const size_t u : link(v)) {
                if (band_e(v, u) != k) return true;
            }
            return false;
        };
        const auto push = [&](const size_t v) {
            const int k = band_v(v);
            if (k < 0 || !is_front(v, k)) return;
            const double f = dist_k(k, P(v));
            Q.insert(
                Key{f / deltas[size_t(k)],
                    k,
                    f,
                    m_offset_params.t_ops_grow_ids_descending
                        ? std::numeric_limits<size_t>::max() - v
                        : v});
        };
        size_t n_start = 0;
        for (const Tuple& t : get_vertices()) {
            ++n_start;
            push(t.vid(*this));
        }
        q_cap = 100 * n_start;
        TakeStats st;
        Splits sp;
        double next_frame = 0.1;
        int frame_no = 0;
        const auto queue_frame = [&](const double q) {
            ++frame_no;
            logger().info(
                "\t[grow] queue frame {} (popped f/delta {:.4g}): takes {} ({} stale skipped, {} "
                "claimed, {} simplices), metric cuts {}, re-embeddings {} (their splits {}), "
                "queued {}; forbidden simplices in O {}; topology (components, Euler "
                "characteristic) {}; {}; simplices of O with no band {}; claims of a simplex "
                "already in a band {}; total {:.3f} s",
                frame_no,
                q,
                q_takes,
                q_stale,
                q_claims,
                st.simplices,
                st.cuts,
                q_reembed,
                q_reembed_splits,
                Q.size(),
                forbidden_in_O(),
                topo_str(),
                counts_str(),
                no_band(),
                in_two_bands,
                elapsed());
            band_frame(frame_no);
        };
        while (!Q.empty()) {
            if (q_takes >= q_cap) {
                q_capped = true;
                break;
            }
            const Key key = *Q.begin();
            Q.erase(Q.begin());
            const int k = std::get<1>(key);
            const size_t s = m_offset_params.t_ops_grow_ids_descending
                                 ? std::numeric_limits<size_t>::max() - std::get<3>(key)
                                 : std::get<3>(key);
            if (band_v(s) != k || !is_front(s, k)) {
                ++q_stale;
                continue;
            }
            const double q = std::get<0>(key);
            if (frames && q >= next_frame && next_frame <= 1.0) {
                queue_frame(q);
                while (next_frame <= q) next_frame += 0.1;
            }
            ++q_takes;
            const size_t cuts_before = st.cuts;
            const std::set<std::vector<size_t>> C = take(s, st);
            if (st.cuts > cuts_before) {
                const size_t before = sp.d + sp.dp + sp.o;
                embed_all(sp);
                ++q_reembed;
                q_reembed_splits += sp.d + sp.dp + sp.o - before;
            }
            if (C.empty()) continue;
            ++q_claims;
            std::set<size_t> W;
            for (const auto& t : C) {
                for (const size_t u : t) {
                    W.insert(u);
                    for (const size_t w : link(u)) W.insert(w);
                }
            }
            for (const size_t w : W) push(w);
        }
        converged = !q_capped;
        queue_frame(std::numeric_limits<double>::quiet_NaN());
    }
    for (round = 1; !use_queue && round <= max_rounds; ++round) {
        const double t_round = elapsed();
        // F_i: the front at the round's start (the vertices of band k whose star holds a simplex
        // not in band k), in the order (f_k / delta_k, k, f_k, vertex id) (rule 7; one band: f,
        // then vertex id).
        struct FrontV
        {
            double q, f;
            int k;
            size_t v;
        };
        std::vector<FrontV> F;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            const int k = band_v(v);
            if (k < 0) continue;
            bool front = false;
            for (const size_t fid : get_one_ring_fids_for_vertex(v))
                front = front || band_f(fid) != k;
            for (const size_t u : link(v)) front = front || band_e(v, u) != k;
            if (!front) continue;
            const double f = dist_k(k, P(v));
            F.push_back({f / deltas[size_t(k)], f, k, v});
        }
        // EXPERIMENTAL_t_ops_grow_ids_descending (an order check): ties by descending id.
        std::sort(F.begin(), F.end(), [&](const FrontV& p, const FrontV& q) {
            if (p.q != q.q) return p.q < q.q;
            if (p.k != q.k) return p.k < q.k;
            if (p.f != q.f) return p.f < q.f;
            return m_offset_params.t_ops_grow_ids_descending ? p.v > q.v : p.v < q.v;
        });
        size_t batches = 0;
        TakeStats st;
        notch_by_end = notch_by_other = 0;
        NotFull after_embed; // summed over the batches' embeddings
        Splits sp;
        shortest_split = std::numeric_limits<double>::infinity();
        std::vector<size_t> remaining;
        for (const FrontV& x : F) remaining.push_back(x.v);
        while (!remaining.empty()) {
            // A batch: the takes in order while each one's closed star (its vertices: s and s's
            // link) meets no closed star already in the batch; the first take whose closed star
            // meets one closes the batch, and it and the rest wait for the next batch. So the
            // takes run in the order of rule 7, lowest f first. Packing every take whose closed
            // star is free into the batch instead lets a take farther from I run before a nearer
            // one: the end of a notch then claims the notch's split vertex before the notch's
            // apex can, and the notch halves every round with nothing forbidden (12-11, I a
            // segment, nothing forbidden: band splits per round 2, 8, 16, ..., 1517, not
            // converged in 8 rounds; with these batches 0 and converged in 7, the same log as
            // one take per batch; vertex_take/FINDINGS_12-11.md).
            std::vector<size_t> batch, next;
            std::set<size_t> used;
            bool closed = false;
            for (const size_t s : remaining) {
                std::vector<size_t> star = link(s);
                star.push_back(s);
                bool free = !closed;
                for (const size_t u : star) free = free && !used.count(u);
                if (!free) {
                    closed = true;
                    next.push_back(s);
                    continue;
                }
                used.insert(star.begin(), star.end());
                batch.push_back(s);
            }
            ++batches;
            for (const size_t s : batch) take(s, st);
            // Rule 7: after each batch, re-embed every set.
            embed_all(sp);
            for (const NotFull& n : {not_full_sum(setD), not_full_sum(setDp), not_full(setO)}) {
                after_embed.edges += n.edges;
                after_embed.faces += n.faces;
            }
            remaining = next;
        }
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
            "{} nothing to take, {} refused at an edge, {} at a triangle; metric cuts {}; "
            "embedding splits D {}, D' {}, O {} (shortest O edge split {:.4g}); not full before "
            "the takes (in their closed stars, D + D' + O) {}+{}, after the batches' embeddings "
            "{}+{}; forbidden simplices in O {}; topology (components, Euler characteristic) "
            "{}; {}; notch vertices claimed by an end of the notch {}, by another vertex {}; "
            "takes with leftover candidates {} ({} candidates); round {:.3f} s, total {:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.n_ref_e,
            st.n_ref_f,
            st.cuts,
            sp.d,
            sp.dp,
            sp.o,
            shortest_split,
            st.before_take.edges,
            st.before_take.faces,
            after_embed.edges,
            after_embed.faces,
            forbidden_in_O(),
            topo_str(),
            counts_str(),
            notch_by_end,
            notch_by_other,
            st.n_left,
            st.n_left_cands,
            elapsed() - t_round,
            elapsed());
        {
            const size_t nob = no_band();
            if (nb > 1 || nob > 0 || in_two_bands > 0) {
                std::vector<std::array<size_t, 3>> n(nb, {{0, 0, 0}});
                for (const Tuple& t : get_vertices()) {
                    const int b = band_v(t.vid(*this));
                    if (b >= 0) ++n[size_t(b)][0];
                }
                for (const auto& [a, b] : all_edges()) {
                    const int c = band_e(a, b);
                    if (c >= 0) ++n[size_t(c)][1];
                }
                for (const size_t fid : all_fids()) {
                    const int c = band_f(fid);
                    if (c >= 0) ++n[size_t(c)][2];
                }
                std::string per;
                for (size_t k = 0; k < nb; ++k) {
                    per += fmt::format(
                        "{}band {} holds {} vertices, {} edges, {} faces",
                        k == 0 ? "" : ", ",
                        k + 1,
                        n[k][0],
                        n[k][1],
                        n[k][2]);
                }
                logger().info(
                    "\t[grow] round {} bands: {}; simplices of O with no band {}; claims of a "
                    "simplex already in a band {}",
                    round,
                    per,
                    nob,
                    in_two_bands);
            }
        }
        band_frame(round);
        // Rule 6: stop when a round claims nothing.
        if (st.n_claimed == 0) {
            converged = true;
            break;
        }
    }
    if (use_queue) {
        logger().info(
            "\t[grow] {} after {} takes (queue{}; {} stale skipped, {} claimed, re-embeddings {} "
            "with {} splits); total {:.3f} s",
            converged ? "converged" : "NOT CONVERGED (take cap)",
            q_takes,
            converged ? " empty" : fmt::format(" cap {} hit", q_cap),
            q_stale,
            q_claims,
            q_reembed,
            q_reembed_splits,
            elapsed());
    } else {
        logger().info(
            "\t[grow] {} after {} rounds; total {:.3f} s",
            converged ? "converged" : "NOT CONVERGED (round cap max_rounds)",
            converged ? round : max_rounds,
            elapsed());
    }
    if (frames) frame(out + "_grow_mesh_end.vtu", true);

    // The output: band k's faces carry entry k's output tags (the loop's add_band()); O's edges
    // and vertices without a face are in the frames only.
    for (const size_t fid : all_fids()) {
        if (!inO_f(fid) || m_face_extra[fid].label == 1 || band_f(fid) < 0) continue;
        CellTag t = m_face_attribute[fid].tags;
        t.insert(out_ids_k[size_t(band_f(fid))].begin(), out_ids_k[size_t(band_f(fid))].end());
        if (has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_face_attribute[fid].tags = t;
    }
    m_edge_split_mode = EdgeSplitMode::Midpoint;
    consolidate_mesh();
}

} // namespace wmtk::components::topological_offset
