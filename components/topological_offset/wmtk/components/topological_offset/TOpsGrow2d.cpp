#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SimplicialEmbedding.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <vector>

namespace wmtk::components::topological_offset {

// EXPERIMENTAL_t_ops_grow: the growth loop of offset-runs/loop_v01_cpp_2026-12-06/vertex_take/
// DESIGN.md (D and D' relative to the take at s; agreed with Uday 12-12; termination open).
// Remeshing is out of this loop. Each rule below is labelled framework (topology, fullness,
// tags) or contract (f, delta, distances).
//
// Terms (DESIGN.md's table): O = the band's simplices, I = where it starts (the input complex).
// Cl St(s) = the closed star of s in the mesh; Cl St_O(s) = the simplices of O containing s, and
// their faces. Forbidden / allowed: per simplex, for the take at s. D(s), D'(s) = the largest
// subcomplexes of allowed and of forbidden simplices in Cl St(s). Full = every simplex whose
// vertices are all in the set is in it; a simplex that breaks fullness = a simplex outside the set
// whose vertices are all in it. Gray = a simplex with allowed and forbidden vertices, which never
// breaks fullness. f_k, delta_k, l_k = the contract's metric, target, and the shortest edge from s
// that simplicial_embedding_dd' splits.
//
// Membership in O is per simplex: the vertex, edge and face labels, 1 on I, 2 on the rest of O,
// 0 off O. Every split carries a simplex's label to its pieces (the marching split hooks,
// EdgeSplittingTri.cpp) and its tags (a face's region tags go to its pieces, an edge's curve tags
// to its halves, a split's new interior edge has none, a new vertex is no input point), so a new
// simplex takes the membership in O and the permission of the simplex it splits.
void TopoOffsetTriMesh::t_ops_grow()
{
    using Direction = Parameters::Offset::Direction;
    const size_t nb = m_offset_params.offsets.size();
    for (size_t k = 0; k < nb; ++k) {
        if (m_offset_params.direction(k) != Direction::Out) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: entries with direction 'out' only");
        }
    }
    // Keys of the earlier designs that only 3D still reads (TOpsGrow3d.cpp).
    if (m_offset_params.t_ops_grow_subcomplex || m_offset_params.t_ops_grow_no_refusals ||
        m_offset_params.t_ops_grow_claim_joinable || m_offset_params.t_ops_grow_ids_descending ||
        m_offset_params.t_ops_grow_split_unjoinable_notches) {
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow in 2D: _subcomplex, _no_refusals, _claim_joinable, "
            "_ids_descending and _split_unjoinable_notches are 3D only");
    }
    if (!m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    // Batches are built and run serially, so the result does not depend on the thread count.
    if (NUM_THREADS != 0) log_and_throw_error("EXPERIMENTAL_t_ops_grow: num_threads 0 only");
    const auto t_start = std::chrono::steady_clock::now();
    const auto elapsed = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    };
    const double delta = region_delta(-1);
    const std::shared_ptr<const ExactBandIntegral2D>& bx = band_exact_for(-1);
    // Contract, the metric: f = the exact distance to I, read at vertices and traced along an
    // edge. "f <= delta" is read with the trace's own tolerance (sphere_trace_tol(), the loop's
    // inside_or_on()): a cut vertex lies within tol of the level set, in doubles either side.
    const double tol = sphere_trace_tol(delta);
    const auto P = [&](const size_t v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; };
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    // Per band: delta_k, its tolerance (also l_k: sphere_trace_target_rel_tol x delta_k), and f_k,
    // the minimum over the pieces of I that entry k owns (m_region_offset) of their exact
    // distances. One entry: f_0 is f.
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
    // Several entries: for the take at s of entry k, O is the set of simplices carrying k's output
    // tags, so entries with the same output tags are one O (two inputs of one tag merge or stay
    // apart by the self-touch rule), each entry keeping its own input, f_k and delta_k. Entries
    // with different output tags need another band's output tag read as a tag value, which this
    // loop does not do: the tag part of the permission skips every output tag, and the output tags
    // reach the mesh only at the end.
    for (size_t k = 1; k < nb; ++k) {
        if (out_ids_k[k] != out_ids_k[0]) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: entry {} has other output tags than entry 1; entries "
                "with different output tags are not read yet (entries with the same output tags "
                "are one band)",
                k + 1);
        }
    }
    // Framework, the initial contact table, per pair (band k, tag x): an entry [t, x] or
    // [t, x, type] of EXPERIMENTAL_t_ops_allow_contact with t an output tag of the band gives the
    // type, through or weld (weld = touch for now; "through" where the entry names none,
    // Parameters.h); a tag the table does not pair with the band is no contact. The band's own
    // output tags and the entries' selections are no permission tag: I_k is in O_k from the start
    // (the selection's weld pair that EXPERIMENTAL_t_ops_no_march adds would forbid I's interior to
    // the band that starts on it), and two parts of O are told apart by the self-contact rule.
    enum class Contact { None, Weld, Through };
    CellTag own_ids = out_ids;
    for (size_t k = 0; k < nb; ++k) {
        const auto it = m_tag_name_to_id.find(m_offset_params.offsets[k].selection);
        if (it != m_tag_name_to_id.end()) own_ids.insert(it->second);
    }
    std::vector<std::map<int64_t, Contact>> contact(nb);
    for (const auto& [n1, n2, type] : m_offset_params.t_ops_allow_contact) {
        const auto i1 = m_tag_name_to_id.find(n1), i2 = m_tag_name_to_id.find(n2);
        if (i1 == m_tag_name_to_id.end() || i2 == m_tag_name_to_id.end()) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_allow_contact: unknown tag in ({}, {})",
                n1,
                n2);
        }
        const Contact c = type == "weld" ? Contact::Weld : Contact::Through;
        for (size_t k = 0; k < nb; ++k) {
            if (out_ids_k[k].count(i1->second)) contact[k][i2->second] = c;
            if (out_ids_k[k].count(i2->second)) contact[k][i1->second] = c;
        }
    }
    const auto contact_k = [&](const int k, const int64_t id) {
        if (id == 0 || own_ids.count(id)) return Contact::Through;
        const auto it = contact[size_t(k)].find(id);
        return it == contact[size_t(k)].end() ? Contact::None : it->second;
    };
    // Band k may touch itself iff the table pairs an output tag of the band with itself, as the
    // loop reads a pair (x, x) (TOpsLoop2d.cpp, link_ok(): x's boundary may touch itself); through
    // and weld alike: two parts of the band then merge.
    std::vector<char> self_touch(nb, 0);
    for (size_t k = 0; k < nb; ++k) {
        for (const int64_t id : out_ids_k[k]) self_touch[k] |= contact[k].count(id) > 0;
    }
    for (size_t k = 0; k < nb; ++k) {
        std::array<std::string, 3> by; // through, weld, no contact
        std::string own;
        for (const auto& [id, name] : m_tag_id_to_name) {
            if (id == 0) continue;
            if (own_ids.count(id)) {
                own += " " + name;
                continue;
            }
            const Contact c = contact_k(int(k), id);
            by[c == Contact::Through ? 0 : c == Contact::Weld ? 1 : 2] += " " + name;
        }
        logger().info(
            "\t[grow] {}contact types: through:{}; touch (weld):{}; no contact:{}; no permission "
            "tag (the band's output tags and selections):{}",
            nb == 1 ? "" : fmt::format("band {}: ", k + 1),
            by[0],
            by[1],
            by[2],
            own);
    }
    // Framework, the tag part of the permission (DESIGN.md, terms): each tagged object x forbids,
    // by its contact type with the band: through, nothing; touch, x's interior (every simplex of x
    // not on x's boundary); no contact, all of x, boundary included. A simplex is forbidden if any
    // object forbids it; untagged = allowed. The objects: a region = its tagged faces, its boundary
    // the edges with exactly one incident face in it (an edge of the mesh boundary included) and
    // their vertices; a curve = its tagged edges, its boundary its end vertices (exactly one
    // incident edge of the curve); a point = its vertex, its boundary empty (touch forbids the
    // point).
    const auto forbids = [&](const int k, const int64_t id, const bool on_boundary) {
        const Contact c = contact_k(k, id);
        return c == Contact::None || (c == Contact::Weld && !on_boundary);
    };
    const auto edge_tuple = [&](const size_t a, const size_t b) {
        return get_tuple_from_edge(simplex::Edge(a, b));
    };
    // The faces at edge (a, b) in region id: 1 = (a, b) is on the region's boundary.
    const auto faces_in_region = [&](const size_t a, const size_t b, const int64_t id) {
        size_t n = 0;
        for (const size_t fid : get_incident_fids_for_edge(a, b))
            n += m_face_attribute[fid].tags.count(id);
        return n;
    };
    const auto allowed_face_k = [&](const int k, const size_t fid) {
        for (const int64_t id : m_face_attribute[fid].tags) {
            if (forbids(k, id, false)) return false;
        }
        return true;
    };
    const auto allowed_edge_k = [&](const int k, const size_t a, const size_t b) {
        for (const int64_t id : edge_own_tags_held(edge_tuple(a, b))) {
            if (forbids(k, id, false)) return false;
        }
        for (const size_t fid : get_incident_fids_for_edge(a, b)) {
            for (const int64_t id : m_face_attribute[fid].tags) {
                if (forbids(k, id, faces_in_region(a, b, id) == 1)) return false;
            }
        }
        return true;
    };
    const auto allowed_vertex_k = [&](const int k, const size_t v) {
        for (const auto& [id, bit] : m_point_tag_bit) {
            if (vertex_has_point(v, bit) && forbids(k, id, false)) return false;
        }
        std::map<int64_t, size_t> curve; // a curve's edges at v
        CellTag region, region_boundary; // the regions at v, and those with v on their boundary
        for (const Tuple& e : get_one_ring_edges_for_vertex(v)) {
            for (const int64_t id : edge_own_tags_held(e)) ++curve[id];
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            for (const size_t fid : get_incident_fids_for_edge(a, b)) {
                for (const int64_t id : m_face_attribute[fid].tags) {
                    region.insert(id);
                    if (faces_in_region(a, b, id) == 1) region_boundary.insert(id);
                }
            }
        }
        for (const auto& [id, n] : curve) {
            if (forbids(k, id, n == 1)) return false;
        }
        for (const int64_t id : region) {
            if (forbids(k, id, region_boundary.count(id) > 0)) return false;
        }
        return true;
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
    // which): set from the entries at the start, by each claim and for the pieces of O that
    // simplicial_embedding_dd' makes. -1 off O; -2 in O with no band recorded (counted each round,
    // must stay 0).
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
    // The tag part of the permission as the frames show it: for its band if in one, else
    // forbidden to every band.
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

    // A set of simplices by membership tests (D(s), D'(s)).
    struct SetDef
    {
        std::string name;
        std::function<bool(size_t)> v;
        std::function<bool(size_t, size_t)> e;
        std::function<bool(size_t)> f; // by face id
    };
    // Fullness by the definition: the edges and faces of the given ones whose vertices are all in
    // S but which are not in S (the simplices that break fullness).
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
    // Cl St(s): its edges and faces.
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

    // Framework, a pass of simplicial_embedding_dd' for one set S: the shared
    // simplicial_embedding() splits the faces outside S whose edges are all in S at their
    // centroids, then the edges outside S whose vertices are all in S at their midpoints. Never
    // refused. Returns its counts.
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
        return st;
    };

    // Check: the band never holds a simplex its tags forbid (O's simplices that are forbidden to
    // their band, and those with no band recorded, see vband).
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
    // The shortest edge in units of l_k (l_k of the band of an end in O): of O, and of the edges
    // with an end in O (O and the gaps at it).
    const auto shortest_edges = [&]() {
        double of_o = std::numeric_limits<double>::infinity(), at_o = of_o;
        for (const auto& [a, b] : all_edges()) {
            const int ka = band_v(a), kb = band_v(b);
            if (ka == -1 && kb == -1) continue;
            const int kk = ka >= 0 ? ka : kb >= 0 ? kb : 0;
            const double r = (P(a) - P(b)).norm() / tols[size_t(kk)];
            at_o = std::min(at_o, r);
            if (inO_e(a, b)) of_o = std::min(of_o, r);
        }
        return std::make_pair(of_o, at_o);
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
    // Topology of a set of simplices that need not be closed: its order complex (the chains of
    // its face poset), which has the homotopy type of the set's open cells when the rest is
    // closed and is the subdivided complex when the set is closed. (components, Euler
    // characteristic), O against I each round. Without self-touch every claim keeps O's topology
    // (DESIGN.md, the cone condition, PROVEN), so the two agree; with it, a merge changes it.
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
    // O against I, every entry's simplices together (one O, see the entries above).
    const auto topo_str = [&]() {
        const auto o = topology([](const int b, const int l) { return b >= 0 && l != 0; });
        const auto i = topology([](const int b, const int l) { return b >= 0 && l == 1; });
        return fmt::format(
            "O ({}, {}), I ({}, {}){}",
            o.first,
            o.second,
            i.first,
            i.second,
            o == i ? "" : " DIFFERENT");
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
    // and end the whole mesh with each simplex's membership in O and its tag permission. Point
    // data: f.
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

    // Log only, for figures (Uday 12-12: the per-round band frames are unreadable): with
    // WMTK_GROW_STEP_DUMP=<dir>, each take that changes something writes one JSON per step that
    // did something, start (the classes before anything), simplicial_embedding_dd, metric_cut and
    // claim, as r<RR>_t<TTTT>_<SS>_<step>.json (SS: the step's place in the take). Each holds the
    // triangles within 3 rings of s and those meeting the zoom box (Cl St(s)'s box times 3), every
    // simplex's class relative to s, and the step's split edges, new vertices and claimed
    // simplices. Once per round, r<RR>_overview.json holds the whole mesh's O and I.
    // WMTK_GROW_STEP_ROUNDS=a-b and WMTK_GROW_STEP_BOX=xmin,ymin,xmax,ymax select the rounds and
    // the vertices s. It only reads the mesh: the output is the same with it on or off.
    // Rendered by offset-runs/view_grow_steps.py.
    const char* const sd_env = std::getenv("WMTK_GROW_STEP_DUMP");
    const std::string sd_dir = sd_env ? sd_env : "";
    int sd_r0 = 0, sd_r1 = std::numeric_limits<int>::max();
    if (const char* e = std::getenv("WMTK_GROW_STEP_ROUNDS")) {
        if (std::sscanf(e, "%d-%d", &sd_r0, &sd_r1) == 1) sd_r1 = sd_r0;
    }
    std::array<double, 4> sd_box{
        {-std::numeric_limits<double>::infinity(),
         -std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity()}};
    if (const char* e = std::getenv("WMTK_GROW_STEP_BOX")) {
        std::sscanf(e, "%lf,%lf,%lf,%lf", &sd_box[0], &sd_box[1], &sd_box[2], &sd_box[3]);
    }
    if (!sd_dir.empty()) std::filesystem::create_directories(sd_dir);
    const auto sd_round = [&](const int r) { return !sd_dir.empty() && r >= sd_r0 && r <= sd_r1; };
    size_t sd_take = 0; // the take's index in its round
    // o: the band + 1; 0 in O with no band; -1 off O.
    const auto sd_o = [](const int band) { return band >= 0 ? band + 1 : band == -2 ? 0 : -1; };
    const auto sd_xy = [&](const size_t v) {
        return fmt::format("{:.17g}, {:.17g}", P(v)[0], P(v)[1]);
    };
    const auto sd_overview = [&](const int r) {
        std::ofstream o(fmt::format("{}/r{:02d}_overview.json", sd_dir, r));
        o << fmt::format("{{\"round\": {}, \"deltas\": [{}]", r, fmt::join(deltas, ", "));
        std::string fs, es, is, ws;
        for (const size_t fid : all_fids()) {
            if (!inO_f(fid)) continue;
            const auto vs = oriented_tri_vids(fid);
            fs += fmt::format(
                "{}[{}, {}, {}, {}, {}]",
                fs.empty() ? "" : ", ",
                sd_xy(vs[0]),
                sd_xy(vs[1]),
                sd_xy(vs[2]),
                sd_o(band_f(fid)),
                m_face_extra[fid].label == 1 ? 1 : 0);
        }
        for (const auto& [a, b] : all_edges()) {
            if (inO_e(a, b)) {
                es += fmt::format(
                    "{}[{}, {}, {}, {}]",
                    es.empty() ? "" : ", ",
                    sd_xy(a),
                    sd_xy(b),
                    sd_o(band_e(a, b)),
                    m_edge_extra[eid_of(a, b)].label == 1 ? 1 : 0);
            }
            if (!allowed_edge(a, b))
                ws += fmt::format("{}[{}, {}]", ws.empty() ? "" : ", ", sd_xy(a), sd_xy(b));
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (m_vertex_extra[v].label == 1)
                is += fmt::format("{}[{}, {}]", is.empty() ? "" : ", ", sd_xy(v), sd_o(band_v(v)));
        }
        // faces / edges of O: corners, o, input; inputs: vertices of I, o; forbidden: edges
        // whose tag no band may touch.
        o << ", \"faces\": [" << fs << "], \"edges\": [" << es << "], \"inputs\": [" << is
          << "], \"forbidden_edges\": [" << ws << "]}\n";
    };
    // A step's highlights: split edges (ends, kind, length / l_k, fraction), new vertices,
    // claimed simplices.
    struct StepSplit
    {
        size_t a, b;
        Vector2d pa, pb;
        std::string kind;
        double len_l, frac;
    };
    struct StepMarks
    {
        std::vector<StepSplit> split;
        std::vector<size_t> fresh;
        std::vector<std::vector<size_t>> claimed;
    };
    // The view of a take: Cl St(s)'s box times 3, square ([xmin, xmax, ymin, ymax]), read at the
    // take's start and kept for all its steps.
    const auto sd_view_of = [&](const size_t s) {
        double x0 = P(s)[0], x1 = x0, y0 = P(s)[1], y1 = y0;
        for (const size_t u : link(s)) {
            x0 = std::min(x0, P(u)[0]);
            x1 = std::max(x1, P(u)[0]);
            y0 = std::min(y0, P(u)[1]);
            y1 = std::max(y1, P(u)[1]);
        }
        const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
        const double h = 1.5 * std::max(x1 - x0, y1 - y0);
        return std::array<double, 4>{{cx - h, cx + h, cy - h, cy + h}};
    };
    // The step's JSON for the take at s of band k, with its classes relative to s: forb
    // (vertex), ecls / fcls (0 D(s), 1 D'(s), 2 gray, 3 breaks the fullness of D(s), 4 breaks
    // condition (2), the fullness of D'(s) with s counted as forbidden).
    const auto sd_json = [&](const int r,
                             const char* step,
                             const int k,
                             const size_t s,
                             const size_t take_i,
                             const std::function<bool(size_t)>& forb,
                             const std::function<int(size_t, size_t)>& ecls,
                             const std::function<int(size_t)>& fcls,
                             const std::array<double, 4>& view,
                             const StepMarks& mk) {
        std::set<size_t> near{s};
        for (int ring = 0; ring < 2; ++ring) {
            const std::set<size_t> cur = near;
            for (const size_t v : cur) {
                for (const size_t u : link(v)) near.insert(u);
            }
        }
        std::set<size_t> fids;
        for (const size_t v : near) {
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) fids.insert(fid);
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            double a0 = P(vs[0])[0], a1 = a0, b0 = P(vs[0])[1], b1 = b0;
            for (int j = 1; j < 3; ++j) {
                a0 = std::min(a0, P(vs[j])[0]);
                a1 = std::max(a1, P(vs[j])[0]);
                b0 = std::min(b0, P(vs[j])[1]);
                b1 = std::max(b1, P(vs[j])[1]);
            }
            if (a1 >= view[0] && a0 <= view[1] && b1 >= view[2] && b0 <= view[3]) fids.insert(fid);
        }
        std::set<size_t> vs_all;
        std::set<std::array<size_t, 2>> es_all;
        std::string fs;
        for (const size_t fid : fids) {
            const auto vs = oriented_tri_vids(fid);
            const bool in_cl = vs[0] == s || vs[1] == s || vs[2] == s;
            fs += fmt::format(
                "{}[{}, {}, {}, {}, {}, {}, {}]",
                fs.empty() ? "" : ", ",
                vs[0],
                vs[1],
                vs[2],
                fcls(fid),
                sd_o(band_f(fid)),
                in_cl ? 1 : 0,
                allowed_face_k(k, fid) ? 0 : 1);
            for (int j = 0; j < 3; ++j) {
                vs_all.insert(vs[j]);
                es_all.insert(ekey(vs[j], vs[(j + 1) % 3]));
            }
        }
        std::string vstr, estr, sstr, cstr;
        for (const size_t v : vs_all) {
            vstr += fmt::format(
                "{}[{}, {}, {}, {}, {}, {}]",
                vstr.empty() ? "" : ", ",
                v,
                sd_xy(v),
                forb(v) ? 1 : 0,
                sd_o(band_v(v)),
                m_vertex_extra[v].label == 1 ? 1 : 0,
                allowed_vertex_k(k, v) ? 0 : 1);
        }
        for (const auto& [a, b] : es_all) {
            estr += fmt::format(
                "{}[{}, {}, {}, {}, {}]",
                estr.empty() ? "" : ", ",
                a,
                b,
                ecls(a, b),
                sd_o(band_e(a, b)),
                allowed_edge_k(k, a, b) ? 0 : 1);
        }
        for (const StepSplit& x : mk.split) {
            sstr += fmt::format(
                "{}[{}, {}, {:.17g}, {:.17g}, {:.17g}, {:.17g}, \"{}\", {:.6g}, {:.6g}]",
                sstr.empty() ? "" : ", ",
                x.a,
                x.b,
                x.pa[0],
                x.pa[1],
                x.pb[0],
                x.pb[1],
                x.kind,
                x.len_l,
                x.frac);
        }
        for (const auto& c : mk.claimed)
            cstr += fmt::format("{}[{}]", cstr.empty() ? "" : ", ", fmt::join(c, ", "));
        // v: id, x, y, forbidden for the take, o, input, tag-forbidden; e: a, b, class, o,
        // tag-forbidden; f: a, b, c, class, o, in Cl St(s), tag-forbidden; split: a, b, their
        // positions, kind, length / l_k, fraction.
        return fmt::format(
            "{{\"round\": {}, \"take\": {}, \"step\": \"{}\", \"entry\": {}, \"s\": {}, \"f_s\": "
            "{:.17g}, \"delta\": {:.17g}, \"l\": {:.17g}, \"self_touch\": {}, \"view\": [{:.17g}], "
            "\"v\": [{}], \"e\": [{}], \"f\": [{}], \"split\": [{}], \"new\": [{}], \"claimed\": "
            "[{}]}}\n",
            r,
            take_i,
            step,
            k + 1,
            s,
            dist_k(k, P(s)),
            deltas[size_t(k)],
            tols[size_t(k)],
            self_touch[size_t(k)] ? 1 : 0,
            fmt::join(view, ", "),
            vstr,
            estr,
            fs,
            sstr,
            fmt::join(mk.fresh, ", "),
            cstr);
    };
    const auto sd_save = [&](const int r,
                             const size_t take_i,
                             const int seq,
                             const char* step,
                             const std::string& json) {
        std::ofstream(
            fmt::format("{}/r{:02d}_t{:04d}_{:02d}_{}.json", sd_dir, r, take_i, seq, step))
            << json;
    };

    // ---- Setup: O = I (labels 1 from label_input_complex(), as the construction left them).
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
    const size_t forbidden_start = forbidden_in_O();
    size_t forbidden_max = 0; // the most forbidden simplices in O after a round
    logger().info(
        "\t[grow] start: delta {:.6g}, tol (also l) {:.3g}{}, max_rounds {}, the band may touch "
        "itself: {}; {}; topology {}; forbidden simplices in O {} (must be 0)",
        delta,
        tol,
        bands_str,
        m_offset_params.max_rounds,
        self_touch[0] ? "yes" : "no",
        counts_str(),
        topo_str(),
        forbidden_start);
    if (nb > 1 || band_fallbacks > 0) {
        logger().info(
            "\t[grow] bands from the entries: vertices of I with no entry recorded {}",
            band_fallbacks);
    }
    if (frames) frame(out + "_grow_mesh_start.vtu", true);
    band_frame(0);

    // ---- Rounds.
    const int max_rounds = m_offset_params.max_rounds;
    bool converged = false;
    // Check: every triangle positively oriented, in its double positions (orient2d on m_posf,
    // what the output holds) and in its exact ones (is_inverted()); zero counts as not positive
    // (a degenerate triangle). No vertex moves in this loop, so a triangle changes only by a
    // split, and every child of a split holds the new vertex: the triangles at the vertices made
    // since the last check are the ones to check (every triangle at the first). Checked after
    // every batch; a failure stops the run (logged with an example).
    bool stopped = false;
    size_t oriented_from = 0;
    const auto positively_oriented = [&](const int r, const size_t b) {
        std::set<size_t> fids;
        for (size_t v = oriented_from; v < vert_capacity(); ++v) {
            if (!tuple_from_vertex(v).is_valid(*this)) continue; // a removed slot
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) fids.insert(fid);
        }
        oriented_from = vert_capacity();
        size_t nf = 0, nx = 0, ex = size_t(-1);
        for (const size_t fid : fids) {
            const bool f = is_inverted_f(fid), x = is_inverted(fid);
            nf += f;
            nx += x;
            if ((f || x) && ex == size_t(-1)) ex = fid;
        }
        if (nf + nx == 0) return true;
        const auto vs = oriented_tri_vids(ex);
        logger().error(
            "\t[grow] round {} batch {}: triangles not positively oriented: {} in double "
            "positions, {} in exact positions (e.g. face {}: ({:.17g}, {:.17g}), ({:.17g}, "
            "{:.17g}), ({:.17g}, {:.17g})); the run stops",
            r,
            b,
            nf,
            nx,
            ex,
            P(vs[0]).x(),
            P(vs[0]).y(),
            P(vs[1]).x(),
            P(vs[1]).y(),
            P(vs[2]).x(),
            P(vs[2]).y());
        return false;
    };
    int round = 0;
    size_t in_two_bands = 0; // claims of a simplex already in a band (must stay 0)
    size_t pre_lines = 0;
    // A take's counts, summed over a round's takes, and over the run.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        // simplicial_embedding_dd''s splits: for (1); for the fullness of D'(s) (edges between
        // two forbidden vertices); for (2) on edges from s; of triangles (s, x, y) with x, y
        // forbidden and every edge in D'(s) with s counted (argued not to occur in 2D).
        size_t split_d = 0, split_dp = 0, split_from_s = 0, split_tri_s = 0;
        // Splits refused: allowed edges from s to a forbidden vertex shorter than l_k, left gray,
        // counted at each take's contract call.
        size_t refused = 0;
        // The most simplices breaking [(1), (2)] in one take's Cl St(s) when the contract is
        // called, the refused edges not counted (must be 0).
        std::array<size_t, 2> pre_max{{0, 0}};
        // Metric cuts, claimed simplices outside D(s) (must be 0).
        size_t cuts = 0, outside_D = 0;
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            split_d += o.split_d;
            split_dp += o.split_dp;
            split_from_s += o.split_from_s;
            split_tri_s += o.split_tri_s;
            refused += o.refused;
            for (size_t j = 0; j < 2; ++j) pre_max[j] = std::max(pre_max[j], o.pre_max[j]);
            cuts += o.cuts;
            outside_D += o.outside_D;
        }
    };
    TakeStats run_st;
    // The take at front vertex s of band k. It reads and changes only Cl St(s).
    const auto take = [&](const size_t s, TakeStats& st) {
        const int k = band_v(s);
        const size_t take_i = sd_take++;
        const bool sd_on = sd_round(round) && P(s)[0] >= sd_box[0] && P(s)[1] >= sd_box[1] &&
                           P(s)[0] <= sd_box[2] && P(s)[1] <= sd_box[3];
        const auto within = [&](const size_t v) { return within_k(k, v); };
        const auto ok_edge = [&](const size_t a, const size_t b) {
            return allowed_edge_k(k, a, b);
        };
        const auto ok_face = [&](const size_t f) { return allowed_face_k(k, f); };
        // Framework, the permission for this take: a simplex is forbidden if a tagged object
        // forbids it to the band (the tag part above), or if the band has no contact with itself
        // and the simplex is in O but not in Cl St_O(s); everything else is allowed. Cl St_O(s)
        // holds its faces: without them the far ends of s's own edges of O would be forbidden, and
        // s could not grow beside its own band.
        const bool self = self_touch[size_t(k)] != 0;
        const auto has_s = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            return vs[0] == s || vs[1] == s || vs[2] == s;
        };
        const auto clst_o_v = [&](const size_t v) { return v == s || inO_e(s, v); };
        const auto clst_o_e = [&](const size_t a, const size_t b) {
            if (a == s || b == s) return inO_e(a, b);
            for (const size_t f : get_incident_fids_for_edge(a, b)) {
                if (has_s(f) && inO_f(f)) return true;
            }
            return false;
        };
        const auto forb_v = [&](const size_t v) {
            return !allowed_vertex_k(k, v) || (!self && inO_v(v) && !clst_o_v(v));
        };
        const auto forb_e = [&](const size_t a, const size_t b) {
            return !allowed_edge_k(k, a, b) || (!self && inO_e(a, b) && !clst_o_e(a, b));
        };
        const auto forb_f = [&](const size_t f) {
            return !allowed_face_k(k, f) || (!self && inO_f(f) && !has_s(f));
        };
        // D(s): the largest subcomplex of allowed simplices (D'(s), with s counted as forbidden,
        // below).
        const auto ds_e = [&](const size_t a, const size_t b) {
            return !forb_e(a, b) && !forb_v(a) && !forb_v(b);
        };
        const SetDef Ds{
            "D(s)",
            [&](const size_t v) { return !forb_v(v); },
            ds_e,
            [&](const size_t f) {
                const auto vs = oriented_tri_vids(f);
                return !forb_f(f) && ds_e(vs[0], vs[1]) && ds_e(vs[1], vs[2]) && ds_e(vs[0], vs[2]);
            }};
        // Log only (WMTK_GROW_STEP_DUMP): the classes relative to s, also beyond Cl St(s) (where
        // clst_o_v() may not be read: (s, v) is no edge), the start's JSON (written only once a
        // step changes something) and the step writer.
        const auto sd_forb_v = [&](const size_t v) {
            const std::vector<size_t> L = link(s);
            if (v == s || std::find(L.begin(), L.end(), v) != L.end()) return forb_v(v);
            return !allowed_vertex_k(k, v) || (!self && inO_v(v));
        };
        const auto sd_ecls = [&](const size_t a, const size_t b) {
            const bool fa = sd_forb_v(a), fb = sd_forb_v(b), fe = forb_e(a, b);
            if (!fe && !fa && !fb) return 0;
            if (fe && fa && fb) return 1;
            if (!fa && !fb) return 3;
            if (fa && fb) return 4;
            // An allowed edge from s to a forbidden vertex, at least l_k long, breaks (2).
            const bool from_s = a == s ? fb : b == s && fa;
            return from_s && !fe && (P(a) - P(b)).norm() >= tols[size_t(k)] ? 4 : 2;
        };
        const auto sd_fcls = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            const int nf = int(sd_forb_v(vs[0])) + int(sd_forb_v(vs[1])) + int(sd_forb_v(vs[2]));
            const int e0 = sd_ecls(vs[0], vs[1]), e1 = sd_ecls(vs[1], vs[2]),
                      e2 = sd_ecls(vs[0], vs[2]);
            if (!forb_f(f) && e0 == 0 && e1 == 0 && e2 == 0) return 0;
            if (forb_f(f) && e0 == 1 && e1 == 1 && e2 == 1) return 1;
            return nf == 0 ? 3 : nf == 3 ? 4 : 2;
        };
        const std::array<double, 4> sd_view = sd_on ? sd_view_of(s) : std::array<double, 4>{};
        std::string sd_start =
            sd_on ? sd_json(round, "start", k, s, take_i, sd_forb_v, sd_ecls, sd_fcls, sd_view, {})
                  : "";
        int sd_seq = 0;
        const auto sd_step = [&](const char* step, const StepMarks& mk) {
            if (!sd_on) return;
            if (!sd_start.empty()) {
                sd_save(round, take_i, sd_seq++, "start", sd_start);
                sd_start.clear();
            }
            sd_save(
                round,
                take_i,
                sd_seq++,
                step,
                sd_json(round, step, k, s, take_i, sd_forb_v, sd_ecls, sd_fcls, sd_view, mk));
        };
        // Framework, the precondition whenever the contract is called, in Cl St(s) (the take
        // changes nothing outside it, and D(s), D'(s) change with s): (1) D(s) is full, so a
        // contract that reads only vertices claims nothing forbidden; (2) D'(s) is full with s
        // counted as forbidden, to resolution l_k: every simplex whose vertices are all forbidden,
        // or all forbidden except s, is forbidden or has an edge from s shorter than l_k. Without
        // (2) a cone s * tau with tau's vertices forbidden and s * tau allowed is claimable by no
        // take: not by the take at s (tau has no allowed vertex), and by no other (s is its only
        // allowed band vertex).
        const double l = tols[size_t(k)];
        const auto short_from_s = [&](const size_t a, const size_t b) {
            return (a == s || b == s) && (P(a) - P(b)).norm() < l;
        };
        const auto k2_v = [&](const size_t v) { return v == s || forb_v(v); };
        const auto k2_e = [&](const size_t a, const size_t b) {
            return forb_e(a, b) && k2_v(a) && k2_v(b);
        };
        const SetDef Dps_s{
            "D'(s) with s counted as forbidden",
            k2_v,
            [&](const size_t a, const size_t b) { return k2_e(a, b) || short_from_s(a, b); },
            [&](const size_t f) {
                const auto vs = oriented_tri_vids(f);
                return (forb_f(f) && k2_e(vs[0], vs[1]) && k2_e(vs[1], vs[2]) &&
                        k2_e(vs[0], vs[2])) ||
                       short_from_s(vs[0], vs[1]) || short_from_s(vs[1], vs[2]) ||
                       short_from_s(vs[0], vs[2]);
            }};
        // The two sets as simplicial_embedding_dd''s passes read them: every simplex outside
        // Cl St(s) counted as in the set.
        const auto in_clst_e = [&](const size_t a, const size_t b) {
            if (a == s || b == s) return true;
            for (const size_t f : get_incident_fids_for_edge(a, b)) {
                if (has_s(f)) return true;
            }
            return false;
        };
        std::vector<SetDef> rsets;
        for (const SetDef* S : {&Ds, &Dps_s}) {
            rsets.push_back(
                {S->name + " in s's closed star",
                 S->v,
                 [S, &in_clst_e](const size_t a, const size_t b) {
                     return !in_clst_e(a, b) || S->e(a, b);
                 },
                 [S, &has_s](const size_t f) { return !has_s(f) || S->f(f); }});
        }
        // The simplices of Cl St(s) that break (1) and (2), the refused edges from s not counted.
        const auto breaking = [&]() {
            const auto [es, fs] = closed_star(s);
            return std::array<size_t, 2>{
                {not_full_in(Ds, es, fs).total(), not_full_in(Dps_s, es, fs).total()}};
        };
        // The allowed edges from s to a forbidden vertex, which (2) asks split: at least l_k long
        // (refused = false) or shorter (refused = true).
        const auto from_s_breaking = [&](const bool refused) {
            size_t n = 0;
            for (const size_t x : link(s))
                n += forb_v(x) && !forb_e(s, x) && short_from_s(s, x) == refused;
            return n;
        };
        // Framework, simplicial_embedding_dd': makes (1) and (2) true by splits, in passes, (1)'s
        // then (2)'s, until two passes in a row split nothing: one pass of each is not enough, a
        // split for (2) of an edge from s to a forbidden vertex can break (1)
        // (gray_split_defect_2d.png). A pass splits every simplex of Cl St(s) that breaks its
        // condition at the pass's start (embed(): an edge at its midpoint, a triangle at its
        // centroid). The new vertex takes the permission of the simplex it splits, and is in O
        // iff that simplex is (the split hooks carry labels; taking the pieces of a simplex of O
        // out of O would cut a hole in it); the pieces of O are in band k. Never refused, except
        // a split for (2) of an edge from s shorter than l_k (Dps_s counts it as in the set): that
        // edge stays gray and the take still runs (refusing the take would stop growth at s in
        // every direction, tolerance_skip_vs_run_2d.png).
        const auto sedd = [&]() {
            const size_t v0 = vert_capacity();
            std::vector<StepSplit> sd_es; // log only: Cl St(s)'s edges, to find the split ones
            if (sd_on) {
                for (const auto& [a, b] : closed_star(s).first) {
                    const int c = sd_ecls(a, b);
                    sd_es.push_back(
                        {a,
                         b,
                         P(a),
                         P(b),
                         c == 3   ? "simplicial_embedding_dd' of an edge that breaks (1)"
                         : c == 4 ? "simplicial_embedding_dd' of an edge that breaks (2)"
                                  : "simplicial_embedding_dd'",
                         (P(a) - P(b)).norm() / l,
                         0.5});
                }
            }
            size_t n_all = 0;
            for (int pass = 1, quiet = 0; quiet < 2; ++pass) {
                size_t n = 0;
                if (pass % 2 == 1) {
                    const wmtk::utils::SimplicialEmbeddingStats e = embed(rsets[0]);
                    n = e.faces_split + e.edges_split;
                    st.split_d += n;
                } else {
                    // The pass splits every edge from s counted here; its other edge splits are
                    // between two forbidden vertices (its triangle splits, done first, make only
                    // allowed vertices, so no new edge from s to a forbidden vertex).
                    const size_t from_s = from_s_breaking(false);
                    const wmtk::utils::SimplicialEmbeddingStats e = embed(rsets[1]);
                    n = e.faces_split + e.edges_split;
                    st.split_from_s += from_s;
                    st.split_dp += e.edges_split - from_s;
                    st.split_tri_s += e.faces_split;
                }
                n_all += n;
                quiet = n > 0 ? 0 : quiet + 1;
            }
            for (size_t v = v0; v < vert_capacity(); ++v) {
                if (!tuple_from_vertex(v).is_valid(*this) || !inO_v(v)) continue;
                if (v >= vband.size()) vband.resize(vert_capacity(), -1);
                vband[v] = k;
                for (const size_t f : get_one_ring_fids_for_vertex(v)) {
                    if (inO_f(f)) fband[fkey(f)] = k;
                    const auto vs = oriented_tri_vids(f);
                    for (int j = 0; j < 3; ++j) {
                        const size_t a = vs[j], b = vs[(j + 1) % 3];
                        if (inO_e(a, b)) eband[ekey(a, b)] = k;
                    }
                }
            }
            if (sd_on && n_all > 0) {
                StepMarks mk;
                for (const StepSplit& x : sd_es) {
                    const std::vector<size_t> L = link(x.a);
                    if (std::find(L.begin(), L.end(), x.b) == L.end()) mk.split.push_back(x);
                }
                for (size_t v = v0; v < vert_capacity(); ++v) {
                    if (tuple_from_vertex(v).is_valid(*this)) mk.fresh.push_back(v);
                }
                sd_step("simplicial_embedding_dd", mk);
            }
        };
        sedd();
        const std::array<size_t, 2> pre = breaking();
        st.refused += from_s_breaking(true);
        for (size_t j = 0; j < 2; ++j) st.pre_max[j] = std::max(st.pre_max[j], pre[j]);
        if (pre[0] + pre[1] > 0 && pre_lines < 20) {
            ++pre_lines;
            logger().warn(
                "\t[grow] precondition fails at the take at {} after simplicial_embedding_dd': "
                "simplices breaking (1) {}, (2) {} in its closed star (must be 0; at most 20 "
                "lines)",
                s,
                pre[0],
                pre[1]);
        }
        // Contract, the metric cut: each edge of D(s) from s, not in O, whose far end is past the
        // level set, is split where f_k crosses delta_k (the exact sphere trace from s, the
        // march's; strictly inside the edge, none if s is on the level set). Once (1) and (2)
        // hold, every edge from s is in D(s), forbidden, or a refused edge to a forbidden vertex,
        // so the contract sees only allowed space. Framework, after each cut: a split of a simplex
        // of D(s) keeps (1) and (2) (DESIGN.md, PROVEN: the new vertex is allowed, so every new
        // simplex has an allowed vertex other than s), so a simplex that breaks either throws.
        if (within(s)) {
            for (const size_t x : link(s)) {
                if (inO_e(s, x) || !ds_e(s, x) || within(x)) continue;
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
                const StepSplit sd_x{
                    s,
                    x,
                    P(s),
                    P(x),
                    "metric cut of an edge of D(s)",
                    (P(s) - P(x)).norm() / l,
                    fraction.to_double()};
                const size_t sd_m = split_from(s, x, fraction);
                sd_step("metric_cut", {{sd_x}, {sd_m}, {}});
                ++st.cuts;
                const std::array<size_t, 2> left = breaking();
                if (left[0] + left[1] > 0) {
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_grow: the contract broke the precondition: the "
                        "metric cut of edge ({}, {}) of D(s) left {} simplices breaking (1), {} "
                        "breaking (2) in the closed star of {}",
                        s,
                        x,
                        left[0],
                        left[1],
                        s);
                }
            }
        }
        // The claim: every simplex of St(s) in D(s) (framework) and in no band, with every vertex
        // at f_k <= delta_k (contract), with its faces not in O; no join test. Without self-touch
        // every such claim meets O only in Cl St_O(s) and satisfies the cone condition, so O's
        // topology cannot change (DESIGN.md, PROVEN); with self-touch the old join test refused
        // every merge (12-12: 5 of 5 merge claims in the two-point run).
        std::set<std::vector<size_t>> C;
        const auto in_OC = [&](const std::vector<size_t>& t) {
            if (C.count(t)) return true;
            if (t.size() == 1) return band_v(t[0]) >= 0;
            if (t.size() == 2) return band_e(t[0], t[1]) >= 0;
            return band_f(fid_of(t[0], t[1], t[2])) >= 0;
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
        const auto claim = [&](const std::vector<size_t>& sigma) {
            C.insert(sigma);
            std::vector<std::vector<size_t>> faces;
            for (const size_t v : sigma) faces.push_back({v});
            if (sigma.size() == 3) {
                faces.push_back({sigma[0], sigma[1]});
                faces.push_back({sigma[1], sigma[2]});
                faces.push_back({sigma[0], sigma[2]});
            }
            for (const auto& f : faces) {
                if (!in_OC(f) && allowed_s(f) && !in_any(f)) C.insert(f);
            }
        };
        if (within(s)) {
            std::vector<std::vector<size_t>> cand;
            for (const size_t x : link(s)) {
                if (!inO_e(s, x) && ds_e(s, x) && within(x))
                    cand.push_back({std::min(s, x), std::max(s, x)});
            }
            std::vector<std::vector<size_t>> tris;
            for (const size_t fid : std::vector<size_t>(get_one_ring_fids_for_vertex(s))) {
                if (inO_f(fid) || !Ds.f(fid)) continue;
                const auto vs = oriented_tri_vids(fid);
                if (!(within(vs[0]) && within(vs[1]) && within(vs[2]))) continue;
                std::vector<size_t> t{vs[0], vs[1], vs[2]};
                std::sort(t.begin(), t.end());
                tris.push_back(t);
            }
            std::sort(tris.begin(), tris.end());
            cand.insert(cand.end(), tris.begin(), tris.end());
            for (const auto& sigma : cand) claim(sigma);
        }
        for (const auto& t : C) {
            const bool inD = t.size() == 1   ? Ds.v(t[0])
                             : t.size() == 2 ? ds_e(t[0], t[1])
                                             : Ds.f(fid_of(t[0], t[1], t[2]));
            if (!inD) ++st.outside_D;
        }
        if (C.empty()) {
            ++st.n_nothing;
            return;
        }
        for (const auto& t : C) {
            if (t.size() == 1) {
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
        sd_step("claim", {{}, {}, std::vector<std::vector<size_t>>(C.begin(), C.end())});
    };
    for (round = 1; round <= max_rounds; ++round) {
        const double t_round = elapsed();
        // F_i: the front at the round's start (the vertices of O whose star holds a simplex in no
        // entry's band), in the order (f_k / delta_k, k, f_k, vertex id). A vertex that joins a
        // front during the round waits for the next round.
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
                front = front || band_f(fid) < 0;
            for (const size_t u : link(v)) front = front || band_e(v, u) < 0;
            if (!front) continue;
            const double f = dist_k(k, P(v));
            F.push_back({f / deltas[size_t(k)], f, k, v});
        }
        std::sort(F.begin(), F.end(), [&](const FrontV& p, const FrontV& q) {
            if (p.q != q.q) return p.q < q.q;
            if (p.k != q.k) return p.k < q.k;
            if (p.f != q.f) return p.f < q.f;
            return p.v < q.v;
        });
        size_t batches = 0;
        TakeStats st;
        sd_take = 0;
        if (sd_round(round)) sd_overview(round);
        std::vector<size_t> remaining;
        for (const FrontV& x : F) remaining.push_back(x.v);
        while (!remaining.empty()) {
            // A batch: the takes in order while each one's closed star (its vertices: s and s's
            // link) meets no closed star already in the batch; the first take whose closed star
            // meets one closes the batch, and it and the rest wait for the next batch. So the
            // takes run in order, lowest f first. Packing every take whose closed star is free
            // into the batch instead lets a take farther from I run before a nearer one (12-11,
            // I a segment, nothing forbidden: band splits per round 2, 8, 16, ..., 1517, not
            // converged in 8 rounds; with these batches 0 and converged in 7;
            // archive_before_12-13, FINDINGS_12-11.md).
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
            remaining = next;
            if (!positively_oriented(round, batches)) {
                stopped = true;
                break;
            }
        }
        run_st.add(st);
        const size_t forbidden_now = forbidden_in_O();
        forbidden_max = std::max(forbidden_max, forbidden_now);
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
            "{} nothing to take; simplicial_embedding_dd''s splits: for (1) {}, for the fullness "
            "of D'(s) {}, for (2) on edges from s {}, of triangles (s, x, y) {}; splits refused "
            "(edges from s shorter than l_k, left gray, counted per take) {}; the most simplices "
            "breaking [(1), (2)] in one take when the contract is called [{}, {}] (must be 0); "
            "metric cuts {}; claimed simplices outside D(s) {} (must be 0); forbidden simplices "
            "in O {} (must be 0); topology (components, Euler characteristic) {}; {}; triangles "
            "not positively oriented after the batches: {}; round {:.3f} s, total {:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.split_d,
            st.split_dp,
            st.split_from_s,
            st.split_tri_s,
            st.refused,
            st.pre_max[0],
            st.pre_max[1],
            st.cuts,
            st.outside_D,
            forbidden_now,
            topo_str(),
            counts_str(),
            stopped ? "SOME (see above)" : "none",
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
        if (stopped) break;
        // Stop when a round claims nothing. Termination is open; max_rounds is the safety net.
        if (st.n_claimed == 0) {
            converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : stopped ? "STOPPED (a triangle not positively oriented)"
                  : "NOT CONVERGED (round cap max_rounds)",
        converged || stopped ? round : max_rounds,
        elapsed());
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; "
        "simplicial_embedding_dd''s splits: for (1) {}, for the fullness of D'(s) {}, for (2) on "
        "edges from s {}, of triangles (s, x, y) {}; splits refused (edges from s shorter than "
        "l_k, left gray, counted per take) {}; the most simplices breaking [(1), (2)] in one take "
        "when the contract is called [{}, {}] (must be 0); metric cuts {}; claimed simplices "
        "outside D(s) {} (must be 0); forbidden simplices in O at the start {}, the most after a "
        "round {} (must be 0); shortest edge of O {:.4g} l_k, with an end in O {:.4g} l_k; total "
        "{:.3f} s",
        converged ? "converged"
        : stopped ? "stopped"
                  : "round cap",
        converged || stopped ? round : max_rounds,
        run_st.simplices,
        run_st.split_d,
        run_st.split_dp,
        run_st.split_from_s,
        run_st.split_tri_s,
        run_st.refused,
        run_st.pre_max[0],
        run_st.pre_max[1],
        run_st.cuts,
        run_st.outside_D,
        forbidden_start,
        forbidden_max,
        short_o,
        short_at_o,
        elapsed());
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
