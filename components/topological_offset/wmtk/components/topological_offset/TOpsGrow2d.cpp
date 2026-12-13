#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/Logger.hpp>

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
#include <tuple>
#include <vector>

namespace wmtk::components::topological_offset {

// EXPERIMENTAL_t_ops_grow: the growth loop of offset-runs/loop_v01_cpp_2026-12-06/vertex_take/
// DESIGN.md (D relative to the take at s, agreed with Uday 12-12; precondition (C), agreed 12-13,
// PRECONDITION_C.md; termination open). Remeshing is out of this loop. Each rule below is
// labelled framework (topology, fullness, tags) or contract (f, delta, distances).
//
// Terms (DESIGN.md's table): O = the band's simplices, I = where it starts (the input complex).
// St(s) = the simplices that contain s; Cl St(s) = St(s) and their faces; Cl St_O(s) = the
// simplices of O containing s, and their faces. Forbidden / allowed: per simplex, for the take at
// s. D(s), D'(s) = the largest subcomplexes of allowed and of forbidden simplices in Cl St(s).
// Breaks (C) = an allowed simplex of St(s) with a forbidden face, so not in D(s). Gray = a simplex
// with allowed and forbidden vertices. f_k, delta_k, l_k = the contract's metric, its target, and
// the guard of (C): a simplex smaller than l_k (diameter, its longest edge, < l_k) need not
// satisfy (C).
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
    // restoring (C) makes. -1 off O; -2 in O with no band recorded (counted each round, must stay
    // 0).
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

    // A set of simplices by membership tests (D(s)).
    struct SetDef
    {
        std::string name;
        std::function<bool(size_t)> v;
        std::function<bool(size_t, size_t)> e;
        std::function<bool(size_t)> f; // by face id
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

    // Framework, restoring (C)'s splits, with the operations of the shared simplicial_embedding()
    // (split_face, split_edge at EdgeSplitMode::Midpoint): a triangle at its centroid, an edge at
    // its midpoint, at the exact point (the hooks place it), never refused. The split hooks carry
    // labels and tags (see the top), so each new simplex takes the membership in O and the
    // permission of the old open simplex it lies in: the new vertex is in no band unless that
    // simplex is, and the pieces of a simplex of O stay in O. Here each such piece also takes that
    // simplex's band.
    const auto set_vband = [&](const size_t v, const int b) {
        if (v >= vband.size()) vband.resize(vert_capacity(), -1);
        vband[v] = b;
    };
    const auto split_centroid = [&](const std::array<size_t, 3>& t3) {
        const Tuple t = tuple_from_simplex(simplex::Face(t3[0], t3[1], t3[2]));
        const int bf = band_f(t.fid(*this));
        const size_t m = vert_capacity();
        reserve_free_slots(cell_slot_bound(t), 1);
        std::vector<Tuple> made;
        if (!split_face(t, made) || vert_capacity() != m + 1) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the split of triangle ({}, {}, {}) failed",
                t3[0],
                t3[1],
                t3[2]);
        }
        if (bf < 0) return;
        set_vband(m, bf);
        for (int j = 0; j < 3; ++j) {
            eband[ekey(t3[j], m)] = bf;
            fband[fkey(fid_of(t3[j], t3[(j + 1) % 3], m))] = bf;
        }
    };
    const auto split_mid = [&](const size_t a, const size_t b) {
        const int be = band_e(a, b);
        std::vector<std::pair<size_t, int>> beyond; // each face at (a, b): its third vertex, band
        for (const size_t f : get_incident_fids_for_edge(a, b)) {
            for (const size_t c : oriented_tri_vids(f)) {
                if (c != a && c != b) beyond.push_back({c, band_f(f)});
            }
        }
        const Tuple t = edge_tuple(a, b);
        const size_t m = vert_capacity();
        reserve_free_slots(cell_slot_bound(t), 1);
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        std::vector<Tuple> made;
        if (!split_edge(t, made) || vert_capacity() != m + 1) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed", a, b);
        }
        if (be >= 0) {
            set_vband(m, be);
            eband[ekey(a, m)] = be;
            eband[ekey(m, b)] = be;
        }
        for (const auto& [c, bc] : beyond) {
            if (bc < 0) continue;
            eband[ekey(m, c)] = bc;
            fband[fkey(fid_of(a, m, c))] = bc;
            fband[fkey(fid_of(m, b, c))] = bc;
        }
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
    // Debug only (WMTK_GROW_TAKE_FRAMES, below): the take frame's label and its CellData at_s;
    // empty for every other frame, which stays as it was.
    std::string tf_label;
    std::function<int(const std::vector<size_t>&)> tf_at_s;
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
        if (!tf_label.empty()) {
            // VTK's string encoding, as inject_frame_label() in Optimize2d.cpp writes it: the
            // character codes, space separated, null terminated.
            o << "<FieldData><Array type=\"String\" Name=\"frame_label\" NumberOfTuples=\"1\" "
                 "format=\"ascii\">\n";
            for (const char c : tf_label) o << unsigned(static_cast<unsigned char>(c)) << " ";
            o << "0\n</Array></FieldData>\n";
        }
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
        if (tf_at_s) {
            o << "<DataArray type=\"Int32\" Name=\"at_s\" format=\"ascii\">\n";
            for (const auto& [vs, d] : cells) o << tf_at_s(vs) << "\n";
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
    // did something, start (the classes before anything), restoring_C, metric_cut and claim, as
    // r<RR>_t<TTTT>_<SS>_<step>.json (SS: the step's place in the take). Each holds the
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
    // Debug only (Uday 12-13: step through the takes in ParaView): with
    // WMTK_GROW_TAKE_FRAMES=a-b, each take of rounds a..b whose s lies in WMTK_GROW_STEP_BOX (if
    // set) writes the whole mesh after restoring (C), if it split something, and after the take,
    // if it cut or claimed something, as <out>_grow_takes/r<RR>_t<TTTT>_<step>.vtu, listed in
    // order in <out>_grow_takes.pvd; a take that restores (C) also writes the mesh just before
    // (the pass removes the forbidden faces from Cl St(s), so only that frame shows why). Each
    // frame holds frame_label (FieldData: round, take, s, what the step did) and CellData at_s:
    // 1 in Cl St(s), 2 in Cl St(s) and forbidden for the take (the self clause included), 3
    // breaking (C) (frame before restoring only), 0 elsewhere. Once per such round it
    // logs how many triangles breaking (C) at restoring (C) lie in D(v) for another vertex v of O
    // of the triangle: the per-simplex reading of (C) Uday raised 12-13 would leave those to the
    // take at v (first order: the count is taken on the mesh this run refines). It only reads
    // the mesh: the output is the same with it on or off.
    int tf_r0 = 0, tf_r1 = -1;
    if (const char* e = std::getenv("WMTK_GROW_TAKE_FRAMES")) {
        if (std::sscanf(e, "%d-%d", &tf_r0, &tf_r1) == 1) tf_r1 = tf_r0;
    }
    const std::string tf_dir = m_offset_params.output_path + "_grow_takes";
    const std::string tf_sub = tf_dir.substr(tf_dir.find_last_of("/\\") + 1);
    if (tf_r0 <= tf_r1) std::filesystem::create_directories(tf_dir);
    const auto tf_round = [&](const int r) { return r >= tf_r0 && r <= tf_r1; };
    // EXPERIMENTAL 12-13 (env WMTK_GROW_GUARD_INBALL=1): the l_k guard of restoring (C) reads a
    // triangle's size as the diameter of its largest inside disk (see breaking()).
    const bool guard_inball = std::getenv("WMTK_GROW_GUARD_INBALL") != nullptr;
    std::vector<std::string> tf_frames;
    size_t tf_breaking = 0, tf_other = 0; // the round's counts, logged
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
    // (vertex), ecls / fcls (0 D(s), 1 D'(s), 2 the rest, 3 outside D(s) with every vertex
    // allowed, 4 breaks (C): an allowed simplex of St(s) with a forbidden face other than s).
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
    bool cycled = false; // WMTK_GROW_CLAIM_FIRST only: queue1's safety count fired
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
    // A take's counts, summed over a round's takes, and over the run.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        // Restoring (C): derived passes, and their splits of triangles (at the centroid) and of
        // edges (at the midpoint).
        size_t passes = 0, split_f = 0, split_e = 0;
        // Simplices breaking (C) with diameter >= l_k left when the take runs (after the pass),
        // summed over the takes, and the largest diameter among them in units of l_k.
        size_t left = 0;
        double left_diam = 0;
        // Metric cuts, claimed simplices outside D(s) (must be 0).
        size_t cuts = 0, outside_D = 0;
        // WMTK_GROW_CLAIM_FIRST only: takes not run because a simplex still broke (C) with
        // diameter >= l_k after the restoring pass.
        size_t no_take = 0;
        size_t splits() const { return split_f + split_e + cuts; }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
            split_f += o.split_f;
            split_e += o.split_e;
            left += o.left;
            left_diam = std::max(left_diam, o.left_diam);
            cuts += o.cuts;
            outside_D += o.outside_D;
            no_take += o.no_take;
        }
    };
    TakeStats run_st;
    size_t left_last = 0; // simplices breaking (C) with diameter >= l_k in the last round
    // The take at front vertex s of band k. It reads and changes only Cl St(s). mode: TAKE_ALL as
    // the rounds without WMTK_GROW_CLAIM_FIRST run it; TAKE_NO_SPLIT (claim-first, takes without
    // restoring): if a simplex of St(s) breaks (C) with diameter >= l_k, nothing happens and it
    // returns false; TAKE_RESTORED (claim-first, after them): restoring (C), then no take if a
    // simplex still breaks (C) with diameter >= l_k. claimed_vs gets the vertices of the claimed
    // simplices.
    enum TakeMode { TAKE_ALL, TAKE_NO_SPLIT, TAKE_RESTORED };
    const auto take = [&](const size_t s,
                          TakeStats& st,
                          const TakeMode mode,
                          std::vector<size_t>& claimed_vs) -> bool {
        const int k = band_v(s);
        const size_t take_i = sd_take++;
        const bool in_box = P(s)[0] >= sd_box[0] && P(s)[1] >= sd_box[1] && P(s)[0] <= sd_box[2] &&
                            P(s)[1] <= sd_box[3];
        const bool sd_on = sd_round(round) && in_box;
        const bool tf_on = tf_round(round) && in_box;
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
            if (!fe && (a == s ? fb : b == s && fa)) return 4;
            return !fa && !fb ? 3 : 2;
        };
        const auto sd_fcls = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            const int e0 = sd_ecls(vs[0], vs[1]), e1 = sd_ecls(vs[1], vs[2]),
                      e2 = sd_ecls(vs[0], vs[2]);
            if (!forb_f(f) && e0 == 0 && e1 == 0 && e2 == 0) return 0;
            if (forb_f(f) && e0 == 1 && e1 == 1 && e2 == 1) return 1;
            bool forb_face = false, all_allowed = true; // a forbidden face other than s
            for (int j = 0; j < 3; ++j) {
                all_allowed = all_allowed && !sd_forb_v(vs[j]);
                forb_face =
                    forb_face || (vs[j] != s && sd_forb_v(vs[j])) || forb_e(vs[j], vs[(j + 1) % 3]);
            }
            if (has_s(f) && !forb_f(f) && forb_face) return 4;
            return all_allowed ? 3 : 2;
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
        // Debug only (WMTK_GROW_TAKE_FRAMES): the whole mesh after a step, with at_s and the label;
        // brk: simplices breaking (C) (at_s 3), given for the frame before restoring (C).
        const auto tf_frame = [&](const char* step,
                                  const std::string& what,
                                  const std::set<std::vector<size_t>>& brk) {
            if (!tf_on) return;
            std::set<std::vector<size_t>> cl; // Cl St(s), each simplex's vertices sorted
            for (const size_t f : get_one_ring_fids_for_vertex(s)) {
                const auto vs = oriented_tri_vids(f);
                std::vector<size_t> t{vs[0], vs[1], vs[2]};
                std::sort(t.begin(), t.end());
                cl.insert(t);
                for (int j = 0; j < 3; ++j) {
                    cl.insert({t[j]});
                    cl.insert({std::min(t[j], t[(j + 1) % 3]), std::max(t[j], t[(j + 1) % 3])});
                }
            }
            tf_at_s = [&](const std::vector<size_t>& vs) {
                std::vector<size_t> t = vs;
                std::sort(t.begin(), t.end());
                if (brk.count(t)) return 3;
                if (!cl.count(t)) return 0;
                const bool forb = t.size() == 1   ? forb_v(t[0])
                                  : t.size() == 2 ? forb_e(t[0], t[1])
                                                  : forb_f(fid_of(t[0], t[1], t[2]));
                return forb ? 2 : 1;
            };
            tf_label = fmt::format(
                "round {}, take {} (s = {} at ({:.6g}, {:.6g})): {}",
                round,
                take_i,
                s,
                P(s)[0],
                P(s)[1],
                what);
            const std::string name = fmt::format("r{:02d}_t{:04d}_{}.vtu", round, take_i, step);
            frame(tf_dir + "/" + name, true);
            tf_label.clear();
            tf_at_s = nullptr;
            tf_frames.push_back(tf_sub + "/" + name);
            std::ofstream p(tf_dir + ".pvd");
            p << "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\" "
                 "byte_order=\"LittleEndian\">\n  <Collection>\n";
            for (size_t i = 0; i < tf_frames.size(); ++i) {
                p << fmt::format(
                    "    <DataSet timestep=\"{}\" group=\"\" part=\"0\" file=\"{}\"/>\n",
                    i,
                    tf_frames[i]);
            }
            p << "  </Collection>\n</VTKFile>\n";
        };
        // Debug only (WMTK_GROW_TAKE_FRAMES): t3 in D(v) for the take at v, a vertex of O of t3:
        // every face of t3 allowed for v's band, the self clause read at v (forbidden: in O, not
        // in Cl St_O(v)).
        const auto tf_in_D_at = [&](const size_t v, const std::array<size_t, 3>& t3) {
            const int kv = band_v(v);
            const bool self_v = self_touch[size_t(kv)] != 0;
            const auto fv = [&](const size_t x) {
                return !allowed_vertex_k(kv, x) || (!self_v && inO_v(x) && x != v && !inO_e(v, x));
            };
            const auto fe = [&](const size_t a, const size_t b) {
                if (!allowed_edge_k(kv, a, b)) return true;
                if (self_v || !inO_e(a, b) || a == v || b == v) return false;
                for (const size_t f : get_incident_fids_for_edge(a, b)) {
                    const auto ws = oriented_tri_vids(f);
                    if ((ws[0] == v || ws[1] == v || ws[2] == v) && inO_f(f)) return false;
                }
                return true;
            };
            if (!allowed_face_k(kv, fid_of(t3[0], t3[1], t3[2]))) return false;
            for (int j = 0; j < 3; ++j) {
                if (fv(t3[j]) || fe(t3[j], t3[(j + 1) % 3])) return false;
            }
            return true;
        };
        // Framework, precondition (C) whenever the contract is called (PRECONDITION_C.md): every
        // allowed simplex of St(s) is in D(s), except simplices smaller than l_k. Necessary and
        // sufficient for every contract to reach all allowed space of St(s) up to l_k; safety and
        // topology need no precondition. By Lemma 0 the simplices that break it are the allowed
        // simplices of St(s) with a forbidden face: an allowed edge (s, x) with x forbidden, and
        // an allowed triangle (s, x, y) with x, y, (s, x), (s, y) or (x, y) forbidden. s itself is
        // not read as a forbidden face: a band vertex is forbidden only where O holds a forbidden
        // simplex (an input inside a touch region's interior, which DESIGN.md does not cover), and
        // there no subdivision puts a simplex at s in D(s). "Smaller": diameter (the longest edge)
        // below l_k, the double length against l_k as the 12-12 refusal compared an edge; the
        // measure is postponed. Returns the breaking simplices with diameter >= l_k.
        const double l = tols[size_t(k)];
        const auto len = [&](const size_t a, const size_t b) { return (P(a) - P(b)).norm(); };
        struct Breaking
        {
            std::vector<std::array<size_t, 2>> edges; // (s, x)
            std::vector<std::array<size_t, 3>> tris;
            double diam = 0; // the largest diameter among them
            size_t size() const { return edges.size() + tris.size(); }
        };
        const auto breaking = [&]() {
            Breaking br;
            // EXPERIMENTAL 12-13, with WMTK_GROW_GUARD_INBALL: size is read on triangles only, and
            // an edge (s, x) is smaller than l_k when every triangle that holds it is. An edge
            // carries no area; a triangle at it with a large inside disk holds the forbidden x
            // too, so it breaks (C) itself and its pass splits (s, x). Why: with the edge's own
            // length as its size, the edges from a band vertex just above a forbidden segment to
            // the segment's ends stay longer than l_k while the vertex's height halves each pass
            // (MEASURED 12-13, runs_12-13/claim_first3 first try: 7 of 14 configs stopped in
            // round 1 on a flat triangle; in gap2d_squares_none 175 of 208 passes split edges
            // only). So under this switch no edge gets a pass on its own.
            if (!guard_inball)
                for (const size_t x : link(s)) {
                    if (forb_e(s, x) || !forb_v(x) || len(s, x) < l) continue;
                    br.edges.push_back({{s, x}});
                    br.diam = std::max(br.diam, len(s, x));
                }
            for (const size_t f : get_one_ring_fids_for_vertex(s)) {
                if (forb_f(f)) continue;
                const auto vs = oriented_tri_vids(f);
                bool forb_face = false;
                double d = 0, perim = 0;
                for (int j = 0; j < 3; ++j) {
                    forb_face = forb_face || (vs[j] != s && forb_v(vs[j])) ||
                                forb_e(vs[j], vs[(j + 1) % 3]);
                    d = std::max(d, len(vs[j], vs[(j + 1) % 3]));
                    perim += len(vs[j], vs[(j + 1) % 3]);
                }
                // EXPERIMENTAL 12-13 (env WMTK_GROW_GUARD_INBALL=1; Uday: "we can try"): "smaller
                // than l_k" read as the diameter of the largest disk inside the triangle,
                // 4 area / perimeter, instead of its longest edge (an edge's is its length, as
                // above). Why: the longest edge stays >= l_k on a triangle that is long along a
                // forbidden segment while its height goes to 0, so the diameter guard never stops
                // the band's approach (TERMINATION_CHECK_12-13 T1a, termination_cycle_dstates.png:
                // the gap shrinks by 4 every two rounds, forever). A triangle whose largest disk
                // has diameter >= l_k has area >= pi l_k^2 / 16, and every split (centroid,
                // midpoint, the triangle beyond a split edge, a metric cut) at least halves the
                // area of each piece, so a passed triangle has a bounded number of splits in its
                // ancestry: finitely many passes (argument, not yet checked).
                if (guard_inball) {
                    const Vector2d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]);
                    d = perim > 0 ? 2.0 * std::abs(u.x() * w.y() - u.y() * w.x()) / perim : 0.0;
                }
                if (!forb_face || d < l) continue;
                br.tris.push_back({{vs[0], vs[1], vs[2]}});
                br.diam = std::max(br.diam, d);
            }
            return br;
        };
        // Framework, restoring (C) (DESIGN.md, decisions; one pass per take and l_k as a guard:
        // Uday 12-13): if a simplex breaks (C) with diameter >= l_k, those simplices get ONE
        // derived pass: each triangle split at its centroid, then every edge of those triangles
        // and every such edge (s, x) at its midpoint, each edge once. Not repeated: s stays on the
        // front while breaking simplices remain, and later takes refine again. One pass makes (C)
        // exact unless a forbidden face goes through s (PROOF_CHECK_C C8a; only at an end of a
        // touch curve), where each pass halves the diameter at s (C8b). A split of a link edge
        // also splits the triangle beyond it, which is why a batch's closed stars are disjoint.
        // MEASURED 12-13 (runs_12-13/C, FINDINGS.md): one pass always left no simplex breaking (C)
        // with diameter >= l_k. With self contact = no contact the passes cascade where O meets
        // itself: in the scene at delta 1.0, 95 of the 98 passes of rounds 1-3 came from the self
        // clause alone, and the claimed simplices grew from 802 (12-12) to 63742 in 30 rounds.
        {
            const Breaking br = breaking();
            if (br.size() > 0 && mode == TAKE_NO_SPLIT) {
                --sd_take; // no take: the frames number the takes that ran
                return false;
            }
            if (br.size() > 0) {
                if (tf_on) {
                    std::set<std::vector<size_t>> brk;
                    for (const auto& e : br.edges)
                        brk.insert({ekey(e[0], e[1])[0], ekey(e[0], e[1])[1]});
                    for (const auto& t3 : br.tris) {
                        std::vector<size_t> t(t3.begin(), t3.end());
                        std::sort(t.begin(), t.end());
                        brk.insert(t);
                    }
                    tf_frame(
                        "0_before",
                        fmt::format(
                            "before restoring (C): {} triangles and {} edges (s, x) break (C) "
                            "(orange: allowed, with a forbidden face; dark grey: forbidden for "
                            "the take at s)",
                            br.tris.size(),
                            br.edges.size()),
                        brk);
                }
                if (tf_round(round)) {
                    for (const auto& t3 : br.tris) {
                        bool other = false;
                        for (const size_t v : t3) {
                            other = other || (v != s && band_v(v) >= 0 && tf_in_D_at(v, t3));
                        }
                        ++tf_breaking;
                        tf_other += other;
                    }
                }
                const size_t v0 = vert_capacity();
                std::set<std::array<size_t, 2>> es;
                for (const auto& t3 : br.tris) {
                    for (int j = 0; j < 3; ++j) es.insert(ekey(t3[j], t3[(j + 1) % 3]));
                }
                for (const auto& e : br.edges) es.insert(ekey(e[0], e[1]));
                StepMarks mk; // log only
                for (const auto& [a, b] : es) {
                    if (sd_on)
                        mk.split.push_back(
                            {a, b, P(a), P(b), "restoring (C), an edge", len(a, b) / l, 0.5});
                }
                for (const auto& t3 : br.tris) split_centroid(t3);
                for (const auto& [a, b] : es) split_mid(a, b);
                ++st.passes;
                st.split_f += br.tris.size();
                st.split_e += es.size();
                if (sd_on) {
                    for (size_t v = v0; v < vert_capacity(); ++v) mk.fresh.push_back(v);
                    sd_step("restoring_C", mk);
                }
                tf_frame(
                    "1_restoring",
                    fmt::format(
                        "restoring (C), a derived pass on {} triangles and {} edges (s, x) "
                        "breaking (C): {} centroid splits, {} edge midpoint splits",
                        br.tris.size(),
                        br.edges.size(),
                        br.tris.size(),
                        es.size()),
                    {});
            }
        }
        const Breaking left = breaking();
        st.left += left.size();
        st.left_diam = std::max(st.left_diam, left.diam / l);
        // Claim-first (Uday 12-13): a take never runs where (C) does not hold up to l_k. After the
        // one pass that happens only where a forbidden face goes through s (PROOF_CHECK_C C8);
        // s stays on the front, and a later round refines again.
        if (mode == TAKE_RESTORED && left.size() > 0) {
            ++st.no_take;
            return true;
        }
        // Contract, the metric cut: each edge of D(s) from s, not in O, whose far end is past the
        // level set, is split where f_k crosses delta_k (the exact sphere trace from s, the
        // march's; strictly inside the edge, none if s is on the level set). It cuts only edges of
        // D(s), so it sees only allowed space. Framework, after each cut: the cut keeps (C)
        // (PROOF_CHECK_C C6, PROVEN: a new simplex at s lies in an old one at s; in D(s) gives in
        // D(s), small gives small, forbidden gives forbidden), so where (C) held at s up to l_k
        // before the cuts, a simplex breaking it with diameter >= l_k after a cut throws.
        size_t cuts_here = 0; // log only (WMTK_GROW_TAKE_FRAMES)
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
                ++cuts_here;
                if (left.size() > 0) continue;
                const Breaking after = breaking();
                if (after.size() > 0) {
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_grow: the contract broke (C): the metric cut of edge "
                        "({}, {}) of D(s) left {} simplices breaking (C) with diameter >= l_k "
                        "(the largest {:.4g} l_k) in the star of {}, where (C) held up to l_k "
                        "before the cut",
                        s,
                        x,
                        after.size(),
                        after.diam / l,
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
            if (cuts_here > 0)
                tf_frame(
                    "2_take",
                    fmt::format("take, {} metric cuts, nothing claimed", cuts_here),
                    {});
            return true;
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
        tf_frame(
            "2_take",
            fmt::format("take, {} metric cuts, {} simplices claimed", cuts_here, C.size()),
            {});
        for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
        return true;
    };
    // A front vertex: a vertex of O whose star holds a simplex in no band.
    const auto on_front = [&](const size_t v) {
        if (band_v(v) < 0) return false;
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
            if (band_f(fid) < 0) return true;
        }
        for (const size_t u : link(v)) {
            if (band_e(v, u) < 0) return true;
        }
        return false;
    };
    // EXPERIMENTAL (Uday 12-13, "we can try this"), WMTK_GROW_CLAIM_FIRST=1, the claim-first round
    // order: every take that can run without restoring (C) runs before any restoring. queue1 holds
    // takes without restoring, queue2 vertices that need restoring, each lowest (f_k / delta_k, k,
    // f_k, id) first. A round starts with queue1 = its front. Pop v from queue1: off the front,
    // drop it; a simplex of St(v) breaks (C) with diameter >= l_k, push v to queue2 (once per
    // round); else its take (metric cut and claim, unchanged). After every take that changed the
    // mesh, the vertices of O in Cl St(s) go to queue1 (and leave queue2). Only when queue1 is
    // empty, the first vertex of queue2, re-checked: its take without restoring if (C) now holds,
    // else restoring (C) and the take (none if (C) still breaks after the pass); then queue1 is
    // drained again. The round ends when both queues are empty; the takes run one at a time. Why:
    // in the scene at delta 1.0, round 1, take 6 (runs_12-13/C_frames/takes5_6_red_green.png),
    // (x, s, w) broke (C) at s = 90 but lay in D(w) for w = 256, which had joined O at take 3 of
    // the same round and so waited for round 2; the restoring pass at s left pieces no take could
    // claim, and the slit grew from them. Claimed first by w, (x, s, w) puts x in Cl St_O(s), and
    // s claims (x, s, y) with no split. Draining queue1 ends: a take queues vertices only after a
    // claim or a split, framework splits come only from queue2 (each vertex once per round), and
    // the metric cut (the contract) is assumed to split finitely; a safety count stops the run if
    // queue1 pops exceed 100 x the vertices in a round.
    const bool claim_first = [] {
        const char* e = std::getenv("WMTK_GROW_CLAIM_FIRST");
        return e != nullptr && std::string(e) == "1";
    }();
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
            if (!on_front(v)) continue;
            const int k = band_v(v);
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
        tf_breaking = tf_other = 0;
        const size_t tf_frames0 = tf_frames.size();
        if (sd_round(round)) sd_overview(round);
        std::vector<size_t> remaining;
        if (!claim_first)
            for (const FrontV& x : F) remaining.push_back(x.v);
        std::vector<size_t> claimed_vs;
        // Claim-first counts: takes from queue1; of them after the round's first take from
        // queue2; vertices pushed to queue2; of them, vertices that later took without restoring
        // (from queue1, or at their turn in queue2); restoring takes; vertices breaking (C) again
        // after their own restoring take (they wait for the next round).
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0, cf_again = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        if (claim_first) {
            using Key = std::tuple<double, int, double, size_t>;
            const auto key = [&](const size_t v) {
                const int k = band_v(v);
                const double f = dist_k(k, P(v));
                return Key{f / deltas[size_t(k)], k, f, v};
            };
            std::set<Key> queue1, queue2; // each vertex at most once while queued
            std::set<size_t> restored;
            for (const FrontV& x : F) queue1.insert(key(x.v));
            // After a take at s that changed the mesh (a claim or a split), every vertex of O in
            // Cl St(s) but s is queued in queue1 and leaves queue2: the claimed vertices and those
            // the pass made included. s itself: its take claimed every simplex of D(s) with its
            // vertices at f_k <= delta_k, so a second take finds nothing. Only after a change:
            // otherwise two neighbours that claim nothing would queue each other forever.
            const auto after_take = [&](const size_t s, const size_t splits0) {
                ++batches;
                stopped = !positively_oriented(round, batches);
                if (claimed_vs.empty() && st.splits() == splits0) return;
                for (const size_t v : link(s)) {
                    if (band_v(v) < 0) continue;
                    queue2.erase(key(v));
                    queue1.insert(key(v));
                }
            };
            // A take without restoring at s; false (nothing happens) if a simplex of St(s) breaks
            // (C) with diameter >= l_k.
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                if (!take(s, st, TAKE_NO_SPLIT, claimed_vs)) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                after_take(s, splits0);
                return true;
            };
            // queue1, until it is empty: a vertex where (C) breaks goes to queue2, at most once per
            // round (one pass per take; a later round refines again).
            size_t q1_pops = 0;
            const auto drain = [&]() {
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity()) {
                        logger().error(
                            "\t[grow] round {} (WMTK_GROW_CLAIM_FIRST): queue1 popped {} times, "
                            "more "
                            "than 100 x the {} vertices: stopping the run (queue1 cycles)",
                            round,
                            q1_pops,
                            vert_capacity());
                        stopped = cycled = true;
                        break;
                    }
                    const size_t s = std::get<3>(*queue1.begin());
                    queue1.erase(queue1.begin());
                    if (!on_front(s)) continue;
                    if (take_no_split(s)) {
                        ++q1_takes;
                        q1_after_q2 += q2_takes > 0;
                        continue;
                    }
                    if (restored.count(s)) {
                        ++cf_again;
                        continue;
                    }
                    queue2.insert(key(s));
                    q2_pushed.insert(s);
                }
            };
            // Only when queue1 is empty, the first vertex of queue2, re-checked: without restoring
            // if (C) now holds, else restoring (C) and the take (none if (C) still breaks after
            // the pass); then queue1 is drained before the next one (Uday 12-13: every take that
            // can be done goes before any restoring; measured: round 1, takes 137 and 138 left
            // vertices that could take without restoring while the restoring takes went on).
            drain();
            while (!queue2.empty() && !stopped) {
                const size_t s = std::get<3>(*queue2.begin());
                queue2.erase(queue2.begin());
                if (!on_front(s)) continue;
                if (!take_no_split(s)) {
                    claimed_vs.clear();
                    const size_t splits0 = st.splits();
                    take(s, st, TAKE_RESTORED, claimed_vs);
                    restored.insert(s);
                    ++q2_takes;
                    after_take(s, splits0);
                }
                drain();
            }
        }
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
            for (const size_t s : batch) {
                claimed_vs.clear();
                take(s, st, TAKE_ALL, claimed_vs);
            }
            remaining = next;
            if (!positively_oriented(round, batches)) {
                stopped = true;
                break;
            }
        }
        run_st.add(st);
        left_last = st.left;
        const size_t forbidden_now = forbidden_in_O();
        forbidden_max = std::max(forbidden_max, forbidden_now);
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
            "{} nothing to take; restoring (C): {} derived passes, splits of triangles {}, of "
            "edges {}; simplices breaking (C) with diameter >= l_k left when the take runs {} "
            "(summed over the takes; the largest diameter {:.4g} l_k); metric cuts {}; claimed "
            "simplices outside D(s) {} (must be 0); forbidden simplices in O {} (must be 0); "
            "topology (components, Euler characteristic) {}; {}; triangles not positively "
            "oriented after the batches: {}; round {:.3f} s, total {:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.passes,
            st.split_f,
            st.split_e,
            st.left,
            st.left_diam,
            st.cuts,
            st.outside_D,
            forbidden_now,
            topo_str(),
            counts_str(),
            stopped ? "SOME (see above)" : "none",
            elapsed() - t_round,
            elapsed());
        if (claim_first) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_CLAIM_FIRST): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with diameter >= l_k after the pass {}; vertices breaking "
                "(C) again after their own restoring take (wait for the next round) {}",
                round,
                q1_takes,
                q1_after_q2,
                q2_pushed.size(),
                q2_no_restore.size(),
                q2_takes,
                st.passes,
                st.no_take,
                cf_again);
        }
        if (tf_round(round)) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_TAKE_FRAMES, log only): triangles breaking (C) "
                "with diameter >= l_k at restoring (C) {}, of them in D(v) for another vertex v "
                "of O of the triangle {}; take frames written {}",
                round,
                tf_breaking,
                tf_other,
                tf_frames.size() - tf_frames0);
        }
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
        // Stop at a round with no claim and no split (restoring (C)'s or the metric cut's):
        // stopping at "no claim" alone can end right after a pass that left a simplex breaking (C)
        // with diameter >= l_k (PROOF_CHECK_C C12a). At such a round the mesh did not change, so
        // every front vertex's take saw (C) hold up to l_k on the mesh as it ends. Termination is
        // open; max_rounds is the safety net.
        if (st.n_claimed == 0 && st.splits() == 0) {
            converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : cycled  ? "STOPPED (claim-first: queue1 cycles)"
        : stopped ? "STOPPED (a triangle not positively oriented)"
                  : "NOT CONVERGED (round cap max_rounds)",
        converged || stopped ? round : max_rounds,
        elapsed());
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; restoring (C): {} "
        "derived passes, splits of triangles {}, of edges {}; simplices breaking (C) with "
        "diameter >= l_k left when the take runs: in the last round {}, the largest diameter "
        "over the run {:.4g} l_k; metric cuts {}; claimed simplices outside D(s) {} (must be 0); "
        "forbidden simplices in O at the start {}, the most after a round {} (must be 0); "
        "shortest edge of O {:.4g} l_k, with an end in O {:.4g} l_k; total {:.3f} s",
        converged ? "converged"
        : stopped ? "stopped"
                  : "round cap",
        converged || stopped ? round : max_rounds,
        run_st.simplices,
        run_st.passes,
        run_st.split_f,
        run_st.split_e,
        left_last,
        run_st.left_diam,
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
