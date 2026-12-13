#include "TopoOffsetTetMesh.h"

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
#include <set>
#include <vector>

namespace wmtk::components::topological_offset {

// EXPERIMENTAL_t_ops_grow with EXPERIMENTAL_t_ops_grow_subcomplex, 3D (12-12): the 3D twin of
// TopoOffsetTriMesh::t_ops_grow() (TOpsGrow2d.cpp) under its 12-12 switch, as revised 12-12 (v2:
// the class repair after every take, the tie warning, the l_k / 2 spacing rule), which says what
// each rule is, why, and what measured it; the comments here say only where 3D differs. The rules
// are DESIGN.md "THE DESIGN, 12-12" and vertex_take/PROOFS_12-12.md C2, C3, one dimension up:
// cells are tets, and a simplex is a vertex, an edge, a face or a tet. Membership in O is per
// simplex: the vertex, edge, face and tet labels (1 on I, 2 on the rest of O, 0 off O), which the
// marching split hooks carry to the pieces of a split simplex (EdgeSplittingTet.cpp), as they
// carry the tags that decide permission. NOT MEASURED in 3D beyond the small cases of
// runs_12-12/3d.
//
// 3D has the 12-12 rules only: the 12-11 rules and their options (farthest, no band splits, apex
// splits, claim joinable, queue) were superseded in 2D before the port, and several bands wait
// for the contact rules in 2D too.
void TopoOffsetTetMesh::t_ops_grow()
{
    using Direction = Parameters::Offset::Direction;
    if (!m_offset_params.t_ops_grow_subcomplex) {
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow in 3D: the 12-12 rules only "
            "(EXPERIMENTAL_t_ops_grow_subcomplex)");
    }
    if (m_offset_params.offsets.size() != 1 || m_offset_params.direction(0) != Direction::Out) {
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: one entry with direction 'out' only");
    }
    if (!m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    if (NUM_THREADS != 0) log_and_throw_error("EXPERIMENTAL_t_ops_grow: num_threads 0 only");
    const auto t_start = std::chrono::steady_clock::now();
    const auto elapsed = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    };
    const double delta = region_delta(-1);
    const std::shared_ptr<const ExactBandIntegral>& bx = band_exact_for(-1);
    // The metric, f = the exact distance to I, read with the trace's tolerance; l_k = tol. As 2D's.
    const double tol = sphere_trace_tol(delta);
    const double l_min = tol;
    const auto P = [&](const size_t v) -> const Vector3d& { return m_vertex_attribute[v].m_posf; };
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    const auto dist_at = [&](const Vector3d& q) { return bx->distance(q); };
    const auto within = [&](const size_t v) { return dist(v) <= delta + tol; };

    CellTag out_ids;
    for (const std::string& name : m_offset_params.offsets[0].output_tags) {
        const auto it = m_tag_name_to_id.find(name);
        if (it == m_tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: output tag {} is not a tag", name);
        }
        out_ids.insert(it->second);
    }
    // Two permissions, as 2D's: a tag paired with an output tag by EXPERIMENTAL_t_ops_allow_contact
    // is allowed, any other forbidden; the output tags are no permission tag.
    std::set<int64_t> allowed_tags;
    for (const auto& [n1, n2, type] : m_offset_params.t_ops_allow_contact) {
        const auto i1 = m_tag_name_to_id.find(n1), i2 = m_tag_name_to_id.find(n2);
        if (i1 == m_tag_name_to_id.end() || i2 == m_tag_name_to_id.end()) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_allow_contact: unknown tag in ({}, {})",
                n1,
                n2);
        }
        if (out_ids.count(i1->second)) allowed_tags.insert(i2->second);
        if (out_ids.count(i2->second)) allowed_tags.insert(i1->second);
    }
    {
        std::string a, f;
        for (const auto& [id, name] : m_tag_id_to_name) {
            if (id == 0 || out_ids.count(id)) continue;
            (allowed_tags.count(id) ? a : f) += " " + name;
        }
        logger().info("\t[grow] allowed tags:{}; forbidden tags:{}", a, f);
    }
    // The tagged objects of one dimension containing a simplex; forbidden wins a tie. As 2D's.
    struct Perm
    {
        bool tagged = false, forbidden = false, allowed = false;
    };
    const auto add_tag = [&](Perm& p, const int64_t id) {
        if (id == 0 || out_ids.count(id)) return;
        p.tagged = true;
        (allowed_tags.count(id) ? p.allowed : p.forbidden) = true;
    };
    // The tagged objects by dimension. 3D has one more than 2D: points, curves (the edge tags),
    // face tags (m_face_tag_names, and the sheet group, face_own_tags_held()), regions (the tet
    // tags); 2D's are points, curves, regions.
    const auto add_region = [&](Perm& p, const size_t tid) {
        for (const int64_t id : m_tet_attribute[tid].tag) add_tag(p, id);
    };
    const auto add_face_tags = [&](Perm& p, const size_t fid) {
        for (const int64_t id : face_own_tags_held(fid)) add_tag(p, id);
    };
    const auto add_curve = [&](Perm& p, const size_t eid) {
        for (const auto& [id, bit] : m_edge_tag_bit) {
            if (edge_has_tag(eid, bit)) add_tag(p, id);
        }
    };
    const auto eid_of = [&](const size_t a, const size_t b) {
        return tuple_from_edge({{a, b}}).eid(*this);
    };
    const auto fid_of = [&](const size_t a, const size_t b, const size_t c) {
        return std::get<1>(tuple_from_face({{a, b, c}}));
    };
    const auto tid_of = [&](const std::vector<size_t>& t) {
        return tuple_from_vids(t[0], t[1], t[2], t[3]).tid(*this);
    };
    const auto has = [](const std::array<size_t, 4>& vs, const size_t u) {
        return std::find(vs.begin(), vs.end(), u) != vs.end();
    };
    // The faces at edge (a, b) and the tets at face (a, b, c), by their tets.
    const auto fids_at_edge = [&](const size_t a, const size_t b) {
        std::set<size_t> fs;
        for (const size_t t : get_incident_tids_for_edge(a, b)) {
            for (int j = 0; j < 4; ++j) {
                const Tuple f = tuple_from_face(t, j);
                const auto vs = get_face_vids(f);
                if (std::find(vs.begin(), vs.end(), a) != vs.end() &&
                    std::find(vs.begin(), vs.end(), b) != vs.end())
                    fs.insert(f.fid(*this));
            }
        }
        return fs;
    };
    const auto tids_at_face = [&](const size_t a, const size_t b, const size_t c) {
        std::vector<size_t> ts;
        for (const size_t t : get_incident_tids_for_edge(a, b)) {
            if (has(oriented_tet_vids(t), c)) ts.push_back(t);
        }
        return ts;
    };
    // Permission: the lowest-dimensional tagged object containing the simplex; untagged =
    // allowed. As 2D's, with face tags between curves and regions.
    const auto perm_tet = [&](const size_t tid) {
        Perm r;
        add_region(r, tid);
        return r;
    };
    const auto perm_face = [&](const size_t a, const size_t b, const size_t c) {
        Perm f;
        add_face_tags(f, fid_of(a, b, c));
        if (f.tagged) return f;
        Perm r;
        for (const size_t t : tids_at_face(a, b, c)) add_region(r, t);
        return r;
    };
    const auto perm_edge = [&](const size_t a, const size_t b) {
        Perm c;
        add_curve(c, eid_of(a, b));
        if (c.tagged) return c;
        Perm f;
        for (const size_t fid : fids_at_edge(a, b)) add_face_tags(f, fid);
        if (f.tagged) return f;
        Perm r;
        for (const size_t t : get_incident_tids_for_edge(a, b)) add_region(r, t);
        return r;
    };
    const auto perm_vertex = [&](const size_t v) {
        Perm p;
        for (const auto& [id, bit] : m_point_tag_bit) {
            if (vertex_has_point(v, bit)) add_tag(p, id);
        }
        if (p.tagged) return p;
        Perm c;
        for (const size_t u : get_one_ring_vids_for_vertex(v)) add_curve(c, eid_of(v, u));
        if (c.tagged) return c;
        Perm f;
        for (const size_t t : get_one_ring_tids_for_vertex(v)) {
            for (int j = 0; j < 4; ++j) {
                const Tuple ft = tuple_from_face(t, j);
                const auto vs = get_face_vids(ft);
                if (std::find(vs.begin(), vs.end(), v) != vs.end()) add_face_tags(f, ft.fid(*this));
            }
        }
        if (f.tagged) return f;
        Perm r;
        for (const size_t t : get_one_ring_tids_for_vertex(v)) add_region(r, t);
        return r;
    };
    const auto allowed_vertex = [&](const size_t v) { return !perm_vertex(v).forbidden; };
    const auto allowed_edge = [&](const size_t a, const size_t b) {
        return !perm_edge(a, b).forbidden;
    };
    const auto allowed_face = [&](const size_t a, const size_t b, const size_t c) {
        return !perm_face(a, b, c).forbidden;
    };
    const auto allowed_tet = [&](const size_t tid) { return !perm_tet(tid).forbidden; };

    // Membership in O (labels, see the top).
    const auto inO_v = [&](const size_t v) { return m_vertex_extra[v].label != 0; };
    const auto inO_e = [&](const size_t a, const size_t b) {
        return m_edge_attribute[eid_of(a, b)].label != 0;
    };
    const auto inO_f = [&](const size_t a, const size_t b, const size_t c) {
        return m_face_extra[fid_of(a, b, c)].label != 0;
    };
    const auto inO_t = [&](const size_t tid) { return m_tet_attribute[tid].label != 0; };

    // The mesh's simplices by sorted vertex ids, with their ids.
    struct Ed
    {
        size_t a, b, eid;
    };
    struct Fa
    {
        std::array<size_t, 3> v;
        size_t fid;
    };
    const auto all_edges = [&]() {
        std::vector<Ed> es;
        for (const Tuple& e : get_edges()) {
            size_t a = e.vid(*this), b = switch_vertex(e).vid(*this);
            if (a > b) std::swap(a, b);
            es.push_back({a, b, e.eid(*this)});
        }
        return es;
    };
    const auto all_faces = [&]() {
        std::vector<Fa> fs;
        for (const Tuple& f : get_faces()) {
            auto vs = get_face_vids(f);
            std::sort(vs.begin(), vs.end());
            fs.push_back({vs, f.fid(*this)});
        }
        return fs;
    };
    const auto all_tids = [&]() {
        std::vector<size_t> ts;
        for (const Tuple& t : get_tets()) ts.push_back(t.tid(*this));
        return ts;
    };
    const auto edges_of = [](const std::array<size_t, 3>& f) {
        return std::array<std::array<size_t, 2>, 3>{
            {{{f[0], f[1]}}, {{f[1], f[2]}}, {{f[0], f[2]}}}};
    };
    const auto faces_of = [](const std::array<size_t, 4>& t) {
        return std::array<std::array<size_t, 3>, 4>{
            {{{t[0], t[1], t[2]}},
             {{t[0], t[1], t[3]}},
             {{t[0], t[2], t[3]}},
             {{t[1], t[2], t[3]}}}};
    };
    const auto sorted_tet = [&](const size_t tid) {
        std::array<size_t, 4> vs = oriented_tet_vids(tid);
        std::sort(vs.begin(), vs.end());
        return vs;
    };

    // A set of simplices by membership tests: D, D' and O. As 2D's, with tets.
    struct SetDef
    {
        std::string name;
        std::function<bool(size_t)> v;
        std::function<bool(size_t, size_t)> e;
        std::function<bool(size_t, size_t, size_t)> f;
        std::function<bool(size_t)> t; // by tet id
    };
    // 12-12 rule 1: the largest subcomplexes of allowed and of forbidden simplices. As 2D's.
    const auto in_k = [&](const bool a, const size_t v) { return allowed_vertex(v) == a; };
    const auto ein_k = [&](const bool a, const size_t u, const size_t w) {
        return allowed_edge(u, w) == a && in_k(a, u) && in_k(a, w);
    };
    const auto fin_k = [&](const bool a, const size_t x, const size_t y, const size_t z) {
        return allowed_face(x, y, z) == a && ein_k(a, x, y) && ein_k(a, y, z) && ein_k(a, x, z);
    };
    const auto tin_k = [&](const bool a, const size_t tid) {
        if (allowed_tet(tid) != a) return false;
        for (const auto& f : faces_of(sorted_tet(tid))) {
            if (!fin_k(a, f[0], f[1], f[2])) return false;
        }
        return true;
    };
    std::array<SetDef, 2> setDD;
    for (const bool a : {true, false}) {
        setDD[a ? 0 : 1] = SetDef{
            a ? "D" : "D'",
            [&, a](const size_t v) { return in_k(a, v); },
            [&, a](const size_t u, const size_t w) { return ein_k(a, u, w); },
            [&, a](const size_t x, const size_t y, const size_t z) { return fin_k(a, x, y, z); },
            [&, a](const size_t tid) { return tin_k(a, tid); }};
    }
    const SetDef& setD = setDD[0];
    const SetDef& setDp = setDD[1];
    const SetDef setO{"O", inO_v, inO_e, inO_f, inO_t};

    // Fullness by the definition: the edges, faces and tets whose vertices are all in S but which
    // are not in S, over the mesh. 2D also counts them in each take's closed star, a log only;
    // 3D reads the mesh once per round (each closed-star count reads every permission of a star
    // of ~24 tets).
    struct NotFull
    {
        size_t edges = 0, faces = 0, tets = 0;
        size_t total() const { return edges + faces + tets; }
    };
    const auto not_full = [&](const SetDef& S) {
        NotFull n;
        for (const Ed& e : all_edges()) {
            if (S.v(e.a) && S.v(e.b) && !S.e(e.a, e.b)) ++n.edges;
        }
        for (const Fa& f : all_faces()) {
            if (S.v(f.v[0]) && S.v(f.v[1]) && S.v(f.v[2]) && !S.f(f.v[0], f.v[1], f.v[2]))
                ++n.faces;
        }
        for (const size_t tid : all_tids()) {
            const auto vs = oriented_tet_vids(tid);
            if (S.v(vs[0]) && S.v(vs[1]) && S.v(vs[2]) && S.v(vs[3]) && !S.t(tid)) ++n.tets;
        }
        return n;
    };
    const auto link = [&](const size_t s) { return get_one_ring_vids_for_vertex(s); };

    // The split of edge (s, x) at s + fraction (x - s), exact. As 2D's.
    const auto split_from = [&](const size_t s, const size_t x, const Rational& fraction) {
        const Tuple e = tuple_from_edge({{s, x}});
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
    // The shared embedding of a set (its 3D version: tets, then faces, then edges). As 2D's.
    const auto embed = [&](const SetDef& S) {
        const wmtk::utils::TetComplex K{
            [&](const size_t v) { return S.v(v); },
            [&](const Tuple& e) { return S.e(e.vid(*this), switch_vertex(e).vid(*this)); },
            [&](const Tuple& f) {
                const auto vs = get_face_vids(f);
                return S.f(vs[0], vs[1], vs[2]);
            },
            [&](const Tuple& t) { return S.t(t.tid(*this)); }};
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        const wmtk::utils::SimplicialEmbeddingStats st =
            wmtk::utils::simplicial_embedding(*this, K);
        if (st.refused > 0) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: {} splits refused embedding {}",
                st.refused,
                S.name);
        }
        return st.tets_split + st.faces_split + st.edges_split;
    };
    // H-sep (PROOFS_12-12.md C3): no split of the loop's or a take's within l / 2 of a vertex,
    // brute force. As 2D's.
    // It reads a list of the vertices kept here, extended by the slots handed out since (slots are
    // handed out in order, as the class repair below reads them): get_vertices() per split was
    // 40% of a 3D plain-point run (12-12, sampled).
    std::vector<size_t> live_vids;
    size_t live_cap = 0;
    // EXPERIMENTAL_t_ops_grow_no_refusals: nothing is refused (the precondition before every
    // take, no exceptions); a run ends at max_rounds or at a tet not positively oriented. As 2D's.
    const bool no_refusals = m_offset_params.t_ops_grow_no_refusals;
    const auto too_close = [&](const Vector3d& q) {
        if (no_refusals) return false;
        if (live_cap == 0) {
            for (const Tuple& t : get_vertices()) live_vids.push_back(t.vid(*this));
            live_cap = vert_capacity();
        }
        while (live_cap < vert_capacity()) live_vids.push_back(live_cap++);
        for (const size_t v : live_vids) {
            if ((P(v) - q).squaredNorm() < 0.25 * l_min * l_min) return true;
        }
        return false;
    };
    // The class repair (PROOFS_12-12.md C2): the D pass and the D' pass alternate until two
    // passes in a row split nothing, each reading as new only the simplices with a vertex made
    // since `from`. As 2D's; proven <= n + 1 passes, so <= 4 in 3D (2D: 3).
    size_t repair_splits_d = 0, repair_splits_dp = 0;
    const auto repair = [&](const size_t from) -> int {
        if (vert_capacity() <= from) return 0;
        const auto fresh = [from](const auto& vs) {
            for (const size_t u : vs) {
                if (u >= from) return true;
            }
            return false;
        };
        std::vector<SetDef> sets;
        for (const SetDef* S : {&setD, &setDp}) {
            sets.push_back(
                {S->name + " (simplices made since the last repair)",
                 S->v,
                 [S, fresh](const size_t a, const size_t b) {
                     return !fresh(std::array<size_t, 2>{{a, b}}) || S->e(a, b);
                 },
                 [S, fresh](const size_t a, const size_t b, const size_t c) {
                     return !fresh(std::array<size_t, 3>{{a, b, c}}) || S->f(a, b, c);
                 },
                 [&, S, fresh](const size_t tid) {
                     return !fresh(oriented_tet_vids(tid)) || S->t(tid);
                 }});
        }
        int last = 0;
        for (int pass = 1, quiet = 0; quiet < 2; ++pass) {
            const size_t n = embed(sets[size_t(pass - 1) % 2]);
            (pass % 2 == 1 ? repair_splits_d : repair_splits_dp) += n;
            if (n > 0) {
                last = pass;
                quiet = 0;
            } else {
                ++quiet;
            }
        }
        return last;
    };
    // EXPERIMENT A (12-12, Uday; EXPERIMENTAL_t_ops_grow_claim_joinable with the switch): the join
    // test, 3D's form: sigma's proper faces in O or in C (the take's claims so far) form a
    // nonempty connected complex with Euler characteristic 1. They form a subcomplex of the
    // boundary of sigma, a sphere of dimension <= 2, where acyclic is contractible, so this is the
    // exact test "the claim's overlap with O is contractible" (2D's form, the 12-11 join test,
    // counts vertex-edge arcs of a tree; the same test one dimension down).
    const auto in_O = [&](const std::vector<size_t>& u) {
        return u.size() == 1   ? inO_v(u[0])
               : u.size() == 2 ? inO_e(u[0], u[1])
               : u.size() == 3 ? inO_f(u[0], u[1], u[2])
                               : inO_t(tid_of(u));
    };
    const auto joins = [&](const std::vector<size_t>& sigma,
                           const std::set<std::vector<size_t>>& C) {
        const size_t d = sigma.size();
        std::array<size_t, 4> parent{{0, 1, 2, 3}};
        const auto find = [&](size_t i) {
            while (parent[i] != i) i = parent[i];
            return i;
        };
        int64_t chi = 0;
        size_t nv = 0;
        std::array<bool, 4> vin{{false, false, false, false}};
        for (unsigned mask = 1; mask + 1 < (1u << d); ++mask) {
            std::vector<size_t> u, at;
            for (size_t a = 0; a < d; ++a) {
                if (mask & (1u << a)) {
                    u.push_back(sigma[a]);
                    at.push_back(a);
                }
            }
            if (!in_O(u) && !C.count(u)) continue;
            chi += u.size() % 2 == 1 ? 1 : -1;
            if (u.size() == 1) {
                vin[at[0]] = true;
                ++nv;
            }
            if (u.size() == 2) parent[find(at[0])] = find(at[1]);
        }
        if (nv == 0 || chi != 1) return false;
        std::set<size_t> roots;
        for (size_t a = 0; a < d; ++a) {
            if (vin[a]) roots.insert(find(a));
        }
        return roots.size() == 1;
    };
    // EXPERIMENT B (12-12, Uday; EXPERIMENTAL_t_ops_grow_split_unjoinable_notches, with A): the
    // split of a notch tau (an edge or a face) is skipped when some simplex containing tau, in D
    // and in no band, passes the join test against O: a claim can then absorb tau. As 2D's (where
    // only an edge has a simplex above it); a tet notch has none and is split as before. LOG: kept
    // at the last embedding.
    const bool exp_b = m_offset_params.t_ops_grow_split_unjoinable_notches;
    const std::set<std::vector<size_t>> no_claims;
    const auto in_D_joins = [&](const std::vector<size_t>& t) {
        if (in_O(t)) return false;
        for (const size_t u : t) {
            if (!allowed_vertex(u)) return false;
        }
        const bool own = t.size() == 3 ? allowed_face(t[0], t[1], t[2]) : allowed_tet(tid_of(t));
        return own && joins(t, no_claims);
    };
    const auto absorbable = [&](const std::vector<size_t>& tau) {
        const auto tids = tau.size() == 2 ? get_incident_tids_for_edge(tau[0], tau[1])
                                          : tids_at_face(tau[0], tau[1], tau[2]);
        for (const size_t tid : tids) {
            const auto vs = sorted_tet(tid);
            if (in_D_joins({vs[0], vs[1], vs[2], vs[3]})) return true;
            if (tau.size() != 2) continue;
            for (const auto& f : faces_of(vs)) {
                if (std::find(f.begin(), f.end(), tau[0]) != f.end() &&
                    std::find(f.begin(), f.end(), tau[1]) != f.end() &&
                    in_D_joins({f[0], f[1], f[2]}))
                    return true;
            }
        }
        return false;
    };
    size_t notch_kept_e = 0, notch_kept_f = 0;
    // 12-12 rule 4a with H-sep: the notches of O split in the shared embedding's order, 3D's
    // (tets outside O whose faces are all in O at their centroids, then faces outside O whose
    // edges are, then edges outside O whose ends are, at midpoints), each refused if its vertex
    // would lie closer than l / 2 to a vertex. As 2D's (faces, then edges), with tets.
    size_t notch_refused_e = 0, notch_refused_f = 0, notch_refused_t = 0;
    size_t notch_split_e = 0, notch_split_f = 0, notch_split_t = 0; // LOG: per round
    const auto embed_O = [&]() -> size_t {
        size_t n = 0;
        notch_refused_e = notch_refused_f = notch_refused_t = 0;
        notch_kept_e = notch_kept_f = 0;
        std::vector<std::array<size_t, 4>> tets;
        for (const size_t tid : all_tids()) {
            if (inO_t(tid)) continue;
            const auto vs = sorted_tet(tid);
            bool all = true;
            for (const auto& f : faces_of(vs)) all = all && inO_f(f[0], f[1], f[2]);
            if (all) tets.push_back(vs);
        }
        for (const auto& vs : tets) {
            if (too_close((P(vs[0]) + P(vs[1]) + P(vs[2]) + P(vs[3])) / 4.)) {
                ++notch_refused_t;
                continue;
            }
            const Tuple t = tuple_from_vids(vs[0], vs[1], vs[2], vs[3]);
            reserve_free_slots(cell_slot_bound(t), 1);
            std::vector<Tuple> made;
            if (!split_tet(t, made)) {
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: the split of tet ({}, {}, {}, {}) failed",
                    vs[0],
                    vs[1],
                    vs[2],
                    vs[3]);
            }
            ++n;
            ++notch_split_t;
        }
        std::vector<std::array<size_t, 3>> faces;
        for (const Fa& f : all_faces()) {
            if (m_face_extra[f.fid].label != 0) continue;
            bool all = true;
            for (const auto& e : edges_of(f.v)) all = all && inO_e(e[0], e[1]);
            if (all) faces.push_back(f.v);
        }
        for (const auto& vs : faces) {
            if (exp_b && absorbable({vs[0], vs[1], vs[2]})) {
                ++notch_kept_f;
                continue;
            }
            if (too_close((P(vs[0]) + P(vs[1]) + P(vs[2])) / 3.)) {
                ++notch_refused_f;
                continue;
            }
            const Tuple t = std::get<0>(tuple_from_face({{vs[0], vs[1], vs[2]}}));
            reserve_free_slots(cell_slot_bound(t), 1);
            std::vector<Tuple> made;
            if (!split_face(t, made)) {
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: the split of face ({}, {}, {}) failed",
                    vs[0],
                    vs[1],
                    vs[2]);
            }
            ++n;
            ++notch_split_f;
        }
        std::vector<std::array<size_t, 2>> edges;
        for (const Ed& e : all_edges()) {
            if (inO_v(e.a) && inO_v(e.b) && m_edge_attribute[e.eid].label == 0)
                edges.push_back({{e.a, e.b}});
        }
        for (const auto& [a, b] : edges) {
            if (exp_b && absorbable({a, b})) {
                ++notch_kept_e;
                continue;
            }
            if (too_close(0.5 * (P(a) + P(b)))) {
                ++notch_refused_e;
                continue;
            }
            split_from(a, b, Rational(0.5));
            ++n;
            ++notch_split_e;
        }
        return n;
    };
    // LOG: repairs that split, the most passes one needed (this round, the run). As 2D's.
    size_t repairs = 0;
    int passes_round = 0, passes_run = 0;
    const auto note_repair = [&](const int passes) {
        repairs += passes > 0;
        passes_round = std::max(passes_round, passes);
        passes_run = std::max(passes_run, passes);
    };
    // The notch splits, then the class repair of what they made. As 2D's.
    const auto embed_all = [&]() {
        const size_t from = vert_capacity();
        const size_t n = embed_O();
        note_repair(repair(from));
        return n;
    };

    // Checks, all expected 0. As 2D's, with tets.
    const auto class_disagreements = [&]() {
        size_t n = 0;
        for (const Ed& e : all_edges()) {
            const bool va = allowed_vertex(e.a);
            if (va == allowed_vertex(e.b) && allowed_edge(e.a, e.b) != va) ++n;
        }
        for (const Fa& f : all_faces()) {
            const bool v0 = allowed_vertex(f.v[0]);
            if (v0 == allowed_vertex(f.v[1]) && v0 == allowed_vertex(f.v[2]) &&
                allowed_face(f.v[0], f.v[1], f.v[2]) != v0)
                ++n;
        }
        for (const size_t tid : all_tids()) {
            const auto vs = oriented_tet_vids(tid);
            const bool v0 = allowed_vertex(vs[0]);
            if (v0 == allowed_vertex(vs[1]) && v0 == allowed_vertex(vs[2]) &&
                v0 == allowed_vertex(vs[3]) && allowed_tet(tid) != v0)
                ++n;
        }
        return n;
    };
    const auto O_outside_D = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) {
            if (inO_v(t.vid(*this)) && !allowed_vertex(t.vid(*this))) ++n;
        }
        for (const Ed& e : all_edges()) {
            if (m_edge_attribute[e.eid].label != 0 &&
                !(allowed_vertex(e.a) && allowed_vertex(e.b) && allowed_edge(e.a, e.b)))
                ++n;
        }
        for (const Fa& f : all_faces()) {
            if (m_face_extra[f.fid].label != 0 &&
                !(allowed_vertex(f.v[0]) && allowed_vertex(f.v[1]) && allowed_vertex(f.v[2]) &&
                  allowed_face(f.v[0], f.v[1], f.v[2])))
                ++n;
        }
        for (const size_t tid : all_tids()) {
            if (!inO_t(tid)) continue;
            bool ok = allowed_tet(tid);
            for (const size_t u : oriented_tet_vids(tid)) ok = ok && allowed_vertex(u);
            n += !ok;
        }
        return n;
    };
    // The tie rule: counted over the mesh, with the first example. As 2D's.
    const auto ties = [&]() {
        size_t n = 0;
        std::string example;
        const auto tie = [&](const Perm& p) { return p.allowed && p.forbidden; };
        const auto at = [&](const std::string& what, const Vector3d& q) {
            if (n++ == 0)
                example = fmt::format("{} at ({:.4g}, {:.4g}, {:.4g})", what, q[0], q[1], q[2]);
        };
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (tie(perm_vertex(v))) at(fmt::format("vertex {}", v), P(v));
        }
        for (const Ed& e : all_edges()) {
            if (tie(perm_edge(e.a, e.b)))
                at(fmt::format("edge ({}, {})", e.a, e.b), 0.5 * (P(e.a) + P(e.b)));
        }
        for (const Fa& f : all_faces()) {
            if (tie(perm_face(f.v[0], f.v[1], f.v[2])))
                at(fmt::format("face ({}, {}, {})", f.v[0], f.v[1], f.v[2]),
                   (P(f.v[0]) + P(f.v[1]) + P(f.v[2])) / 3.);
        }
        for (const size_t tid : all_tids()) {
            if (!tie(perm_tet(tid))) continue;
            const auto vs = oriented_tet_vids(tid);
            at(fmt::format("tet {}", tid), (P(vs[0]) + P(vs[1]) + P(vs[2]) + P(vs[3])) / 4.);
        }
        return std::make_pair(n, example);
    };
    // Topology of a set of simplices that need not be closed: its order complex, (components,
    // Euler characteristic), as 2D's. 2D counts the chains of length 1 to 3 by hand; with tets
    // the chains reach length 4, so chi = sum over the set of g(s), g(s) = 1 - sum of g over the
    // proper faces of s in the set (the alternating count of the chains ending at s). In 3D chi
    // and the components do not tell a tunnel from a cavity (as the loop's own topology log).
    const auto topology = [&](const std::function<bool(int)>& member) {
        std::map<std::vector<size_t>, size_t> node;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (member(m_vertex_extra[v].label)) node.emplace(std::vector<size_t>{v}, node.size());
        }
        for (const Ed& e : all_edges()) {
            if (member(m_edge_attribute[e.eid].label))
                node.emplace(std::vector<size_t>{e.a, e.b}, node.size());
        }
        for (const Fa& f : all_faces()) {
            if (member(m_face_extra[f.fid].label))
                node.emplace(std::vector<size_t>{f.v[0], f.v[1], f.v[2]}, node.size());
        }
        for (const size_t tid : all_tids()) {
            if (member(m_tet_attribute[tid].label)) {
                const auto vs = sorted_tet(tid);
                node.emplace(std::vector<size_t>{vs[0], vs[1], vs[2], vs[3]}, node.size());
            }
        }
        std::vector<size_t> parent(node.size());
        std::iota(parent.begin(), parent.end(), 0);
        const std::function<size_t(size_t)> find = [&](size_t i) {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        };
        std::vector<int64_t> g(node.size(), 0);
        int64_t chi = 0;
        // by dimension, so that every proper face's g is known
        for (size_t d = 1; d <= 4; ++d) {
            for (const auto& [s, i] : node) {
                if (s.size() != d) continue;
                int64_t gi = 1;
                for (unsigned mask = 1; mask + 1 < (1u << d); ++mask) {
                    std::vector<size_t> u;
                    for (size_t a = 0; a < d; ++a) {
                        if (mask & (1u << a)) u.push_back(s[a]);
                    }
                    const auto it = node.find(u);
                    if (it == node.end()) continue;
                    gi -= g[it->second];
                    parent[find(i)] = find(it->second);
                }
                g[i] = gi;
                chi += gi;
            }
        }
        std::set<size_t> roots;
        for (size_t i = 0; i < node.size(); ++i) roots.insert(find(i));
        return std::make_pair(roots.size(), chi);
    };
    const auto topo_str = [&]() {
        const auto o = topology([](const int l) { return l != 0; });
        const auto i = topology([](const int l) { return l == 1; });
        return fmt::format(
            "O ({}, {}), I ({}, {}){}",
            o.first,
            o.second,
            i.first,
            i.second,
            o == i ? "" : " DIFFERENT");
    };
    const auto counts_str = [&]() {
        size_t nv = 0, ne = 0, nf = 0, nt = 0;
        for (const Tuple& t : get_vertices()) nv += inO_v(t.vid(*this));
        for (const Ed& e : all_edges()) ne += m_edge_attribute[e.eid].label != 0;
        for (const Fa& f : all_faces()) nf += m_face_extra[f.fid].label != 0;
        for (const size_t tid : all_tids()) nt += inO_t(tid);
        return fmt::format("O holds {} vertices, {} edges, {} faces, {} tets", nv, ne, nf, nt);
    };

    // DEBUG_output: frames as small .vtu files of our own, as 2D's. 3D writes fewer simplices: a
    // round's frame holds O's tets and the simplices of O on no tet of O; the start and end
    // frames every tet, and the faces, edges and vertices that are forbidden or of O on no tet of
    // O (2D writes every simplex there; in 3D the faces and edges alone are ~3x the tets).
    // Point data f; cell data band (the label), forbidden, dim.
    std::vector<std::string> band_frames;
    const auto write_cells = [&](const std::string& path,
                                 const std::vector<
                                     std::pair<std::vector<size_t>, std::array<int, 3>>>& cells) {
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
        o << "</DataArray></PointData>\n<Points><DataArray type=\"Float64\" "
             "NumberOfComponents=\"3\" format=\"ascii\">\n";
        for (const size_t v : vids)
            o << fmt::format("{:.17g} {:.17g} {:.17g}\n", P(v)[0], P(v)[1], P(v)[2]);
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
        const std::array<int, 5> vtk = {{0, 1, 3, 5, 10}};
        for (const auto& [vs, d] : cells) o << vtk[vs.size()] << "\n";
        o << "</DataArray>\n</Cells>\n<CellData Scalars=\"band\">\n";
        const std::array<const char*, 3> names = {{"band", "forbidden", "dim"}};
        for (int k = 0; k < 3; ++k) {
            o << fmt::format("<DataArray type=\"Int32\" Name=\"{}\" format=\"ascii\">\n", names[k]);
            for (const auto& [vs, d] : cells) o << d[k] << "\n";
            o << "</DataArray>\n";
        }
        o << "</CellData>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
    };
    const auto frame = [&](const std::string& path, const bool whole) {
        std::vector<std::pair<std::vector<size_t>, std::array<int, 3>>> cells;
        std::set<std::vector<size_t>> on_O_tet; // the faces, edges and vertices of O's tets
        for (const size_t tid : all_tids()) {
            const int l = m_tet_attribute[tid].label;
            const auto vs = sorted_tet(tid);
            if (l != 0) {
                for (unsigned mask = 1; mask + 1 < 16u; ++mask) {
                    std::vector<size_t> u;
                    for (size_t a = 0; a < 4; ++a) {
                        if (mask & (1u << a)) u.push_back(vs[a]);
                    }
                    on_O_tet.insert(u);
                }
            }
            if (whole || l != 0)
                cells.push_back({{vs[0], vs[1], vs[2], vs[3]}, {{l, allowed_tet(tid) ? 0 : 1, 3}}});
        }
        const auto keep = [&](const std::vector<size_t>& s, const int l, const bool allowed) {
            if (l != 0) return !on_O_tet.count(s);
            return whole && !allowed;
        };
        for (const Fa& f : all_faces()) {
            const int l = m_face_extra[f.fid].label;
            const std::vector<size_t> s{f.v[0], f.v[1], f.v[2]};
            const bool a = allowed_face(f.v[0], f.v[1], f.v[2]);
            if (keep(s, l, a)) cells.push_back({s, {{l, a ? 0 : 1, 2}}});
        }
        for (const Ed& e : all_edges()) {
            const int l = m_edge_attribute[e.eid].label;
            const std::vector<size_t> s{e.a, e.b};
            const bool a = allowed_edge(e.a, e.b);
            if (keep(s, l, a)) cells.push_back({s, {{l, a ? 0 : 1, 1}}});
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            const int l = m_vertex_extra[v].label;
            const bool a = allowed_vertex(v);
            if (keep({v}, l, a)) cells.push_back({{v}, {{l, a ? 0 : 1, 0}}});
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

    // ---- start: O = I (labels 1, as the construction left them). As 2D's.
    for (const Tuple& t : get_vertices()) {
        int& l = m_vertex_extra[t.vid(*this)].label;
        if (l != 0) l = 1;
    }
    for (const Ed& e : all_edges()) {
        int& l = m_edge_attribute[e.eid].label;
        if (l != 0) l = 1;
    }
    for (const Fa& f : all_faces()) {
        int& l = m_face_extra[f.fid].label;
        if (l != 0) l = 1;
    }
    for (const size_t tid : all_tids()) {
        int& l = m_tet_attribute[tid].label;
        if (l != 0) l = 1;
    }
    logger().info(
        "\t[grow] start (3D, 12-12): delta {:.6g}, tol {:.3g}, l {:.4g} "
        "(sphere_trace_target_rel_tol "
        "x delta; no split of the loop's or a take's within l / 2 of a vertex), max_rounds {}, ids "
        "descending {}; {}; topology {}; before the embedding: class disagreements {}, simplices "
        "of O outside D {}",
        delta,
        tol,
        l_min,
        m_offset_params.max_rounds,
        m_offset_params.t_ops_grow_ids_descending,
        counts_str(),
        topo_str(),
        class_disagreements(),
        O_outside_D());
    const std::pair<size_t, std::string> ties_start = ties();
    if (frames) frame(out + "_grow_mesh_start.vtu", true);
    {
        const NotFull d0 = not_full(setD), dp0 = not_full(setDp), o0 = not_full(setO);
        note_repair(repair(0)); // the whole mesh first (every simplex counts as new)
        const size_t o = embed_all();
        const NotFull d1 = not_full(setD), dp1 = not_full(setDp), o1 = not_full(setO);
        logger().info(
            "\t[grow] initial embedding: not full before (edges + faces + tets) D {}+{}+{}, D' "
            "{}+{}+{}, O {}+{}+{}; class repair splits D {}, D' {} in {} passes; notch splits {} "
            "(refused, closer than l / 2 to a vertex: edges {}, faces {}, tets {}); not full "
            "after D {}, D' {}, O {}; class disagreements {}, simplices of O outside D {}; {}",
            d0.edges,
            d0.faces,
            d0.tets,
            dp0.edges,
            dp0.faces,
            dp0.tets,
            o0.edges,
            o0.faces,
            o0.tets,
            repair_splits_d,
            repair_splits_dp,
            passes_run,
            o,
            notch_refused_e,
            notch_refused_f,
            notch_refused_t,
            d1.total(),
            dp1.total(),
            o1.total(),
            class_disagreements(),
            O_outside_D(),
            counts_str());
    }
    band_frame(0);

    // ---- rounds. As 2D's.
    const int max_rounds = m_offset_params.max_rounds;
    bool converged = false;
    int round = 0;
    // EXPERIMENTAL_t_ops_grow_no_refusals: every tet positively oriented, in its double positions
    // and in its exact ones, checked after every batch at the vertices made since the last check
    // (every tet at the first). As 2D's.
    bool stopped = false;
    size_t oriented_from = 0;
    const auto positively_oriented = [&](const int r, const size_t b) {
        std::set<size_t> tids;
        for (size_t v = oriented_from; v < vert_capacity(); ++v) {
            if (!tuple_from_vertex(v).is_valid(*this)) continue; // a removed slot
            for (const size_t tid : get_one_ring_tids_for_vertex(v)) tids.insert(tid);
        }
        oriented_from = vert_capacity();
        size_t nf = 0, nx = 0, ex = size_t(-1);
        for (const size_t tid : tids) {
            const Tuple t = tuple_from_tet(tid);
            const bool f = is_inverted_f(t), x = is_inverted(t);
            nf += f;
            nx += x;
            if ((f || x) && ex == size_t(-1)) ex = tid;
        }
        if (nf + nx == 0) return true;
        const auto vs = oriented_tet_vids(ex);
        logger().error(
            "\t[grow] round {} batch {}: tets not positively oriented: {} in double positions, {} "
            "in exact positions (e.g. tet {}: vertices {}, {}, {}, {}); the run stops",
            r,
            b,
            nf,
            nx,
            ex,
            vs[0],
            vs[1],
            vs[2],
            vs[3]);
        return false;
    };
    size_t sc_topology_changes = 0, sc_outside_D = 0;
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0, cuts = 0, cuts_refused = 0, gray = 0,
               gray_refused = 0, outside_D = 0, n_left = 0, n_left_cands = 0;
        // EXPERIMENTAL_t_ops_grow_no_refusals: the most notches of O, defects of D and of D' in
        // one take's closed star at the take's start (expected 0). As 2D's.
        std::array<size_t, 3> pre_max{{0, 0, 0}};
    };
    std::array<size_t, 3> pre_max_run{{0, 0, 0}};
    size_t pre_lines = 0;
    // Fullness in s's closed star (its tets, with their faces and edges): the simplices whose
    // vertices are all in S but which are not in S. Read only with
    // EXPERIMENTAL_t_ops_grow_no_refusals (see NotFull: a star holds ~24 tets).
    const auto not_full_at = [&](const SetDef& S, const size_t s) {
        std::set<std::array<size_t, 2>> es;
        std::set<std::array<size_t, 3>> fs;
        const std::vector<size_t> tids = get_one_ring_tids_for_vertex(s);
        for (const size_t tid : tids) {
            for (const auto& f : faces_of(sorted_tet(tid))) {
                fs.insert(f);
                for (const auto& e : edges_of(f)) es.insert(e);
            }
        }
        size_t n = 0;
        for (const auto& e : es) n += S.v(e[0]) && S.v(e[1]) && !S.e(e[0], e[1]);
        for (const auto& f : fs) n += S.v(f[0]) && S.v(f[1]) && S.v(f[2]) && !S.f(f[0], f[1], f[2]);
        for (const size_t tid : tids) {
            const auto vs = sorted_tet(tid);
            n += S.v(vs[0]) && S.v(vs[1]) && S.v(vs[2]) && S.v(vs[3]) && !S.t(tid);
        }
        return n;
    };
    // The distance take at s. As 2D's; St(s) holds tets, and a candidate contains no notch among
    // its edges and faces.
    // LOG-ONLY (12-12, WMTK_GROW_LOG_NOTCH, as 2D's): the vertex each take claimed, and after each
    // batch's takes the first notches (edges outside O with both ends in O) not seen before, with
    // the takes that claimed their ends: what makes a notch with nothing forbidden.
    const bool log_notch = std::getenv("WMTK_GROW_LOG_NOTCH") != nullptr;
    std::map<size_t, size_t> claimer;
    std::set<std::array<size_t, 2>> notch_seen;
    size_t notch_lines = 0;
    const auto trace_notches = [&](const int r, const size_t b) {
        if (notch_lines >= 40) return;
        for (const Ed& e : all_edges()) {
            if (!inO_v(e.a) || !inO_v(e.b) || m_edge_attribute[e.eid].label != 0) continue;
            if (!notch_seen.insert(std::array<size_t, 2>{{e.a, e.b}}).second || notch_lines >= 40)
                continue;
            ++notch_lines;
            const auto by = [&](const size_t u, const size_t w) {
                const auto it = claimer.find(u);
                if (it == claimer.end()) return std::string("I");
                const std::vector<size_t> lk = link(it->second);
                return fmt::format(
                    "take at {} (f {:.4g}; the other end {} its link{})",
                    it->second,
                    dist(it->second),
                    std::binary_search(lk.begin(), lk.end(), w) ? "in" : "NOT in",
                    it->second == w ? ", is it" : "");
            };
            logger().info(
                "\t[grow] round {} batch {}: notch ({}, {}), f {:.4g}, {:.4g}, length {:.4g}; {} "
                "claimed by {}; {} claimed by {}",
                r,
                b,
                e.a,
                e.b,
                dist(e.a),
                dist(e.b),
                (P(e.a) - P(e.b)).norm(),
                e.a,
                by(e.a, e.b),
                e.b,
                by(e.b, e.a));
        }
    };
    const auto take = [&](const size_t s, TakeStats& st) {
        const auto ok_edge = [&](const size_t a, const size_t b) { return allowed_edge(a, b); };
        if (no_refusals) {
            const std::array<size_t, 3> pre{
                {not_full_at(setO, s), not_full_at(setD, s), not_full_at(setDp, s)}};
            for (size_t j = 0; j < 3; ++j) st.pre_max[j] = std::max(st.pre_max[j], pre[j]);
            if (pre[0] + pre[1] + pre[2] > 0 && pre_lines < 20) {
                ++pre_lines;
                logger().warn(
                    "\t[grow] precondition fails at the start of the take at {}: notches of O {}, "
                    "defects of D {}, of D' {} in its closed star (expected 0; at most 20 lines)",
                    s,
                    pre[0],
                    pre[1],
                    pre[2]);
            }
        }
        const size_t from = vert_capacity();
        // 12-12 rule 4c, the metric cut, refused under H-sep. As 2D's.
        if (within(s)) {
            for (const size_t x : link(s)) {
                if (inO_e(s, x) || !ok_edge(s, x) || within(x)) continue;
                Vector3d p;
                size_t steps = 0;
                Rational fraction;
                if (!sphere_trace_on_edge(dist_at, delta, P(s), P(x), p, steps, fraction)) continue;
                if (!(fraction > Rational(0)) || !(fraction < Rational(1))) continue;
                if (too_close(p)) {
                    ++st.cuts_refused;
                    continue;
                }
                split_from(s, x, fraction);
                ++st.cuts;
            }
        }
        // 12-12 rule 4b, the gray-edge split, refused under H-sep. As 2D's.
        for (const size_t x : link(s)) {
            if (allowed_vertex(x) || !ok_edge(s, x)) continue;
            const Vector3d mid = 0.5 * (P(s) + P(x));
            if (dist_at(mid) > delta + tol) continue;
            if (too_close(mid)) {
                ++st.gray_refused;
                continue;
            }
            split_from(s, x, Rational(0.5));
            ++st.gray;
        }
        // The class repair of what the splits made, before the claims read the classes.
        note_repair(repair(from));
        // Without EXPERIMENT A (below), the candidates: the simplices of St(s) in D, in no band,
        // with every vertex within delta, and with no notch of O among their faces (the simplex
        // itself included); claimed all at once, each with its faces not in O. As 2D's.
        const auto ok_vertex = [&](const size_t u) { return allowed_vertex(u) && within(u); };
        const auto notch_e = [&](const size_t a, const size_t b) {
            return inO_v(a) && inO_v(b) && !inO_e(a, b);
        };
        const auto notch_f = [&](const std::array<size_t, 3>& f) {
            return inO_v(f[0]) && inO_v(f[1]) && inO_v(f[2]) && !inO_f(f[0], f[1], f[2]);
        };
        std::set<std::vector<size_t>> C;
        const auto bring = [&](const std::vector<size_t>& t) {
            // t and its faces not in O
            const size_t d = t.size();
            for (unsigned mask = 1; mask < (1u << d); ++mask) {
                std::vector<size_t> u;
                for (size_t a = 0; a < d; ++a) {
                    if (mask & (1u << a)) u.push_back(t[a]);
                }
                const bool in = u.size() == 1   ? inO_v(u[0])
                                : u.size() == 2 ? inO_e(u[0], u[1])
                                : u.size() == 3 ? inO_f(u[0], u[1], u[2])
                                                : inO_t(tid_of(u));
                if (!in) C.insert(u);
            }
        };
        if (m_offset_params.t_ops_grow_claim_joinable) {
            // EXPERIMENT A (12-12, Uday): the join test (3D's form, at joins above) in place of
            // the refusal of a simplex containing a notch. The candidates: the simplices of St(s)
            // in D, in no band, with every vertex within delta (a notch now among them); passes
            // over them in their order (edges, then triangles, then tets), each claiming every
            // candidate that passes the join test against O and the claims so far, with its faces
            // not in O, until a pass claims nothing. As 2D's, one dimension up.
            std::vector<std::vector<size_t>> cand;
            if (within(s)) {
                for (const size_t x : link(s)) {
                    if (!inO_e(s, x) && ok_vertex(x))
                        cand.push_back({std::min(s, x), std::max(s, x)});
                }
                const std::vector<size_t> tids = get_one_ring_tids_for_vertex(s);
                std::set<std::vector<size_t>> tris, tets;
                for (const size_t tid : tids) {
                    const auto vs = sorted_tet(tid);
                    bool ok = !inO_t(tid);
                    for (const size_t u : vs) ok = ok && ok_vertex(u);
                    if (ok) tets.insert({vs[0], vs[1], vs[2], vs[3]});
                    for (const auto& f : faces_of(vs)) {
                        if (f[0] != s && f[1] != s && f[2] != s) continue;
                        bool okf = !inO_f(f[0], f[1], f[2]);
                        for (const size_t u : f) okf = okf && ok_vertex(u);
                        if (okf) tris.insert({f[0], f[1], f[2]});
                    }
                }
                cand.insert(cand.end(), tris.begin(), tris.end());
                cand.insert(cand.end(), tets.begin(), tets.end());
            }
            for (bool progress = true; progress;) {
                progress = false;
                for (const auto& sigma : cand) {
                    if (C.count(sigma) || !joins(sigma, C)) continue;
                    bring(sigma);
                    progress = true;
                }
            }
            size_t left = 0;
            for (const auto& sigma : cand) left += C.count(sigma) == 0;
            if (left > 0) {
                ++st.n_left;
                st.n_left_cands += left;
            }
        } else if (within(s)) {
            for (const size_t x : link(s)) {
                if (inO_e(s, x) || inO_v(x) || !ok_vertex(x)) continue;
                bring({std::min(s, x), std::max(s, x)});
            }
            const std::vector<size_t> tids = get_one_ring_tids_for_vertex(s);
            std::set<std::array<size_t, 3>> star_faces;
            for (const size_t tid : tids) {
                for (const auto& f : faces_of(sorted_tet(tid))) {
                    if (f[0] == s || f[1] == s || f[2] == s) star_faces.insert(f);
                }
            }
            for (const auto& f : star_faces) {
                if (inO_f(f[0], f[1], f[2]) || (inO_v(f[0]) && inO_v(f[1]) && inO_v(f[2])))
                    continue;
                bool ok = true;
                for (const size_t u : f) ok = ok && ok_vertex(u);
                for (const auto& e : edges_of(f)) ok = ok && !notch_e(e[0], e[1]);
                if (ok) bring({f[0], f[1], f[2]});
            }
            for (const size_t tid : tids) {
                if (inO_t(tid)) continue;
                const auto vs = sorted_tet(tid);
                bool ok = !(inO_v(vs[0]) && inO_v(vs[1]) && inO_v(vs[2]) && inO_v(vs[3]));
                for (const size_t u : vs) ok = ok && ok_vertex(u);
                for (const auto& f : faces_of(vs)) {
                    ok = ok && !notch_f(f);
                    for (const auto& e : edges_of(f)) ok = ok && !notch_e(e[0], e[1]);
                }
                if (ok) bring({vs[0], vs[1], vs[2], vs[3]});
            }
        }
        if (C.empty()) {
            ++st.n_nothing;
            return;
        }
        for (const auto& t : C) {
            bool inD = true;
            for (const size_t u : t) inD = inD && allowed_vertex(u);
            if (t.size() == 2) inD = inD && ok_edge(t[0], t[1]);
            if (t.size() == 3) inD = inD && allowed_face(t[0], t[1], t[2]);
            if (t.size() == 4) inD = inD && allowed_tet(tid_of(t));
            if (!inD) ++st.outside_D;
            if (t.size() == 1) {
                m_vertex_extra[t[0]].label = 2;
                claimer[t[0]] = s;
            } else if (t.size() == 2) {
                m_edge_attribute[eid_of(t[0], t[1])].label = 2;
            } else if (t.size() == 3) {
                m_face_extra[fid_of(t[0], t[1], t[2])].label = 2;
            } else {
                m_tet_attribute[tid_of(t)].label = 2;
            }
        }
        ++st.n_claimed;
        st.simplices += C.size();
    };
    for (round = 1; round <= max_rounds; ++round) {
        const double t_round = elapsed();
        // The front at the round's start: the vertices of O whose star holds a tet or an edge
        // not in O (2D: a face or an edge), in the order (f, vertex id).
        struct FrontV
        {
            double f;
            size_t v;
        };
        std::vector<FrontV> Fr;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!inO_v(v)) continue;
            bool front = false;
            for (const size_t tid : get_one_ring_tids_for_vertex(v)) front = front || !inO_t(tid);
            for (const size_t u : link(v)) front = front || !inO_e(v, u);
            if (front) Fr.push_back({dist(v), v});
        }
        std::sort(Fr.begin(), Fr.end(), [&](const FrontV& p, const FrontV& q) {
            if (p.f != q.f) return p.f < q.f;
            return m_offset_params.t_ops_grow_ids_descending ? p.v > q.v : p.v < q.v;
        });
        size_t batches = 0;
        TakeStats st;
        passes_round = 0;
        const size_t repairs0 = repairs, rd0 = repair_splits_d, rdp0 = repair_splits_dp;
        size_t notch_splits = 0;
        notch_split_e = notch_split_f = notch_split_t = 0;
        std::vector<size_t> remaining;
        for (const FrontV& x : Fr) remaining.push_back(x.v);
        while (!remaining.empty()) {
            // A batch: the takes in order while each one's closed star meets no closed star
            // already in the batch. As 2D's.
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
            if (log_notch) trace_notches(round, batches);
            notch_splits += embed_all();
            remaining = next;
            if (no_refusals && !positively_oriented(round, batches)) {
                stopped = true;
                break;
            }
        }
        const NotFull nd = not_full(setD), ndp = not_full(setDp), no = not_full(setO);
        const std::string topo = topo_str();
        const bool changed = topo.find("DIFFERENT") != std::string::npos;
        sc_topology_changes += changed;
        sc_outside_D += st.outside_D;
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} "
            "simplices), {} nothing to take; topology (components, Euler characteristic) {}; {}; "
            "round {:.3f} s, total {:.3f} s",
            round,
            Fr.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            topo,
            counts_str(),
            elapsed() - t_round,
            elapsed());
        logger().info(
            "\t[grow] round {} (12-12): notch splits {} (edges {}, faces {}, tets {}), refused at "
            "the "
            "last embedding: edges {}, faces {}, tets {}; gray splits {}, refused {}; metric cuts "
            "{}, refused {}; class "
            "repairs {} (splits D {}, D' {}; most passes {}, in the run {}); not full after the "
            "round D {}, D' {}, O {}; checks (expected 0): O against I {} (rounds changed so far "
            "{}), class disagreements {}, claimed simplices outside D {} (so far {}), simplices of "
            "O outside D {}",
            round,
            notch_splits,
            notch_split_e,
            notch_split_f,
            notch_split_t,
            notch_refused_e,
            notch_refused_f,
            notch_refused_t,
            st.gray,
            st.gray_refused,
            st.cuts,
            st.cuts_refused,
            repairs - repairs0,
            repair_splits_d - rd0,
            repair_splits_dp - rdp0,
            passes_round,
            passes_run,
            nd.total(),
            ndp.total(),
            no.total(),
            changed ? "DIFFERENT" : "same",
            sc_topology_changes,
            class_disagreements(),
            st.outside_D,
            sc_outside_D,
            O_outside_D());
        if (m_offset_params.t_ops_grow_claim_joinable) {
            logger().info(
                "\t[grow] round {} (12-12 experiment A{}): takes with leftover candidates {} ({} "
                "candidates); notches kept for a claim at the last embedding: edges {}, faces {}",
                round,
                exp_b ? "+B" : "",
                st.n_left,
                st.n_left_cands,
                notch_kept_e,
                notch_kept_f);
        }
        if (no_refusals) {
            for (size_t j = 0; j < 3; ++j) pre_max_run[j] = std::max(pre_max_run[j], st.pre_max[j]);
            logger().info(
                "\t[grow] round {} (12-12 no refusals): precondition at the takes' starts "
                "(expected 0), the most in one take's closed star: notches of O {}, defects of D "
                "{}, of D' {}; tets not positively oriented after the batches: {}",
                round,
                st.pre_max[0],
                st.pre_max[1],
                st.pre_max[2],
                stopped ? "SOME (see above)" : "none");
        }
        band_frame(round);
        if (stopped) break;
        if (st.n_claimed == 0) {
            converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : stopped ? "STOPPED (a tet not positively oriented)"
                  : "NOT CONVERGED (round cap max_rounds)",
        converged || stopped ? round : max_rounds,
        elapsed());
    logger().info(
        "\t[grow] 12-12 class repairs that split {}, most passes {} (proven <= 4 in 3D), splits D "
        "{}, D' {}",
        repairs,
        passes_run,
        repair_splits_d,
        repair_splits_dp);
    if (no_refusals) {
        logger().info(
            "\t[grow] 12-12 no refusals: precondition at the takes' starts over the run (expected "
            "0), the most in one take's closed star: notches of O {}, defects of D {}, of D' {}",
            pre_max_run[0],
            pre_max_run[1],
            pre_max_run[2]);
    }
    const auto ties_end = ties();
    if (ties_start.first + ties_end.first > 0) {
        logger().warn(
            "\t[grow] tags tie (tagged objects of the same lowest dimension disagree; forbidden "
            "wins) on {} simplices at the start (e.g. {}) and {} at the end (e.g. {})",
            ties_start.first,
            ties_start.second,
            ties_end.first,
            ties_end.second);
    }
    if (frames) frame(out + "_grow_mesh_end.vtu", true);

    // The output: O's tets carry the entry's output tags (the loop's add_band()); O's faces,
    // edges and vertices without a tet are in the frames only. As 2D's with tets for faces.
    for (const size_t tid : all_tids()) {
        if (m_tet_attribute[tid].label != 2) continue;
        CellTag t = m_tet_attribute[tid].tag;
        t.insert(out_ids.begin(), out_ids.end());
        if (has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_tet_attribute[tid].tag = t;
    }
    m_edge_split_mode = EdgeSplitMode::Midpoint;
    consolidate_mesh();
}

} // namespace wmtk::components::topological_offset
