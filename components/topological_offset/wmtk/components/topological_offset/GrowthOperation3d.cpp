#include "Growth3d.hpp"

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numeric>
#include <tuple>

namespace wmtk::components::topological_offset {

bool Growth3d::positively_oriented(const int r, const size_t b)
{
    std::set<size_t> tids;
    for (size_t v = m_oriented_from; v < m_mesh.vert_capacity(); ++v) {
        if (!m_mesh.tuple_from_vertex(v).is_valid(m_mesh)) continue;
        for (const size_t tid : m_mesh.get_one_ring_tids_for_vertex(v)) tids.insert(tid);
    }
    m_oriented_from = m_mesh.vert_capacity();
    size_t nx = 0, ex = size_t(-1);
    for (const size_t tid : tids) {
        if (!m_mesh.is_inverted(m_mesh.tuple_from_tet(tid))) continue;
        if (nx++ == 0) ex = tid;
    }
    if (nx == 0) return true;
    const T4 vs = m_mesh.oriented_tet_vids(ex);
    logger().error(
        "\t[grow] round {} batch {}: tets not positively oriented: {} (e.g. tet {}: vertices "
        "{}, "
        "{}, {}, {}); the run stops",
        r,
        b,
        nx,
        ex,
        vs[0],
        vs[1],
        vs[2],
        vs[3]);
    return false;
}

bool Growth3d::take(
    const size_t s,
    TakeStats& st,
    const TakeMode mode,
    std::vector<size_t>& claimed_vs)
{
    const auto within = [&](const size_t v) { return !beyond(v); };
    // The permission for this operation: a simplex is forbidden if its tags forbid it, or if O may
    // not touch itself and the simplex is in O but not in Cl St_O(s). A link simplex r is in
    // Cl St_O(s) iff s * r is in O (a link edge through the face (s, a, b), a link face through the
    // tet (s, a, b, c)). Read only on Cl St(s).
    const bool self = m_self_touch;
    const auto has_s_t = [&](const size_t tid) {
        const T4 vs = m_mesh.oriented_tet_vids(tid);
        return std::find(vs.begin(), vs.end(), s) != vs.end();
    };
    const auto has_s = [&](const auto& vs) {
        return std::find(vs.begin(), vs.end(), s) != vs.end();
    };
    const auto inX_v = [&](const size_t v) { return inO_v(v); };
    const auto inX_e = [&](const size_t a, const size_t b) { return inO_e(a, b); };
    const auto inX_f = [&](const F3& f) { return inO_f(f); };
    const auto inX_t = [&](const size_t tid) { return inO_t(tid); };
    const auto clst_o_v = [&](const size_t v) { return v == s || inX_e(s, v); };
    const auto clst_o_e = [&](const size_t a, const size_t b) {
        if (a == s || b == s) return inX_e(a, b);
        return inX_f({{s, a, b}});
    };
    const auto clst_o_f = [&](const F3& f) {
        if (has_s(f)) return inX_f(f);
        return inX_t(tid_of({{s, f[0], f[1], f[2]}}));
    };
    const auto forb_v = [&](const size_t v) {
        return (!allowed_vertex(v)) || (!self && inX_v(v) && !clst_o_v(v));
    };
    const auto forb_e = [&](const size_t a, const size_t b) {
        return (!allowed_edge(a, b)) || (!self && inX_e(a, b) && !clst_o_e(a, b));
    };
    const auto forb_f = [&](const F3& f) {
        return (!allowed_face(f)) || (!self && inX_f(f) && !clst_o_f(f));
    };
    const auto forb_t = [&](const size_t tid) {
        return !allowed_tet(tid) || (!self && inO_t(tid) && !has_s_t(tid));
    };
    // D(s): the largest subcomplex of allowed simplices.
    const auto ds_e = [&](const size_t a, const size_t b) {
        return !forb_e(a, b) && !forb_v(a) && !forb_v(b);
    };
    const auto ds_f = [&](const F3& f) {
        if (forb_f(f)) return false;
        for (const auto& [a, b] : edges_of_face(f)) {
            if (!ds_e(a, b)) return false;
        }
        return true;
    };
    const auto ds_t = [&](const size_t tid) {
        if (forb_t(tid)) return false;
        for (const F3& f : faces_of(sorted_tet(tid))) {
            if (!ds_f(f)) return false;
        }
        return true;
    };
    // The pre-condition at s: every allowed simplex of St(s) has all its faces allowed; with the
    // guard l > 0, every breaking simplex of St(s) is smaller than l (a d-simplex's size: its
    // inscribed ball's diameter; a lower one is smaller when every d-simplex at it is). A breaking
    // simplex is through s if a forbidden face of it contains s. It serves the operation, the gap
    // cut and the exit test.
    struct Breaking
    {
        size_t n = 0; // the breaking simplices of St(s) not smaller than l
        // The gap cut splits edges, each once, at its midpoint: for a simplex of B through s,
        // every edge (s, w); for any other simplex of B, the edges (s, w) with w a vertex of a
        // forbidden face of it; and every edge of a simplex of B that does not contain s, is not
        // forbidden, and has a forbidden end. Here: the w, and the edges off s.
        std::set<size_t> ws;
        std::set<E2> opp;
    };
    const auto breaking = [&]() {
        // With W's level set, the tags of a simplex of an allowed tet count only where none of its
        // vertices is beyond (a contact the tags allow): any other is never claimed, and only O
        // itself can break the pre-condition there.
        const auto tags = [&](const auto& vs) {
            if (!m_has_w) return true;
            if (std::any_of(vs.begin(), vs.end(), [this](const size_t v) { return beyond(v); }))
                return false;
            for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(vs[0])) {
                if (!allowed_tet(t)) continue;
                const T4 q = sorted_tet(t);
                if (std::all_of(vs.begin(), vs.end(), [&](const size_t v) {
                        return std::find(q.begin(), q.end(), v) != q.end();
                    }))
                    return true;
            }
            return false;
        };
        const auto brk_v = [&](const size_t v) {
            return forb_v(v) &&
                   ((!self && inX_v(v) && !clst_o_v(v)) || tags(std::array<size_t, 1>{{v}}));
        };
        const auto brk_e = [&](const size_t a, const size_t b) {
            return forb_e(a, b) && ((!self && inX_e(a, b) && !clst_o_e(a, b)) || tags(E2{{a, b}}));
        };
        const auto brk_f = [&](const F3& f) {
            return forb_f(f) && ((!self && inX_f(f) && !clst_o_f(f)) || tags(f));
        };
        Breaking br;
        // Whether a simplex of Cl St(s) is forbidden is answered once per call, kept by its
        // place in the link of s: a link vertex v and the edge (s, v) in link_vertices, a link edge
        // and the face it spans with s in link_edges, a link face and the tet it spans with s in
        // link_faces. Why: each link edge is in two tets, each edge (s, v) in about five.
        std::vector<size_t> link_vertices;
        std::vector<E2> link_edges;
        std::vector<std::pair<F3, size_t>> link_faces; // with the tet
        for (const size_t t : tids_at(s)) {
            F3 f;
            size_t j = 0;
            for (const size_t v : sorted_tet(t)) {
                if (v != s) f[j++] = v;
            }
            link_faces.push_back({f, t});
            link_edges.push_back(E2{{f[0], f[1]}});
            link_edges.push_back(E2{{f[0], f[2]}});
            link_edges.push_back(E2{{f[1], f[2]}});
            link_vertices.insert(link_vertices.end(), f.begin(), f.end());
        }
        std::sort(link_vertices.begin(), link_vertices.end());
        link_vertices.erase(
            std::unique(link_vertices.begin(), link_vertices.end()),
            link_vertices.end());
        std::sort(link_edges.begin(), link_edges.end());
        link_edges.erase(std::unique(link_edges.begin(), link_edges.end()), link_edges.end());
        const auto at_v = [&](const size_t v) {
            return size_t(
                std::lower_bound(link_vertices.begin(), link_vertices.end(), v) -
                link_vertices.begin());
        };
        const auto at_e = [&](const E2& e) {
            return size_t(
                std::lower_bound(link_edges.begin(), link_edges.end(), e) - link_edges.begin());
        };
        const bool forb_s = brk_v(s);
        std::vector<char> f_v(link_vertices.size()), f_sv(link_vertices.size());
        for (size_t i = 0; i < link_vertices.size(); ++i) {
            f_v[i] = brk_v(link_vertices[i]);
            f_sv[i] = brk_e(s, link_vertices[i]);
        }
        std::vector<char> f_e(link_edges.size()), f_se(link_edges.size());
        for (size_t i = 0; i < link_edges.size(); ++i) {
            f_e[i] = brk_e(link_edges[i][0], link_edges[i][1]);
            f_se[i] = brk_f(fkey({{s, link_edges[i][0], link_edges[i][1]}}));
        }
        std::vector<signed char> f_large(
            link_faces.size(),
            -1); // whether the tet is, read when needed
        const auto large_i = [&](const size_t i) {
            if (f_large[i] < 0) f_large[i] = large(link_faces[i].second);
            return f_large[i] != 0;
        };
        // Whether a tet at the simplex (s, x) or (s, x, y) is large.
        const auto large_at = [&](const size_t x, const size_t y) {
            for (size_t i = 0; i < link_faces.size(); ++i) {
                const F3& f = link_faces[i].first;
                if (std::find(f.begin(), f.end(), x) != f.end() &&
                    std::find(f.begin(), f.end(), y) != f.end() && large_i(i))
                    return true;
            }
            return false;
        };
        for (size_t i = 0; i < link_vertices.size(); ++i) { // the edges (s, x)
            if (!(forb_s || f_v[i]) || f_sv[i] || !large_at(link_vertices[i], link_vertices[i]))
                continue;
            ++br.n;
            br.ws.insert(link_vertices[i]);
        }
        for (size_t i = 0; i < link_edges.size(); ++i) { // the faces (s, x, y)
            if (f_se[i]) continue;
            const auto [x, y] = link_edges[i];
            const size_t ix = at_v(x), iy = at_v(y);
            const bool through = forb_s || f_sv[ix] || f_sv[iy];
            if (!(through || f_v[ix] || f_v[iy] || f_e[i]) || !large_at(x, y)) continue;
            ++br.n;
            if (through || f_v[ix] || f_e[i]) br.ws.insert(x);
            if (through || f_v[iy] || f_e[i]) br.ws.insert(y);
            if (!f_e[i] && (f_v[ix] || f_v[iy])) br.opp.insert(link_edges[i]);
        }
        for (size_t i = 0; i < link_faces.size(); ++i) { // the tets (s, x, y, z)
            const auto& [f, t] = link_faces[i];
            if (forb_t(t)) continue;
            const bool forb_xyz = brk_f(f);
            bool through = forb_s;
            std::array<bool, 3> w{{forb_xyz, forb_xyz, forb_xyz}};
            std::array<size_t, 3> iv, ie; // ie[j]: the edge (f[j], f[(j + 1) % 3])
            for (size_t j = 0; j < 3; ++j) {
                iv[j] = at_v(f[j]);
                ie[j] = at_e(ekey(f[j], f[(j + 1) % 3]));
                through = through || f_sv[iv[j]] || f_se[ie[j]];
                if (f_v[iv[j]]) w[j] = true;
                if (f_e[ie[j]]) w[j] = w[(j + 1) % 3] = true;
            }
            if (!(through || w[0] || w[1] || w[2]) || !large_i(i)) continue;
            ++br.n;
            for (size_t j = 0; j < 3; ++j) {
                if (through || w[j]) br.ws.insert(f[j]);
                if (!f_e[ie[j]] && (f_v[iv[j]] || f_v[iv[(j + 1) % 3]]))
                    br.opp.insert(link_edges[ie[j]]);
            }
        }
        return br;
    };
    // Where the pre-condition fails, one gap cut each time s is taken from Q2, the edges at s split
    // first (at the midpoint, as 2D's). A split of a link edge splits every tet around it.
    {
        const Breaking br = breaking();
        if (mode == TAKE_CHECK) return br.n > 0;
        if (br.n > 0 && mode == TAKE_NO_SPLIT) return false;
        if (br.n > 0) {
            const Rational half(0.5);
            m_dump_why = "gap";
            for (const size_t w : br.ws) split_mid(s, w, half);
            for (const auto& [a, b] : br.opp) split_mid(a, b, half);
            m_dump_why = "cut";
            ++st.passes;
            st.split_e += br.ws.size() + br.opp.size();
        }
        if (mode == TAKE_GAP) return br.n > 0;
    }
    // One gap cut if the pre-condition still fails, then the operation if it holds.
    const size_t left = breaking().n;
    st.left += left;
    if (mode == TAKE_RESTORED && left > 0) {
        ++st.no_take;
        return true;
    }
    // The claim's vertex test.
    const auto claim_v = [&](const size_t v) { return within(v); };
    // The claim: every simplex of St(s) in D(s) and not in O, with every vertex at f <= delta, with
    // its faces not in O; no join test. A claimed tet brings its faces, edges and vertices.
    std::set<std::vector<size_t>> C;
    const auto in_any = [&](const std::vector<size_t>& t) {
        if (t.size() == 1) return inO_v(t[0]);
        if (t.size() == 2) return inO_e(t[0], t[1]);
        if (t.size() == 3) return inO_f({{t[0], t[1], t[2]}});
        return inO_t(tid_of({{t[0], t[1], t[2], t[3]}}));
    };
    const auto allowed_s = [&](const std::vector<size_t>& t) {
        if (t.size() == 1) return allowed_vertex(t[0]);
        if (t.size() == 2) return allowed_edge(t[0], t[1]);
        if (t.size() == 3) return allowed_face({{t[0], t[1], t[2]}});
        return allowed_tet(tid_of({{t[0], t[1], t[2], t[3]}}));
    };
    const auto in_D = [&](const std::vector<size_t>& t) {
        if (t.size() == 1) return !forb_v(t[0]);
        if (t.size() == 2) return ds_e(t[0], t[1]);
        if (t.size() == 3) return ds_f({{t[0], t[1], t[2]}});
        return ds_t(tid_of({{t[0], t[1], t[2], t[3]}}));
    };
    const auto claim = [&](const std::vector<size_t>& sigma) {
        C.insert(sigma);
        const size_t d = sigma.size();
        for (unsigned mask = 1; mask + 1 < (1u << d); ++mask) {
            std::vector<size_t> f;
            for (size_t a = 0; a < d; ++a) {
                if (mask & (1u << a)) f.push_back(sigma[a]);
            }
            if (!C.count(f) && !in_any(f) && allowed_s(f)) C.insert(f);
        }
    };
    // A simplex of D(s) is claimed on its own only where its tracked feature has its dimension (a
    // tet, a face of a surface, an edge of a curve); any other joins only as a face of a claimed
    // one, and a vertex never alone. The operation cuts first, also at a beyond s, and claims only
    // if s is not beyond: cand is empty at a beyond s, and the give-up below follows the cuts.
    {
        for (size_t pass = 1;; ++pass) {
            std::vector<std::vector<size_t>> cand;
            std::vector<std::vector<size_t>> tets;
            for (const size_t tid : tids_at(s)) {
                if (inO_t(tid) || !ds_t(tid)) continue;
                const T4 t = sorted_tet(tid);
                if (!(claim_v(t[0]) && claim_v(t[1]) && claim_v(t[2]) && claim_v(t[3]))) continue;
                // Claim all tets at s not in O whose vertices all have f <= delta + tau; a tet
                // refused earlier in the round is not left out.
                tets.push_back({t[0], t[1], t[2], t[3]});
            }
            std::sort(tets.begin(), tets.end());
            cand.insert(cand.end(), tets.begin(), tets.end());
            if (!within(s)) cand.clear(); // a beyond s claims nothing
            // The cut rules on St(s) (cut_star()): a pass that splits is followed by another; one
            // that splits nothing claims or gives up. A split keeps the permission relative to
            // every vertex that existed before it, so a cut keeps the pre-condition at s where it
            // was true before: one that breaks it throws.
            {
                m_cut_counts.pass_max = std::max(m_cut_counts.pass_max, pass);
                if (pass > 1000)
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_grow: the take at {} made a "
                        "cut in each of 1000 passes (a cycle)",
                        s);
                const auto after = [&](const size_t m) {
                    ++st.cuts;
                    if (left > 0) return false;
                    const auto ring = m_mesh.get_one_ring_vids_for_vertex(m);
                    if (std::find(ring.begin(), ring.end(), s) == ring.end()) return false;
                    const size_t n = breaking().n;
                    if (n == 0) return false;
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_grow: the cut rules at {} left {} breaking "
                        "simplices "
                        "not smaller than l, where the pre-condition held before the cuts",
                        s,
                        n);
                };
                bool ended = false;
                size_t made = 0;
                made = cut_star(s, after, ended);
                if (ended) return true;
                if (made > 0) continue;
            }
            for (const auto& sigma : cand) {
                claim(sigma);
            }
            break;
        }
    }
    // The manifold rule at every vertex of C after the claim, and the meeting set unless O may
    // touch itself (pre_condition()): the claim is made in full or not at all.
    std::vector<size_t> Pt;
    for (const auto& t : C)
        if (t.size() == 4) Pt.push_back(tid_of({{t[0], t[1], t[2], t[3]}}));
    if (!Pt.empty()) {
        const PreConditionResult r = pre_condition(s, Pt, true, self);
        note_refusal(0, s, r, Pt.size());
        if (r.why != 0) C.clear();
    }
    // Give up, if s is beyond and it is allowed and passes the manifold rule: every tet of O at s
    // that is not in I, after the cuts above, in full or not at all. The writes are exactly the
    // tested state (state_after_give_up()): the tets, and the simplices of O on them that no tet of
    // O then contains, leave O.
    if (!within(s)) {
        std::vector<size_t> gv;
        for (const size_t tid : tids_at(s))
            if (inO_t(tid) && m_mesh.m_tet_attribute[tid].label != 1 && ds_t(tid))
                gv.push_back(tid);
        PreConditionResult gr;
        if (!gv.empty()) {
            gr = pre_condition(s, gv, false, self);
            note_refusal(1, s, gr, gv.size());
        }
        if (gv.empty() || gr.why != 0) {
            ++st.n_nothing;
            return true;
        }
        for (const auto& [tid, l] : gr.after.t) m_mesh.m_tet_attribute[tid].label = l;
        for (const auto& [f, l] : gr.after.f) m_mesh.m_face_extra[fid_of(f)].label = l;
        for (const auto& [e, l] : gr.after.e) m_mesh.m_edge_attribute[eid_of(e[0], e[1])].label = l;
        for (const auto& [v, l] : gr.after.v) m_mesh.m_vertex_extra[v].label = l;
        ++st.releases;
        claimed_vs = link(s);
        claimed_vs.push_back(s);
        return true;
    }
    for (const auto& t : C) {
        if (!in_D(t)) ++st.outside_D;
    }
    if (C.empty()) {
        ++st.n_nothing;
        return true;
    }
    for (const auto& t : C) {
        if (t.size() == 1) {
            if (inO_v(t[0])) ++m_claimed_twice;
            m_mesh.m_vertex_extra[t[0]].label = 2;
            m_mesh.m_vertex_extra[t[0]].m_is_on_input = false; // label 1 iff on I (close_labels())
        } else if (t.size() == 2) {
            if (inO_e(t[0], t[1])) ++m_claimed_twice;
            m_mesh.m_edge_attribute[eid_of(t[0], t[1])].label = 2;
        } else if (t.size() == 3) {
            const F3 f{{t[0], t[1], t[2]}};
            if (inO_f(f)) ++m_claimed_twice;
            m_mesh.m_face_extra[fid_of(f)].label = 2;
        } else {
            const T4 q{{t[0], t[1], t[2], t[3]}};
            const size_t tid = tid_of(q);
            if (inO_t(tid)) ++m_claimed_twice;
            m_mesh.m_tet_attribute[tid].label = 2;
        }
    }
    ++st.n_claimed;
    st.simplices += C.size();
    for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
    return true;
}

} // namespace wmtk::components::topological_offset
