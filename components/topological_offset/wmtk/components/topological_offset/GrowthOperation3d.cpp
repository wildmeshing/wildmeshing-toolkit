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
    // Framework, the permission for this take, as 2D's: a simplex is forbidden if a tagged
    // object forbids it to the band, or if the band has no contact with itself and the simplex
    // is in O but not in Cl St_O(s). In 3D a link simplex rho is in Cl St_O(s) iff s * rho is
    // in O: a link edge through the face (s, a, b), a link face through the tet (s, a, b, c)
    // (PORT_3D_CHECK_12-13.md, the reliances table). Read only on Cl St(s).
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
    // The pre-condition at s, as 2D's: "every allowed simplex of St(s) of dimension at most g
    // has all its faces allowed"; "with the guard l > 0, the pre-condition holds at s when
    // every breaking simplex of St(s) of dimension at most g is smaller than l"; "the size of a
    // d-simplex is the diameter of its inscribed ball; a lower-dimensional simplex is smaller
    // than l when every d-simplex that contains it is" (main.tex, sec:brief). A breaking
    // simplex is "through s if a forbidden face of it contains s" (sec:enforcement); that face
    // is s itself "at a front vertex s that its tags forbid". This one reading serves the
    // operation, the gap cut and the exit test.
    struct Breaking
    {
        size_t n = 0; // the breaking simplices of St(s) not smaller than l
        // "The gap cut splits edges, each once, at its midpoint: for a simplex of B through s,
        // every edge (s, w); for any other simplex of B, the edges (s, w) with w a vertex of a
        // forbidden face of it; and every edge of a simplex of B that does not contain s, is
        // not forbidden, and has a forbidden end" (sec:enforcement): the w, and the edges off
        // s.
        std::set<size_t> ws;
        std::set<E2> opp;
    };
    const auto breaking = [&]() {
        // With W's level set, the tags of a simplex of an allowed tet count only where none of
        // its vertices is beyond (a contact the tags allow): any other is never claimed, and
        // only the band itself can break the pre-condition there.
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
        // place in the link of s: a link vertex v and the edge (s, v) in lk_v, a link edge and
        // the face it spans with s in lk_e, a link face and the tet it spans with s in lk_f.
        // Why: each link edge is in two tets, each edge (s, v) in about five.
        std::vector<size_t> lk_v;
        std::vector<E2> lk_e;
        std::vector<std::pair<F3, size_t>> lk_f; // with the tet
        for (const size_t t : tids_at(s)) {
            F3 f;
            size_t j = 0;
            for (const size_t v : sorted_tet(t)) {
                if (v != s) f[j++] = v;
            }
            lk_f.push_back({f, t});
            lk_e.push_back(E2{{f[0], f[1]}});
            lk_e.push_back(E2{{f[0], f[2]}});
            lk_e.push_back(E2{{f[1], f[2]}});
            lk_v.insert(lk_v.end(), f.begin(), f.end());
        }
        std::sort(lk_v.begin(), lk_v.end());
        lk_v.erase(std::unique(lk_v.begin(), lk_v.end()), lk_v.end());
        std::sort(lk_e.begin(), lk_e.end());
        lk_e.erase(std::unique(lk_e.begin(), lk_e.end()), lk_e.end());
        const auto at_v = [&](const size_t v) {
            return size_t(std::lower_bound(lk_v.begin(), lk_v.end(), v) - lk_v.begin());
        };
        const auto at_e = [&](const E2& e) {
            return size_t(std::lower_bound(lk_e.begin(), lk_e.end(), e) - lk_e.begin());
        };
        const bool forb_s = brk_v(s);
        std::vector<char> f_v(lk_v.size()), f_sv(lk_v.size());
        for (size_t i = 0; i < lk_v.size(); ++i) {
            f_v[i] = brk_v(lk_v[i]);
            f_sv[i] = brk_e(s, lk_v[i]);
        }
        std::vector<char> f_e(lk_e.size()), f_se(lk_e.size());
        for (size_t i = 0; i < lk_e.size(); ++i) {
            f_e[i] = brk_e(lk_e[i][0], lk_e[i][1]);
            f_se[i] = brk_f(fkey({{s, lk_e[i][0], lk_e[i][1]}}));
        }
        std::vector<signed char> f_large(lk_f.size(),
                                         -1); // whether the tet is, read when needed
        const auto large_i = [&](const size_t i) {
            if (f_large[i] < 0) f_large[i] = large(lk_f[i].second);
            return f_large[i] != 0;
        };
        // Whether a tet at the simplex (s, x) or (s, x, y) is large.
        const auto large_at = [&](const size_t x, const size_t y) {
            for (size_t i = 0; i < lk_f.size(); ++i) {
                const F3& f = lk_f[i].first;
                if (std::find(f.begin(), f.end(), x) != f.end() &&
                    std::find(f.begin(), f.end(), y) != f.end() && large_i(i))
                    return true;
            }
            return false;
        };
        for (size_t i = 0; i < lk_v.size(); ++i) { // the edges (s, x)
            if (!(forb_s || f_v[i]) || f_sv[i] || !large_at(lk_v[i], lk_v[i])) continue;
            ++br.n;
            br.ws.insert(lk_v[i]);
        }
        for (size_t i = 0; i < lk_e.size(); ++i) { // the faces (s, x, y)
            if (f_se[i]) continue;
            const auto [x, y] = lk_e[i];
            const size_t ix = at_v(x), iy = at_v(y);
            const bool through = forb_s || f_sv[ix] || f_sv[iy];
            if (!(through || f_v[ix] || f_v[iy] || f_e[i]) || !large_at(x, y)) continue;
            ++br.n;
            if (through || f_v[ix] || f_e[i]) br.ws.insert(x);
            if (through || f_v[iy] || f_e[i]) br.ws.insert(y);
            if (!f_e[i] && (f_v[ix] || f_v[iy])) br.opp.insert(lk_e[i]);
        }
        for (size_t i = 0; i < lk_f.size(); ++i) { // the tets (s, x, y, z)
            const auto& [f, t] = lk_f[i];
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
                if (!f_e[ie[j]] && (f_v[iv[j]] || f_v[iv[(j + 1) % 3]])) br.opp.insert(lk_e[ie[j]]);
            }
        }
        return br;
    };
    // "Where it fails, one gap cut, made each time s is taken from Q2"; "the edges at s are
    // split first" (main.tex, sec:brief). A split of a link edge splits every tet around it,
    // which is why a batch's closed stars are disjoint. Why the midpoint: 2D says it.
    {
        const Breaking br = breaking();
        if (mode == TAKE_CHECK) return br.n > 0;
        if (br.n > 0 && mode == TAKE_NO_SPLIT) return false;
        if (br.n > 0) {
            const Rational half(0.5);
            m_od_why = "gap";
            for (const size_t w : br.ws) split_mid(s, w, half);
            for (const auto& [a, b] : br.opp) split_mid(a, b, half);
            m_od_why = "cut";
            ++st.passes;
            st.split_e += br.ws.size() + br.opp.size();
        }
        if (mode == TAKE_GAP) return br.n > 0;
    }
    // "One gap cut if the pre-condition still fails, then the operation if it holds" (main.tex,
    // sec:brief).
    const size_t left = breaking().n;
    st.left += left;
    if (mode == TAKE_RESTORED && left > 0) {
        ++st.no_take;
        return true;
    }
    // The claim's vertex test.
    const auto claim_v = [&](const size_t v) { return within(v); };
    // The claim, as 2D's: every simplex of St(s) in D(s) and in no band, with every vertex at
    // f_k <= delta_k, with its faces not in O; no join test. 3D claims edges (s, x), faces
    // (s, x, y) and tets (s, x, y, z); a claimed tet brings its faces, edges and vertices.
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
    // Contract, which simplices of D(s) the star claims, as 2D's: a simplex is claimed on its
    // own only where its tracked feature has its dimension, a tet (always in a region), a face
    // of a surface, an edge of a curve; every other simplex joins only as a face of a claimed
    // one, and a vertex is never claimed alone.
    // The offset growth operation "at a vertex s where the pre-condition holds" cuts first,
    // also at a beyond s; it claims only "if s is not beyond" (main.tex, sec:offset): cand is
    // empty at a beyond s, and the give-up below follows the cuts.
    {
        for (size_t pass = 1;; ++pass) {
            std::vector<std::vector<size_t>> cand;
            std::vector<std::vector<size_t>> tets;
            for (const size_t tid : tids_at(s)) {
                if (inO_t(tid) || !ds_t(tid)) continue;
                const T4 t = sorted_tet(tid);
                if (!(claim_v(t[0]) && claim_v(t[1]) && claim_v(t[2]) && claim_v(t[3]))) continue;
                // Claim: "all d-simplices of GD(s) at s that are not in O and whose vertices
                // all have f <= delta + tau" (main.tex, sec:offset); a tet refused earlier in
                // the round is not left out.
                tets.push_back({t[0], t[1], t[2], t[3]});
            }
            std::sort(tets.begin(), tets.end());
            cand.insert(cand.end(), tets.begin(), tets.end());
            if (!within(s)) cand.clear(); // Claim: "If s is not beyond, it claims"
            // Change A2, the take's cut phase: the rules on St(s) (cu_star()); a pass that
            // splits is followed by another, one that splits nothing claims or gives up. A
            // split "keeps the permission relative to every vertex that existed before it"
            // (main.tex, thm:split-permissions), so a cut keeps the pre-condition at s where it
            // held before the cuts: a cut that leaves it broken throws, as 2D's.
            {
                m_cus.pass_max = std::max(m_cus.pass_max, pass);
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
                made = cu_star(s, after, ended);
                if (ended) return true;
                if (made > 0) continue;
            }
            for (const auto& sigma : cand) {
                claim(sigma);
            }
            break;
        }
    }
    // The manifold rule (links) at every vertex of C after the claim, and the meeting set
    // unless the band may touch itself (lk_decide()): the claim is made in full or not at all.
    std::vector<size_t> Pt;
    for (const auto& t : C)
        if (t.size() == 4) Pt.push_back(tid_of({{t[0], t[1], t[2], t[3]}}));
    if (!Pt.empty()) {
        const LkRes r = lk_decide(s, Pt, true, self);
        lk_note(0, s, r, Pt.size());
        if (r.why != 0) C.clear();
    }
    // Give up: "If s is beyond, it gives up, if this is allowed and satisfies the manifold
    // rule, all d-simplices of GD(s) at s that are in O" (main.tex, sec:offset), after the cuts
    // above; Definition (purity): a give-up "removes from T k-simplices of GD(s) that contain s
    // and are not in I". Made in full or not at all; the writes are exactly the tested state
    // (lk_after_giveup()): the tets, and the simplices of O on them that no tet of O contains
    // after it, leave O.
    if (!within(s)) {
        std::vector<size_t> gv;
        for (const size_t tid : tids_at(s))
            if (inO_t(tid) && m_mesh.m_tet_attribute[tid].label != 1 && ds_t(tid))
                gv.push_back(tid);
        LkRes gr;
        if (!gv.empty()) {
            gr = lk_decide(s, gv, false, self);
            lk_note(1, s, gr, gv.size());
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
            if (inO_v(t[0])) ++m_in_two_bands;
            m_mesh.m_vertex_extra[t[0]].label = 2;
            m_mesh.m_vertex_extra[t[0]].m_is_on_input = false; // label 1 iff on I (close_labels())
        } else if (t.size() == 2) {
            if (inO_e(t[0], t[1])) ++m_in_two_bands;
            m_mesh.m_edge_attribute[eid_of(t[0], t[1])].label = 2;
        } else if (t.size() == 3) {
            const F3 f{{t[0], t[1], t[2]}};
            if (inO_f(f)) ++m_in_two_bands;
            m_mesh.m_face_extra[fid_of(f)].label = 2;
        } else {
            const T4 q{{t[0], t[1], t[2], t[3]}};
            const size_t tid = tid_of(q);
            if (inO_t(tid)) ++m_in_two_bands;
            m_mesh.m_tet_attribute[tid].label = 2;
        }
    }
    ++st.n_claimed;
    st.simplices += C.size();
    for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
    return true;
}

} // namespace wmtk::components::topological_offset
