#include "Growth2d.hpp"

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

bool Growth2d::positively_oriented(const int r, const size_t b)
{
    std::set<size_t> fids;
    for (size_t v = m_oriented_from; v < m_mesh.vert_capacity(); ++v) {
        if (!m_mesh.tuple_from_vertex(v).is_valid(m_mesh)) continue; // a removed slot
        for (const size_t fid : m_mesh.get_one_ring_fids_for_vertex(v)) fids.insert(fid);
    }
    m_oriented_from = m_mesh.vert_capacity();
    size_t nx = 0, ex = size_t(-1);
    for (const size_t fid : fids) {
        if (!m_mesh.is_inverted(fid)) continue;
        if (nx++ == 0) ex = fid;
    }
    if (nx == 0) return true;
    const auto vs = m_mesh.oriented_tri_vids(ex);
    logger().error(
        "\t[grow] round {} batch {}: triangles not positively oriented: {} (e.g. face {}: "
        "({:.17g}, {:.17g}), ({:.17g}, {:.17g}), ({:.17g}, {:.17g})); the run stops",
        r,
        b,
        nx,
        ex,
        P(vs[0]).x(),
        P(vs[0]).y(),
        P(vs[1]).x(),
        P(vs[1]).y(),
        P(vs[2]).x(),
        P(vs[2]).y());
    return false;
}

bool Growth2d::take(
    const size_t s,
    TakeStats& st,
    const TakeMode mode,
    std::vector<size_t>& claimed_vs)
{
    const auto within = [&](const size_t v) { return !beyond(v); };
    // The permission for this operation: a simplex is forbidden if its tags forbid it, or if O may
    // not touch itself and the simplex is in O but not in Cl St_O(s); everything else is allowed.
    // Cl St_O(s) holds its faces: else the far ends of s's own edges of O would be forbidden, and s
    // could not grow beside its own part of O.
    const bool self = m_self_touch;
    const auto has_s = [&](const size_t f) {
        const auto vs = m_mesh.oriented_tri_vids(f);
        return vs[0] == s || vs[1] == s || vs[2] == s;
    };
    const auto clst_o_v = [&](const size_t v) { return v == s || inO_e(s, v); };
    const auto clst_o_e = [&](const size_t a, const size_t b) {
        if (a == s || b == s) return inO_e(a, b);
        for (const size_t f : m_mesh.get_incident_fids_for_edge(a, b)) {
            if (has_s(f) && inO_f(f)) return true;
        }
        return false;
    };
    const auto forb_v = [&](const size_t v) {
        return !allowed_vertex(v) || (!self && inO_v(v) && !clst_o_v(v));
    };
    const auto forb_e = [&](const size_t a, const size_t b) {
        return !allowed_edge(a, b) || (!self && inO_e(a, b) && !clst_o_e(a, b));
    };
    const auto forb_f = [&](const size_t f) {
        return !allowed_face(f) || (!self && inO_f(f) && !has_s(f));
    };
    // D(s): the largest subcomplex of allowed simplices (D'(s), with s counted as forbidden,
    // below).
    const auto ds_e = [&](const size_t a, const size_t b) {
        return !forb_e(a, b) && !forb_v(a) && !forb_v(b);
    };
    const SetDef Ds{
        [&](const size_t v) { return !forb_v(v); },
        ds_e,
        [&](const size_t f) {
            const auto vs = m_mesh.oriented_tri_vids(f);
            return !forb_f(f) && ds_e(vs[0], vs[1]) && ds_e(vs[1], vs[2]) && ds_e(vs[0], vs[2]);
        }};
    // The pre-condition at s: every allowed simplex of St(s) has all its faces allowed; with the
    // guard l > 0, every breaking simplex of St(s) is smaller than l (a d-simplex's size: its
    // inscribed ball's diameter; a lower one is smaller when every d-simplex at it is). It serves
    // the operation, the gap cut and the exit test. Not the longest edge: a triangle along a
    // forbidden segment keeps a long edge while its height goes to 0, and the gap cuts never end.
    struct Breaking
    {
        size_t n = 0; // the breaking simplices of St(s) not smaller than l
        // The gap cut splits edges, each once, at its midpoint: for a simplex of B through s,
        // every edge (s, w); for any other simplex of B, the edges (s, w) with w a vertex of a
        // forbidden face of it; and every edge of a simplex of B that does not contain s, is not
        // forbidden, and has a forbidden end. Here: the w, and the edges off s.
        std::set<size_t> ws;
        std::set<std::array<size_t, 2>> opp;
    };
    const auto breaking = [&]() {
        // With W's level set, the tags of a simplex of an allowed triangle count only where
        // none of its vertices is beyond, as 3D's.
        const auto tags = [&](const auto& vs) {
            if (!m_has_w) return true;
            if (std::any_of(vs.begin(), vs.end(), [this](const size_t v) { return beyond(v); }))
                return false;
            for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(vs[0])) {
                if (!allowed_face(f)) continue;
                const auto q = m_mesh.oriented_tri_vids(f);
                if (std::all_of(vs.begin(), vs.end(), [&](const size_t v) {
                        return std::find(q.begin(), q.end(), v) != q.end();
                    }))
                    return true;
            }
            return false;
        };
        const auto brk_v = [&](const size_t v) {
            return forb_v(v) &&
                   ((!self && inO_v(v) && !clst_o_v(v)) || tags(std::array<size_t, 1>{{v}}));
        };
        const auto brk_e = [&](const size_t a, const size_t b) {
            return forb_e(a, b) && ((!self && inO_e(a, b) && !clst_o_e(a, b)) ||
                                    tags(std::array<size_t, 2>{{a, b}}));
        };
        Breaking br;
        const bool forb_s = brk_v(s);
        for (const size_t x : link(s)) { // the edges (s, x)
            const bool forb_x = brk_v(x);
            if (!(forb_s || forb_x) || brk_e(s, x)) continue;
            const auto fs = m_mesh.get_incident_fids_for_edge(s, x);
            if (std::none_of(fs.begin(), fs.end(), [this](const size_t f) { return large(f); }))
                continue;
            ++br.n;
            br.ws.insert(x);
        }
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(s)) { // the triangles (s, x, y)
            if (forb_f(f)) continue;
            std::array<size_t, 2> xy;
            size_t j = 0;
            for (const size_t v : m_mesh.oriented_tri_vids(f)) {
                if (v != s) xy[j++] = v;
            }
            const auto [x, y] = xy;
            const bool through = forb_s || brk_e(s, x) || brk_e(s, y);
            const bool forb_x = brk_v(x), forb_y = brk_v(y), forb_xy = brk_e(x, y);
            if (!(through || forb_x || forb_y || forb_xy) || !large(f)) continue;
            ++br.n;
            if (through || forb_x || forb_xy) br.ws.insert(x);
            if (through || forb_y || forb_xy) br.ws.insert(y);
            if (!forb_xy && (forb_x || forb_y)) br.opp.insert(ekey(x, y));
        }
        return br;
    };
    // Where the pre-condition fails, one gap cut each time s is taken from Q2, the edges at s split
    // first. A split of a link edge also splits the triangle beyond it. Why the midpoint: a cut
    // near w left thin pieces the remeshing kept (25 triangles above AMIPS 100, against 0).
    {
        const Breaking br = breaking();
        if (mode == TAKE_CHECK) return br.n > 0;
        if (br.n > 0 && mode == TAKE_NO_SPLIT) return false;
        if (br.n > 0) {
            const Rational half(0.5);
            m_dump_why = "gap";
            for (const size_t w : br.ws) split_mid(s, w, half);
            for (const auto& [a, b] : br.opp) split_mid(a, b, half);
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
    // the cut rules at s (cut_star())
    const size_t n = cut_star(s);
    st.rule_cuts += n;
    // Every new simplex takes the permission of the open simplex it lies in, so a cut leaves the
    // pre-condition as it was at s.
    const size_t after = n > 0 && left == 0 ? breaking().n : 0;
    if (after > 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the cut rules at {} left {} breaking simplices not "
            "smaller than l, where the pre-condition held before the cuts",
            s,
            after);
    // The claim: every simplex of St(s) in D(s) and not in O, with every vertex at f <= delta, with
    // its faces not in O; no join test. Without self-touch such a claim meets O only in Cl St_O(s)
    // and is a cone from s, so O's topology cannot change.
    std::set<std::vector<size_t>> C;
    const auto in_OC = [&](const std::vector<size_t>& t) {
        if (C.count(t)) return true;
        if (t.size() == 1) return inO_v(t[0]);
        if (t.size() == 2) return inO_e(t[0], t[1]);
        return inO_f(fid_of(t[0], t[1], t[2]));
    };
    const auto in_any = [&](const std::vector<size_t>& t) {
        if (t.size() == 1) return inO_v(t[0]);
        if (t.size() == 2) return inO_e(t[0], t[1]);
        return inO_f(fid_of(t[0], t[1], t[2]));
    };
    const auto allowed_s = [&](const std::vector<size_t>& t) {
        if (t.size() == 1) return allowed_vertex(t[0]);
        if (t.size() == 2) return allowed_edge(t[0], t[1]);
        return allowed_face(fid_of(t[0], t[1], t[2]));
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
    // A simplex of D(s) is claimed on its own only where its tracked feature has its dimension (a
    // triangle, an edge of a curve); any other joins only as a face of a claimed one, and a vertex
    // never alone (a point joins with the edge or triangle reaching it), so each claim is a cone
    // from s. Why: else edges inside a region were claimed alone beside triangles left out of D(s).
    std::vector<std::vector<size_t>> purity_dropped; // purity: curve edges not claimed
    if (within(s)) {
        std::vector<std::vector<size_t>> cand;
        for (const size_t x : link(s)) {
            if (!inO_e(s, x) && ds_e(s, x) && within(x) &&
                m_tfs.dims[size_t(feature_e(s, x))] == 1) {
                // Rule 1 (purity): nothing below a triangle is claimed alone
                purity_dropped.push_back({std::min(s, x), std::max(s, x)});
                continue;
            }
        }
        std::vector<std::vector<size_t>> tris;
        for (const size_t fid : std::vector<size_t>(m_mesh.get_one_ring_fids_for_vertex(s))) {
            if (inO_f(fid) || !Ds.f(fid)) continue;
            const auto vs = m_mesh.oriented_tri_vids(fid);
            if (!(within(vs[0]) && within(vs[1]) && within(vs[2]))) continue;
            std::vector<size_t> t{vs[0], vs[1], vs[2]};
            std::sort(t.begin(), t.end());
            tris.push_back(t);
        }
        std::sort(tris.begin(), tris.end());
        cand.insert(cand.end(), tris.begin(), tris.end());
        for (const auto& sigma : cand) claim(sigma);
    }
    // Purity, log only: of the dropped curve edges, those no claimed triangle brings in as a face,
    // and the far vertex each would have brought in.
    for (const auto& e : purity_dropped) {
        if (C.count(e)) continue;
        ++st.purity_drop_e;
        const size_t x = e[0] == s ? e[1] : e[0];
        const std::vector<size_t> xv{x};
        if (!in_OC(xv) && allowed_s(xv) && !in_any(xv)) ++st.purity_drop_v;
    }
    // The manifold rule and the meeting set on the claim (links_ok()); C is exactly the tested
    // state: the triangles made and their faces not in O. claimed: the triangles to claim;
    // claimed_state: the tested state after.
    std::vector<size_t> claimed;
    LabelState claimed_state;
    for (const auto& t : C)
        if (t.size() == 3) claimed.push_back(fid_of(t[0], t[1], t[2]));
    if (!claimed.empty()) {
        if (!pre_condition(s, claimed, true, self, st, claimed_state))
            dump_operation("claim-refused");
        std::set<std::vector<size_t>> C2;
        for (const size_t f : claimed_state.f_on) {
            const auto vs = m_mesh.oriented_tri_vids(f);
            std::vector<size_t> t{vs[0], vs[1], vs[2]};
            std::sort(t.begin(), t.end());
            C2.insert(t);
        }
        for (const LinkEdge& e : claimed_state.e_on) C2.insert({e[0], e[1]});
        for (const size_t v : claimed_state.v_on) C2.insert({v});
        C.swap(C2);
    }
    // Give up, if s is beyond and it is allowed and passes the manifold rule: every triangle of O
    // at s that is not in I, after the cuts above, in full or not at all. The writes are exactly
    // the tested state (state_after()): the triangles, and the simplices of O at s and on Lk(s)
    // that no triangle of O then contains, leave O.
    if (!within(s)) {
        std::vector<size_t> gv;
        for (const size_t fid : m_mesh.get_one_ring_fids_for_vertex(s))
            if (inO_f(fid) && m_mesh.m_face_extra[fid].label != 1 && Ds.f(fid)) gv.push_back(fid);
        if (gv.empty()) {
            ++st.n_nothing;
            return true;
        }
        LabelState gv_o;
        if (!pre_condition(s, gv, false, self, st, gv_o)) {
            dump_operation("give-up-refused");
            ++st.n_nothing;
            return true;
        }
        for (const size_t f : gv_o.f_off) m_mesh.m_face_extra[f].label = 0;
        for (const LinkEdge& e : gv_o.e_off) m_mesh.m_edge_extra[eid_of(e[0], e[1])].label = 0;
        for (const size_t v : gv_o.v_off) m_mesh.m_vertex_extra[v].label = 0;
        ++st.releases;
        dump_operation("give-up");
        claimed_vs = link(s);
        claimed_vs.push_back(s);
        return true;
    }
    for (const auto& t : C) {
        const bool inD = t.size() == 1   ? Ds.v(t[0])
                         : t.size() == 2 ? ds_e(t[0], t[1])
                                         : Ds.f(fid_of(t[0], t[1], t[2]));
        if (!inD) ++st.outside_D;
    }
    if (C.empty()) {
        ++st.n_nothing;
        return true;
    }
    for (const auto& t : C) {
        if (t.size() == 1) {
            if (inO_v(t[0])) ++m_claimed_twice;
            m_mesh.m_vertex_extra[t[0]].label = 2;
        } else if (t.size() == 2) {
            if (inO_e(t[0], t[1])) ++m_claimed_twice;
            m_mesh.m_edge_extra[eid_of(t[0], t[1])].label = 2;
        } else {
            const size_t fid = fid_of(t[0], t[1], t[2]);
            if (inO_f(fid)) ++m_claimed_twice;
            m_mesh.m_face_extra[fid].label = 2;
        }
    }
    ++st.n_claimed;
    st.simplices += C.size();
    dump_operation("claim");
    for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
    return true;
}

} // namespace wmtk::components::topological_offset
