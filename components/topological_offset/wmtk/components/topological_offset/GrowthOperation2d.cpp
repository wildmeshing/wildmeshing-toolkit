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
    // Framework, the permission for this take: a simplex is forbidden if a tagged object
    // forbids it to the band (the tag part above), or if the band has no contact with itself
    // and the simplex is in O but not in Cl St_O(s); everything else is allowed. Cl St_O(s)
    // holds its faces: without them the far ends of s's own edges of O would be forbidden, and
    // s could not grow beside its own band.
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
    // "The pre-condition at s: every allowed simplex of St(s) of dimension at most g has all
    // its faces allowed"; "with the guard l > 0, the pre-condition holds at s when every
    // breaking simplex of St(s) of dimension at most g is smaller than l"; "the size of a
    // d-simplex is the diameter of its inscribed ball; a lower-dimensional simplex is smaller
    // than l when every d-simplex that contains it is" (main.tex, sec:brief). A breaking
    // simplex is "through s if a forbidden face of it contains s" (sec:enforcement); that face
    // is s itself "at a front vertex s that its tags forbid". This one reading serves the
    // operation, the gap cut and the exit test. Why the size is not the length of the longest
    // edge: a triangle long along a forbidden segment keeps a long edge while its height goes
    // to 0, and the gap cuts never end.
    struct Breaking
    {
        size_t n = 0; // the breaking simplices of St(s) not smaller than l
        // "The gap cut splits edges, each once, at its midpoint: for a simplex of B through s,
        // every edge (s, w); for any other simplex of B, the edges (s, w) with w a vertex of a
        // forbidden face of it; and every edge of a simplex of B that does not contain s, is
        // not forbidden, and has a forbidden end" (sec:enforcement): the w, and the edges off
        // s.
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
    // "Where it fails, one gap cut, made each time s is taken from Q2"; "the edges at s are
    // split first" (main.tex, sec:brief). A split of a link edge also splits the triangle
    // beyond
    // it, which is why a batch's closed stars are disjoint. Why the midpoint: a cut at min(l / 2,
    // |s w| / 2) from w leaves thin pieces next to w, which the remeshing leaves. MEASURED
    // (runs_12-13/gap2d_64_lk0.02): 25 triangles above AMIPS 100 with that cut, 0 without.
    {
        const Breaking br = breaking();
        if (mode == TAKE_CHECK) return br.n > 0;
        if (br.n > 0 && mode == TAKE_NO_SPLIT) return false;
        if (br.n > 0) {
            const Rational half(0.5);
            m_od_why = "gap";
            for (const size_t w : br.ws) split_mid(s, w, half);
            for (const auto& [a, b] : br.opp) split_mid(a, b, half);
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
    // Task A2: the cut rules at s (cr_at())
    const size_t n = cr_at(s);
    st.cr_cuts += n;
    // "Every new simplex takes the permission of the open simplex it lies in"
    // (sec:enforcement), so a cut leaves the pre-condition as it was at s.
    const size_t after = n > 0 && left == 0 ? breaking().n : 0;
    if (after > 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the cut rules at {} left {} breaking simplices not "
            "smaller than l, where the pre-condition held before the cuts",
            s,
            after);
    // The claim: every simplex of St(s) in D(s) (framework) and in no band, with every vertex
    // at f_k <= delta_k (contract), with its faces not in O; no join test. Without self-touch
    // every such claim meets O only in Cl St_O(s) and satisfies the cone condition, so O's
    // topology cannot change (DESIGN.md, PROVEN); with self-touch the old join test refused
    // every merge (12-12: 5 of 5 merge claims in the two-point run).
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
    // Contract, which simplices of D(s) the star claims (Uday 12-13, "for volume tags, it
    // selects faces, for edge tags ... edge simplices, and for points, points"): a simplex is
    // claimed on its own only where its tracked feature has its dimension, a triangle (always
    // in a region), an edge of a curve; every other simplex joins only as a face of a claimed
    // one. A vertex is never claimed alone (a point joins with the edge or triangle reaching
    // it, so each claim stays a cone from s). MEASURED before (runs_12-13/page, l_k = 0.1
    // delta): edges inside region ambient claimed alone beside small triangles left out of
    // D(s) by the l_k guard or the self clause, 1 in point, 1 in two_points, 2 in two_segments;
    // the hair's and the wall's edges (curves) are claimed alone as before.
    std::vector<std::vector<size_t>> gd_dropped; // Task GD2D, Rule 1: curve edges not claimed
    if (within(s)) {
        std::vector<std::vector<size_t>> cand;
        for (const size_t x : link(s)) {
            if (!inO_e(s, x) && ds_e(s, x) && within(x) &&
                m_tfs.dims[size_t(feature_e(s, x))] == 1) {
                // Rule 1 (purity): nothing below a triangle is claimed alone
                gd_dropped.push_back({std::min(s, x), std::max(s, x)});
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
    // Task GD2D, Rule 1 (purity), log only: of the dropped curve edges, those no claimed
    // triangle brings in as a face, and the far vertex each would have brought in (claim()'s
    // own face test, so the counts are exactly what the claim without the rule adds).
    for (const auto& e : gd_dropped) {
        if (C.count(e)) continue;
        ++st.gd_drop_e;
        const size_t x = e[0] == s ? e[1] : e[0];
        const std::vector<size_t> xv{x};
        if (!in_OC(xv) && allowed_s(xv) && !in_any(xv)) ++st.gd_drop_v;
    }
    // Task LINKS2D: the manifold rule (links) and the meeting set on the claim (the comment at
    // lk_rule2); C becomes exactly the tested state: the triangles made and their faces not
    // in O. lk_T: the triangles to claim; lk_o: the tested state after.
    std::vector<size_t> lk_T;
    LkState lk_o;
    for (const auto& t : C)
        if (t.size() == 3) lk_T.push_back(fid_of(t[0], t[1], t[2]));
    if (!lk_T.empty()) {
        if (!lk_operation(s, lk_T, true, self, st, lk_o)) od_ev("claim-refused");
        std::set<std::vector<size_t>> C2;
        for (const size_t f : lk_o.f_on) {
            const auto vs = m_mesh.oriented_tri_vids(f);
            std::vector<size_t> t{vs[0], vs[1], vs[2]};
            std::sort(t.begin(), t.end());
            C2.insert(t);
        }
        for (const GdE& e : lk_o.e_on) C2.insert({e[0], e[1]});
        for (const size_t v : lk_o.v_on) C2.insert({v});
        C.swap(C2);
    }
    // Give up: "If s is beyond, it gives up, if this is allowed and satisfies the manifold
    // rule, all d-simplices of GD(s) at s that are in O" (main.tex, sec:offset), after the cuts
    // above; Definition (purity): a give-up "removes from T k-simplices of GD(s) that contain s
    // and are not in I". Made in full or not at all; the writes are exactly the tested state
    // (lk_after()): the triangles, and the simplices of O at s and on Lk(s) that no triangle
    // of O contains after it, leave O.
    if (!within(s)) {
        std::vector<size_t> gv;
        for (const size_t fid : m_mesh.get_one_ring_fids_for_vertex(s))
            if (inO_f(fid) && m_mesh.m_face_extra[fid].label != 1 && Ds.f(fid)) gv.push_back(fid);
        if (gv.empty()) {
            ++st.n_nothing;
            return true;
        }
        LkState gv_o;
        if (!lk_operation(s, gv, false, self, st, gv_o)) {
            od_ev("give-up-refused");
            ++st.n_nothing;
            return true;
        }
        for (const size_t f : gv_o.f_off) m_mesh.m_face_extra[f].label = 0;
        for (const GdE& e : gv_o.e_off) m_mesh.m_edge_extra[eid_of(e[0], e[1])].label = 0;
        for (const size_t v : gv_o.v_off) m_mesh.m_vertex_extra[v].label = 0;
        ++st.releases;
        od_ev("give-up");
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
            if (inO_v(t[0])) ++m_in_two_bands;
            m_mesh.m_vertex_extra[t[0]].label = 2;
        } else if (t.size() == 2) {
            if (inO_e(t[0], t[1])) ++m_in_two_bands;
            m_mesh.m_edge_extra[eid_of(t[0], t[1])].label = 2;
        } else {
            const size_t fid = fid_of(t[0], t[1], t[2]);
            if (inO_f(fid)) ++m_in_two_bands;
            m_mesh.m_face_extra[fid].label = 2;
        }
    }
    ++st.n_claimed;
    st.simplices += C.size();
    od_ev("claim");
    for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
    return true;
}

} // namespace wmtk::components::topological_offset
