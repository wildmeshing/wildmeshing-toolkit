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

bool Growth2d::positively_oriented()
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
        "\t[grow] round {}: triangles not positively oriented: {} (e.g. face {}: "
        "({:.17g}, {:.17g}), ({:.17g}, {:.17g}), ({:.17g}, {:.17g})); the run stops",
        m_round,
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

bool Growth2d::take(const size_t s, const TakeMode mode, std::vector<size_t>& claimed_vs)
{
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
    const auto ds_f = [&](const size_t f) {
        const auto vs = m_mesh.oriented_tri_vids(f);
        return !forb_f(f) && ds_e(vs[0], vs[1]) && ds_e(vs[1], vs[2]) && ds_e(vs[0], vs[2]);
    };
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
            for (const size_t w : br.ws) split_mid(s, w, half);
            for (const auto& [a, b] : br.opp) split_mid(a, b, half);
        }
        if (mode == TAKE_GAP) return br.n > 0;
    }
    // One gap cut if the pre-condition still fails, then the operation if it holds.
    if (mode == TAKE_RESTORED && breaking().n > 0) return true;
    // The cut rules at s. Every new simplex takes the permission of the open simplex it lies in, so
    // a cut leaves the pre-condition as it was at s.
    if (cut_star(s) && breaking().n > 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the cut rules at {} left a breaking simplex not smaller than "
            "l, where the pre-condition held before the cuts",
            s);
    // The operation, in full or not at all. The claim: every triangle at s in D(s) and not in O
    // with no beyond vertex, with its faces not in O. Purity: nothing below a triangle is claimed
    // alone. Without self-touch such a claim meets O only in Cl St_O(s) and is a cone from s, so
    // O's topology cannot change. The give-up, if s is beyond: every triangle at s in D(s) and in O
    // but not in I, with the simplices of O at s and on Lk(s) that no triangle of O then contains.
    const bool claim = !beyond(s);
    std::vector<size_t> T;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(s)) {
        const auto vs = m_mesh.oriented_tri_vids(f);
        const bool changes =
            claim
                ? !inO_f(f) &&
                      std::none_of(vs.begin(), vs.end(), [&](const size_t v) { return beyond(v); })
                : inO_f(f) && m_mesh.m_face_extra[f].label != 1;
        if (changes && ds_f(f)) T.push_back(f);
    }
    LabelState after;
    if (T.empty() || !pre_condition(s, T, claim, self, after)) return true;
    // The writes are exactly the tested state.
    const auto write = [&](const LabelState& o, const bool on) {
        for (const size_t f : on ? o.f_on : o.f_off) m_mesh.m_face_extra[f].label = on ? 2 : 0;
        for (const LinkEdge& e : on ? o.e_on : o.e_off)
            m_mesh.m_edge_extra[eid_of(e[0], e[1])].label = on ? 2 : 0;
        for (const size_t v : on ? o.v_on : o.v_off) m_mesh.m_vertex_extra[v].label = on ? 2 : 0;
    };
    write(after, false);
    write(after, true);
    claimed_vs.push_back(s);
    return true;
}

} // namespace wmtk::components::topological_offset
