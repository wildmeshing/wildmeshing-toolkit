#include "TOpsGrowExact.hpp"
#include "TOpsGrowR1253.hpp"
#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {
// CANDU_KEEP_CUT (prototype): as 3D's (TOpsGrow3d.cpp).
auto kc_members_2d();
template <auto V, auto T>
struct KcMembers2d
{
    friend auto kc_members_2d() { return std::make_pair(V, T); }
};
template struct KcMembers2d<
    &wmtk::TriMesh::m_vertex_connectivity,
    &wmtk::TriMesh::m_tri_connectivity>;
} // namespace

namespace wmtk::components::topological_offset {

// The tracked features: TrackedFeatures.hpp (the key and name helpers, shared with 3D).
int TopoOffsetTriMesh::tracked_feature_f(TrackedFeatures& tf, const size_t fid)
{
    const auto s = tf_cell_set(tf, m_face_attribute[fid].tags);
    FKey key{0};
    put_set(key, s);
    return tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTriMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    std::set<std::vector<int64_t>> sides;
    const auto fids = get_incident_fids_for_edge(a, b);
    for (const size_t fid : fids) sides.insert(tf_cell_set(tf, m_face_attribute[fid].tags));
    if (fids.size() < 2) sides.insert({-1});
    std::vector<int64_t> tags;
    for (const int64_t id : edge_own_tags_held(get_tuple_from_edge(simplex::Edge(a, b)))) {
        if (!tf.skip.count(id)) tags.push_back(id);
    }
    if (tags.empty() && sides.size() == 1) {
        FKey key{0};
        put_set(key, *sides.begin());
        const auto s = *sides.begin();
        return tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
    }
    FKey key{1};
    put_set(key, tags);
    key.push_back(int64_t(sides.size()));
    for (const auto& s : sides) put_set(key, s);
    return tf_id(tf, key, 1, [&] {
        return "curve " +
               (tags.empty() ? std::string() : tf_set_name(m_tag_id_to_name, tags) + " in ") +
               tf_names_of(m_tag_id_to_name, sides, " | ");
    });
}

int TopoOffsetTriMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
    std::vector<int64_t> pts;
    for (const auto& [id, bit] : m_point_tag_bit) {
        if (vertex_has_point(v, bit) && !tf.skip.count(id)) pts.push_back(id);
    }
    std::sort(pts.begin(), pts.end());
    std::set<std::vector<int64_t>> around;
    std::set<int64_t> etags;
    std::set<int> curves;
    int n = 0, region = -1;
    for (const Tuple& e : get_one_ring_edges_for_vertex(v)) {
        const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        const int fe = tracked_feature_e(tf, a, b);
        const auto fids = get_incident_fids_for_edge(a, b);
        for (const size_t fid : fids) around.insert(tf_cell_set(tf, m_face_attribute[fid].tags));
        if (fids.size() < 2) around.insert({-1});
        if (tf.dims[size_t(fe)] == 1) {
            ++n;
            curves.insert(fe);
            for (const int64_t id : edge_own_tags_held(e)) {
                if (!tf.skip.count(id)) etags.insert(id);
            }
        } else {
            region = fe;
        }
    }
    if (pts.empty() && n == 0 && region >= 0) return region;
    if (pts.empty() && n == 2 && curves.size() == 1) return *curves.begin();
    const std::vector<int64_t> et(etags.begin(), etags.end());
    FKey key{2};
    put_set(key, pts);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, et);
    key.push_back(n == 1 ? 1 : 0);
    return tf_id(tf, key, 0, [&] {
        return "point " + (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
               "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
               (et.empty() ? std::string() : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
               (n == 1 ? " (end)" : "");
    });
}

namespace {

// Log only: the distance of p to the segment (a, b), for the distance of a fold vertex to the
// forbidden simplices.
double nf_dist_seg(const Eigen::Vector2d& p, const Eigen::Vector2d& a, const Eigen::Vector2d& b)
{
    const Eigen::Vector2d d = b - a;
    const double l2 = d.squaredNorm();
    const double t = l2 > 0 ? std::clamp((p - a).dot(d) / l2, 0., 1.) : 0.;
    return (a + t * d - p).norm();
}
// A hash of a simplex's sorted vertices, for the feature memo of t_ops_grow(). As 3D's
// (TOpsGrow3d.cpp): the memo is read by find, written by emplace and erased, never walked.
struct SimplexHash
{
    static uint64_t mix(uint64_t x)
    {
        x += 0x9e3779b97f4a7c15ULL;
        x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
        x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
        return x ^ (x >> 31);
    }
    template <size_t N>
    size_t operator()(const std::array<size_t, N>& a) const
    {
        uint64_t h = 0;
        for (const size_t x : a) h = mix(h ^ uint64_t(x));
        return size_t(h);
    }
    size_t operator()(const size_t v) const { return size_t(mix(uint64_t(v))); }
};
} // namespace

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
// with allowed and forbidden vertices. f_k, delta_k = the contract's metric and its target; l_k =
// the guard of (C), EXPERIMENTAL_t_ops_growth_termination_len (one absolute length for every band):
// a simplex smaller than l_k (diameter, its longest edge, < l_k) need not satisfy (C).
//
// Membership in O is per simplex: the vertex, edge and face labels, 1 on I, 2 on the rest of O,
// 0 off O. Every split carries a simplex's label to its pieces (the marching split hooks,
// EdgeSplittingTri.cpp) and its tags (a face's region tags go to its pieces, an edge's curve tags
// to its halves, a split's new interior edge has none, a new vertex is no input point), so a new
// simplex takes the membership in O and the permission of the simplex it splits.
void TopoOffsetTriMesh::t_ops_grow()
{
    // No direction (Uday 12-13: "inward, outward don't mean much too, it should all be decided by
    // contact conditions"): I is what the selection names, a tag expression or tracked features
    // (label_input_complex()), and the side the band grows into is the forbidden features' alone.
    // A region's boundary as I: select its curves, e.g. "curve ambient | tag_0".
    using Direction = Parameters::Offset::Direction;
    const size_t nb = m_offset_params.offsets.size();
    for (size_t k = 0; k < nb; ++k) {
        if (m_offset_params.direction(k) != Direction::Out) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: no direction; select a region's boundary curves as "
                "tracked features and forbid the side not to grow into");
        }
    }
    // Keys of the 12-12 rules, which no loop runs now; 3D refuses them too (TOpsGrow3d.cpp).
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
    // edge. tol is tau, the vertex tolerance, fixed for the run (main.tex, sec:offset: beyond if
    // f > delta + tau, on the level set if |f - delta| <= tau, inside if f < delta - tau); init()
    // checked max_tol > tau and 0 < tau' < min(tau, max_tol - tau) exactly.
    const double tol = m_offset_params.t_ops_grow_tau;
    const auto P = [&](const size_t v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; };
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    // I_0, "the input complex at the start" (main.tex, sec:offset), read from the labels before
    // Growth changes the mesh: the simplices of label 1, at their exact positions.
    //
    // The outside of the domain is forbidden: O may lie on the boundary of the domain, dOmega (the
    // edges in exactly one triangle, with their vertices), and may not cross it, by the same rules
    // as at any forbidden simplex. The mesh has no triangle outside, so the places that read one
    // say so themselves:
    //  - a vertex or an edge of O on dOmega is on the front whatever the triangles at it are
    //    (on_front(), exit_front(), count_folds());
    //  - the link of a vertex of dOmega, an arc of the mesh, is closed to a circle by two edges
    //    outside (gd_circle()).
    // Every other rule reads the mesh alone: a simplex outside breaks no pre-condition, as it is
    // forbidden and a face of no allowed simplex, and it has no f, no size and no energy. As 3D's.
    const grow_exact::InputComplex I0 = [&]() {
        std::vector<Vector2r> V;
        std::vector<int64_t> at(vert_capacity(), -1);
        std::vector<std::vector<int64_t>> S;
        const auto add = [&](const auto& vs) {
            S.emplace_back();
            for (const size_t v : vs) {
                if (at[v] < 0) {
                    at[v] = int64_t(V.size());
                    V.push_back(m_vertex_attribute[v].pos());
                }
                S.back().push_back(at[v]);
            }
        };
        for (const Tuple& t : get_faces())
            if (m_face_extra[t.fid(*this)].label == 1) add(oriented_tri_vids(t));
        for (const Tuple& t : get_edges())
            if (m_edge_extra[t.eid(*this)].label == 1)
                add(std::array<size_t, 2>{{t.vid(*this), t.switch_vertex(*this).vid(*this)}});
        for (const Tuple& t : get_vertices())
            if (m_vertex_extra[t.vid(*this)].label == 1) add(std::array<size_t, 1>{{t.vid(*this)}});
        return grow_exact::InputComplex(V, S);
    }();
    // l_k: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance (Uday 12-13; before, l_k was the tolerance: at sphere_trace_target_rel_tol 0.1
    // every front vertex facing allowed space ended in [0.90, 1.10] delta, 64/64 page cases).
    const double l_term = m_offset_params.t_ops_growth_termination_len;
    if (!(l_term > 0.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: EXPERIMENTAL_t_ops_growth_termination_len must be set (> 0)");
    const Rational l_exact(l_term); // the guard l of the pre-condition
    // The stall refinement's state (the exit check, below). As 3D's.
    double sr_prev = 0.;
    int sr_cooldown = 0;
    // Per band: delta_k, its tolerance (tau, one for every band), and f_k,
    // the minimum over the pieces of I that entry k owns (m_region_offset) of their exact
    // distances. One entry: f_0 is f.
    std::vector<double> deltas(nb), tols(nb);
    std::vector<std::vector<int>> pieces(nb);
    for (size_t k = 0; k < nb; ++k) {
        deltas[k] = nb == 1 ? delta : m_offset_params.offsets[k].target_distance;
        tols[k] = tol;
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
    // max_tol > tau, the tolerance of the exit test and of the rise and dip cut rules, one value
    // fixed for the run (main.tex, sec:brief), read by the cut rules (cr_at()), by the rise side
    // of the exit's in_band() and by IL1's (ii) and (iii).
    const double max_tol = m_offset_params.t_ops_grow_max_tol;
    // f^2 at a vertex, exact: "At a vertex they compare f^2, a rational number (lem:exact-edge),
    // with the square of the rational bound when the bound is positive; a bound that is not
    // positive decides alone" (main.tex, Implementation). Kept with the exact position it was read
    // at, the side of the level set there, and an id that no other vertex and no other position
    // has: what depends on the positions of some vertices alone is kept with their ids. cp: the
    // constants of the tests, exact values of the numbers given. dist() and dist_k(), in doubles,
    // are for the log and the pictures.
    const grow_exact::CutParams cp{
        Rational(delta),
        Rational(tol),
        Rational(max_tol),
        Rational(m_offset_params.t_ops_grow_tau_prime)};
    struct VtxF
    {
        size_t id = 0; // 0: not read
        bool in_d = false; // the position is the doubles pd
        Vector2d pd;
        Vector2r p;
        Rational f2;
        grow_exact::Side side = grow_exact::Side::OnLevelSet;
    };
    std::deque<VtxF> vf_memo; // a deque: growing it keeps the references that vf() gave
    size_t vf_ids = 0;
    const auto vf = [&](const size_t v) -> const VtxF& {
        if (v >= vf_memo.size()) vf_memo.resize(v + 1);
        VtxF& m = vf_memo[v];
        const VertexAttributes& at = m_vertex_attribute[v];
        // Two positions held as doubles are equal exactly when their doubles are. Why: the rational
        // of each coordinate, made for this comparison alone, was a third of 3D's collapses
        // (TOpsGrow3d.cpp).
        const bool in_d = !at.m_exact.stored();
        bool same = m.id != 0;
        if (same && in_d && m.in_d)
            same = at.m_posf == m.pd;
        else
            for (int i = 0; i < 2 && same; ++i) same = at.pos_coord_equals(i, m.p[i]);
        m.in_d = in_d;
        if (in_d) m.pd = at.m_posf;
        if (!same) {
            m.id = ++vf_ids;
            m.p = at.pos();
            m.f2 = I0.sq_dist(m.p);
            m.side = grow_exact::side(m.f2, cp);
        }
        return m;
    };
    const auto f2 = [&](const size_t v) -> Rational { return vf(v).f2; };
    // "A point is beyond if f > delta + tau, on the level set if |f - delta| <= tau, and inside if
    // f < delta - tau" (main.tex, sec:offset).
    const auto beyond = [&](const size_t v) { return vf(v).side == grow_exact::Side::Beyond; };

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
    // Framework, the permission (Uday 12-13: "the contact rules should just be a way to set allows
    // and forbidden ... per tracked feature ... an opt-out way, where everything is allowed, and
    // the user specifies the forbidden ones"). The tracked features are the ones simwild tracks
    // (SimWildMeshTri.cpp, TriOptimizerMesh.cpp): a region = the faces of one tag set; an edge is
    // tracked if it carries an edge tag or its two sides differ (faces of unlike tag sets, or one
    // face and the outside of the mesh), and a curve = the tracked edges with the same sides and
    // edge tags; a point = a vertex with a point tag, or with 1 or 3+ tracked edges (simwild's
    // anchors), or with two tracked edges of different curves. Every simplex lies in exactly one
    // feature: a face in its region; an edge in its curve if tracked, else in its faces' region; a
    // vertex in its point, else in the curve of its two tracked edges, else in its faces' region.
    // A simplex's permission is its feature's, with no union of objects: a tagged curve inside a
    // forbidden region stays allowed (the hair, 12-11), and a region's interior, its boundary
    // curves and their points are set apart (the double disk, 12-13: ∂B forbidden with B's
    // interior allowed, the points where A, B and the ambient meet allowed). Features are read from
    // the tags, which the loop never changes (O is kept in labels; split pieces keep their face's
    // tags), with the bands' output tags left out. An entry [t, name, "forbid"] of
    // EXPERIMENTAL_t_ops_allow_contact, t an output tag of the band, forbids the feature with that
    // name; the start log lists every feature by name. Two parts of O are told apart by the
    // self-contact rule, which is not a feature of the input.
    std::vector<char> self_touch(nb, 0);
    std::vector<std::set<std::string>> forbid_names(nb);
    std::string unread;
    for (const auto& [n1, n2, type] : m_offset_params.t_ops_allow_contact) {
        const auto i1 = m_tag_name_to_id.find(n1);
        if (i1 == m_tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_allow_contact: unknown tag {}", n1);
        }
        if (type == "forbid") {
            for (size_t k = 0; k < nb; ++k) {
                if (out_ids_k[k].count(i1->second)) forbid_names[k].insert(n2);
            }
            continue;
        }
        // Band k may touch itself iff an entry pairs its output tags (the loop reads a pair (x, x),
        // TOpsLoop2d.cpp, link_ok(): x's boundary may touch itself): two parts of the band merge.
        const auto i2 = m_tag_name_to_id.find(n2);
        bool read = false;
        for (size_t k = 0; i2 != m_tag_name_to_id.end() && k < nb; ++k) {
            // The weld pair (output tag, selection) that EXPERIMENTAL_t_ops_no_march adds
            // (Parameters.h) says only that I is in O from the start, also when the output tag is
            // the selection itself. Read as a pair of two output tags it let the band touch
            // itself unasked (Uday 12-15: "self-contact should never be allowed, unless
            // explicitly asked"; MEASURED 12-15, m6 with output tag = selection "balls": the
            // log's "may touch itself: yes" with no contact entry, and the 40 balls' bands
            // merged). A self pair written in the config ("through" unless typed) still counts.
            if (type == "weld" && out_ids_k[k].count(i1->second) &&
                n2 == m_offset_params.offsets[k].selection) {
                read = true;
                continue;
            }
            if (out_ids_k[k].count(i1->second) && out_ids_k[k].count(i2->second)) {
                self_touch[k] = 1;
                read = true;
            }
            // The pair (output tag, selection) that EXPERIMENTAL_t_ops_no_march adds itself
            // (Parameters.h): I is in O from the start, nothing to read.
            read = read ||
                   (out_ids_k[k].count(i1->second) && n2 == m_offset_params.offsets[k].selection);
        }
        if (!read) unread += fmt::format(" [{}, {}, {}]", n1, n2, type);
    }
    if (!unread.empty()) {
        logger().warn(
            "\t[grow] entries not read (everything is allowed unless an entry [band, feature, "
            "\"forbid\"] forbids it; [band, band] lets the band touch itself):{}",
            unread);
    }
    const auto edge_tuple = [&](const size_t a, const size_t b) {
        return get_tuple_from_edge(simplex::Edge(a, b));
    };
    // The features (TopoOffsetTriMesh::tracked_feature_*), with the bands' output tags left out,
    // and per band and feature whether it is forbidden, kept in step as features are met.
    TrackedFeatures tfs;
    tfs.skip = out_ids;
    const std::vector<std::string>& feature_names = tfs.names;
    const std::vector<int>& feature_dim = tfs.dims;
    std::vector<std::vector<char>> forbidden_k(nb); // per band, per feature
    const auto sync = [&]() {
        for (size_t k = 0; k < nb; ++k) {
            while (forbidden_k[k].size() < tfs.names.size())
                forbidden_k[k].push_back(
                    forbid_names[k].count(tfs.names[forbidden_k[k].size()]) ? 1 : 0);
        }
    };
    // Speed-up, exact, as 3D's: each simplex's feature is read once and kept by its sorted
    // vertices. A feature depends only on the tags and edge records in the simplex's closed star,
    // which every split carries to the pieces (THE SPLIT RULE: a split changes no simplex's
    // permission), so a kept entry stays true while only splits change the mesh; R3's collapses
    // and swaps drop the entries they make untrue (memo_forget(), the (C) check). Why: MEASURED
    // (macOS sample, m6, checkpoint 10): tracked_feature_*() 64% of the run, 80% of the (C)
    // check, which read a feature 152 times per collapse for 58 distinct simplices. With the memo
    // (checkpoint 11 candidate): the 65 and SUBSET9 md5-identical; the 65's run time summed
    // 26.3 -> 9.3 s; m6's CPU time 3.68 -> 1.38 s, tracked_feature_*() 67% -> 10% of it.
    std::unordered_map<size_t, int, SimplexHash> memo_v;
    std::unordered_map<std::array<size_t, 2>, int, SimplexHash> memo_e;
    std::unordered_map<std::array<size_t, 3>, int, SimplexHash> memo_f;
    const auto memo = [&](auto& m, const auto& key, const auto& read) {
        const auto it = m.find(key);
        if (it != m.end()) return it->second;
        const int id = read();
        sync();
        m.emplace(key, id);
        return id;
    };
    const auto feature_f = [&](const size_t fid) {
        const auto t = oriented_tri_vids(fid);
        std::array<size_t, 3> key{{t[0], t[1], t[2]}};
        std::sort(key.begin(), key.end());
        return memo(memo_f, key, [&] { return tracked_feature_f(tfs, fid); });
    };
    const auto feature_e = [&](const size_t a, const size_t b) {
        const std::array<size_t, 2> key{{std::min(a, b), std::max(a, b)}};
        return memo(memo_e, key, [&] { return tracked_feature_e(tfs, a, b); });
    };
    const auto feature_v = [&](const size_t v) {
        return memo(memo_v, v, [&] { return tracked_feature_v(tfs, v); });
    };
    const auto allowed_face_k = [&](const int k, const size_t fid) {
        const int id = feature_f(fid);
        return forbidden_k[size_t(k)][size_t(id)] == 0;
    };
    const auto allowed_edge_k = [&](const int k, const size_t a, const size_t b) {
        const int id = feature_e(a, b);
        return forbidden_k[size_t(k)][size_t(id)] == 0;
    };
    const auto allowed_vertex_k = [&](const int k, const size_t v) {
        const int id = feature_v(v);
        return forbidden_k[size_t(k)][size_t(id)] == 0;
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

    // Task A2 (12-23): the cuts are made in passes per offset growth operation (cr_at(), before the
    // take), and lem:steps-fair proves that order fair.
    const auto cf_edges_at = [&](const size_t v) { // the edges of the triangles at v
        std::set<std::array<size_t, 2>> es;
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            const auto t = oriented_tri_vids(f);
            for (size_t j = 0; j < 3; ++j) es.insert(ekey(t[j], t[(j + 1) % 3]));
        }
        return es;
    };

    // Framework, restoring (C)'s splits, with the operations of the shared simplicial_embedding()
    // (split_face, split_edge at EdgeSplitMode::Midpoint): a triangle at its centroid, an edge at
    // its midpoint, never refused; the hooks place the vertex (split_mid()). The split hooks carry
    // labels and tags (see the top), so each new simplex takes the membership in O and the
    // permission of the old open simplex it lies in: the new vertex is in no band unless that
    // simplex is, and the pieces of a simplex of O stay in O. Here each such piece also takes that
    // simplex's band.
    const auto set_vband = [&](const size_t v, const int b) {
        if (v >= vband.size()) vband.resize(vert_capacity(), -1);
        vband[v] = b;
    };
    // Diagnostic, off by default: with the environment variable WMTK_GROW_OP_DUMP set, the file
    // <output>_operations.txt gets the mesh and O after every cut, claim, give-up and remeshing
    // pass, as changes from the state before: "F round queue pass operation s what" heads an
    // event; "+ f a b c label" is a triangle that is new or changed (label 0: not in O, 1: in I,
    // 2: the rest of O), "- f" one that is gone, "V v x y t" a vertex that is new or moved, with
    // t = (f - delta) / tau; at the start "I a b" and "I v" are the edges and vertices of I in no
    // triangle of I. It reads the mesh and changes nothing.
    std::ofstream od_o;
    if (std::getenv("WMTK_GROW_OP_DUMP") != nullptr)
        od_o.open(m_offset_params.output_path + "_operations.txt");
    // CANDU_CUT_DUMP=N (environment, dump only; 12-25, cut_star_screw_b): the dump is flushed after
    // each record, so a run stopped by its pid keeps the records of every cut made so far, among
    // them the cuts of the take N that does not end (the page builder makes one picture per cut of
    // take N). Without the flush, a run stopped while one take was running lost its last 360 KB of
    // records.
    const bool od_flush = std::getenv("CANDU_CUT_DUMP") != nullptr;
    int od_round = 0, od_pass = 0;
    size_t od_op = 0;
    long od_s = -1;
    std::string od_queue = "Q1", od_why = "?";
    std::vector<std::array<long, 4>>
        od_f; // by triangle: vertices, label; label -1: not in the mesh
    std::vector<std::array<double, 2>> od_v;
    bool kc_on = false, kc_buf = false; // CANDU_KEEP_CUT, CANDU_REDO: a trial's dump goes to
    std::string kc_dump; // kc_dump first
    const auto od_ev = [&](const std::string& what) {
        if (!od_o.is_open()) return;
        std::vector<char> seen(od_f.size(), 0);
        std::set<size_t> vs;
        std::string b =
            fmt::format("F {} {} {} {} {} {}\n", od_round, od_queue, od_pass, od_op, od_s, what);
        for (const Tuple& ft : get_faces()) {
            const size_t f = ft.fid(*this);
            const auto t = oriented_tri_vids(f);
            if (f >= od_f.size()) od_f.resize(f + 1, {{0, 0, 0, -1}}), seen.resize(f + 1, 0);
            seen[f] = 1;
            const std::array<long, 4> x{
                {long(t[0]), long(t[1]), long(t[2]), long(m_face_extra[f].label)}};
            for (const size_t v : t) {
                if (v >= od_v.size()) od_v.resize(v + 1, {{1e300, 1e300}});
                if (od_v[v][0] != P(v).x() || od_v[v][1] != P(v).y()) vs.insert(v);
            }
            if (od_f[f] == x) continue;
            od_f[f] = x;
            b += fmt::format("+ {} {} {} {} {}\n", f, x[0], x[1], x[2], x[3]);
        }
        for (size_t f = 0; f < od_f.size(); ++f)
            if (!seen[f] && od_f[f][3] >= 0) od_f[f][3] = -1, b += fmt::format("- {}\n", f);
        for (const size_t v : vs) {
            od_v[v] = {{P(v).x(), P(v).y()}};
            b += fmt::format(
                "V {} {:.17g} {:.17g} {:.9g}\n",
                v,
                P(v).x(),
                P(v).y(),
                (std::sqrt(f2(v).to_double()) - delta) / tol);
        }
        if (kc_on || kc_buf) {
            kc_dump += b;
            return;
        }
        od_o << b;
        if (od_flush) od_o.flush(); // CANDU_CUT_DUMP, dump only
        if (what != "start") return;
        std::set<size_t> in; // the vertices of I's triangles and edges
        for (const Tuple& ft : get_faces())
            if (m_face_extra[ft.fid(*this)].label == 1)
                for (const size_t v : oriented_tri_vids(ft)) in.insert(v);
        for (const Tuple& e : get_edges()) {
            const size_t a = e.vid(*this), c = e.switch_vertex(*this).vid(*this);
            if (m_edge_extra[e.eid(*this)].label != 1) continue;
            const auto fs = get_incident_fids_for_edge(a, c);
            if (std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
                    return m_face_extra[f].label == 1;
                }))
                continue;
            in.insert(a), in.insert(c);
            od_o << fmt::format("I {} {}\n", a, c);
        }
        for (const Tuple& v : get_vertices())
            if (m_vertex_extra[v.vid(*this)].label == 1 && !in.count(v.vid(*this)))
                od_o << fmt::format("I {}\n", v.vid(*this));
    };
    // The split of edge (a, b) at a + from_a (b - a): the gap cut's midpoints and the cut rules'
    // points. The hook places the new vertex as the engine's split does (place_split_vertex_at()):
    // at the double position of that point, or, if a triangle is inverted or flat there, at the
    // exact point, un-rounded. So a piece lies in the simplex it is a piece of up to that rounding.
    const auto split_mid = [&](const size_t a, const size_t b, const Rational& from_a) {
        const int be = band_e(a, b);
        std::vector<std::pair<size_t, int>> beyond; // each face at (a, b): its third vertex, band
        for (const size_t f : get_incident_fids_for_edge(a, b)) {
            for (const size_t c : oriented_tri_vids(f)) {
                if (c != a && c != b) beyond.push_back({c, band_f(f)});
            }
        }
        const Tuple t = edge_tuple(a, b);
        // "A vertex that a split makes ... takes an index larger than that of every other vertex of
        // the mesh" (main.tex, Implementation): m is the first index never used; a split that gave
        // another throws.
        const size_t m = vert_capacity();
        reserve_free_slots(cell_slot_bound(t), 1);
        m_edge_split_mode = EdgeSplitMode::TSplit;
        m_t_split.local().from = a;
        m_t_split.local().fraction = from_a;
        m_t_split.local().new_vertex = size_t(-1);
        std::vector<Tuple> made;
        if (!split_edge(t, made) || vert_capacity() != m + 1 || m_t_split.local().new_vertex != m) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed", a, b);
        }
        m_edge_split_mode = EdgeSplitMode::Midpoint;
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
        od_ev(fmt::format("cut {} {} {} {} {:.9g}", od_why, a, b, m, from_a.to_double()));
    };

    // Framework (Uday 12-17): forbidding governs claims only. A take claims only simplices of
    // D(s), every face allowed, a vertex included; I may hold forbidden simplices (a forbidden
    // curve on A's boundary is in O from the start). Whether claimed triangle fid (label 2) has a
    // face its band forbids, a vertex included, by the config's permission (allowed_*_k(); not
    // the self-touch clause, which is relative to a take vertex). R3 keeps the same rule (the (C)
    // check below), and the round's log counts these triangles. As 3D's, with triangles.
    const auto claimed_forbidden = [&](const size_t fid) {
        if (m_face_extra[fid].label != 2) return false;
        int k = band_f(fid);
        if (k < 0 && nb == 1) k = 0;
        if (k < 0) return false;
        if (!allowed_face_k(k, fid)) return true;
        const auto t = oriented_tri_vids(fid);
        for (size_t j = 0; j < 3; ++j) {
            if (!allowed_edge_k(k, t[j], t[(j + 1) % 3]) || !allowed_vertex_k(k, t[j])) return true;
        }
        return false;
    };
    const auto forbidden_in_O = [&]() {
        size_t n = 0;
        for (const size_t fid : all_fids()) n += claimed_forbidden(fid) ? 1 : 0;
        return n;
    };
    // The shortest edge in units of l_k: of O, and of the edges
    // with an end in O (O and the gaps at it).
    const auto shortest_edges = [&]() {
        double of_o = std::numeric_limits<double>::infinity(), at_o = of_o;
        for (const auto& [a, b] : all_edges()) {
            if (band_v(a) == -1 && band_v(b) == -1) continue;
            const double r = (P(a) - P(b)).norm() / l_term;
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
        o << "<DataArray type=\"Int32\" Name=\"feature\" format=\"ascii\">\n";
        for (const auto& [vs, d] : cells) {
            o << (vs.size() == 1   ? feature_v(vs[0])
                  : vs.size() == 2 ? feature_e(vs[0], vs[1])
                                   : feature_f(fid_of(vs[0], vs[1], vs[2])))
              << "\n";
        }
        o << "</DataArray>\n";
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
    // The rule on the envelope for I: "after a collapse, a swap or a smoothing move, every point of
    // |I| is within env of |I_0|" (main.tex, Implementation). The engine holds a tracked edge in
    // the envelopes around the start of the boundaries whose labels it carries. So the rule holds
    // at an edge of I with a label that no tracked edge off I carries, as every point of that
    // boundary is in |I_0|, and at one between two triangles of I, where f = 0. Any other edge of I
    // (I an intersection or a difference of tags) gets one more label, whose envelope is around the
    // tracked edges of I_0. As 3D's.
    {
        const LabelId l_I = LabelId(m_tag_label_envelopes.size());
        std::vector<char> off(l_I, 0); // per label: a tracked edge off I carries it
        std::vector<Eigen::Vector2i> tube;
        std::vector<Tuple> open;
        for (const bool in_I : {false, true}) {
            for (const Tuple& e : get_edges()) {
                const size_t eid = e.eid(*this);
                if (!m_edge_attribute[eid].m_is_surface_fs || edge_is_offset(eid)) continue;
                if ((m_edge_extra[eid].label == 1) != in_I) continue;
                const LabelIds& ls = m_edge_attribute[eid].labels();
                if (!in_I) {
                    for (const LabelId l : ls) off[l] = 1;
                    continue;
                }
                tube.emplace_back(int(e.vid(*this)), int(e.switch_vertex(*this).vid(*this)));
                const auto fs =
                    get_incident_fids_for_edge(e.vid(*this), e.switch_vertex(*this).vid(*this));
                if (std::any_of(ls.begin(), ls.end(), [&](const LabelId l) { return !off[l]; }) ||
                    std::all_of(fs.begin(), fs.end(), [&](const size_t f) {
                        return m_face_extra[f].label == 1;
                    }))
                    continue;
                open.push_back(e);
            }
        }
        if (!open.empty()) {
            for (const Tuple& e : open) {
                LabelIds ls = m_edge_attribute[e.eid(*this)].labels();
                ls.insert(l_I);
                set_held_labels(m_edge_attribute[e.eid(*this)], ls);
                for (const size_t v : {e.vid(*this), e.switch_vertex(*this).vid(*this)})
                    m_vertex_extra[v].m_boundary_labels.insert(l_I);
            }
            std::vector<Eigen::Vector2d> V(vert_capacity());
            for (size_t i = 0; i < V.size(); ++i) V[i] = P(i);
            std::vector<std::shared_ptr<Envelope>> members;
            for (size_t l = 0; l < l_I; ++l) members.push_back(m_tag_label_envelopes.member(l));
            members.push_back(std::make_shared<Envelope>(/*exact=*/true));
            members.back()->init(V, tube, m_envelope_eps);
            m_tag_label_envelopes.set(std::move(members));
        }
        logger().info(
            "\t[grow] envelope of I: {} of its {} edges in a tube around I_0 of its own",
            open.size(),
            tube.size());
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
    // The tracked features of the input, each with its simplex counts and permission per band (the
    // number is the "feature" cell value of the frames); a forbidden name that names no feature is
    // an error, so a misspelt name cannot leave everything allowed.
    const auto feature_counts = [&]() {
        std::vector<std::array<size_t, 3>> c;
        const auto add = [&](const int id, const int d) {
            if (c.size() <= size_t(id)) c.resize(size_t(id) + 1, {{0, 0, 0}});
            ++c[size_t(id)][size_t(d)];
        };
        for (const size_t fid : all_fids()) add(feature_f(fid), 2);
        for (const auto& [a, b] : all_edges()) add(feature_e(a, b), 1);
        for (const Tuple& t : get_vertices()) add(feature_v(t.vid(*this)), 0);
        c.resize(feature_names.size(), {{0, 0, 0}});
        return c;
    };
    const auto features_json = [&](const std::vector<std::array<size_t, 3>>& c) {
        std::string s;
        for (size_t i = 0; i < feature_names.size(); ++i) {
            std::vector<int> fb;
            for (size_t k = 0; k < nb; ++k) fb.push_back(forbidden_k[k][i]);
            s += fmt::format(
                "{}{{\"id\": {}, \"name\": \"{}\", \"dim\": {}, \"vertices\": {}, \"edges\": {}, "
                "\"faces\": {}, \"forbidden\": [{}]}}",
                i == 0 ? "" : ",\n",
                i,
                feature_names[i],
                feature_dim[i],
                c[i][0],
                c[i][1],
                c[i][2],
                fmt::join(fb, ", "));
        }
        return "[\n" + s + "\n]\n";
    };
    {
        const auto c = feature_counts();
        for (size_t k = 0; k < nb; ++k) {
            for (const std::string& name : forbid_names[k]) {
                if (std::find(feature_names.begin(), feature_names.end(), name) ==
                    feature_names.end()) {
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_allow_contact: no tracked feature is named '{}'; the "
                        "features: {}",
                        name,
                        fmt::join(feature_names, "; "));
                }
            }
        }
        for (size_t i = 0; i < feature_names.size(); ++i) {
            std::string by;
            for (size_t k = 0; k < nb; ++k)
                by += fmt::format(
                    "{}{}",
                    nb == 1 ? "" : fmt::format(" band {}:", k + 1),
                    forbidden_k[k][i] ? " forbidden" : " allowed");
            logger().info(
                "\t[grow] feature {}: {} ({} vertices, {} edges, {} faces):{}",
                i,
                feature_names[i],
                c[i][0],
                c[i][1],
                c[i][2],
                by);
        }
        if (frames) std::ofstream(out + "_grow_features.json") << features_json(c);
    }
    const size_t forbidden_start = forbidden_in_O();
    size_t forbidden_max = 0; // the most forbidden simplices in O after a round
    logger().info(
        "\t[grow] start: delta {:.6g}, tol {:.3g}, l {:.3g}{}, max_rounds {}, the band may touch "
        "itself: {}; {}; topology {}; claimed triangles with a face their band forbids {} (must be "
        "0)",
        delta,
        tol,
        l_term,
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
    // Check: every triangle positively oriented in its exact positions, which are the mesh: "every
    // remeshing operation leaves a mesh" (main.tex, Implementation); zero counts as not positive (a
    // degenerate triangle). A triangle inverted only in the rounding of its corners is no failure:
    // a new vertex whose rounding inverts one keeps its exact point. Read at the vertices made
    // since the last check (every triangle at the first); a failure stops the run, logged with an
    // example.
    bool stopped = false;
    size_t oriented_from = 0;
    const auto positively_oriented = [&](const int r, const size_t b) {
        std::set<size_t> fids;
        for (size_t v = oriented_from; v < vert_capacity(); ++v) {
            if (!tuple_from_vertex(v).is_valid(*this)) continue; // a removed slot
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) fids.insert(fid);
        }
        oriented_from = vert_capacity();
        size_t nx = 0, ex = size_t(-1);
        for (const size_t fid : fids) {
            if (!is_inverted(fid)) continue;
            if (nx++ == 0) ex = fid;
        }
        if (nx == 0) return true;
        const auto vs = oriented_tri_vids(ex);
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
    };
    int round = 0;
    size_t in_two_bands = 0; // claims of a simplex already in a band (must stay 0)
    // A take's counts, summed over a round's takes, and over the run.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        // Restoring (C): gap cuts, and their splits of edges (at the midpoint).
        size_t passes = 0, split_e = 0;
        // Breaking simplices not smaller than l left when the operation runs (after the gap cut),
        // summed over the takes.
        size_t left = 0;
        // Metric cuts, claimed simplices outside D(s) (must be 0).
        size_t cuts = 0, outside_D = 0;
        // Operations not run because the pre-condition still failed after the gap cut.
        size_t no_take = 0;
        // Step 6 S4: releases, their edges split at a root, their edges leaving whole (no root).
        size_t releases = 0;
        // Task GD2D, log only: Rule 1 (purity), the take's
        // candidates dropped (edges of tracked curves, vertices that joined only with them) and
        // the edges and vertices give-ups removed.
        size_t gd_drop_e = 0, gd_drop_v = 0;
        // Task LINKS2D, log only: per side, [0] claims, [1] give-ups. lk_op:
        // operations tested; made; refused by the manifold rule (links) at s; by the manifold rule
        // at another vertex of C only; by the meeting set only.
        std::array<std::array<size_t, 5>, 2> lk_op{};
        size_t cr_cuts = 0; // Task A2: the cut rules' splits (cr_at())
        size_t splits() const { return split_e + cuts + cr_cuts; }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
            split_e += o.split_e;
            left += o.left;
            cuts += o.cuts;
            outside_D += o.outside_D;
            no_take += o.no_take;
            releases += o.releases;
            gd_drop_e += o.gd_drop_e;
            gd_drop_v += o.gd_drop_v;
            for (size_t j = 0; j < 2; ++j) {
                for (size_t i = 0; i < 5; ++i) lk_op[j][i] += o.lk_op[j][i];
            }
            cr_cuts += o.cr_cuts;
        }
    };
    TakeStats run_st;
    size_t left_last = 0; // the last round's TakeStats::left
    size_t gap_opp_cuts = 0; // log only: the edges off s that the gap cuts split
    // The switches of the prototype, read from the environment, 2D and 3D alike, each off when its
    // variable is not set.
    //  CANDU_ONEPASS 1 (default 0): today's two queues, but the Growth phase ends after the first
    //   pass through queue2, and what that pass changes puts nothing into queue1.
    //  CANDU_ONEPASS 2: the pass through queue2 fills queue1 as today; queue1 is then drained once
    //   more, a vertex whose pre-condition fails there goes into no queue, and the Growth phase
    //   ends.
    //  CANDU_CUT_AT_S 1 (default 0; may be set with CANDU_ONEPASS): the cut of an offset growth
    //   operation at s applies the cut rules only to the faces of the d-simplices that contain s,
    //   in passes, until no rule applies to such a face; the d-simplices at s that its own cuts
    //   make are read, the vertices its cuts made add none. Everything else is today's. Diagnostic
    //   (Uday 12-25, "may one operation's cuts travel, or do they stop at the cells at s?").
    const auto u_env = [](const char* name, const int dflt) {
        const char* e = std::getenv(name);
        return e && *e ? std::atoi(e) : dflt;
    };
    // CANDU_REMESH_1253=1 (diagnostic, 2D; unset: today's remeshing, bit for bit; Uday 12-26): the
    // remeshing between Growth phases is PR 1253's (commit 4ce4603ec9, TOpsGrow2d.cpp,
    // remesh_r3()), its functions copied under the switch (r3q_ops(), o_rules_sub_1253(),
    // o_rules_front_1253(), o_rules_link_1253(), r3d_smooth_1253(), the (C) after-check, the swap
    // hook's O test): R3a split, R3b collapse, the quality step on the triangles above stop_energy,
    // R3c swap, R3d smoothing (a within-tol front vertex slides on the level set, projected), the
    // orientation check. Not brought (they read 1253's exit check, which this file does not run):
    // its contact slide (role 3, targets from its exit check) and its after-R3 splits with the
    // sizing halved (at the failing vertices of its exit check that the contact slide left).
    // The Growth phase, the exit test and where the remeshing runs are today's. The rules are
    // written once for 2D and 3D (TOpsGrowR1253.hpp, grow_r1253::); this file calls them.
    const bool r1253 = grow_r1253::switch_on();
    size_t q_C = 0; // CANDU_REMESH_1253: the quality step's splits refused by (C), summed
    size_t smooth_contact_n = 0; // CANDU_REMESH_1253, log: R3d's front vertices off the level set
    size_t smooth_contact_band_n = 0; // CANDU_REMESH_1253, log: of their tries, refused by G'
    size_t collapse_contact_n = 0; // CANDU_REMESH_1253, log: R3b's front edges off the level set
    // CANDU_MT_SWEEP and CANDU_QUEUE_RULE (prototype; unset = no change), as 3D's (TOpsGrow3d.cpp,
    // where the reasons are): an offset growth operation makes root cuts only; the max_tol cuts
    // follow the Q1 / Q2 passes of a Growth phase, one at a time, Growth finished after each.
    const bool u_swp = u_env("CANDU_MT_SWEEP", 0) != 0;
    // CANDU_RISE_CUT (unset = no change): as 3D's: the rise cuts are made in the offset growth
    // operation, before its claim, at the point where f is largest.
    const bool u_rise = u_env("CANDU_RISE_CUT", 0) != 0;
    const bool u_rootn = u_env("CANDU_ROOT_NEAREST", 0) != 0; // as 3D's: the root cut's root
    const bool u_qr = u_env("CANDU_QUEUE_RULE", 0) != 0; // the comment at qr_takes
    // CANDU_KEEP_CUT, _KEEP_WAIT, _KEEP_STOP, _KEEP_SIZE, _REDO, _START_CUT, _UNREACH (prototype;
    // unset = no change): 3D's, one dimension down (TOpsGrow3d.cpp, where the rules and their
    // reasons are). Where 2D differs: only edges are cut, and a fold is at a vertex.
    const bool u_keep = u_swp && u_env("CANDU_KEEP_CUT", 0) != 0;
    const bool u_kwait = u_env("CANDU_KEEP_WAIT", 0) != 0;
    const bool u_kstop = u_env("CANDU_KEEP_STOP", 0) != 0;
    // CANDU_NEARER=1 (unset = no change; 12-27): as 3D's (TOpsGrow3d.cpp): the operations that
    // start at a front vertex off the level set are kept too if they leave other front vertices off
    // the level set, each at least tol nearer to it than that vertex was.
    const bool u_near = u_env("CANDU_NEARER", 0) != 0;
    const bool u_redo = u_env("CANDU_REDO", 0) != 0;
    const bool u_redo_split = u_env("CANDU_REDO", 0) == 1;
    const bool u_scut = u_env("CANDU_START_CUT", 0) != 0;
    const bool u_unr = u_env("CANDU_UNREACH", 0) != 0;
    const bool u_unr2 = u_env("CANDU_UNREACH", 0) == 2; // the comment at un_gap
    const int u_ksize = u_keep ? u_env("CANDU_KEEP_SIZE", 0) : 0;
    bool redo_first = true; // the next Growth phase starts from I
    size_t redo_n = 0;
    std::vector<size_t>
        redo_vs; // the vertices left by the pass just undone, and of the triangles at its folds
    std::set<size_t> kc_vs; // the vertices whose stars the trial may have changed
    std::set<size_t> kc_zone; // the vertices of the triangles at what is cut
    bool kc_wide = false; // the trial also takes the other front vertices off the level set
    std::set<size_t> kc_took; // those it took
    size_t kc_v0 = 0; // the first vertex index of the trial
    const bool u_cutats = u_env("CANDU_CUT_AT_S", 0) == 1;
    // CANDU_CUT_LISTED=1 (with CANDU_CUT_AT_S=1; unset = no change; Uday 12-26): the
    // faces of the d-simplices at s are listed when a pass starts, and every listed face still in
    // the mesh is cut, also one that an earlier cut of the same pass took out of the d-simplices at
    // s. The vertices made add no d-simplices, so an operation still cuts only faces that were at
    // s. Motivation: screw_tip out, max_tol 5 tau: the root cut of the edge from s to a beyond
    // vertex took the triangle opposite s (lowest point 5.49 tau inside, a dip cut due) out of the
    // tets at s; it was passed over, a smaller triangle was cut at the same point instead, and the
    // new vertex was the next s with the same tet: 28 operations at one point, the Growth phase
    // never ended.
    const bool u_listed = u_cutats && u_env("CANDU_CUT_LISTED", 0) == 1;
    const bool u_onepass = u_env("CANDU_ONEPASS", 0) == 1,
               u_thenq1 = u_env("CANDU_ONEPASS", 0) == 2;
    // CANDU_EXIT_AFTER_GROWTH 1 or 2 (default 0, unset = today's exit test; as 3D's): the exit test
    // is read at one place, the end of each Growth phase,
    // before the remeshing (Uday 12-25 17:40). 1 = the first reading of clause 1 (a front vertex
    // off the level set fails when the pre-condition holds); 2 = Uday's correction 12-25 17:40 (it
    // fails when a gap cut is due, i.e. the pre-condition fails). The test and its log are at the
    // exit check below.
    const int u_eag_mode = u_env("CANDU_EXIT_AFTER_GROWTH", 0);
    const bool u_eag = u_eag_mode == 1 || u_eag_mode == 2;
    const bool u_eag2 = u_eag_mode == 2;
    // CANDU_CUT_AT_S, log only (the CUT_AT_S line): per Growth phase, the cuts of offset growth
    // operations (ca_cuts) and those of them whose face (an edge) was in no d-simplex at s
    // when it was cut (ca_off; 0 with the switch); per run, the largest number of cuts in one
    // offset growth operation (ca_max; ca_op counts the take running now), with its round,
    // its s and the largest distance from s to a vertex its cuts made, in delta.
    size_t ca_cuts = 0, ca_off = 0, ca_op = 0, ca_max = 0;
    long ca_max_s = -1;
    int ca_max_round = 0;
    double ca_op_far = 0, ca_max_far = 0;
    // Step 6, the root rule (STEP6_PLAN.md), as 3D's (TOpsGrow3d.cpp says each rule): the metric
    // cut's rule (S2) and the third-edge splits (S3) in the take; R1 skips a past front vertex
    // (the release, S4, removed 12-18 as in 3D); per
    // round, the third-edge splits as 3D's.
    // Task GD2D (12-22): the manuscript's two rules for growth dimension g = d (section "Rules by
    // growth dimension"), as 3D's (TOpsGrow3d.cpp, Task B1), one dimension down. Rule 1 (purity):
    // every simplex of O is a face of a triangle of O. The local growth operation claims triangles
    // only, with their faces; an edge of a tracked curve is not claimed on its own (the take,
    // below). A give-up (release_at()) that removes triangles from O also removes each of their
    // link edges and vertices with label 2 that no triangle of O then contains (a vertex: nor an
    // edge of O, as 3D's), tracked ones included: no skip by feature dimension (3D's committed skip
    // of feature_dim <= 2 is being removed there too). Label 1 (I) is never touched. Why: the claim
    // rule of 12-13 (DESIGN.md row 31) claims curve edges alone, so O contains edges that are faces
    // of no triangle of O, and the manifold rule below cannot hold at a front vertex on such an
    // edge (CONTEXT_growth_rules_for_codim.md, section 5).
    //
    // The manifold rule (ball): a local growth operation at s is made only if, after it,
    // Lk_O(s) is one arc or the whole link. L, the link of s: one edge per triangle at s, the edge
    // opposite s, a circle, closed outside the domain at a vertex of dOmega (gd_circle()). Lk_O(s):
    // the link edges of the triangles at s with label != 0 (as 3D's, which reads the tets with
    // label != 0). The arc test of a set X of edges of L: X = L passes; else X must be non-empty,
    // connected through shared vertices, and so must the rest of L. On a circle that is exactly "X
    // is one arc". 3D's test also asks one fan at each vertex of X; in 2D a vertex of L has at most
    // two edges of L, so that test is always passed and is left out. Take: D u P must pass (D:
    // Lk_O(s); P: the link edges of the triangles to claim). Give-up: the mirror, with U (the link
    // edges of the triangles with label 0 at s) in place of D.
    using GdE = std::array<size_t, 2>; // an edge of L, sorted
    using GdLink = std::map<size_t, GdE>; // per triangle at s (by face id), its link edge
    const auto gd_link = [&](const size_t s) {
        GdLink r;
        for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
            GdE e{{0, 0}};
            size_t i = 0;
            for (const size_t u : oriented_tri_vids(fid))
                if (u != s && i < 2) e[i++] = u;
            std::sort(e.begin(), e.end());
            r[fid] = e;
        }
        return r;
    };
    // All of L: the link edges, and at s on dOmega two edges outside the domain, forbidden, that
    // join the ends of the arc (the vertices in one link edge) to one more vertex. Why: on the arc
    // alone, the test below refuses an X in its middle, whose complement is two pieces there and
    // one piece on the circle.
    const auto gd_circle = [](const GdLink& lk) {
        const size_t outside = size_t(-1); // no vertex of the mesh
        std::set<GdE> A;
        std::map<size_t, size_t> n;
        for (const auto& [f, e] : lk) {
            A.insert(e);
            ++n[e[0]];
            ++n[e[1]];
        }
        for (const auto& [v, k] : n)
            if (k == 1) A.insert(GdE{{v, outside}});
        return A;
    };
    // T connected through shared vertices
    const auto gd_conn = [&](const std::vector<GdE>& T) {
        if (T.empty()) return true;
        std::vector<size_t> p(T.size());
        std::iota(p.begin(), p.end(), size_t(0));
        const std::function<size_t(size_t)> r = [&](const size_t i) {
            return p[i] == i ? i : (p[i] = r(p[i]));
        };
        std::map<size_t, size_t> first;
        for (size_t i = 0; i < T.size(); ++i)
            for (const size_t v : T[i]) {
                const auto [it, ins] = first.insert({v, i});
                if (!ins) p[r(i)] = r(it->second);
            }
        size_t n = 0;
        for (size_t i = 0; i < T.size(); ++i) n += r(i) == i;
        return n == 1;
    };
    // The manifold rule (ball), the arc test: X a subset of A (A: all of L)
    const auto gd_arc = [&](const std::set<GdE>& X, const std::set<GdE>& A) {
        if (X.size() == A.size()) return true;
        if (X.empty()) return false;
        const std::vector<GdE> xv(X.begin(), X.end());
        std::vector<GdE> cv;
        for (const GdE& e : A)
            if (!X.count(e)) cv.push_back(e);
        return gd_conn(xv) && gd_conn(cv);
    };
    // Task LINKS2D (12-22): the manuscript's manifold rule (links) and meeting set
    // (main.tex, sec:onedim and thm:meeting) on every local growth operation, claim or give-up.
    // S and L are O before and after the operation, S the smaller (claim: S before; give-up: S
    // after); C the changed triangles with their faces. The operation is made only if
    //  - the manifold rule (links): in S and in L, for every vertex v of C, Lk_O(v) is an arc, the
    //    whole circle, or empty, and empty only if v is not in O or is a point of I in no triangle
    //    of O. Lk_O(v) holds the link edges of the triangles of O at v and every vertex x with the
    //    edge (v, x) in O; such an x in no link edge (an edge of O in no triangle of O) is a point,
    //    which is not a 1-ball: the rule refuses. Failure that motivated it: a give-up at s
    //    that passes at s and turns the link of another vertex into two arcs (a strip one
    //    triangle thick, give up (0,0),(1,0),(0,1) at s = (0,0): the link of (0,1) splits).
    //  - unless O may touch itself (self_touch), the meeting set C n S is contractible: the
    //    inclusion of S in L is then a homotopy equivalence (Theorem 3, thm:meeting). In 2D C n S
    //    holds no triangle, so it is a graph: contractible iff non-empty, connected and
    //    V - E = 1. Failure that motivated it: the give-up of the two triangles on the edge from s
    //    across that strip splits O while every link stays an arc.
    // The full test runs on every operation, claims included (no shortcut at s: it is exact only
    // when O satisfies the manifold rule everywhere before, which inputs with curves of I break).
    // The test reads the two states only; the state after is an overlay of the changed labels on
    // the current ones (LkState), and what is written is exactly that state. Lk_O(v) for v != s
    // reads Cl St(v), one ring outside Cl St(s), and writes nothing there.
    // "The topological offset does not use the option of partial operations (Implementation): each
    // claim and each give-up of the offset growth operation is made in full or not at all"
    // (main.tex, sec:offset): a refused set changes nothing.
    logger().info("\t[grow] WMTK_GROW_RULES 1 (LINKS_ILOW 1, GAP_ALLDIM 1)");
    const auto low_e = [&](const size_t a, const size_t b) {
        if (m_edge_extra[eid_of(a, b)].label != 1) return false;
        for (const size_t f : get_incident_fids_for_edge(a, b))
            if (m_face_extra[f].label == 1) return false;
        return true;
    };
    const auto low_v = [&](const size_t v) {
        if (m_vertex_extra[v].label != 1) return false;
        for (const size_t y : link(v))
            if (low_e(v, y)) return true;
        return false;
    };
    struct LkState
    {
        std::set<size_t> f_off, f_on, v_off, v_on;
        std::set<GdE> e_off, e_on;
    };
    const auto lk_ekey = [](const size_t a, const size_t b) {
        return GdE{{std::min(a, b), std::max(a, b)}};
    };
    const auto ov_f = [&](const LkState& o, const size_t f) {
        return o.f_on.count(f) > 0 || (inO_f(f) && o.f_off.count(f) == 0);
    };
    const auto ov_e = [&](const LkState& o, const size_t a, const size_t b) {
        const GdE e = lk_ekey(a, b);
        return o.e_on.count(e) > 0 || (inO_e(a, b) && o.e_off.count(e) == 0);
    };
    const auto ov_v = [&](const LkState& o, const size_t v) {
        return o.v_on.count(v) > 0 || (inO_v(v) && o.v_off.count(v) == 0);
    };
    // Lk_{O_k}(v) in state o: 0 empty, 1 an arc or the circle, 2 neither.
    const auto lk_shape = [&](const LkState& o, const size_t v) {
        const GdLink lk = gd_link(v);
        std::set<GdE> X;
        for (const auto& [f, e] : lk)
            if (ov_f(o, f)) X.insert(e);
        return X.empty() ? 0 : gd_arc(X, gd_circle(lk)) ? 1 : 2;
    };
    // The manifold rule (links) at v in state o: Lk_{O_k}(v) is empty, an arc or the circle; every
    // vertex of I_{<k} passes.
    const auto lk_rule2 = [&](const LkState& o, const size_t v) {
        return low_v(v) || lk_shape(o, v) != 2;
    };
    // The meeting set C n S of the changed triangles T, S as an overlay: no triangle of T is in S,
    // so C n S is a graph; contractible iff non-empty, connected and V - E = 1.
    const auto lk_meet = [&](const std::vector<size_t>& T, const LkState& S) {
        std::set<size_t> vs;
        std::set<GdE> es;
        for (const size_t f : T) {
            const auto t = oriented_tri_vids(f);
            for (size_t i = 0; i < 3; ++i) {
                if (ov_v(S, t[i])) vs.insert(t[i]);
                if (ov_e(S, t[i], t[(i + 1) % 3])) es.insert(lk_ekey(t[i], t[(i + 1) % 3]));
            }
        }
        if (vs.empty() || vs.size() != es.size() + 1) return false;
        std::map<size_t, size_t> p;
        for (const size_t v : vs) p[v] = v;
        const std::function<size_t(size_t)> r = [&](const size_t i) {
            return p[i] == i ? i : (p[i] = r(p[i]));
        };
        for (const GdE& e : es) p[r(e[0])] = r(e[1]);
        size_t n = 0;
        for (const size_t v : vs) n += r(v) == v;
        return n == 1;
    };
    // The state after the operation at s that changes the triangles T. Claim:
    // T and their faces not in O (the take's claim(); under Rule 1 nothing else is claimed).
    // Give-up: T; each edge (s, y) and s when no triangle of O is left on them (release_at()'s
    // writes); Rule 1 (purity): each link edge of T with label 2 and no triangle of O left, each
    // link vertex of T with label 2 and no triangle or edge of O left. Label 1 (I) never leaves
    // (release_at() throws on it).
    const auto lk_after = [&](const size_t s, const std::vector<size_t>& T, const bool claim) {
        LkState o;
        if (claim) {
            for (const size_t f : T) {
                o.f_on.insert(f);
                const auto t = oriented_tri_vids(f);
                for (size_t i = 0; i < 3; ++i) {
                    if (!ov_v(o, t[i])) o.v_on.insert(t[i]);
                    if (!ov_e(o, t[i], t[(i + 1) % 3]))
                        o.e_on.insert(lk_ekey(t[i], t[(i + 1) % 3]));
                }
            }
            return o;
        }
        for (const size_t f : T) {
            o.f_on.erase(f);
            if (inO_f(f)) o.f_off.insert(f);
        }
        const auto off_e = [&](const size_t a, const size_t b) {
            o.e_on.erase(lk_ekey(a, b));
            if (inO_e(a, b) && m_edge_extra[eid_of(a, b)].label != 1) o.e_off.insert(lk_ekey(a, b));
        };
        const auto off_v = [&](const size_t v) {
            o.v_on.erase(v);
            if (inO_v(v) && m_vertex_extra[v].label != 1) o.v_off.insert(v);
        };
        bool s_left = true;
        for (const size_t f : get_one_ring_fids_for_vertex(s)) s_left = s_left && !ov_f(o, f);
        for (const size_t y : link(s)) {
            if (!ov_e(o, s, y)) continue;
            bool kept = false;
            for (const size_t f : get_incident_fids_for_edge(s, y)) kept = kept || ov_f(o, f);
            if (!kept) off_e(s, y);
        }
        if (s_left) off_v(s);
        std::set<GdE> le;
        std::set<size_t> lv;
        for (const size_t f : T) {
            GdE e{{0, 0}};
            size_t i = 0;
            for (const size_t u : oriented_tri_vids(f))
                if (u != s && i < 2) e[i++] = u;
            std::sort(e.begin(), e.end());
            le.insert(e);
            lv.insert(e.begin(), e.end());
        }
        for (const GdE& e : le) {
            if (m_edge_extra[eid_of(e[0], e[1])].label != 2 || !ov_e(o, e[0], e[1])) continue;
            bool kept = false;
            for (const size_t f : get_incident_fids_for_edge(e[0], e[1])) kept = kept || ov_f(o, f);
            if (!kept) off_e(e[0], e[1]);
        }
        for (const size_t v : lv) {
            if (m_vertex_extra[v].label != 2 || !ov_v(o, v)) continue;
            bool kept = false;
            for (const size_t f : get_one_ring_fids_for_vertex(v)) kept = kept || ov_f(o, f);
            for (const size_t y : link(v)) kept = kept || ov_e(o, v, y);
            if (!kept) off_v(v);
        }
        return o;
    };
    // The operation at s that claims or gives up the triangles T, in full or not at all: true if it
    // is made, with o the state after it (o is empty before: the labels as they are). Counts into
    // side j of st (0 claim, 1 give-up): refused by the manifold rule (links) at s, by the manifold
    // rule at another vertex of C only, by the meeting set only (tested only when O may not touch
    // itself).
    const auto lk_operation = [&](const size_t s,
                                  const std::vector<size_t>& T,
                                  const bool claim,
                                  const bool self,
                                  TakeStats& st,
                                  LkState& o) {
        const size_t j = claim ? 0 : 1;
        auto& c = st.lk_op[j];
        ++c[0];
        const LkState after = lk_after(s, T, claim);
        // The manifold rule: "An operation at s is made only if, after it, ... The manifold rule
        // reads only the state after the operation, so it is the same for claims and give-ups"
        // (main.tex, sec:onedim). The state before is not read; the meeting set is taken in the
        // smaller state.
        const auto refused = [&]() -> size_t {
            if (!lk_rule2(after, s)) return 2;
            std::set<size_t> vs;
            for (const size_t f : T)
                for (const size_t u : oriented_tri_vids(f))
                    if (u != s) vs.insert(u);
            for (const size_t v : vs)
                if (!lk_rule2(after, v)) return 3;
            return !self && !lk_meet(T, claim ? LkState() : after) ? 4 : 0;
        };
        const size_t w = refused();
        ++c[w == 0 ? 1 : w];
        if (w != 0) return false;
        o = after;
        return true;
    };
    // The cut rules (main.tex, sec:offset, "Cut rules"; for d = 2 on edges alone), one band:
    //   1 root: "an edge with an inside end and a beyond end is cut at a point r with
    //     |f(r) - delta| <= tau'";
    //   2 rise: "a simplex with no beyond vertex and a point with f >= delta + max_tol is cut at
    //     such a point";
    //   3 dip: "a simplex with no inside vertex and a point with f <= delta - max_tol is cut at
    //     such a point".
    // Where the rise and the dip rule both apply "either may cut it": the rise rule does. "The
    // tests of the cut rules are decided exactly, with no tolerance ... and when a rule applies it
    // cuts at a rational point (lem:exact-edge)" (Implementation): the tests read the exact
    // positions and f^2, the new vertex is at that point, rounded (split_mid()), and a rule that
    // applies and finds no point throws (TOpsGrowExact.hpp). The tests are closed: with > in place
    // of >= a fair order need not end where the largest f on an edge is exactly delta + max_tol
    // (thm:cuts-finite). The rules act on the edges of the triangles at s, in O or not, tracked or
    // not: a tracked edge's halves keep its tags and labels (split_mid()).
    // cr_test(): the rule that applies to edge e, 0 if none, and the rise's or the dip's cut. The
    // answer depends on the ends' positions alone, so it is kept with their ids (vf()); cr_at()
    // reads the edges of a star again at every step near it.
    struct CrT
    {
        int rule = 0;
        grow_exact::Cut cut; // t from the edge's first end
    };
    struct CrKept
    {
        std::array<size_t, 2> at{};
        CrT t;
    };
    std::map<std::array<size_t, 2>, CrKept> cr_memo;
    const auto cr_run = [&](const VtxF& a, const VtxF& b) {
        CrT t;
        const Vector3r pa = grow_exact::lift(a.p), pb = grow_exact::lift(b.p);
        if (a.side != b.side && a.side != grow_exact::Side::OnLevelSet &&
            b.side != grow_exact::Side::OnLevelSet) {
            t.rule = 1;
        } else if (const auto x = grow_exact::rise_on_edge(I0, pa, pb, a.f2, b.f2, cp)) {
            t = {2, *x};
        } else if (const auto y = grow_exact::dip_on_edge(I0, pa, pb, a.f2, b.f2, cp)) {
            t = {3, *y};
        }
        return t;
    };
    const auto cr_test = [&](const std::array<size_t, 2>& e) -> const CrT& {
        const VtxF &a = vf(e[0]), &b = vf(e[1]);
        CrKept& k = cr_memo[e];
        const std::array<size_t, 2> at{{a.id, b.id}};
        if (k.at != at) k = {at, cr_run(a, b)};
        return k.t;
    };
    // Whether a rule applies to an edge of triangle f, kept with the ids of its vertices (vf()),
    // which name their positions: the answer depends on nothing else. cr_at() lists only the edges
    // of triangles for which it is true; an edge to which a rule applies is in such a triangle, so
    // every pass lists the same edges. As 3D's cu_tet().
    struct CrTri
    {
        std::array<size_t, 3> at{};
        bool cut = false;
    };
    std::vector<CrTri> cr_tri_memo; // by triangle
    const auto cr_tri = [&](const size_t f) {
        const auto t = oriented_tri_vids(f);
        const std::array<size_t, 3> at{{vf(t[0]).id, vf(t[1]).id, vf(t[2]).id}};
        if (f >= cr_tri_memo.size()) cr_tri_memo.resize(f + 1);
        if (cr_tri_memo[f].at != at)
            cr_tri_memo[f] = {
                at,
                cr_test(ekey(t[0], t[1])).rule != 0 || cr_test(ekey(t[1], t[2])).rule != 0 ||
                    cr_test(ekey(t[2], t[0])).rule != 0};
        return cr_tri_memo[f].cut;
    };
    // Per round (log): steps that ran the rules, cuts per rule, of them edges of tracked curves and
    // of them the domain wall (an edge in one triangle).
    struct CrRound
    {
        size_t calls = 0, tracked = 0, wall = 0;
        std::array<size_t, 3> cut{};
    };
    CrRound cr_r;
    // The point of the edge where f is largest (floating point, searched from tb on), and f - delta
    // there.
    const auto kc_top = [&](const std::array<size_t, 2>& e,
                            double tb) { // largest f - delta on e found from tb on, and where
        const Vector2d a = P(e[0]), u = P(e[1]) - a;
        const auto f = [&](const double t) { return dist_k(0, a + t * u) - delta; };
        double d = f(tb);
        for (int i = 1; i < 32; ++i)
            if (const double x = f(i / 32.); x > d) d = x, tb = i / 32.;
        double tm = tb;
        const double g = 0.6180339887498949;
        double lo = std::max(0., tb - 1. / 32), hi = std::min(1., tb + 1. / 32);
        double t1 = hi - g * (hi - lo), t2 = lo + g * (hi - lo), f1 = f(t1), f2 = f(t2);
        for (int i = 0; i < 20; ++i) {
            if (f1 > d) d = f1, tm = t1;
            if (f2 > d) d = f2, tm = t2;
            if (f1 < f2)
                lo = t1, t1 = t2, f1 = f2, t2 = lo + g * (hi - lo), f2 = f(t2);
            else
                hi = t2, t2 = t1, f2 = f1, t1 = hi - g * (hi - lo), f1 = f(t1);
        }
        return std::pair<double, double>(d, tm);
    };
    // Cuts edge e, to which a rule applies.
    // t_at (CANDU_MT_SWEEP): the cut point from e[0], in place of the rule's.
    const auto cr_apply = [&](const std::array<size_t, 2>& e, const Rational* t_at = nullptr) {
        const CrT t = cr_test(e);
        if (t.rule == 0)
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the cut of edge ({}, {}), to which no rule applies",
                e[0],
                e[1]);
        ++cr_r.cut[size_t(t.rule - 1)];
        if (feature_dim[size_t(feature_e(e[0], e[1]))] == 1) {
            ++cr_r.tracked;
            cr_r.wall += get_incident_fids_for_edge(e[0], e[1]).size() == 1;
        }
        const VtxF &a = vf(e[0]), &b = vf(e[1]);
        Rational top = t.rule > 1 ? t.cut.t : Rational(0);
        if (!t_at && t.rule == 2 && u_rise) { // at the largest f, if the rule allows that point
            const Rational y(kc_top(e, top.to_double()).second);
            if (Rational(0) < y && y < Rational(1) &&
                grow_exact::f_ge(
                    I0.sq_dist(Vector2r(a.p + (b.p - a.p) * y)),
                    cp.delta + cp.max_tol))
                top = y;
        }
        const Rational from_a = t_at         ? *t_at
                                : t.rule > 1 ? top
                                             : grow_exact::root_on_edge(
                                                   I0,
                                                   grow_exact::lift(a.p),
                                                   grow_exact::lift(b.p),
                                                   a.f2,
                                                   b.f2,
                                                   cp,
                                                   u_rootn)
                                                   ->t;
        od_why = t.rule == 1 ? "root" : t.rule == 2 ? "rise" : "dip";
        split_mid(e[0], e[1], from_a);
    };
    // The cut of the offset growth operation at s; the cuts made. main.tex, sec:offset, Cut: "It
    // cuts the faces of dimension 1 to d - 1 of the d-simplices at s and of the d-simplices at the
    // vertices that its cuts made, whether in O or not, by the cut rules below, in passes: each
    // pass lists, at its start and lower dimensions first, the faces to which a rule applies while
    // the same rule applies to none of their faces, and cuts each that is still in the mesh; the
    // passes repeat until no rule applies to such a face." For d = 2 the faces are the edges, whose
    // own faces are vertices, to which no rule applies. An edge listed at a pass's start and still
    // in the mesh is unchanged, so the rule still applies when it is cut.
    const auto cr_at = [&](const size_t s) {
        ++cr_r.calls;
        std::vector<size_t> at{s}; // s and the vertices that the step's cuts made
        size_t n = 0;
        for (int pass = 1;; ++pass) {
            std::set<std::array<size_t, 2>> faces;
            for (const size_t v : at)
                for (const size_t f : get_one_ring_fids_for_vertex(v)) {
                    if (!cr_tri(f)) continue; // no rule applies to an edge of it
                    const auto t = oriented_tri_vids(f);
                    for (size_t j = 0; j < 3; ++j) faces.insert(ekey(t[j], t[(j + 1) % 3]));
                }
            std::vector<std::array<size_t, 2>> listed;
            for (const auto& e : faces) {
                const int r_ = cr_test(e).rule;
                if (r_ == 1 || (r_ > 1 && !u_swp) || (r_ == 2 && u_rise)) // CANDU_MT_SWEEP
                    listed.push_back(e);
            }
            if (listed.empty()) break;
            size_t made = 0;
            for (const auto& e : listed) {
                if (!tuple_from_vertex(e[0]).is_valid(*this) ||
                    !tuple_from_vertex(e[1]).is_valid(*this) || !try_tuple_from_edge(e).has_value())
                    continue;
                // Whether e is still an edge of a triangle at s (a split of another edge of its
                // triangle can take it out of St(s)); with CANDU_CUT_AT_S, without
                // CANDU_CUT_LISTED, such an edge is passed over, and the next pass reads St(s)
                // again.
                const bool at_s = e[0] == s || e[1] == s || [&] {
                    for (const size_t f : get_incident_fids_for_edge(e[0], e[1])) {
                        const auto vs = oriented_tri_vids(f);
                        if (vs[0] == s || vs[1] == s || vs[2] == s) return true;
                    }
                    return false;
                }();
                if (!at_s && u_cutats && !u_listed) continue;
                ca_off += !at_s; // CANDU_CUT_AT_S, log only
                if (!u_cutats) at.push_back(vert_capacity()); // the vertex that the split makes
                cr_apply(e);
                ++made;
            }
            n += made;
            if (made == 0) // a listed edge is cut unless a cut before it in the pass split it
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: the cut at {}: a pass listed edges and cut none",
                    s);
            if (pass >= 1000)
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules: the step at {} made a cut in "
                    "each of 1000 passes (a cycle)",
                    s);
        }
        return n;
    };
    // The tracked curves (feature dimension 1, the domain wall included): per curve, components and
    // V - E, which a split keeps (it adds one vertex and one edge to its curve); read at the start
    // and in each CUTS1 line, which counts the curves where they differ (must be 0).
    const auto cr_curves = [&]() {
        std::map<int, std::vector<std::array<size_t, 2>>> by;
        for (const auto& [a, b] : all_edges()) {
            const int c = feature_e(a, b);
            if (feature_dim[size_t(c)] == 1) by[c].push_back({{a, b}});
        }
        std::map<int, std::pair<size_t, int64_t>> r;
        for (const auto& [c, es] : by) {
            std::map<size_t, size_t> parent;
            for (const auto& e : es)
                for (const size_t v : e) parent.emplace(v, v);
            const auto find = [&](size_t x) {
                while (parent.at(x) != x) x = parent.at(x) = parent.at(parent.at(x));
                return x;
            };
            size_t comp = parent.size();
            for (const auto& e : es) {
                const size_t x = find(e[0]), y = find(e[1]);
                if (x != y) parent.at(x) = y, --comp;
            }
            r[c] = {comp, int64_t(parent.size()) - int64_t(es.size())};
        }
        return r;
    };
    // "A d-simplex is large if its size is at least l" (main.tex, sec:termination), decided
    // exactly.
    const auto large = [&](const size_t fid) {
        const auto t = oriented_tri_vids(fid);
        return grow_exact::size_sign(
                   std::array<Vector2r, 3>{
                       {m_vertex_attribute[t[0]].pos(),
                        m_vertex_attribute[t[1]].pos(),
                        m_vertex_attribute[t[2]].pos()}},
                   l_exact) >= 0;
    };
    // The take at front vertex s of band k. It reads and changes only Cl St(s). mode:
    // TAKE_NO_SPLIT (s from Q1): if the pre-condition fails at s (breaking(), below), nothing
    // happens and it returns false; TAKE_RESTORED (s from Q2): the gap cut, then no operation if
    // the pre-condition still fails. claimed_vs gets the vertices of the claimed simplices.
    // TAKE_CHECK (the exit test and the log): nothing happens; it returns whether the pre-condition
    // fails at s. TAKE_GAP: the gap cut alone, if one is due; whether it was made.
    enum TakeMode { TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK, TAKE_GAP };
    // The fold vertices among vs, read exactly as count_folds() reads one vertex: the live front
    // edges at it with a normal out of the band, exactly two of them, sorted by fold_test().
    const auto nf_folds = [&](const std::vector<size_t>& vs) {
        std::set<size_t> out;
        for (const size_t v : vs) {
            std::set<size_t> xs;
            for (const size_t fid : get_one_ring_fids_for_vertex(v))
                for (const size_t u : oriented_tri_vids(fid))
                    if (u != v) xs.insert(u);
            std::vector<std::pair<std::array<size_t, 2>, Vector2d>> es;
            for (const size_t x : xs) {
                const Tuple e = edge_tuple(v, x);
                if (!edge_is_offset_surface_live(e)) continue;
                const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
                Vector2d n;
                if (!front_edge_out_normal(a, b, n)) continue;
                es.push_back({{{a, b}}, n});
            }
            if (es.size() != 2) continue;
            const auto field_angle = [&](const int q) {
                const auto& ev = es[size_t(q)].first;
                return front_edge_field_angle(ev[0], ev[1]);
            };
            if (fold_test(
                    es[0].second,
                    es[1].second,
                    field_angle,
                    m_offset_params.foldover_angle) == FoldTest::fold)
                out.insert(v);
        }
        return out;
    };
    const auto take = [&](const size_t s,
                          TakeStats& st,
                          const TakeMode mode,
                          std::vector<size_t>& claimed_vs) -> bool {
        ca_op = 0, ca_op_far = 0; // CANDU_CUT_AT_S, log only
        const int k = band_v(s);
        const auto within = [&](const size_t v) { return !beyond(v); };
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
            [&](const size_t v) { return !forb_v(v); },
            ds_e,
            [&](const size_t f) {
                const auto vs = oriented_tri_vids(f);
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
            Breaking br;
            const bool forb_s = forb_v(s);
            for (const size_t x : link(s)) { // the edges (s, x)
                const bool forb_x = forb_v(x);
                if (!(forb_s || forb_x) || forb_e(s, x)) continue;
                const auto fs = get_incident_fids_for_edge(s, x);
                if (std::none_of(fs.begin(), fs.end(), large)) continue;
                ++br.n;
                br.ws.insert(x);
            }
            for (const size_t f : get_one_ring_fids_for_vertex(s)) { // the triangles (s, x, y)
                if (forb_f(f)) continue;
                std::array<size_t, 2> xy;
                size_t j = 0;
                for (const size_t v : oriented_tri_vids(f)) {
                    if (v != s) xy[j++] = v;
                }
                const auto [x, y] = xy;
                const bool through = forb_s || forb_e(s, x) || forb_e(s, y);
                const bool forb_x = forb_v(x), forb_y = forb_v(y), forb_xy = forb_e(x, y);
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
                od_why = "gap";
                for (const size_t w : br.ws) split_mid(s, w, half);
                for (const auto& [a, b] : br.opp) split_mid(a, b, half);
                ++st.passes;
                st.split_e += br.ws.size() + br.opp.size();
                gap_opp_cuts += br.opp.size();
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
        const size_t ca_vc0 = vert_capacity();
        const size_t n = cr_at(s);
        st.cr_cuts += n;
        // CANDU_CUT_AT_S, log only: the cuts of this offset growth operation, and how far from s
        // the vertices they made lie (a cut makes one vertex, with the next index).
        ca_cuts += n;
        ca_op += n;
        for (size_t v = ca_vc0; v < vert_capacity(); ++v)
            if (tuple_from_vertex(v).is_valid(*this))
                ca_op_far = std::max(ca_op_far, (P(v) - P(s)).norm() / delta);
        if (ca_op > ca_max)
            ca_max = ca_op, ca_max_s = long(s), ca_max_round = round, ca_max_far = ca_op_far;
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
                    feature_dim[size_t(feature_e(s, x))] == 1) {
                    // Rule 1 (purity): nothing below a triangle is claimed alone
                    gd_dropped.push_back({std::min(s, x), std::max(s, x)});
                    continue;
                }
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
                const auto vs = oriented_tri_vids(f);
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
            for (const size_t fid : get_one_ring_fids_for_vertex(s))
                if (inO_f(fid) && m_face_extra[fid].label != 1 && Ds.f(fid)) gv.push_back(fid);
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
            for (const size_t f : gv_o.f_off) {
                m_face_extra[f].label = 0;
                fband.erase(fkey(f));
            }
            for (const GdE& e : gv_o.e_off) {
                m_edge_extra[eid_of(e[0], e[1])].label = 0;
                eband.erase(ekey(e[0], e[1]));
            }
            for (const size_t v : gv_o.v_off) {
                m_vertex_extra[v].label = 0;
                set_vband(v, -1);
            }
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
        od_ev("claim");
        for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
        return true;
    };
    // A front vertex: a vertex of O whose star holds a simplex in no band. A vertex of O on dOmega
    // is one whatever its star, as the outside of the domain is forbidden (the comment at I0). The
    // engine's box sides tell dOmega: the domain is a box (require_box_boundary()).
    const auto on_front = [&](const size_t v) {
        if (band_v(v) < 0) return false;
        if (vertex_is_on_domain_boundary(v)) return true;
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
            if (band_f(fid) < 0) return true;
        }
        for (const size_t u : link(v)) {
            if (band_e(v, u) < 0) return true;
        }
        return false;
    };
    // The round (R1 and R2, below): the two queues of main.tex, Implementation. queue1 (Q1) starts
    // with the front and holds the vertices where the operation runs if the pre-condition holds,
    // queue2 (Q2) those where it does not; each is taken by the smallest f first, compared through
    // f^2, then by the vertex index. Why every operation that can run without a gap cut runs
    // before any gap cut: in the scene at delta 1.0, round 1, take 6
    // (runs_12-13/C_frames/takes5_6_red_green.png), (x, s, w) broke (C) at s = 90 but lay in D(w)
    // for w = 256, which had joined O at take 3 of the same round and so waited for round 2; the
    // restoring pass at s left pieces no take could claim, and the slit grew from them. Claimed
    // first by w, (x, s, w) puts x in Cl St_O(s), and s claims (x, s, y) with no split.
    // Remeshing between rounds (12-13). A round: R1 and R2; then the exit test's conditions on
    // Growth's work; then R3, in every round; then the exit test's quality clause. R3 is the
    // remeshing of the whole mesh at the old loop's target length l s (TOpsLoop2d.cpp,
    // t_ops_loop()): length splits (R3a), length collapses (R3b), swaps (R3c) and one smoothing
    // pass (R3d), below. The round logs how many front vertices break (C) with a simplex not
    // smaller than l_k after R3. One entry only: R3 changes O's simplices through the engine's
    // operations, which carry the labels (membership in O) but not the band maps.
    if (nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the growth loop takes one entry only");
    logger().info(
        "\t[grow] CUTS switches: WMTK_GROW_CUTS rules, WMTK_GROW_CUTS_FAIR 0; tau {:.6g}, "
        "tau' {:.6g}, max_tol {:.6g}",
        tol,
        m_offset_params.t_ops_grow_tau_prime,
        max_tol);
    // settle_mark: the tested points of the exit test's max_tol clause, "the front vertices, and
    // optionally the midpoints of the front edges or the centroids of the front faces" (main.tex,
    // Implementation): "vertex", "edge" or "face". For d = 2 the front has no faces. As 3D's.
    // The spec's default, "vertex_edge", is the offset loop's, so a growth config must set the key.
    const std::string& mark = m_offset_params.settle_mark;
    const int settle_level = mark == "vertex" ? 0 : mark == "edge" ? 1 : mark == "face" ? 2 : -1;
    if (settle_level < 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: settle_mark is \"vertex\", \"edge\" or \"face\" in the "
            "growth loop, not \"{}\"; a growth config must set it (the default, "
            "\"vertex_edge\", is the offset loop's)",
            mark);
    // R3 runs on the engine's passes under the engine's rules for the tracked features (the
    // tubes, the point ball), with the loop's own rules (O, the level set, (C)) as the passes'
    // hooks, as 3D's (TOpsGrow3d.cpp, which says what measured each in 3D); each rule below says
    // what measured it in 2D (the 65 2D cases at max_rounds 100, each rule on the ones before it).
    // 2D has no counterpart of 3D's hold of every tracked face: MEASURED, at no R3 phase a tracked
    // edge with no envelope in the loop or outside its labels' envelopes (up to 1111 tracked
    // edges a case): a region edge the front lies along keeps its class and its tubes
    // (surface_envelope_for_edge()). Nor of 3D's surface flip (2D swaps no tracked edge).
    // A triangle's AMIPS (2 when equilateral), MAX_ENERGY when flat or inverted in doubles, as the
    // old loop reads it (t_ops_loop(), amips_q()).
    const auto amips_q = [&](const std::array<size_t, 3>& vs) { return get_quality(vs); };
    // s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
    const auto sizing = [&](const size_t a, const size_t b) {
        return 0.5 *
               (m_vertex_attribute[a].m_sizing_scalar + m_vertex_attribute[b].m_sizing_scalar);
    };
    const double fdelta = deltas[0], ftol = tols[0]; // the one entry's
    // The edges of the tracked curves (the envelope check, below), and R3's substructure for O and
    // for I ("the substructure of I, defined as that of O with I in place of O", main.tex,
    // Implementation): the edges of the complex in at most one of its triangles (its boundary, the
    // domain wall included, and its one-dimensional parts). of_i: I, the label 1, else O, any
    // label.
    const auto curve_e = [&](const size_t a, const size_t b) {
        return feature_dim[size_t(feature_e(a, b))] == 1;
    };
    const auto in_c = [](const bool of_i, const int label) {
        return of_i ? label == 1 : label != 0;
    };
    const auto sub_edge = [&](const bool of_i, const size_t a, const size_t b) {
        if (!in_c(of_i, m_edge_extra[eid_of(a, b)].label)) return false;
        size_t n = 0;
        for (const size_t f : get_incident_fids_for_edge(a, b))
            n += in_c(of_i, m_face_extra[f].label);
        return n <= 1;
    };
    // The engine's substructure link condition (TriMesh::substructure_link_condition(), after
    // Vivodtzev et al.) with the substructure given by in_sub(x, y) on edges. The engine's own
    // reads its tracked edges (edge_is_on_surface(): outside t_ops_loop() the stored tracking of
    // the input partition), which are neither the tracked curves (the domain wall, an edge with
    // one triangle, is a curve here and is untracked there) nor O. For the collapse of (u, v):
    // refused if the edge is in the substructure less than both ends are (order: 0 on no edge of
    // it, 1 on two, 2 otherwise); else it needs Lk(u) ∩ Lk(v) = Lk(u, v) in the mesh coned at a
    // dummy vertex w over the substructure, and Lk(u) ∩ Lk(v) empty in the substructure.
    const auto sub_link_ok = [&](const size_t u, const size_t v, const auto& in_sub) {
        const auto sub_of = [&](const size_t x) {
            std::vector<size_t> n;
            for (const size_t y : link(x)) {
                if (in_sub(x, y)) n.push_back(y);
            }
            return n; // sorted, as link() is
        };
        const auto order = [](const size_t n) { return n == 0 ? 0 : n == 2 ? 1 : 2; };
        const std::vector<size_t> nu = sub_of(u), nv = sub_of(v);
        const int eo = in_sub(u, v) ? 1 : 0;
        if (eo < order(nu.size()) && eo < order(nv.size())) return false;
        // The substructure's links, also the coned mesh's edges (w, x).
        for (const size_t x : nu) {
            if (std::binary_search(nv.begin(), nv.end(), x)) return false;
        }
        // The mesh's link edges.
        const auto opposite = [&](const size_t f, const size_t x) {
            std::array<size_t, 2> e{{0, 0}};
            int j = 0;
            for (const size_t y : oriented_tri_vids(f)) {
                if (y != x) e[size_t(j++)] = y;
            }
            return ekey(e[0], e[1]);
        };
        std::set<std::array<size_t, 2>> lk_u;
        for (const size_t f : get_one_ring_fids_for_vertex(u)) lk_u.insert(opposite(f, u));
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            if (lk_u.count(opposite(f, v))) return false;
        }
        // The link vertices: w is in both links iff both ends are on the substructure, and in
        // Lk(u, v) iff the edge is in it.
        if (!nu.empty() && !nv.empty() && eo == 0) return false;
        const std::vector<size_t> lu = link(u), lv = link(v);
        std::vector<size_t> common, lk_e;
        std::set_intersection(
            lu.begin(),
            lu.end(),
            lv.begin(),
            lv.end(),
            std::back_inserter(common));
        for (const size_t f : get_incident_fids_for_edge(u, v)) {
            for (const size_t x : oriented_tri_vids(f)) {
                if (x != u && x != v) lk_e.push_back(x);
            }
        }
        std::sort(lk_e.begin(), lk_e.end());
        return common == lk_e;
    };
    // A simplex made of two (a collapse's merged vertex or edge) is in I if either was, else in O
    // if either was: the collapse's image of I and of O, each a complex again.
    const auto merge_label = [](const int x, const int y) {
        return x == 1 || y == 1 ? 1 : x != 0 || y != 0 ? 2 : 0;
    };
    struct RemeshStats
    {
        size_t splits = 0, collapses = 0, short_left = 0, swaps = 0;
        // R3b's refusals by the loop's rules, over its pass (the collapse hooks count them): O (a
        // vertex of O on no edge of O; a vertex of O's boundary or one-dimensional part off them;
        // with other than two of their edges; their link condition), the same rules read for I
        // (c_i), the level set (b newly on the front off the level set; Rule V), a new triangle
        // flat. The engine's own refusals are not counted here.
        size_t c_o_alone = 0, c_off_o = 0, c_o_branch = 0, c_o_link = 0, c_i = 0, c_join = 0,
               c_flat = 0;
        // The rule on the front (m_t_ops_grow_collapse_vertex), per try: collapses removing a
        // front vertex along an edge that is not a front edge (c_front), refused by (a), by (b),
        // admitted by both; smoothing moves of a front vertex refused by the rule on f, by (a), by
        // (b) (R3d).
        size_t c_front = 0, c_env_a = 0, c_env_b = 0, c_env_ok = 0, d_env_f = 0, d_env_a = 0,
               d_env_b = 0;
        // R3c's refusals by the loop's rules (the swap hook counts them): an edge of O's boundary
        // or one-dimensional part, that is, a front edge; of I's (s_i); two triangles of different
        // tracked features; of different labels; a new triangle flat.
        size_t s_o = 0, s_i = 0, s_feature = 0, s_label = 0, s_flat = 0;
        size_t c_after = 0; // front vertices where the pre-condition fails after R3
        // R3b, EXPERIMENTAL_t_ops_grow_collapse_front_band: the new front edge off the tolerance
        // band.
        size_t c_band = 0;
        // Tracked curve edges, the wall left out, after R3: all of them, and those the held
        // collapse's after-check does not test (no stored tracking, an end off the stored surface,
        // or no tube), per curve.
        size_t env_edges = 0;
        std::map<int, size_t> env_untested;
        // Seconds: R3a, R3b and R3c alone (the (C) readings, the orientation check and the
        // counts after them left out).
        double t_passes = 0;
        // R3d, the smoothing pass: vertices moved, of them on the front, on a tracked curve, a
        // tracked point; frozen (the vertices on dOmega); refused by the side rule; the engine's
        // counts (smooth_vertex_2d()); front vertices off the level set by more than tol before
        // and after; seconds.
        size_t d_moved = 0, d_moved_front = 0, d_moved_curve = 0, d_moved_point = 0, d_wall = 0,
               d_side = 0, d_accepted = 0, d_pre_inverted = 0, d_envelope = 0, d_inverted = 0,
               d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // The vertices R3d's rounding sweep rounded, and the un-rounded left after it; anchored
        // tracked points R3d gave a move.
        size_t d_rounded = 0, ur_left = 0, d_ball = 0;
        // CANDU_REMESH_1253: PR 1253's counters (its RemeshStats): Rule V; O's boundary not
        // exactly collinear and not both on it; (C) refusals of R3b, R3c, R3a and R3d; (C) state
        // disagreeing with a fresh reading after R3; R3d frozen tracked points and front
        // vertices on a curve; slide positions refused by G' and the sliding vertices it left.
        size_t c_rule_v = 0, c_o_bend = 0, c_C = 0, s_C = 0, a_C = 0, c_stale = 0, d_point = 0,
               d_front_curve = 0, d_C = 0, d_band = 0, d_band_v = 0, d_band_pre = 0,
               d_band_v_pre = 0;
    };
    // The engine's after-check of every R3 operation (m_t_ops_grow_check, from invariants(),
    // which rolls a refusal back): the band maps of the triangles the operation made, and the rule
    // "No remeshing operation leaves a d-simplex of O that is not in I and that its tags forbid or
    // that has a face its tags forbid" (main.tex, Implementation). The pre-condition at the front
    // vertices is not read (A18).
    std::function<void()> r3_fixup; // the operation's label writes, before (C) is read
    // The feature memo's entries an operation makes untrue (feature_v() and the others, above):
    // those of the faces of the triangles it removes and of the triangles it makes, as 3D's. A
    // collapse a -> b hands the (C) check every triangle of St(b); the vertex hook records St(a)
    // (r3_removed) and its new triangles, the images of St(a)'s triangles without b (r3_images,
    // c_pending). Other operations hand only the triangles they make, and a swap's or a split's
    // removed triangles leave only simplices that no longer exist, read again only once an
    // operation makes them, whose entries it drops. R3d's moves (r3_moves) change positions only,
    // which no feature reads.
    std::vector<std::array<size_t, 3>> r3_removed, r3_images;
    bool c_pending = false, r3_moves = false;
    const auto memo_forget = [&](const std::vector<std::array<size_t, 3>>& ts) {
        for (const auto& t : ts) {
            memo_f.erase(t);
            memo_e.erase(std::array<size_t, 2>{{t[0], t[1]}});
            memo_e.erase(std::array<size_t, 2>{{t[1], t[2]}});
            memo_e.erase(std::array<size_t, 2>{{t[0], t[2]}});
            for (const size_t v : t) memo_v.erase(v);
        }
    };
    // CANDU_UNREACH: as 3D's (TOpsGrow3d.cpp, the comments at u_unr and un_t).
    std::unordered_map<size_t, char> un_t;
    std::unordered_map<size_t, size_t> un_c;
    const auto un_open = [&](const size_t f) {
        if (inO_f(f)) return false;
        for (const size_t v : oriented_tri_vids(f))
            if (vf(v).side == grow_exact::Side::Beyond) return false;
        return true;
    };
    const auto un_comp = [&](const size_t v0) {
        if (const auto it = un_c.find(v0); it != un_c.end()) return it->second;
        std::vector<size_t> q{v0};
        std::unordered_set<size_t> seen{v0};
        size_t c = v0;
        for (size_t i = 0; i < q.size(); ++i) {
            if (const auto it = un_c.find(q[i]); it != un_c.end()) {
                c = it->second;
                break;
            }
            for (const size_t w : link(q[i]))
                if (!seen.count(w) && inO_e(q[i], w)) seen.insert(w), q.push_back(w);
        }
        for (const size_t v : q) un_c.emplace(v, c);
        return c;
    };
    // a triangle that is not in O, and is forbidden by its tags or has a face that is
    const auto un_forb = [&](const size_t f) {
        if (inO_f(f)) return false;
        if (!allowed_face_k(0, f)) return true;
        const auto t = oriented_tri_vids(f);
        for (size_t j = 0; j < 3; ++j)
            if (!allowed_edge_k(0, t[j], t[(j + 1) % 3]) || !allowed_vertex_k(0, t[j])) return true;
        return false;
    };
    // The gap at the open triangle f0: 0 nothing, 1 it touches two components, 2 it has a triangle
    // of un_forb(). CANDU_UNREACH=2: 1 also where V - E + F of its simplices not in O is not 0:
    // to claim all of it changes O's topology (one part of O that faces itself around a hole). In
    // 2D, for a gap that touches one component of O, this is exact: such a gap can be claimed whole
    // without a change of topology if and only if the sum is 0. Why: c_shape, whose two arms are
    // nearer than 2 delta: the pass from I was undone in all 12 tries, 248 vertices left at the
    // middle of the opening.
    const auto un_gap = [&](const size_t f0) -> char {
        if (const auto it = un_t.find(f0); it != un_t.end()) return it->second;
        std::vector<size_t> q{f0};
        std::set<size_t> T{f0}, nv, comps;
        std::set<std::array<size_t, 2>> ne;
        const auto add = [&](const std::vector<size_t>& fs) {
            for (const size_t f : fs)
                if (!T.count(f) && un_open(f)) T.insert(f), q.push_back(f);
        };
        char g = 0;
        for (size_t i = 0; i < q.size() && g != 2; ++i) { // joined through a simplex not in O
            const auto it = un_t.find(q[i]);
            if ((it != un_t.end() && it->second == 2) || un_forb(q[i])) g = 2;
            const auto x = oriented_tri_vids(q[i]);
            for (size_t j = 0; j < 3; ++j) {
                if (inO_v(x[j]))
                    comps.insert(un_comp(x[j]));
                else if (nv.insert(x[j]).second)
                    add(get_one_ring_fids_for_vertex(x[j]));
                if (const auto e = ekey(x[j], x[(j + 1) % 3]);
                    !inO_e(e[0], e[1]) && ne.insert(e).second)
                    add(get_incident_fids_for_edge(e[0], e[1]));
            }
        }
        if (g == 0 && (comps.size() > 1 || (u_unr2 && nv.size() + T.size() != ne.size()))) g = 1;
        for (const size_t f : T) un_t[f] = g;
        return g;
    };
    const auto unreachable = [&](const size_t v) {
        if (!u_unr) return false;
        bool any = false;
        for (const size_t f : get_one_ring_fids_for_vertex(v))
            any = any || (un_open(f) && un_gap(f) != 0);
        if (!any) return false;
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            if (!un_open(f) || un_forb(f)) continue;
            const auto t = oriented_tri_vids(f);
            for (size_t j = 0; j < 3; ++j)
                if (grow_exact::edge_reaches(
                        I0,
                        grow_exact::lift(vf(t[j]).p),
                        grow_exact::lift(vf(t[(j + 1) % 3]).p),
                        cp.delta + cp.tau))
                    return false;
        }
        return true;
    };
    const auto breaks_c = [&](const size_t v) {
        TakeStats none;
        std::vector<size_t> none_vs;
        return on_front(v) && take(v, none, TAKE_CHECK, none_vs);
    };
    size_t r3_forb_refused = 0; // the forbidden-face refusals of the round's R3
    // CANDU_REMESH_1253: PR 1253's (C) kept by every R3 operation (its comment: a front vertex
    // whose star a split, a collapse or a swap changes may break (C) with diameter >= l_k after
    // it only if it did before); brk_c each vertex's state as R3 has left it so far.
    std::vector<char> brk_c;
    size_t* r3_c_refused = nullptr; // the refusal count of the running operation's kind
    // CANDU_NF_REMESH=1 (unset = no change; Uday 12-26): a collapse, a swap or a move of the
    // remeshing after which the front has a fold (nf_folds(), as Growth's test) at a vertex that
    // had none is refused. nfr_now: the fold vertices now. As 3D's (TOpsGrow3d.cpp), where the
    // reason is; in 2D a fold is at a vertex, so a split makes none.
    const bool nfr_on = u_env("CANDU_NF_REMESH", 0) == 1;
    std::set<size_t> nfr_now;
    size_t nfr_refused = 0, nfr_start = 0;
    const auto r3_begin = [&]() {
        assign_bands();
        if (nfr_on) {
            std::vector<size_t> all;
            for (const Tuple& t : get_vertices()) all.push_back(t.vid(*this));
            nfr_now = nf_folds(all);
            nfr_refused = 0, nfr_start = nfr_now.size();
        }
        if (r1253) { // CANDU_REMESH_1253: PR 1253's r3_begin()
            brk_c.assign(vert_capacity(), 0);
            for (const Tuple& t : get_vertices())
                brk_c[t.vid(*this)] = breaks_c(t.vid(*this)) ? 1 : 0;
        }
        // The band maps after the operation, written on the triangles it made alone. R3 takes
        // one entry (nb == 1, checked at the start), so a simplex of O is in band 0 wherever it
        // lies; an operation changes the labels or the existence of the simplices of the
        // triangles it made alone (above), so after it every simplex of O has an entry: from
        // r3_begin()'s assign_bands(), or from the operation that made it or put it in O. A
        // refused operation's entries stay for the simplices its rollback removes; no one reads
        // them (band_v(), band_e() and band_f() read the labels first, and a simplex of O made
        // again with the same vertices is in band 0 again). So every read between r3_begin()
        // and r3_end() gives what assign_bands() would: (C) here, and R3d's roles, which read
        // on_front() between operations. MEASURED (runs_12-13/remesh4, 16 scene runs, and
        // remesh4_64, the 64 cases in both placements: out_grow_mesh_end.vtu byte for byte the
        // same in all 144): with assign_bands() over the whole mesh here, each attempted
        // operation read every simplex; R3 summed over remesh4_64's 128 runs 3284 -> 206 s,
        // c_shape 548 -> 24 s (R3d, each move of which comes here, 457 -> 0.8 s), disks 366 ->
        // 25 s, the scene at delta 1.0 0.65 -> 0.27 s.
        m_t_ops_grow_check = [&](const std::vector<Tuple>& tris) {
            if (r3_fixup) r3_fixup();
            const bool forget = !r3_moves;
            std::vector<std::array<size_t, 3>> r3_made;
            if (forget && !c_pending) {
                for (const Tuple& t : tris) r3_made.push_back(fkey(t.fid(*this)));
            }
            const std::vector<std::array<size_t, 3>>& r3_new = c_pending ? r3_images : r3_made;
            if (forget) {
                memo_forget(r3_removed);
                memo_forget(r3_new);
            }
            for (const Tuple& t : tris) {
                const auto t3 = oriented_tri_vids(t);
                for (size_t j = 0; j < 3; ++j) {
                    if (inO_v(t3[j])) set_vband(t3[j], 0);
                    if (inO_e(t3[j], t3[(j + 1) % 3])) eband[ekey(t3[j], t3[(j + 1) % 3])] = 0;
                }
                if (inO_f(t.fid(*this))) fband[fkey(t.fid(*this))] = 0;
            }
            // Uday 12-17: R3 keeps the take's rule (claimed_forbidden() says it): an operation that
            // leaves a claimed triangle with a face its band forbids is refused. As 3D's. MEASURED
            // (log only, dd_c and dd_c_in, checkpoint 8 settings): no R3 operation made one.
            for (const Tuple& t : tris) {
                if (!claimed_forbidden(t.fid(*this))) continue;
                ++r3_forb_refused;
                if (forget) {
                    memo_forget(r3_removed);
                    memo_forget(r3_new);
                }
                return false;
            }
            if (nfr_on) { // the comment at nfr_on
                std::set<size_t> vs;
                for (const Tuple& t : tris)
                    for (const size_t v : oriented_tri_vids(t)) vs.insert(v);
                const std::set<size_t> now = nf_folds(std::vector<size_t>(vs.begin(), vs.end()));
                for (const size_t v : now) {
                    if (nfr_now.count(v)) continue;
                    ++nfr_refused;
                    if (forget) {
                        memo_forget(r3_removed);
                        memo_forget(r3_new);
                    }
                    return false;
                }
                for (const size_t v : vs) nfr_now.erase(v);
                nfr_now.insert(now.begin(), now.end());
            }
            if (!r1253) return true;
            // CANDU_REMESH_1253: PR 1253's after-check, (C) newly broken (grow_r1253::).
            std::set<size_t> vs;
            for (const Tuple& t : tris) {
                for (const size_t v : oriented_tri_vids(t)) vs.insert(v);
            }
            if (!grow_r1253::c_after_check(vs, breaks_c, brk_c)) {
                ++*r3_c_refused;
                if (forget) {
                    memo_forget(r3_removed);
                    memo_forget(r3_new);
                }
                return false;
            }
            return true;
        };
    };
    // The end of R3: the hook off; the band maps from the labels (the hook's entries for the
    // simplices a refused operation's rollback removed go).
    const auto r3_end = [&]() {
        m_t_ops_grow_check = nullptr;
        logger().info(
            "\t[grow] round {} (R3): operations refused for leaving a claimed triangle with a face "
            "its band forbids {}",
            round,
            r3_forb_refused);
        r3_forb_refused = 0;
        if (nfr_on)
            logger().info(
                "\t[grow] round {} (R3) CANDU_NF_REMESH: fold vertices at the start {}, operations "
                "refused for a new fold {}",
                round,
                nfr_start,
                nfr_refused);
        assign_bands();
    };
    // R3a, length splits, the old loop's (t_ops_loop(), _2_length_split): the engine's pass
    // (split_all_edges()), longest first until no edge has length >= 4/3 l s (split_edge_is_due()),
    // through the engine's split (EdgeSplitMode::Optimization,
    // TriOptimizerMesh::split_edge_before() / _after()), which keeps the stored state R3 reads:
    // the surface flag, the box sides, the tags; the labels and EdgeExtra2d as the marching split
    // leaves them (split_adjust_position()). It brings the engine's containment check on a
    // tracked edge's halves, which throws. Returns the splits. Where 2D differs from 3D: 2D's
    // Optimization branch has no longest-edge wait (TopoOffsetTriMesh::split_edge_before(); the
    // engine's waits in a parallel pass only), so the serial pass's order is the marching one's.
    const auto r3a_split = [&]() {
        m_edge_split_mode = EdgeSplitMode::Optimization;
        const size_t before = get_vertices().size();
        split_all_edges();
        return get_vertices().size() - before;
    };
    // The loop's rules for a collapse a -> b on O and on I (rules_sub(), rules_link()) and the
    // rule on f (o_rules_front()), which the collapse hooks ask inside the engine's collapse;
    // each refusal counted in rs.
    const auto rules_sub = [&](const bool of_i, const size_t a, const size_t b, RemeshStats& rs) {
        // The rules on a collapse of (a, b) into b (main.tex, Implementation): it "does not remove
        // a vertex a of O that lies on no edge of O"; "If a is in the substructure, then (a,b) is
        // an edge of the substructure, and a curve edge if a lies on one; the curve edges at a are
        // none, or two that lie in the same number of triangles of the substructure". For d = 2
        // the substructure of O is its edges in at most one triangle of O and its simplices in no
        // triangle of O, with their faces; it has no triangle, so all its edges are curve edges
        // (sub_edge()). "A collapse also satisfies the rules above on a collapse with I in place
        // of O" (of_i). For O they are read only where a is a front vertex
        // (m_t_ops_grow_collapse_vertex): a vertex of O off the front is off dOmega with every
        // edge and triangle at it in O, so it lies on edges of O and on no edge of O's
        // substructure, and they cannot refuse. The substructure link condition is rules_link().
        // As 3D's.
        const auto refuse = [&](size_t& n) {
            ++(of_i ? rs.c_i : n);
            return false;
        };
        if (!in_c(of_i, m_vertex_extra[a].label)) return true;
        bool on_edge = false;
        std::vector<size_t> sub; // the curve edges at a
        for (const size_t y : link(a)) {
            if (!in_c(of_i, m_edge_extra[eid_of(a, y)].label)) continue;
            on_edge = true;
            if (sub_edge(of_i, a, y)) sub.push_back(y);
        }
        if (!on_edge) return refuse(rs.c_o_alone);
        if (!sub.empty() && !sub_edge(of_i, a, b)) return refuse(rs.c_off_o);
        if (!sub.empty() && sub.size() != 2) return refuse(rs.c_o_branch);
        return true;
    };
    const auto rules_link = [&](const bool of_i, const size_t a, const size_t b, RemeshStats& rs) {
        const auto in_sub = [&](const size_t x, const size_t y) { return sub_edge(of_i, x, y); };
        if (sub_link_ok(a, b, in_sub)) return true;
        ++(of_i ? rs.c_i : rs.c_o_link);
        return false;
    };
    const auto o_rules_front = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // EXPERIMENTAL_t_ops_grow_collapse_front_band, off by default: PR 1253's rule, kept for
        // comparison, with its test and its arithmetic (doubles). For each front edge (a, c) at a
        // whose line does not hold b, the new front edge (b, c) lies in delta - tau <= f <= delta +
        // tau at every point (min_distance(), max_distance()); with a or c off the level set, where
        // O stopped before the forbidden set, only in f <= delta + tau, as no such edge lies in the
        // band. A front edge is an edge in one triangle of O. As 3D's.
        if (m_offset_params.t_ops_grow_collapse_front_band && inO_v(a)) {
            const auto on = [&](const size_t v) { return std::abs(dist(v) - fdelta) <= ftol; };
            for (const size_t c : link(a)) {
                if (c == b) continue;
                size_t n_o = 0;
                for (const size_t f : get_incident_fids_for_edge(a, c)) n_o += inO_f(f);
                if (n_o != 1) continue;
                if (is_inverted(std::array<size_t, 3>{{c, a, b}}) &&
                    is_inverted(std::array<size_t, 3>{{b, a, c}}))
                    continue;
                const std::array<Vector2d, 2> g{{P(b), P(c)}};
                if (bx->max_distance(g) > fdelta + ftol ||
                    (on(a) && on(c) && bx->min_distance(g) < fdelta - ftol)) {
                    ++rs.c_band;
                    return false;
                }
            }
        }
        // The rule on f: "After a smoothing or a collapse, a vertex of O may have f > delta + tau
        // only if it was already a vertex of O with f > delta + tau before the operation, and the
        // operation did not raise f at it" (main.tex, Implementation). A collapse of (a, b) into b
        // moves no vertex, and the only vertex whose membership in O it can change is b, which
        // is in O after it exactly when a or b was before.
        if (inO_v(a) && !inO_v(b) && beyond(b)) {
            ++rs.c_join;
            return false;
        }
        return true;
    };
    // CANDU_REMESH_1253: PR 1253's helpers its rules read (its TOpsGrow2d.cpp, before R3), and
    // contact_to, the failing front vertices of its exit check with their targets, which this
    // file's exit test does not make: empty here.
    const auto on_level_set = [&](const size_t v) {
        return grow_r1253::on_level_set(dist(v), fdelta, ftol);
    };
    const auto o_edge_e = [&](const size_t a, const size_t b) {
        if (!inO_e(a, b)) return false;
        size_t n = 0;
        for (const size_t f : get_incident_fids_for_edge(a, b)) n += inO_f(f);
        return n <= 1;
    };
    const auto front_lbl = [&](const size_t v) {
        if (!inO_v(v)) return false;
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            if (!inO_f(f)) return true;
        }
        for (const size_t u : link(v)) {
            if (!inO_e(v, u)) return true;
        }
        return false;
    };
    std::map<size_t, Vector2d> contact_to;
    // CANDU_REMESH_1253: PR 1253's rules for a collapse (o_rules_sub(), o_rules_link(),
    // o_rules_front()), copied.
    const auto o_rules_sub_1253 = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // 2. O: a vertex of O's boundary or one-dimensional part collapses only along them, and
        // a vertex of O on no edge of O (O's zero-dimensional part) has nothing to collapse
        // along; the link condition with them as the substructure. With the curves' rules these
        // keep O, and I (a union of tracked features), as complexes of the same topology. Held
        // (Uday 12-13): a vertex of them is removed only if it has two of their edges, exactly
        // collinear (a length split's midpoint is, and can go again), or, on O's boundary (edges
        // in one triangle of O), if the new front edge (b, c) stays in the trace's tolerance
        // band, its envelope: delta - tol <= f <= delta + tol on all of it (min_distance() and
        // max_distance(), f as the contract reads it, 0 where it meets I); with an end of the
        // front edge (a, c) off the level set (O stopped before the forbidden set), only f <=
        // delta + tol on all of (b, c) (below, as 3D's). MEASURED (runs_12-13/remesh3,
        // the upper bound read at b and c only): where the front is concave seen from O, (b, c)
        // bowed outward, a later R3a split put its midpoint on the front at up to 1.429 delta
        // (scene_d0.2_sf; 10 front vertices facing allowed space above 1.01 delta in 7 of the 16
        // scene runs, none in remesh2), and no take removes it; with the bound on all of (b, c),
        // none above 1.0096 delta in the 16, with the same status, rounds, claims and worst
        // AMIPS in each. Why the band at all: a two-round cycle
        // (runs_12-13/remesh, scene_d0.8_r3's front vertex at 0.939 delta and scene_d1.2_r3's at
        // 0.965 delta: in the frames after the even rounds, gone after the odd ones; inferred,
        // not traced: R3a splits a long front edge inside the level set, the next take cuts the
        // outward edge at delta, R3b collapses the cut vertex along O's boundary onto a front
        // neighbour, and the front edge is long again).
        if (inO_v(a)) {
            bool on_edge = false;
            std::vector<size_t> sub; // a's neighbours along O's boundary and one-dimensional part
            for (const size_t y : link(a)) {
                if (!inO_e(a, y)) continue;
                on_edge = true;
                if (o_edge_e(a, y)) sub.push_back(y);
            }
            if (!on_edge) {
                ++rs.c_o_alone;
                return false;
            }
            if (!sub.empty() && !o_edge_e(a, b)) {
                ++rs.c_off_o;
                return false;
            }
            if (!sub.empty() && sub.size() != 2) {
                ++rs.c_o_branch;
                return false;
            }
            if (sub.size() == 2) {
                const size_t c = sub[0] == b ? sub[1] : sub[0];
                if (!is_inverted(std::array<size_t, 3>{{c, a, b}}) ||
                    !is_inverted(std::array<size_t, 3>{{b, a, c}})) {
                    const auto o_faces = [&](const size_t x, const size_t y) {
                        size_t n = 0;
                        for (const size_t f : get_incident_fids_for_edge(x, y)) n += inO_f(f);
                        return n;
                    };
                    if (o_faces(a, b) != 1 || o_faces(a, c) != 1) {
                        ++rs.c_o_bend;
                        return false;
                    }
                    // A front edge (a, c) with an end off the level set (where O stops before the
                    // forbidden set) needs its new edge (b, c) only inside f <= delta + tol,
                    // R3d's side rule for a vertex of O. As 3D's (TOpsGrow3d.cpp, R3b's test 2a,
                    // which says what measured it there: no such face lies in the band, so the
                    // band froze every collapse there). Step 10 (lockstep, 12-18): MEASURED (the
                    // 65 cases, on the stall refinement and R3d's moves off the level set): 1696
                    // such edges passed; rounds the same; 5 outputs changed (dd_c, dd_c_in, dd_d,
                    // dd_d_in, dd_regions), the worst AMIPS down in 3 (dd_d_in 86.0 -> 74.2), up
                    // in 2 (dd_d 79.5 -> 91.2), all below stop_energy.
                    // Not at a failing vertex a of the round's exit check (contact_to): a lies off
                    // the level set farther than l_k from the forbidden set, so O did not stop
                    // there before the forbidden set, and R3d's contact slide moves it. MEASURED
                    // (the 65 cases, steps 8 and 10), with the test above at a failing a too: R3b
                    // removed 151 of the 245 failing vertices before R3d (4 of 274 without step
                    // 10), and the next exit check, which reads front vertices only, passed with
                    // the space they faced unclaimed: scene_d1.2's farthest allowed point outside
                    // O with f < delta - tol lay 3.50 l_k from O and the forbidden set (0.48
                    // without step 10). Without it: 4 of 253 removed, scene_d1.2 0.48 l_k, rounds
                    // 93 -> 99 (point 8 -> 14), triangles with AMIPS above 90 10 -> 10.
                    const bool contact_e =
                        grow_r1253::front_contact({a, c}, on_level_set, contact_to.count(a) > 0);
                    if (!grow_r1253::collapse_band_ok(
                            contact_e,
                            [&] { return bx->min_distance({{P(b), P(c)}}); },
                            [&] { return bx->max_distance({{P(b), P(c)}}); },
                            fdelta,
                            ftol)) {
                        ++rs.c_band;
                        return false;
                    }
                    if (contact_e) ++collapse_contact_n;
                }
            }
        }
        return true;
    };
    const auto o_rules_link_1253 = [&](const size_t a, const size_t b, RemeshStats& rs) {
        if (!sub_link_ok(a, b, o_edge_e)) {
            ++rs.c_o_link;
            return false;
        }
        return true;
    };
    const auto o_rules_front_1253 = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // 3. The level set, the old loop's two rules (t_ops_loop(), _4_length_collapse) read on
        // O's labels and on_front()'s front: a collapse that puts b on the front needs b on the
        // level set; with b off it, no front vertex nearer the level set than b (on it, or less
        // far off it) leaves the front for b (Rule V): a, or a vertex c of Lk(a, b) whose star
        // loses its last simplex off O. The front after the collapse is read from the labels
        // merge_label() gives.
        const std::vector<size_t> la = link(a), lb = link(b);
        const auto in_link = [](const std::vector<size_t>& L, const size_t y) {
            return std::binary_search(L.begin(), L.end(), y);
        };
        const auto at_ab = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            return std::find(vs.begin(), vs.end(), a) != vs.end() &&
                   std::find(vs.begin(), vs.end(), b) != vs.end();
        };
        std::vector<size_t> opp; // Lk(a, b)
        for (const size_t f : get_incident_fids_for_edge(a, b)) {
            for (const size_t u : oriented_tri_vids(f)) {
                if (u != a && u != b) opp.push_back(u);
            }
        }
        bool b_front_after = false;
        if (inO_v(a) || inO_v(b)) {
            std::set<size_t> fs;
            for (const size_t f : get_one_ring_fids_for_vertex(a)) fs.insert(f);
            for (const size_t f : get_one_ring_fids_for_vertex(b)) fs.insert(f);
            for (const size_t f : fs) b_front_after = b_front_after || (!at_ab(f) && !inO_f(f));
            std::set<size_t> ys(la.begin(), la.end());
            ys.insert(lb.begin(), lb.end());
            for (const size_t y : ys) {
                if (y == a || y == b) continue;
                const bool in = (in_link(la, y) && inO_e(a, y)) || (in_link(lb, y) && inO_e(b, y));
                b_front_after = b_front_after || !in;
            }
        }
        if (grow_r1253::join_refused(b_front_after, front_lbl(b), on_level_set(b))) {
            ++rs.c_join;
            return false;
        }
        if (!on_level_set(b)) {
            const auto front_after_c = [&](const size_t c) {
                if (!inO_v(c)) return false;
                for (const size_t f : get_one_ring_fids_for_vertex(c)) {
                    if (!at_ab(f) && !inO_f(f)) return true;
                }
                for (const size_t y : link(c)) {
                    if (y != a && y != b && !inO_e(c, y)) return true;
                }
                return !(inO_e(a, c) || inO_e(b, c));
            };
            if (grow_r1253::rule_v_refused(
                    a,
                    b,
                    opp,
                    dist,
                    on_level_set,
                    front_lbl,
                    front_after_c,
                    fdelta)) {
                ++rs.c_rule_v;
                return false;
            }
        }
        return true;
    };
    // The rule on the front (lead_12-23/front_hold/envelope_rule.tex), in the remeshing alone.
    // F: the front edges (the edges in exactly one triangle of O, those on dOmega among them)
    // where the round's remeshing starts (front_F, remesh_r3()). A collapse a -> b that removes a
    // front vertex runs only along a front edge and under O's rules on a collapse (rules_sub());
    // a smoothing move of a front vertex answers to the rule on f at a front vertex (R3d). Then
    // every front edge the operation makes or moves lies (a) within eps of F and (b) within eps
    // of the front edges at the removed or moved vertex just before it; otherwise it is refused.
    // Splits and swaps change no front edge (the swap hook). What it keeps (envelope_rule.tex,
    // proved): by (a), f on the front changes by at most eps in one remeshing; by (a) and (b),
    // every point farther than 2 eps from F is in O after the remeshing exactly when it was
    // before. (a) alone does not: where another part of the front lies within eps, one collapse
    // can fill a concave place of any depth (its example: depth 0.4 delta, f = 1.16 delta there,
    // for every eps > 0). The test is the engine's exact envelope (FastEnvelope2D: doubles in,
    // exact predicates), the union of rectangles of half-width eps / sqrt(2) about the segments:
    // it admits every segment within eps / sqrt(2) and none farther than eps. It reads the double
    // positions, which a rounding does not change. As 3D's. Why: MEASURED (envelope_diag, 12
    // cases in 2D and 3D, one run each, (b) read at a and at b, against the front fixed in the
    // remeshing): converged 11 against 8, none lost; fold_vertex_only screw15_out round cap of 20
    // -> 16 rounds, p025_piece15_out cap of 20 -> 12, 3d double_sphere_through cap of 30 -> 14,
    // whose cells above stop_energy were short front edges and thin front faces that only a
    // collapse of a front vertex removes; largest sampled distance of the front from F after a
    // remeshing 0.80 eps.
    // eps = l / 4, l the guard of the pre-condition: by the 2 eps bound the centre of a simplex of
    // size above l, farther than l / 2 = 2 eps from every face of the mesh, keeps its side, so the
    // remeshing takes back no claim and fills no gap of the size the guard counts
    // (envelope_rule_check.txt, g). MEASURED (envelope_diag, the three cases above): at l / 8 two
    // of them reach the round cap again, at l / 2 all converge with fewer cells.
    const double front_eps = l_term / 4.;
    // CANDU_ENV_L (unset = l / 4): as 3D's: 1 = the envelope of F has width l, 2 = that of the
    // front edges at the vertex before too.
    const int env_l_switch = u_env("CANDU_ENV_L", 0);
    const double front_F_eps = env_l_switch >= 1 ? l_term : front_eps;
    const double front_b_eps = env_l_switch == 2 ? l_term : front_eps;
    std::unique_ptr<Envelope> front_F; // the envelope of F; none if F is empty
    const auto front_edge = [&](const size_t x, const size_t y) {
        size_t n = 0;
        for (const size_t f : get_incident_fids_for_edge(x, y)) n += inO_f(f);
        return n == 1;
    };
    using FrontSeg = std::array<Vector2d, 2>;
    // The front edges at v, with v at p.
    const auto front_at = [&](const size_t v, const Vector2d& p) {
        std::vector<FrontSeg> g;
        for (const size_t y : link(v))
            if (front_edge(v, y)) g.push_back({{p, P(y)}});
        return g;
    };
    const auto front_envelope = [&](const std::vector<FrontSeg>& g, const double eps) {
        std::unique_ptr<Envelope> env;
        if (g.empty()) return env;
        std::vector<Eigen::Vector2d> V;
        std::vector<Eigen::Vector2i> E;
        for (const FrontSeg& s : g) {
            V.push_back(s[0]);
            V.push_back(s[1]);
            E.emplace_back(int(V.size() - 2), int(V.size() - 1));
        }
        env = std::make_unique<Envelope>(/*exact=*/true);
        env->init(V, E, eps);
        return env;
    };
    const auto in_envelope = [&](const Envelope* env, const std::vector<FrontSeg>& g) {
        for (const FrontSeg& s : g)
            if (env == nullptr || env->empty() || env->is_outside(s)) return false;
        return true;
    };
    // (a) and (b) for the front edges made or moved, given those at the vertex before.
    const auto front_within = [&](const std::vector<FrontSeg>& made,
                                  const std::vector<FrontSeg>& before,
                                  size_t& n_a,
                                  size_t& n_b) {
        if (!in_envelope(front_F.get(), made)) {
            ++n_a;
            return false;
        }
        if (!in_envelope(front_envelope(before, front_b_eps).get(), made)) {
            ++n_b;
            return false;
        }
        return true;
    };
    // A collapse a -> b, a a front vertex: the front edges it makes are (b, y) for each front edge
    // (a, y), y != b (envelope_rule.tex, Lemma 1).
    const auto front_collapse_ok = [&](const size_t a, const size_t b, RemeshStats& rs) {
        if (!front_edge(a, b)) {
            ++rs.c_front;
            return false;
        }
        if (!rules_sub(false, a, b, rs)) return false;
        std::vector<FrontSeg> made;
        for (const size_t y : link(a))
            if (y != b && front_edge(a, y)) made.push_back({{P(b), P(y)}});
        if (!made.empty() && !front_within(made, front_at(a, P(a)), rs.c_env_a, rs.c_env_b))
            return false;
        ++rs.c_env_ok;
        return true;
    };
    // The labels after a collapse a -> b, which 2D's hooks do not carry or rewrite from the
    // triangles (collapse_after_vertex()): b's, and the edges (b, y), merged; the vertices of
    // Lk(a, b) keep theirs. Read before it, written in its after-check (r3_fixup) before (C).
    std::map<size_t, EdgeExtra2d> fx_ex;
    std::vector<std::pair<size_t, int>> fx_opp;
    size_t fx_b = 0;
    int fx_label_b = 0;
    const auto collapse_fixup = [&](const size_t a, const size_t b) {
        const std::vector<size_t> la = link(a), lb = link(b);
        fx_ex.clear();
        for (const size_t y : la) {
            if (y != b) fx_ex[y] = m_edge_extra[eid_of(a, y)];
        }
        for (const size_t y : lb) {
            if (y == a) continue;
            const EdgeExtra2d& e = m_edge_extra[eid_of(b, y)];
            const auto it = fx_ex.find(y);
            if (it == fx_ex.end()) {
                fx_ex[y] = e;
            } else {
                it->second.label = merge_label(it->second.label, e.label);
                it->second.on_curve = it->second.on_curve || e.on_curve;
            }
        }
        fx_b = b;
        fx_label_b = merge_label(m_vertex_extra[a].label, m_vertex_extra[b].label);
        fx_opp.clear();
        for (const size_t f : get_incident_fids_for_edge(a, b)) {
            for (const size_t u : oriented_tri_vids(f)) {
                if (u != a && u != b) fx_opp.push_back({u, m_vertex_extra[u].label});
            }
        }
        r3_fixup = [&]() {
            m_vertex_extra[fx_b].label = fx_label_b;
            for (const auto& [c, l] : fx_opp) m_vertex_extra[c].label = l;
            for (const auto& [y, x] : fx_ex) m_edge_extra[eid_of(fx_b, y)] = x;
        };
    };
    // The hooks' state, for the pass under way (hook_rs, swap_hook_rs: R3b's and R3c's engine
    // passes set them around the pass; null elsewhere). hook_refused / swap_hook_refused: a hook
    // refused it (counted there, not as the engine's).
    RemeshStats* hook_rs = nullptr;
    bool hook_refused = false;
    RemeshStats* swap_hook_rs = nullptr;
    bool swap_hook_refused = false; // CANDU_REMESH_1253 (r3q_ops())
    // The rules above run inside the engine's collapse, through its application hooks
    // (m_t_ops_grow_collapse_vertex: the first of the component's rules in collapse_edge_before(),
    // after the base's; it starts with the test for a new triangle flat, amips_q() >= MAX_ENERGY,
    // which the engine's AMIPS rule admits where a is un-rounded; m_t_ops_grow_collapse_last: O's
    // and I's link conditions, last in collapse_edge_before()), counting into hook_rs. The vertex
    // hook also sets the collapse's label writes (r3_fixup, collapse_fixup()), which 2D's
    // operations do not carry, from a and b. The hooks keep state and the engine screens with dry
    // runs only in its parallel passes: the loop runs at num_threads 0 only (thrown where it
    // starts). Each rule only reads the mesh, so where it runs decides only which guard counts a
    // refusal. As 3D's. MEASURED: outputs byte-identical to the same rules ahead of the engine's
    // call in all 65.
    //
    // The front moves in the remeshing only under the rule on the front (front_collapse_ok(),
    // above): a collapse that removes a front vertex (on_front(), the exit test's) is admitted
    // only by it; a swap neither removes nor makes a front edge (the swap hook); splits as
    // before, so a split of a front edge adds a front vertex. A collapse a -> b with a off the
    // front, onto any b, changes no front edge and moves no vertex. The Growth phase is not
    // restricted. As 3D's.
    m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
        if (hook_rs == nullptr) return true;
        c_pending = false;
        r3_removed.clear();
        for (const size_t f : get_one_ring_fids_for_vertex(a)) {
            std::array<size_t, 3> ws = oriented_tri_vids(f);
            if (std::find(ws.begin(), ws.end(), b) != ws.end()) continue;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            if (amips_q(ws) >= MAX_ENERGY) {
                ++hook_rs->c_flat;
                hook_refused = true;
                return false;
            }
        }
        if (r1253) // CANDU_REMESH_1253: PR 1253's rules
            hook_refused =
                !(o_rules_sub_1253(a, b, *hook_rs) && o_rules_front_1253(a, b, *hook_rs));
        else
            hook_refused =
                !(rules_sub(true, a, b, *hook_rs) && o_rules_front(a, b, *hook_rs) &&
                  (!on_front(a) || front_collapse_ok(a, b, *hook_rs)));
        if (!hook_refused) collapse_fixup(a, b); // the label writes, for the (C) check
        if (!hook_refused) { // the feature memo's entries it makes untrue, for the (C) check
            r3_images.clear();
            for (const size_t f : get_one_ring_fids_for_vertex(a)) {
                r3_removed.push_back(fkey(f));
                std::array<size_t, 3> t = r3_removed.back();
                if (std::find(t.begin(), t.end(), b) != t.end()) continue;
                for (size_t& w : t) {
                    if (w == a) w = b;
                }
                std::sort(t.begin(), t.end());
                r3_images.push_back(t);
            }
            c_pending = true;
        }
        return !hook_refused;
    };
    m_t_ops_grow_collapse_last = [&](const size_t a, const size_t b) {
        if (hook_rs == nullptr) return true;
        hook_refused =
            r1253 ? !o_rules_link_1253(a, b, *hook_rs) // CANDU_REMESH_1253
                  : !(rules_link(false, a, b, *hook_rs) && rules_link(true, a, b, *hook_rs));
        return !hook_refused;
    };
    // R3b, length collapses: the engine's collapse pass (collapse_all_edges(true)), as TriWild's
    // loop calls it: the edges shorter than 4/5 l s (collapsing_l2), shortest first, both
    // directions, the new triangles' edges queued again, a refused try retried where the mesh
    // changed. Its rules are TriWild's: m_t_ops off (the component's collapse hooks run their
    // rules, not the bookkeeping alone), TriWild's rules (m_op_rules), limit_collapse_length on
    // (step 9, below), the engine's after-check on the tracked edges; the loop's own
    // rules run as the collapse hooks (above). Face labels and tags keep their slots; the edge
    // labels (EdgeExtra2d, with on_curve, which edge_own_tags_held() reads) and the vertex labels
    // the hooks do not carry or rewrite from the faces are written in its after-check (r3_fixup)
    // from merge_label(), read before it, and (C) is read after them.
    //
    // The AMIPS rule is TriWild's (TriOptimizerMesh::collapse_quality_allowed()), on the stored
    // quality, refreshed where R3b starts (the operations keep it after that; MEASURED, stale
    // where R3 starts in 158616 triangles summed over round 1's starts, 145 over the later
    // rounds', before the split hooks kept it, EdgeSplittingTri.cpp): each new triangle
    // with AMIPS <= max(stop_energy, the worst of a's star before), and no test where a is
    // un-rounded. Why (Uday: "Use TriWild's rule"): MEASURED (runs_12-15/nfbis64/dd_d, round 3,
    // last pass, under "no higher than the worst before"): 3711 edges shorter than 4/5 l s left,
    // almost all in the F-bisection strip along the forbidden curve; 3633 of the 7418 directions
    // passed every other guard and were refused only by the worst AMIPS rising. stop_energy still
    // bounds every triangle a collapse makes. The engine's rule in place of the same bound ahead
    // of its call: MEASURED, outputs byte-identical in all 65, no collapse admitted by the
    // exemption (no vertex is un-rounded).
    //
    // The tracked features are held by the engine's rules, as 3D's: the point ball
    // (collapse_breaks_feature_point()), every tracked edge left at b in the tubes of the
    // boundaries it lies on (the per-tag tubes of build_boundary_envelopes() at load, eps =
    // envelope_size_rel x the bbox diagonal), the collapsing edge in them, a rounded vertex on a
    // tracked edge never onto one off them, the component's class rules
    // (collapse_edge_before()), the box rule (every side of a a side of b, the wall being the
    // box) and the link condition of the curves (the component's unconditional call,
    // TopoOffsetTriMesh::collapse_edge_before(); 2D's collapse runs no classical link condition,
    // and with the box rule the wall's cone has nothing to refuse). Why the curves are held (Uday
    // 12-13: "that region cannot shrink, it has to be held"): MEASURED (runs_12-13/remesh, a
    // curve vertex collapsing along its curve at any angle), the forbidden region R3, a closed
    // curve with no point, lost 4.8% to 61% of its area, and O grew over part of where it had
    // been; with every curve held exactly (runs_12-13/remesh2) the curve vertices that could not
    // go left worse triangles. The engine's rules in place of the same tests ahead of its call
    // (the box rule, an inverted triangle, an edge left long, the link condition of the curves):
    // MEASURED, outputs byte-identical in all 65; the engine's refusals of R3b's tries, summed
    // over the passes and rounds: an edge left long 106295, the box 4242, any other rule 21834.
    // The engine's tracked-feature rules in place of the order rule (a tracked point never
    // removed; a curve vertex only along a tracked edge): MEASURED, outputs byte-identical in
    // all 65, the engine's rules refusing what the order rule did: the point ball 7442, a on the
    // input complex 8893, a on a region boundary 11757.
    //
    // The engine's pass in place of R3b's own passes (each short edge tried a -> b, then b -> a,
    // passes until one collapses none): MEASURED, all 65 converge; rounds summed 153 -> 162, the
    // largest final worst AMIPS 83.96 -> 96.8, wall time summed 33.9 -> 41.7 s, 60 outputs
    // changed; collapses 60055 -> 60023, in one pass a round (359 passes before). The rounds and
    // the wall time are m6's (3 -> 12 rounds, 5.8 -> 13.7 s): R3 of round 1 leaves 3 triangles
    // above stop_energy (worst 630.3; with R3b's own passes 1, worst 139.2), the children of the
    // quality step's split of edge 2961-2956, made alike in both runs. With R3b's own passes,
    // R3d's move of vertex 2991 takes the first two below stop_energy (to 90.27 and 30.15); with
    // the engine's pass (C) refuses that move: near 2991 the pass collapsed 2817 -> 2220, 2818 ->
    // 2220 and 2821 -> 2991, where R3b's own passes collapsed 2818 -> 2817 and 2821 -> 2223 and
    // kept 2817. In rounds 2 to 10 the quality step splits the triangles above stop_energy, and
    // R3d moves no corner of those it leaves: (C) at 2961 and 2991, the side of the level set at
    // the new vertices, front vertices off the level set frozen; none is left after round 11
    // (worst 96.8). dd_d_in ends at worst 94.71 (66.8). Called once: the pass retries a refused
    // try only where an end of it changed, and some of the rules read further (the link
    // conditions, O's order, (C)), but MEASURED (the pass called again while the last call
    // collapsed an edge): all converge; rounds summed 162 and the largest final worst AMIPS 96.8
    // (m6), as with one call; 41 outputs changed; collapses 60023 -> 60101 in 377 calls (162);
    // wall time summed 41.6 -> 45.8 s; m6 12 rounds, as with one call.
    const auto r3b_collapse = [&](RemeshStats& rs) {
        hook_rs = &rs;
        r3_c_refused = &rs.c_C; // CANDU_REMESH_1253's (C) after-check count
        const bool t_ops_was = m_t_ops;
        const OpRules rules_was = m_op_rules;
        const bool limit_was = m_params.limit_collapse_length;
        m_t_ops = false;
        m_op_rules = OpRules::TriWild;
        // Step 9 (Uday 12-15 night: "Add TriWild's length limit"; the only path since step 9,
        // before it env WMTK_GROW_COLLAPSE_LIMIT_LEN=1): the collapses run with TriWild's
        // limit_collapse_length: the engine refuses a collapse that leaves an edge longer than 4/3
        // of its target (TriOptimizerMesh::collapse_leaves_long_edge(), the R3a split test's
        // bound). MEASURED (runs_12-15/lgm/dd_d, TriWild's AMIPS rule, without the limit): edges
        // >= 4/3 l s after R3a 0 every round, after R3b 110-185 (15-43 under the old AMIPS rule),
        // split again by the next round's R3a: about 120 splits and 120 collapses a round from
        // round 3, each such round claiming 1-4 simplices, 4 -> 7 rounds.
        m_params.limit_collapse_length = true;
        const size_t nv0 = get_vertices().size();
        collapse_all_edges(true);
        rs.collapses += nv0 - get_vertices().size();
        m_t_ops = t_ops_was;
        m_op_rules = rules_was;
        m_params.limit_collapse_length = limit_was;
        hook_rs = nullptr;
        r3_fixup = nullptr;
        c_pending = false;
        r3_removed.clear();
        for (const auto& [a, b] : all_edges()) {
            const double sr = sizing(a, b), l2 = (P(a) - P(b)).squaredNorm();
            if (l2 < m_params.collapsing_l2 * sr * sr) ++rs.short_left;
        }
    };
    // R3c's rules for O and the labels (never an edge of O's boundary or one-dimensional part;
    // both triangles of one tag set and one label, so one membership in O, and the new
    // triangles, which take the old ones' slots, keep I; no new triangle flat) run in the
    // engine's swap through m_t_ops_grow_swap_hook (first in swap_edge_before()), counting into
    // swap_hook_rs. The hook also sets the swap's label writes (r3_fixup: the four rim edges keep
    // their records, the new edge takes the triangles' label). Where 2D differs from 3D: the
    // tag-and-label rule is the loop's, not the engine's: the component asks it only under
    // m_t_ops (swap_edge_before()), which also brings t_ops_cannot_advance_kept(); the tracked and
    // box edges are the engine's (TriOptimizerMesh::swap_edge_before()), so the hook has no
    // order-0 rule. The new edge already there, an inverted triangle and the worst AMIPS not
    // dropping are the engine's (swap_edge_before(), swap_quality_allowed()). MEASURED: the rules
    // in the hook, outputs byte-identical to the same rules ahead of the engine's call in all 65.
    std::vector<std::pair<std::array<size_t, 2>, EdgeExtra2d>> fx_rim;
    EdgeExtra2d fx_made;
    std::array<size_t, 2> fx_cd{{0, 0}};
    m_t_ops_grow_swap_hook = [&](const Tuple& t) {
        if (swap_hook_rs == nullptr) return true;
        const auto opps = t.switch_faces(*this);
        if (opps.size() != 1) return true; // the engine's (TriMesh::swap_edge())
        const size_t v1 = t.vid(*this), v2 = t.switch_vertex(*this).vid(*this);
        // An edge of O's boundary or one-dimensional part (sub_edge()) is exactly a front edge (an
        // edge of O in a triangle not in O, or on dOmega: exit_front()'s), so no swap removes a
        // front edge (m_t_ops_grow_collapse_vertex). A swap makes no front edge: its two triangles
        // have one label, which the new edge takes (fx_made), and the rim edges keep their
        // triangles' labels. MEASURED (remesh_minimal, 407 remeshings of 18 runs, 2D and 3D, the
        // front fixed in the remeshing): no swap made a front simplex.
        // CANDU_REMESH_1253: PR 1253's hook: refused at O's boundary or one-dimensional part
        // (o_edge_e()), no rule on I's.
        swap_hook_refused = true;
        if (r1253 ? o_edge_e(v1, v2) : sub_edge(false, v1, v2)) {
            ++swap_hook_rs->s_o;
            return false;
        }
        // "A swap removes no simplex of the substructure of I" (main.tex, Implementation).
        if (!r1253 && sub_edge(true, v1, v2)) {
            ++swap_hook_rs->s_i;
            return false;
        }
        const size_t g1 = t.fid(*this), g2 = opps[0].fid(*this);
        if (m_face_attribute[g1].tags != m_face_attribute[g2].tags) {
            ++swap_hook_rs->s_feature;
            return false;
        }
        if (m_face_extra[g1].label != m_face_extra[g2].label) {
            ++swap_hook_rs->s_label;
            return false;
        }
        // The new triangles: g1 swaps v2 for v3, g2 swaps v1 for v4.
        const size_t v3 = opps[0].switch_edge(*this).switch_vertex(*this).vid(*this);
        const size_t v4 = t.switch_edge(*this).switch_vertex(*this).vid(*this);
        std::array<size_t, 3> n1 = oriented_tri_vids(g1), n2 = oriented_tri_vids(g2);
        for (size_t& w : n1) {
            if (w == v2) w = v3;
        }
        for (size_t& w : n2) {
            if (w == v1) w = v4;
        }
        if (amips_q(n1) >= MAX_ENERGY || amips_q(n2) >= MAX_ENERGY) {
            ++swap_hook_rs->s_flat;
            return false;
        }
        fx_rim.clear();
        for (const auto& [x, y] :
             std::array<std::array<size_t, 2>, 4>{{{{v1, v3}}, {{v2, v3}}, {{v1, v4}}, {{v2, v4}}}})
            fx_rim.push_back({{{x, y}}, m_edge_extra[eid_of(x, y)]});
        fx_made = EdgeExtra2d();
        fx_made.label = m_face_extra[g1].label;
        fx_cd = {{v3, v4}};
        r3_fixup = [&]() {
            for (const auto& [xy, x] : fx_rim) m_edge_extra[eid_of(xy[0], xy[1])] = x;
            m_edge_extra[eid_of(fx_cd[0], fx_cd[1])] = fx_made;
        };
        swap_hook_refused = false;
        return true;
    };
    // R3c, swaps: the engine's swap pass (swap_all_edges()), as TriWild's loop calls it, on the
    // refreshed stored quality, under TriWild's rules, to convergence, longest first, with the
    // swap hook (above). MEASURED (against R3c's own pass over the edges, longest first): all 65
    // converge; rounds summed 162 -> 160 (dd_c_in and two_points one fewer), the largest final
    // worst AMIPS 96.8 (m6, unchanged), wall time summed 41.5 -> 42.9 s, 62 outputs changed;
    // swaps 8279 -> 9163. The hook runs before the engine's refusal of a tracked edge, so it
    // counts those edges as two tracked features (21155) or as O's.
    const auto r3c_swap = [&](RemeshStats& rs) {
        for (const Tuple& f : get_faces()) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
        swap_hook_rs = &rs;
        r3_c_refused = &rs.s_C; // CANDU_REMESH_1253's (C) after-check count
        const OpRules saved_rules = m_op_rules;
        m_op_rules = OpRules::TriWild;
        rs.swaps = swap_all_edges();
        m_op_rules = saved_rules;
        swap_hook_rs = nullptr;
        r3_fixup = nullptr;
    };
    // CANDU_REMESH_1253: PR 1253's quality step (r3q_ops()), copied: each triangle with AMIPS
    // above stop_energy, worst first, removed by a collapse of one of its edges under R3b's rules,
    // else by a swap under R3c's, else its longest edge split at the midpoint.
    const auto r3q_ops = [&]() {
        for (const Tuple& f : get_faces()) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
        std::vector<std::pair<double, std::array<size_t, 3>>> bad;
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            const double q = amips_q(vs);
            if (q > m_params.stop_energy) bad.push_back({q, vs});
        }
        grow_r1253::sort_worst_first(bad);
        RemeshStats qrs;
        size_t n_col = 0, n_swap = 0, n_split = 0, n_none = 0, n_split_C = 0, n_split_other = 0;
        size_t c_engine = 0, s_engine = 0;
        const auto valid_v = [&](const size_t v) { return tuple_from_vertex(v).is_valid(*this); };
        const auto alive_tri = [&](const std::array<size_t, 3>& t3) {
            if (!valid_v(t3[0]) || !valid_v(t3[1]) || !valid_v(t3[2])) return false;
            if (!try_tuple_from_edge({{t3[0], t3[1]}}).has_value()) return false;
            for (const size_t f : get_incident_fids_for_edge(t3[0], t3[1])) {
                const auto vs = oriented_tri_vids(f);
                if (std::find(vs.begin(), vs.end(), t3[2]) != vs.end()) return true;
            }
            return false;
        };
        const auto try_collapse = [&](const size_t a, const size_t b) {
            Tuple e = edge_tuple(a, b);
            if (e.vid(*this) != a) e = e.switch_vertex(*this); // the engine removes the tuple's
            reserve_free_slots(cell_slot_bound(e), 1);
            r3_c_refused = &qrs.c_C;
            const size_t c_C0 = qrs.c_C;
            const bool t_ops_was = m_t_ops;
            const OpRules rules_was = m_op_rules;
            const bool limit_was = m_params.limit_collapse_length;
            m_t_ops = false;
            m_op_rules = OpRules::TriWild;
            m_params.limit_collapse_length = true;
            hook_rs = &qrs;
            hook_refused = false;
            std::vector<Tuple> made;
            const bool done = collapse_edge(e, made);
            hook_rs = nullptr;
            r3_fixup = nullptr;
            c_pending = false;
            r3_removed.clear();
            m_t_ops = t_ops_was;
            m_op_rules = rules_was;
            m_params.limit_collapse_length = limit_was;
            if (!done && qrs.c_C == c_C0 && !hook_refused) ++c_engine;
            return done;
        };
        const auto try_swap = [&](const size_t a, const size_t b) {
            const Tuple e = edge_tuple(a, b);
            for (const size_t f : get_incident_fids_for_edge(a, b))
                m_face_attribute[f].m_quality = get_quality(f);
            reserve_free_slots(cell_slot_bound(e), 1);
            r3_c_refused = &qrs.s_C;
            const size_t s_C0 = qrs.s_C;
            const OpRules saved_rules = m_op_rules;
            m_op_rules = OpRules::TriWild;
            swap_hook_rs = &qrs;
            swap_hook_refused = false;
            std::vector<Tuple> made;
            const bool done = swap_edge(e, made);
            swap_hook_rs = nullptr;
            r3_fixup = nullptr;
            m_op_rules = saved_rules;
            if (!done && qrs.s_C == s_C0 && !swap_hook_refused) ++s_engine;
            return done;
        };
        const auto edge_ok = [&](const size_t a, const size_t b) {
            return valid_v(a) && valid_v(b) && try_tuple_from_edge({{a, b}}).has_value();
        };
        for (const auto& [q, t3] : bad) {
            if (!alive_tri(t3)) continue;
            std::vector<std::pair<double, std::array<size_t, 2>>> es;
            for (int j = 0; j < 3; ++j) {
                const size_t x = t3[size_t(j)], y = t3[size_t((j + 1) % 3)];
                es.push_back({(P(x) - P(y)).squaredNorm(), {{x, y}}});
            }
            std::sort(es.begin(), es.end());
            // 2D's swap: an edge of the triangle in two triangles, longest first.
            const auto try_swaps = [&]() {
                bool done = false;
                for (auto it = es.rbegin(); it != es.rend() && !done; ++it) {
                    const size_t a = it->second[0], b = it->second[1];
                    if (!edge_ok(a, b)) continue;
                    if (get_incident_fids_for_edge(a, b).size() != 2) continue;
                    done = try_swap(a, b);
                }
                return done;
            };
            const auto try_split = [&](const size_t a, const size_t b) {
                m_edge_split_mode = EdgeSplitMode::Midpoint;
                r3_c_refused = &q_C;
                const size_t c0 = q_C;
                const Tuple e = edge_tuple(a, b);
                reserve_free_slots(cell_slot_bound(e), 1);
                std::vector<Tuple> made;
                if (split_edge(e, made)) {
                    ++n_split;
                    return true;
                }
                ++(q_C > c0 ? n_split_C : n_split_other);
                return false;
            };
            switch (grow_r1253::quality_cell(
                es,
                [&] { return alive_tri(t3); },
                edge_ok,
                try_collapse,
                try_swaps,
                try_split)) {
            case grow_r1253::QOutcome::Collapse: ++n_col; break;
            case grow_r1253::QOutcome::Swap: ++n_swap; break;
            case grow_r1253::QOutcome::SplitRefused: ++n_none; break;
            default: break; // split, or the triangle gone (2D counts neither as "neither")
            }
        }
        size_t after = 0;
        for (const size_t fid : all_fids())
            after += amips_q(oriented_tri_vids(fid)) > m_params.stop_energy;
        logger().info(
            "\t[grow] round {} quality step: triangles with AMIPS > {} before {}, removed by a "
            "collapse {}, by a swap {}, split {} (refused: (C) {}, other {}), neither {}; "
            "after {}; refusals, collapses: O-alone {} off-O {} O-branch {} O-bend {} band {} "
            "O-link {} join {} rule-V {} flat {} engine {} (C) {}; swaps: O {} feature {} label "
            "{} flat {} (C) {} engine {}",
            round,
            m_params.stop_energy,
            bad.size(),
            n_col,
            n_swap,
            n_split,
            n_split_C,
            n_split_other,
            n_none,
            after,
            qrs.c_o_alone,
            qrs.c_off_o,
            qrs.c_o_branch,
            qrs.c_o_bend,
            qrs.c_band,
            qrs.c_o_link,
            qrs.c_join,
            qrs.c_rule_v,
            qrs.c_flat,
            c_engine,
            qrs.c_C,
            qrs.s_o,
            qrs.s_feature,
            qrs.s_label,
            qrs.s_flat,
            qrs.s_C,
            s_engine);
    };
    // R3d, one smoothing pass, the old loop's (TOpsLoop2d.cpp, t_ops_loop(), smoothing; Uday
    // 12-13): the engine's pass (smooth_all_vertices(1)) under TriWild's rules, AMIPS, the stored
    // quality refreshed first (its veto reads it), the frames off, m_t_ops on as in the old loop
    // (the tubes read the tags as stored). The vertex rules read the grow loop's O (on_front(),
    // the labels) through m_t_ops_grow_smooth_role and m_t_ops_grow_side_ok, not the loop's
    // face-label sides, which miss O's one- and zero-dimensional parts:
    //  - the domain wall frozen; a tracked point moves inside its anchor's ball; a vertex of a
    //    tracked curve moves by the engine's held move, inside its tube (the per-tag tubes,
    //    eps), as in the old loop;
    //  - every other vertex moves as one vertex: the rule on f at a vertex of O (side[v] 1;
    //    main.tex, Implementation), a vertex off O has no such rule; a front vertex moves under
    //    the rule on f at a front vertex and the rule on the front (front_within());
    //  - every move refused if a triangle inverts, by the engine's quality veto, or by the
    //    after-check (invariants(), m_t_ops_grow_check: the forbidden-face rule); a move off the
    //    tracked curves whose full step is refused tries shorter steps. As 3D's.
    // Its moves are not changes for convergence (of R3's changes the exit test reads only the
    // quality). R3 reads the engine's stored state: a vertex's feature dimension is 2 minus its
    // stored order (TriOptimizerMesh::substructure_order_of_vertex(); 3D's 3 minus), and the wall
    // is the box rule's sides (on_bbox_faces; smooth_before() refuses those vertices too). As 3D's.
    const auto feature_dim_v = [&](const size_t v) {
        return 2 - int(substructure_order_of_vertex(v));
    };
    // Log only: vert_capacity() where the last R3 started and ended (new vertices since).
    const auto r3d_smooth = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        const auto front_off = [&]() {
            size_t n = 0;
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                n += on_front(v) && std::abs(dist(v) - fdelta) > ftol;
            }
            return n;
        };
        rs.d_off_before = front_off();
        // Per vertex at the pass's start (labels and connectivity do not change in it, and a
        // vertex's own f only by its own move): its role, its side (1 O off the front, else 0),
        // f and position.
        const size_t nv = vert_capacity();
        std::vector<char> role(nv, 0), side(nv, 0);
        std::vector<Rational> f2_was(nv); // f^2 before the pass, at a vertex of O
        std::vector<Vector2d> was(nv);
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            was[v] = P(v);
            const bool wall = !m_vertex_attribute[v].on_bbox_faces.empty();
            if (wall) {
                ++rs.d_wall;
            } else {
                // A smoothing move answers to the rules on smoothing moves of main.tex,
                // Implementation (the rule on f below, the forbidden-face rule and the inversion
                // test in the after-check, the engine's tubes and anchors); on a tracked curve by
                // the engine's held move.
                role[v] = 1;
                side[v] = on_front(v) ? 2 : inO_v(v) ? 1 : 0;
                if (side[v]) f2_was[v] = f2(v);
                rs.d_ball += feature_dim_v(v) == 0; // a tracked point, held in its anchor's ball
            }
        }
        m_t_ops_grow_smooth_role = [&](const size_t v) { // called where the move of v starts
            if (v >= nv || role[v] == 0) return 0;
            return 1;
        };
        // The rule on f: "After a smoothing or a collapse, a vertex of O may have f > delta + tau
        // only if it was already a vertex of O with f > delta + tau before the operation, and the
        // operation did not raise f at it" (main.tex, Implementation); side[v] 1 at a vertex of O
        // off the front, 2 at a front vertex. At a front vertex with its lower side
        // (envelope_rule.tex): a front vertex not in I that is inside after the move was inside
        // before, and f did not fall; so a front vertex within tau of delta stays within tau, and
        // the others get no further from it. Then the rule on the front for the front edges at
        // it, (b) read with v where the pass found it (it moves once in the pass; its neighbours
        // where they are now). The rule on the front does not imply the rule on f at the vertex
        // (a move along a straight part of the front changes no front edge as a set and can take
        // a front vertex off the level set), nor the reverse (envelope_rule.tex, Proposition 4).
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector2d& p) {
            if (v >= nv || side[v] == 0) return true;
            const Rational q = I0.sq_dist(Vector2r(Rational(p[0]), Rational(p[1])));
            if (side[v] == 2) {
                bool ok = true;
                if (grow_exact::f_gt(q, cp.delta + cp.tau))
                    ok = grow_exact::f_gt(f2_was[v], cp.delta + cp.tau) && q <= f2_was[v];
                else if (grow_exact::f_lt(q, cp.delta - cp.tau) && m_vertex_extra[v].label != 1)
                    ok = grow_exact::f_lt(f2_was[v], cp.delta - cp.tau) && q >= f2_was[v];
                if (!ok) {
                    ++rs.d_env_f;
                    return false;
                }
                return front_within(front_at(v, p), front_at(v, was[v]), rs.d_env_a, rs.d_env_b);
            }
            const bool ok = grow_exact::f_le(q, cp.delta + cp.tau) || q <= f2_was[v];
            rs.d_side += ok ? 0 : 1;
            return ok;
        };
        for (const Tuple& f : get_faces()) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
        const OpRules saved_rules = m_op_rules;
        const bool t_ops_was = m_t_ops, frames = m_params.debug_output;
        m_op_rules = OpRules::TriWild;
        m_t_ops = true;
        m_params.debug_output = false;
        // R3d's moves of vertices off the tracked curves take tries (Optimize2d.cpp
        // smooth_after()). As 3D's.
        r3_moves = true;
        smooth_all_vertices(1);
        r3_moves = false;
        logger().info(
            "\t[grow] round {} (R3d) contact slide offered again: offers 0, vertices offered "
            "0 (distinct 0), moves taken 0, of the offered within l_k of the forbidden set "
            "where the pass ends 0",
            round);
        logger().info(
            "\t[grow] round {} (R3d) contact slide: failing front vertices 0 (removed by R3 0, off "
            "the front 0, frozen 0), given the slide 0; taken at t 0, at a shorter try 0, refused "
            "at "
            "every try 0 (for quality alone 0, inversion alone 0, otherwise 0; a reason at some "
            "try: "
            "inverted 0, quality 0, position 0, front rule 0, (C) 0; none reported 0; inversion "
            "and "
            "quality alone 0); the first try refused: inverted 0, quality 0, position 0, front "
            "rule "
            "0, (C) 0; the worst AMIPS of a moved vertex's triangles: median 0, max 0, above "
            "stop_energy 0; the front rule's F zone decided 0, accepted 0; tracked vertices given "
            "the slide 0, moved 0, refused at every try (halved) 0; moves to the target farther "
            "than "
            "l_k from the forbidden set where R3d ends 0, of them within l_k where it started 0",
            round);
        // The engine's rounding sweep (round_all_vertices()), as TriWild's local_operations()
        // follows every smoothing pass with it. A rounding moves no double position (it sets the
        // exact position to it) and is refused if a triangle at the vertex inverts; it asks no
        // invariants(). As 3D's. MEASURED: it rounded no
        // vertex in any round, outputs byte-identical to the loop without it; in 2D R3d's
        // smoothing pass leaves no vertex un-rounded, and none is un-rounded where R3b starts.
        rs.d_rounded = round_all_vertices();
        rs.ur_left = count_unrounded();
        m_params.debug_output = frames;
        m_t_ops = t_ops_was;
        m_op_rules = saved_rules;
        m_t_ops_grow_smooth_role = nullptr;
        m_t_ops_grow_side_ok = nullptr;
        rs.d_accepted = m_smooth_rejects.accepted.load();
        rs.d_pre_inverted = m_smooth_rejects.already_inverted.load();
        rs.d_envelope = m_smooth_rejects.envelope.load();
        rs.d_inverted = m_smooth_rejects.inverted.load();
        rs.d_quality = m_smooth_rejects.quality.load();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (v >= nv || P(v) == was[v]) continue;
            ++rs.d_moved;
            rs.d_moved_front += side[v] == 2;
            const int fd = feature_dim_v(v);
            rs.d_moved_curve += fd == 1;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve {}, tracked points {}; frozen: "
            "the domain wall {}, front vertices on a curve 0; refused: the "
            "side of the level set {}, a "
            "front vertex newly breaking (C) 0, a front edge further outside delta +- tol than "
            "before the slide (change G') 0 positions (of them AMIPS moves of front vertices off "
            "the level set 0), the sliding vertices it left in place 0 (of them with a front "
            "edge outside delta +- tol where the pass started 0; such sliding vertices 0); the "
            "engine "
            "(its counts include "
            "the level-set "
            "slide's inner solves): accepted {}, pre-inverted {}, envelope {}, inverted {}, "
            "quality {}; front vertices off the level set by more than tol {} -> {}; R3d {:.3f} s",
            round,
            rs.d_moved,
            rs.d_moved_front,
            rs.d_moved_curve,
            rs.d_moved_point,
            rs.d_wall,
            rs.d_side,
            rs.d_accepted,
            rs.d_pre_inverted,
            rs.d_envelope,
            rs.d_inverted,
            rs.d_quality,
            rs.d_off_before,
            rs.d_off_after,
            rs.t_smooth);
        logger().info(
            "\t[grow] round {} (R3d): the rounding sweep rounded {} vertices, un-rounded left {}",
            round,
            rs.d_rounded,
            rs.ur_left);
        {
            double worst = 0.;
            const auto [kept, total] = feature_retention(&worst);
            logger().info(
                "\t[grow] round {} (R3d): anchored tracked points given a move {}, moved {}; "
                "anchors with a vertex within their radius {} of {} (feature_retention(); the "
                "others' worst distance / radius {:.4g})",
                round,
                rs.d_ball,
                rs.d_moved_point,
                kept,
                total,
                worst);
        }
    };
    // CANDU_REMESH_1253: PR 1253's R3d (r3d_smooth()), copied, with anchored_v() and
    // forbidden_trees() it reads. Roles at the pass start: the domain wall frozen; a tracked point
    // with no anchor, or on the front, frozen; a front vertex on a tracked curve frozen; a front
    // vertex more than tol off the level set moves as a vertex of O (the side rule) under G' with
    // its F zone (m_t_ops_grow_front_ok); a front vertex within tol slides on the level set
    // (smooth_front_on_level_set(), projected, G' and (C) on each try); any other vertex, the
    // side rule f <= max(delta + tol, f before) at a vertex of O. Role 3 (its contact slide) and
    // the contact log are not brought: contact_to is empty here (its exit check makes it).
    const auto anchored_v = [&](const size_t v) {
        return m_track_feature_points &&
               m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT;
    };
    const auto forbidden_trees = [&](const decltype(all_edges())& edges, size_t& forb) {
        // The forbidden set of each band (allowed_*_k() false) as a spatial tree over the current
        // mesh: the edges of forbidden triangles not between two of them, and the forbidden
        // edges and vertices. As 3D's.
        MatrixXd V = MatrixXd::Zero(Eigen::Index(vert_capacity()), 2);
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            V.row(Eigen::Index(v)) = P(v).transpose();
        }
        std::vector<std::shared_ptr<SimplicialComplexBVH>> fbvh(nb);
        for (size_t k = 0; k < nb; ++k) {
            const int kk = int(k);
            std::vector<std::array<size_t, 2>> es;
            std::vector<size_t> ps;
            for (const auto& [a, b] : edges) {
                const auto fs = get_incident_fids_for_edge(a, b);
                size_t n_forbidden = 0;
                for (const size_t f : fs) n_forbidden += !allowed_face_k(kk, f);
                if (!allowed_edge_k(kk, a, b) ||
                    (n_forbidden > 0 && (n_forbidden < fs.size() || fs.size() == 1)))
                    es.push_back({{a, b}});
            }
            for (const Tuple& t : get_vertices()) {
                if (!allowed_vertex_k(kk, t.vid(*this))) ps.push_back(t.vid(*this));
            }
            forb += es.size() + ps.size();
            if (es.empty() && ps.empty()) continue;
            MatrixXi E(Eigen::Index(es.size()), 2), Pm(Eigen::Index(ps.size()), 1);
            for (size_t i = 0; i < es.size(); ++i)
                E.row(Eigen::Index(i)) << int(es[i][0]), int(es[i][1]);
            for (size_t i = 0; i < ps.size(); ++i) Pm(Eigen::Index(i), 0) = int(ps[i]);
            fbvh[k] = std::make_shared<SimplicialComplexBVH>();
            fbvh[k]->init(V, MatrixXi(0, 4), MatrixXi(0, 3), E, Pm);
        }
        return fbvh;
    };
    const auto r3d_smooth_1253 = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        const size_t band1_0 = smooth_contact_band_n;
        const auto front_off = [&]() {
            size_t n = 0;
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                n += on_front(v) && std::abs(dist(v) - fdelta) > ftol;
            }
            return n;
        };
        rs.d_off_before = front_off();
        // Per vertex at the pass's start (labels and connectivity do not change in it, and a
        // vertex's own f only by its own move): its role, its side (1 O off the front, else 0),
        // f and position.
        const size_t nv = vert_capacity();
        std::vector<char> role(nv, 0), side(nv, 0), front1(nv, 0);
        std::vector<double> f0(nv, 0.);
        std::vector<Vector2d> was(nv);
        // Whether each front edge at v (o_edge_e()), v at position q, lies inside delta +- tol on
        // all of it. pre_out: a sliding vertex with a front edge outside it where the pass starts
        // (a take's front edge).
        const auto front_in_band = [&](const size_t v, const Vector2d& q) {
            for (const size_t u : link(v)) {
                if (!o_edge_e(v, u)) continue;
                if (!grow_r1253::in_band(
                        [&] { return bx->min_distance({{q, P(u)}}); },
                        [&] { return bx->max_distance({{q, P(u)}}); },
                        fdelta,
                        ftol))
                    return false;
            }
            return true;
        };
        std::vector<char> pre_out(nv, 0);
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            was[v] = P(v);
            f0[v] = dist(v);
            const bool wall = !m_vertex_attribute[v].on_bbox_faces.empty();
            const int fd = feature_dim_v(v);
            const grow_r1253::Role rl = grow_r1253::smooth_role(
                2,
                wall,
                fd,
                fd == 0 && anchored_v(v),
                on_front(v),
                contact_to.count(v) > 0,
                on_level_set(v));
            using R = grow_r1253::Role;
            if (rl == R::Wall) {
                ++rs.d_wall;
            } else if (rl == R::Point) {
                ++rs.d_point;
            } else if (rl != R::Other) {
                if (rl == R::Contact) {
                    // EXPERIMENTAL step 8, fourth try, as 3D's (smooth_front_to_forbidden()); since
                    // the seventh, one on a tracked curve too, by the held move.
                    role[v] = 3;
                    side[v] = 1;
                } else if (rl == R::FrontFeature) {
                    ++rs.d_front_curve;
                } else if (rl == R::FrontOff) {
                    // A front vertex more than tol off the level set (a front stopped by contact
                    // or by l_k) moves as a vertex of O does: the side rule, no inverted
                    // triangle, the engine's quality veto, and (C) for every front vertex whose
                    // star the move changes. As 3D's (TOpsGrow3d.cpp, R3d, which says why; Uday
                    // 12-15, "Give remeshing freedom ... envelopes and the tolerance band are the
                    // only holds"); before step 10 such a vertex was frozen. MEASURED (the 65
                    // cases, step 10, on the stall refinement): 395 moves given over the R3d
                    // passes; rounds the same; 5 outputs changed (dd_c, dd_c_in, dd_d, dd_d_in,
                    // dd_regions), the worst AMIPS down in 2 (dd_c_in 63.3 -> 49.3), up in 2
                    // (dd_c 79.5 -> 84.1), all below stop_energy.
                    // EXPERIMENTAL step 8, eighth try: such a move answers to the front rule too
                    // (m_t_ops_grow_front_ok, the two zones, as roles 2 and 3; in the side hook
                    // below), as 3D's (TOpsGrow3d.cpp, R3d, which says what measured it there).
                    role[v] = 1;
                    side[v] = 1;
                    front1[v] = 1;
                    ++smooth_contact_n;
                } else {
                    role[v] = 2;
                    if (!front_in_band(v, P(v))) {
                        pre_out[v] = 1;
                        ++rs.d_band_pre;
                    }
                }
            } else {
                role[v] = 1;
                side[v] = inO_v(v) ? 1 : 0;
                rs.d_ball += fd == 0; // an anchored tracked point
            }
        }
        m_t_ops_grow_smooth_role = [&](const size_t v) { return v < nv ? int(role[v]) : 0; };
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector2d& p) {
            if (v >= nv || side[v] == 0) return true;
            const bool ok = grow_r1253::side_ok(bx->distance(p), f0[v], fdelta, ftol);
            rs.d_side += ok ? 0 : 1;
            if (!ok || !front1[v]) return ok;
            const bool front_ok = m_t_ops_grow_front_ok(v, was[v], p);
            smooth_contact_band_n += front_ok ? 0 : 1;
            return front_ok;
        };
        std::vector<char> band_refused(nv, 0);
        // EXPERIMENTAL step 8, sixth try: the front rule over the exit's two zones. For a front
        // edge at v, out_LS = max(0, delta - tol - g_min, g_max - delta - tol) and out_F =
        // max(0, d_F(v) - l_k), d_F the distance to the forbidden set (PROVISIONAL: at v alone,
        // the tree over the positions where the pass starts; none: infinite). After the move,
        // where out_F < out_LS the edge may end no further outside the union of the zones than
        // before (out_F' <= min(out_LS, out_F)); elsewhere G' as before. fz_n: edges the F zone
        // decided, fz_ok: of them accepted (log only).
        size_t forb_n = 0, fz_n = 0, fz_ok = 0;
        const auto ftree = forbidden_trees(all_edges(), forb_n);
        const auto out_F = [&](const size_t v, const Vector2d& p) {
            const auto& t = ftree[size_t(std::max(0, band_v(v)))];
            if (!t) return std::numeric_limits<double>::infinity();
            return grow_r1253::out_f(t->squared_dist(p), l_term);
        };
        m_t_ops_grow_front_ok = [&](const size_t v, const Vector2d& x, const Vector2d& q) {
            const double of0 = out_F(v, x), of1 = out_F(v, q);
            for (const size_t u : link(v)) {
                if (!o_edge_e(v, u)) continue;
                const double lo0 = bx->min_distance({{x, P(u)}}),
                             hi0 = bx->max_distance({{x, P(u)}});
                const double lo1 = bx->min_distance({{q, P(u)}}),
                             hi1 = bx->max_distance({{q, P(u)}});
                if (grow_r1253::
                        front_move_ok(lo0, hi0, lo1, hi1, of0, of1, fdelta, ftol, fz_n, fz_ok))
                    continue;
                ++rs.d_band;
                if (v < nv) band_refused[v] = 1;
                return false;
            }
            return true;
        };
        r3_c_refused = &rs.d_C;
        for (const Tuple& f : get_faces()) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
        const OpRules saved_rules = m_op_rules;
        const bool t_ops_was = m_t_ops, frames = m_params.debug_output;
        m_op_rules = OpRules::TriWild;
        m_t_ops = true;
        m_params.debug_output = false;
        // R3d's level-set slides ask (C) on each try (m_t_ops_grow_slide_tries, TOpsLoop2d.cpp),
        // and its moves of vertices off the tracked curves take tries
        // (m_t_ops_grow_smooth_tries, Optimize2d.cpp smooth_after()). As 3D's (step 10; before
        // it the engine's one step, whose (C) refusal refused the move, and (C) asked once after
        // a slide's last try). MEASURED (the 65 cases, step 10, each on the ones before it): the
        // tries, 138 moves taken at a shorter try, 1 refused at every try; rounds 74 -> 75 (dd_d
        // 2 -> 3), 5 outputs changed, worst AMIPS lower in 4 (dd_d 91.2 -> 75.2, dd_d_in 74.2 ->
        // 52.1, dd_regions 73.0 -> 58.2, dd_c_in 62.0 -> 54.9); (C) on each slide try, 3 outputs
        // changed, rounds and worst AMIPS the same.
        m_t_ops_grow_smooth_tries = true;
        m_t_ops_grow_slide_tries = true;
        m_t_ops_grow_r1253 = true;
        r3_moves = true;
        smooth_all_vertices(1);
        r3_moves = false;
        m_t_ops_grow_smooth_tries = false;
        m_t_ops_grow_slide_tries = false;
        m_t_ops_grow_r1253 = false;
        // The engine's rounding sweep (round_all_vertices()), as TriWild's local_operations()
        // follows every smoothing pass with it. A rounding moves no double position (it sets the
        // exact position to it) and is refused if a triangle at the vertex inverts; it asks no
        // invariants(), so it is not checked against (C), as smooth_before()'s rounding is not;
        // the end of R3 reads every vertex's (C) again (c_stale). As 3D's. MEASURED: it rounded no
        // vertex in any round, outputs byte-identical to the loop without it; in 2D R3d's
        // smoothing pass leaves no vertex un-rounded, and none is un-rounded where R3b starts.
        rs.d_rounded = round_all_vertices();
        rs.ur_left = count_unrounded();
        m_params.debug_output = frames;
        m_t_ops = t_ops_was;
        m_op_rules = saved_rules;
        m_t_ops_grow_smooth_role = nullptr;
        m_t_ops_grow_side_ok = nullptr;
        m_t_ops_grow_front_ok = nullptr;
        rs.d_accepted = m_smooth_rejects.accepted.load();
        rs.d_pre_inverted = m_smooth_rejects.already_inverted.load();
        rs.d_envelope = m_smooth_rejects.envelope.load();
        rs.d_inverted = m_smooth_rejects.inverted.load();
        rs.d_quality = m_smooth_rejects.quality.load();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (v < nv && band_refused[v] && P(v) == was[v]) {
                ++rs.d_band_v;
                rs.d_band_v_pre += pre_out[v];
            }
            if (v >= nv || P(v) == was[v]) continue;
            ++rs.d_moved;
            rs.d_moved_front += role[v] == 2;
            const int fd = feature_dim_v(v);
            rs.d_moved_curve += fd == 1;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (R3 of PR 1253, R3d): one smoothing pass, vertices moved {}, of "
            "them sliding on the level set {}, on a tracked curve {}, tracked points {}; frozen: "
            "the domain wall {}, tracked points {}, front vertices on a curve {}; refused: the "
            "side rule {}, (C) {}, slide positions by G' {} (of them moves of front vertices off "
            "the level set {}), sliding vertices left in place by G' {} (of them with a front edge "
            "outside the band where the pass started {}; such sliding vertices {}); the engine: "
            "accepted {}, pre-inverted {}, envelope {}, inverted {}, quality {}; front vertices "
            "off the level set by more than tol {} -> {}; R3d {:.3f} s",
            round,
            rs.d_moved,
            rs.d_moved_front,
            rs.d_moved_curve,
            rs.d_moved_point,
            rs.d_wall,
            rs.d_point,
            rs.d_front_curve,
            rs.d_side,
            rs.d_C,
            rs.d_band,
            smooth_contact_band_n - band1_0,
            rs.d_band_v,
            rs.d_band_v_pre,
            rs.d_band_pre,
            rs.d_accepted,
            rs.d_pre_inverted,
            rs.d_envelope,
            rs.d_inverted,
            rs.d_quality,
            rs.d_off_before,
            rs.d_off_after,
            rs.t_smooth);
    };
    // Front vertices where the pre-condition fails (the take's own test, TAKE_CHECK).
    const auto front_breaking_C = [&]() {
        size_t n = 0;
        TakeStats none;
        std::vector<size_t> none_vs;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (on_front(v) && take(v, none, TAKE_CHECK, none_vs)) ++n;
        }
        return n;
    };
    // R3: R3a, R3b, R3c, R3d, each operation keeping (C) (r3_begin(), r3_end(): the band maps
    // from the labels after); then every triangle's orientation (a collapse, a swap or a move
    // changes triangles without a new vertex, which the per-batch check reads), and the (C) count.
    // The envelope's reach after R3: each tracked curve edge, the wall left out, and whether the
    // held collapse's after-check would test it (TriOptimizerMesh::collapse_cache_edges() collects
    // an edge at the removed vertex with stored tracking and both ends on the stored surface;
    // surface_envelope_for_edge() must give it a tube). The stored tracking is the engine's, set
    // at load from the tags and carried by the operations, not the tracked curves read here.
    const auto envelope_reach = [&](RemeshStats& rs) {
        for (const auto& [a, b] : all_edges()) {
            if (!curve_e(a, b) || get_incident_fids_for_edge(a, b).size() < 2) continue;
            ++rs.env_edges;
            const EdgeAttributes& at = m_edge_attribute[eid_of(a, b)];
            if (!at.m_is_surface_fs || !m_vertex_attribute[a].m_is_on_surface ||
                !m_vertex_attribute[b].m_is_on_surface || !surface_envelope_for_edge({{a, b}}, at))
                ++rs.env_untested[feature_e(a, b)];
        }
    };
    struct ExitFront
    {
        size_t edges = 0, verts = 0; // front simplices tested
        size_t e_fail = 0, v_fail = 0; // failing
        size_t v_beyond = 0; // log only: the front vertices that are beyond
        // Log only: every front vertex that fails the front part of the exit test, by its clause:
        // beyond (the v_beyond counted), or not beyond with a gap cut due (v_fail - v_beyond).
        // Complete, in vertex order; the log line after the test prints them all.
        std::vector<size_t> beyond_vs, due;
        // The front vertices on dOmega; of them, failing; exempt, that is, inside and not failing;
        // of the exempt, those with every triangle at them in O. A pass says nothing of f at the
        // exempt ones, so their number is reported.
        size_t dom = 0, dom_fail = 0, dom_exempt = 0, dom_full = 0;
    };
    // The exit test's clauses on the front (main.tex, Implementation): "every front vertex lies
    // within the vertex tolerance of the target level set, unless it lies inside the level set,
    // no gap cut is due at it ..., and the local growth operation at it changes nothing (at the
    // end of a round this follows from the previous condition, lem:queue, and need not be
    // tested); no tested point of the front (the front vertices, and optionally the midpoints of
    // the front edges or the centroids of the front faces) has f > delta + max_tol; and the round
    // deferred no local growth operation to a later round, that is, no gap cut is due at a front
    // vertex at the end of the round". A gap cut is due at v when a breaking simplex of St(v) is
    // not smaller than l (breaks_c()). So a front vertex fails when it is beyond or a gap cut is
    // due at it; a tested midpoint fails when f > delta + max_tol there. settle_mark "edge" tests
    // the midpoints of the front edges, "face" the centroids of the front faces (for d = 2 the
    // front has no faces), those of the edges of O on dOmega among them (the comment at I0). No
    // excuse, no split, no change of the sizing.
    const auto exit_front = [&]() {
        ExitFront x;
        for (const auto& [a, b] : (settle_level == 1 ? all_edges() : decltype(all_edges()){})) {
            if (band_e(a, b) < 0) continue;
            const std::vector<size_t> fs = get_incident_fids_for_edge(a, b);
            bool front = fs.size() == 1; // on dOmega
            for (const size_t f : fs) front = front || band_f(f) < 0;
            if (!front) continue;
            ++x.edges;
            const Vector2r pa = m_vertex_attribute[a].pos(), pb = m_vertex_attribute[b].pos();
            const Vector2r mid((pa[0] + pb[0]) / Rational(2), (pa[1] + pb[1]) / Rational(2));
            x.e_fail += grow_exact::f_gt(I0.sq_dist(mid), cp.delta + cp.max_tol);
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            ++x.verts;
            const bool out = beyond(v);
            const bool fails = out || breaks_c(v);
            x.v_beyond += out;
            x.v_fail += fails;
            if (out) x.beyond_vs.push_back(v);
            if (fails && !out) x.due.push_back(v);
            if (!vertex_is_on_domain_boundary(v)) continue;
            ++x.dom;
            x.dom_fail += fails;
            if (fails || vf(v).side != grow_exact::Side::Inside) continue;
            ++x.dom_exempt;
            bool full = true;
            for (const size_t f : get_one_ring_fids_for_vertex(v)) full = full && band_f(f) >= 0;
            x.dom_full += full;
        }
        return x;
    };
    // Log only: as 3D's, one dimension down (fold vertices; forbidden
    // triangles by their edges, edges, vertices).
    std::set<size_t> nf_growth_folds;
    const auto nf_tally = [&](const size_t rnd, const char* when, const bool at_growth) {
        std::vector<size_t> fv;
        const size_t nfold = count_folds(&fv, true).folds;
        const auto X = [&](const size_t v) -> Eigen::Vector2d {
            return m_vertex_attribute[v].m_posf;
        };
        std::vector<std::array<size_t, 2>> fseg;
        std::vector<size_t> fpt;
        if (!fv.empty()) {
            for (const size_t fid : all_fids())
                if (!allowed_face_k(0, fid)) {
                    const auto t = oriented_tri_vids(fid);
                    for (int i = 0; i < 3; ++i) fseg.push_back({{t[i], t[(i + 1) % 3]}});
                }
            for (const auto& e : all_edges())
                if (!allowed_edge_k(0, e[0], e[1])) fseg.push_back(e);
            for (const Tuple& t : get_vertices())
                if (!allowed_vertex_k(0, t.vid(*this))) fpt.push_back(t.vid(*this));
        }
        size_t far = 0, fresh = 0;
        for (const size_t v : fv) {
            const Eigen::Vector2d q = X(v);
            double d = std::numeric_limits<double>::infinity();
            for (const auto& g : fseg) d = std::min(d, nf_dist_seg(q, X(g[0]), X(g[1])));
            for (const size_t w : fpt) d = std::min(d, (X(w) - q).norm());
            far += d > 2 * l_term;
            fresh += !nf_growth_folds.count(v);
        }
        if (at_growth) nf_growth_folds = std::set<size_t>(fv.begin(), fv.end());
        size_t nfront = 0, nin = 0, nfail = 0;
        std::string fail_list;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            ++nfront;
            nin += vf(v).side == grow_exact::Side::Inside;
            const bool by = beyond(v), gd = !by && breaks_c(v);
            if (by || gd) {
                ++nfail;
                if (fail_list.size() < 600)
                    fail_list += fmt::format(
                        " [v{} at {:.4g} {:.4g}: {}{}]",
                        v,
                        m_vertex_attribute[v].m_posf[0],
                        m_vertex_attribute[v].m_posf[1],
                        by ? "beyond" : "gap cut due",
                        vf(v).side == grow_exact::Side::Inside ? ", inside" : "");
            }
        }
        logger().info(
            "\t[grow] round {} NOFOLD {}: fold vertices {} (listed {}), farther than 2 l from the "
            "forbidden simplices {}, not fold vertices after this round's Growth phase {}; front "
            "vertices {}, inside {}, failing the exit test {}:{}",
            rnd,
            when,
            nfold,
            fv.size(),
            far,
            at_growth ? std::string("-") : std::to_string(fresh),
            nfront,
            nin,
            nfail,
            fail_list);
    };
    // CANDU_REMESH_1253: PR 1253's remesh_r3(), its order: R3a, R3b, the quality step, R3c,
    // R3d, the end of R3 (c_stale), the orientation check, the (C) count. Its after-R3 splits
    // are not brought (see the switch). The op dump (od_ev) as today's, one more event.
    const auto remesh_r3_1253 = [&](RemeshStats& rs) {
        r3_begin();
        const double t0 = elapsed();
        od_s = -1, od_op = 0;
        od_ev("end-of-growth");
        grow_r1253::Order order; // PR 1253's order of the operations (grow_r1253::run_order())
        order.split = [&]() {
            r3_c_refused = &rs.a_C;
            rs.splits = r3a_split();
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) R3a split: splits {}, refused by (C) {}",
                round,
                rs.splits,
                rs.a_C);
            od_ev("remeshing-splits");
        };
        order.collapse = [&]() {
            // The stored quality the engine's AMIPS rule reads, fresh (r3b_collapse()).
            for (const Tuple& f : get_faces()) {
                m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
            }
            r3b_collapse(rs);
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) R3b collapse: collapses {}, refused: flat {}, "
                "O-alone {}, off-O {}, O-branch {}, O-bend {}, band {}, O-link {}, join {}, rule-V "
                "{}, "
                "(C) {}",
                round,
                rs.collapses,
                rs.c_flat,
                rs.c_o_alone,
                rs.c_off_o,
                rs.c_o_branch,
                rs.c_o_bend,
                rs.c_band,
                rs.c_o_link,
                rs.c_join,
                rs.c_rule_v,
                rs.c_C);
            od_ev("remeshing-collapses");
        };
        order.quality = [&]() {
            r3q_ops();
            od_ev("remeshing-quality-step");
        };
        order.swap = [&]() {
            r3c_swap(rs);
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) R3c swap: swaps {}, refused: O {}, feature {}, "
                "label {}, flat {}, (C) {}",
                round,
                rs.swaps,
                rs.s_o,
                rs.s_feature,
                rs.s_label,
                rs.s_flat,
                rs.s_C);
            od_ev("remeshing-swaps");
            rs.t_passes += elapsed() - t0;
        };
        order.smooth = [&]() { r3d_smooth_1253(rs); };
        order.end = [&]() {
            r3_end();
            od_ev("remeshing-smoothing");
            for (const Tuple& t : get_vertices()) { // PR 1253's r3_end(): brk_c against a reading
                const size_t v = t.vid(*this);
                rs.c_stale += (breaks_c(v) ? 1 : 0) != (v < brk_c.size() ? brk_c[v] : 0);
            }
            envelope_reach(rs);
            oriented_from = 0;
            const bool oriented = positively_oriented(round, 0);
            if (!oriented) stopped = true;
            rs.c_after = front_breaking_C();
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) end: orientation check {}, (C) state stale {}, "
                "front vertices breaking (C) {}; after-R3 splits: not run (they read PR 1253's "
                "exit "
                "check)",
                round,
                oriented ? "passed" : "failed",
                rs.c_stale,
                rs.c_after);
        };
        grow_r1253::run_order(order);
    };
    const auto remesh_r3 = [&](RemeshStats& rs) {
        if (r1253) {
            remesh_r3_1253(rs);
            return;
        }
        r3_begin();
        {
            std::vector<FrontSeg> g;
            for (const auto& [a, b] : all_edges())
                if (front_edge(a, b)) g.push_back({{P(a), P(b)}});
            front_F = front_envelope(g, front_F_eps);
        }
        const double t0 = elapsed();
        od_s = -1, od_op = 0;
        od_ev("end-of-growth");
        rs.splits = r3a_split();
        od_ev("remeshing-splits");
        if (!redo_vs.empty() && u_redo_split) { // CANDU_REDO=1: the splits alone
            r3_end();
            front_F.reset();
            return;
        }
        // The stored quality the engine's AMIPS rule reads, fresh (r3b_collapse()).
        for (const Tuple& f : get_faces()) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
        r3b_collapse(rs);
        od_ev("remeshing-collapses");
        r3c_swap(rs);
        od_ev("remeshing-swaps");
        rs.t_passes += elapsed() - t0;
        r3d_smooth(rs);
        r3_end();
        od_ev("remeshing-smoothing");
        front_F.reset();
        logger().info(
            "\t[grow] round {} (R3): the rule on the front, eps = l / 4 = {:.6g}: collapses of "
            "front vertices admitted {}, refused off a front edge {}, by (a) {}, by (b) {}; "
            "smoothing moves of front vertices refused by the rule on f {}, by (a) {}, by (b) {}; "
            "front vertices smoothed {}",
            round,
            front_eps,
            rs.c_env_ok,
            rs.c_front,
            rs.c_env_a,
            rs.c_env_b,
            rs.d_env_f,
            rs.d_env_a,
            rs.d_env_b,
            rs.d_moved_front);
        envelope_reach(rs);
        oriented_from = 0;
        if (!positively_oriented(round, 0)) stopped = true;
        rs.c_after = front_breaking_C();
    };
    // The round's log after R3: the front's f_k / delta_k, edge length / (l s), the worst AMIPS,
    // and the simplices of O (of I) with a face outside O (outside I), which must be none.
    const auto remesh_state = [&]() {
        double fmin = std::numeric_limits<double>::infinity(), fmax = -fmin, lmin = fmin,
               lmax = -fmin, qmax = 0.;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            const double r = dist_k(band_v(v), P(v)) / deltas[size_t(band_v(v))];
            fmin = std::min(fmin, r);
            fmax = std::max(fmax, r);
        }
        size_t open = 0;
        const auto lab_v = [&](const size_t v) { return m_vertex_extra[v].label; };
        const auto lab_e = [&](const size_t a, const size_t b) {
            return m_edge_extra[eid_of(a, b)].label;
        };
        // a face of a simplex with label l: in O if l != 0, in I if l == 1
        const auto under = [](const int l, const int lf) {
            return l == 0 || (lf != 0 && (l != 1 || lf == 1));
        };
        for (const auto& [a, b] : all_edges()) {
            const double r = (P(a) - P(b)).norm() / (m_params.l * sizing(a, b));
            lmin = std::min(lmin, r);
            lmax = std::max(lmax, r);
            const int l = lab_e(a, b);
            open += !under(l, lab_v(a)) || !under(l, lab_v(b));
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            qmax = std::max(qmax, amips_q(vs));
            const int l = m_face_extra[fid].label;
            for (int j = 0; j < 3; ++j) {
                open += !under(l, lab_v(vs[j])) || !under(l, lab_e(vs[j], vs[(j + 1) % 3]));
            }
        }
        return fmt::format(
            "front f/delta {:.4f} to {:.4f}, edge length / (l s) {:.4g} to {:.4g}, worst AMIPS "
            "{:.4g}, simplices of O or of I with a face outside it {} (must be 0)",
            fmin,
            fmax,
            lmin,
            lmax,
            qmax,
            open);
    };
    // CANDU_SIZE_INPUT=1 (prototype; unset = no change): as 3D's: the sizing field starts from the
    // input mesh.
    const bool u_s0 = u_env("CANDU_SIZE_INPUT", 0) != 0;
    if (u_s0)
        for (const auto& [a, b] : all_edges()) {
            const double x =
                1.000001 * std::sqrt((P(a) - P(b)).squaredNorm() / m_params.splitting_l2);
            for (const size_t v : {a, b})
                m_vertex_attribute[v].m_sizing_scalar =
                    std::max(m_vertex_attribute[v].m_sizing_scalar, x);
        }
    {
        double smin = std::numeric_limits<double>::infinity(), smax = 0;
        for (const Tuple& t : get_vertices()) {
            smin = std::min(smin, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
            smax = std::max(smax, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
        }
        logger().info(
            "\t[grow] R3: target length l {:.6g} ({:.4g} delta, {:.4g} l_k), sizing "
            "scalars s {:.4g} to {:.4g}; split at >= {:.4g} l s, collapse below {:.4g} l s",
            m_params.l,
            m_params.l / fdelta,
            m_params.l / l_term,
            smin,
            smax,
            std::sqrt(m_params.splitting_l2) / m_params.l,
            std::sqrt(m_params.collapsing_l2) / m_params.l);
    }
    // R3 reads the stored state. Where 2D differs from 3D: no stored vertex order to set here
    // (3D's init_vertex_order()), 2D's orders being read live from the stored edges
    // (TriMesh::get_order_of_vertex()).
    { // Task LINKS2D, log only: I against the premise of sec:onedim
        // Edges of I in no triangle of I; vertices of I in an edge of I but in no triangle of I;
        // vertices of O at the start where the manifold rule (links) fails. The rule decides on
        // these as written (no special case).
        size_t i_e = 0, i_v = 0, r2_bad = 0;
        for (const auto& [a, b] : all_edges()) {
            if (m_edge_extra[eid_of(a, b)].label != 1) continue;
            bool in_t = false;
            for (const size_t f : get_incident_fids_for_edge(a, b))
                in_t = in_t || m_face_extra[f].label == 1;
            i_e += !in_t;
        }
        for (const Tuple& tv : get_vertices()) {
            const size_t v = tv.vid(*this);
            if (m_vertex_extra[v].label == 1) {
                bool in_t = false, in_e = false;
                for (const size_t f : get_one_ring_fids_for_vertex(v))
                    in_t = in_t || m_face_extra[f].label == 1;
                for (const size_t y : link(v)) in_e = in_e || m_edge_extra[eid_of(v, y)].label == 1;
                i_v += in_e && !in_t;
            }
            r2_bad += inO_v(v) && !lk_rule2(LkState(), v);
        }
        logger().info(
            "\t[grow] LINKS setup: edges of I in no triangle of I {}, vertices of I in an edge of "
            "I and in no triangle of I {}; vertices of O at the start where the manifold rule "
            "(links) fails {}",
            i_e,
            i_v,
            r2_bad);
    }
    // I_{<k} as the labels give it now: edges, vertices, components, the vertices on other than two
    // of its edges (ends and junctions), length. Components, V - E and the ends and junctions are
    // the input's for the whole run; low_bad counts the
    // rounds where they are not (must be 0).
    struct LowState
    {
        size_t e = 0, v = 0, comp = 0, ends = 0;
        double len = 0;
        bool same_topology(const LowState& o) const
        {
            return comp == o.comp && ends == o.ends && v + o.e == o.v + e;
        }
    };
    const auto low_state = [&]() {
        LowState r;
        std::map<size_t, std::vector<size_t>> adj;
        for (const auto& [a, b] : all_edges()) {
            if (!low_e(a, b)) continue;
            ++r.e;
            r.len += (P(a) - P(b)).norm();
            adj[a].push_back(b);
            adj[b].push_back(a);
        }
        r.v = adj.size();
        std::set<size_t> seen;
        for (const auto& [v, ys] : adj) {
            r.ends += ys.size() != 2;
            if (!seen.insert(v).second) continue;
            ++r.comp;
            std::vector<size_t> stack{v};
            while (!stack.empty()) {
                const size_t x = stack.back();
                stack.pop_back();
                for (const size_t y : adj[x])
                    if (seen.insert(y).second) stack.push_back(y);
            }
        }
        return r;
    };
    // The outside of the domain is forbidden, and the rules at a vertex of I_{<k} are stated for a
    // vertex off dOmega only: the run stops where I_{<k} has a vertex on dOmega.
    for (const Tuple& t : get_vertices()) {
        const size_t v = t.vid(*this);
        if (vertex_is_on_domain_boundary(v) && low_v(v))
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: vertex {} at ({:.6g}, {:.6g}), of an edge of the input "
                "complex that is in none of its triangles, lies on the boundary of the domain; the "
                "outside of the domain is forbidden, and the rules are not stated there",
                v,
                P(v).x(),
                P(v).y());
    }
    const LowState low0 = low_state();
    size_t low_bad = 0;
    // DEBUG_growth_round_log: the per-round diagnostics below that only feed the log run, or are
    // skipped and logged as "not read". As 3D's (the comment there): each writes only its own
    // counts, so the end mesh does not depend on it.
    const bool rlog = m_offset_params.debug_growth_round_log;
    const auto read_or = [&](const auto& x) {
        return rlog ? fmt::format("{}", x) : std::string("not read");
    };
    const std::map<int, std::pair<size_t, int64_t>> cr_curves0 = cr_curves(); // Task A2
    for (round = 1; round <= max_rounds; ++round) {
        const double t_round = elapsed();
        od_round = round, od_pass = 0, od_s = -1, od_op = 0;
        if (round == 1) od_ev("start");
        if (rlog && !low_state().same_topology(low0)) ++low_bad;
        // The round's R3 counts.
        RemeshStats rs;
        bool round_stop = false; // the exit test passed: G after Growth, quality after R3
        double t_r3 = 0;
        // The cut tests kept from earlier rounds stay, and only those of edges with a vertex no
        // longer in the mesh are dropped, to bound the memory: a kept answer is read only where
        // both ends are where they were when the test ran. As 3D's (the comment there).
        for (auto it = cr_memo.begin(); it != cr_memo.end();) {
            const bool gone = std::any_of(it->first.begin(), it->first.end(), [&](const size_t v) {
                return v >= vert_capacity() || !tuple_from_vertex(v).is_valid(*this);
            });
            it = gone ? cr_memo.erase(it) : std::next(it);
        }
        std::vector<size_t> F; // the front vertices at the round's start
        for (const Tuple& t : get_vertices())
            if (on_front(t.vid(*this))) F.push_back(t.vid(*this));
        size_t batches = 0;
        TakeStats st;
        std::vector<size_t> claimed_vs;
        // Claim-first counts: takes from queue1; of them after the round's first take from
        // queue2; vertices pushed to queue2; of them, vertices that later took without restoring
        // (from queue1, or at their turn in queue2); restoring takes; vertices breaking (C) again
        // after their own restoring take (they wait for the next round).
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        {
            // "The loop takes the vertices of Q1, and those of Q2, by the smallest f first,
            // compared exactly through f^2, which is rational at a vertex, then by the vertex
            // index" (main.tex, Implementation).
            using Key = std::pair<Rational, size_t>; // (f^2, index)
            const auto key = [&](const size_t v) { return Key{f2(v), v}; };
            const auto before = [](const Key& x, const Key& y) {
                return grow_exact::f_order_less(
                    x.first,
                    int64_t(x.second),
                    y.first,
                    int64_t(y.second));
            };
            std::set<Key, decltype(before)> queue1(before), queue2(before);
            // The gap cuts made at each vertex taken from Q2 in the round, and the longest edge
            // at it when it was first taken (the log line after the round).
            std::map<size_t, std::pair<size_t, double>> gap_cuts_at;
            for (const size_t v : F) queue1.insert(key(v));
            std::vector<size_t> pre_ring;
            size_t pre_vcap = 0;
            const auto note_pre = [&](const size_t s) {
                pre_ring = link(s);
                pre_ring.push_back(s);
                pre_vcap = vert_capacity();
                if (kc_on) kc_vs.insert(pre_ring.begin(), pre_ring.end());
            };
            // After an operation (or a gap cut and an operation) at s that changed the mesh or O:
            // "insert in queue Q1 the front vertices in the closed stars of s, of the vertices of
            // Lk(s) before the operation, and of the vertices that the operation made"; after a
            // vertex of Q2, Lk(s) is read before the gap cut (main.tex, Implementation). pre_ring
            // holds s and Lk(s) as note_pre() read them; the vertices made have indices from
            // pre_vcap on. Q2 is left as it is. Nothing is inserted after an operation that changed
            // nothing.
            const auto after_take =
                [&](const size_t s, const size_t splits0, const bool fill = true) {
                    ++batches;
                    stopped = !positively_oriented(round, batches);
                    if (!fill) return; // CANDU_ONEPASS
                    if (claimed_vs.empty() && st.splits() == splits0) return;
                    std::vector<size_t> w = pre_ring;
                    w.push_back(s);
                    for (size_t v = pre_vcap; v < vert_capacity(); ++v)
                        if (tuple_from_vertex(v).is_valid(*this)) w.push_back(v);
                    const auto put = [&](const size_t x) {
                        if (on_front(x)) queue1.insert(key(x));
                    };
                    for (const size_t x : w) {
                        put(x);
                        for (const size_t y : link(x)) put(y);
                    }
                };
            // A take without restoring at s; false (nothing happens) if a simplex of St(s) breaks
            // (C) with diameter >= l_k.
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                od_op = batches + 1, od_s = long(s);
                if (!take(s, st, TAKE_NO_SPLIT, claimed_vs)) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                after_take(s, splits0);
                return true;
            };
            // "For each s in Q1 ... check if the pre-condition is satisfied. If yes, perform the
            // local growth operation and, if it changed the mesh or O, insert in queue Q1 [the
            // three sets]. If not, insert the vertex s in queue Q2. Keep repeating until Q1 is
            // empty" (main.tex, Implementation). Q1 is taken by the queue key, a vertex off the
            // front dropped. thm:round-ends proves that a round ends (d <= 3); more than 100 x the
            // vertex slots taken from Q1 in one round contradicts it and throws.
            size_t q1_pops = 0, r2_passes = 0;
            // CANDU_QUEUE_RULE=1 (unset = no change; Uday 12-26): Growth
            // takes a front vertex, from either queue or in a sweep of max_tol cuts, only if it is
            // not on the level set (within tau) or a front edge at it is past max_tol. As 3D
            // (TOpsGrow3d.cpp), where the reason and the measurement are.
            const auto qr_takes = [&](const size_t s) {
                if (kc_on && s < kc_v0 && !kc_zone.count(s) &&
                    (!kc_wide || vf(s).side == grow_exact::Side::OnLevelSet))
                    return false; // CANDU_KEEP_CUT
                if (vf(s).side != grow_exact::Side::OnLevelSet) {
                    if (kc_wide && s < kc_v0) kc_took.insert(s);
                    return true;
                }
                for (const size_t x : link(s))
                    if (front_edge(s, x) && cr_test(ekey(s, x)).rule > 1) return true;
                return false;
            };
            const auto drain = [&]() {
                od_queue = "Q1", ++od_pass;
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity())
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: round {}: queue1 popped {} times, more than "
                            "100 x the {} vertices (thm:round-ends says a round ends)",
                            round,
                            q1_pops,
                            vert_capacity());
                    const size_t s = queue1.begin()->second;
                    queue1.erase(queue1.begin());
                    if (!on_front(s)) continue;
                    if (u_qr && !qr_takes(s)) continue;
                    // A beyond front vertex is taken as every other: the offset growth operation at
                    // it cuts, then gives up (take()).
                    if (take_no_split(s)) {
                        ++q1_takes;
                        q1_after_q2 += q2_takes > 0;
                        continue;
                    }
                    if (u_thenq1 && r2_passes > 0)
                        continue; // CANDU_ONEPASS 2: nothing happens to it
                    queue2.insert(key(s));
                    q2_pushed.insert(s);
                }
            };
            // R2 (below) re-checks a vertex of queue2 without restoring first (the take, if (C) now
            // holds), else restores (C) and takes (none if (C) still breaks after the pass). Every
            // take that can be done goes before any restoring (Uday 12-13; measured: round 1,
            // takes 137 and 138 left vertices that could take without restoring while the
            // restoring takes went on).
            size_t r1_passes = 0, n_restored = 0, n_nothing = 0;
            std::string per_r1 = "-";
            {
                // CANDU_MT_SWEEP: the Q1 / Q2 passes, run once, and once more after a sweep that cut.
                const auto swp_passes = [&](const bool swp_first) {
                    drain();
                    // The changed round (Uday 12-24): "Q1 empty: take each front vertex s of Q2: a
                    // gap cut if the pre-condition still fails, then the operation if it holds,
                    // then L3. When all are taken, back to L2"; "the round ends when Q1 is empty
                    // and Q2 holds no front vertex". A vertex may be taken from Q2 more than once
                    // in a round: after a gap cut at s, L3 puts s in Q1 again and L2 puts it in Q2
                    // if the pre-condition still fails, so the gap cut is repeated at s until every
                    // simplex that breaks the pre-condition at s is smaller than l. No cap: at one
                    // vertex the gap cuts stop after at most
                    // 1 + log2(longest edge at s / l), because each gap cut splits the edges at s before
                    // the others. Why: with at most one gap cut per vertex in a round, a remeshing
                    // without a rule on Psi can undo that gap cut in every round (a 2D example: one
                    // gap cut at s, three collapses give back the same state), and no round ends
                    // with no gap cut due. take(TAKE_RESTORED) checks again, makes the gap cut if
                    // the pre-condition still fails, and the operation if it then holds.
                    const auto restorable = [&](const size_t s) { return on_front(s); };
                    const auto any_restorable = [&]() {
                        for (const Key& q : queue2)
                            if (restorable(q.second)) return true;
                        return false;
                    };
                    if (swp_first) {
                        r1_passes = 1;
                        per_r1 = fmt::format("{}/{}", st.n_claimed, st.cuts);
                    } else
                        ++r1_passes;
                    logger().info(
                        "\t[grow] round {} R1 pass 1: claims {}, cuts {}; queue2 {}",
                        round,
                        st.n_claimed,
                        st.cuts,
                        queue2.size());
                    while (!stopped && any_restorable()) {
                        ++r2_passes;
                        const size_t q2_size = queue2.size(), restored0 = n_restored,
                                     nothing0 = n_nothing, claimed0 = st.n_claimed,
                                     splits00 = st.splits();
                        const std::vector<Key> q2(queue2.begin(), queue2.end());
                        for (const Key& q : q2) {
                            if (stopped) break;
                            const size_t s = q.second;
                            if (!queue2.count(q) || !restorable(s)) continue;
                            queue2.erase(q);
                            if (u_qr && !qr_takes(s)) continue;
                            ++q2_takes;
                            ++n_restored;
                            claimed_vs.clear();
                            const size_t splits0 = st.splits(), passes0 = st.passes;
                            if (!gap_cuts_at.count(s)) {
                                double longest = 0;
                                for (const size_t x : link(s))
                                    longest = std::max(longest, (P(x) - P(s)).norm());
                                gap_cuts_at[s] = {0, longest};
                            }
                            note_pre(s);
                            od_queue = "Q2", od_op = batches + 1, od_s = long(s);
                            take(s, st, TAKE_RESTORED, claimed_vs);
                            gap_cuts_at[s].first += st.passes - passes0;
                            n_nothing += claimed_vs.empty() && st.splits() == splits0;
                            after_take(s, splits0, !u_onepass);
                        }
                        logger().info(
                            "\t[grow] round {} R2 pass {}: queue2 {}, taken {} (changed nothing "
                            "{}), "
                            "splits {}, claims {}",
                            round,
                            r2_passes,
                            q2_size,
                            n_restored - restored0,
                            n_nothing - nothing0,
                            st.splits() - splits00,
                            st.n_claimed - claimed0);
                        if (u_onepass) break;
                        const size_t c0 = st.n_claimed, k0 = st.cuts;
                        drain();
                        ++r1_passes;
                        per_r1 += fmt::format(", {}/{}", st.n_claimed - c0, st.cuts - k0);
                        logger().info(
                            "\t[grow] round {} R1 pass {}: claims {}, cuts {}; queue2 {}",
                            round,
                            r1_passes,
                            st.n_claimed - c0,
                            st.cuts - k0,
                            queue2.size());
                        if (u_thenq1) break;
                    }
                };
                const bool first = u_redo ? redo_first : round == 1;
                const auto first_pass = [&]() {
                    if (u_keep && !first) queue1.clear();
                    swp_passes(true);
                };
                redo_vs.clear();
                if (!(u_redo && first)) first_pass();
                // CANDU_KEEP_CUT: kc is the mesh and O as they were before the cut on trial, a copy
                // kept up to date over the stars that a kept cut changed. As 3D's.
                const auto [kc_mv, kc_mt] = kc_members_2d();
                auto& kc_V = this->*kc_mv;
                auto& kc_T = this->*kc_mt;
                struct
                {
                    std::vector<std::decay_t<decltype(kc_V[0])>> v;
                    std::vector<std::decay_t<decltype(kc_T[0])>> t;
                    std::decay_t<decltype(m_vertex_attribute.m_attributes)> va;
                    std::decay_t<decltype(m_vertex_extra.m_attributes)> vx;
                    std::decay_t<decltype(m_edge_attribute.m_attributes)> ea;
                    std::decay_t<decltype(m_edge_extra.m_attributes)> ex;
                    std::decay_t<decltype(m_face_attribute.m_attributes)> fa;
                    std::decay_t<decltype(m_face_extra.m_attributes)> fx;
                } kc;
                std::unordered_set<size_t>
                    kc_off; // the front vertices off the level set before the cut
                size_t kc_t0 = 0, kc_kept = 0, kc_undone = 0, kc_skipped = 0, kc_far_n = 0;
                // The undone cuts: the edge, and the triangles (index, O or not) at its ends then.
                std::map<std::vector<size_t>, std::vector<size_t>> kc_tried;
                const auto kc_around = [&](const std::vector<size_t>& x) {
                    std::vector<size_t> a;
                    for (const size_t v : x)
                        for (const size_t f : get_one_ring_fids_for_vertex(v))
                            a.push_back(2 * f + size_t(inO_f(f)));
                    return a;
                };
                const auto kc_skip = [&](const std::vector<size_t>& x) {
                    if (!u_keep) return false;
                    const auto it = kc_tried.find(x);
                    if (it == kc_tried.end() || it->second != kc_around(x)) return false;
                    ++kc_skipped;
                    return true;
                };
                auto kc_od_f = od_f;
                auto kc_od_v = od_v;
                const auto kc_left = [&](const size_t v) { // a front vertex off the level set
                    if (band_v(v) < 0 || vf(v).side == grow_exact::Side::OnLevelSet) return false;
                    for (const size_t f : get_one_ring_fids_for_vertex(v))
                        if (band_f(f) < 0) return true;
                    return false;
                };
                un_t.clear(), un_c.clear();
                const auto kc_copy = [&](auto& to, const auto& from, const size_t i) {
                    if (i >= from.size()) return;
                    if (i >= to.size()) to.resize(i + 1);
                    to[i] = from[i];
                };
                const auto kc_tri = [&](const size_t f, const bool back) {
                    const auto cp1 = [&](auto& live, auto& kept, const size_t i) {
                        if (back)
                            kc_copy(live, kept, i);
                        else
                            kc_copy(kept, live, i);
                    };
                    if (back)
                        kc_T[f] = kc.t[f];
                    else {
                        if (f >= kc.t.size()) kc.t.resize(f + 1);
                        kc.t[f] = kc_T[f];
                    }
                    cp1(m_face_attribute.m_attributes, kc.fa, f);
                    cp1(m_face_extra.m_attributes, kc.fx, f);
                    for (size_t i = 0; i < 3; ++i) {
                        cp1(m_edge_attribute.m_attributes, kc.ea, 3 * f + i);
                        cp1(m_edge_extra.m_attributes, kc.ex, 3 * f + i);
                    }
                };
                const auto kc_vtx = [&](const size_t v, const bool back) {
                    if (back) {
                        kc_V[v] = kc.v[v];
                        m_vertex_attribute.m_attributes[v] = kc.va[v];
                        m_vertex_extra.m_attributes[v] = kc.vx[v];
                        return;
                    }
                    if (v >= kc.v.size()) kc.v.resize(v + 1);
                    kc.v[v] = kc_V[v];
                    kc_copy(kc.va, m_vertex_attribute.m_attributes, v);
                    kc_copy(kc.vx, m_vertex_extra.m_attributes, v);
                };
                const auto kc_all = [&]() {
                    if (nb != 1) log_and_throw_error("CANDU_KEEP_CUT is written for one band only");
                    kc_off.clear();
                    for (size_t v = 0; v < vert_capacity(); ++v) {
                        kc_vtx(v, false);
                        if (!kc_V[v].m_is_removed && kc_left(v)) kc_off.insert(v);
                    }
                    for (size_t f = 0; f < tri_capacity(); ++f) kc_tri(f, false);
                };
                if (u_keep && !stopped) kc_all();
                // How far the farthest point of an edge past max_tol is from the level set, 0 for
                // one that no rise or dip rule applies to; the rise side in floating point. It
                // orders the cuts and compares edges, and decides no cut. As 3D's.
                using E2 = std::array<size_t, 2>;
                std::map<E2, double> kc_far_memo,
                    kc_far_t; // kc_far_t: where on the edge, the rise side
                const auto kc_far = [&](const E2& e) {
                    if (const auto it = kc_far_memo.find(e); it != kc_far_memo.end())
                        return it->second;
                    double d = 0;
                    const CrT t = cr_test(e);
                    const auto at = [&](const Rational& x) {
                        const double y = x.to_double();
                        return std::abs(dist_k(0, P(e[0]) + y * (P(e[1]) - P(e[0]))) - delta);
                    };
                    if (t.rule == 2) {
                        std::tie(d, kc_far_t[e]) = kc_top(e, t.cut.t.to_double());
                        const VtxF &a = vf(e[0]), &b = vf(e[1]);
                        if (const auto y = grow_exact::dip_on_edge(
                                I0,
                                grow_exact::lift(a.p),
                                grow_exact::lift(b.p),
                                a.f2,
                                b.f2,
                                cp))
                            d = std::max(d, at(y->t));
                    } else if (t.rule == 3)
                        d = at(t.cut.t);
                    return kc_far_memo[e] = d;
                };
                double kc_d = 0; // of the edge cut
                long kc_s = -1; // the front vertex a trial of the first part is for
                double kc_s_off = 0; // |f - delta| there before the trial
                std::set<size_t> kc_folds; // the fold vertices before the cut
                size_t kc_fold_n = 0, kc_deep_n = 0, kc_short_n = 0;
                const auto kc_folds_of = [&](const std::vector<size_t>& vs) { // as 3D's
                    std::set<size_t> f = nf_folds(vs);
                    for (auto it = f.begin(); u_unr && it != f.end();) {
                        bool forb = false;
                        for (const size_t t : get_one_ring_fids_for_vertex(*it))
                            forb = forb || un_forb(t) || (un_open(t) && un_gap(t) == 2);
                        it = forb ? f.erase(it) : std::next(it);
                    }
                    return f;
                };
                const auto kc_live = [&]() {
                    std::vector<size_t> all;
                    for (const Tuple& t : get_vertices()) all.push_back(t.vid(*this));
                    return all;
                };
                const auto kc_all_folds = [&]() {
                    un_t.clear();
                    kc_folds = kc_folds_of(kc_live());
                };
                if (u_keep) kc_all_folds();
                const auto kc_begin = [&](const std::vector<size_t>& fs, const double d) {
                    if (!u_keep) return;
                    kc_d = d;
                    kc_on = true;
                    kc_vs.clear(), kc_dump.clear();
                    kc_v0 = vert_capacity(), kc_t0 = tri_capacity();
                    if (od_o.is_open()) kc_od_f = od_f, kc_od_v = od_v;
                    for (const size_t f : fs)
                        for (const size_t v : oriented_tri_vids(f)) kc_vs.insert(v);
                    kc_zone = kc_vs;
                };
                // The trial's end: true if the cut is kept; undo: it is undone in any case.
                const auto kc_end = [&](const bool gap = false, const bool undo = false) {
                    if (!u_keep) return true;
                    kc_on = false;
                    for (size_t v = kc_v0; v < vert_capacity(); ++v) kc_vs.insert(v);
                    bool ok = !undo;
                    un_t.clear();
                    std::vector<size_t> nearer; // CANDU_NEARER: the vertices it leaves
                    for (const size_t v : kc_vs)
                        if (ok && !kc_V[v].m_is_removed && !kc_off.count(v) && kc_left(v) &&
                            !unreachable(v)) {
                            ok = u_near && kc_s >= 0 && std::abs(dist(v) - delta) <= kc_s_off - tol;
                            nearer.push_back(v);
                        }
                    if (ok && kc_s >= 0 && !kc_V[size_t(kc_s)].m_is_removed &&
                        kc_left(size_t(kc_s)) && !unreachable(size_t(kc_s)))
                        ok = false;
                    kc_far_n += !ok && !undo;
                    if (gap) ok = true;
                    // the edge x was on the front before: in exactly one triangle of O
                    const auto was = [&](const E2& x) {
                        if (x[0] >= kc_v0 || x[1] >= kc_v0) return false;
                        size_t n = 0;
                        for (const size_t f : kc.v[x[0]].m_conn_tris)
                            n += kc.t[f].find(x[1]) >= 0 && kc.fx[f].label != 0;
                        return n == 1;
                    };
                    if (ok && !gap) {
                        std::set<E2> es;
                        std::vector<size_t> live;
                        for (const size_t v : kc_vs) {
                            if (kc_V[v].m_is_removed) continue;
                            live.push_back(v);
                            for (const size_t y : link(v))
                                if (front_edge(v, y)) es.insert(ekey(v, y)), live.push_back(y);
                        }
                        for (const E2& e : es)
                            if (ok && kc_far(e) >= kc_d && !was(e)) ok = false;
                        kc_deep_n += !ok;
                        if (ok) {
                            for (const E2& e : es)
                                if (ok && kc_s < 0 && e[0] < kc_v0 && e[1] >= kc_v0 &&
                                    (P(e[0]) - P(e[1])).norm() < l_term)
                                    ok = false;
                            kc_short_n += !ok;
                        }
                        if (ok) {
                            const std::set<size_t> now = kc_folds_of(live);
                            ok = std::includes(
                                kc_folds.begin(),
                                kc_folds.end(),
                                now.begin(),
                                now.end());
                            kc_fold_n += !ok;
                            if (ok) {
                                for (const size_t v : live) kc_folds.erase(v);
                                kc_folds.insert(now.begin(), now.end());
                            }
                        }
                    }
                    // The triangles at the vertices of the triangles at kc_vs, before and after: an
                    // edge's record is at its lowest triangle, which may be one ring further out.
                    const auto ring = [&](const std::set<size_t>& vs) {
                        std::set<size_t> fs;
                        for (const size_t v : vs) {
                            fs.insert(kc_V[v].m_conn_tris.begin(), kc_V[v].m_conn_tris.end());
                            if (v < kc_v0)
                                fs.insert(kc.v[v].m_conn_tris.begin(), kc.v[v].m_conn_tris.end());
                        }
                        return fs;
                    };
                    std::set<size_t> vs = kc_vs;
                    for (const size_t f : ring(kc_vs)) {
                        for (size_t i = 0; i < 3; ++i) vs.insert(kc_T[f][i]);
                        if (f < kc_t0)
                            for (size_t i = 0; i < 3; ++i) vs.insert(kc.t[f][i]);
                    }
                    const std::set<size_t> fs = ring(vs);
                    if (ok) {
                        ++kc_kept;
                        for (const size_t v : vs) {
                            kc_vtx(v, false);
                            if (kc_off.count(v) && (kc_V[v].m_is_removed || !kc_left(v)))
                                kc_off.erase(v);
                            if (gap && !kc_V[v].m_is_removed && kc_left(v)) kc_off.insert(v);
                        }
                        kc_off.insert(nearer.begin(), nearer.end());
                        for (const size_t f : fs) kc_tri(f, false);
                        for (size_t f = kc_t0; f < tri_capacity(); ++f) kc_tri(f, false);
                        if (od_o.is_open()) {
                            od_o << kc_dump;
                            if (od_flush) od_o.flush();
                        }
                        return true;
                    }
                    ++kc_undone;
                    un_t.clear(); // found on the trial's mesh
                    for (const size_t v : vs)
                        if (v < kc_v0) kc_vtx(v, true);
                    for (const size_t f : fs)
                        if (f < kc_t0) kc_tri(f, true);
                    for (size_t v = kc_v0; v < vert_capacity(); ++v) {
                        un_c.erase(v);
                        kc_V[v].m_conn_tris.clear();
                        kc_V[v].m_is_removed = true;
                        kc_vtx(v, false);
                    }
                    for (size_t f = kc_t0; f < tri_capacity(); ++f) {
                        kc_T[f].m_is_removed = true;
                        kc_tri(f, false);
                    }
                    for (const size_t f : fs) {
                        if (f >= kc_t0 || kc_T[f].m_is_removed) continue;
                        const auto t = oriented_tri_vids(f);
                        if (inO_f(f)) fband[fkey(f)] = 0;
                        for (size_t j = 0; j < 3; ++j) {
                            const size_t w = t[(j + 1) % 3];
                            if (inO_e(t[j], w)) eband[ekey(t[j], w)] = 0;
                            set_vband(t[j], inO_v(t[j]) ? 0 : -1);
                        }
                    }
                    queue1.clear(), queue2.clear();
                    if (od_o.is_open()) od_f = kc_od_f, od_v = kc_od_v;
                    return false;
                };
                if (u_redo && first && u_scut) {
                    size_t n_e = 0, n_c = 0;
                    std::vector<E2> es;
                    for (const auto& [a, b] : all_edges()) es.push_back(ekey(a, b));
                    std::sort(es.begin(), es.end());
                    for (const E2& e : es) {
                        ++n_e;
                        if (inO_e(e[0], e[1]) || beyond(e[0]) || beyond(e[1])) continue;
                        if (0.5 * (dist(e[0]) + dist(e[1]) + (P(e[0]) - P(e[1])).norm()) < delta)
                            continue; // f <= that on e
                        const Rational x(kc_top(e, 0.5).second);
                        const Vector2r a = vf(e[0]).p, b = vf(e[1]).p, q = a + (b - a) * x;
                        if (Rational(0) < x && x < Rational(1) &&
                            grow_exact::f_gt(I0.sq_dist(q), cp.delta + cp.tau))
                            od_why = "start", split_mid(e[0], e[1], x), ++n_c;
                    }
                    logger().info("\t[grow] round {} START_CUT: edges {}, cut {}", round, n_e, n_c);
                    if (n_c > 0) kc_all(), kc_all_folds();
                }
                if (u_redo && first) {
                    kc_begin(all_fids(), std::numeric_limits<double>::infinity());
                    kc_on = false;
                    kc_buf = true;
                    first_pass();
                    kc_buf = false;
                    std::string l;
                    un_t.clear();
                    size_t n_unr = 0;
                    if (!stopped)
                        for (size_t v = 0; v < kc_v0; ++v)
                            if (!kc_V[v].m_is_removed && kc_left(v)) {
                                if (unreachable(v)) {
                                    ++n_unr;
                                    continue;
                                }
                                redo_vs.push_back(v);
                                l += fmt::format(
                                    " v{} f/delta {:.3g} at {:.5g} {:.5g};",
                                    v,
                                    dist(v) / delta,
                                    P(v)[0],
                                    P(v)[1]);
                            }
                    std::vector<Vector2d> mid; // the fold vertices
                    if (!stopped)
                        for (const size_t v : kc_folds_of(kc_live()))
                            if (!kc_folds.count(v)) mid.push_back(P(v));
                    if ((!redo_vs.empty() || !mid.empty()) && redo_n < 12) {
                        ++redo_n;
                        kc_end(false, true);
                        for (const Vector2d& p : mid) { // the triangle with the largest smallest
                                                        // barycentric coordinate
                            double best = -std::numeric_limits<double>::infinity();
                            std::array<size_t, 3> at{};
                            for (const size_t f : all_fids()) {
                                const auto q = oriented_tri_vids(f);
                                Eigen::Matrix2d M;
                                for (int i = 0; i < 2; ++i)
                                    M.col(i) = P(q[size_t(i) + 1]) - P(q[0]);
                                const Vector2d b = M.inverse() * (p - P(q[0]));
                                const double m = std::min(b.minCoeff(), 1 - b.sum());
                                if (m > best) best = m, at = q;
                            }
                            l += fmt::format(" fold at {:.5g} {:.5g};", p[0], p[1]);
                            redo_vs.insert(redo_vs.end(), at.begin(), at.end());
                        }
                    } else {
                        redo_vs.clear();
                        redo_first = false;
                        if (od_o.is_open()) od_o << kc_dump;
                        kc_all();
                        kc_all_folds();
                    }
                    logger().info(
                        "\t[grow] round {} REDO: the pass from I {}, vertices where the level set "
                        "cannot be reached {}, vertices it left {}",
                        round,
                        redo_first ? "undone" : "kept",
                        n_unr,
                        l);
                }
                if (u_keep && redo_vs.empty() && round > 1) { // the first part, from round 2 on
                    const size_t n0 = kc_off.size();
                    size_t tries = 0, kept = 0, gaps = 0, wide = 0;
                    for (bool again = true; again && !stopped;) {
                        again = false;
                        std::vector<std::pair<double, size_t>> L;
                        for (const size_t v : kc_off) L.emplace_back(-std::abs(dist(v) - delta), v);
                        std::sort(L.begin(), L.end());
                        un_t.clear();
                        for (const auto& [d, v] : L) {
                            const bool unr = unreachable(v); // no try, a gap cut only if due
                            if (unr && !breaks_c(v)) continue;
                            for (int att = unr ? 1 : 0; att < 2 && !stopped && kc_off.count(v);
                                 ++att) {
                                const std::vector<size_t> id(
                                    size_t(att) + 1,
                                    v); // {v}, {v, v}: its two tries
                                if (!unr && !kc_skip(id)) { // else: undone before, and no triangle
                                                            // at it has changed since
                                    ++tries;
                                    kc_begin(
                                        get_one_ring_fids_for_vertex(v),
                                        std::numeric_limits<double>::infinity());
                                    kc_s = long(v);
                                    kc_s_off = std::abs(dist(v) - delta);
                                    kc_wide = att == 1;
                                    kc_took = {v};
                                    queue1.insert(key(v));
                                    swp_passes(false);
                                    kc_wide = false;
                                    const bool ok = kc_end();
                                    kc_s = -1;
                                    if (ok) {
                                        again = true, ++kept, wide += size_t(att);
                                        break;
                                    }
                                    for (const size_t w : kc_took) {
                                        const std::vector<size_t> iw(size_t(att) + 1, w);
                                        kc_tried[iw] = kc_around(iw);
                                    }
                                }
                                if (att == 0) continue;
                                kc_begin(
                                    get_one_ring_fids_for_vertex(v),
                                    std::numeric_limits<double>::infinity());
                                claimed_vs.clear();
                                note_pre(v);
                                od_queue = "GAP", od_op = batches + 1, od_s = long(v);
                                const bool cut = take(v, st, TAKE_GAP, claimed_vs);
                                batches += cut;
                                kc_end(true);
                                if (cut) again = true, ++gaps;
                            }
                        }
                    }
                    logger().info(
                        "\t[grow] round {} KEEP_FIRST: front vertices off the level set {}, trials "
                        "{}, kept {} (with the others {}), gap cuts kept at a vertex {} times, "
                        "left {}",
                        round,
                        n0,
                        tries,
                        kept,
                        wide,
                        gaps,
                        kc_off.size());
                }
                size_t kc_past =
                    std::numeric_limits<size_t>::max(); // past max_tol after the sweep before
                for (int sw_k = 1; u_swp && !stopped && redo_vs.empty();
                     ++sw_k) { // the comment at u_swp
                    const size_t kc_k0 = kc_kept, kc_u0 = kc_undone;
                    std::set<std::array<size_t, 2>> sw_es;
                    for (const Tuple& vt : get_vertices()) {
                        const size_t v = vt.vid(*this);
                        if (!on_front(v)) continue;
                        if (u_qr && !qr_takes(v)) continue;
                        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
                            const auto t = oriented_tri_vids(f);
                            for (size_t j = 0; j < 3; ++j)
                                if (!u_keep || front_edge(t[j], t[(j + 1) % 3]))
                                    sw_es.insert(ekey(t[j], t[(j + 1) % 3]));
                        }
                    }
                    std::vector<std::array<size_t, 2>> sw_L;
                    for (const auto& e : sw_es)
                        if (cr_test(e).rule > 1) sw_L.push_back(e);
                    if (u_keep) // the farthest from the level set first
                        std::sort(sw_L.begin(), sw_L.end(), [&](const auto& x, const auto& y) {
                            const double a = kc_far(x), b = kc_far(y);
                            return a != b ? a > b : x < y;
                        });
                    size_t sw_n[2] = {0, 0}, sw_q = 0, sw_ops = 0;
                    const int od_pass0 = od_pass;
                    for (size_t k = 0; k < sw_L.size() && !stopped; ++k) {
                        const auto& e = sw_L[k];
                        if (!tuple_from_vertex(e[0]).is_valid(*this) ||
                            !tuple_from_vertex(e[1]).is_valid(*this) ||
                            !try_tuple_from_edge(e).has_value())
                            continue;
                        const CrT t = cr_test(e);
                        if (t.rule < 2) continue;
                        bool due = false; // still at a front vertex that Growth takes
                        for (const size_t f : get_incident_fids_for_edge(e[0], e[1]))
                            for (const size_t v : oriented_tri_vids(f))
                                due = due || (on_front(v) && (!u_qr || qr_takes(v)));
                        if (!due) continue;
                        if (kc_skip({e[0], e[1]})) continue;
                        Rational tt = t.cut.t;
                        if (t.rule == 2 && u_keep) { // the rise next to the largest f, as 3D's
                            kc_far(e);
                            if (const auto it = kc_far_t.find(e); it != kc_far_t.end()) {
                                const Rational y(it->second);
                                const Vector2r a = vf(e[0]).p, q = a + (vf(e[1]).p - a) * y;
                                if (Rational(0) < y && y < Rational(1) &&
                                    grow_exact::f_ge(I0.sq_dist(q), cp.delta + cp.max_tol))
                                    tt = y;
                            }
                        } else if (t.rule == 2) { // the rise at the largest f of the edge
                            const VtxF &va = vf(e[0]), &vb = vf(e[1]);
                            const auto rg = grow_exact::edge_f_range(
                                I0,
                                grow_exact::lift(va.p),
                                grow_exact::lift(vb.p),
                                va.f2,
                                vb.f2);
                            if (rg.ok && Rational(0) < rg.t_max && rg.t_max < Rational(1))
                                tt = rg.t_max;
                        }
                        od_queue = "SWEEP", od_pass = int(k + 1), od_op = sw_L.size(), od_s = -1;
                        const int sw_c = t.rule - 2;
                        kc_begin(get_incident_fids_for_edge(e[0], e[1]), u_keep ? kc_far(e) : 0.);
                        const size_t m = vert_capacity();
                        cr_apply(e, &tt);
                        ++sw_n[sw_c];
                        if (on_front(m)) sw_q += queue1.insert(key(m)).second;
                        const size_t b0 = batches; // Growth at the cut just made
                        swp_passes(false);
                        sw_ops += batches - b0;
                        if (kc_end()) continue;
                        --sw_n[sw_c];
                        kc_tried[{e[0], e[1]}] = kc_around({e[0], e[1]});
                    }
                    od_pass = od_pass0;
                    logger().info(
                        "\t[grow] round {} MT_SWEEP: edges tested {}, listed {}, rise cuts {}, dip "
                        "cuts {}, "
                        "vertices queued {}, operations in the extra passes {}",
                        round,
                        sw_es.size(),
                        sw_L.size(),
                        sw_n[0],
                        sw_n[1],
                        sw_q,
                        sw_ops);
                    logger().info(
                        "\t[grow] round {} MT_SWEEP3: sweep {}, edges tested {}, rise cuts {}, "
                        "dip cuts {}, "
                        "vertices queued {}, operations in the extra passes {}",
                        round,
                        sw_k,
                        sw_es.size(),
                        sw_n[0],
                        sw_n[1],
                        sw_q,
                        sw_ops);
                    if (u_keep) { // the front edges still past max_tol, the farthest, in tau
                        size_t p_e = 0;
                        double far = 0;
                        for (const auto& [a, b] : all_edges())
                            if (front_edge(a, b))
                                if (const double d = kc_far(ekey(a, b)); d > 0)
                                    ++p_e, far = std::max(far, d / tol);
                        logger().info(
                            "\t[grow] round {} KEEP_CUT: sweep {}, kept {}, undone tries {} (front "
                            "vertices left {}, not nearer {}, shorter than l {}, fold {}), not "
                            "tried again {}, waiting 0; front edges past max_tol {}, front "
                            "triangles 0, farthest {:.3g} tol; front vertices off the level set "
                            "{}",
                            round,
                            sw_k,
                            kc_kept - kc_k0,
                            kc_undone - kc_u0,
                            std::exchange(kc_far_n, 0),
                            std::exchange(kc_deep_n, 0),
                            std::exchange(kc_short_n, 0),
                            std::exchange(kc_fold_n, 0),
                            std::exchange(kc_skipped, 0),
                            p_e,
                            far,
                            kc_off.size());
                        if (u_kstop && p_e >= std::exchange(kc_past, p_e)) break;
                    }
                    if (stopped || sw_n[0] + sw_n[1] == 0) break;
                    if (sw_k >= 100) {
                        logger().info(
                            "\t[grow] round {} MT_SWEEP_GUARD: 100 sweeps, stop repeating",
                            round);
                        break;
                    }
                }
                // MT_MEASURE, log only: at the end of the Growth phase, the front edges to which
                // the
                // rise or the dip rule applies, and min / max of (f - delta) / tau over the front
                // edges. Not with CANDU_KEEP_CUT, whose own line has it: it was 61 % of a run
                // (disks).
                if (!u_keep) {
                    size_t ne = 0, nr = 0, nd = 0;
                    double lo = 1e300, hi = -1e300;
                    for (const auto& [a, b] : all_edges()) {
                        if (band_e(a, b) < 0) continue;
                        const std::vector<size_t> fs = get_incident_fids_for_edge(a, b);
                        bool front = fs.size() == 1;
                        for (const size_t f : fs) front = front || band_f(f) < 0;
                        if (!front) continue;
                        ++ne;
                        const VtxF &va = vf(a), &vb = vf(b);
                        const Vector3r pa = grow_exact::lift(va.p), pb = grow_exact::lift(vb.p);
                        nr += bool(grow_exact::rise_on_edge(I0, pa, pb, va.f2, vb.f2, cp));
                        nd += bool(grow_exact::dip_on_edge(I0, pa, pb, va.f2, vb.f2, cp));
                        const auto rg = grow_exact::edge_f_range(I0, pa, pb, va.f2, vb.f2);
                        if (!rg.ok) continue;
                        const double d = cp.delta.to_double(), t = cp.tau.to_double();
                        hi = std::max(hi, (std::sqrt(rg.f2_max.to_double()) - d) / t);
                        lo = std::min(lo, (std::sqrt(rg.f2_min.to_double()) - d) / t);
                    }
                    logger().info(
                        "\t[grow] round {} MT_MEASURE: front edges {}, rise-due {}, dip-due {}, "
                        "distance from {:.3f} to {:.3f} tau",
                        round,
                        ne,
                        nr,
                        nd,
                        lo,
                        hi);
                }
            }
            // The largest number of gap cuts made at one vertex in the round, beside that vertex's
            // bound 1 + log2(longest edge at s / l), 1 if that edge is shorter than l, with the
            // longest edge read when s was first taken from Q2 in the round.
            {
                size_t v_max = 0, n_max = 0;
                double longest = 0;
                for (const auto& [v, x] : gap_cuts_at) {
                    if (x.first <= n_max) continue;
                    v_max = v;
                    n_max = x.first;
                    longest = x.second;
                }
                logger().info(
                    "\t[grow] round {}: largest number of gap cuts at one vertex {} (vertex {}), "
                    "its bound 1 + log2(longest edge at it / l) {:.3f}",
                    round,
                    n_max,
                    v_max,
                    longest < l_term ? 1. : 1. + std::log2(longest / l_term));
            }
            // st starts the round at 0: its claims and cuts are the round's.
            logger().info(
                "\t[grow] GD2D round {}: Rule 1 (purity): take candidates dropped, edges of "
                "tracked curves {}, vertices {}; removed by give-ups, edges 0, vertices 0",
                round,
                st.gd_drop_e,
                st.gd_drop_v);
            for (size_t j = 0; j < 2; ++j)
                logger().info(
                    "\t[grow] LINKS round {} {}: tested {}, made {}, refused: by the manifold rule "
                    "(links) at s {}, at another vertex only {}, by the meeting set only {}",
                    round,
                    j == 0 ? "claims" : "give-ups",
                    st.lk_op[j][0],
                    st.lk_op[j][1],
                    st.lk_op[j][2],
                    st.lk_op[j][3],
                    st.lk_op[j][4]);
            // Task A2, log only: this round's cut rules (the comment at cr_at())
            // Edges of the triangles at front vertices to which a rule applies now, at the end
            // of Growth: main.tex leaves none at a vertex whose step ran last.
            std::set<std::array<size_t, 2>> left;
            // CANDU_CUT_AT_S, log only: of those edges, the ones with an inside end and a beyond
            // end (the root rule's edges, not cut).
            std::set<std::array<size_t, 2>> root_left;
            for (const Tuple& tv : get_vertices()) {
                if (!rlog || !on_front(tv.vid(*this))) continue;
                for (const auto& e : cf_edges_at(tv.vid(*this))) {
                    if (cr_test(e).rule != 0) left.insert(e);
                    const auto a = vf(e[0]).side, b = vf(e[1]).side;
                    if ((a == grow_exact::Side::Inside && b == grow_exact::Side::Beyond) ||
                        (a == grow_exact::Side::Beyond && b == grow_exact::Side::Inside))
                        root_left.insert(e);
                }
            }
            const auto cv = rlog ? cr_curves() : cr_curves0;
            size_t curves_bad = 0;
            for (const auto& [c, x] : cr_curves0) {
                const auto it = cv.find(c);
                curves_bad += it == cv.end() || it->second != x;
            }
            for (const auto& [c, x] : cv) curves_bad += !cr_curves0.count(c);
            logger().info(
                "\t[grow] CUTS1 round {}: tau {:.6g}, tau' {:.6g}, max_tol {:.6g}; steps that ran "
                "the cut rules {}; cuts root {}, rise {}, dip {}, of them of edges of tracked "
                "curves {} (of the domain wall {}); tracked curves whose components or V - E "
                "differ from the start's {} (must be 0); edges of the triangles at front vertices "
                "to which a rule applies at the end of Growth {}",
                round,
                tol,
                m_offset_params.t_ops_grow_tau_prime,
                max_tol,
                cr_r.calls,
                cr_r.cut[0],
                cr_r.cut[1],
                cr_r.cut[2],
                cr_r.tracked,
                cr_r.wall,
                read_or(curves_bad),
                read_or(left.size()));
            cr_r = CrRound();
            logger().info(
                "\t[grow] CUT_AT_S round {}: switch {}; cuts of offset growth operations {}, of "
                "them of a face in no d-simplex at s {}; edges with an inside end and a beyond end "
                "in the d-simplices at front vertices at the end of Growth {}; largest number of "
                "cuts in one offset growth operation so far {} (round {}, s {}, farthest vertex "
                "its "
                "cuts made {:.4f} delta from s)",
                round,
                int(u_cutats),
                ca_cuts,
                ca_off,
                read_or(root_left.size()),
                ca_max,
                ca_max_round,
                ca_max_s,
                ca_max_far);
            ca_cuts = ca_off = 0;
            logger().info(
                "\t[grow] round {}: R1 passes {} (claims/metric cuts "
                "per pass: {}), R2 passes {}, vertices restored {} (changed nothing {}), (C) "
                "held on re-check 0",
                round,
                r1_passes,
                per_r1,
                r2_passes,
                n_restored,
                n_nothing);
            logger().info("\t[grow] round {}: R1 takes skipped, closed star unchanged 0", round);
            queue1.clear();
            nf_tally(round, "after Growth", true); // log only
            queue2.clear();
            // The exit test, read where each part is certified (Uday 12-24): its conditions on
            // Growth's work, settle_mark's tests on the front (G: every front vertex within tau of
            // delta or exempt, no tested point past max_tol, no gap cut due), on the state after
            // the Growth phase; its quality clause (no triangle has AMIPS above stop_energy, by
            // amips_q) on the mesh after R3, which runs in every round. The loop stops after the
            // first round with both. Why: Growth cuts to make its claims, and R3 moves the front
            // only under the rule on the front (front_collapse_ok()): within eps = l / 4 of where
            // R3 started, collapses making no front vertex, a moved front vertex not leaving the
            // band nor getting further from it. So what G certifies at the front vertices holds
            // after R3, except at the front vertices R3's splits make; a tested midpoint
            // (settle_mark "edge") can end up to eps above where G read it. The quality is the
            // result's. MEASURED (remesh_minimal, 18 runs, the front fixed in
            // R3): 14 converge, against 11 with the whole test read before R3 and 13 with it read
            // again after R3; none lost. The quality test (Uday 12-15 night: "We need this
            // guarantee on the result that the amips < stop energy"; the only path since 12-17,
            // before it env WMTK_GROW_QUALITY_EXIT=1): a run that cannot get every triangle under
            // stop_energy ends at max_rounds, not converged. MEASURED (runs_12-15/elast64/qgap,
            // without it): 7 of 64 converged with a triangle above stop_energy, every quality split
            // there refused by the remesh separation test, all 21 such triangles caps (an angle of
            // 147 to 180 degrees) outside O. With triangles above stop_energy after Growth, the
            // engine's stall refinement, as 3D's (step 10; TOpsGrow3d.cpp says why): if the worst
            // AMIPS stalled since the last such check (optimization_stalled()) and the cooldown is
            // over, refine_sizing_around_worst() (Optimize2d.cpp, which ranks the triangles by
            // their stored quality, refreshed first) lowers the sizing scalars at the worst
            // triangles' vertices (stuck_refine_* parameters) and queues each one's longest edge
            // for this round's R3a (split_all_edges()). MEASURED (the 65 cases, step 10): with the
            // quality step it refines nowhere (outputs byte-identical); without the quality step
            // and without step 10's other rules, dd_d, which without both reaches the cap (one
            // triangle at AMIPS 161.4 from round 2 on, which no R3 operation changes), refines at
            // round 3 (3 vertices, 1 edge) and exits at round 4 (worst AMIPS 79.5).
            if (!stopped) {
                bool g_ok = false; // G: the conditions on Growth's work passed
                size_t n_bad = 0;
                double worst = 0;
                for (const size_t fid : all_fids()) {
                    const double q = amips_q(oriented_tri_vids(fid));
                    worst = std::max(worst, q);
                    n_bad += q > m_params.stop_energy;
                }
                std::string sr_what = "not read";
                if (n_bad > 0) {
                    sr_what = "cooldown";
                    if (sr_cooldown > 0) {
                        --sr_cooldown;
                    } else if (sr_prev > 0. && optimization_stalled(sr_prev, worst)) {
                        for (const Tuple& f : get_faces())
                            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
                        const size_t r = refine_sizing_around_worst(worst);
                        sr_cooldown = m_params.stuck_refine_cooldown;
                        sr_what = fmt::format(
                            "worst stalled (before {:.4g}): sizing lowered at {} vertices, {} "
                            "longest edges queued for the next R3a",
                            sr_prev,
                            r,
                            m_force_split_edges.size());
                    } else {
                        sr_what = sr_prev > 0. ? "not stalled" : "no earlier value";
                    }
                    sr_prev = worst;
                }
                {
                    const double t0 = elapsed();
                    const ExitFront x = exit_front();
                    g_ok = x.e_fail == 0 && x.v_fail == 0;
                    logger().info(
                        "\t[grow] round {} exit check, front (settle_mark \"{}\"): edges {} "
                        "failing "
                        "{}, vertices {} failing {}, of them beyond {}; {:.3f} s",
                        round,
                        mark,
                        x.edges,
                        x.e_fail,
                        x.verts,
                        x.v_fail,
                        x.v_beyond,
                        elapsed() - t0);
                    logger().info(
                        "\t[grow] round {} exit check, front vertices on the boundary of the "
                        "domain {}: failing {}, exempt (inside, no gap cut due) {}, of them with "
                        "every triangle at them in O {}",
                        round,
                        x.dom,
                        x.dom_fail,
                        x.dom_exempt,
                        x.dom_full);
                    // Log only: every front vertex that fails the front part of the exit test,
                    // one line per clause, each vertex with its id and position (double).
                    for (const bool by_beyond : {true, false}) {
                        const std::vector<size_t>& vs = by_beyond ? x.beyond_vs : x.due;
                        std::string list;
                        for (const size_t v : vs)
                            list += fmt::format(
                                " [v{} at {:.17g} {:.17g}]",
                                v,
                                m_vertex_attribute[v].m_posf[0],
                                m_vertex_attribute[v].m_posf[1]);
                        logger().info(
                            "\t[grow] round {} exit check, front vertices that fail, clause \"{}\" "
                            "{}:{}",
                            round,
                            by_beyond ? "beyond" : "a gap cut is due",
                            vs.size(),
                            list);
                    }
                }
                // CANDU_EXIT_AFTER_GROWTH 1 or 2: the exit test, read here only (Uday 12-25 17:40).
                // Clause 1, at every front vertex v (exit_front()'s set): v passes when it is on
                // the level set (|f - delta| <= tau, vf(v).side, exact); otherwise (inside or
                // beyond), with 2 (Uday's correction): v fails when a gap cut is due (breaks_c(v):
                // the pre-condition of the offset growth operation fails at v) and passes when no
                // gap cut is due; with 1 (the first reading): the reverse.
                // Clause 2: no cell above stop_energy, read on the same state (n_bad, above).
                // Both pass: the run stops here, this state is the output, no remeshing follows.
                // Otherwise the remeshing and the next round; nothing is tested after the
                // remeshing; the round cap stays. Log, complete lists: the front vertices that fail
                // clause 1, and those not on the level set that pass as the pre-condition fails.
                bool eag_stop = false;
                if (u_eag) {
                    std::string l_fail, l_pre;
                    size_t n_fail = 0, n_pre = 0;
                    for (const Tuple& t : get_vertices()) {
                        const size_t v = t.vid(*this);
                        if (!on_front(v)) continue;
                        const auto sd = vf(v).side;
                        if (sd == grow_exact::Side::OnLevelSet) continue;
                        const std::string item = fmt::format(
                            " [v{} at {:.17g} {:.17g}: {}]",
                            v,
                            m_vertex_attribute[v].m_posf[0],
                            m_vertex_attribute[v].m_posf[1],
                            sd == grow_exact::Side::Inside ? "inside" : "beyond");
                        if (breaks_c(v) != u_eag2) {
                            ++n_pre;
                            l_pre += item;
                        } else {
                            ++n_fail;
                            l_fail += item;
                        }
                    }
                    eag_stop = n_fail == 0 && n_bad == 0;
                    logger().info(
                        "\t[grow] round {} exit test after Growth, clause 1, front vertices that "
                        "fail "
                        "({}) {}:{}",
                        round,
                        u_eag2 ? "not on the level set, a gap cut is due"
                               : "not on the level set, the pre-condition holds",
                        n_fail,
                        l_fail);
                    logger().info(
                        "\t[grow] round {} exit test after Growth, clause 1, front vertices not on "
                        "the "
                        "level set that pass ({}) {}:{}",
                        round,
                        u_eag2 ? "no gap cut is due" : "the pre-condition fails",
                        n_pre,
                        l_pre);
                    logger().info(
                        "\t[grow] round {} exit test after Growth, clause 2 (no cell above "
                        "stop_energy "
                        "{}): {} (cells above {}); exit {}",
                        round,
                        m_params.stop_energy,
                        n_bad == 0 ? "pass" : "fail",
                        n_bad,
                        eag_stop ? "yes" : "no");
                }
                if (u_ksize && !stopped) { // as 3D's (TOpsGrow3d.cpp, the comment at u_ksize)
                    un_t.clear(), un_c.clear();
                    const double s_floor = std::max(
                        m_offset_params.min_sizing_scalar,
                        l_term / std::max(m_params.l, 1e-300));
                    std::vector<std::vector<size_t>>
                        past; // the triangles at each front edge past max_tol
                    for (const auto& [a, b] : all_edges())
                        if (front_edge(a, b) && cr_test(ekey(a, b)).rule > 1)
                            past.push_back(get_incident_fids_for_edge(a, b));
                    size_t n_past = past.size(), n_floor = 0;
                    for (const Tuple& vt :
                         get_vertices()) { // and at each front vertex off the level set
                        const size_t v = vt.vid(*this);
                        if (!on_front(v) || vf(v).side == grow_exact::Side::OnLevelSet) continue;
                        if (unreachable(v) && !breaks_c(v)) continue;
                        const std::vector<size_t> fs = get_one_ring_fids_for_vertex(v);
                        if (std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
                                return !inO_f(f);
                            }))
                            past.push_back(fs);
                    }
                    if (!redo_vs.empty()) { // CANDU_REDO: only at the vertices the undone pass left
                        past.clear(), n_past = 0;
                        for (const size_t v : redo_vs)
                            past.push_back(get_one_ring_fids_for_vertex(v));
                    }
                    const size_t n_left = past.size() - n_past;
                    std::set<size_t> lower;
                    for (const auto& fs : past) {
                        bool can = false;
                        for (const size_t f : fs)
                            for (const size_t v : oriented_tri_vids(f))
                                if (m_vertex_attribute[v].m_sizing_scalar > s_floor)
                                    can = true, lower.insert(v);
                        n_floor += !can;
                    }
                    double s_min = 1;
                    for (const size_t v : lower) {
                        double& sc = m_vertex_attribute[v].m_sizing_scalar;
                        sc = std::max(0.5 * sc, s_floor);
                        s_min = std::min(s_min, sc);
                    }
                    if (u_s0) { // gradation_smooth_sizing() without its stop at 1
                        std::deque<size_t> q(lower.begin(), lower.end());
                        while (!q.empty()) {
                            const double cap = m_offset_params.sizing_gradation *
                                               m_vertex_attribute[q.front()].m_sizing_scalar;
                            for (const size_t w : link(q.front()))
                                if (double& sw = m_vertex_attribute[w].m_sizing_scalar; sw > cap)
                                    sw = cap, q.push_back(w);
                            q.pop_front();
                        }
                    } else if (!lower.empty())
                        gradation_smooth_sizing(
                            m_offset_params.sizing_gradation,
                            std::vector<size_t>(lower.begin(), lower.end()));
                    if (u_ksize == 2 && past.size() > n_floor) eag_stop = false;
                    if (!redo_vs.empty()) eag_stop = false;
                    logger().info(
                        "\t[grow] round {} KEEP_SIZE: front edges and triangles past max_tol {}, "
                        "front vertices off the level set {}, at the floor {}; sizing halved at {} "
                        "vertices, smallest target length {:.4g} tau; exit {}",
                        round,
                        n_past,
                        n_left,
                        n_floor,
                        lower.size(),
                        s_min * m_params.l / tol,
                        eag_stop ? "yes" : "no");
                }
                // Log only: the front vertices R3's splits of front edges made, counted at the stop
                // as the front vertices with an index >= r3_first. In R3 only splits make
                // vertices, a split's vertex takes an index larger than that of every other vertex
                // of the mesh (main.tex, Implementation; the engine renumbers only in
                // consolidate_mesh(), which R3 does not call), and a front vertex is made only by a
                // split of a front edge. MEASURED: comparing positions instead also counted the
                // front vertices R3's smoothing moves (since 1fefe54e81): 493 against 12 over the
                // stops of the 9 3D cases.
                const size_t r3_first = vert_capacity();
                const double t0 = elapsed();
                if (eag_stop) { // CANDU_EXIT_AFTER_GROWTH: no remeshing; the dump's picture
                    od_s = -1, od_op = 0;
                    od_ev("end-of-growth");
                } else {
                    remesh_r3(rs);
                }
                t_r3 = elapsed() - t0;
                size_t q_bad = 0;
                double q_worst = 0;
                for (const size_t fid : all_fids()) {
                    const double q = amips_q(oriented_tri_vids(fid));
                    q_worst = std::max(q_worst, q);
                    q_bad += q > m_params.stop_energy;
                }
                round_stop = u_eag ? eag_stop : g_ok && q_bad == 0;
                logger().info(
                    "\t[grow] round {} exit test: front conditions after Growth {}; triangles "
                    "above stop_energy {} after Growth {} (worst {:.4g}), after R3 {} (worst "
                    "{:.4g}); stall refinement: {}; exit {}",
                    round,
                    g_ok ? "pass" : "fail",
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    q_bad,
                    q_worst,
                    sr_what,
                    round_stop ? "yes" : "no");
                if (round_stop) {
                    size_t made = 0, made_beyond = 0;
                    for (const Tuple& t : get_vertices()) {
                        const size_t v = t.vid(*this);
                        if (v < r3_first || !on_front(v)) continue;
                        ++made;
                        made_beyond += beyond(v);
                    }
                    logger().info(
                        "\t[grow] round {} at the stop: front vertices made by R3's splits of "
                        "front edges {}, of them beyond delta + tau {}",
                        round,
                        made,
                        made_beyond);
                }
            }
        }
        run_st.add(st);
        left_last = st.left;
        const size_t forbidden_now = forbidden_in_O();
        forbidden_max = std::max(forbidden_max, forbidden_now);
        // The topology of O and I (topo_str()) is not in the round's line: it only feeds the log,
        // and computed in every round it took 8 to 11 % of a run (MEASURED, vertex convergence:
        // screw15_out, v05_input1_out, r2_sphere_convex_a). It is logged once, at the end of the
        // run, where the mesh is the last round's.
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
            "{} nothing to take; {} gap cuts, splits of edges {}; breaking simplices not smaller "
            "than l left when the take runs {} (summed over the takes); metric cuts {}; claimed "
            "simplices outside D(s) {} (must be 0); claimed triangles with a face their band "
            "forbids {} (must be 0); "
            "{}; triangles not positively oriented after the batches: {}; round {:.3f} s, total "
            "{:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.passes,
            st.split_e,
            st.left,
            st.cuts,
            st.outside_D,
            forbidden_now,
            rlog ? counts_str() : std::string("O's counts not read"),
            stopped ? "SOME (see above)" : "none",
            elapsed() - t_round,
            elapsed());
        logger().info(
            "\t[grow] round {}: third-edge splits 0, edges split at one root found from both "
            "ends 0, by distance to the nearer end / l_k in "
            "[0,1e-3,1e-2,.1,.5,1,inf): 0 0 0 0 0 0",
            round);
        {
            logger().info(
                "\t[grow] round {} (R1 and R2): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with diameter >= l_k after the pass {}; vertices breaking "
                "(C) again after their own restoring take (wait for the next round) 0",
                round,
                q1_takes,
                q1_after_q2,
                q2_pushed.size(),
                q2_no_restore.size(),
                q2_takes,
                st.passes,
                st.no_take);
        }
        {
            logger().info(
                "\t[grow] round {} (R3): R3a length splits {}, split "
                "attempts refused for a front vertex newly breaking (C) 0; R3b length "
                "collapses {}, edges still shorter than 4/5 l s {}, refused by the loop's rules "
                "(over the pass, per try): vertex of O on no edge of O {}, vertex of O's boundary "
                "or one-dimensional part off them {}, vertex of them with other than two of their "
                "edges {}, vertex of them where they are not straight 0, vertex of O's boundary "
                "whose new front edge leaves the tolerance band {}, link condition of O {}, the "
                "same rules read for I {}, b newly on the front off the level set {}, Rule V 0, a "
                "new triangle flat "
                "{}, a front vertex newly breaking (C) 0; R3c swaps {}, refused: O's boundary or "
                "one-dimensional part {}, I's {}, two tracked features {}, two labels {}, a new "
                "triangle "
                "flat {}, a front vertex newly breaking (C) 0; front vertices breaking (C) with "
                "diameter >= l_k after R3 {}; vertices whose (C) state as R3 kept it disagrees "
                "with a fresh reading 0 (must be 0); tracked curve edges, the wall left out, {}, "
                "not tested by the envelope {}{}; {}; R3 {:.3f} s, R3a, R3b and R3c alone {:.3f} "
                "s",
                round,
                rs.splits,
                rs.collapses,
                rs.short_left,
                rs.c_o_alone,
                rs.c_off_o,
                rs.c_o_branch,
                rs.c_band,
                rs.c_o_link,
                rs.c_i,
                rs.c_join,
                rs.c_flat,
                rs.swaps,
                rs.s_o,
                rs.s_i,
                rs.s_feature,
                rs.s_label,
                rs.s_flat,
                rs.c_after,
                rs.env_edges,
                [&] {
                    size_t n = 0;
                    for (const auto& [f, k] : rs.env_untested) n += k;
                    return n;
                }(),
                [&] {
                    std::string t;
                    for (const auto& [f, k] : rs.env_untested)
                        t += fmt::format(
                            "{} {}: {}",
                            t.empty() ? " (" : ",",
                            feature_names[size_t(f)],
                            k);
                    return t.empty() ? t : t + ")";
                }(),
                rlog ? remesh_state() : std::string("the front's state not read"),
                t_r3,
                rs.t_passes);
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
        nf_tally(round, "at the round's end", false); // log only
        if (stopped) break;
        // Stop when the exit test passed (G after Growth, quality after R3).
        if (round_stop) {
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
    // Task GD2D, log only: the run's sums and the end state
    logger().info(
        "\t[grow] GD2D run: Rule 1 (purity): take candidates dropped, edges {}, vertices {}; "
        "removed by give-ups, edges 0, vertices 0",
        run_st.gd_drop_e,
        run_st.gd_drop_v);
    // Rule 1 (purity) at the end: label-2 edges and vertices that are a face of no label-2
    // triangle. The front: the edges of O with a triangle not in O at them or on dOmega, as the
    // outside of the domain is forbidden. It is a 1-manifold when every vertex has 0 or 2 front
    // edges. The manifold rule (ball) at the end: vertices of O with a triangle of O whose Lk_O
    // fails the arc test.
    size_t imp_e = 0, imp_v = 0, nm_v = 0, arc_bad = 0;
    std::map<size_t, size_t> fdeg;
    for (const auto& [a, b] : all_edges()) {
        if (!inO_e(a, b)) continue;
        const std::vector<size_t> fs = get_incident_fids_for_edge(a, b);
        bool by2 = false, off = fs.size() == 1;
        for (const size_t f : fs) {
            by2 = by2 || m_face_extra[f].label == 2;
            off = off || !inO_f(f);
        }
        if (m_edge_extra[eid_of(a, b)].label == 2 && !by2) ++imp_e;
        if (off) {
            ++fdeg[a];
            ++fdeg[b];
        }
    }
    for (const Tuple& t : get_vertices()) {
        const size_t v = t.vid(*this);
        if (!inO_v(v)) continue;
        bool by2 = false, anyO = false;
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            by2 = by2 || m_face_extra[f].label == 2;
            anyO = anyO || inO_f(f);
        }
        if (m_vertex_extra[v].label == 2 && !by2) ++imp_v;
        const GdLink lk = gd_link(v);
        const size_t d = fdeg.count(v) ? fdeg[v] : 0;
        nm_v += d != 0 && d != 2;
        if (!anyO) continue;
        std::set<GdE> D;
        for (const auto& [f, e] : lk)
            if (inO_f(f)) D.insert(e);
        if (!gd_arc(D, gd_circle(lk))) ++arc_bad;
    }
    logger().info(
        "\t[grow] GD2D end: label-2 edges a face of no label-2 triangle {}, label-2 vertices "
        "a face of no label-2 triangle {}; front vertices with a front edge count not 0 or 2 "
        "{}; vertices of O whose Lk_O fails the arc test {}",
        imp_e,
        imp_v,
        nm_v,
        arc_bad);
    { // Task LINKS2D, log only: the run's sums and the manifold rule (links) at the end
        for (size_t j = 0; j < 2; ++j)
            logger().info(
                "\t[grow] LINKS run {}: tested {}, made {}, refused: by the manifold rule (links) "
                "at s {}, at another vertex only {}, by the meeting set only {}",
                j == 0 ? "claims" : "give-ups",
                run_st.lk_op[j][0],
                run_st.lk_op[j][1],
                run_st.lk_op[j][2],
                run_st.lk_op[j][3],
                run_st.lk_op[j][4]);
        size_t r2_bad = 0;
        for (const Tuple& tv : get_vertices())
            r2_bad += inO_v(tv.vid(*this)) && !lk_rule2(LkState(), tv.vid(*this));
        logger().info(
            "\t[grow] LINKS end: vertices of O where the manifold rule (links) fails: {}",
            r2_bad);
        // Where O touches itself at the end (main.tex, sec:onedim, Touches): Lk_{O_k}(x) non-empty
        // and neither an arc nor the circle. A forbidden simplex in St(x): x, an edge or a triangle
        // at x that a tagged object forbids to x's band. And the vertices of I_{<k} whose closed
        // star is not wholly in O; an allowed triangle left out there must be smaller than l_k.
        const auto forb_in_star = [&](const size_t x) {
            const int k = std::max(band_v(x), 0);
            bool r = !allowed_vertex_k(k, x);
            for (const size_t y : link(x)) r = r || !allowed_edge_k(k, x, y);
            for (const size_t f : get_one_ring_fids_for_vertex(x)) r = r || !allowed_face_k(k, f);
            return r;
        };
        size_t n_touch = 0, touch_low = 0, touch_forb = 0, n_low = 0, open = 0, open_forb = 0,
               open_allowed = 0;
        double open_size = 0; // the largest such triangle's inscribed disk's diameter
        for (const Tuple& tv : get_vertices()) {
            const size_t x = tv.vid(*this);
            if (!inO_v(x)) continue;
            const bool low = low_v(x);
            if (low) {
                ++n_low;
                bool whole = true, left = false; // left: an allowed triangle at x not in O
                for (const size_t f : get_one_ring_fids_for_vertex(x)) {
                    whole = whole && inO_f(f);
                    if (inO_f(f) || !allowed_face_k(std::max(band_v(x), 0), f)) continue;
                    left = true;
                    const auto t = oriented_tri_vids(f);
                    const Vector2d u = P(t[1]) - P(t[0]), w = P(t[2]) - P(t[0]);
                    const double perim = u.norm() + w.norm() + (u - w).norm();
                    open_size =
                        std::max(open_size, 2.0 * std::abs(u.x() * w.y() - u.y() * w.x()) / perim);
                }
                open_allowed += left;
                if (!whole) {
                    ++open;
                    open_forb += forb_in_star(x);
                }
            }
            if (lk_shape(LkState(), x) != 2) continue;
            const bool forb = forb_in_star(x);
            ++n_touch;
            touch_low += low;
            touch_forb += forb;
            logger().info(
                "\t[grow] LINKS touch: vertex {} at ({:.6g}, {:.6g}), in I_{{<k}} {}, a forbidden "
                "simplex in its star {}",
                x,
                P(x).x(),
                P(x).y(),
                low ? "yes" : "no",
                forb ? "yes" : "no");
        }
        logger().info(
            "\t[grow] LINKS end: O touches itself at {} vertices, in I_{{<k}} {}, with a forbidden "
            "simplex in the star {}; vertices of I_{{<k}} {}, star not wholly in O {}, of them "
            "with a "
            "forbidden simplex in the star {}, with an allowed triangle at it not in O {} (the "
            "largest {:.4g} l_k); folds "
            "of the front {}",
            n_touch,
            touch_low,
            touch_forb,
            n_low,
            open,
            open_forb,
            open_allowed,
            open_size / l_term,
            count_folds(nullptr, true).folds);
        const LowState low1 = low_state();
        low_bad += !low1.same_topology(low0);
        logger().info(
            "\t[grow] LINKS end: I_{{<k}} at the start and the end: edges {} {}, vertices {} "
            "{}, "
            "components {} {}, ends and junctions {} {}, length {:.6g} {:.6g}; rounds where "
            "its "
            "topology was not the input's {} (must be 0)",
            low0.e,
            low1.e,
            low0.v,
            low1.v,
            low0.comp,
            low1.comp,
            low0.ends,
            low1.ends,
            low0.len,
            low1.len,
            rlog ? fmt::format("{}", low_bad)
                 : fmt::format("{} (rounds not read, the end only)", low_bad));
    }
    // Log only: the topology of O and I, once, at the end of the run (the rounds' lines leave it
    // out, see there); the mesh is the last round's, so it is that round's topology.
    logger().info(
        "\t[grow] at the end: topology (components, Euler characteristic) {}",
        topo_str());
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; {} gap cuts, splits "
        "of edges {}; breaking simplices not smaller than l left when the take runs, in the last "
        "round {}; metric cuts {}; claimed simplices outside D(s) {} (must be 0); "
        "claimed triangles with a face their band forbids at the start {}, the most after a "
        "round {} (must be 0); "
        "shortest edge of O {:.4g} l_k, with an end in O {:.4g} l_k; total {:.3f} s",
        converged ? "converged"
        : stopped ? "stopped"
                  : "round cap",
        converged || stopped ? round : max_rounds,
        run_st.simplices,
        run_st.passes,
        run_st.split_e,
        left_last,
        run_st.cuts,
        run_st.outside_D,
        forbidden_start,
        forbidden_max,
        short_o,
        short_at_o,
        elapsed());
    logger().info(
        "\t[grow] gap cuts over the run: edges off s with a forbidden end split {}; R3d's tries: "
        "moves "
        "taken at a shorter try {}, refused at every try {}; R3d: front vertices off the level "
        "set given a move, summed over the R3d passes 0, their tries refused by the front rule "
        "0; R3b: front edges off the level set passed 0",
        gap_opp_cuts,
        m_grow_smooth_tries_taken,
        m_grow_smooth_tries_none);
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
