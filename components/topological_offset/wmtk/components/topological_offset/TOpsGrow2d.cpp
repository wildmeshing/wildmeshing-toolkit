#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/AMIPS2D.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>
#include <vector>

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
    // edge. "f <= delta" is read with the trace's own tolerance (sphere_trace_tol(), the loop's
    // inside_or_on()): a cut vertex lies within tol of the level set, in doubles either side.
    const double tol = sphere_trace_tol(delta);
    const auto P = [&](const size_t v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; };
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    // l_k: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance (Uday 12-13; before, l_k was the tolerance: at sphere_trace_target_rel_tol 0.1
    // every front vertex facing allowed space ended in [0.90, 1.10] delta, 64/64 page cases).
    const double l_term = m_offset_params.t_ops_growth_termination_len;
    if (!(l_term > 0.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: EXPERIMENTAL_t_ops_growth_termination_len must be set (> 0)");
    size_t q_C = 0; // the quality step's splits refused by (C), summed (r3_c_refused's target)
    // The stall refinement's state (the exit check, below). As 3D's.
    double sr_prev = 0.;
    int sr_cooldown = 0;
    size_t smooth_contact_n = 0; // log: R3d's front vertices off the level set given a move, summed
    size_t smooth_contact_band_n = 0; // log: of their tries, those the front rule refused, summed
    size_t collapse_contact_n = 0; // log: R3b's front edges off the level set that passed the band
    // Per band: delta_k, its tolerance (sphere_trace_target_rel_tol x delta_k), and f_k,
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
    // Task A2 (12-23), U8, EXPERIMENTAL env WMTK_GROW_TOL_SCHEDULE (off by default; one band): 3D's
    // switch of that name (TOpsGrow3d.cpp, Task I1), read the same way: multipliers m_1, m_2, ...
    // (each raised to at least 1); round r reads m_r, every round after the last reads the last.
    // Here max_tol = m_r tol, main.tex's second tolerance, read by the cut rules (WMTK_GROW_CUTS,
    // cr_at()), by the rise side of the exit's in_band() and by IL1's (ii) and (iii); tau, the
    // vertex tolerance (tols[k]: within_k(), the classes inside, on the level set, beyond), stays
    // tol. Where 2D differs: 3D's tau is tol / 2 under its WMTK_GROW_CUT=sheet, so m = 1 gives
    // max_tol = 2 tau there; 2D has no such halving, m = 1 gives max_tol = tau, and
    // thm:cuts-finite needs max_tol > tau (WMTK_GROW_CUTS=rules asks every m above 1). Unset:
    // max_tol = tol, today's single tolerance.
    const std::vector<double> tsched = [] {
        std::vector<double> r;
        const char* e = std::getenv("WMTK_GROW_TOL_SCHEDULE");
        if (e == nullptr) return r;
        std::string x(e);
        size_t i = 0;
        while (i < x.size()) {
            size_t j = x.find(',', i);
            if (j == std::string::npos) j = x.size();
            if (j > i) r.push_back(std::max(1.0, std::stod(x.substr(i, j - i))));
            i = j + 1;
        }
        return r;
    }();
    if (!tsched.empty() && nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_TOL_SCHEDULE needs one band");
    double max_tol = tols[0]; // set at each round's start under WMTK_GROW_TOL_SCHEDULE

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

    // Task A2 (12-23): the switches of the cut rules and Rule F's list, which the splits below
    // append to; the rules, the list and why are at cr_at(), before the take. WMTK_GROW_CUTS_FAIR
    // needs WMTK_GROW_CUTS=rules (an error otherwise, as 3D's: alone it would change nothing).
    const std::string cuts_mode = [] {
        const char* e = std::getenv("WMTK_GROW_CUTS");
        return e != nullptr ? std::string(e) : std::string();
    }();
    if (!cuts_mode.empty() && cuts_mode != "rules")
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS must be rules or unset, not {}",
            cuts_mode);
    const bool cuts_rules = !cuts_mode.empty();
    const bool cuts_fair = [] {
        const char* e = std::getenv("WMTK_GROW_CUTS_FAIR");
        return e != nullptr && std::string(e) == "1";
    }();
    if (cuts_fair && !cuts_rules)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS_FAIR needs WMTK_GROW_CUTS=rules");
    std::deque<std::array<size_t, 2>> cf_list; // Rule F: FIFO, edges by sorted vertex ids
    std::set<std::array<size_t, 2>> cf_in; // the edges in cf_list
    const auto cf_edges_at = [&](const size_t v) { // the edges of the triangles at v
        std::set<std::array<size_t, 2>> es;
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            const auto t = oriented_tri_vids(f);
            for (size_t j = 0; j < 3; ++j) es.insert(ekey(t[j], t[(j + 1) % 3]));
        }
        return es;
    };
    const auto cf_append = [&](const size_t v) {
        for (const auto& e : cf_edges_at(v))
            if (cf_in.insert(e).second) cf_list.push_back(e);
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
        if (cuts_fair) cf_append(m_t_split.local().new_vertex); // Task A2, Rule F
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
    // At the midpoint, or with `from_a` at a + *from_a (b - a), exact (the gap cut, below).
    const auto split_mid = [&](const size_t a, const size_t b, const Rational* from_a = nullptr) {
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
        if (from_a != nullptr) {
            m_edge_split_mode = EdgeSplitMode::TSplit;
            m_t_split.local().from = a;
            m_t_split.local().fraction = *from_a;
            m_t_split.local().new_vertex = size_t(-1);
        }
        std::vector<Tuple> made;
        if (!split_edge(t, made) || vert_capacity() != m + 1 ||
            (from_a != nullptr && m_t_split.local().new_vertex != m)) {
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
        if (cuts_fair) cf_append(m); // Task A2, Rule F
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
        o << "<DataArray type=\"Int32\" Name=\"feature\" format=\"ascii\">\n";
        for (const auto& [vs, d] : cells) {
            o << (vs.size() == 1   ? feature_v(vs[0])
                  : vs.size() == 2 ? feature_e(vs[0], vs[1])
                                   : feature_f(fid_of(vs[0], vs[1], vs[2])))
              << "\n";
        }
        o << "</DataArray>\n";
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
        std::set<size_t> within_two_edges{s}; // not `near`: <windows.h> defines it empty
        for (int ring = 0; ring < 2; ++ring) {
            const std::set<size_t> cur = within_two_edges;
            for (const size_t v : cur) {
                for (const size_t u : link(v)) within_two_edges.insert(u);
            }
        }
        std::set<size_t> fids;
        for (const size_t v : within_two_edges) {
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
            l_term,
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
    // Check: every triangle positively oriented, in its double positions (orient2d on m_posf,
    // what the output holds) and in its exact ones (is_inverted()); zero counts as not positive
    // (a degenerate triangle). No vertex moves in this loop, so a triangle changes only by a
    // split, and every child of a split holds the new vertex: the triangles at the vertices made
    // since the last check are the ones to check (every triangle at the first). Checked after
    // every batch; a failure stops the run (logged with an example).
    bool stopped = false;
    bool cycled = false; // WMTK_GROW_REMESH only: R1's queue1 safety count fired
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
        // Restoring (C): gap cuts, and their splits of edges (at the midpoint).
        size_t passes = 0, split_e = 0;
        // Simplices breaking (C) with diameter >= l_k left when the take runs (after the pass),
        // summed over the takes, and the largest diameter among them in units of l_k.
        size_t left = 0;
        double left_diam = 0;
        // Metric cuts, claimed simplices outside D(s) (must be 0).
        size_t cuts = 0, outside_D = 0;
        // WMTK_GROW_REMESH only: takes not run because a simplex still broke (C) with diameter
        // >= l_k after the restoring pass.
        size_t no_take = 0;
        size_t third = 0; // step 6 S3's third-edge splits
        // Step 6 S4: releases, their edges split at a root, their edges leaving whole (no root).
        size_t releases = 0, release_splits = 0, release_whole = 0;
        // Task GD2D, log only (WMTK_GROW_PURE, WMTK_GROW_DISC): Rule 1 (purity), the take's
        // candidates dropped (edges of tracked curves, vertices that joined only with them) and
        // the edges and vertices give-ups removed; Rule 2 (ball), per side (take, give-up): steps
        // tested, steps whose whole set failed, pieces accepted, pieces refused, and the give-ups
        // that gave nothing up.
        size_t gd_drop_e = 0, gd_drop_v = 0, gd_pure_e = 0, gd_pure_v = 0;
        std::array<size_t, 4> gd_take{}, gd_rel{};
        size_t gd_rel_none = 0;
        // Task LINKS2D, log only (WMTK_GROW_LINKS): per side, [0] claims, [1] give-ups. lk_op:
        // operations tested; made whole; whole set refused by Rule 2 (links) at s; by Rule 2 at
        // another vertex of C only; by the meeting set only; of the Rule 2 refusals, those where a
        // link held a point in no edge of the link (an edge of O in no triangle of O); made in
        // parts (at least one part made); under WMTK_GROW_DISC_PARTS, refused whole sets that are
        // one part (nothing to try; counted so that an arm with no part tested shows why). lk_part:
        // parts tested; made; refused by Rule 2 at s; at another vertex only; by the meeting set
        // only. lk_chk: WMTK_GROW_LINKS_CHECK, simplices whose written label disagrees with the
        // tested state (must be 0).
        std::array<std::array<size_t, 8>, 2> lk_op{};
        std::array<std::array<size_t, 5>, 2> lk_part{};
        size_t lk_chk = 0;
        // Per side, whole sets refused by Rule 2 (links) whose first refusing vertex lies in
        // I_{<k} (0 under WMTK_GROW_LINKS_ILOW, which tests no such vertex).
        std::array<size_t, 2> lk_low{};
        size_t cr_cuts = 0; // Task A2: the cut rules' splits (WMTK_GROW_CUTS=rules, cr_at())
        size_t splits() const { return split_e + cuts + third + release_splits + cr_cuts; }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
            split_e += o.split_e;
            left += o.left;
            left_diam = std::max(left_diam, o.left_diam);
            cuts += o.cuts;
            outside_D += o.outside_D;
            no_take += o.no_take;
            third += o.third;
            releases += o.releases;
            release_splits += o.release_splits;
            release_whole += o.release_whole;
            gd_drop_e += o.gd_drop_e;
            gd_drop_v += o.gd_drop_v;
            gd_pure_e += o.gd_pure_e;
            gd_pure_v += o.gd_pure_v;
            for (size_t i = 0; i < 4; ++i) {
                gd_take[i] += o.gd_take[i];
                gd_rel[i] += o.gd_rel[i];
            }
            gd_rel_none += o.gd_rel_none;
            for (size_t j = 0; j < 2; ++j) {
                for (size_t i = 0; i < 8; ++i) lk_op[j][i] += o.lk_op[j][i];
                for (size_t i = 0; i < 5; ++i) lk_part[j][i] += o.lk_part[j][i];
            }
            lk_chk += o.lk_chk;
            for (size_t j = 0; j < 2; ++j) lk_low[j] += o.lk_low[j];
            cr_cuts += o.cr_cuts;
        }
    };
    TakeStats run_st;
    size_t left_last = 0; // simplices breaking (C) with diameter >= l_k in the last round
    // Log only: the breaking triangles the gap cut (the take, below) restored, of them those with
    // a forbidden edge at s, and the edges off s it bisected.
    size_t gap_tris = 0, gap_at_s = 0, gap_opp_cuts = 0;
    // WMTK_GROW_GAP_ALLDIM: the breaking edges at s in the gap cuts, and of them those no breaking
    // triangle's cut splits.
    size_t gap_edges = 0, gap_edges_alone = 0;
    // Step 6, the root rule (STEP6_PLAN.md), as 3D's (TOpsGrow3d.cpp says each rule): the metric
    // cut's rule (S2) and the third-edge splits (S3) in the take, the release (S4) in R1; per
    // round, the third-edge splits as 3D's.
    size_t third_n = 0, third_same = 0;
    std::array<size_t, 6> third_bin{};
    const auto near_bin = [](const double r) {
        return size_t(r < 1e-3 ? 0 : r < 1e-2 ? 1 : r < 0.1 ? 2 : r < 0.5 ? 3 : r < 1 ? 4 : 5);
    };
    // The trace from a toward b finds an interior root (0 < fraction < 1, exact).
    const auto root_from = [&](const int k, const size_t a, const size_t b, Rational& fraction) {
        Vector2d p;
        size_t steps = 0;
        return sphere_trace_on_edge(
                   [&](const Vector2d& q) { return dist_k(k, q); },
                   deltas[size_t(k)],
                   P(a),
                   P(b),
                   p,
                   steps,
                   fraction) &&
               fraction > Rational(0) && fraction < Rational(1);
    };
    // Kept for the vertex-distance test experiment (12-16): the distance from a point to a
    // vertex, an edge or a triangle (the removed F-distance test's). Unused for now.
    const auto fd_seg = [](const Vector2d& q, const Vector2d& a, const Vector2d& b) {
        const Vector2d ab = b - a;
        const double n2 = ab.squaredNorm();
        const double t = n2 > 0. ? std::clamp((q - a).dot(ab) / n2, 0., 1.) : 0.;
        return (q - (a + t * ab)).norm();
    };
    // A forbidden simplex as a closed point set: n = 1 a point, 2 a segment, 3 a triangle (0
    // inside, else the distance to its edges).
    struct FdCand
    {
        int n;
        std::array<Vector2d, 3> x;
    };
    [[maybe_unused]] const auto fd_dist = [&](const FdCand& c, const Vector2d& q) {
        if (c.n == 1) return (q - c.x[0]).norm();
        if (c.n == 2) return fd_seg(q, c.x[0], c.x[1]);
        const auto cr = [](const Vector2d& u, const Vector2d& w) {
            return u.x() * w.y() - u.y() * w.x();
        };
        const double o0 = cr(c.x[1] - c.x[0], q - c.x[0]), o1 = cr(c.x[2] - c.x[1], q - c.x[1]),
                     o2 = cr(c.x[0] - c.x[2], q - c.x[2]);
        const bool neg = o0 < 0. || o1 < 0. || o2 < 0., pos = o0 > 0. || o1 > 0. || o2 > 0.;
        if (cr(c.x[1] - c.x[0], c.x[2] - c.x[0]) != 0. && !(neg && pos)) return 0.;
        return std::min(
            {fd_seg(q, c.x[0], c.x[1]), fd_seg(q, c.x[1], c.x[2]), fd_seg(q, c.x[2], c.x[0])});
    };
    // Task GD2D (12-22), EXPERIMENTAL, both OFF BY DEFAULT: the manuscript's two rules for growth
    // dimension g = d (section "Rules by growth dimension"), as 3D's WMTK_GROW_PURE and
    // WMTK_GROW_DISC (TOpsGrow3d.cpp, Task B1), one dimension down. Unset, nothing below runs.
    // Rule 1 (purity), env WMTK_GROW_PURE=1: every simplex of O is a face of a triangle of O. The
    // local growth operation claims triangles only, with their faces; an edge of a tracked curve
    // is not claimed on its own (the take, below). A give-up (release_at()) that removes triangles
    // from O also removes each of their link edges and vertices with label 2 that no triangle of O
    // then contains (a vertex: nor an edge of O, as 3D's), tracked ones included: no skip by
    // feature dimension (3D's committed skip of feature_dim <= 2 is being removed there too). Label
    // 1 (I) is never touched. Why: the claim rule of 12-13 (DESIGN.md row 31) claims curve edges
    // alone, so O contains edges that are faces of no triangle of O, and Rule 2 below cannot hold
    // at a front vertex on such an edge (CONTEXT_growth_rules_for_codim.md, section 5).
    //
    // Rule 2 (ball), env WMTK_GROW_DISC=1: a local growth operation at s is made only if, after it,
    // Lk_O(s) is one arc or the whole link. L, the link of s: one edge per triangle at s, the edge
    // opposite s. With s on the boundary of the domain L is a path; it is closed by a cone from one
    // extra point over the path's two ends, and the cone's edges count as outside O (as 3D's cone
    // over the boundary edges of its link). Lk_O(s): the link edges of the triangles at s with
    // label != 0 (as 3D's, which reads the tets with label != 0). The arc test of a set X of edges
    // of L: X = L passes; else X must be non-empty, connected through shared vertices, and so must
    // the rest of L. On a circle that is exactly "X is one arc". 3D's test also asks one fan at
    // each vertex of X; in 2D a vertex of L has at most two edges of L, so that test is always
    // passed and is left out. Take: D u P must pass (D: Lk_O(s); P: the link edges of the triangles
    // to claim); else P is split into pieces (two triangles in one piece when they share an edge at
    // s, i.e. their link edges share a vertex, directly or through others), and each piece Q is
    // claimed iff D u Q passes. Give-up: the mirror, with U (the link edges of the triangles with
    // label 0 at s, plus the cone) in place of D.
    const auto gd_env = [](const char* name) {
        const char* e = std::getenv(name);
        return e != nullptr && std::string(e) == "1";
    };
    const bool gd_pure = gd_env("WMTK_GROW_PURE");
    const bool gd_disc = gd_env("WMTK_GROW_DISC");
    using GdE = std::array<size_t, 2>; // an edge of L, sorted
    const size_t gd_omega = std::numeric_limits<size_t>::max(); // the cone's extra point
    struct GdLink
    {
        std::map<size_t, GdE> edge; // per triangle at s (by face id), its link edge
        std::vector<GdE> cone; // one edge per end of L (s on the boundary of the domain)
    };
    const auto gd_link = [&](const size_t s) {
        GdLink r;
        std::map<size_t, size_t> vc;
        for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
            GdE e{{0, 0}};
            size_t i = 0;
            for (const size_t u : oriented_tri_vids(fid))
                if (u != s && i < 2) e[i++] = u;
            std::sort(e.begin(), e.end());
            r.edge[fid] = e;
            ++vc[e[0]];
            ++vc[e[1]];
        }
        for (const auto& [v, n] : vc)
            if (n == 1) r.cone.push_back(GdE{{v, gd_omega}});
        return r;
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
    // Rule 2 (ball), the arc test: X a subset of A (A: all of L with the cone)
    const auto gd_arc = [&](const std::set<GdE>& X, const std::set<GdE>& A) {
        if (X.size() == A.size()) return true;
        if (X.empty()) return false;
        const std::vector<GdE> xv(X.begin(), X.end());
        std::vector<GdE> cv;
        for (const GdE& e : A)
            if (!X.count(e)) cv.push_back(e);
        return gd_conn(xv) && gd_conn(cv);
    };
    // the pieces of a set of triangles at s, by their link edges joined through a vertex
    const auto gd_pieces = [&](const std::vector<size_t>& fs, const GdLink& lk) {
        std::vector<size_t> p(fs.size());
        std::iota(p.begin(), p.end(), size_t(0));
        const std::function<size_t(size_t)> r = [&](const size_t i) {
            return p[i] == i ? i : (p[i] = r(p[i]));
        };
        std::map<size_t, size_t> first;
        for (size_t i = 0; i < fs.size(); ++i)
            for (const size_t v : lk.edge.at(fs[i])) {
                const auto [it, ins] = first.insert({v, i});
                if (!ins) p[r(i)] = r(it->second);
            }
        std::map<size_t, std::vector<size_t>> g;
        for (size_t i = 0; i < fs.size(); ++i) g[r(i)].push_back(fs[i]);
        std::vector<std::vector<size_t>> out;
        for (auto& [k0, v] : g) out.push_back(v);
        return out;
    };
    // Task LINKS2D (12-22), EXPERIMENTAL, OFF BY DEFAULT, env WMTK_GROW_LINKS=1 (read only under
    // WMTK_GROW_DISC=1; needs WMTK_GROW_PURE=1): the manuscript's Rule 2 (links) and meeting set
    // (main.tex, sec:onedim and thm:meeting) on every local growth operation, claim or give-up.
    // S and L are O before and after the operation, S the smaller (claim: S before; give-up: S
    // after); C the changed triangles with their faces. The operation is made only if
    //  - Rule 2 (links): in S and in L, for every vertex v of C, Lk_O(v) is an arc, the whole
    //    circle, or empty, and empty only if v is not in O or is a point of I in no triangle of O.
    //    Lk_O(v) holds the link edges of the triangles of O at v and every vertex x with the edge
    //    (v, x) in O; such an x in no link edge (an edge of O in no triangle of O) is a point,
    //    which is not a 1-ball: the rule refuses. Unset, only s is tested, in the state after,
    //    and from triangles only (the block above). Failure that motivated it: a give-up at s
    //    that passes at s and turns the link of another vertex into two arcs (a strip one
    //    triangle thick, give up (0,0),(1,0),(0,1) at s = (0,0): the link of (0,1) splits).
    //  - unless O may touch itself (self_touch), the meeting set C n S is contractible: the
    //    inclusion of S in L is then a homotopy equivalence (Theorem 3, thm:meeting). In 2D C n S
    //    holds no triangle, so it is a graph: contractible iff non-empty, connected and
    //    V - E = 1. Failure that motivated it: the give-up of the two triangles on the edge from s
    //    across that strip splits O while every link stays an arc.
    // The full test runs on every operation, claims included (no shortcut at s: it is exact only
    // when O satisfies Rule 2 everywhere before, which inputs with curves of I break). The test
    // reads the two states only; the state after is an overlay of the changed labels on the
    // current ones (LkState), and what is written is exactly that state (WMTK_GROW_LINKS_CHECK=1
    // compares them after the write, a diagnostic that changes no decision). Lk_O(v) for v != s
    // reads Cl St(v), one ring outside Cl St(s), and writes nothing there.
    // Partial operations (manuscript, option), env WMTK_GROW_DISC_PARTS=1, read only under
    // WMTK_GROW_LINKS: when the whole set is refused, its parts (gd_pieces) are made in sequence,
    // each tested against the state with the earlier accepted parts. Unset, a refused set makes
    // nothing. Why in sequence: the pieces of the block above are tested each against the state
    // before, and two parts that pass alone can together make Lk_O(s) two arcs (a claim of two
    // separated triangles at a point of I; T0, code_links/t0_2d).
    const bool gd_links = gd_disc && gd_env("WMTK_GROW_LINKS");
    const bool lk_check = gd_links && gd_env("WMTK_GROW_LINKS_CHECK");
    const bool lk_parts = gd_links && gd_env("WMTK_GROW_DISC_PARTS");
    if (gd_links && !gd_pure)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_LINKS needs WMTK_GROW_PURE=1 (Rule 2 (links) and "
            "Theorem 7 assume Rule 1 (purity))");
    // Rules 1 and 2 for any input I (main.tex, sec:onedim and thm:manifold), EXPERIMENTAL, OFF BY
    // DEFAULT, env WMTK_GROW_LINKS_ILOW=1, read only under WMTK_GROW_LINKS. O_k: the triangles of O
    // with their faces. I_{<k}: the edges of I in no triangle of I, with their vertices; a point of
    // I on no edge of I is not in it. Rule 1 (purity): every simplex of O is a face of a triangle
    // of O or a simplex of I; a give-up never removes a simplex of I (label 1; lk_after). Rule 2
    // (links), in S and in L, at every vertex v of C: v not in I_{<k}: Lk_{O_k}(v), read from the
    // triangles of O alone, is an arc, the circle, or empty; v in I_{<k}: no test, for k = d = 2
    // its condition (Lk_{O_k}(v) embeds in the circle) always holds. An edge of C needs no test of
    // its own: it lies in at most two triangles. Failure that motivated it: the rule above reads
    // the edges of a curve of I as points of the link and refuses every claim at the curve;
    // MEASURED (12-22, the 65 cases): 1433 claims tested at curves, 0 made, 36 cases with O = I at
    // the end. I_{<k} is not stored: it is read from the labels 1, set once from the input, and
    // every operation keeps them the image of I. A split gives an edge's label to its halves and
    // its midpoint, a triangle's to its pieces and new edges; a claim or a give-up writes no label
    // 1; a swap keeps the four rim edges' labels and swaps no tracked edge; a collapse gives a
    // merged simplex label 1 if either was (merge_label()), and I is a union of tracked features,
    // which the engine's rules collapse only along themselves and under their link condition, so no
    // edge of I_{<k} joins a triangle of I. low_state() reads its topology each round, which must
    // not change.
    const bool lk_ilow = gd_links && gd_env("WMTK_GROW_LINKS_ILOW");
    // The gap cut on simplices of every dimension (main.tex, sec:enforcement), EXPERIMENTAL, OFF BY
    // DEFAULT, env WMTK_GROW_GAP_ALLDIM=1, read only under WMTK_GROW_LINKS; what it adds is said at
    // breaking() in the take.
    const bool gap_alldim = gd_links && gd_env("WMTK_GROW_GAP_ALLDIM");
    if (gd_links)
        logger().info(
            "\t[grow] LINKS switches: WMTK_GROW_LINKS_ILOW {}, WMTK_GROW_GAP_ALLDIM {}",
            lk_ilow ? 1 : 0,
            gap_alldim ? 1 : 0);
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
        std::set<GdE> A, X;
        for (const auto& [f, e] : lk.edge) {
            A.insert(e);
            if (ov_f(o, f)) X.insert(e);
        }
        A.insert(lk.cone.begin(), lk.cone.end());
        return X.empty() ? 0 : gd_arc(X, A) ? 1 : 2;
    };
    // Rule 2 (links) at v in state o: 0 passes; 1 Lk_O(v) is not an arc or the circle; 2 Lk_O(v)
    // holds a point in no edge of it; 3 Lk_O(v) is empty, v in O and not a point of I.
    // Under WMTK_GROW_LINKS_ILOW only 0 and 1, and 0 at every vertex of I_{<k}.
    const auto lk_rule2 = [&](const LkState& o, const size_t v) {
        if (lk_ilow) return !low_v(v) && lk_shape(o, v) == 2 ? 1 : 0;
        const GdLink lk = gd_link(v);
        std::set<GdE> A, X;
        for (const auto& [f, e] : lk.edge) {
            A.insert(e);
            if (ov_f(o, f)) X.insert(e);
        }
        A.insert(lk.cone.begin(), lk.cone.end());
        for (const size_t x : link(v)) {
            if (!ov_e(o, v, x)) continue;
            bool in_tri = false;
            for (const size_t f : get_incident_fids_for_edge(v, x)) in_tri = in_tri || ov_f(o, f);
            if (!in_tri) return 2;
        }
        // X empty and no point: v is in O only as a vertex, a point of I iff its label is 1 (an
        // edge of I at it would be a point of Lk_O(v), above)
        if (X.empty()) return !ov_v(o, v) || m_vertex_extra[v].label == 1 ? 0 : 3;
        return gd_arc(X, A) ? 0 : 1;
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
    // The state after the operation at s that changes the triangles T, from the state o0. Claim:
    // T and their faces not in O (the take's claim(); under Rule 1 nothing else is claimed).
    // Give-up: T; each edge (s, y) and s when no triangle of O is left on them (release_at()'s
    // writes); Rule 1 (purity): each link edge of T with label 2 and no triangle of O left, each
    // link vertex of T with label 2 and no triangle or edge of O left. Label 1 (I) never leaves
    // (release_at() throws on it).
    const auto lk_after =
        [&](const LkState& o0, const size_t s, const std::vector<size_t>& T, const bool claim) {
            LkState o = o0;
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
                if (inO_e(a, b) && m_edge_extra[eid_of(a, b)].label != 1)
                    o.e_off.insert(lk_ekey(a, b));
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
                for (const size_t f : get_incident_fids_for_edge(e[0], e[1]))
                    kept = kept || ov_f(o, f);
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
    // One operation at s changing T from the state o: 0 made (o becomes the state after), 1
    // refused by Rule 2 (links) at s, 2 by Rule 2 at another vertex of C only, 3 by the meeting
    // set only (tested only when O may not touch itself). pt: a refusing link held a point; low:
    // the refusing vertex lies in I_{<k}.
    const auto lk_decide = [&](const size_t s,
                               const std::vector<size_t>& T,
                               const bool claim,
                               const bool self,
                               LkState& o,
                               bool& pt,
                               bool& low) {
        const LkState after = lk_after(o, s, T, claim);
        const LkState& S = claim ? o : after;
        const LkState& L = claim ? after : o;
        const auto r2 = [&](const size_t v) {
            const int a = lk_rule2(S, v), b = a != 0 ? a : lk_rule2(L, v);
            pt = pt || b == 2;
            if (b != 0) low = low_v(v);
            return b != 0;
        };
        if (r2(s)) return 1;
        std::set<size_t> vs;
        for (const size_t f : T)
            for (const size_t u : oriented_tri_vids(f))
                if (u != s) vs.insert(u);
        for (const size_t v : vs)
            if (r2(v)) return 2;
        if (!self && !lk_meet(T, S)) return 3;
        o = after;
        return 0;
    };
    // The operation at s on the triangles T, whole or in parts (lk_parts); returns the triangles
    // made and the state after; counts into side j of st (0 claim, 1 give-up).
    const auto lk_operation = [&](const size_t s,
                                  const std::vector<size_t>& T,
                                  const bool claim,
                                  const bool self,
                                  TakeStats& st,
                                  LkState& o) {
        const size_t j = claim ? 0 : 1;
        auto& c = st.lk_op[j];
        auto& cp = st.lk_part[j];
        ++c[0];
        bool pt = false, low = false;
        const int w = lk_decide(s, T, claim, self, o, pt, low);
        if (w == 0) {
            ++c[1];
            return T;
        }
        ++c[size_t(w) + 1];
        c[5] += pt;
        st.lk_low[j] += low;
        std::vector<size_t> made;
        if (!lk_parts) return made;
        const auto parts = gd_pieces(T, gd_link(s));
        if (parts.size() < 2) { // the one part is the whole set, refused above
            ++c[7];
            return made;
        }
        for (const auto& g : parts) {
            ++cp[0];
            bool ptg = false, lowg = false;
            const int wg = lk_decide(s, g, claim, self, o, ptg, lowg);
            if (wg == 0) {
                ++cp[1];
                made.insert(made.end(), g.begin(), g.end());
            } else
                ++cp[size_t(wg) + 1];
        }
        c[6] += !made.empty();
        return made;
    };
    // WMTK_GROW_LINKS_CHECK: before the write, the tested state o on s, every edge at s and every
    // simplex of the closures of T (all that the write may change); after it, lk_verify counts
    // the simplices whose written label disagrees.
    struct LkExpect
    {
        std::vector<std::pair<size_t, bool>> v, f;
        std::vector<std::pair<GdE, bool>> e;
    };
    const auto lk_expect = [&](const size_t s, const std::vector<size_t>& T, const LkState& o) {
        std::set<size_t> vs{s};
        std::set<GdE> es;
        for (const size_t y : link(s)) es.insert(lk_ekey(s, y));
        for (const size_t f : T) {
            const auto t = oriented_tri_vids(f);
            for (size_t i = 0; i < 3; ++i) {
                vs.insert(t[i]);
                es.insert(lk_ekey(t[i], t[(i + 1) % 3]));
            }
        }
        LkExpect x;
        for (const size_t v : vs) x.v.push_back({v, ov_v(o, v)});
        for (const GdE& e : es) x.e.push_back({e, ov_e(o, e[0], e[1])});
        for (const size_t f : T) x.f.push_back({f, ov_f(o, f)});
        return x;
    };
    const auto lk_verify = [&](const LkExpect& x) {
        size_t bad = 0;
        for (const auto& [v, b] : x.v) bad += inO_v(v) != b;
        for (const auto& [e, b] : x.e) bad += inO_e(e[0], e[1]) != b;
        for (const auto& [f, b] : x.f) bad += inO_f(f) != b;
        return bad;
    };
    // Task IL1 (12-23), EXPERIMENTAL env WMTK_GROW_LABEL=sideino2 (off by default; any other value
    // is an error; one band only; needs WMTK_GROW_DISC=1 and WMTK_GROW_REMESH=1): the interior
    // label, 3D's Task IL1 (TOpsGrow3d.cpp) one dimension down. Unset, the label a triangle should
    // have is read from its three vertices alone, so a triangle whose three vertices are all on
    // the level set (|f - delta| <= tol) is always wanted by the band, also where the triangle
    // itself lies beyond the level set between its vertices (at a concave part of the level set).
    // Set, such a triangle is labelled by where it lies (main.tex, the wanted set). It is wanted
    // by the open region iff
    //   (i)   its rise exceeds its dip: (its highest point) - delta > delta - (its lowest point),
    //   (ii)  its lowest point is at least delta - max_tol,
    //   (iii) every edge of it passes the exit's rise test at max_tol (max_distance() <= delta +
    //         max_tol, the rise side of exit_front()'s in_band(); main.tex has no triangle clause
    //         for d = 2);
    // otherwise by the band. max_tol: WMTK_GROW_TOL_SCHEDULE's (Task A2), tol when unset, the
    // vertex test's tol (tols[k]). (ii) is not in main.tex. With the highest point read on the
    // edges (below) it is implied: (i) without (ii) puts that point above delta + max_tol, on an
    // edge, which then fails (iii). It is kept to mirror 3D; il_clause counts the calls where it
    // decides (must be 0; only rounding can make it decide). The lowest and highest point are read
    // on the three edges: min_distance(), exact orient2d crossing; max_distance(), exact up to
    // rounding unless it answers by its rule (a), then, as 3D's tet_fmax(), f at the bound's point
    // and at 17 evenly spaced points of the edge, its ends among them, a certified lower bound.
    // The lowest point of a triangle lies on an edge unless I meets its inside; the highest can
    // lie inside (on the medial axis of I), and reading it low there can choose the band where
    // main.tex chooses the open region (plan_A.txt, U2). Values are kept by the three positions;
    // the memo is cleared when max_tol changes (WMTK_GROW_TOL_SCHEDULE), as 3D's. A condition
    // on the vertices comes first on each side:
    //   claim side: an open triangle on the level set is wanted by the band only if its three
    //     vertices are already in O (so front vertices, the triangle being open at each), and
    //     then iff the vertex test passes and the rule does not give it to the open region. Such
    //     a claim fills between vertices of O; it brings no vertex into O.
    //   give-up side, the mirror: a band triangle on the level set is wanted by the open region
    //     only if its three vertices are already in W (il_inW_v(); so front vertices, the
    //     triangle being in O at each), and then iff the vertex test passes or the rule gives it
    //     to the open region.
    // Every other triangle is labelled by its vertices, as with the switch unset. The cuts, the
    // pre-condition and its gap cut, forbidden relative to s, Rules 1 and 2, the meeting set and
    // the exit's tests are unchanged. The claim side is read at the take's candidate list, the
    // give-up side at the step il_passes() (after each drain()). 2D's exit has no count of
    // claimable triangles (3D's ef_star()), so nothing is read there. 2D's pieces are all defined
    // above, so none is assigned late as 3D's il_*_f are. Log: one IL1 line per round.
    const std::string il_mode = [] {
        const char* e = std::getenv("WMTK_GROW_LABEL");
        return e != nullptr ? std::string(e) : std::string();
    }();
    if (!il_mode.empty() && il_mode != "sideino2")
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_LABEL must be sideino2 or unset, not {}",
            il_mode);
    const bool il_on = !il_mode.empty();
    // 2D differs from 3D here: 3D's give-up side waits for WMTK_GROW_STEP_EVERY and else is off;
    // 2D's step is part of the switch, and it writes part of a star, which only WMTK_GROW_DISC's
    // give-up writes (release_at()); WMTK_GROW_REMESH is checked where it is read.
    if (il_on && (nb != 1 || !gd_disc))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_LABEL needs one band and WMTK_GROW_DISC=1");
    using T3 = std::array<size_t, 3>;
    // per round (log): evaluations where the rule kept an open triangle on the level set out of
    // the band although the vertex test wanted it, and where it gave a band triangle on the level
    // set to the open region although the vertex test did not; calls where (ii) decided; the
    // give-up step's passes, vertices visited and triangles given up (after Rules 1 and 2)
    size_t il_kept = 0, il_given = 0, il_clause = 0;
    size_t il_step_passes = 0, il_step_visited = 0, il_step_given = 0;
    const auto il_on3 = [&](const T3& t) {
        for (const size_t v : t)
            if (std::abs(dist(v) - deltas[0]) > tols[0]) return false;
        return true;
    };
    struct IlVal
    {
        double fmin = 0., rise = 0.; // f, not f - delta
        bool tip = false; // (iii) fails
        bool want = false; // wanted by the open region
        bool by_clause = false; // (i) and (iii) pass, (ii) fails
    };
    std::map<std::array<double, 6>, IlVal> il_memo;
    const auto il_val = [&](const T3& t0) -> IlVal {
        T3 t = t0;
        std::sort(t.begin(), t.end());
        std::array<double, 6> key{};
        for (size_t i = 0; i < 3; ++i)
            for (size_t c = 0; c < 2; ++c) key[2 * i + c] = P(t[i])[Eigen::Index(c)];
        auto it = il_memo.find(key);
        if (it == il_memo.end()) {
            IlVal v;
            v.fmin = std::numeric_limits<double>::infinity();
            v.rise = -v.fmin;
            for (size_t j = 0; j < 3; ++j) {
                const std::array<Vector2d, 2> e{{P(t[j]), P(t[(j + 1) % 3])}};
                v.fmin = std::min(v.fmin, bx->min_distance(e));
                ExactBandIntegral2D::MaxInfo li;
                const double mx = bx->max_distance(e, &li);
                // Task A2: closed under WMTK_GROW_CUTS=rules, as X's test (cr_eval(); plan_A.txt
                // U4), so a triangle the open region takes has no edge that X cuts
                v.tip =
                    v.tip || (cuts_rules ? mx >= deltas[0] + max_tol : mx > deltas[0] + max_tol);
                double lo = mx;
                if (li.rule_a) {
                    lo = bx->distance(li.at);
                    const int n = 16;
                    for (int i = 0; i <= n; ++i)
                        lo = std::max(
                            lo,
                            bx->distance((double(i) * e[0] + double(n - i) * e[1]) / double(n)));
                }
                v.rise = std::max(v.rise, lo);
            }
            if (v.rise - deltas[0] > deltas[0] - v.fmin && !v.tip) {
                v.want = v.fmin >= deltas[0] - max_tol;
                v.by_clause = !v.want;
            }
            it = il_memo.emplace(key, v).first;
        }
        il_clause += it->second.by_clause;
        return it->second;
    };
    // W at v (3D's c1_inW_v()): a triangle not in O at v, or v on the boundary of the domain (an
    // edge at v in one triangle; 3D's b1_on_box(), a face in one tet)
    const auto il_inW_v = [&](const size_t v) {
        for (const size_t f : get_one_ring_fids_for_vertex(v))
            if (!inO_f(f)) return true;
        for (const size_t y : link(v))
            if (get_incident_fids_for_edge(v, y).size() == 1) return true;
        return false;
    };
    // wanted by the band: an open triangle at a take vertex; `old` is the vertex test
    const auto il_band_wants = [&](const T3& t, const bool old) {
        if (!il_on || !il_on3(t)) return old;
        bool r = false;
        if (inO_v(t[0]) && inO_v(t[1]) && inO_v(t[2])) r = old && !il_val(t).want;
        il_kept += old && !r;
        return r;
    };
    // wanted by the open region: a band triangle; `old` is the vertex test (false for a triangle
    // on the level set)
    const auto il_open_wants = [&](const T3& t, const bool old) {
        if (!il_on || !il_on3(t)) return old;
        bool r = false;
        if (il_inW_v(t[0]) && il_inW_v(t[1]) && il_inW_v(t[2])) r = old || il_val(t).want;
        il_given += r && !old;
        return r;
    };
    // a give-up candidate of the step il_passes() at a vertex not past the level set: 3D's
    // c4_cand_at() there, whose `old` (a band tet with a vertex past the level set and no vertex
    // inside it) has no 2D counterpart: 2D gives up only at a vertex past the level set
    // (release_at() from the drain), so `old` is false here and only the rule above gives up
    const auto il_cand_at = [&](const size_t fid) {
        return m_face_extra[fid].label == 2 && il_open_wants(oriented_tri_vids(fid), false);
    };
    // Task A2 (12-23), EXPERIMENTAL env WMTK_GROW_CUTS=rules (off by default; any other value is an
    // error; needs WMTK_GROW_REMESH=1, so one band, and WMTK_GROW_TOL_SCHEDULE with every
    // multiplier above 1): main.tex's cut rules ("Cut rules", thm:cuts-finite), with edges only in
    // 2D, in place of the take's metric cut S2 and third-edge cut S3 and of the give-up's root cuts
    // S4 (release_at()). With tau = tol (tols[0]), tau' = tau / 2 and max_tol (above):
    //   R1  an edge with an inside end (f < delta - tau) and a beyond end (f > delta + tau) is cut
    //       at a point r with |f(r) - delta| <= tau';
    //   X   an edge with no beyond end that has a point with f >= delta + max_tol is cut at its
    //       highest point;
    //   D   an edge with no inside end that has a point with f <= delta - max_tol is cut at its
    //       lowest point;
    // X before D on one edge (plan_A.txt U14). The tests are closed: with > in place of >= a fair
    // order need not end where the largest f on an edge is exactly delta + max_tol (main.tex, the
    // note after thm:cuts-finite; meet4_bound3_scratch, B2). Whether a rule applies depends only on
    // the edge's end positions and f, so the answer is kept by the positions (cr_memo, cleared when
    // max_tol changes). The new vertex is on the level set, beyond or inside by its clause, from
    // the margins tau - tau' > 0 and max_tol - tau > 0 (thm:cuts-finite's mu). tau' = tau / 2
    // (U13): the theorem takes any 0 <= tau' < tau, and tau / 2 leaves the root tau / 2 inside the
    // class "on the level set". The rules act on the edges of the triangles at s, in O or not,
    // tracked or not (a tracked edge's halves keep its tags and labels, split_mid()), at every take
    // and every give-up (release_at(): at a vertex past the level set, and IL1's step), until none
    // applies there:
    //   WMTK_GROW_CUTS_FAIR unset: passes over the edges of the triangles at s, each over the edges
    //     as the pass starts, until a pass cuts nothing. Not shown fair (main.tex's note after
    //     thm:cuts-finite: such steps need not occur infinitely often). Guard as 3D's: a cut in
    //     each of 1000 passes throws.
    //   WMTK_GROW_CUTS_FAIR=1, Rule F (U10): one FIFO list of edges across takes and rounds
    //     (cf_list); every split of the loop appends the edges of the triangles at its new vertex
    //     (split_mid(), split_from()); a take or give-up at s appends the edges of the triangles at
    //     s and empties the list before it claims or gives up; drain_e() empties it at the end of
    //     each pass over queue1 and the round goes on at its cuts. Fair (main.tex :560): an edge to
    //     which a rule applies, in a triangle a split splits, is an edge of a triangle at the new
    //     vertex, so it is appended, and popped after the finitely many entries before it; so each
    //     drain is finite by thm:cuts-finite. Popping tests the edge again; the answer is the one
    //     it had when appended (it depends only on vertices and f). R3's splits (the engine's)
    //     append nothing; they are not part of a round (thm:loop-stops). Guard: a drain that makes
    //     more cuts than max(1000, the vertex slots when it starts) throws (a drain that more than
    //     doubles the mesh is taken for one that does not end).
    // The searches read f at the double point u of the edge that split_mid() places, A + u (B - A)
    // (EdgeSplitMode::TSplit, EdgeSplittingTri.cpp), so a found point is the split point; the new
    // vertex is read again after the split (cls_bad, must be 0; only the exact fallback of
    // place_split_vertex() can move it). eps = 1e-3 tau and 20000 reads, 3D's (TOpsGrow3d.cpp,
    // e12_edge_max(), edge_min(), with tols0 there).
    //   R1: 3D's e12_root(), the Illinois method with a bisection step where its point leaves the
    //     bracket, from the inside end, stopped at the first |f - delta| <= tau'; 400 steps. 2D's
    //     root trace (sphere_trace_on_edge()) stops within tol only, so it is not used. No such
    //     point: no cut, counted in CUTS1.
    //   X: the Lipschitz bound (f(a) + f(b) + |ab|) / 2 below delta + max_tol - eps settles it
    //     (no cut); else max_distance() (ExactBandIntegral2D), never below the true max: below
    //     delta + max_tol, X does not apply. Outside its rule (a) it is exact up to rounding, and
    //     its point (MaxInfo::at), projected on the edge, is the split point if f there passes the
    //     closed test; otherwise 3D's e12_edge_max(): branch and bound on the 1-Lipschitz bound,
    //     the interval of largest bound halved; a value at or above delta + max_tol is a witness
    //     (the highest found, to eps); every bound below it: X does not apply; else undecided
    //     (U11: the highest value inside the search's window, or the cap), counted, no cut.
    //   D: dip_lb() (below) above delta - max_tol + eps settles it (no cut); else min_distance()
    //     (exact orient2d crossing, value only; U19: it gives no point): above delta - max_tol, D
    //     does not apply; else 3D's edge_min(), branch and bound on dip_lb() (f is a distance, so
    //     f^2 - t^2 is concave along the edge, and f is 1-Lipschitz), the interval of least bound
    //     halved; its lowest point if at or below delta - max_tol, else undecided (U11), counted.
    // Log: one CUTS1 line per round; every place this differs from main.tex is a counter there.
    struct CrT
    {
        int clause = 0; // 0 none, 1 R1, 2 X, 3 D
        double u = 0.; // the split point A + u (B - A), A the end with the smaller position
        int und = 0; // bits: 1 R1's root search stopped above tau', 2 X undecided, 4 D undecided
    };
    struct CrSearch
    {
        bool found = false, proof = false; // proof: no point passes the test
        double best = 0., u = 0.;
    };
    const double cr_tau = tols[0], cr_taup = 0.5 * tols[0], cr_eps = 1e-3 * tols[0];
    const auto cr_q = [](const Vector2d& A, const Vector2d& B, const double u) -> Vector2d {
        return A + u * (B - A);
    };
    // 3D's dip_lb(): a lower bound of a distance on a segment of length h with end values f0, f1
    const auto cr_dip_lb = [](const double f0, const double f1, const double h) {
        const double h2 = h * h;
        const double u =
            h2 > 0. ? std::min(1., std::max(0., (h2 + f0 * f0 - f1 * f1) / (2. * h2))) : 0.;
        const double q = h2 * u * u + (f1 * f1 - f0 * f0 - h2) * u + f0 * f0;
        return std::max(0.5 * (f0 + f1 - h), std::sqrt(std::max(0., q)));
    };
    const auto cr_edge_max = [&](const Vector2d& A,
                                 const Vector2d& B,
                                 const double fa,
                                 const double fb,
                                 const double thr) {
        const double L = (B - A).norm();
        CrSearch r;
        r.best = std::max(fa, fb);
        r.u = fa >= fb ? 0. : 1.;
        struct Iv
        {
            double ub, u0, u1, f0, f1;
            bool operator<(const Iv& o) const { return ub < o.ub; }
        };
        std::priority_queue<Iv> q;
        q.push({0.5 * (fa + fb + L), 0., 1., fa, fb});
        bool open = false; // an interval that could reach thr was dropped (eps or the cap)
        size_t evals = 0;
        while (!q.empty()) {
            const Iv iv = q.top();
            if (r.best >= thr ? iv.ub <= r.best + cr_eps : iv.ub < thr) break;
            q.pop();
            if ((iv.u1 - iv.u0) * L <= cr_eps || evals >= 20000) {
                open = open || iv.ub >= thr;
                continue;
            }
            const double um = 0.5 * (iv.u0 + iv.u1), fm = bx->distance(cr_q(A, B, um));
            ++evals;
            if (fm > r.best) r.best = fm, r.u = um;
            q.push({0.5 * (iv.f0 + fm + (um - iv.u0) * L), iv.u0, um, iv.f0, fm});
            q.push({0.5 * (fm + iv.f1 + (iv.u1 - um) * L), um, iv.u1, fm, iv.f1});
        }
        r.found = r.best >= thr;
        r.proof = !r.found && !open;
        return r;
    };
    const auto cr_edge_min = [&](const Vector2d& A,
                                 const Vector2d& B,
                                 const double fa,
                                 const double fb,
                                 const double thr) {
        const double L = (B - A).norm();
        CrSearch r;
        r.best = std::min(fa, fb);
        r.u = fa <= fb ? 0. : 1.;
        struct Iv
        {
            double lb, u0, u1, f0, f1;
            bool operator<(const Iv& o) const { return lb > o.lb; } // least bound on top
        };
        std::priority_queue<Iv> q;
        q.push({cr_dip_lb(fa, fb, L), 0., 1., fa, fb});
        bool open = false;
        size_t evals = 0;
        while (!q.empty()) {
            const Iv iv = q.top();
            if (r.best <= thr ? iv.lb >= r.best - cr_eps : iv.lb > thr) break;
            q.pop();
            if ((iv.u1 - iv.u0) * L <= cr_eps || evals >= 20000) {
                open = open || iv.lb <= thr;
                continue;
            }
            const double um = 0.5 * (iv.u0 + iv.u1), fm = bx->distance(cr_q(A, B, um));
            ++evals;
            if (fm < r.best) r.best = fm, r.u = um;
            q.push({cr_dip_lb(iv.f0, fm, (um - iv.u0) * L), iv.u0, um, iv.f0, fm});
            q.push({cr_dip_lb(fm, iv.f1, (iv.u1 - um) * L), um, iv.u1, fm, iv.f1});
        }
        r.found = r.best <= thr;
        r.proof = !r.found && !open;
        return r;
    };
    // The rules on the segment AB (positions only).
    const auto cr_eval = [&](const Vector2d& A, const Vector2d& B) {
        CrT r;
        const double d = deltas[0], fa = bx->distance(A), fb = bx->distance(B);
        const double L = (B - A).norm();
        const bool ia = fa < d - cr_tau, ib = fb < d - cr_tau;
        const bool ba = fa > d + cr_tau, bb = fb > d + cr_tau;
        if ((ia && bb) || (ib && ba)) { // R1
            double un = ia ? 0. : 1., up = 1. - un, gn = (ia ? fa : fb) - d,
                   gp = (ia ? fb : fa) - d;
            for (int it = 0, side = 0; it < 400; ++it) {
                double u = (un * gp - up * gn) / (gp - gn);
                const double lo = std::min(un, up), hi = std::max(un, up);
                if (!(u > lo && u < hi)) u = 0.5 * (un + up);
                if (!(u > lo && u < hi)) break;
                const double g = bx->distance(cr_q(A, B, u)) - d;
                if (std::abs(g) <= cr_taup) {
                    r.clause = 1;
                    r.u = u;
                    return r;
                }
                if (g < 0.) {
                    un = u, gn = g;
                    if (side == -1) gp *= 0.5;
                    side = -1;
                } else {
                    up = u, gp = g;
                    if (side == 1) gn *= 0.5;
                    side = 1;
                }
            }
            r.und = 1;
            return r;
        }
        if (!ba && !bb && 0.5 * (fa + fb + L) >= d + max_tol - cr_eps) { // X
            const double thr = d + max_tol;
            ExactBandIntegral2D::MaxInfo li;
            if (bx->max_distance({{A, B}}, &li) >= thr) {
                const Vector2d AB = B - A;
                const double u = (li.at - A).dot(AB) / AB.squaredNorm();
                if (!li.rule_a && u > 0. && u < 1. && bx->distance(cr_q(A, B, u)) >= thr) {
                    r.clause = 2;
                    r.u = u;
                    return r;
                }
                const CrSearch s = cr_edge_max(A, B, fa, fb, thr);
                if (s.found) {
                    r.clause = 2;
                    r.u = s.u;
                    return r;
                }
                if (!s.proof) r.und |= 2;
            }
        }
        if (!ia && !ib && cr_dip_lb(fa, fb, L) <= d - max_tol + cr_eps) { // D
            const double thr = d - max_tol;
            if (bx->min_distance({{A, B}}) <= thr) {
                const CrSearch s = cr_edge_min(A, B, fa, fb, thr);
                if (s.found) {
                    r.clause = 3;
                    r.u = s.u;
                    return r;
                }
                if (!s.proof) r.und |= 4;
            }
        }
        return r;
    };
    // Per round (log): calls at takes and give-ups, edge tests, Rule F's pops, cuts per clause, of
    // them edges of tracked curves and of them the domain wall (an edge in one triangle), cuts on
    // a pair of end positions cut in an earlier round, new vertices failing their clause's test,
    // and the distinct edges (by positions) of each undecided kind (CrT::und).
    struct CrRound
    {
        size_t calls = 0, tested = 0, pops = 0, tracked = 0, wall = 0, again = 0, cls_bad = 0;
        std::array<size_t, 3> cut{};
        std::array<std::set<std::array<double, 4>>, 3> und;
    };
    CrRound cr_r;
    std::map<std::array<double, 4>, CrT> cr_memo;
    std::map<std::array<double, 4>, int> cr_cut_round; // a cut's end positions: its last round
    // The answer for edge (a, b), its ends in key order (from: A).
    const auto cr_test =
        [&](const size_t a, const size_t b, size_t& from, size_t& to, const bool count) {
            const bool sw = P(b)[0] < P(a)[0] || (P(b)[0] == P(a)[0] && P(b)[1] < P(a)[1]);
            from = sw ? b : a;
            to = sw ? a : b;
            const std::array<double, 4> key{{P(from)[0], P(from)[1], P(to)[0], P(to)[1]}};
            auto it = cr_memo.find(key);
            if (it == cr_memo.end()) it = cr_memo.emplace(key, cr_eval(P(from), P(to))).first;
            cr_r.tested += count;
            for (size_t j = 0; j < 3; ++j)
                if (it->second.und & (1 << j)) cr_r.und[j].insert(key);
            return std::make_pair(it->second, key);
        };
    // Cuts edge (a, b) if a rule applies; whether it did.
    const auto cr_apply = [&](const size_t a, const size_t b) {
        size_t from = 0, to = 0;
        const auto tk = cr_test(a, b, from, to, true);
        const CrT& t = tk.first;
        if (t.clause == 0) return false;
        ++cr_r.cut[size_t(t.clause - 1)];
        if (feature_dim[size_t(feature_e(a, b))] == 1) {
            ++cr_r.tracked;
            cr_r.wall += get_incident_fids_for_edge(a, b).size() == 1;
        }
        const auto ins = cr_cut_round.emplace(tk.second, round);
        cr_r.again += !ins.second && ins.first->second < round;
        ins.first->second = round;
        const size_t m = vert_capacity();
        const Rational fr(t.u);
        split_mid(from, to, &fr);
        const double fm = dist(m);
        cr_r.cls_bad +=
            !(t.clause == 1   ? std::abs(fm - deltas[0]) <= cr_taup
              : t.clause == 2 ? fm >= deltas[0] + max_tol
                              : fm <= deltas[0] - max_tol);
        return true;
    };
    // Rule F: empties the list; the cuts made.
    const auto cr_drain = [&]() {
        size_t n = 0;
        const size_t cap = std::max<size_t>(1000, vert_capacity());
        while (!cf_list.empty()) {
            const std::array<size_t, 2> e = cf_list.front();
            cf_list.pop_front();
            cf_in.erase(e);
            ++cr_r.pops;
            if (!tuple_from_vertex(e[0]).is_valid(*this) ||
                !tuple_from_vertex(e[1]).is_valid(*this) || !try_tuple_from_edge(e).has_value() ||
                !cr_apply(e[0], e[1]))
                continue;
            if (++n > cap)
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS_FAIR: one drain of Rule F's list made "
                    "more than {} cuts (the guard)",
                    cap);
        }
        return n;
    };
    // The cut rules at s (the comment above); the cuts made.
    const auto cr_at = [&](const size_t s) {
        ++cr_r.calls;
        if (cuts_fair) {
            cf_append(s);
            return cr_drain();
        }
        size_t n = 0;
        for (int pass = 1;; ++pass) {
            size_t made = 0;
            for (const auto& e : cf_edges_at(s))
                made += try_tuple_from_edge(e).has_value() && cr_apply(e[0], e[1]);
            n += made;
            if (made == 0) break;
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
    // The take at front vertex s of band k. It reads and changes only Cl St(s). mode: TAKE_ALL as
    // the rounds without WMTK_GROW_REMESH run it; TAKE_NO_SPLIT (WMTK_GROW_REMESH's R1, takes
    // without restoring): if a simplex of St(s) breaks (C) with diameter >= l_k, nothing happens
    // and it returns false; TAKE_RESTORED (its R2, after them): restoring (C), then no take if a
    // simplex still breaks (C) with diameter >= l_k. claimed_vs gets the vertices of the claimed
    // simplices. TAKE_CHECK (WMTK_GROW_REMESH's log, below): nothing happens; it returns whether
    // a simplex of St(s) breaks (C) with diameter >= l_k.
    enum TakeMode { TAKE_ALL, TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK };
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
        // there no subdivision puts a simplex at s in D(s). "Smaller": the size, the diameter of
        // the largest disk inside a triangle, below l_k (see breaking()). Returns the breaking
        // triangles with size >= l_k.
        const double l = l_term;
        const auto len = [&](const size_t a, const size_t b) { return (P(a) - P(b)).norm(); };
        struct Breaking
        {
            std::vector<std::array<size_t, 3>> tris;
            // WMTK_GROW_GAP_ALLDIM: the x of the breaking edges (s, x), their far ends;
            // not `far`: <windows.h> defines it empty
            std::vector<size_t> far_ends;
            double diam = 0; // the largest size among them
            size_t size() const { return tris.size() + far_ends.size(); }
        };
        const auto breaking = [&]() {
            Breaking br;
            // Size is read on triangles only, and an edge (s, x) is smaller than l_k when every
            // triangle that holds it is. An edge carries no area; a triangle at it with a large
            // inside disk holds the forbidden x too, so it breaks (C) itself and its pass splits
            // (s, x). Why: with the edge's own length as its size, the edges from a band vertex
            // just above a forbidden segment to the segment's ends stay longer than l_k while the
            // vertex's height halves each pass (MEASURED 12-13, runs_12-13/claim_first3 first
            // try: 7 of 14 configs stopped in round 1 on a flat triangle; in gap2d_squares_none
            // 175 of 208 passes split edges only). So no edge gets a pass on its own.
            for (const size_t f : get_one_ring_fids_for_vertex(s)) {
                if (forb_f(f)) continue;
                const auto vs = oriented_tri_vids(f);
                bool forb_face = false;
                double perim = 0;
                for (int j = 0; j < 3; ++j) {
                    forb_face = forb_face || (vs[j] != s && forb_v(vs[j])) ||
                                forb_e(vs[j], vs[(j + 1) % 3]);
                    perim += len(vs[j], vs[(j + 1) % 3]);
                }
                // The size (Uday 12-13: "we can try"; the only measure since 12-13): "smaller than
                // l_k" read as the diameter of the largest disk inside the triangle,
                // 4 area / perimeter, instead of its longest edge. Why: the longest edge stays
                // >= l_k on a triangle that is long along a
                // forbidden segment while its height goes to 0, so the diameter guard never stops
                // the band's approach (TERMINATION_CHECK_12-13 T1a, termination_cycle_dstates.png:
                // the gap shrinks by 4 every two rounds, forever). A triangle whose largest disk
                // has diameter >= l_k has area >= pi l_k^2 / 16, and every split (centroid,
                // midpoint, the triangle beyond a split edge, a metric cut) at least halves the
                // area of each piece, so a passed triangle has a bounded number of splits in its
                // ancestry: finitely many passes (argument, not yet checked). MEASURED 12-13
                // (runs_12-13/page_inball against page_tol, WMTK_GROW_CLAIM_FIRST=1, the 64 cases,
                // no remeshing, the longest edge -> the inside disk): 64/64 converge both; O's
                // topology (components, Euler characteristic) the same in all 64; the same rounds
                // but dd_regions 5 -> 2, scene_d0.6_in 3 -> 2; the smallest gap from O to a
                // forbidden simplex 1.6e-5 delta -> >= 3.8e-2 delta (worst before: scene_d1.2
                // 1.6e-5, dd_c_in 4.8e-5, region 1.1e-4); vertices 96362 -> 77784; total time
                // 40.4 s -> 14.8 s; the front facing allowed space at most 1.0428 delta -> 1.0097.
                const Vector2d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]);
                const double d =
                    perim > 0 ? 2.0 * std::abs(u.x() * w.y() - u.y() * w.x()) / perim : 0.0;
                if (!forb_face || d < l) continue;
                br.tris.push_back({{vs[0], vs[1], vs[2]}});
                br.diam = std::max(br.diam, d);
            }
            // WMTK_GROW_GAP_ALLDIM: B holds the allowed simplices of St(s) of every dimension with
            // a forbidden face, so also the allowed edges (s, x) with x forbidden. Its only
            // forbidden face is x, off s, so the gap cut splits it at its midpoint. Size: an edge
            // is smaller than l_k when every triangle that holds it is, allowed or not (main.tex,
            // sec:termination). Failure that motivated it: the comment above has the edge's cut
            // come from a triangle at it, but when all of them are forbidden none is in B, and the
            // edge breaks (C) for ever (the triangle s = (0,0), x = (1,0), y = (0,1), it and x
            // forbidden, all else allowed: a curve through a forbidden region to a forbidden
            // point). Each cut halves (s, x), so the triangles that hold it at s fall below l_k.
            if (gap_alldim) {
                for (const size_t x : link(s)) {
                    if (forb_e(s, x) || !forb_v(x)) continue;
                    double size = 0;
                    for (const size_t f : get_incident_fids_for_edge(s, x)) {
                        const auto vs = oriented_tri_vids(f);
                        const double perim =
                            len(vs[0], vs[1]) + len(vs[1], vs[2]) + len(vs[2], vs[0]);
                        const Vector2d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]);
                        if (perim > 0)
                            size = std::max(
                                size,
                                2.0 * std::abs(u.x() * w.y() - u.y() * w.x()) / perim);
                    }
                    if (size < l) continue;
                    br.far_ends.push_back(x);
                    br.diam = std::max(br.diam, size);
                }
            }
            return br;
        };
        // Framework, restoring (C) (DESIGN.md, decisions; one pass per take and l_k as a guard:
        // Uday 12-13): if a triangle breaks (C) with size >= l_k (breaking()), those triangles get
        // ONE gap cut (below). Not repeated: s stays on the front while breaking simplices remain,
        // and later takes refine again. A split of a link edge also splits the triangle beyond it,
        // which is why a batch's closed stars are disjoint.
        // The derived pass, the path before 12-17 (each breaking triangle split at its centroid,
        // then every edge of them at its midpoint, each edge once), made (C) exact in one pass
        // unless a forbidden face goes through s (PROOF_CHECK_C C8a; only at an end of a touch
        // curve), where each pass halves the diameter at s (C8b). MEASURED 12-13 (runs_12-13/C,
        // FINDINGS.md, the derived pass): one pass always left no simplex breaking (C) with
        // diameter >= l_k. With self contact = no contact the passes cascade where O meets
        // itself: in the scene at delta 1.0, 95 of the 98 passes of rounds 1-3 came from the self
        // clause alone, and the claimed simplices grew from 802 (12-12) to 63742 in 30 rounds.
        {
            const Breaking br = breaking();
            if (mode == TAKE_CHECK) {
                --sd_take;
                return br.size() > 0;
            }
            if (br.size() > 0 && mode == TAKE_NO_SPLIT) {
                --sd_take; // no take: the frames number the takes that ran
                return false;
            }
            if (br.size() > 0) {
                if (tf_on) {
                    std::set<std::vector<size_t>> brk;
                    for (const auto& t3 : br.tris) {
                        std::vector<size_t> t(t3.begin(), t3.end());
                        std::sort(t.begin(), t.end());
                        brk.insert(t);
                    }
                    tf_frame(
                        "0_before",
                        fmt::format(
                            "before restoring (C): {} triangles break (C) (orange: allowed, "
                            "with a forbidden face; dark grey: forbidden for the take at s)",
                            br.tris.size()),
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
                // The gap cut (3D's, and PRECONDITION_C.md, G1 and G2; 12-14, the only path since
                // 12-17, before it env WMTK_GROW_GAP_CUT=1): edges (s, w) of the breaking triangles
                // split at their midpoints, each edge once. Which w: for a triangle with a
                // forbidden edge at s, its two vertices but s; for any other, the vertices of its
                // forbidden simplices off s. Then every edge of a breaking triangle that is not at
                // s, not forbidden and has a forbidden end is split at its midpoint too. A breaking
                // triangle whose forbidden faces lie off s has all their vertices cut away from s,
                // so its pieces at s have no forbidden face and break (C) no more. A breaking
                // triangle with a forbidden edge at s keeps it in every piece at s, wherever its
                // edges are cut; the cut halves that piece, and later takes at s halve it again
                // until its inside disk is below l_k. Each edge is cut at a point of its own, so
                // the triangles sharing it agree.
                // Why the midpoint: the first form cut each edge at min(l_k / 2, |s w| / 2)
                // from w (from s at a forbidden edge at s), which leaves the piece (m, w, x)
                // next to w of a triangle (s, w, x)
                // with AMIPS of order |w x| / (l_k sin(angle at w)), and remeshing leaves it.
                // MEASURED (runs_12-13/gap2d_64_lk0.02, the 64 at l_k 0.02 delta with
                // remeshing, that form): all 64 converge, but the worst AMIPS rose from 19-40
                // to 145-2367 in the double-disk cases, 25 triangles above AMIPS 100 (0 with
                // the derived pass). 3D: AMIPS 5117-19350.
                // Why only toward the forbidden simplices (Uday 12-16, 3D's rule): the cut of
                // every edge also bisects the edges from s to its fellow front vertices,
                // refining the front itself at each halving. MEASURED (3D, mac-mini 12-16):
                // r2_c gap-cut splits 63,434 -> 29,397, 292 s -> 205 s; r10_d_in 44,845 ->
                // 20,792, 249 s -> 121 s.
                // Why the edges off s (Uday 12-15: "Gap cut also bisects x-y"): with the cuts
                // at s alone a breaking triangle (s, x, y) with x forbidden never has (x, y)
                // cut, so its piece (m, x, y) never changes while each take halves (m, x)
                // again. MEASURED (12-15, runs_12-15/fdt/gap, with the then F-distance test):
                // dd_c and dd_c_in stopped in round 2 with two vertices at one double
                // position.
                std::set<size_t> ws;
                for (const auto& t3 : br.tris) {
                    bool at_s = false;
                    for (const size_t w : t3) at_s = at_s || (w != s && forb_e(s, w));
                    ++gap_tris;
                    gap_at_s += at_s;
                    // The vertices of the triangle's forbidden simplices off s.
                    std::set<size_t> wf;
                    if (!at_s) {
                        for (const size_t w : t3) {
                            if (w != s && forb_v(w)) wf.insert(w);
                        }
                        for (int j = 0; j < 3; ++j) {
                            const size_t a = t3[j], b = t3[(j + 1) % 3];
                            if (a != s && b != s && forb_e(a, b)) wf.insert({a, b});
                        }
                    }
                    for (const size_t w : t3) {
                        if (w == s) continue;
                        if (!at_s && !wf.empty() && !wf.count(w)) continue;
                        ws.insert(w);
                    }
                }
                const size_t ws_tris = ws.size();
                // none unless WMTK_GROW_GAP_ALLDIM
                ws.insert(br.far_ends.begin(), br.far_ends.end());
                gap_edges += br.far_ends.size();
                gap_edges_alone += ws.size() - ws_tris;
                size_t cuts_made = 0;
                std::set<std::array<size_t, 2>> opp; // the edges off s with a forbidden end
                for (const auto& t3 : br.tris) {
                    for (int j = 0; j < 3; ++j) {
                        const size_t a = t3[j], b = t3[(j + 1) % 3];
                        if (a == s || b == s || forb_e(a, b)) continue;
                        if (forb_v(a) || forb_v(b)) opp.insert(ekey(a, b));
                    }
                }
                const Rational half(0.5);
                for (const size_t w : ws) {
                    split_mid(s, w, &half);
                    ++cuts_made;
                }
                for (const auto& [a, b] : opp) {
                    if (!try_tuple_from_edge({{a, b}}).has_value()) continue;
                    split_mid(a, b);
                    ++cuts_made;
                    ++gap_opp_cuts;
                }
                ++st.passes;
                st.split_e += cuts_made;
                tf_frame(
                    "1_restoring",
                    fmt::format(
                        "restoring (C), the gap cut on {} triangles breaking (C): {} edge "
                        "splits",
                        br.tris.size(),
                        ws.size()),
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
        const double dk = deltas[size_t(k)], tk = tols[size_t(k)];
        const auto fk = [&](const size_t v) { return dist_k(k, P(v)); };
        if (cuts_rules) { // Task A2: the cut rules at s in place of S2 and S3 (cr_at())
            const size_t n = cr_at(s);
            st.cr_cuts += n;
            cuts_here += n;
            // Each cut keeps (C), as S2's (PROOF_CHECK_C C6: a new simplex at s lies in an old one
            // at s); a cut of Rule F's list of an edge off Cl St(s) does not change St(s).
            const Breaking after = n > 0 && left.size() == 0 ? breaking() : Breaking();
            if (after.size() > 0)
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: the contract broke (C): the cut rules at {} left {} "
                    "simplices breaking (C) with diameter >= l_k (the largest {:.4g} l_k), where "
                    "(C) held up to l_k before the cuts",
                    s,
                    after.size(),
                    after.diam / l);
        } else if (within(s)) {
            // Step 6 S2, as 3D's: the edges (s, x) to an x inside or past the level set are traced.
            // PROVISIONAL (Q1): an x on the level set is not traced, the edge joins unsplit.
            // PROVISIONAL (Q2): s on the level set traces nothing; its trace stops at t = 0, so
            // the fraction test below cuts no edge, and its triangles join by the vertex test.
            // MEASURED 12-17 (the checkpoint 4 settings, the 65 cases; the step's log, since
            // removed): S2 changed only m6, the one case with edges between inside vertices with an
            // interior root (4, claimed whole before S2): 3 rounds instead of 12, worst AMIPS 50.7
            // (96.8), claimed edges with max f above delta + tol not both on the level set 17 -> 3,
            // shortest edge of O 2.86 l_k (0.33 l_k). The roots Q1 and Q2 leave unsplit (exact,
            // ExactBandIntegral2D's min and max distance): (d) 96, all within 1 tol of the level
            // set up to the end; (e) 14, 13 within 1 tol, 1 above 2 tol (m6).
            for (const size_t x : link(s)) {
                if (inO_e(s, x) || !ds_e(s, x) || std::abs(fk(x) - dk) <= tk) continue;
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
            // Step 6 S3, as 3D's (TOpsGrow3d.cpp says the rule and why it
            // ends in one pass): the joining cells are the triangles at s whose every vertex is
            // within, one third edge each. MEASURED 12-17 (S2 on, the 65 cases): 7 change, those
            // with S0's (c) > 0 but m6 (S2 already left it none); 44 splits, all >= l_k from the
            // nearer end; (c) 22 -> 0; (f) not both on the level set 62 -> 26; rounds unchanged;
            // worst AMIPS up in plus_large (5.0 -> 6.8), plus_large_in (4.5 -> 7.2),
            // scene_d0.3_in (11.3 -> 22.8), down in scene_d0.6_in (19.0 -> 6.8), which also gets
            // 4 past front vertices R1 skips (none before).
            {
                std::set<std::array<size_t, 2>> third;
                for (const size_t fid : std::vector<size_t>(get_one_ring_fids_for_vertex(s))) {
                    if (inO_f(fid) || !Ds.f(fid)) continue;
                    const auto vs = oriented_tri_vids(fid);
                    if (!(within(vs[0]) && within(vs[1]) && within(vs[2]))) continue;
                    std::vector<size_t> e;
                    for (const size_t v : vs)
                        if (v != s) e.push_back(v);
                    third.insert({{std::min(e[0], e[1]), std::max(e[0], e[1])}});
                }
                for (const auto& e : third) {
                    const size_t x = e[0], y = e[1];
                    if (inO_e(x, y) || !(fk(x) < dk - tk) || !(fk(y) < dk - tk)) continue;
                    Rational a, b;
                    const bool ra = root_from(k, x, y, a), rb = root_from(k, y, x, b);
                    if (!ra && !rb) continue;
                    const double len = (P(y) - P(x)).norm();
                    const auto bin = [&](const Rational& fr) {
                        const double r = fr.to_double();
                        ++third_bin[near_bin(std::min(r, 1. - r) * len / l)];
                    };
                    if (ra) {
                        const size_t m1 = vert_capacity();
                        split_mid(x, y, &a);
                        bin(a);
                        ++st.third;
                        ++third_n;
                        if (rb && b < Rational(1) - a) {
                            const Rational g = b / (Rational(1) - a);
                            split_mid(y, m1, &g);
                            bin(b);
                            ++st.third;
                            ++third_n;
                        } else if (rb)
                            ++third_same;
                    } else {
                        split_mid(y, x, &b);
                        bin(b);
                        ++st.third;
                        ++third_n;
                    }
                    if (left.size() > 0) continue;
                    const Breaking after = breaking();
                    if (after.size() > 0) {
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: the contract broke (C): the split of third "
                            "edge ({}, {}) at its roots left {} simplices breaking (C) with "
                            "diameter >= l_k (the largest {:.4g} l_k) in the star of {}",
                            x,
                            y,
                            after.size(),
                            after.diam / l,
                            s);
                    }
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
                    if (gd_pure) { // Rule 1 (purity): nothing below a triangle is claimed alone
                        gd_dropped.push_back({std::min(s, x), std::max(s, x)});
                        continue;
                    }
                    cand.push_back({std::min(s, x), std::max(s, x)});
                }
            }
            std::vector<std::vector<size_t>> tris;
            for (const size_t fid : std::vector<size_t>(get_one_ring_fids_for_vertex(s))) {
                if (inO_f(fid) || !Ds.f(fid)) continue;
                const auto vs = oriented_tri_vids(fid);
                if (!il_band_wants(vs, within(vs[0]) && within(vs[1]) && within(vs[2])))
                    continue; // Task IL1: the label of a triangle on the level set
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
        // Task LINKS2D: Rule 2 (links) and the meeting set on the claim (the comment at
        // lk_rule2); C becomes exactly the tested state: the triangles made and their faces not
        // in O. lk_T: the triangles to claim; lk_o: the tested state after.
        std::vector<size_t> lk_T;
        LkState lk_o;
        LkExpect lk_x;
        if (gd_links) {
            for (const auto& t : C)
                if (t.size() == 3) lk_T.push_back(fid_of(t[0], t[1], t[2]));
            if (!lk_T.empty()) {
                lk_operation(s, lk_T, true, self, st, lk_o);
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
                if (lk_check) lk_x = lk_expect(s, lk_T, lk_o);
            }
        }
        // Task GD2D, Rule 2 (ball) at the take, as 3D's rule B at its take
        if (gd_disc && !gd_links) {
            std::vector<size_t> Pt;
            for (const auto& t : C)
                if (t.size() == 3) Pt.push_back(fid_of(t[0], t[1], t[2]));
            if (!Pt.empty()) {
                ++st.gd_take[0];
                const GdLink lk = gd_link(s);
                std::set<GdE> A, D;
                for (const auto& [f, e] : lk.edge) {
                    A.insert(e);
                    if (inO_f(f)) D.insert(e);
                }
                A.insert(lk.cone.begin(), lk.cone.end());
                std::set<GdE> DP = D;
                for (const size_t f : Pt) DP.insert(lk.edge.at(f));
                if (!gd_arc(DP, A)) {
                    ++st.gd_take[1];
                    std::set<size_t> acc;
                    for (const auto& g : gd_pieces(Pt, lk)) {
                        std::set<GdE> DQ = D;
                        for (const size_t f : g) DQ.insert(lk.edge.at(f));
                        if (gd_arc(DQ, A)) {
                            acc.insert(g.begin(), g.end());
                            ++st.gd_take[2];
                        } else
                            ++st.gd_take[3];
                    }
                    // C keeps the accepted triangles, the simplices claimed on their own (an edge
                    // of a tracked curve; none under Rule 1 (purity), which claims triangles only,
                    // so that a curve edge only a refused triangle brought in is not kept alone),
                    // and the faces of those; the rest only a refused triangle brought in.
                    std::set<std::vector<size_t>> top, C2;
                    for (const auto& t : C) {
                        if (t.size() == 3) {
                            if (acc.count(fid_of(t[0], t[1], t[2]))) top.insert(t);
                        } else if (
                            !gd_pure && t.size() == 2 &&
                            feature_dim[size_t(feature_e(t[0], t[1]))] == 1)
                            top.insert(t);
                        else if (
                            !gd_pure && t.size() == 1 && feature_dim[size_t(feature_v(t[0]))] == 0)
                            top.insert(t);
                    }
                    for (const auto& t : C)
                        for (const auto& q : top) {
                            bool sub = true;
                            for (const size_t x : t)
                                sub = sub && std::find(q.begin(), q.end(), x) != q.end();
                            if (sub) {
                                C2.insert(t);
                                break;
                            }
                        }
                    C.swap(C2);
                }
            }
        }
        for (const auto& t : C) {
            const bool inD = t.size() == 1   ? Ds.v(t[0])
                             : t.size() == 2 ? ds_e(t[0], t[1])
                                             : Ds.f(fid_of(t[0], t[1], t[2]));
            if (!inD) ++st.outside_D;
        }
        if (C.empty()) {
            if (lk_check) st.lk_chk += lk_verify(lk_x);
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
        if (lk_check) st.lk_chk += lk_verify(lk_x);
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
    // The claim-first round order (Uday 12-13, "we can try this"; WMTK_GROW_REMESH's R1 and R2
    // run it): every take that can run without restoring (C) runs before any restoring. queue1
    // holds takes without restoring, queue2 vertices that need restoring, each lowest (f_k /
    // delta_k, k, f_k, id) first. A round starts with queue1 = its front. Pop v from queue1: off
    // the front, drop it; a simplex of St(v) breaks (C) with diameter >= l_k, push v to queue2
    // (once per round); else its take (metric cut and claim, unchanged). After every take that
    // changed the mesh, the vertices of O in Cl St(s) go to queue1 (and leave queue2). Only when
    // queue1 is empty, the first vertex of queue2, re-checked: its take without restoring if (C)
    // now holds, else restoring (C) and the take (none if (C) still breaks after the pass); then
    // queue1 is drained again. The round ends when both queues are empty; the takes run one at a
    // time. Why: in the scene at delta 1.0, round 1, take 6
    // (runs_12-13/C_frames/takes5_6_red_green.png), (x, s, w) broke (C) at s = 90 but lay in D(w)
    // for w = 256, which had joined O at take 3 of the same round and so waited for round 2; the
    // restoring pass at s left pieces no take could claim, and the slit grew from them. Claimed
    // first by w, (x, s, w) puts x in Cl St_O(s), and s claims (x, s, y) with no split. Draining
    // queue1 ends: a take queues vertices only after a claim or a split, framework splits come
    // only from queue2 (each vertex once per round), and the metric cut (the contract) is assumed
    // to split finitely; a safety count stops the run if queue1 pops exceed 100 x the vertices in
    // a round.
    // EXPERIMENTAL 12-13 (env WMTK_GROW_REMESH=1), a round of R1 and R2 in the round order (Uday
    // 12-16; see it, after the first drain), then R3, then the exit check. R1: queue1 = the
    // front, drained as the claim-first order drains it (above), a vertex past the level set
    // (f_k > delta_k + tol_k) skipped. R2: each restorable vertex of queue2 once (re-checked;
    // restoring (C) if it still breaks; the take). R3: remeshing of the whole mesh at the old
    // loop's target length l s (TOpsLoop2d.cpp, t_ops_loop()): length splits (R3a), length
    // collapses (R3b), swaps (R3c) and one smoothing pass (R3d), below. Every R3 operation keeps
    // (C) at the front vertices it touches (brk_c, below); the round logs how many front vertices
    // break (C) with a simplex not smaller than l_k after R3. One entry only: R3 changes O's
    // simplices through the engine's operations, which carry the labels (membership in O) but not
    // the band maps.
    const auto env_on = [](const char* name) {
        const char* e = std::getenv(name);
        return e != nullptr && std::string(e) == "1";
    };
    const bool remesh = env_on("WMTK_GROW_REMESH");
    if (remesh && nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_REMESH takes one entry only");
    if (il_on && !remesh) // Task IL1: its give-up step runs after the drain, which only this runs
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_LABEL needs WMTK_GROW_REMESH=1");
    // Task A2 (the comment at cr_at()): the queues that take the stars the cuts change, and Rule
    // F's drain at the end of a pass, are the claim-first order's, which only WMTK_GROW_REMESH
    // runs; thm:cuts-finite needs max_tol > tau, which only the schedule gives in 2D.
    if (cuts_rules && !remesh)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules needs WMTK_GROW_REMESH=1");
    if (cuts_rules && (tsched.empty() || *std::min_element(tsched.begin(), tsched.end()) <= 1.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules needs max_tol > tau: "
            "WMTK_GROW_TOL_SCHEDULE with every multiplier above 1");
    if (cuts_rules)
        logger().info(
            "\t[grow] CUTS switches: WMTK_GROW_CUTS rules, WMTK_GROW_CUTS_FAIR {}; tau {:.6g}, "
            "tau' {:.6g}, max_tol tau x WMTK_GROW_TOL_SCHEDULE ({})",
            cuts_fair ? 1 : 0,
            cr_tau,
            cr_taup,
            fmt::join(tsched, ", "));
    // settle_mark (step 7, Uday 12-16 and 12-17): the growth loop's exit test, as 3D's, with
    // edges only: a front edge is an edge of O in a band with a triangle in no band at it, and
    // the front has no faces. "vertex": every front vertex on the level set or within l_k of the
    // forbidden set. "edge": also every front edge's midpoint. "face": as "edge". "max": every
    // point of every front edge in the tolerance band, exactly (min_distance() and
    // max_distance(); exempt, as under "edge", an edge whose midpoint lies within l_k of the
    // forbidden set). The rest (only edges whose ends lie on the level set, the l_k floor, the
    // splits after R3 with the sizing halved, the failures holding the exit) and what measured it
    // as 3D's.
    const std::string& mark = m_offset_params.settle_mark;
    const int settle_level = mark == "vertex" ? 0
                             : mark == "edge" ? 1
                             : mark == "face" ? 2
                             : mark == "max"  ? 3
                                              : -1;
    if (settle_level < 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: settle_mark is \"vertex\", \"edge\", \"face\" or \"max\" "
            "in the growth loop, not \"{}\"; a growth config must set it (the default, "
            "\"vertex_edge\", is the offset loop's)",
            mark);
    if (settle_level > 0 && !remesh)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: settle_mark \"{}\" needs WMTK_GROW_REMESH (its exit check)",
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
    const auto amips_q = [&](const std::array<size_t, 3>& vs) {
        const std::array<double, 6> T = {
            {P(vs[0]).x(), P(vs[0]).y(), P(vs[1]).x(), P(vs[1]).y(), P(vs[2]).x(), P(vs[2]).y()}};
        const double q = wmtk::AMIPS2D_energy(T);
        if (std::isinf(q) || std::isnan(q) || q < 2 - 1e-3) return MAX_ENERGY;
        return q;
    };
    // s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
    const auto sizing = [&](const size_t a, const size_t b) {
        return 0.5 *
               (m_vertex_attribute[a].m_sizing_scalar + m_vertex_attribute[b].m_sizing_scalar);
    };
    const double fdelta = deltas[0], ftol = tols[0]; // the one entry's
    const auto on_level_set = [&](const size_t v) { return std::abs(dist(v) - fdelta) <= ftol; };
    // The edges of the tracked curves (the envelope check, below), and R3's substructure for O:
    // O's edges in at most one triangle of O (its boundary, the domain wall included, and its
    // one-dimensional parts).
    const auto curve_e = [&](const size_t a, const size_t b) {
        return feature_dim[size_t(feature_e(a, b))] == 1;
    };
    const auto o_edge_e = [&](const size_t a, const size_t b) {
        if (!inO_e(a, b)) return false;
        size_t n = 0;
        for (const size_t f : get_incident_fids_for_edge(a, b)) n += inO_f(f);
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
    // Membership in O by the labels alone (R3 changes simplices; the band maps are read again
    // after it, assign_bands()): a vertex of O whose star holds a simplex off O, as on_front().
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
        // their link condition), the level set (b newly on the front off the level set; Rule V),
        // a new triangle flat. The engine's own refusals are not counted here.
        size_t c_o_alone = 0, c_off_o = 0, c_o_link = 0, c_join = 0, c_rule_v = 0, c_flat = 0;
        // R3c's refusals by the loop's rules (the swap hook counts them): an edge of O's boundary
        // or one-dimensional part; two triangles of different tracked features; of different
        // labels; a new triangle flat.
        size_t s_o = 0, s_feature = 0, s_label = 0, s_flat = 0;
        size_t c_after = 0; // front vertices breaking (C) with diameter >= l_k after R3
        // O's boundary held (R3b): a vertex of O's boundary or one-dimensional part with other
        // than two of their edges; with two not exactly collinear and not both on O's boundary; on
        // O's boundary with the new front edge off the tolerance band. (C) kept: operations
        // refused because a front vertex whose star they changed broke (C) after them and not
        // before: R3a split attempts (the engine's pass tries a refused split again where the mesh
        // changed since), R3b collapses, R3c swaps. c_stale: vertices whose (C) state as R3 kept
        // it (brk_c) disagrees with a fresh reading after R3 (must be 0).
        size_t c_o_branch = 0, c_o_bend = 0, c_band = 0, c_C = 0, s_C = 0, a_C = 0, c_stale = 0;
        // Tracked curve edges, the wall left out, after R3: all of them, and those the held
        // collapse's after-check does not test (no stored tracking, an end off the stored surface,
        // or no tube), per curve.
        size_t env_edges = 0;
        std::map<int, size_t> env_untested;
        // Seconds: R3a, R3b and R3c alone (the (C) readings, the orientation check and the
        // counts after them left out).
        double t_passes = 0;
        // R3d, the smoothing pass: vertices moved, of them on the front, on a tracked curve, a
        // tracked point; frozen (the domain wall, tracked points, front vertices on a curve);
        // refused by the side rule and by (C); slide positions refused by the front edges' band
        // (change G'), the sliding vertices it left in place, the sliding vertices with a front
        // edge outside the band where the pass starts and those of them it left in place; the
        // engine's counts (smooth_vertex_2d()); front vertices off the level set by more than tol
        // before and after; seconds.
        size_t d_moved = 0, d_moved_front = 0, d_moved_curve = 0, d_moved_point = 0, d_wall = 0,
               d_point = 0, d_front_curve = 0, d_side = 0, d_C = 0, d_band = 0, d_band_v = 0,
               d_band_pre = 0, d_band_v_pre = 0, d_accepted = 0, d_pre_inverted = 0, d_envelope = 0,
               d_inverted = 0, d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // The vertices R3d's rounding sweep rounded, and the un-rounded left after it; anchored
        // tracked points R3d gave a move.
        size_t d_rounded = 0, ur_left = 0, d_ball = 0;
    };
    // (C) kept by every R3 operation (Uday 12-13): a front vertex whose star a split, a collapse
    // or a swap changes may break (C) with diameter >= l_k after it only if it did before (a
    // vertex the operation makes did not). Read by the take's own test (TAKE_CHECK, the
    // self-contact clause included) on the mesh as the operation left it, in the engine's
    // after-check (m_t_ops_grow_check, from invariants()), which rolls a refusal back. brk_c holds
    // each vertex's state as R3 has left it so far: an operation changes the closed stars of the
    // vertices of the triangles it made alone (labels included: a collapse merges b's and its
    // edges', the vertices of Lk(a, b) keep theirs), so only those are read again; the end of R3
    // checks every vertex against it. Why: R3 broke (C) where R2 had just restored it, a fixed
    // cycle (runs_12-13/remesh, scene_d0.6_r3, rounds 4-10: R2 restores one vertex, R3b
    // collapses the pieces, the same O every round).
    std::vector<char> brk_c;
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
    size_t* r3_c_refused = nullptr; // the refusal count of the running operation's kind
    const auto breaks_c = [&](const size_t v) {
        TakeStats none;
        std::vector<size_t> none_vs;
        return on_front(v) && take(v, none, TAKE_CHECK, none_vs);
    };
    size_t r3_forb_refused = 0; // the forbidden-face refusals of the round's R3
    const auto r3_begin = [&]() {
        assign_bands();
        brk_c.assign(vert_capacity(), 0);
        for (const Tuple& t : get_vertices()) brk_c[t.vid(*this)] = breaks_c(t.vid(*this)) ? 1 : 0;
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
            std::set<size_t> vs;
            for (const Tuple& t : tris) {
                for (const size_t v : oriented_tri_vids(t)) vs.insert(v);
            }
            std::vector<std::pair<size_t, char>> now;
            for (const size_t v : vs) {
                const char b = breaks_c(v) ? 1 : 0;
                if (b && (v >= brk_c.size() || !brk_c[v])) {
                    ++*r3_c_refused;
                    if (forget) {
                        memo_forget(r3_removed);
                        memo_forget(r3_new);
                    }
                    return false;
                }
                now.push_back({v, b});
            }
            for (const auto& [v, b] : now) {
                if (v >= brk_c.size()) brk_c.resize(v + 1, 0);
                brk_c[v] = b;
            }
            return true;
        };
    };
    // The end of R3: the hook off; the band maps from the labels (the hook's entries for the
    // simplices a refused operation's rollback removed go); brk_c against a fresh reading at
    // every vertex.
    const auto r3_end = [&](RemeshStats& rs) {
        m_t_ops_grow_check = nullptr;
        logger().info(
            "\t[grow] round {} (R3): operations refused for leaving a claimed triangle with a face "
            "its band forbids {}",
            round,
            r3_forb_refused);
        r3_forb_refused = 0;
        assign_bands();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            rs.c_stale += (breaks_c(v) ? 1 : 0) != (v < brk_c.size() ? brk_c[v] : 0);
        }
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
    const auto r3a_split = [&](RemeshStats& rs) {
        m_edge_split_mode = EdgeSplitMode::Optimization;
        r3_c_refused = &rs.a_C;
        const size_t before = get_vertices().size();
        split_all_edges();
        return get_vertices().size() - before;
    };
    // EXPERIMENTAL step 8, fourth try (the contact slide), as 3D's: the failing front vertices of
    // the round's exit check with their targets, and the vertices R3d's contact slide moved.
    std::map<size_t, Vector2d> contact_to;
    // The loop's rules for a collapse a -> b on O (2, o_rules_sub(), o_rules_link()) and on the
    // level set (3, o_rules_front()), which the collapse hooks ask inside the engine's collapse;
    // each refusal counted in rs.
    const auto o_rules_sub = [&](const size_t a, const size_t b, RemeshStats& rs) {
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
                        !contact_to.count(a) && (!on_level_set(a) || !on_level_set(c));
                    if (contact_e ? bx->max_distance({{P(b), P(c)}}) > fdelta + ftol
                                  : !(bx->min_distance({{P(b), P(c)}}) >= fdelta - ftol &&
                                      bx->max_distance({{P(b), P(c)}}) <= fdelta + ftol)) {
                        ++rs.c_band;
                        return false;
                    }
                    if (contact_e) ++collapse_contact_n;
                }
            }
        }
        return true;
    };
    const auto o_rules_link = [&](const size_t a, const size_t b, RemeshStats& rs) {
        if (!sub_link_ok(a, b, o_edge_e)) {
            ++rs.c_o_link;
            return false;
        }
        return true;
    };
    const auto o_rules_front = [&](const size_t a, const size_t b, RemeshStats& rs) {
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
        if (b_front_after && !front_lbl(b) && !on_level_set(b)) {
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
            const double gap_b = std::abs(dist(b) - fdelta);
            const auto nearer = [&](const size_t v) {
                return on_level_set(v) || std::abs(dist(v) - fdelta) < gap_b;
            };
            bool sinks = front_lbl(a) && nearer(a);
            for (const size_t c : opp) {
                sinks = sinks || (front_lbl(c) && nearer(c) && !front_after_c(c));
            }
            if (sinks) {
                ++rs.c_rule_v;
                return false;
            }
        }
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
    bool swap_hook_refused = false;
    struct HookReset
    {
        TopoOffsetTriMesh& m;
        ~HookReset()
        {
            m.m_t_ops_grow_collapse_vertex = nullptr;
            m.m_t_ops_grow_collapse_last = nullptr;
            m.m_t_ops_grow_swap_hook = nullptr;
        }
    } hook_reset{*this};
    // The rules above run inside the engine's collapse, through its application hooks
    // (m_t_ops_grow_collapse_vertex: the first of the component's rules in collapse_edge_before(),
    // after the base's; it starts with the test for a new triangle flat, amips_q() >= MAX_ENERGY,
    // which the engine's AMIPS rule admits where a is un-rounded; m_t_ops_grow_collapse_last: O's
    // link condition, last in collapse_edge_before()), counting into hook_rs. The vertex hook also
    // sets the collapse's label writes (r3_fixup, collapse_fixup()), which 2D's operations do not
    // carry, from a and b. The hooks keep state and the engine screens with dry runs only in its
    // parallel passes: the loop runs at num_threads 0 only (thrown where it starts). Each rule only
    // reads the mesh, so where it runs decides only which guard counts a refusal. As 3D's.
    // MEASURED: outputs byte-identical to the same rules ahead of the engine's call in all 65.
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
        hook_refused = !(o_rules_sub(a, b, *hook_rs) && o_rules_front(a, b, *hook_rs));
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
        hook_refused = !o_rules_link(a, b, *hook_rs);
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
        r3_c_refused = &rs.c_C;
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
        swap_hook_refused = true;
        if (o_edge_e(v1, v2)) {
            ++swap_hook_rs->s_o;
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
        r3_c_refused = &rs.s_C;
        const OpRules saved_rules = m_op_rules;
        m_op_rules = OpRules::TriWild;
        rs.swaps = swap_all_edges();
        m_op_rules = saved_rules;
        swap_hook_rs = nullptr;
        r3_fixup = nullptr;
    };
    // The quality step (Uday 12-14; TERMINATION_QUALITY_PROPOSAL_12-14.md, section 5, option
    // (a)), as 3D's (step 10; TOpsGrow3d.cpp, r3q_ops(), which says why the collapse and the swap
    // first and what measured it there), once per round after R3b: each triangle with AMIPS above
    // stop_energy, worst first, if it still exists, is removed by R3b's collapse of one of its
    // edges (shortest first, both directions: the engine's single collapse under R3b's rules and
    // hooks), else by R3c's swap of one of its edges (longest first, an edge with two triangles:
    // the engine's single swap under R3c's rules and hook), else gets its longest edge split at
    // the midpoint through R3a's split path (EdgeSplitMode::Midpoint, the split hooks, the (C)
    // after-check). No quality bound follows: a refused split says nothing about the triangle's
    // shape or size. 3D also swaps faces (2-3); a 2D swap has edges only. The stored quality,
    // which the engine's AMIPS rules read, refreshed first (the operations keep it after that).
    // MEASURED (the 65 cases, step 10, on step 10's other rules; before it the step split only):
    // rounds the same (75), 4 outputs changed, worst AMIPS lower in 1 (dd_c 74.4 -> 62.3).
    // Why the step stays (Uday 12-17), measured again at step 10 (side by side, without it):
    // see TOpsGrow3d.cpp, r3q_ops().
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
        std::sort(bad.begin(), bad.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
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
        for (const auto& [q, t3] : bad) {
            if (!alive_tri(t3)) continue;
            std::vector<std::pair<double, std::array<size_t, 2>>> es;
            for (int j = 0; j < 3; ++j) {
                const size_t x = t3[size_t(j)], y = t3[size_t((j + 1) % 3)];
                es.push_back({(P(x) - P(y)).squaredNorm(), {{x, y}}});
            }
            std::sort(es.begin(), es.end());
            bool done = false;
            for (const auto& [l2, e] : es) {
                for (int dir = 0; dir < 2 && !done; ++dir) {
                    const size_t a = e[size_t(dir)], b = e[size_t(1 - dir)];
                    if (!valid_v(a) || !valid_v(b) || !try_tuple_from_edge({{a, b}}).has_value())
                        break;
                    done = try_collapse(a, b);
                }
                if (done) break;
            }
            if (done) {
                ++n_col;
                continue;
            }
            for (auto it = es.rbegin(); it != es.rend() && !done; ++it) {
                const size_t a = it->second[0], b = it->second[1];
                if (!valid_v(a) || !valid_v(b) || !try_tuple_from_edge({{a, b}}).has_value())
                    continue;
                if (get_incident_fids_for_edge(a, b).size() != 2) continue;
                done = try_swap(a, b);
            }
            if (done) {
                ++n_swap;
                continue;
            }
            if (!alive_tri(t3)) continue;
            const auto [a, b] = es.back().second;
            m_edge_split_mode = EdgeSplitMode::Midpoint;
            r3_c_refused = &q_C;
            const size_t c0 = q_C;
            const Tuple e = edge_tuple(a, b);
            reserve_free_slots(cell_slot_bound(e), 1);
            std::vector<Tuple> made;
            if (split_edge(e, made)) {
                ++n_split;
            } else {
                ++(q_C > c0 ? n_split_C : n_split_other);
                ++n_none;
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
    //  - the domain wall frozen, and a tracked point with no anchor or on the front (below); a
    //    vertex of a tracked curve moves by the engine's held move, inside its tube (the per-tag
    //    tubes, eps), as in the old loop;
    //  - a front vertex frozen on a curve; off the level set by more than tol (stopped by a
    //    forbidden region or by l_k) it moves as a vertex of O does (below; step 10, as 3D's);
    //    else it slides on the level set (smooth_front_on_level_set()), (C) asked on each of
    //    the slide's tries (m_t_ops_grow_slide_tries). Invariant (change G', Uday 12-13): a slide
    //    takes no front edge at the vertex further outside the trace's tolerance band
    //    [delta - tol, delta + tol] than it was before the slide, on either side. For each
    //    front edge at the vertex (O's edges at it in at most one triangle of O, o_edge_e()),
    //    g_min and g_max the least and greatest f on all of the edge (min_distance() and
    //    max_distance(), the test R3b reads for the front edge a collapse makes), a position
    //    is accepted iff after the move g_min >= min(delta - tol, g_min before) and g_max <=
    //    max(delta + tol, g_max before) (m_t_ops_grow_front_ok). A front edge inside the band
    //    stays inside; one outside it (a take's) gets no further out. The side rule's form
    //    below, no new constant. Smoothing changes no topology, so the front edges at the
    //    vertex are the same before and after the move. MEASURED (runs_12-13/remesh4_64, with
    //    no rule): square_small_in's front vertex v268 slid 35 delta along the level set, past
    //    where the level set turns, and its front edge (v268, v278) became a chord whose
    //    middle lay at 23 delta; the largest f / delta along a front edge rose from at most
    //    1.06 to 4.6-23 in the small shapes (square_small_in, plus_small, triangle_small_in,
    //    circle_small_in). With the band test alone, every front edge at the vertex inside
    //    the band after the move (change G, runs_12-13/remesh5_64): square_small_in 1.010, but
    //    a sliding vertex with a front edge a take had left outside the band could not move
    //    (1256 of the 1324 sliding vertices it left in place), and the scene's worst AMIPS,
    //    median over its 16 runs, rose 6.52 -> 11.7 (runs_12-13/remesh5). With G'
    //    (runs_12-13/remesh6): that median is 6.52 again, 173 sliding vertices left in place
    //    (G 499); on the 64 at l_k 0.02 delta (runs_12-13/remesh6_64_lk0.02) the median is 7.66
    //    (G 9.51), cases above 10 26 (G 31), the largest f / delta along a front edge 1.370 (G
    //    1.388), 729 sliding vertices left in place (G 1767);
    //  - a vertex of O off the front, or a front vertex off the level set, may not end with f
    //    above max(delta + tol, f where it started) (the old loop's t_ops_side_excess() rule;
    //    side[v] 1). A vertex off O has no such rule (Uday 12-17; as 3D's, which says what
    //    measured it);
    //  - every move refused if a triangle inverts, by the engine's quality veto, or if a front
    //    vertex whose star it changed newly breaks (C) (invariants(), m_t_ops_grow_check, as for
    //    the splits, collapses and swaps); a move off the tracked curves whose full step (C)
    //    refuses tries shorter steps (m_t_ops_grow_smooth_tries). As 3D's (step 10).
    // Its moves are not changes for convergence (the exit check reads none of R3's changes).
    // R3 reads the engine's stored state: a vertex's feature dimension is 2 minus its stored
    // order (TriOptimizerMesh::substructure_order_of_vertex(); 3D's 3 minus), and the wall is the
    // box rule's sides (on_bbox_faces; smooth_before() refuses those vertices too). As 3D's.
    const auto feature_dim_v = [&](const size_t v) {
        return 2 - int(substructure_order_of_vertex(v));
    };
    // Whether v has a feature point anchor, the engine's ball (feature_point_ball_contains()). An
    // anchored tracked point (stored order 2) off the wall and off the front moves as any vertex
    // of its side: the engine's smoother holds it inside its anchor's ball
    // (smoothing_position_is_allowed()). A tracked point with no anchor has no ball and stays
    // frozen. As 3D's. MEASURED (against the freeze): 475 anchored tracked points given a move
    // (summed over the rounds), 11 moved, every anchor keeping a vertex within its radius
    // (feature_retention()); 6 outputs changed (dd_regions_contact, m6, plain_point, point,
    // region, two_points), none in its rounds or its final worst AMIPS.
    const auto anchored_v = [&](const size_t v) {
        return m_track_feature_points &&
               m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT;
    };
    // The forbidden set of each band as a spatial tree (exit_front(), and the front rule's F zone
    // in R3d, EXPERIMENTAL step 8, sixth try); forb counts its simplices. As 3D's.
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
    // EXPERIMENTAL step 8, seventh try: the fallback halves at a failing vertex whose slide was
    // refused at every try, whatever the reason, or that is frozen (a tracked point or the
    // domain wall); not at one that took a shorter try, one R3 removed, or one never offered.
    std::set<size_t> contact_halve;
    // Log only: each vertex the contact slide moved, its distance to the forbidden set where R3d
    // ends (a tree over the positions then), and whether it took the target itself.
    std::map<size_t, std::pair<double, bool>> slid_end;
    // Log only: vert_capacity() where the last R3 started and ended (new vertices since).
    size_t cap_r3s = 0, cap_r3e = 0;
    const auto r3d_smooth = [&](RemeshStats& rs) {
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
                if (!(bx->min_distance({{q, P(u)}}) >= fdelta - ftol &&
                      bx->max_distance({{q, P(u)}}) <= fdelta + ftol))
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
            if (wall) {
                ++rs.d_wall;
            } else if (fd == 0 && !(anchored_v(v) && !on_front(v))) {
                ++rs.d_point;
            } else if (on_front(v)) {
                if (contact_to.count(v)) {
                    // EXPERIMENTAL step 8, fourth try, as 3D's (smooth_front_to_forbidden()); since
                    // the seventh, one on a tracked curve too, by the held move.
                    role[v] = 3;
                    side[v] = 1;
                } else if (fd == 1) {
                    ++rs.d_front_curve;
                } else if (!on_level_set(v)) {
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
            const double f = bx->distance(p);
            const bool ok = f <= std::max(fdelta + ftol, f0[v]);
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
            return std::max(0., std::sqrt(t->squared_dist(p)) - l_term);
        };
        m_t_ops_grow_front_ok = [&](const size_t v, const Vector2d& x, const Vector2d& q) {
            const double of0 = out_F(v, x), of1 = out_F(v, q);
            for (const size_t u : link(v)) {
                if (!o_edge_e(v, u)) continue;
                const double lo0 = bx->min_distance({{x, P(u)}}),
                             hi0 = bx->max_distance({{x, P(u)}});
                const double lo1 = bx->min_distance({{q, P(u)}}),
                             hi1 = bx->max_distance({{q, P(u)}});
                const double ol0 = std::max({0., fdelta - ftol - lo0, hi0 - fdelta - ftol});
                const double ol1 = std::max({0., fdelta - ftol - lo1, hi1 - fdelta - ftol});
                bool ok;
                if (of1 < ol1) {
                    ++fz_n;
                    ok = of1 <= std::min(ol0, of0);
                    fz_ok += ok;
                } else {
                    ok = lo1 >= std::min(fdelta - ftol, lo0) && hi1 <= std::max(fdelta + ftol, hi0);
                }
                if (ok) continue;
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
        m_grow_contact_why = {};
        m_t_ops_grow_contact_target = [&](const size_t v) { return contact_to.at(v); };
        std::map<size_t, int> refused_why;
        m_t_ops_grow_contact_refused = [&](const size_t v, const int mask) {
            refused_why[v] = mask;
        };
        r3_moves = true;
        smooth_all_vertices(1);
        r3_moves = false;
        // EXPERIMENTAL step 8, tenth try: the contact slide offered again in the same R3d, after
        // the pass's other moves, as the engine's smoothing iterates, to each vertex v whose last
        // move took it closer to its target t by at least the shortest try's share and that is
        // still farther than l_k / 2 from t and farther than l_k from the forbidden set (the tree
        // where the pass started), until no vertex is offered. A move's rules are unchanged, and
        // so is the fallback (a vertex the pass moved is not halved). The offers end: t is fixed
        // for the pass (the exit check's, within l_k / 2 of the forbidden set there) and only v's
        // own slide moves v between offers; an offer either stops v or has moved it closer to t
        // by the factor 1 - 2^-K at least (K the slide's tries: a free try x + 2^-k (t - x), k <
        // K, shrinks |x - t| by 1 - 2^-k; a held vertex's try is projected onto its curve or
        // surface, so the factor is asked of it), so v is offered at most log(|x0 - t| /
        // (l_k / 2)) / -log(1 - 2^-K) + 1 times, and every offer but the last moves some vertex.
        // The bound needs the test at l_k / 2 from t: the tree alone is built after R3a-c, which
        // can move the forbidden set away from t. MEASURED (s8v8, without the offers):
        // r10_sphere_convex_c_in took 30 rounds (c10: 3); its failing vertices in rounds 15-29 lay
        // within [1, 2) l_k of F, nearly all slid at a shorter try, and from round 19 on none was
        // refused at every try. one_edge took 27 rounds: one vertex took a shorter try in rounds
        // 4-7, 10-15 and 19-22, each run ending only when every try was refused.
        size_t again_offers = 0, again_n = 0, again_moved = 0, again_near = 0;
        {
            const double keep =
                1. - std::ldexp(1., -std::max(1, m_params.project_line_search_steps));
            const auto again_ok = [&](const size_t v, const Vector2d& from) {
                const Vector2d& t = contact_to.at(v);
                const double d1 = (P(v) - t).norm();
                return d1 <= keep * (from - t).norm() && d1 > 0.5 * l_term && out_F(v, P(v)) > 0;
            };
            std::vector<size_t> set;
            for (const auto& [v, tg] : contact_to) {
                if (v < nv && role[v] == 3 && tuple_from_vertex(v).is_valid(*this) &&
                    again_ok(v, was[v]))
                    set.push_back(v);
            }
            const std::vector<char> role0 = role;
            const auto why0 = m_grow_contact_why; // the log's first-try reasons: the first offer
            std::set<size_t> offered;
            while (!set.empty()) {
                std::fill(role.begin(), role.end(), char(0));
                std::vector<Vector2d> at;
                for (const size_t v : set) {
                    role[v] = 3;
                    at.push_back(P(v));
                }
                ++again_offers;
                again_n += set.size();
                offered.insert(set.begin(), set.end());
                r3_moves = true;
                smooth_all_vertices(1);
                r3_moves = false;
                std::vector<size_t> next;
                for (size_t i = 0; i < set.size(); ++i) {
                    const size_t v = set[i];
                    if (!tuple_from_vertex(v).is_valid(*this) || P(v) == at[i]) continue;
                    ++again_moved;
                    if (again_ok(v, at[i])) next.push_back(v);
                }
                set.swap(next);
            }
            role = role0;
            m_grow_contact_why = why0;
            for (const size_t v : offered) {
                if (tuple_from_vertex(v).is_valid(*this)) again_near += out_F(v, P(v)) == 0;
            }
            logger().info(
                "\t[grow] round {} (R3d) contact slide offered again: offers {}, vertices offered "
                "{} (distinct {}), moves taken {}, of the offered within l_k of the forbidden set "
                "where the pass ends {}",
                round,
                again_offers,
                again_n,
                offered.size(),
                again_moved,
                again_near);
        }
        m_t_ops_grow_contact_target = nullptr;
        m_t_ops_grow_contact_refused = nullptr;
        m_t_ops_grow_smooth_tries = false;
        m_t_ops_grow_slide_tries = false;
        // EXPERIMENTAL step 8, fourth try, log, as 3D's.
        {
            contact_halve.clear();
            size_t at_t = 0, shorter = 0, refused = 0, over = 0, gone = 0, off = 0, frozen = 0;
            // Refused at every try: for quality alone, for inversion alone, otherwise.
            size_t r_quality = 0, r_inverted = 0, r_other = 0;
            // Log only: refused at every try, by a reason met at some try (bits as the mask's),
            // with no reason reported, and for inversion and quality alone.
            std::array<size_t, 5> r_bit{};
            size_t r_none = 0, r_inv_q = 0;
            // Tracked vertices (on a tracked curve or surface) given the slide, moved, refused.
            const auto tracked = [&](const size_t v) { return size_t(feature_dim_v(v) == 1); };
            size_t t_given = 0, t_moved = 0, t_refused = 0;
            slid_end.clear();
            std::vector<double> qs;
            for (const auto& [v, tg] : contact_to) {
                if (v >= nv || !tuple_from_vertex(v).is_valid(*this)) {
                    ++gone;
                    continue;
                }
                if (role[v] != 3) {
                    if (on_front(v)) contact_halve.insert(v);
                    (on_front(v) ? frozen : off) += 1;
                    continue;
                }
                t_given += tracked(v);
                if (P(v) == was[v]) {
                    ++refused;
                    const auto it = refused_why.find(v);
                    const int mask = it == refused_why.end() ? -1 : it->second;
                    contact_halve.insert(v);
                    t_refused += tracked(v);
                    (mask == 2 ? r_quality : mask == 1 ? r_inverted : r_other) += 1;
                    for (size_t b = 0; b < 5; ++b) r_bit[b] += mask >= 0 && (mask >> b) & 1;
                    r_none += mask < 0;
                    r_inv_q += mask == 3;
                    continue;
                }
                const bool hit = (P(v) - tg).norm() <= 0.25 * (tg - was[v]).norm();
                (hit ? at_t : shorter) += 1;
                t_moved += tracked(v);
                slid_end[v] = {0., hit};
                double q = 0;
                for (const size_t fid : get_one_ring_fids_for_vertex(v))
                    q = std::max(q, amips_q(oriented_tri_vids(fid)));
                qs.push_back(q);
                over += q > m_params.stop_energy;
            }
            // Log only: of the moves to the target, those farther than l_k from the forbidden
            // set where R3d ends, and of them those within l_k by the tree where it started (the
            // forbidden set moved by the pass's later moves).
            size_t far_end = 0, far_moved = 0, forb_end = 0;
            {
                const auto tree_end = forbidden_trees(all_edges(), forb_end);
                for (auto& [v, de] : slid_end) {
                    const size_t k = size_t(std::max(0, band_v(v)));
                    const double inf = std::numeric_limits<double>::infinity();
                    de.first = tree_end[k] ? std::sqrt(tree_end[k]->squared_dist(P(v))) : inf;
                    if (!de.second || de.first <= l_term) continue;
                    ++far_end;
                    far_moved += ftree[k] && std::sqrt(ftree[k]->squared_dist(P(v))) <= l_term;
                }
            }
            std::sort(qs.begin(), qs.end());
            logger().info(
                "\t[grow] round {} (R3d) contact slide: failing front vertices {} (removed by R3 "
                "{}, off the front {}, "
                "frozen {}), given the "
                "slide {}; taken at t {}, at a shorter try {}, refused at every try {} (for "
                "quality alone {}, inversion alone {}, "
                "otherwise {}; a reason at some try: inverted {}, quality {}, position {}, front "
                "rule {}, (C) {}; none reported {}; inversion and quality alone {}); the first "
                "try "
                "refused: inverted {}, quality {}, position {}, front rule {}, (C) {}; the worst "
                "AMIPS of a moved vertex's triangles: median {:.4g}, max {:.4g}, above "
                "stop_energy {}; the front rule's F zone decided {}, accepted {}; tracked vertices "
                "given the slide "
                "{}, moved {}, refused at every try (halved) {}; moves to the target farther than "
                "l_k from the forbidden set where R3d ends {}, of them within l_k where it "
                "started {}",
                round,
                contact_to.size(),
                gone,
                off,
                frozen,
                at_t + shorter + refused,
                at_t,
                shorter,
                refused,
                r_quality,
                r_inverted,
                r_other,
                r_bit[0],
                r_bit[1],
                r_bit[2],
                r_bit[3],
                r_bit[4],
                r_none,
                r_inv_q,
                m_grow_contact_why[0],
                m_grow_contact_why[1],
                m_grow_contact_why[2],
                m_grow_contact_why[3],
                m_grow_contact_why[4],
                qs.empty() ? 0. : qs[qs.size() / 2],
                qs.empty() ? 0. : qs.back(),
                over,
                fz_n,
                fz_ok,
                t_given,
                t_moved,
                t_refused,
                far_end,
                far_moved);
        }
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
            "\t[grow] round {} (WMTK_GROW_REMESH, R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve {}, tracked points {}; frozen: "
            "the domain wall {}, tracked points {}, front vertices on a curve {}; refused: the "
            "side of the level set {}, a "
            "front vertex newly breaking (C) {}, a front edge further outside delta +- tol than "
            "before the slide (change G') {} positions (of them AMIPS moves of front vertices off "
            "the level set {}), the sliding vertices it left in place {} (of them with a front "
            "edge outside delta +- tol where the pass started {}; such sliding vertices {}); the "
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
    // Front vertices breaking (C) with diameter >= l_k (the take's own test, TAKE_CHECK).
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
    // EXPERIMENTAL 12-15 night, measurement only: the edges R3a would split (split_edge_is_due())
    // after each R3 step, to see which step leaves the edges the next round splits again.
    const auto n_long = [&]() {
        size_t n = 0;
        for (const auto& [a, b] : all_edges()) n += split_edge_is_due(edge_tuple(a, b));
        return n;
    };
    // EXPERIMENTAL 12-15 night, measurement only: the area of O (labels I and O, in doubles) after
    // each
    // R3 step, to see which step moves the front. MEASURED (runs_12-15/ctl/dd_d, end-of-round
    // meshes): the area of O falls every round from round 2 (2.530994 -> 2.530712 by round 6)
    // while each round's takes claim 1 to 26 simplices, none outside the last round's O.
    const auto area_O = [&]() {
        double sum = 0.;
        for (const Tuple& t : get_faces()) {
            const size_t f = t.fid(*this);
            if (!inO_f(f)) continue;
            const auto vs = oriented_tri_vids(f);
            const Vector2d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]);
            sum += 0.5 * std::abs(u[0] * w[1] - u[1] * w[0]);
        }
        return sum;
    };
    // settle_mark above "vertex" (see the level's parse): the exit check's test of the front
    // edges, and the splits of those that fail. As 3D's exit_front(), with edges only.
    struct ExitFront
    {
        size_t edges = 0, verts = 0; // front simplices tested
        size_t e_fail = 0, v_fail = 0; // failing (edges: not exempt)
        size_t e_small = 0; // failing, exempt by the size floor
        size_t v_small = 0; // vertices failing, exempt by the size floor (every edge < l_k)
        size_t v_self = 0; // vertices failing, skipped: no forbidden simplex in Cl St(v)
        size_t v_kept = 0; // failing after R3, not halved: not in the fallback's set
        // Log only: failing vertices the last R3d's contact slide moved; of them those that
        // took the target, and those within l_k of the forbidden set where that R3d ended.
        size_t v_again = 0, v_again_t = 0, v_again_near = 0;
        // Log only: failing vertices made by the last R3 (its splits), and made after it.
        size_t v_new_r3 = 0, v_new_after = 0;
        // Log only: the failing vertices past the level set, and by distance to the forbidden set
        // in l_k: no forbidden set, [1, 2), [2, 4), [4, 8), [8, 16), >= 16; the forbidden
        // simplices.
        size_t halved = 0; // vertices whose sizing scalar was halved
        size_t v_past = 0, forb = 0, e_past = 0; // e_past: failing edges, midpoint past
        std::array<size_t, 6> v_bin{};
        std::vector<Vector2d> pts; // log only: the failing midpoints and centroids
        double dev = 0; // log only: their largest |f - delta| / tol
    };
    const auto exit_front = [&](const bool split) {
        ExitFront x;
        if (!split) contact_to.clear();
        const auto edges = all_edges();
        const std::vector<std::shared_ptr<SimplicialComplexBVH>> fbvh =
            forbidden_trees(edges, x.forb);
        // Whether v lies on the level set of band k (Uday 12-17: only the edges whose ends both
        // do are tested).
        const auto on_level = [&](const int k, const size_t v) {
            return std::abs(dist_k(k, P(v)) - deltas[size_t(k)]) <= tols[size_t(k)];
        };
        const auto near_forbidden = [&](const int k, const Vector2d& q) {
            return fbvh[size_t(k)] && fbvh[size_t(k)]->squared_dist(q) <= l_term * l_term;
        };
        const auto passes = [&](const int k, const Vector2d& q) {
            if (std::abs(dist_k(k, q) - deltas[size_t(k)]) <= tols[size_t(k)]) return true;
            return near_forbidden(k, q);
        };
        // "max": all of edge ab in the tolerance band (one entry: nb == 1 under WMTK_GROW_REMESH);
        // its rise side at max_tol (Task A2, U8: WMTK_GROW_TOL_SCHEDULE; tol when unset).
        const auto in_band = [&](const size_t a, const size_t b) {
            return bx->min_distance({{P(a), P(b)}}) >= fdelta - ftol &&
                   bx->max_distance({{P(a), P(b)}}) <= fdelta + max_tol;
        };
        std::vector<std::array<size_t, 2>> fail_e;
        for (const auto& [a, b] : edges) {
            if (settle_level < 1) break;
            const int k = band_e(a, b);
            if (k < 0) continue;
            bool front = false;
            for (const size_t f : get_incident_fids_for_edge(a, b)) front = front || band_f(f) < 0;
            if (!front) continue;
            ++x.edges;
            if (!(on_level(k, a) && on_level(k, b))) continue;
            const Vector2d m = 0.5 * (P(a) + P(b));
            if (settle_level < 3 ? passes(k, m) : in_band(a, b) || near_forbidden(k, m)) continue;
            if ((P(a) - P(b)).norm() < l_term)
                ++x.e_small;
            else {
                fail_e.push_back({{a, b}});
                x.e_past += dist_k(k, 0.5 * (P(a) + P(b))) > deltas[size_t(k)] + tols[size_t(k)];
            }
        }
        // EXPERIMENTAL step 8, third try (Uday's 12-16 test at the vertices, at every level): a
        // front vertex v of band k fails iff f_k(v) < delta_k - tol_k (inside the level set), v
        // lies farther than l_k from the forbidden set (none: farther), and some edge at v is at
        // least l_k long (below that v is exempt, the size floor, as the edges' e_small). A vertex
        // past the level set is counted only. A failing vertex holds the exit; after R3 the
        // sizing is halved at it and at the vertices of its triangles in no band (below).
        // A simplex of Cl St(v) forbidden to band k (allowed_*_k() false).
        const auto star_forbidden = [&](const size_t v, const int k) {
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                if (!allowed_face_k(k, fid)) return true;
                const auto vs = oriented_tri_vids(fid);
                for (size_t i = 0; i < 3; ++i) {
                    if (!allowed_vertex_k(k, vs[i]) || !allowed_edge_k(k, vs[i], vs[(i + 1) % 3]))
                        return true;
                }
            }
            return false;
        };
        std::vector<size_t> fail_v;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            ++x.verts;
            const int k = band_v(v);
            if (passes(k, P(v))) continue;
            if (dist_k(k, P(v)) > deltas[size_t(k)] + tols[size_t(k)]) {
                ++x.v_past;
                continue;
            }
            // The size floor reads the edges at v that the halving below shortens: those of
            // v's triangles in no band, and v's edges in no band (PROVISIONAL, 12-17: with every
            // edge at v, an edge into O, whose far end is never halved, kept v failing; MEASURED,
            // two_points 19 rounds, the gap refined far below l_k).
            bool all_short = true; // not `small`: <windows.h> defines it as char
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                if (band_f(fid) >= 0) continue;
                for (const size_t u : oriented_tri_vids(fid))
                    all_short = all_short && (u == v || (P(u) - P(v)).norm() < l_term);
            }
            for (const size_t u : link(v))
                all_short = all_short && (band_e(v, u) >= 0 || (P(u) - P(v)).norm() < l_term);
            if (all_short) {
                ++x.v_small;
                continue;
            }
            // EXPERIMENTAL step 8, fourth try, as 3D's: only a front vertex with a forbidden
            // simplex in Cl St(v) is tested; the closest point q of the forbidden set gives its
            // target.
            if (!star_forbidden(v, k) || !fbvh[size_t(k)]) {
                ++x.v_self;
                continue;
            }
            fail_v.push_back(v);
            const Vector2d q = fbvh[size_t(k)]->nearest_point(P(v)).head<2>();
            const double d = (P(v) - q).norm() / l_term;
            ++x.v_bin[d < 2 ? 1 : d < 4 ? 2 : d < 8 ? 3 : d < 16 ? 4 : 5];
            if (!split) contact_to[v] = q + (P(v) - q) * (0.5 / d);
            x.v_new_r3 += cap_r3s <= v && v < cap_r3e;
            x.v_new_after += cap_r3e > 0 && v >= cap_r3e;
            if (const auto it = slid_end.find(v); it != slid_end.end()) {
                ++x.v_again;
                x.v_again_t += it->second.second;
                x.v_again_near += it->second.first <= l_term;
            }
        }
        x.e_fail = fail_e.size();
        x.v_fail = fail_v.size();
        for (const auto& [a, b] : fail_e) x.pts.push_back(0.5 * (P(a) + P(b)));
        for (const Vector2d& q : x.pts)
            x.dev = std::max(x.dev, std::abs(dist_k(0, q) - deltas[0]) / tols[0]);
        if (split) {
            std::set<size_t> vs;
            for (const auto& [a, b] : fail_e) vs.insert({a, b});
            for (const size_t v : fail_v) {
                // EXPERIMENTAL step 8, fifth try: the halving is the fallback, as 3D's.
                if (!contact_halve.count(v)) {
                    ++x.v_kept;
                    continue;
                }
                vs.insert(v);
                for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
                    if (band_f(fid) >= 0) continue;
                    for (const size_t u : oriented_tri_vids(fid)) vs.insert(u);
                }
                for (const size_t u : link(v)) {
                    if (band_e(v, u) < 0) vs.insert(u);
                }
            }
            for (const size_t v : vs) m_vertex_attribute[v].m_sizing_scalar *= 0.5;
            x.halved = vs.size();
            for (const auto& [a, b] : fail_e) split_mid(a, b);
        }
        return x;
    };
    // Log only (settle_mark above "vertex"): the vertices the last after-R3 splits made.
    std::vector<size_t> xw;
    std::vector<Vector2d> xf_prev; // log only: the last after-R3 failing points
    const auto remesh_r3 = [&](RemeshStats& rs) {
        r3_begin();
        const double t0 = elapsed();
        const size_t lg0 = n_long();
        const double ar0 = area_O();
        rs.splits = r3a_split(rs);
        const size_t lg_a = n_long();
        const double ar_a = area_O();
        // The stored quality the engine's AMIPS rule reads, fresh (r3b_collapse()).
        for (const Tuple& f : get_faces()) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
        r3b_collapse(rs);
        const size_t lg_b = n_long();
        const double ar_b = area_O();
        r3q_ops();
        const size_t lg_q = n_long();
        const double ar_q = area_O();
        r3c_swap(rs);
        const size_t lg_c = n_long();
        const double ar_c = area_O();
        rs.t_passes += elapsed() - t0;
        r3d_smooth(rs);
        wmtk::logger().info(
            "\t[grow] round {} (R3 long edges, >= 4/3 l s): before R3 {}, after R3a {}, R3b {}, "
            "the quality step {}, R3c {}, R3d {}",
            round,
            lg0,
            lg_a,
            lg_b,
            lg_q,
            lg_c,
            n_long());
        wmtk::logger().info(
            "\t[grow] round {} (R3 area of O and I): before R3 {:.9f}, after R3a {:.9f}, R3b "
            "{:.9f}, "
            "the quality step {:.9f}, R3c {:.9f}, R3d {:.9f}",
            round,
            ar0,
            ar_a,
            ar_b,
            ar_q,
            ar_c,
            area_O());
        r3_end(rs);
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
    if (remesh) {
        double smin = std::numeric_limits<double>::infinity(), smax = 0;
        for (const Tuple& t : get_vertices()) {
            smin = std::min(smin, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
            smax = std::max(smax, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
        }
        logger().info(
            "\t[grow] WMTK_GROW_REMESH: target length l {:.6g} ({:.4g} delta, {:.4g} l_k), sizing "
            "scalars s {:.4g} to {:.4g}; split at >= {:.4g} l s, collapse below {:.4g} l s",
            m_params.l,
            m_params.l / fdelta,
            m_params.l / l_term,
            smin,
            smax,
            std::sqrt(m_params.splitting_l2) / m_params.l,
            std::sqrt(m_params.collapsing_l2) / m_params.l);
    }
    // Cl St(s) by its triangles (sorted vertex ids) and the labels of its triangles, edges and
    // vertices; el_skip: the vertices where a restore changed nothing, with it (R2's skip rule,
    // restorable()).
    const auto star_sig = [&](const size_t s) {
        std::vector<std::array<int64_t, 10>> rows;
        for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
            auto vs = oriented_tri_vids(fid);
            std::sort(vs.begin(), vs.end());
            rows.push_back(
                {{int64_t(vs[0]),
                  int64_t(vs[1]),
                  int64_t(vs[2]),
                  m_face_extra[fid].label,
                  m_edge_extra[eid_of(vs[0], vs[1])].label,
                  m_edge_extra[eid_of(vs[1], vs[2])].label,
                  m_edge_extra[eid_of(vs[0], vs[2])].label,
                  m_vertex_extra[vs[0]].label,
                  m_vertex_extra[vs[1]].label,
                  m_vertex_extra[vs[2]].label}});
        }
        std::sort(rows.begin(), rows.end());
        return rows;
    };
    std::map<size_t, std::vector<std::array<int64_t, 10>>> el_skip;
    // R3 reads the stored state. Where 2D differs from 3D: no stored vertex order to set here
    // (3D's init_vertex_order()), 2D's orders being read live from the stored edges
    // (TriMesh::get_order_of_vertex()).
    if (gd_links) { // Task LINKS2D, log only: I against the premise of sec:onedim
        // Edges of I in no triangle of I; vertices of I in an edge of I but in no triangle of I;
        // vertices of O at the start where Rule 2 (links) fails (as lk_rule2 reads them, by its
        // codes 1, 2, 3). The rule decides on these as written (no special case).
        size_t i_e = 0, i_v = 0;
        std::array<size_t, 4> r2{};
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
            if (inO_v(v)) ++r2[size_t(lk_rule2(LkState(), v))];
        }
        logger().info(
            "\t[grow] LINKS setup: edges of I in no triangle of I {}, vertices of I in an edge of "
            "I "
            "and in no triangle of I {}; vertices of O at the start where Rule 2 (links) fails: "
            "not an arc or the circle {}, a point in no edge of the link {}, empty and not a point "
            "of I {} (pass {})",
            i_e,
            i_v,
            r2[1],
            r2[2],
            r2[3],
            r2[0]);
    }
    // I_{<k} as the labels give it now: edges, vertices, components, the vertices on other than two
    // of its edges (ends and junctions), length. Components, V - E and the ends and junctions are
    // the input's for the whole run (the comment at WMTK_GROW_LINKS_ILOW); low_bad counts the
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
    const LowState low0 = lk_ilow ? low_state() : LowState();
    size_t low_bad = 0;
    const std::map<int, std::pair<size_t, int64_t>> cr_curves0 =
        cuts_rules ? cr_curves() : std::map<int, std::pair<size_t, int64_t>>(); // Task A2
    for (round = 1; round <= max_rounds; ++round) {
        const double t_round = elapsed();
        if (lk_ilow && !low_state().same_topology(low0)) ++low_bad;
        if (!tsched.empty()) { // Task A2, U8: this round's max_tol
            const double m = size_t(round) <= tsched.size() ? tsched[size_t(round) - 1]
                                                            : tsched.back(); // as 3D's
            if (m * tols[0] != max_tol) {
                max_tol = m * tols[0];
                il_memo.clear(); // IL1's (ii) and (iii) read max_tol, kept by positions
                cr_memo.clear(); // and so do the cut rules
            }
            logger().info(
                "\t[grow] round {} TOLSCHED (WMTK_GROW_TOL_SCHEDULE): multiplier {}, max_tol {} "
                "(tau, the vertex tolerance, {})",
                round,
                m,
                max_tol,
                tols[0]);
        }
        // WMTK_GROW_REMESH: the round's R3 counts; R1 claimed and cut nothing with queue2 empty.
        RemeshStats rs;
        bool r12_exit = false; // WMTK_GROW_REMESH: the exit check before R3 passed
        double t_r3 = 0;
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
        if (!remesh)
            for (const FrontV& x : F) remaining.push_back(x.v);
        std::vector<size_t> claimed_vs;
        // Claim-first counts: takes from queue1; of them after the round's first take from
        // queue2; vertices pushed to queue2; of them, vertices that later took without restoring
        // (from queue1, or at their turn in queue2); restoring takes; vertices breaking (C) again
        // after their own restoring take (they wait for the next round).
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0, cf_again = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        if (remesh) {
            using Key = std::tuple<double, int, double, size_t>;
            const auto key = [&](const size_t v) {
                const int k = band_v(v);
                const double f = dist_k(k, P(v));
                return Key{f / deltas[size_t(k)], k, f, v};
            };
            std::set<Key> queue1, queue2; // each vertex at most once while queued
            std::set<size_t> restored;
            for (const FrontV& x : F) queue1.insert(key(x.v));
            // r1_known[v], the outcome of the last take_no_split(v) of R1 that
            // changed nothing (1 held, 0 refused by (C)), -1 if none since Cl St(v) last changed.
            // As 3D's, which says why it is exact, with triangles for tets.
            std::vector<signed char> r1_known(vert_capacity(), -1);
            std::vector<size_t> pre_ring;
            size_t pre_vcap = 0, r1_skipped = 0;
            const auto note_pre = [&](const size_t s) {
                pre_ring = link(s);
                pre_ring.push_back(s);
                pre_vcap = vert_capacity();
            };
            // Task A2: a cut changes the stars of the vertices of its new vertex's closed star,
            // which can lie off Cl St(s) (the far triangle of a link edge; under Rule F anywhere):
            // the vertices of O among them, but skip, go to queue1 and leave queue2 (3D's
            // after_take() does the same under WMTK_GROW_CUT=sheet), and none keeps its r1_known.
            const auto cr_queue_new = [&](const size_t v0, const size_t skip) {
                if (r1_known.size() < vert_capacity()) r1_known.resize(vert_capacity(), -1);
                for (size_t v = v0; v < vert_capacity(); ++v) {
                    if (!tuple_from_vertex(v).is_valid(*this)) continue;
                    std::vector<size_t> w = link(v);
                    w.push_back(v);
                    for (const size_t y : w) {
                        r1_known[y] = -1;
                        if (y == skip || band_v(y) < 0) continue;
                        queue2.erase(key(y));
                        queue1.insert(key(y));
                    }
                }
            };
            // After a take at s that changed the mesh (a claim or a split), every vertex of O in
            // Cl St(s) but s is queued in queue1 and leaves queue2: the claimed vertices and those
            // the pass made included. s itself: its take claimed every simplex of D(s) with its
            // vertices at f_k <= delta_k, so a second take finds nothing. Only after a change:
            // otherwise two neighbours that claim nothing would queue each other forever.
            const auto after_take = [&](const size_t s, const size_t splits0) {
                ++batches;
                stopped = !positively_oriented(round, batches);
                if (claimed_vs.empty() && st.splits() == splits0) return;
                {
                    std::vector<size_t> w = pre_ring;
                    for (size_t v = pre_vcap; v < vert_capacity(); ++v) {
                        if (tuple_from_vertex(v).is_valid(*this)) w.push_back(v);
                    }
                    if (r1_known.size() < vert_capacity()) r1_known.resize(vert_capacity(), -1);
                    for (const size_t x : w) {
                        r1_known[x] = -1;
                        for (const size_t y : link(x)) r1_known[y] = -1;
                    }
                }
                for (const size_t v : link(s)) {
                    if (band_v(v) < 0) continue;
                    queue2.erase(key(v));
                    queue1.insert(key(v));
                }
                if (cuts_rules) cr_queue_new(pre_vcap, s);
            };
            // A take without restoring at s; false (nothing happens) if a simplex of St(s) breaks
            // (C) with diameter >= l_k.
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                if (!take(s, st, TAKE_NO_SPLIT, claimed_vs)) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                after_take(s, splits0);
                return true;
            };
            // Step 6 S4: the release at a front vertex s past the level set, as 3D's
            // (TOpsGrow3d.cpp says the rule and the PROVISIONAL answers it takes). MEASURED 12-17
            // (S2 and S3 on, the 65 cases): only scene_d0.6_in changed, 1 release, rounds 2 as
            // before, worst AMIPS 6.82 -> 8.95, no front vertex past after R1 and R2.
            const auto release_at = [&](const size_t s,
                                        const bool il_p =
                                            false) { // Task IL1: il_p, the step at a vertex not
                                                     // past the level set (il_passes())
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                const int k = band_v(s);
                const double dk = deltas[size_t(k)], tk = tols[size_t(k)];
                // Task A2: the cut rules at s before the give-up (cr_at()), in place of S4's root
                // cuts, also at IL1's step: main.tex's offset step at s cuts by them before it
                // claims or gives up. S4 cut an edge of O from s at a root found within tol, also
                // to a y past the level set, which no rule asks.
                if (cuts_rules) st.cr_cuts += cr_at(s);
                for (const size_t y : link(s)) {
                    if (cuts_rules) break; // Task A2: cr_at() above cuts in place of S4
                    if (il_p) break; // Task IL1: no cut at a vertex that is not past the level set
                    if (!inO_e(s, y) || std::abs(dist_k(k, P(y)) - dk) <= tk) continue;
                    Rational fr;
                    if (root_from(k, s, y, fr)) {
                        split_mid(s, y, &fr);
                        ++st.release_splits;
                    } else
                        ++st.release_whole;
                }
                const auto not_I = [&](const int label) {
                    if (label == 1)
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: the release at {} found a simplex of I",
                            s);
                };
                // Task GD2D: the triangles this give-up removes from O, every triangle of O at s
                // unless Rule 2 (ball) cuts the set down (WMTK_GROW_PURE or WMTK_GROW_DISC only).
                std::vector<size_t> gd_rel;
                if (gd_pure || gd_disc)
                    for (const size_t fid : get_one_ring_fids_for_vertex(s))
                        if (inO_f(fid) && (!il_p || il_cand_at(fid)))
                            gd_rel.push_back(fid); // Task IL1: candidates only
                // Task LINKS2D: Rule 2 (links) and the meeting set on the give-up (the comment at
                // lk_rule2); gd_rel becomes the triangles made, and the writes below apply exactly
                // the tested state (lk_after mirrors them; WMTK_GROW_LINKS_CHECK compares).
                LkExpect lk_x;
                if (gd_links && !gd_rel.empty()) {
                    const std::vector<size_t> lk_T = gd_rel;
                    LkState lk_o;
                    gd_rel = lk_operation(s, lk_T, false, self_touch[size_t(k)] != 0, st, lk_o);
                    if (lk_check) lk_x = lk_expect(s, lk_T, lk_o);
                    if (gd_rel.empty()) { // nothing given up: no label changes, as GD2D's below
                        if (st.splits() != splits0) after_take(s, splits0);
                        return;
                    }
                }
                // Rule 2 (ball) at the give-up, as 3D's c2_rule_b(): the mirror of the take's test
                if (gd_disc && !gd_links && !gd_rel.empty()) {
                    ++st.gd_rel[0];
                    const GdLink lk = gd_link(s);
                    std::set<GdE> A, U;
                    for (const auto& [f, e] : lk.edge) {
                        A.insert(e);
                        if (!inO_f(f)) U.insert(e);
                    }
                    A.insert(lk.cone.begin(), lk.cone.end());
                    U.insert(lk.cone.begin(), lk.cone.end());
                    std::set<GdE> UP = U;
                    for (const size_t f : gd_rel) UP.insert(lk.edge.at(f));
                    if (!gd_arc(UP, A)) {
                        ++st.gd_rel[1];
                        std::vector<size_t> fin;
                        for (const auto& g : gd_pieces(gd_rel, lk)) {
                            std::set<GdE> UQ = U;
                            for (const size_t f : g) UQ.insert(lk.edge.at(f));
                            if (gd_arc(UQ, A)) {
                                fin.insert(fin.end(), g.begin(), g.end());
                                ++st.gd_rel[2];
                            } else
                                ++st.gd_rel[3];
                        }
                        gd_rel.swap(fin);
                    }
                    if (gd_rel.empty()) { // nothing given up: no label changes, as 3D's; the
                                          // splits above, if any, are queued as a take's
                        ++st.gd_rel_none;
                        if (st.splits() != splits0) after_take(s, splits0);
                        return;
                    }
                }
                if (il_p) il_step_given += gd_rel.size(); // Task IL1
                if (!gd_disc) {
                    for (const size_t fid : std::vector<size_t>(get_one_ring_fids_for_vertex(s))) {
                        if (!inO_f(fid)) continue;
                        not_I(m_face_extra[fid].label);
                        m_face_extra[fid].label = 0;
                        fband.erase(fkey(fid));
                    }
                    for (const size_t y : link(s)) {
                        if (!inO_e(s, y)) continue;
                        not_I(m_edge_extra[eid_of(s, y)].label);
                        m_edge_extra[eid_of(s, y)].label = 0;
                        eband.erase(ekey(s, y));
                    }
                    not_I(m_vertex_extra[s].label);
                    m_vertex_extra[s].label = 0;
                    set_vband(s, -1);
                } else { // Task GD2D, Rule 2 (ball): the triangles given up; a simplex at s keeps
                         // its label while a triangle of O contains it, as 3D's
                    for (const size_t fid : gd_rel) {
                        not_I(m_face_extra[fid].label);
                        m_face_extra[fid].label = 0;
                        fband.erase(fkey(fid));
                    }
                    bool s_left = true;
                    for (const size_t fid : get_one_ring_fids_for_vertex(s))
                        s_left = s_left && !inO_f(fid);
                    for (const size_t y : link(s)) {
                        if (!inO_e(s, y)) continue;
                        bool kept = false;
                        for (const size_t f : get_incident_fids_for_edge(s, y))
                            kept = kept || inO_f(f);
                        if (kept) continue;
                        not_I(m_edge_extra[eid_of(s, y)].label);
                        m_edge_extra[eid_of(s, y)].label = 0;
                        eband.erase(ekey(s, y));
                    }
                    if (s_left) {
                        not_I(m_vertex_extra[s].label);
                        m_vertex_extra[s].label = 0;
                        set_vband(s, -1);
                    }
                }
                if (gd_pure) { // Task GD2D, Rule 1 (purity): the link edges and vertices of the
                               // triangles given up that no triangle of O contains now
                    std::set<GdE> le;
                    std::set<size_t> lv;
                    for (const size_t fid : gd_rel) {
                        GdE e{{0, 0}};
                        size_t i = 0;
                        for (const size_t u : oriented_tri_vids(fid))
                            if (u != s && i < 2) e[i++] = u;
                        std::sort(e.begin(), e.end());
                        le.insert(e);
                        lv.insert(e.begin(), e.end());
                    }
                    for (const GdE& e : le) {
                        const size_t eid = eid_of(e[0], e[1]);
                        if (m_edge_extra[eid].label != 2) continue;
                        bool kept = false;
                        for (const size_t f : get_incident_fids_for_edge(e[0], e[1]))
                            kept = kept || inO_f(f);
                        if (kept) continue;
                        m_edge_extra[eid].label = 0;
                        eband.erase(ekey(e[0], e[1]));
                        ++st.gd_pure_e;
                    }
                    for (const size_t v : lv) {
                        if (m_vertex_extra[v].label != 2) continue;
                        bool kept = false;
                        for (const size_t f : get_one_ring_fids_for_vertex(v))
                            kept = kept || inO_f(f);
                        for (const size_t y : link(v)) kept = kept || inO_e(v, y);
                        if (kept) continue;
                        m_vertex_extra[v].label = 0;
                        set_vband(v, -1);
                        ++st.gd_pure_v;
                    }
                }
                if (lk_check) st.lk_chk += lk_verify(lk_x);
                if (!il_p) ++st.releases; // Task IL1: the step's give-ups are counted apart
                claimed_vs = link(s);
                claimed_vs.push_back(s);
                after_take(s, splits0);
            };
            // queue1, until it is empty: a vertex where (C) breaks goes to queue2, at most once per
            // round (one pass per take; a later round refines again).
            size_t q1_pops = 0;
            const auto drain = [&]() {
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity()) {
                        logger().error(
                            "\t[grow] round {} (R1): queue1 popped {} times, more than 100 x "
                            "the {} vertices: stopping the run (queue1 cycles)",
                            round,
                            q1_pops,
                            vert_capacity());
                        stopped = cycled = true;
                        break;
                    }
                    const size_t s = std::get<3>(*queue1.begin());
                    queue1.erase(queue1.begin());
                    if (!on_front(s)) continue;
                    if (remesh && !within_k(band_v(s), s)) { // R1: past the level set
                        release_at(s);
                        continue;
                    }
                    bool took;
                    if (s < r1_known.size() && r1_known[s] >= 0) {
                        // As take_no_split(s) with this outcome: nothing changes.
                        ++r1_skipped;
                        took = r1_known[s] == 1;
                        claimed_vs.clear();
                        if (took) {
                            if (q2_pushed.count(s)) q2_no_restore.insert(s);
                            ++batches;
                            stopped = !positively_oriented(round, batches);
                        }
                    } else {
                        const size_t sp0 = st.splits();
                        took = take_no_split(s);
                        if (claimed_vs.empty() && st.splits() == sp0) {
                            if (r1_known.size() < vert_capacity())
                                r1_known.resize(vert_capacity(), -1);
                            r1_known[s] = took ? 1 : 0;
                        }
                    }
                    if (took) {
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
            // Task IL1, the give-up side (comment at il_mode): 3D's step c4_passes() (Task C4) one
            // dimension down, with il_cand_at()'s candidates only. 2D has no step at a vertex not
            // past the level set (its give-up, release_at(), runs only at a vertex past it, from
            // the drain), so 2D's step comes with the switch. Reached as 3D's: after each drain,
            // passes over the band vertices on the level set (a candidate has its three vertices
            // there) in vertex-id order; at each with a candidate in its star, release_at(p, true)
            // gives the candidates up with no cut, Rules 1 and 2 and the meeting set as at every
            // give-up; each pass that gave something up is followed by the drain; until a pass
            // gives up nothing. A pass reads the vertices when it starts and checks each again
            // when it comes to it. 3D's c4_front() is not asked: a candidate is a band triangle at
            // p with p in W, so p is a front vertex. The claim side refuses what the step gives up
            // while its vertices stand (both read il_val()), and the step makes no cut; guard: 100
            // passes per call, an error line, as 3D's.
            const auto il_passes = [&]() {
                for (size_t passes = 1; !stopped; ++passes) {
                    ++il_step_passes;
                    const size_t g0 = il_step_given;
                    std::vector<size_t> ps;
                    for (const Tuple& tv : get_vertices()) {
                        const size_t v = tv.vid(*this);
                        if (band_v(v) >= 0 && std::abs(dist(v) - deltas[0]) <= tols[0])
                            ps.push_back(v);
                    }
                    std::sort(ps.begin(), ps.end());
                    for (const size_t p : ps) {
                        if (stopped) break;
                        if (band_v(p) < 0) continue;
                        bool has = false;
                        for (const size_t f : get_one_ring_fids_for_vertex(p))
                            has = has || il_cand_at(f);
                        if (!has) continue;
                        ++il_step_visited;
                        release_at(p, true);
                    }
                    if (il_step_given == g0) break;
                    drain();
                    if (passes >= 100) {
                        logger().error(
                            "\t[grow] round {} IL1: 100 passes of the give-up step in one call, "
                            "stopped (the guard)",
                            round);
                        break;
                    }
                }
            };
            const auto drain_e = [&]() {
                drain();
                if (il_on) il_passes();
                // Task A2, Rule F: the list emptied at the end of the pass (a take refused by (C)
                // after its gap cut leaves its splits' edges in it); the vertices of O in the
                // closed stars of the vertices its cuts made go to queue1 and the pass goes on.
                while (cuts_fair && !stopped && !cf_list.empty()) {
                    const size_t v0 = vert_capacity();
                    st.cr_cuts += cr_drain();
                    ++batches;
                    stopped = !positively_oriented(round, batches);
                    cr_queue_new(v0, size_t(-1));
                    drain();
                    if (il_on) il_passes();
                }
            };
            // R2 (below) re-checks a vertex of queue2 without restoring first (the take, if (C) now
            // holds), else restores (C) and takes (none if (C) still breaks after the pass). Every
            // take that can be done goes before any restoring (Uday 12-13; measured: round 1,
            // takes 137 and 138 left vertices that could take without restoring while the
            // restoring takes went on).
            drain_e();
            // The round order (Uday 12-16, both dimensions): the drain above is the round's first
            // R1, over the whole front. While a vertex of queue2 is restorable, R2 restores each
            // restorable vertex of queue2 once and R1 runs again over the whole front. Then the
            // exit check, which does not ask that the round's growth was quiet (Uday 12-17), then
            // R3 unless it passed. As 3D's, which says what each step reads and why, and what
            // measured each.
            const auto restorable = [&](const size_t s) {
                if (!on_front(s) || restored.count(s)) return false;
                const auto it = el_skip.find(s);
                return it == el_skip.end() || it->second != star_sig(s);
            };
            const auto any_restorable = [&]() {
                for (const Key& q : queue2)
                    if (restorable(std::get<3>(q))) return true;
                return false;
            };
            size_t r1_passes = 1, r2_passes = 0, n_restored = 0, n_held = 0, n_nothing = 0;
            std::string per_r1 = fmt::format("{}/{}", st.n_claimed, st.cuts);
            logger().info(
                "\t[grow] round {} R1 pass 1 over the whole front: "
                "claims {}, metric cuts {}; queue2 {}",
                round,
                st.n_claimed,
                st.cuts,
                queue2.size());
            while (!stopped && any_restorable()) {
                // R2: each restorable vertex of queue2 once.
                ++r2_passes;
                const size_t q2_size = queue2.size(), restored0 = n_restored, held0 = n_held,
                             nothing0 = n_nothing, claimed0 = st.n_claimed, splits00 = st.splits();
                const std::vector<Key> q2(queue2.begin(), queue2.end());
                for (const Key& q : q2) {
                    if (stopped) break;
                    const size_t s = std::get<3>(q);
                    if (!queue2.count(q) || !restorable(s)) continue;
                    queue2.erase(q);
                    if (take_no_split(s)) {
                        ++n_held;
                        continue;
                    }
                    claimed_vs.clear();
                    const size_t splits0 = st.splits();
                    note_pre(s);
                    take(s, st, TAKE_RESTORED, claimed_vs);
                    restored.insert(s);
                    ++q2_takes;
                    ++n_restored;
                    const bool changed = !claimed_vs.empty() || st.splits() != splits0;
                    if (changed)
                        el_skip.erase(s);
                    else
                        el_skip[s] = star_sig(s);
                    n_nothing += !changed;
                    after_take(s, splits0);
                }
                logger().info(
                    "\t[grow] round {} R2 pass {}: queue2 {}, "
                    "restored {} (changed nothing {}), (C) held on re-check {}, splits {}, "
                    "claims {}",
                    round,
                    r2_passes,
                    q2_size,
                    n_restored - restored0,
                    n_nothing - nothing0,
                    n_held - held0,
                    st.splits() - splits00,
                    st.n_claimed - claimed0);
                // R1 again, over the whole front.
                queue1.clear();
                for (const Tuple& t : get_vertices()) {
                    const size_t v = t.vid(*this);
                    if (on_front(v)) queue1.insert(key(v));
                }
                const size_t c0 = st.n_claimed, k0 = st.cuts;
                drain_e();
                ++r1_passes;
                per_r1 += fmt::format(", {}/{}", st.n_claimed - c0, st.cuts - k0);
                logger().info(
                    "\t[grow] round {} R1 pass {} over the whole "
                    "front: claims {}, metric cuts {}; queue2 {}",
                    round,
                    r1_passes,
                    st.n_claimed - c0,
                    st.cuts - k0,
                    queue2.size());
            }
            // st starts the round at 0: its claims and cuts are the round's.
            logger().info(
                "\t[grow] round {}: releases {}, their edges split at a root {}, leaving whole {}",
                round,
                st.releases,
                st.release_splits,
                st.release_whole);
            if (gd_pure) // Task GD2D, log only
                logger().info(
                    "\t[grow] GD2D round {}: Rule 1 (purity): take candidates dropped, edges of "
                    "tracked curves {}, vertices {}; removed by give-ups, edges {}, vertices {}",
                    round,
                    st.gd_drop_e,
                    st.gd_drop_v,
                    st.gd_pure_e,
                    st.gd_pure_v);
            if (gd_disc) // Task GD2D, log only
                logger().info(
                    "\t[grow] GD2D round {}: Rule 2 (ball): takes tested {}, whole set refused {}, "
                    "pieces accepted {}, pieces refused {}; give-ups tested {}, whole set refused "
                    "{}, pieces accepted {}, pieces refused {}, give-ups that gave nothing up {}",
                    round,
                    st.gd_take[0],
                    st.gd_take[1],
                    st.gd_take[2],
                    st.gd_take[3],
                    st.gd_rel[0],
                    st.gd_rel[1],
                    st.gd_rel[2],
                    st.gd_rel[3],
                    st.gd_rel_none);
            if (gd_links) // Task LINKS2D, log only
                for (size_t j = 0; j < 2; ++j)
                    logger().info(
                        "\t[grow] LINKS round {} {}: tested {}, made whole {}, refused: by Rule 2 "
                        "(links) at s {}, at another vertex only {}, by the meeting set only {} "
                        "(Rule 2 refusals with a point in a link {}), made in parts {}, refused "
                        "and one part {}; parts tested {}, made {}, refused at s {}, at another "
                        "vertex {}, by the meeting set {}; CHECK disagreements {}",
                        round,
                        j == 0 ? "claims" : "give-ups",
                        st.lk_op[j][0],
                        st.lk_op[j][1],
                        st.lk_op[j][2],
                        st.lk_op[j][3],
                        st.lk_op[j][4],
                        st.lk_op[j][5],
                        st.lk_op[j][6],
                        st.lk_op[j][7],
                        st.lk_part[j][0],
                        st.lk_part[j][1],
                        st.lk_part[j][2],
                        st.lk_part[j][3],
                        st.lk_part[j][4],
                        j == 0 ? st.lk_chk : 0);
            if (il_on) { // Task IL1, log only: this round's evaluations and give-up step
                logger().info(
                    "\t[grow] IL1 round {} (WMTK_GROW_LABEL={}): open triangles on the level set "
                    "kept out of the band although the vertex test wanted them {}; band triangles "
                    "on the level set given to the open region although the vertex test did not "
                    "{}; calls where the clause min f >= delta - max_tol decided the label {} "
                    "(must be 0); the give-up step: passes {}, vertices visited {}, triangles "
                    "given up {}",
                    round,
                    il_mode,
                    il_kept,
                    il_given,
                    il_clause,
                    il_step_passes,
                    il_step_visited,
                    il_step_given);
                il_kept = il_given = il_clause = 0;
                il_step_passes = il_step_visited = il_step_given = 0;
            }
            if (cuts_rules) { // Task A2, log only: this round's cut rules (the comment at cr_at())
                // Edges of the triangles at front vertices to which a rule applies now, at the end
                // of Growth: main.tex leaves none at a vertex whose step ran last.
                std::set<std::array<size_t, 2>> left;
                for (const Tuple& tv : get_vertices()) {
                    if (!on_front(tv.vid(*this))) continue;
                    for (const auto& e : cf_edges_at(tv.vid(*this))) {
                        size_t from = 0, to = 0;
                        if (cr_test(e[0], e[1], from, to, false).first.clause != 0) left.insert(e);
                    }
                }
                const auto cv = cr_curves();
                size_t curves_bad = 0;
                for (const auto& [c, x] : cr_curves0) {
                    const auto it = cv.find(c);
                    curves_bad += it == cv.end() || it->second != x;
                }
                for (const auto& [c, x] : cv) curves_bad += !cr_curves0.count(c);
                logger().info(
                    "\t[grow] CUTS1 round {} (WMTK_GROW_CUTS=rules, WMTK_GROW_CUTS_FAIR {}): tau "
                    "{:.6g}, tau' {:.6g}, max_tol {:.6g}; steps that ran the rules {}, edge tests "
                    "{}, Rule F pops {}; cuts R1 {}, X {}, D {}, of them of edges of tracked "
                    "curves "
                    "{} (of the domain wall {}); tracked curves whose components or V - E differ "
                    "from the start's {} (must be 0); differences from main.tex, each must be 0: "
                    "R1 edges left uncut, the root search stopped above tau' {}; X edges "
                    "undecided, "
                    "the highest value within the search's window at delta + max_tol {}; D edges "
                    "undecided, the lowest value within its window at delta - max_tol {}; new "
                    "vertices failing their clause's test {}; cuts on a pair of end positions cut "
                    "in an earlier round (R3 undid the cut; main.tex's remeshing keeps cuts, 2D's "
                    "R3 has no such rule) {}; edges of the triangles at front vertices to which a "
                    "rule applies at the end of Growth {}",
                    round,
                    cuts_fair ? 1 : 0,
                    cr_tau,
                    cr_taup,
                    max_tol,
                    cr_r.calls,
                    cr_r.tested,
                    cr_r.pops,
                    cr_r.cut[0],
                    cr_r.cut[1],
                    cr_r.cut[2],
                    cr_r.tracked,
                    cr_r.wall,
                    curves_bad,
                    cr_r.und[0].size(),
                    cr_r.und[1].size(),
                    cr_r.und[2].size(),
                    cr_r.cls_bad,
                    cr_r.again,
                    left.size());
                cr_r = CrRound();
            }
            logger().info(
                "\t[grow] round {}: R1 passes {} (claims/metric cuts "
                "per pass: {}), R2 passes {}, vertices restored {} (changed nothing {}), (C) "
                "held on re-check {}",
                round,
                r1_passes,
                per_r1,
                r2_passes,
                n_restored,
                n_nothing,
                n_held);
            logger().info(
                "\t[grow] round {}: R1 takes skipped, closed star unchanged {}",
                round,
                r1_skipped);
            queue1.clear();
            queue2.clear();
            bool exit_split_after = false; // settle_mark above "vertex": failed at the check
            // The exit check, before R3: no triangle has AMIPS above stop_energy (by amips_q), and
            // settle_mark's tests pass. The quality test (Uday 12-15 night: "We need this guarantee
            // on the result that the amips < stop energy"; the only path since 12-17, before it env
            // WMTK_GROW_QUALITY_EXIT=1): a run that cannot get every triangle under stop_energy
            // ends at max_rounds, not converged. MEASURED (runs_12-15/elast64/qgap, without it): 7
            // of 64 converged with a triangle above stop_energy, every quality split there refused
            // by the remesh separation test, all 21 such triangles caps (an angle of 147 to 180
            // degrees) outside O. At a check with triangles above stop_energy, the engine's stall
            // refinement, as 3D's (step 10; TOpsGrow3d.cpp says why): if the worst AMIPS stalled
            // since the last such check (optimization_stalled()) and the cooldown is over,
            // refine_sizing_around_worst() (Optimize2d.cpp, which ranks the triangles by their
            // stored quality, refreshed first) lowers the sizing scalars at the worst triangles'
            // vertices (stuck_refine_* parameters) and queues each one's longest edge for this
            // round's R3a (split_all_edges()). MEASURED (the 65 cases, step 10): with the quality
            // step it refines nowhere (outputs byte-identical); without the quality step and
            // without step 10's other rules, dd_d, which without both reaches the cap (one
            // triangle at AMIPS 161.4 from round 2 on, which no R3 operation changes), refines at
            // round 3 (3 vertices, 1 edge) and exits at round 4 (worst AMIPS 79.5).
            if (!stopped) {
                size_t n_bad = 0;
                double worst = 0;
                for (const size_t fid : all_fids()) {
                    const double q = amips_q(oriented_tri_vids(fid));
                    worst = std::max(worst, q);
                    n_bad += q > m_params.stop_energy;
                }
                r12_exit = n_bad == 0;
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
                if (settle_level > 0 && !xw.empty()) { // log only
                    size_t alive = 0, front = 0, below = 0, on = 0, past = 0;
                    for (const size_t v : xw) {
                        if (!tuple_from_vertex(v).is_valid(*this)) continue;
                        ++alive;
                        front += on_front(v);
                        const double d = dist_k(0, P(v)) - deltas[0];
                        (d < -tols[0] ? below : d > tols[0] ? past : on) += 1;
                    }
                    logger().info(
                        "\t[grow] round {} check: of the {} vertices the last after-R3 splits "
                        "made, after R1 alive {}, on the front {}, below the level set {}, on it "
                        "{}, past it {}",
                        round,
                        xw.size(),
                        alive,
                        front,
                        below,
                        on,
                        past);
                }
                {
                    const double t0 = elapsed();
                    const ExitFront x = exit_front(false);
                    exit_split_after = x.e_fail > 0 || x.v_fail > 0;
                    r12_exit = r12_exit && x.e_fail == 0 && x.v_fail == 0;
                    logger().info(
                        "\t[grow] round {} exit check, front edges (settle_mark \"{}\"): edges "
                        "{} failing {} (shorter than l_k {}), vertices {} failing {} (every edge "
                        "shorter than l_k {}, skipped: no forbidden simplex in Cl St(v) {}; "
                        "moved by the last contact slide {}, of them to the target {}, within "
                        "l_k where that R3d ended {}; made by the last R3 {}, after it {}); "
                        "splits: "
                        "edges {}, sizing halved at {}; {:.3f} s; failing vertices past the level "
                        "set {}, "
                        "by distance "
                        "to the "
                        "forbidden set / l_k (none, [1, 2), [2, 4), [4, 8), [8, 16), >= 16) {}; "
                        "forbidden simplices {}",
                        round,
                        mark,
                        x.edges,
                        x.e_fail,
                        x.e_small,
                        x.verts,
                        x.v_fail,
                        x.v_small,
                        x.v_self,
                        x.v_again,
                        x.v_again_t,
                        x.v_again_near,
                        x.v_new_r3,
                        x.v_new_after,
                        size_t(0),
                        x.halved,
                        elapsed() - t0,
                        x.v_past,
                        fmt::format(
                            "{} {} {} {} {} {}",
                            x.v_bin[0],
                            x.v_bin[1],
                            x.v_bin[2],
                            x.v_bin[3],
                            x.v_bin[4],
                            x.v_bin[5]),
                        x.forb);
                }
                logger().info(
                    "\t[grow] round {} exit check before R3: triangles above stop_energy {} {} "
                    "(worst {:.4g}); stall refinement: {}; exit {}",
                    round,
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    sr_what,
                    r12_exit ? "yes" : "no");
            }
            if (!stopped && !r12_exit) {
                const double t0 = elapsed();
                cap_r3s = vert_capacity();
                remesh_r3(rs);
                cap_r3e = vert_capacity();
                t_r3 = elapsed() - t0;
                if (settle_level > 0 && !xw.empty()) {
                    size_t gone = 0;
                    for (const size_t v : xw) gone += !tuple_from_vertex(v).is_valid(*this);
                    logger().info(
                        "\t[grow] round {} R3: of the {} vertices the last after-R3 splits made, "
                        "R3 removed {}",
                        round,
                        xw.size(),
                        gone);
                    xw.clear();
                }
                if (exit_split_after) {
                    const size_t cap0 = vert_capacity();
                    const ExitFront y = exit_front(true);
                    size_t again = 0; // log only: failing where a failing point was last round
                    for (const Vector2d& q : y.pts) {
                        for (const Vector2d& p : xf_prev) {
                            if ((p - q).norm() < 0.1 * l_term) {
                                ++again;
                                break;
                            }
                        }
                    }
                    logger().info(
                        "\t[grow] round {} after R3: failing points {}, of them within l_k / 10 of "
                        "one failing after the last round's R3 {}; largest |f - delta| / tol "
                        "{:.3g}",
                        round,
                        y.pts.size(),
                        again,
                        y.dev);
                    xf_prev = y.pts;
                    for (size_t v = cap0; v < vert_capacity(); ++v) xw.push_back(v);
                    logger().info(
                        "\t[grow] round {} after R3, front edges (settle_mark \"{}\"): "
                        "failing edges {} (midpoint past the level set {}), failing vertices {} "
                        "(every edge shorter than l_k {}, skipped {}, moved by this R3's contact "
                        "slide {} "
                        "(to the target {}, within l_k where R3d ended {}; made by this R3 {}), "
                        "not in the fallback's "
                        "set, "
                        "not "
                        "halved {}); after-R3 splits: edges {}, sizing halved at {}",
                        round,
                        mark,
                        y.e_fail,
                        y.e_past,
                        y.v_fail,
                        y.v_small,
                        y.v_self,
                        y.v_again,
                        y.v_again_t,
                        y.v_again_near,
                        y.v_new_r3,
                        y.v_kept,
                        y.e_fail,
                        y.halved);
                }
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
            "{} nothing to take; restoring (C): {} gap cuts, splits of edges {}; simplices "
            "breaking (C) with diameter >= l_k left when the take runs {} "
            "(summed over the takes; the largest diameter {:.4g} l_k); metric cuts {}; claimed "
            "simplices outside D(s) {} (must be 0); claimed triangles with a face their band "
            "forbids {} (must be 0); "
            "topology (components, Euler characteristic) {}; {}; triangles not positively "
            "oriented after the batches: {}; round {:.3f} s, total {:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.passes,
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
        logger().info(
            "\t[grow] round {}: third-edge splits {}, edges split at one root found from both "
            "ends {}, by distance to the nearer end / l_k in "
            "[0,1e-3,1e-2,.1,.5,1,inf): {} {} {} {} {} {}",
            round,
            third_n,
            third_same,
            third_bin[0],
            third_bin[1],
            third_bin[2],
            third_bin[3],
            third_bin[4],
            third_bin[5]);
        third_n = third_same = 0;
        third_bin = {};
        if (remesh) {
            logger().info(
                "\t[grow] round {} ({}): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with diameter >= l_k after the pass {}; vertices breaking "
                "(C) again after their own restoring take (wait for the next round) {}",
                round,
                "WMTK_GROW_REMESH, R1 and R2",
                q1_takes,
                q1_after_q2,
                q2_pushed.size(),
                q2_no_restore.size(),
                q2_takes,
                st.passes,
                st.no_take,
                cf_again);
        }
        if (remesh) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_REMESH, R3): R3a length splits {}, split "
                "attempts refused for a front vertex newly breaking (C) {}; R3b length "
                "collapses {}, edges still shorter than 4/5 l s {}, refused by the loop's rules "
                "(over the pass, per try): vertex of O on no edge of O {}, vertex of O's "
                "boundary or one-dimensional part off them {}, vertex of them with other than two "
                "of their edges {}, vertex of them where they are not straight {}, vertex of O's "
                "boundary whose new front edge leaves the tolerance band {}, link condition of "
                "O {}, b newly on the front off the level set {}, Rule V {}, a new triangle flat "
                "{}, a front vertex newly breaking (C) {}; R3c swaps {}, refused: O's boundary or "
                "one-dimensional part {}, two tracked features {}, two labels {}, a new triangle "
                "flat {}, a front vertex newly breaking (C) {}; front vertices breaking (C) with "
                "diameter >= l_k after R3 {}; vertices whose (C) state as R3 kept it disagrees "
                "with a fresh reading {} (must be 0); tracked curve edges, the wall left out, {}, "
                "not tested by the envelope {}{}; {}; R3 {:.3f} s, R3a, R3b and R3c alone {:.3f} "
                "s",
                round,
                rs.splits,
                rs.a_C,
                rs.collapses,
                rs.short_left,
                rs.c_o_alone,
                rs.c_off_o,
                rs.c_o_branch,
                rs.c_o_bend,
                rs.c_band,
                rs.c_o_link,
                rs.c_join,
                rs.c_rule_v,
                rs.c_flat,
                rs.c_C,
                rs.swaps,
                rs.s_o,
                rs.s_feature,
                rs.s_label,
                rs.s_flat,
                rs.s_C,
                rs.c_after,
                rs.c_stale,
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
                remesh_state(),
                t_r3,
                rs.t_passes);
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
        // open; max_rounds is the safety net. WMTK_GROW_REMESH: its exit check, before R3.
        if (remesh ? r12_exit : st.n_claimed == 0 && st.splits() == 0) {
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
    if (gd_pure || gd_disc) { // Task GD2D, log only: the run's sums and the end state
        logger().info(
            "\t[grow] GD2D run: Rule 1 (purity): take candidates dropped, edges {}, vertices {}; "
            "removed by give-ups, edges {}, vertices {}. Rule 2 (ball): takes tested {}, whole "
            "set refused {}, pieces accepted {}, pieces refused {}; give-ups tested {}, whole set "
            "refused {}, pieces accepted {}, pieces refused {}, gave nothing up {}",
            run_st.gd_drop_e,
            run_st.gd_drop_v,
            run_st.gd_pure_e,
            run_st.gd_pure_v,
            run_st.gd_take[0],
            run_st.gd_take[1],
            run_st.gd_take[2],
            run_st.gd_take[3],
            run_st.gd_rel[0],
            run_st.gd_rel[1],
            run_st.gd_rel[2],
            run_st.gd_rel[3],
            run_st.gd_rel_none);
        // Rule 1 (purity) at the end: label-2 edges and vertices that are a face of no label-2
        // triangle. The front: the edges of O with a triangle not in O at them (an edge of O on
        // the boundary of the domain with its one triangle in O is not on it). It is a 1-manifold
        // when every vertex has 0 or 2 front edges, or 1 at the boundary of the domain. Rule 2
        // (ball) at the end: vertices of O with a triangle of O whose Lk_O fails the arc test.
        size_t imp_e = 0, imp_v = 0, nm_v = 0, end_bd = 0, arc_bad = 0;
        std::map<size_t, size_t> fdeg;
        for (const auto& [a, b] : all_edges()) {
            if (!inO_e(a, b)) continue;
            bool by2 = false, off = false;
            for (const size_t f : get_incident_fids_for_edge(a, b)) {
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
            if (d == 1 && !lk.cone.empty())
                ++end_bd;
            else if (d != 0 && d != 2)
                ++nm_v;
            if (!anyO) continue;
            std::set<GdE> A, D;
            for (const auto& [f, e] : lk.edge) {
                A.insert(e);
                if (inO_f(f)) D.insert(e);
            }
            A.insert(lk.cone.begin(), lk.cone.end());
            if (!gd_arc(D, A)) ++arc_bad;
        }
        logger().info(
            "\t[grow] GD2D end: label-2 edges a face of no label-2 triangle {}, label-2 vertices "
            "a face of no label-2 triangle {}; front vertices with a front edge count not 0 or 2 "
            "{} (front ends on the boundary of the domain {}); vertices of O whose Lk_O fails "
            "the arc test {}",
            imp_e,
            imp_v,
            nm_v,
            end_bd,
            arc_bad);
    }
    if (gd_links) { // Task LINKS2D, log only: the run's sums and Rule 2 (links) at the end
        for (size_t j = 0; j < 2; ++j)
            logger().info(
                "\t[grow] LINKS run {}: tested {}, made whole {}, refused: by Rule 2 (links) at s "
                "{}, at another vertex only {}, by the meeting set only {} (Rule 2 refusals with "
                "a point in a link {}), made in parts {}, refused and one part {}; parts tested "
                "{}, "
                "made {}, refused at s {}, at another vertex {}, by the meeting set {}",
                j == 0 ? "claims" : "give-ups",
                run_st.lk_op[j][0],
                run_st.lk_op[j][1],
                run_st.lk_op[j][2],
                run_st.lk_op[j][3],
                run_st.lk_op[j][4],
                run_st.lk_op[j][5],
                run_st.lk_op[j][6],
                run_st.lk_op[j][7],
                run_st.lk_part[j][0],
                run_st.lk_part[j][1],
                run_st.lk_part[j][2],
                run_st.lk_part[j][3],
                run_st.lk_part[j][4]);
        std::array<size_t, 4> r2{};
        for (const Tuple& tv : get_vertices())
            if (inO_v(tv.vid(*this))) ++r2[size_t(lk_rule2(LkState(), tv.vid(*this)))];
        logger().info(
            "\t[grow] LINKS end: CHECK disagreements {}; vertices of O where Rule 2 (links) fails: "
            "not an arc or the circle {}, a point in no edge of the link {}, empty and not a point "
            "of I {} (pass {})",
            run_st.lk_chk,
            r2[1],
            r2[2],
            r2[3],
            r2[0]);
        logger().info(
            "\t[grow] LINKS run: whole sets refused by Rule 2 (links) at a vertex of I_{{<k}}: "
            "claims {}, give-ups {}; gap cut: breaking edges at s {}, of them split by no breaking "
            "triangle's cut {}",
            run_st.lk_low[0],
            run_st.lk_low[1],
            gap_edges,
            gap_edges_alone);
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
            count_folds().folds);
        if (lk_ilow) {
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
                low_bad);
        }
    }
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; restoring (C): {} "
        "gap cuts, splits of edges {}; simplices breaking (C) with "
        "diameter >= l_k left when the take runs: in the last round {}, the largest diameter "
        "over the run {:.4g} l_k; metric cuts {}; claimed simplices outside D(s) {} (must be 0); "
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
        run_st.left_diam,
        run_st.cuts,
        run_st.outside_D,
        forbidden_start,
        forbidden_max,
        short_o,
        short_at_o,
        elapsed());
    logger().info(
        "\t[grow] restoring (C) over the run (the gap cut): breaking triangles restored {}, with a "
        "forbidden edge at s {}; edges off s with a forbidden end bisected {}; R3d's tries: moves "
        "taken at a shorter try {}, refused at every try {}; R3d: front vertices off the level "
        "set given a move, summed over the R3d passes {}, their tries refused by the front rule "
        "{}; R3b: front edges off the level set passed {}",
        gap_tris,
        gap_at_s,
        gap_opp_cuts,
        m_grow_smooth_tries_taken,
        m_grow_smooth_tries_none,
        smooth_contact_n,
        smooth_contact_band_n,
        collapse_contact_n);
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
