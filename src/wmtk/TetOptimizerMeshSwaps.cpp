#include <wmtk/TetMesh.h>
#include <wmtk/TetOptimizerMesh.h>

#include <igl/Timer.h>
#include <wmtk/utils/ExecutorUtils.hpp>
#include <wmtk/utils/LocalizedRetry.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ParallelCollect.hpp>
#include <wmtk/utils/RunPass.hpp>
#include "spdlog/spdlog.h"
#include "wmtk/utils/TupleUtils.hpp"

#include <cassert>
#include <limits>

namespace wmtk {

using FaceAttributes = TetOptimizerMesh::FaceAttributes;

void face_attribute_tracker(
    const TetMesh& m,
    const std::vector<size_t>& incident_tets,
    const TetOptimizerMesh::FaceAttCol& m_face_attribute,
    std::map<std::array<size_t, 3>, FaceAttributes>& changed_faces)
{
    changed_faces.clear();
    for (const auto& t : incident_tets) {
        for (int j = 0; j < 4; j++) {
            const TetMesh::Tuple f_t = m.tuple_from_face(t, j);
            auto vids = m.get_face_vids(f_t);
            std::sort(vids.begin(), vids.end());
            changed_faces.try_emplace(vids, m_face_attribute[f_t.fid(m)]);
        }
    }
}

void tracker_assign_after(
    const wmtk::TetMesh& m,
    const std::vector<size_t>& incident_tids,
    const std::map<std::array<size_t, 3>, FaceAttributes>& changed_faces,
    TetOptimizerMesh::FaceAttCol& m_face_attribute)
{
    auto middle_face = std::vector<size_t>();
    auto new_faces = std::set<std::array<size_t, 3>>();

    for (const auto& t : incident_tids) {
        for (auto j = 0; j < 4; j++) {
            auto f_t = m.tuple_from_face(t, j);
            auto global_fid = f_t.fid(m);
            auto vs = m.get_face_vertices(f_t);
            auto vids = std::array<size_t, 3>{{vs[0].vid(m), vs[1].vid(m), vs[2].vid(m)}};
            std::sort(vids.begin(), vids.end());
            auto it = (changed_faces.find(vids));
            if (it == changed_faces.end()) {
                middle_face.push_back(global_fid);
                continue;
            }


            m_face_attribute[global_fid] = it->second; // m_face_attribute[it->second];
        }
    }
    for (const size_t f : middle_face) {
        m_face_attribute[f].reset();
    }
}

void tracker_assign_after(
    const wmtk::TetMesh& m,
    const std::vector<wmtk::TetMesh::Tuple>& incident_tets,
    const std::map<std::array<size_t, 3>, FaceAttributes>& changed_faces,
    TetOptimizerMesh::FaceAttCol& m_face_attribute)
{
    std::vector<size_t> incident_tids;
    incident_tids.reserve(incident_tets.size());
    for (const wmtk::TetMesh::Tuple& t : incident_tets) {
        incident_tids.emplace_back(t.tid(m));
    }

    tracker_assign_after(m, incident_tids, changed_faces, m_face_attribute);
}


size_t TetOptimizerMesh::swap_all_edges_32()
{
    igl::Timer timer;
    double time;
    timer.start();
    auto collect_all_ops = wmtk::parallel_collect_edge_ops(
        *this,
        NUM_THREADS,
        [](TetOptimizerMesh&, const Tuple& e, auto& out) { out.emplace_back("edge_swap", e); });
    time = timer.getElapsedTime();
    logger().info("edge swap prepare time: {:.4}s", time);
    size_t total_success = 0;
    SurfaceTopoSignature sig_before;
    if (check_surface_topology()) {
        sig_before = surface_topology_signature();
    }
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        "edge swap operation",
        [&](auto& executor, auto& mesh) {
            executor.renew_neighbor_tuples = wmtk::renewal_edges;
            executor.priority = [&](auto& m, auto op, auto& t) { return m.get_length2(t); };
            total_success =
                wmtk::run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
        });
    if (check_surface_topology()) {
        warn_if_surface_topology_changed(sig_before, "swap_all_edges_32");
    }
    return total_success;
}

bool TetOptimizerMesh::swap_edge_before(const Tuple& t)
{
    swap_stage(SwapStage::attempt);
    if (!TetMesh::swap_edge_before(t)) {
        return swap_reject(SwapReject::base_before);
    }

    auto incident_tets = get_incident_tids_for_edge(t);
    if (incident_tets.size() != 3) {
        return swap_reject(SwapReject::valence);
    }

    auto& cache = swap_cache.local();
    cache.is_surface_flip = false;

    // bbox edges are never swapped.
    if (is_edge_on_bbox(t)) {
        return swap_reject(SwapReject::bbox);
    }
    // A tagged edge (any kind) IS the operated edge here, and this swap deletes it outright.
    if (m_track_feature_edges && m_feature_edge_attribute[t.eid(*this)].is_tagged()) {
        return swap_reject(SwapReject::feature_edge);
    }
    // Surface edges are allowed only as a topology-preserving surface diagonal flip (see
    // prepare_surface_flip). If disabled, keep the old behavior of rejecting all surface-edge
    // swaps. Route on the direct incident-surface-face count so a genuine surface edge is never
    // mistaken for interior because of stale m_is_on_surface flags (which would tear the surface).
    const int n_surf_faces = edge_incident_surface_face_count(t);
    if (n_surf_faces > 0) {
        swap_stage(SwapStage::surface_attempt);
        if (!allow_surface_swap()) return swap_reject(SwapReject::surface_not_allowed);
        if (!prepare_surface_flip(t, incident_tets)) return swap_reject(SwapReject::prepare_flip);
    } else if (!swap_before_interior(incident_tets)) {
        return swap_reject(SwapReject::interior_hook);
    }

    double max_energy = -1.0;
    for (const size_t l : incident_tets) {
        max_energy = std::max(cell_quality(l), max_energy);
    }
    cache.max_energy = max_energy;

    face_attribute_tracker(*this, incident_tets, m_face_attribute, cache.changed_faces);
    if (m_cover_input) cache_covers(incident_tets, cache.changed_covers);
    if (m_track_feature_edges) {
        feature_edges_cache(incident_tets, cache.changed_edges);
    }


    swap_stage(SwapStage::before_pass);
    return true;
}

const char* TetOptimizerMesh::swap_reject_name(const SwapReject r)
{
    switch (r) {
    case SwapReject::base_before: return "base_before";
    case SwapReject::base_after: return "base_after";
    case SwapReject::valence: return "valence";
    case SwapReject::bbox: return "bbox";
    case SwapReject::surface_not_allowed: return "surface_not_allowed";
    case SwapReject::feature_edge: return "feature_edge";
    case SwapReject::prepare_flip: return "prepare_flip";
    case SwapReject::interior_hook: return "interior_hook";
    case SwapReject::flip_open_boundary: return "flip_open_boundary";
    case SwapReject::flip_not_two_surf: return "flip_not_two_surf";
    case SwapReject::flip_nonmanifold_edge: return "flip_nonmanifold_edge";
    case SwapReject::flip_cd_nonmanifold: return "flip_cd_nonmanifold";
    case SwapReject::flip_new_face_surface: return "flip_new_face_surface";
    case SwapReject::flip_app_refused: return "flip_app_refused";
    case SwapReject::flip_wrong_case: return "flip_wrong_case";
    case SwapReject::app_capture_label: return "app_capture_label";
    case SwapReject::app_capture_tag: return "app_capture_tag";
    case SwapReject::app_fid_missing: return "app_fid_missing";
    case SwapReject::app_class_mismatch: return "app_class_mismatch";
    case SwapReject::app_mask_mismatch: return "app_mask_mismatch";
    case SwapReject::app_sag_raised: return "app_sag_raised";
    case SwapReject::after_inverted: return "after_inverted";
    case SwapReject::after_quality: return "after_quality";
    case SwapReject::after_cells: return "after_cells";
    case SwapReject::app_after_side_conflict: return "app_after_side_conflict";
    case SwapReject::app_after_no_side: return "app_after_no_side";
    case SwapReject::after_envelope: return "after_envelope";
    case SwapReject::face_tracked_surface: return "face_tracked_surface";
    case SwapReject::face_tracked_bbox: return "face_tracked_bbox";
    case SwapReject::face_inverted: return "face_inverted";
    case SwapReject::face_not_better: return "face_not_better";
    default: return "?";
    }
}

const char* TetOptimizerMesh::swap_stage_name(const SwapStage s)
{
    switch (s) {
    case SwapStage::attempt: return "attempt";
    case SwapStage::surface_attempt: return "surface_attempt";
    case SwapStage::before_pass: return "before_pass";
    case SwapStage::after_enter: return "after_enter";
    case SwapStage::accepted: return "accepted";
    case SwapStage::screened: return "screened";
    default: return "?";
    }
}

void TetOptimizerMesh::swap_counters_reset()
{
    for (auto& c : m_swap_reject) c.store(0, std::memory_order_relaxed);
    for (auto& c : m_swap_stage) c.store(0, std::memory_order_relaxed);
}

std::string TetOptimizerMesh::swap_reject_report() const
{
    std::string out;
    for (int i = 0; i < int(SwapStage::COUNT); ++i) {
        const long v = m_swap_stage[size_t(i)].load(std::memory_order_relaxed);
        out += fmt::format("{}{}={}", out.empty() ? "" : " ", swap_stage_name(SwapStage(i)), v);
    }
    // before_pass counts proposals that cleared every before-hook; after_enter counts those that
    // also cleared TetMesh's own connectivity tests, so the difference is exactly the
    // connectivity-level refusal this class cannot see (valence, boundary). See SwapReject.
    // A dry run that cleared both counted a before_pass but stopped short of the after-hook;
    // `screened` counts exactly those, whether or not the real attempt then repeated it.
    const long bp = m_swap_stage[size_t(SwapStage::before_pass)].load(std::memory_order_relaxed);
    const long ae = m_swap_stage[size_t(SwapStage::after_enter)].load(std::memory_order_relaxed);
    const long sc = m_swap_stage[size_t(SwapStage::screened)].load(std::memory_order_relaxed);
    out += fmt::format(" connectivity={}", bp - ae - sc);
    for (int i = 0; i < int(SwapReject::COUNT); ++i) {
        const long v = m_swap_reject[size_t(i)].load(std::memory_order_relaxed);
        if (v != 0) out += fmt::format(" {}={}", swap_reject_name(SwapReject(i)), v);
    }
    return out;
}

bool TetOptimizerMesh::prepare_surface_flip(
    const Tuple& t,
    const std::vector<size_t>& incident_tets)
{
    auto& cache = swap_cache.local();
    cache.is_surface_flip = false;

    const size_t a = t.vid(*this);
    const size_t b = t.switch_vertex(*this).vid(*this);

    // Flipping an open-boundary edge would change the surface's boundary loops.
    if (is_open_boundary_edge(t)) {
        return swap_reject(SwapReject::flip_open_boundary);
    }

    // The "ring" vertices are the incident-tet vertices other than a,b (deduplicated). This works
    // for any ring size (3->2, 4-4, 5-6); the specific retetrahedralization that realizes the flip
    // is selected later by swap_edge_44_accept_case / swap_edge_56_accept_case.
    std::vector<size_t> ring;
    ring.reserve(incident_tets.size() + 1);
    for (const size_t tid : incident_tets) {
        for (const size_t v : oriented_tet_vids(tid)) {
            if (v == a || v == b) continue;
            if (std::find(ring.begin(), ring.end(), v) == ring.end()) ring.push_back(v);
        }
    }

    // Exactly two of the ring faces (a,b,r) must be surface faces (manifold surface edge). Their
    // apexes are the endpoints (c,d) of the new surface edge.
    int n_surf = 0;
    size_t c = 0, d = 0;
    for (const size_t r : ring) {
        auto [ftup, fid] = tuple_from_face(std::array<size_t, 3>{{a, b, r}});
        (void)ftup;
        if (fid == static_cast<size_t>(-1)) continue;
        if (!m_face_attribute[fid].m_is_surface_fs) continue;
        if (n_surf == 0) {
            c = r;
            cache.sf_face_attr = m_face_attribute[fid];
        } else if (n_surf == 1) {
            d = r;
            // Each new face covers part of both old ones, so both carry the union of their input
            // sets, and the containment check in the after-hook holds them to every input in it.
            // A flip across two inputs' faces is therefore taken only where the new faces lie
            // within eps of both; nothing else refuses it.
            cache.sf_face_attr.labels_mut().merge(m_face_attribute[fid].labels());
            // The flip replaces k[a,b,c] + k[b,a,d] by k[c,a,d] + k[d,b,c], which bounds the
            // same loop when the two faces carry the same k, i.e. are oriented alike across
            // (a,b). When they do not (a fold, or unequal multiplicities) no flip of this
            // diagonal keeps the oriented surface's boundary. The flip goes ahead regardless --
            // the orientation must never change which operations run, only the winding number
            // computed from it at the end -- and the new faces take the orientation of the
            // larger of the two; the flip is counted (m_inconsistent_orientation_flips) so the
            // winding number can warn. A mesh that does not track orientation has 0 everywhere.
            // With WMTK_PER_INPUT_ORIENTATION, k is every input's count, and alike means alike
            // for every input.
            const std::array<size_t, 3> abc{{a, b, c}}, bad{{b, a, d}};
            cache.sf_orientation_mismatch =
                !cache.sf_face_attr.same_orientation(abc, m_face_attribute[fid], bad);
            cache.sf_orientation.set_orientation_from(cache.sf_face_attr, abc, abc);
            if (cache.sf_orientation_mismatch) {
                const Vector3d& pa = m_vertex_attribute[a].m_posf;
                const Vector3d& pb = m_vertex_attribute[b].m_posf;
                const double area_c = (pb - pa).cross(m_vertex_attribute[c].m_posf - pa).norm();
                const double area_d = (pb - pa).cross(m_vertex_attribute[d].m_posf - pa).norm();
                if (area_d > area_c)
                    cache.sf_orientation.set_orientation_from(m_face_attribute[fid], bad, abc);
            }
        } else {
            return swap_reject(SwapReject::flip_nonmanifold_edge); // > 2: non-manifold edge
        }
        ++n_surf;
    }
    if (n_surf != 2) return swap_reject(SwapReject::flip_not_two_surf);

    // The flip adds two surface faces (a,c,d),(b,c,d) on edge (c,d). If any surface face is
    // already incident to edge (c,d), the result is a non-manifold surface edge (> 2 surface
    // faces) -> reject. This counts the incident surface faces directly and does NOT rely on the
    // m_is_on_surface vertex flags (which can be stale), unlike is_edge_on_surface().
    //
    // (c,d) need not exist yet: for a 3->2 flip the two apexes are adjacent, but for 4-4 / 5-6
    // they are not, so the edge is created by the flip. Hence the validity check rather than an
    // assert -- asserting here is a 3->2-only invariant and aborts a Debug build on 4-4.
    {
        const Tuple cd = tuple_from_edge(std::array<size_t, 2>{{c, d}});
        if (cd.is_valid(*this)) {
            const auto cd_tets = get_incident_tets_for_edge(cd);
            for (const auto& ct : cd_tets) {
                const auto vs = oriented_tet_vids(ct.tid(*this));
                for (const size_t w : vs) {
                    if (w == c || w == d) continue;
                    auto [wf, wfid] = tuple_from_face(std::array<size_t, 3>{{c, d, w}});
                    (void)wf;
                    if (wfid != static_cast<size_t>(-1) && m_face_attribute[wfid].m_is_surface_fs)
                        return swap_reject(SwapReject::flip_cd_nonmanifold);
                }
            }
        }
    }

    // The two would-be new surface faces (a,c,d),(b,c,d) must not already be tagged surface,
    // otherwise the flip corrupts manifoldness / boundaries.
    {
        // These are the faces the flip is about to create, so on the normal path they do not
        // exist yet. tuple_from_face treats that as a programming error -- it asserts, and only
        // returns the -1 sentinel once asserts are compiled out -- so ask whether the three
        // vertices share a tet before querying, rather than letting a Debug build abort on
        // every 4-4 flip.
        const auto face_is_surface = [&](size_t x, size_t y, size_t z) {
            if (lowest_common_tet(x, y, z) == std::numeric_limits<size_t>::max()) {
                return false; // no such face yet, so it cannot already be tagged surface
            }
            const auto [ftup, fid] = tuple_from_face(std::array<size_t, 3>{{x, y, z}});
            (void)ftup;
            return fid != static_cast<size_t>(-1) && m_face_attribute[fid].m_is_surface_fs;
        };
        if (face_is_surface(a, c, d)) return swap_reject(SwapReject::flip_new_face_surface);
        if (face_is_surface(b, c, d)) return swap_reject(SwapReject::flip_new_face_surface);
    }

    if (!swap_before_surface(incident_tets, a, b, c, d)) {
        return swap_reject(SwapReject::flip_app_refused);
    }

    cache.is_surface_flip = true;
    cache.sf_a = a;
    cache.sf_b = b;
    cache.sf_c = c;
    cache.sf_d = d;
    return true;
}

bool TetOptimizerMesh::swap_edge_44_accept_case(const std::array<size_t, 2>& new_edge)
{
    const auto& cache = swap_cache.local();
    if (!cache.is_surface_flip) return true; // interior edge: keep pure min-energy behavior
    // Surface flip: accept only the diagonal that creates the new surface edge (c,d).
    const bool ok = (new_edge[0] == cache.sf_c && new_edge[1] == cache.sf_d) ||
                    (new_edge[0] == cache.sf_d && new_edge[1] == cache.sf_c);
    return ok ? true : swap_reject(SwapReject::flip_wrong_case);
}

bool TetOptimizerMesh::swap_edge_56_accept_case(const std::array<size_t, 3>& new_face)
{
    const auto& cache = swap_cache.local();
    if (!cache.is_surface_flip) return true; // interior edge: keep pure min-energy behavior
    // Surface flip: the fan apex (new_face[0]) must be one surface apex and the other surface apex
    // must be one of the two fan tips, so the created diagonal is exactly (c,d). Keying on the apex
    // (not "the face contains edge (c,d)") rejects the spurious case where (c,d) is a pre-existing
    // link edge of the fan face rather than a newly created diagonal.
    const size_t apex = new_face[0];
    size_t other;
    if (apex == cache.sf_c)
        other = cache.sf_d;
    else if (apex == cache.sf_d)
        other = cache.sf_c;
    else
        return swap_reject(SwapReject::flip_wrong_case);
    if (new_face[1] == other || new_face[2] == other) return true;
    return swap_reject(SwapReject::flip_wrong_case);
}

bool TetOptimizerMesh::swap_edge_after(const Tuple& t)
{
    swap_stage(SwapStage::after_enter);
    if (!TetMesh::swap_edge_after(t)) {
        return swap_reject(SwapReject::base_after);
    }

    const auto& cache = swap_cache.local();

    // after swap, t points to a face with 2 neighboring tets.
    auto oppo_tet = t.switch_tetrahedron(*this);
    assert(oppo_tet.has_value() && "Should not swap boundary.");

    std::vector<Tuple> twotets{{t, *oppo_tet}};
    double max_energy = -1.0;
    for (const Tuple& l : twotets) {
        if (is_inverted(l)) {
            return swap_reject(SwapReject::after_inverted);
        }
        const double q = get_quality(l);
        set_cell_quality(l.tid(*this), q);
        max_energy = std::max(q, max_energy);
    }
    if (!swap_quality_allowed(max_energy, cache.max_energy, cache.is_surface_flip)) {
        return swap_reject(SwapReject::after_quality);
    }

    std::vector<size_t> new_tids;
    new_tids.reserve(twotets.size());
    for (const Tuple& tet : twotets) new_tids.push_back(tet.tid(*this));
    if (!swap_after_cells(new_tids, cache.is_surface_flip)) {
        return swap_reject(SwapReject::after_cells);
    }

    if (cache.is_surface_flip) {
        // The two new surface faces (a,c,d),(b,c,d) must stay within the
        // Hausdorff envelope, exactly like a surface-edge collapse.
        if (surface_triangle_is_outside(cache.sf_a, cache.sf_c, cache.sf_d, cache.sf_face_attr))
            return swap_reject(SwapReject::after_envelope);
        if (surface_triangle_is_outside(cache.sf_b, cache.sf_c, cache.sf_d, cache.sf_face_attr))
            return swap_reject(SwapReject::after_envelope);
    }

    tracker_assign_after(*this, twotets, cache.changed_faces, m_face_attribute);
    if (m_track_feature_edges) {
        feature_edges_restore_region(twotets, cache.changed_edges);
    }


    if (cache.is_surface_flip) {
        // The generic tracker copied the old (interior) attributes onto the new
        // faces (a,c,d),(b,c,d) and reset the new middle face (c,d,e). Re-tag the
        // two new faces as the flipped surface, carrying the original surface
        // face attributes. Net surface change: -(a,b,c) -(a,b,d) +(a,c,d) +(b,c,d).
        auto [ft1, fid1] =
            tuple_from_face(std::array<size_t, 3>{{cache.sf_a, cache.sf_c, cache.sf_d}});
        auto [ft2, fid2] =
            tuple_from_face(std::array<size_t, 3>{{cache.sf_b, cache.sf_c, cache.sf_d}});
        (void)ft1;
        (void)ft2;
        m_face_attribute[fid1] = cache.sf_face_attr;
        m_face_attribute[fid2] = cache.sf_face_attr;
        // fid1 = (a,c,d), fid2 = (b,c,d): k[c,a,d] + k[d,b,c] (see prepare_surface_flip).
        const std::array<size_t, 3> abc{{cache.sf_a, cache.sf_b, cache.sf_c}};
        m_face_attribute[fid1].set_orientation_from(
            cache.sf_orientation,
            abc,
            std::array<size_t, 3>{{cache.sf_c, cache.sf_a, cache.sf_d}});
        m_face_attribute[fid2].set_orientation_from(
            cache.sf_orientation,
            abc,
            std::array<size_t, 3>{{cache.sf_d, cache.sf_b, cache.sf_c}});
        if (cache.sf_orientation_mismatch) ++m_inconsistent_orientation_flips;
        /**
         * Setting the m_is_surface_fs flag to true is not necessary. This is already true in
         * cache.sf_face_attr.
         */
        // m_face_attribute[fid1].m_is_surface_fs = true;
        // m_face_attribute[fid2].m_is_surface_fs = true;
        cnt_surface_swap++;
        cnt_surface_swap_32++;
    }
    if (m_cover_input) {
        const std::array<size_t, 4> flip{{cache.sf_a, cache.sf_b, cache.sf_c, cache.sf_d}};
        if (!restore_covers(
                new_tids,
                cache.changed_covers,
                cache.is_surface_flip ? &flip : nullptr))
            return swap_reject(SwapReject::after_envelope);
    }

    cnt_swap++;

    swap_stage(SwapStage::accepted);
    return true;
}


size_t TetOptimizerMesh::swap_all_faces()
{
    igl::Timer timer;
    double time;
    timer.start();
    auto collect_all_ops =
        wmtk::parallel_collect_face_ops(*this, NUM_THREADS, [](auto&, const auto& f, auto& out) {
            out.emplace_back("face_swap", f);
        });
    time = timer.getElapsedTime();
    logger().info("face swap prepare time: {:.4}s", time);
    size_t total_success = 0;
    wmtk::run_pass(
        *this,
        wmtk::PassLock::FaceRing,
        "face swap operation",
        [&](auto& executor, auto& mesh) {
            executor.renew_neighbor_tuples = wmtk::renewal_faces;
            executor.priority = [](auto& m, auto op, auto& t) { return m.get_length2(t); };
            total_success =
                wmtk::run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
        });
    return total_success;
}

bool TetOptimizerMesh::swap_face_before(const Tuple& t)
{
    // Every refusal below is counted in the per-kind table alone (swap_reject_kind_only()), so
    // the edge-swap line swap_reject_report() prints is untouched by face swaps.
    if (!TetMesh::swap_face_before(t)) {
        return swap_reject_kind_only(SwapReject::base_before);
    }
    // if (m_params.preserve_global_topology) return false;

    auto& cache = swap_cache.local();
    cache.is_surface_flip = false;

    const SmartTuple tt(*this, t);

    auto fid = tt.fid();
    if (m_face_attribute[fid].m_is_surface_fs || m_face_attribute[fid].m_is_bbox_fs >= 0) {
        return swap_reject_kind_only(
            m_face_attribute[fid].m_is_surface_fs ? SwapReject::face_tracked_surface
                                                  : SwapReject::face_tracked_bbox);
    }
    auto oppo_tet = tt.switch_tetrahedron();
    assert(oppo_tet.has_value() && "Should not swap boundary.");

    const size_t t0 = tt.tid();
    const size_t t1 = oppo_tet.value().tid();

    const double max_energy = std::max(cell_quality(t0), cell_quality(t1));

    // pre-compute energy
    {
        const auto t1_vids = oriented_tet_vids(t1);

        const size_t v0 = tt.vid();
        const size_t v1 = tt.switch_vertex().vid();
        const size_t v2 = tt.switch_edge().switch_vertex().vid();
        const size_t v3 = tt.switch_face().switch_edge().switch_vertex().vid();

        std::array<size_t, 3> tri{{v0, v1, v2}};

        for (auto i = 0; i < 3; i++) {
            std::array<size_t, 4> new_tet = t1_vids;
            wmtk::array_replace_inline(new_tet, tri[i], v3);
            if (is_inverted(new_tet)) {
                return swap_reject_kind_only(SwapReject::face_inverted);
            }
            const double q = get_quality(new_tet);
            if (q >= max_energy) {
                return swap_reject_kind_only(SwapReject::face_not_better);
            }
        }
    }

    std::vector<size_t> twotets{t0, t1};

    if (!swap_before_interior(twotets)) {
        return swap_reject_kind_only(SwapReject::interior_hook);
    }

    face_attribute_tracker(*this, twotets, m_face_attribute, cache.changed_faces);
    if (m_cover_input) cache_covers(twotets, cache.changed_covers);
    if (m_track_feature_edges) {
        feature_edges_cache(twotets, cache.changed_edges);
    }

    return true;
}

bool TetOptimizerMesh::swap_face_after(const Tuple& t)
{
    if (!TetMesh::swap_face_after(t)) return swap_reject_kind_only(SwapReject::base_after);

    auto incident_tets = get_incident_tets_for_edge(t);

    for (auto& l : incident_tets) {
        auto q = get_quality(l);
        set_cell_quality(l.tid(*this), q);
    }

    std::vector<size_t> new_tids;
    new_tids.reserve(incident_tets.size());
    for (const Tuple& tet : incident_tets) new_tids.push_back(tet.tid(*this));
    if (!swap_after_cells(new_tids, false)) return swap_reject_kind_only(SwapReject::after_cells);

    tracker_assign_after(*this, incident_tets, swap_cache.local().changed_faces, m_face_attribute);
    if (m_track_feature_edges) {
        feature_edges_restore_region(incident_tets, swap_cache.local().changed_edges);
    }
    if (m_cover_input) restore_covers(new_tids, swap_cache.local().changed_covers, nullptr);


    cnt_swap++;
    return true;
}

size_t TetOptimizerMesh::swap_all_edges_all()
{
    igl::Timer timer;
    double time;
    timer.start();
    auto collect_all_ops =
        wmtk::parallel_collect_edge_ops(*this, NUM_THREADS, [](auto&, const auto& e, auto& out) {
            out.emplace_back("edge_swap", e);
            out.emplace_back("edge_swap_44", e);
            out.emplace_back("edge_swap_56", e);
        });
    time = timer.getElapsedTime();
    logger().info("edge swap prepare time: {:.4}s", time);
    size_t total_success = 0;
    SurfaceTopoSignature sig_before;
    if (check_surface_topology()) {
        sig_before = surface_topology_signature();
    }
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        "edge swap operation",
        [&](auto& executor, auto& mesh) {
            // executor.renew_neighbor_tuples = wmtk::renewal_edges;
            executor.renew_neighbor_tuples =
                [](const TetMesh& m, const std::string& op, const std::vector<Tuple>& newt) {
                    std::vector<std::pair<std::string, TetMesh::Tuple>> op_tups;
                    std::vector<TetMesh::Tuple> new_edges;
                    for (const TetMesh::Tuple& ti : newt) {
                        for (auto j = 0; j < 6; j++) {
                            new_edges.push_back(m.tuple_from_edge(ti.tid(m), j));
                        }
                    };
                    wmtk::unique_edge_tuples(m, new_edges);
                    op_tups.reserve(new_edges.size() * 3);
                    for (const Tuple& loc : new_edges) {
                        op_tups.emplace_back("edge_swap", loc);
                        op_tups.emplace_back("edge_swap_44", loc);
                        op_tups.emplace_back("edge_swap_56", loc);
                    }
                    return op_tups;
                };
            executor.priority = [&](auto& m, auto op, auto& t) { return m.get_length2(t); };
            total_success =
                wmtk::run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
        });
    if (check_surface_topology()) {
        warn_if_surface_topology_changed(sig_before, "swap_all_edges_all");
    }
    return total_success;
}


size_t TetOptimizerMesh::swap_all_edges_44()
{
    igl::Timer timer;
    double time;
    timer.start();
    auto collect_all_ops =
        wmtk::parallel_collect_edge_ops(*this, NUM_THREADS, [](auto&, const auto& e, auto& out) {
            out.emplace_back("edge_swap_44", e);
        });
    time = timer.getElapsedTime();
    logger().info("edge swap 44 prepare time: {:.4}s", time);
    size_t total_success = 0;
    SurfaceTopoSignature sig_before;
    if (check_surface_topology()) sig_before = surface_topology_signature();
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        "edge swap 44 operation",
        [&](auto& executor, auto& mesh) {
            executor.renew_neighbor_tuples = wmtk::renewal_edges;
            executor.priority = [&](auto& m, auto op, auto& t) { return m.get_length2(t); };
            total_success =
                wmtk::run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
        });
    if (check_surface_topology()) warn_if_surface_topology_changed(sig_before, "swap_all_edges_44");
    return total_success;
}

bool TetOptimizerMesh::swap_edge_44_before(const Tuple& t)
{
    swap_stage(SwapStage::attempt);
    if (!TetMesh::swap_edge_44_before(t)) {
        return swap_reject(SwapReject::base_before);
    }

    auto& cache = swap_cache.local();
    cache.is_surface_flip = false;

    auto incident_tets = get_incident_tids_for_edge(t);
    if (incident_tets.size() != 4) {
        return swap_reject(SwapReject::valence);
    }

    // bbox edges are never swapped.
    if (is_edge_on_bbox(t)) {
        return swap_reject(SwapReject::bbox);
    }
    // A tagged edge (any kind) IS the operated edge here, and this swap deletes it outright.
    if (m_track_feature_edges && m_feature_edge_attribute[t.eid(*this)].is_tagged()) {
        return swap_reject(SwapReject::feature_edge);
    }
    // Surface edges are allowed only as a topology-preserving surface diagonal flip. The base 4-4
    // swap is steered to the case that creates the new surface edge (c,d) by
    // swap_edge_44_accept_case; if no 4-4 diagonal yields (c,d) the swap is rejected. Route on the
    // direct incident-surface-face count so a genuine surface edge is never mistaken for interior.
    const int n_surf_faces = edge_incident_surface_face_count(t);
    if (n_surf_faces > 0) {
        swap_stage(SwapStage::surface_attempt);
        if (!allow_surface_swap()) return swap_reject(SwapReject::surface_not_allowed);
        if (!prepare_surface_flip(t, incident_tets)) return swap_reject(SwapReject::prepare_flip);
    } else if (!swap_before_interior(incident_tets)) {
        return swap_reject(SwapReject::interior_hook);
    }

    auto max_energy = -1.0;
    for (auto& l : incident_tets) {
        max_energy = std::max(cell_quality(l), max_energy);
    }
    cache.max_energy = max_energy;

    face_attribute_tracker(*this, incident_tets, m_face_attribute, cache.changed_faces);
    if (m_cover_input) cache_covers(incident_tets, cache.changed_covers);
    if (m_track_feature_edges) {
        feature_edges_cache(incident_tets, cache.changed_edges);
    }


    swap_stage(SwapStage::before_pass);
    return true;
}

bool TetOptimizerMesh::swap_edge_44_after(const Tuple& t)
{
    swap_stage(SwapStage::after_enter);
    if (!TetMesh::swap_edge_44_after(t)) return swap_reject(SwapReject::base_after);

    auto incident_tets = get_incident_tets_for_edge(t);

    auto& cache = swap_cache.local();
    auto max_energy = -1.0;
    for (auto& l : incident_tets) {
        if (is_inverted(l)) return swap_reject(SwapReject::after_inverted);
        auto q = get_quality(l);
        set_cell_quality(l.tid(*this), q);
        max_energy = std::max(q, max_energy);
    }

    if (!swap_quality_allowed(max_energy, cache.max_energy, cache.is_surface_flip)) {
        return swap_reject(SwapReject::after_quality);
    }

    std::vector<size_t> new_tids;
    new_tids.reserve(incident_tets.size());
    for (const Tuple& tet : incident_tets) new_tids.push_back(tet.tid(*this));
    if (!swap_after_cells(new_tids, cache.is_surface_flip))
        return swap_reject(SwapReject::after_cells);

    if (cache.is_surface_flip) {
        // The two new surface faces (a,c,d),(b,c,d) must stay within the Hausdorff envelope,
        // exactly like a surface-edge collapse / the 3->2 surface flip.
        if (surface_triangle_is_outside(cache.sf_a, cache.sf_c, cache.sf_d, cache.sf_face_attr))
            return swap_reject(SwapReject::after_envelope);
        if (surface_triangle_is_outside(cache.sf_b, cache.sf_c, cache.sf_d, cache.sf_face_attr))
            return swap_reject(SwapReject::after_envelope);
    }

    tracker_assign_after(*this, incident_tets, cache.changed_faces, m_face_attribute);
    if (m_track_feature_edges) {
        feature_edges_restore_region(incident_tets, cache.changed_edges);
    }


    if (cache.is_surface_flip) {
        // Re-tag the two new surface faces (the generic tracker reset them to interior). Net
        // surface change: -(a,b,c) -(a,b,d) +(a,c,d) +(b,c,d).
        auto [ft1, fid1] =
            tuple_from_face(std::array<size_t, 3>{{cache.sf_a, cache.sf_c, cache.sf_d}});
        auto [ft2, fid2] =
            tuple_from_face(std::array<size_t, 3>{{cache.sf_b, cache.sf_c, cache.sf_d}});
        (void)ft1;
        (void)ft2;
        m_face_attribute[fid1] = cache.sf_face_attr;
        m_face_attribute[fid2] = cache.sf_face_attr;
        // fid1 = (a,c,d), fid2 = (b,c,d): k[c,a,d] + k[d,b,c] (see prepare_surface_flip).
        const std::array<size_t, 3> abc{{cache.sf_a, cache.sf_b, cache.sf_c}};
        m_face_attribute[fid1].set_orientation_from(
            cache.sf_orientation,
            abc,
            std::array<size_t, 3>{{cache.sf_c, cache.sf_a, cache.sf_d}});
        m_face_attribute[fid2].set_orientation_from(
            cache.sf_orientation,
            abc,
            std::array<size_t, 3>{{cache.sf_d, cache.sf_b, cache.sf_c}});
        if (cache.sf_orientation_mismatch) ++m_inconsistent_orientation_flips;
        m_face_attribute[fid1].m_is_surface_fs = true;
        m_face_attribute[fid2].m_is_surface_fs = true;
        cnt_surface_swap++;
        cnt_surface_swap_44++;
    }
    if (m_cover_input) {
        const std::array<size_t, 4> flip{{cache.sf_a, cache.sf_b, cache.sf_c, cache.sf_d}};
        if (!restore_covers(
                new_tids,
                cache.changed_covers,
                cache.is_surface_flip ? &flip : nullptr))
            return swap_reject(SwapReject::after_envelope);
    }

    cnt_swap++;
    swap_stage(SwapStage::accepted);
    return true;
}

size_t TetOptimizerMesh::swap_all_edges_56()
{
    igl::Timer timer;
    double time;
    timer.start();
    auto collect_all_ops =
        wmtk::parallel_collect_edge_ops(*this, NUM_THREADS, [](auto&, const auto& e, auto& out) {
            out.emplace_back("edge_swap_56", e);
        });
    time = timer.getElapsedTime();
    logger().info("edge swap 56 prepare time: {:.4}s", time);
    size_t total_success = 0;
    SurfaceTopoSignature sig_before;
    if (check_surface_topology()) sig_before = surface_topology_signature();
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        "edge swap 56 operation",
        [&](auto& executor, auto& mesh) {
            executor.renew_neighbor_tuples = wmtk::renewal_edges;
            executor.priority = [&](auto& m, auto op, auto& t) { return m.get_length2(t); };
            total_success =
                wmtk::run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
        });
    if (check_surface_topology()) warn_if_surface_topology_changed(sig_before, "swap_all_edges_56");
    return total_success;
}

bool TetOptimizerMesh::swap_edge_56_before(const Tuple& t)
{
    swap_stage(SwapStage::attempt);
    if (!TetMesh::swap_edge_56_before(t)) {
        return swap_reject(SwapReject::base_before);
    }

    auto& cache = swap_cache.local();
    cache.is_surface_flip = false;

    const auto incident_tets = get_incident_tids_for_edge(t);
    if (incident_tets.size() != 5) {
        return swap_reject(SwapReject::valence);
    }
    // bbox edges are never swapped.
    if (is_edge_on_bbox(t)) {
        return swap_reject(SwapReject::bbox);
    }
    // A tagged edge (any kind) IS the operated edge here, and this swap deletes it outright.
    if (m_track_feature_edges && m_feature_edge_attribute[t.eid(*this)].is_tagged()) {
        return swap_reject(SwapReject::feature_edge);
    }
    // Surface edges are allowed only as a topology-preserving surface diagonal flip. The base 5-6
    // swap is steered to the fan that creates the new surface edge (c,d) by
    // swap_edge_56_accept_case; if no fan yields (c,d) the swap is rejected. Route on the direct
    // incident-surface-face count so a genuine surface edge is never mistaken for interior.
    const int n_surf_faces = edge_incident_surface_face_count(t);
    if (n_surf_faces > 0) {
        swap_stage(SwapStage::surface_attempt);
        if (!allow_surface_swap()) return swap_reject(SwapReject::surface_not_allowed);
        if (!prepare_surface_flip(t, incident_tets)) return swap_reject(SwapReject::prepare_flip);
    } else if (!swap_before_interior(incident_tets)) {
        return swap_reject(SwapReject::interior_hook);
    }

    double max_energy = -1.0;
    for (const size_t l : incident_tets) {
        max_energy = std::max(cell_quality(l), max_energy);
    }
    cache.max_energy = max_energy;

    face_attribute_tracker(*this, incident_tets, m_face_attribute, cache.changed_faces);
    if (m_cover_input) cache_covers(incident_tets, cache.changed_covers);
    if (m_track_feature_edges) {
        feature_edges_cache(incident_tets, cache.changed_edges);
    }


    swap_stage(SwapStage::before_pass);
    return true;
}

bool TetOptimizerMesh::swap_edge_56_after(const Tuple& t)
{
    swap_stage(SwapStage::after_enter);
    if (!TetMesh::swap_edge_56_after(t)) {
        return swap_reject(SwapReject::base_after);
    }

    /**
     * There is no need to check for inversion or energy here. The operation would have been
     * rejected already due to `swap_edge_56_energy()`.
     */

    const auto e1 = get_incident_tids_for_edge(t);
    const auto e2 = get_incident_tids_for_edge(t.switch_edge(*this));
    const auto tids = wmtk::set_union(e1, e2);

    auto& cache = swap_cache.local();
    double max_energy = -1.0;
    for (const size_t tid : tids) {
        const Tuple tet = tuple_from_tet(tid);
        auto q = get_quality(tet);
        set_cell_quality(tid, q);
        max_energy = std::max(q, max_energy);
    }

    if (!swap_after_cells(tids, cache.is_surface_flip)) return swap_reject(SwapReject::after_cells);

    if (cache.is_surface_flip) {
        // The two new surface faces (a,c,d),(b,c,d) must stay within the Hausdorff envelope.
        if (surface_triangle_is_outside(cache.sf_a, cache.sf_c, cache.sf_d, cache.sf_face_attr))
            return swap_reject(SwapReject::after_envelope);
        if (surface_triangle_is_outside(cache.sf_b, cache.sf_c, cache.sf_d, cache.sf_face_attr))
            return swap_reject(SwapReject::after_envelope);
    }

    tracker_assign_after(*this, tids, cache.changed_faces, m_face_attribute);
    if (m_track_feature_edges) {
        feature_edges_restore_region(tids, cache.changed_edges);
    }


    if (cache.is_surface_flip) {
        // Re-tag the two new surface faces (the generic tracker reset them to interior). Net
        // surface change: -(a,b,c) -(a,b,d) +(a,c,d) +(b,c,d).
        auto [ft1, fid1] =
            tuple_from_face(std::array<size_t, 3>{{cache.sf_a, cache.sf_c, cache.sf_d}});
        auto [ft2, fid2] =
            tuple_from_face(std::array<size_t, 3>{{cache.sf_b, cache.sf_c, cache.sf_d}});
        (void)ft1;
        (void)ft2;
        m_face_attribute[fid1] = cache.sf_face_attr;
        m_face_attribute[fid2] = cache.sf_face_attr;
        // fid1 = (a,c,d), fid2 = (b,c,d): k[c,a,d] + k[d,b,c] (see prepare_surface_flip).
        const std::array<size_t, 3> abc{{cache.sf_a, cache.sf_b, cache.sf_c}};
        m_face_attribute[fid1].set_orientation_from(
            cache.sf_orientation,
            abc,
            std::array<size_t, 3>{{cache.sf_c, cache.sf_a, cache.sf_d}});
        m_face_attribute[fid2].set_orientation_from(
            cache.sf_orientation,
            abc,
            std::array<size_t, 3>{{cache.sf_d, cache.sf_b, cache.sf_c}});
        if (cache.sf_orientation_mismatch) ++m_inconsistent_orientation_flips;
        m_face_attribute[fid1].m_is_surface_fs = true;
        m_face_attribute[fid2].m_is_surface_fs = true;
        cnt_surface_swap++;
        cnt_surface_swap_56++;
    }
    if (m_cover_input) {
        const std::array<size_t, 4> flip{{cache.sf_a, cache.sf_b, cache.sf_c, cache.sf_d}};
        if (!restore_covers(tids, cache.changed_covers, cache.is_surface_flip ? &flip : nullptr))
            return swap_reject(SwapReject::after_envelope);
    }

    cnt_swap++;
    swap_stage(SwapStage::accepted);
    return true;
}

} // namespace wmtk
