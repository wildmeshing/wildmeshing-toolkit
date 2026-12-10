#include "TetMesh.h"

#include <wmtk/AttributeCollection.hpp>
#include <wmtk/history/TrackedRecorder.hpp>
#include <wmtk/history/VolumeHistory.hpp>
#include <wmtk/threading/dynamic_parallel_for.hpp>
#include <wmtk/threading/parallel_for.hpp>
#include <wmtk/utils/EnableWarnings.hpp>
#include <wmtk/utils/TupleUtils.hpp>

#include <limits>
#include <optional>
#include <vector>

namespace wmtk {

namespace {
/**
 * The items (faces, edges) the tets own, in tet order and, within a tet, by local index:
 * `owned(i)` is the bit mask of the local items of tet slot i that i is the canonical owner of,
 * `make(i, j)` builds the entry for its local item j.
 *
 * On `num_threads` threads, in two passes over chunks of tets: the first computes the masks --
 * the ownership tests are what costs -- and counts each chunk's items, the second writes each
 * chunk's at its offset. The result is the same whatever the thread count, it is allocated once
 * at its exact size, and nothing beside it but the masks (a byte per tet) is ever held.
 */
template <class T, class Owned, class Make>
std::vector<T>
collect_owned(size_t n_tets, int num_threads, int n_local, Owned&& owned, Make&& make)
{
    constexpr size_t chunk = 4096;
    const size_t n_chunks = (n_tets + chunk - 1) / chunk;
    std::vector<uint8_t> mask(n_tets);
    std::vector<size_t> offset(n_chunks + 1, 0);
    threading::dynamic_parallel_for(n_tets, num_threads, chunk, [&](size_t b, size_t e) {
        size_t count = 0;
        for (size_t i = b; i < e; ++i) {
            mask[i] = owned(i);
            for (int j = 0; j < n_local; ++j) count += (mask[i] >> j) & 1;
        }
        offset[b / chunk + 1] = count;
    });
    for (size_t k = 0; k < n_chunks; ++k) offset[k + 1] += offset[k];
    std::vector<T> out(offset[n_chunks]);
    threading::dynamic_parallel_for(n_tets, num_threads, chunk, [&](size_t b, size_t e) {
        size_t w = offset[b / chunk];
        for (size_t i = b; i < e; ++i) {
            for (int j = 0; j < n_local; ++j) {
                if ((mask[i] >> j) & 1) out[w++] = make(i, j);
            }
        }
    });
    return out;
}
} // namespace

struct TetMesh::VolumeRecording
{
    std::shared_ptr<history::VolumeRecorder> recorder;
    std::function<Eigen::Vector3d(size_t)> position;
    /// The low part of a position (history::VertexMove::lo), if the mesh has them.
    std::function<Eigen::Vector3d(size_t)> low;
    std::function<std::optional<history::ExactPoint>(size_t)> exact;
    wmtk::threading::enumerable_thread_specific<history::VolumeCapture> before;
};

// Atomically reserve `n` contiguous fresh tet slots from the preallocated storage.
// Returns the first index of the block, or -1 if the reservation would exceed the
// preallocated capacity -- in that case the caller must abort the operation. On the
// (rare) failure the counter is left advanced; those unusable slots are reclaimed at
// the next consolidate_mesh(). This is the only place the tet counter grows during
// operations, and it never resizes the storage (no more thread-safe growth).
size_t TetMesh::request_tet_slots(size_t n)
{
    return m_tet_connectivity.request(n);
}

size_t TetMesh::request_vert_slots(size_t n)
{
    return m_vertex_connectivity.request(n);
}

size_t TetMesh::cell_slot_bound(const Tuple& t) const
{
    const auto& tet = m_tet_connectivity[t.tid(*this)];
    size_t n = 0;
    for (int j = 0; j < 4; ++j) {
        n += m_vertex_connectivity[tet[j]].m_conn_tets.size();
    }
    return n;
}

void TetMesh::reserve_free_slots(size_t cells, size_t verts)
{
    bool grown = false;
    if (m_tet_connectivity.capacity() - m_tet_connectivity.live() < cells) {
        const size_t cap = m_tet_connectivity.capacity();
        const size_t newcap = std::max(m_tet_connectivity.live() + cells, cap + cap / 2);
        m_tet_connectivity.resize(newcap);
        if (p_tet_attrs) p_tet_attrs->resize(newcap);
        if (p_face_attrs) p_face_attrs->resize(4 * newcap);
        if (p_edge_attrs) p_edge_attrs->resize(6 * newcap);
        grown = true;
    }
    if (m_vertex_connectivity.capacity() - m_vertex_connectivity.live() < verts) {
        const size_t cap = m_vertex_connectivity.capacity();
        const size_t newcap = std::max(m_vertex_connectivity.live() + verts, cap + cap / 2);
        m_vertex_connectivity.resize(newcap);
        resize_vertex_mutex(newcap);
        if (p_vertex_attrs) p_vertex_attrs->resize(newcap);
        grown = true;
    }
    if (grown) on_slot_storage_grown();
}

size_t TetMesh::get_next_empty_slot_t()
{
    return request_tet_slots(1);
}

size_t TetMesh::get_next_empty_slot_v()
{
    return request_vert_slots(1);
}

TetMesh::TetMesh()
{
    // p_vertex_attrs = &vertex_attrs;
    // p_edge_attrs = &edge_attrs;
    // p_face_attrs = &face_attrs;
    // p_tet_attrs = &tet_attrs;
}

void TetMesh::init(size_t n_vertices, const std::vector<std::array<size_t, 4>>& tets)
{
    // Preallocate spare capacity so operations can grab fresh slots without
    // resizing the storage. Only [0, live) is filled; the rest is spare capacity
    // that operations consume (and fail past). See reserved_capacity().
    const size_t vcap = reserved_capacity(n_vertices);
    const size_t tcap = reserved_capacity(tets.size());
    m_vertex_connectivity.resize(vcap);
    m_tet_connectivity.resize(tcap);
    m_vertex_connectivity.set_live(n_vertices);
    m_tet_connectivity.set_live(tets.size());
    m_attr_tail_clean = false;
    for (int i = 0; i < tets.size(); i++) {
        m_tet_connectivity[i].m_indices = tets[i];
        for (int j = 0; j < 4; j++) {
            assert(tets[i][j] < vert_capacity());
            m_vertex_connectivity[tets[i][j]].m_conn_tets.push_back(i);
        }
    }

    // concurrent
    resize_vertex_mutex(vcap);

    // resize attributes to the preallocated capacity
    if (p_vertex_attrs != nullptr) {
        p_vertex_attrs->resize(vcap);
    }
    if (p_tet_attrs != nullptr) {
        p_tet_attrs->resize(tcap);
    }
    if (p_face_attrs != nullptr) {
        p_face_attrs->resize(4 * tcap);
    }
    if (p_edge_attrs != nullptr) {
        p_edge_attrs->resize(6 * tcap);
    }
}

void TetMesh::init_with_isolated_vertices(
    size_t n_vertices,
    const std::vector<std::array<size_t, 4>>& tets)
{
    const size_t vcap = reserved_capacity(n_vertices);
    const size_t tcap = reserved_capacity(tets.size());
    m_vertex_connectivity.clear();
    m_vertex_connectivity.resize(vcap);
    m_tet_connectivity.clear();
    m_tet_connectivity.resize(tcap);
    m_vertex_connectivity.set_live(n_vertices);
    m_tet_connectivity.set_live(tets.size());
    m_attr_tail_clean = false;
    for (size_t i = 0; i < tets.size(); i++) {
        m_tet_connectivity[i].m_indices = tets[i];
        for (int j = 0; j < 4; j++) {
            assert(tets[i][j] < vert_capacity());
            m_vertex_connectivity[tets[i][j]].m_conn_tets.push_back(i);
        }
    }

    for (size_t i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_conn_tets.empty()) {
            m_vertex_connectivity[i].m_is_removed = true;
        }
    }

    // concurrent
    resize_vertex_mutex(vcap);

    // resize attributes to the preallocated capacity
    if (p_vertex_attrs) {
        p_vertex_attrs->clear();
        p_vertex_attrs->resize(vcap);
    }
    if (p_tet_attrs) {
        p_tet_attrs->clear();
        p_tet_attrs->resize(tcap);
    }
    if (p_face_attrs) {
        p_face_attrs->clear();
        p_face_attrs->resize(4 * tcap);
    }
    if (p_edge_attrs) {
        p_edge_attrs->clear();
        p_edge_attrs->resize(6 * tcap);
    }
}

void TetMesh::init(const MatrixXi& T)
{
    size_t n_vertices = T.maxCoeff() + 1;

    std::vector<std::array<size_t, 4>> tets;
    tets.resize(T.rows());

    for (int i = 0; i < T.rows(); ++i) {
        for (int j = 0; j < 4; ++j) {
            tets[i][j] = T(i, j);
        }
    }

    TetMesh::init_with_isolated_vertices(n_vertices, tets);
}


std::vector<TetMesh::Tuple> TetMesh::get_edges() const
{
    // One entry per edge, not six. get_faces() right below already works this way: an
    // edge's canonical representative is the one whose eid() -- the lowest tet id
    // carrying it, times six, plus the local edge -- points back at this (tid, j). So the
    // duplicates can be rejected as they are generated instead of being collected,
    // sorted and uniqued afterwards.
    //
    // The old form built 6 * tet_capacity() entries of (v0, v1, Tuple) at 56 bytes each,
    // sorted all of them, and copied the survivors into a second vector. On a mesh with
    // 18M tets that is roughly 6 GB of staging plus a 108M-element sort, to produce a
    // result 6x smaller.
    //
    // The output is still ordered by (min vid, max vid), and the representative is now
    // well defined rather than whatever an unstable std::sort happened to leave first
    // among the six copies of each edge.
    //
    // The ownership test (eid() walks both vertices' tet lists) is most of the cost and reads
    // the mesh only, so it runs on NUM_THREADS threads (see collect_owned); each edge is found
    // exactly once, so the list is the same whatever the thread count.
    using Entry = std::pair<std::pair<size_t, size_t>, TetMesh::Tuple>;
    std::vector<Entry> edges = collect_owned<Entry>(
        size_t(tet_capacity()),
        NUM_THREADS,
        6,
        [this](size_t i) {
            uint8_t mask = 0;
            if (m_tet_connectivity[i].m_is_removed) return mask;
            for (int j = 0; j < 6; j++) {
                // Owned unless some lower-numbered tet carries this edge.
                if (tuple_from_edge(i, j).eid(*this) == 6 * i + j) mask |= uint8_t(1u << j);
            }
            return mask;
        },
        [this](size_t i, int j) {
            const auto tup = tuple_from_edge(i, j);
            size_t v0 = tup.vid(*this);
            size_t v1 = tup.switch_vertex(*this).vid(*this);
            if (v0 > v1) std::swap(v0, v1);
            return Entry(std::make_pair(v0, v1), tup);
        });
    std::sort(edges.begin(), edges.end(), [](const auto& a, const auto& b) {
        return a.first < b.first;
    });
    std::vector<TetMesh::Tuple> uniq_edges;
    uniq_edges.reserve(edges.size());
    for (auto& [key, e] : edges) uniq_edges.push_back(e);
    return uniq_edges;
}


void TetMesh::for_each_face(const std::function<void(const TetMesh::Tuple&)>& func)
{
    for (int i = 0; i < tet_capacity(); i++) {
        if (!tuple_from_tet(i).is_valid(*this)) continue;
        for (int j = 0; j < 4; j++) {
            auto tup = tuple_from_face(i, j);
            if (tup.fid(*this) == 4 * i + j) {
                func(tup);
            }
        }
    }
}


std::vector<TetMesh::Tuple> TetMesh::get_faces() const
{
    // Allocated once at its exact size (see collect_owned). Grown by doubling, the vector held
    // both buffers at its last reallocation -- 187M faces x 40 bytes is 7.5 GB of payload on
    // Thingi10K 338910, and the transient peak was far worse.
    return collect_owned<TetMesh::Tuple>(
        size_t(tet_capacity()),
        NUM_THREADS,
        4,
        [this](size_t i) {
            uint8_t mask = 0;
            if (m_tet_connectivity[i].m_is_removed) return mask;
            for (int j = 0; j < 4; j++) {
                if (tuple_from_face(i, j).fid(*this) == 4 * i + j) mask |= uint8_t(1u << j);
            }
            return mask;
        },
        [this](size_t i, int j) { return tuple_from_face(i, j); });
}


bool TetMesh::check_mesh_connectivity_validity() const
{
    std::vector<std::vector<size_t>> conn_tets(vert_capacity());
    for (size_t i = 0; i < tet_capacity(); i++) {
        if (m_tet_connectivity[i].m_is_removed) continue;
        for (int j = 0; j < 4; j++) conn_tets[m_tet_connectivity[i][j]].push_back(i);
    }


    for (auto& tets : conn_tets) {
        auto tmp = tets;
        vector_unique(tets);
        assert(tmp == tets);
    }

    // check conn_tets duplication, order, amount ...
    for (size_t i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;
        assert(!m_vertex_connectivity[i].m_conn_tets.empty());
        assert(m_vertex_connectivity[i].m_conn_tets == conn_tets[i]);
    }

    // check is_removed
    for (size_t i = 0; i < tet_capacity(); i++) {
        if (m_tet_connectivity[i].m_is_removed) continue;
        for (int j = 0; j < 4; j++)
            assert(
                !m_vertex_connectivity[m_tet_connectivity[i][j]].m_is_removed &&
                "m_vertex_connectivity[m_tet_connectivity[i][j]].m_is_removed");
    }
    for (size_t i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;
        for (size_t tid : m_vertex_connectivity[i].m_conn_tets)
            assert(!m_tet_connectivity[tid].m_is_removed && "m_tet_connectivity[tid].m_is_removed");
    }

    // check tuple
    for (size_t i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;
        Tuple loc = tuple_from_vertex(i);
        check_tuple_validity(loc);
        //
        Tuple locv = switch_vertex(loc);
        Tuple loce = switch_edge(loc);
        Tuple locf = switch_face(loc);
        auto loct = switch_tetrahedron(loc);
        check_tuple_validity(locv);
        check_tuple_validity(loce);
        check_tuple_validity(locf);
        if (loct.has_value()) {
            check_tuple_validity(loct.value());
        }
    }
    for (size_t i = 0; i < tet_capacity(); i++) {
        if (m_tet_connectivity[i].m_is_removed) continue;
        Tuple loc = tuple_from_tet(i);
        check_tuple_validity(loc);
        //
        Tuple locv = switch_vertex(loc);
        Tuple loce = switch_edge(loc);
        Tuple locf = switch_face(loc);
        auto loct = switch_tetrahedron(loc);
        check_tuple_validity(locv);
        check_tuple_validity(loce);
        check_tuple_validity(locf);
        if (loct.has_value()) {
            check_tuple_validity(loct.value());
        }
    }

    return true;
}


std::vector<TetMesh::Tuple> TetMesh::get_tets() const
{
    std::vector<TetMesh::Tuple> tets;
    tets.reserve(tet_capacity());
    for (auto i = 0; i < tet_capacity(); i++) {
        auto& t = m_tet_connectivity[i];
        if (t.m_is_removed) continue;
        tets.emplace_back(tuple_from_tet(i));

        assert(tets.back().tid(*this) == i);
        assert(tets.back().is_valid(*this));
    }
    return tets;
}


std::vector<TetMesh::Tuple> TetMesh::get_vertices() const
{
    std::vector<TetMesh::Tuple> verts;
    verts.reserve(vert_capacity());
    for (auto i = 0; i < vert_capacity(); i++) {
        auto& vc = m_vertex_connectivity[i];
        if (vc.m_is_removed) continue;
        assert(!vc.m_conn_tets.empty());

        verts.emplace_back(tuple_from_vertex(i));

        assert(verts.back().vid(*this) == i);
        assert(verts.back().is_valid(*this));
    }
    return verts;
}

bool TetMesh::smooth_vertex(const Tuple& loc0)
{
    if (!smooth_before(loc0)) return false;
    if (dry_run()) return true;
    const bool check = checks_tracked_surface();
    if (check) tracked_surface_before({loc0.vid(*this)}, false);
    if (m_volume_history) volume_history_before({loc0.vid(*this)});
    start_protect_attributes();
    const bool ok = smooth_after(loc0) && invariants(get_one_ring_tets_for_vertex(loc0)) &&
                    (!check || tracked_surface_after({loc0.vid(*this)}, false));
    if (m_check_smoothing_stays_in_star) check_smoothing_stayed_in_star(loc0.vid(*this));
    if (!ok) {
        rollback_protected_attributes();
        return false;
    }
    if (m_surface_history) {
        const auto edits = surface_history_commit(history::EditKind::move_vertices, {}, {}, false);
        if (m_volume_history) {
            const size_t v = loc0.vid(*this);
            volume_history_commit(history::VolumeOp::smooth, edits, {v}, {v});
        }
    }
    if (m_curve_history) curve_history_commit(history::EditKind::move_vertices, {}, {});
    release_protect_attributes();

    return true;
}

void TetMesh::check_smoothing_stayed_in_star(const size_t vid)
{
    const auto& tets = m_tet_connectivity;
    const auto tet_has = [&](size_t tid, const int* local, int n) {
        for (int k = 0; k < n; ++k) {
            if (tets[tid][local[k]] == vid) return true;
        }
        return false;
    };
    const int all4[4] = {0, 1, 2, 3};
    std::vector<size_t> recorded;
    const auto first_outside = [&](AbstractAttributeContainer* c, auto in_star) {
        recorded.clear();
        if (c != nullptr) c->append_recorded(recorded);
        for (const size_t i : recorded) {
            if (!in_star(i)) return std::optional<size_t>(i);
        }
        return std::optional<size_t>();
    };

    const char* kind = "vertex";
    std::optional<size_t> bad = first_outside(p_vertex_attrs, [&](size_t v) { return v == vid; });
    if (!bad) {
        kind = "edge";
        bad = first_outside(p_edge_attrs, [&](size_t e) {
            return tet_has(e / 6, m_local_edges[e % 6].data(), 2);
        });
    }
    if (!bad) {
        kind = "face";
        bad = first_outside(p_face_attrs, [&](size_t f) {
            return tet_has(f / 4, m_local_faces[f % 4].data(), 3);
        });
    }
    if (!bad) {
        kind = "tet";
        bad = first_outside(p_tet_attrs, [&](size_t t) { return tet_has(t, all4, 4); });
    }
    if (!bad) return;
    // Drop the record without writing it back: the write-back is the race this check prevents.
    release_protect_attributes();
    log_and_throw_error(
        "Smoothing vertex {} reached {} {}, outside its star, through non-const attribute access. "
        "Smoothing runs non-adjacent vertices concurrently without locks, and a rejected smooth "
        "writes every entry it reached back: read anything outside the star through a const view "
        "(std::as_const).",
        vid,
        kind,
        *bad);
}


TetMesh::Tuple TetMesh::tuple_from_edge(size_t tid, int local_eid) const
{
    assert(tid < tet_capacity());
    assert(local_eid >= 0 && local_eid < m_local_edges.size());

    size_t vid = m_tet_connectivity[tid][m_local_edges[local_eid][0]];
    size_t fid = m_map_edge2face[local_eid];
    return Tuple(*this, vid, local_eid, fid, tid);
}

TetMesh::Tuple TetMesh::tuple_from_face(size_t tid, int local_fid) const
{
    assert(tid < tet_capacity());
    assert(local_fid >= 0 && local_fid < m_local_faces.size());

    size_t vid = m_tet_connectivity[tid][m_local_faces[local_fid][0]];
    int lvid1 = m_local_faces[local_fid][0];
    int lvid2 = m_local_faces[local_fid][1];
    int eid = -1;
    for (int i = 0; i < 6; i++) {
        if ((m_local_edges[i][0] == lvid1 && m_local_edges[i][1] == lvid2) ||
            (m_local_edges[i][0] == lvid2 && m_local_edges[i][1] == lvid1)) {
            eid = i;
            break;
        }
    }
    int fid = m_map_edge2face[local_fid];
    return Tuple(*this, vid, eid, local_fid, tid);
}

size_t TetMesh::lowest_common_tet(const size_t v0_id, const size_t v1_id, const size_t v2_id) const
{
    const auto& t0 = m_vertex_connectivity[v0_id].m_conn_tets;
    const auto& t1 = m_vertex_connectivity[v1_id].m_conn_tets;
    const auto& t2 = m_vertex_connectivity[v2_id].m_conn_tets;

    // Scan the SMALLEST of the three fans and test the other two vertices against each
    // candidate tet, rather than merging all three in lockstep.
    //
    // The lockstep merge advances every pointer, so it costs O(|t0| + |t1| + |t2|) --
    // set by the LARGEST fan. That is fine when the fans are all ~20-30, which is the
    // valence of a well-shaped tet mesh, and it is why the merge was written that way.
    // It collapses when the fans are skewed. On Thingi10K model 71263 a split cascade
    // drove two vertices to 5494 and 10896 incident tets while the third had 10: the
    // merge walked ~16k entries to find a tet that 10 candidates would have located.
    // split_edge_before calls this four times per incident tet, so the pass stopped
    // making visible progress -- 98.5% of samples sat in this function.
    //
    // Scanning the smallest fan costs O(min fan) with a four-element check per candidate,
    // so it is comparable at normal valence and bounded by the *best* vertex rather than
    // the worst when the mesh degenerates.
    //
    // m_conn_tets is sorted, so scanning upward returns the lowest common tet id -- the
    // canonicalisation the global face id depends on, since a face shared by two tets
    // must get the same id from either side.
    const std::vector<size_t>* fan = &t0;
    size_t other_a = v1_id;
    size_t other_b = v2_id;
    if (t1.size() < fan->size()) {
        fan = &t1;
        other_a = v0_id;
        other_b = v2_id;
    }
    if (t2.size() < fan->size()) {
        fan = &t2;
        other_a = v0_id;
        other_b = v1_id;
    }

    for (const size_t tid : *fan) {
        const auto& conn = m_tet_connectivity[tid];
        if (conn.find(other_a) >= 0 && conn.find(other_b) >= 0) {
            return tid;
        }
    }
    return std::numeric_limits<size_t>::max();
}

std::tuple<TetMesh::Tuple, size_t> TetMesh::tuple_from_face(const std::array<size_t, 3>& vids) const
{
    const auto found = try_tuple_from_face(vids);
    // Most callers ask for a face they know exists, and a miss is a bug worth catching. The
    // ones for which absence is a legitimate answer -- collapse_edge_after, asking for a face
    // the collapse may have just removed -- call try_tuple_from_face instead.
    assert(found.has_value());
    return found.value_or(std::make_tuple(Tuple(), std::numeric_limits<size_t>::max()));
}

std::optional<std::tuple<TetMesh::Tuple, size_t>> TetMesh::try_tuple_from_face(
    const std::array<size_t, 3>& vids) const
{
    size_t v0_id = vids[0];
    size_t v1_id = vids[1];
    size_t v2_id = vids[2];

    size_t global_tid = std::numeric_limits<size_t>::max();

    // find lowest common tet id
    {
        const auto& t0 = m_vertex_connectivity[v0_id].m_conn_tets;
        const auto& t1 = m_vertex_connectivity[v1_id].m_conn_tets;
        const auto& t2 = m_vertex_connectivity[v2_id].m_conn_tets;

        if (t0.empty() || t1.empty() || t2.empty()) {
            return std::nullopt; // a vertex the collapse left isolated
        }

        global_tid = lowest_common_tet(v0_id, v1_id, v2_id);
        if (global_tid == std::numeric_limits<size_t>::max()) {
            return std::nullopt; // the three vertices no longer share a tet
        }
    }

    //// alternative implementation but slower
    //{
    //    // make v0 the one with the fewest incident tets
    //    if (m_vertex_connectivity[v1_id].m_conn_tets.size() <
    //        m_vertex_connectivity[v0_id].m_conn_tets.size()) {
    //        std::swap(v0_id, v1_id);
    //    }
    //    if (m_vertex_connectivity[v2_id].m_conn_tets.size() <
    //        m_vertex_connectivity[v0_id].m_conn_tets.size()) {
    //        std::swap(v0_id, v2_id);
    //    }
    //
    //    for (const size_t tid : m_vertex_connectivity[v0_id].m_conn_tets) {
    //        bool v1_found = false;
    //        bool v2_found = false;
    //        for (const size_t vid : m_tet_connectivity[tid].m_indices) {
    //            if (vid == v1_id) {
    //                v1_found = true;
    //                if (v2_found) {
    //                    break;
    //                }
    //            }
    //            if (vid == v2_id) {
    //                v2_found = true;
    //                if (v1_found) {
    //                    break;
    //                }
    //            }
    //        }
    //        if (v1_found && v2_found) {
    //            // global_tid = std::min(global_tid, tid);
    //            global_tid = tid;
    //            break;
    //        }
    //    }
    //
    //    if (global_tid == std::numeric_limits<size_t>::max()) {
    //        return {Tuple(), -1};
    //    }
    //}

    // tid
    Tuple face;
    face.m_global_tid = global_tid;
    // fid
    std::array<int, 3> f;
    // for (int j = 0; j < 3; j++) {
    //     f[j] = m_tet_connectivity[face.m_global_tid].find(vids[j]);
    // }
    {
        const auto& vs = m_tet_connectivity[face.m_global_tid];
        int k = 0;
        for (int j = 0; j < 4; ++j) {
            if (vs[j] == vids[0] || vs[j] == vids[1] || vs[j] == vids[2]) {
                f[k++] = j;
            }
        }
    }
    std::sort(f.begin(), f.end());
    face.m_local_fid =
        std::find(m_local_faces.begin(), m_local_faces.end(), f) - m_local_faces.begin();
    // eid
    face.m_local_eid = m_local_edges_in_a_face[face.m_local_fid][0];
    // vid
    face.m_global_vid = m_tet_connectivity[face.m_global_tid][m_local_edges[face.m_local_eid][0]];

    size_t global_fid = face.m_global_tid * 4 + face.m_local_fid;

    face.m_hash = m_tet_connectivity[face.m_global_tid].hash;

    assert(face.is_valid(*this));
    assert(face.fid(*this) == global_fid);

    return std::make_tuple(face, global_fid);

    // auto tmp = set_intersection(
    //     m_vertex_connectivity[vids[0]].m_conn_tets,
    //     m_vertex_connectivity[vids[1]].m_conn_tets);
    // auto n12_t_ids = set_intersection(tmp, m_vertex_connectivity[vids[2]].m_conn_tets);
    // if (n12_t_ids.size() == 0 || n12_t_ids.size() > 2) {
    //     return {Tuple(), -1};
    // }

    //// tid
    // Tuple face;
    // face.m_global_tid = n12_t_ids[0];
    // if (n12_t_ids.size() > 1 && n12_t_ids[1] < n12_t_ids[0]) face.m_global_tid = n12_t_ids[1];
    //// fid
    // std::array<int, 3> f;
    // for (int j = 0; j < 3; j++) {
    //     f[j] = m_tet_connectivity[face.m_global_tid].find(vids[j]);
    // }
    // std::sort(f.begin(), f.end());
    // face.m_local_fid =
    //     std::find(m_local_faces.begin(), m_local_faces.end(), f) - m_local_faces.begin();
    //// eid
    // face.m_local_eid = m_local_edges_in_a_face[face.m_local_fid][0];
    //// vid
    // face.m_global_vid =
    // m_tet_connectivity[face.m_global_tid][m_local_edges[face.m_local_eid][0]];

    // size_t global_fid = face.m_global_tid * 4 + face.m_local_fid;

    // face.m_hash = m_tet_connectivity[face.m_global_tid].hash;

    // assert(face.is_valid(*this));
    // assert(face.fid(*this) == global_fid);

    // return std::make_tuple(face, global_fid);
}

std::tuple<TetMesh::Tuple, size_t> TetMesh::tuple_from_face(const simplex::Face& f) const
{
    return tuple_from_face(f.vertices());
}

TetMesh::Tuple TetMesh::tuple_from_edge(const std::array<size_t, 2>& vids) const
{
    auto tets = set_intersection(
        m_vertex_connectivity[vids[0]].m_conn_tets,
        m_vertex_connectivity[vids[1]].m_conn_tets);
    if (tets.empty()) return Tuple();

    auto tid = tets.front();
    auto local_ind = m_tet_connectivity[tid].m_indices;

    for (auto local_eid = 0; local_eid < 6; local_eid++) {
        auto [l0, l1] = m_local_edges[local_eid];
        auto v0 = local_ind[l0], v1 = local_ind[l1];
        if (v0 != vids[0] && v1 != vids[0]) continue;
        if (v0 != vids[1] && v1 != vids[1]) continue;
        return tuple_from_edge(tid, local_eid);
    }
    return Tuple();
}


TetMesh::Tuple TetMesh::tuple_from_vertex(size_t vid) const
{
    assert(vid < vert_capacity());
    if (m_vertex_connectivity[vid].m_is_removed) return Tuple();

    size_t tid = m_vertex_connectivity[vid].m_conn_tets[0];
    int j = m_tet_connectivity[tid].find(vid);
    int eid = m_map_vertex2edge[j];
    int fid = m_map_edge2face[eid];

    return Tuple(*this, vid, eid, fid, tid);
}

TetMesh::Tuple TetMesh::tuple_from_tet(size_t tid) const
{
    assert(tid < tet_capacity());
    if (m_tet_connectivity[tid].m_is_removed) return Tuple();

    size_t vid = m_tet_connectivity[tid][0];
    int eid = m_map_vertex2edge[0];
    int fid = m_map_edge2face[eid];
    return Tuple(*this, vid, eid, fid, tid);
}

TetMesh::Tuple TetMesh::tuple_from_vids(size_t vid0, size_t vid1, size_t vid2, size_t vid3) const
{
    const auto& vf0 = m_vertex_connectivity[vid0];
    const auto& vf1 = m_vertex_connectivity[vid1];
    const auto& vf2 = m_vertex_connectivity[vid2];
    const auto& vf3 = m_vertex_connectivity[vid3];

    const std::vector<size_t> tets01 = set_intersection(vf0.m_conn_tets, vf1.m_conn_tets);
    const std::vector<size_t> tets012 = set_intersection(tets01, vf2.m_conn_tets);
    const std::vector<size_t> tets0123 = set_intersection(tets012, vf3.m_conn_tets);

    if (tets0123.size() != 1) {
        log_and_throw_error("Cannot find tet with vids ({},{},{},{})", vid0, vid1, vid2, vid3);
    }

    const size_t tid = tets0123[0];

    const auto& tc = m_tet_connectivity[tid].m_indices;
    size_t local_vid = -1;
    for (int i = 0; i < 4; ++i) {
        if (tc[i] == vid0) {
            local_vid = i;
            break;
        }
    }
    assert(local_vid != -1);

    const size_t eid = m_tet_connectivity[tid].find_local_edge(vid0, vid1);
    const size_t fid = m_tet_connectivity[tid].find_local_face(vid0, vid1, vid2);

    return Tuple(*this, vid0, eid, fid, tid);
}

simplex::Tet TetMesh::simplex_from_tet(const Tuple& t) const
{
    return simplex_from_tet(t.tid(*this));
}

simplex::Tet TetMesh::simplex_from_tet(const size_t tid) const
{
    const auto v = oriented_tet_vids(tid);
    const simplex::Tet tet(v[0], v[1], v[2], v[3]);
    return tet;
}

simplex::Face TetMesh::simplex_from_face(const Tuple& t) const
{
    const auto vs = get_face_vids(t);
    return simplex::Face(vs[0], vs[1], vs[2]);
}

simplex::Edge TetMesh::simplex_from_edge(const Tuple& t) const
{
    size_t v0 = t.vid(*this);
    size_t v1 = t.switch_vertex(*this).vid(*this);
    return simplex::Edge(v0, v1);
}


std::array<TetMesh::Tuple, 4> TetMesh::oriented_tet_vertices(const Tuple& t) const
{
    std::array<Tuple, 4> vs;
    for (int j = 0; j < 4; j++) {
        vs[j].m_global_vid = m_tet_connectivity[t.m_global_tid][j];
        vs[j].m_local_eid = m_map_vertex2edge[j];
        vs[j].m_local_fid = m_map_edge2face[vs[j].m_local_eid];
        vs[j].m_global_tid = t.m_global_tid;
    }
    return vs;
}

std::array<size_t, 4> TetMesh::oriented_tet_vids(const Tuple& t) const
{
    return oriented_tet_vids(t.m_global_tid);
}

std::array<size_t, 4> TetMesh::oriented_tet_vids(const size_t tid) const
{
    return m_tet_connectivity[tid].m_indices;
}

std::array<TetMesh::Tuple, 3> TetMesh::get_face_vertices(const Tuple& t) const
{
    std::array<Tuple, 3> vs;
    vs[0] = t;
    vs[1] = switch_vertex(t);
    vs[2] = switch_vertex(switch_edge(t));
    return vs;
}

std::array<size_t, 3> TetMesh::get_face_vids(const Tuple& t) const
{
    std::array<size_t, 3> vs;
    vs[0] = t.vid(*this);
    vs[1] = t.switch_vertex(*this).vid(*this);
    vs[2] = t.switch_edge(*this).switch_vertex(*this).vid(*this);
    return vs;
}

std::array<TetMesh::Tuple, 6> TetMesh::tet_edges(const Tuple& t) const
{
    std::array<Tuple, 6> es;
    for (int j = 0; j < 6; j++) {
        es[j].m_local_eid = j;
        es[j].m_local_fid = m_map_edge2face[j];

        es[j].m_global_vid = m_tet_connectivity[t.m_global_tid][m_local_edges[j][0]];
        es[j].m_global_tid = t.m_global_tid;
    }
    return es;
}

const std::vector<size_t>& TetMesh::get_one_ring_tids_for_vertex(const Tuple& t) const
{
    return get_one_ring_tids_for_vertex(t.m_global_vid);
}

const std::vector<size_t>& TetMesh::get_one_ring_tids_for_vertex(const size_t vid) const
{
    // The fan IS the stored connectivity, so hand it back rather than copying it. Matches
    // TriMesh::get_one_ring_fids_for_vertex, which has always returned a reference.
    return m_vertex_connectivity[vid].m_conn_tets;
}


std::vector<TetMesh::Tuple> TetMesh::get_one_ring_tets_for_vertex(const Tuple& t) const
{
    std::vector<Tuple> tets;
    auto& tids = m_vertex_connectivity[t.m_global_vid].m_conn_tets;
    tets.reserve(tids.size());
    for (auto t_id : tids) {
        tets.emplace_back(tuple_from_tet(t_id));
    }
    return tets;
}

std::vector<TetMesh::Tuple> TetMesh::get_one_ring_vertices_for_vertex(const Tuple& t) const
{
    const auto& tids = m_vertex_connectivity[t.m_global_vid].m_conn_tets;
    std::vector<size_t> v_ids;
    v_ids.reserve(tids.size() * 4);
    for (size_t t_id : tids) {
        for (size_t j = 0; j < 4; j++) {
            v_ids.push_back(m_tet_connectivity[t_id][j]);
        }
    }
    vector_unique(v_ids);
    vector_erase(v_ids, t.m_global_vid);
    std::vector<Tuple> vertices;
    vertices.reserve(v_ids.size());
    for (auto v_id : v_ids) {
        vertices.push_back(tuple_from_vertex(v_id));
    }
    return vertices;
}

std::vector<size_t> TetMesh::get_one_ring_vids_for_vertex(size_t vid) const
{
    std::vector<size_t> v_ids;
    v_ids.reserve(m_vertex_connectivity[vid].m_conn_tets.size() * 4);
    for (size_t t_id : m_vertex_connectivity[vid].m_conn_tets) {
        for (size_t j = 0; j < 4; j++) {
            v_ids.push_back(m_tet_connectivity[t_id][j]);
        }
    }
    vector_unique(v_ids);
    vector_erase(v_ids, vid);
    return v_ids;
}

std::vector<size_t> TetMesh::get_one_ring_vids_for_vertex_adj(size_t vid) const
{
    std::vector<size_t> v_ids;
    v_ids.reserve(m_vertex_connectivity[vid].m_conn_tets.size() * 4);
    for (size_t t_id : m_vertex_connectivity[vid].m_conn_tets) {
        for (size_t j = 0; j < 4; j++) {
            v_ids.push_back(m_tet_connectivity[t_id][j]);
        }
    }
    vector_unique(v_ids);
    vector_erase(v_ids, vid);
    return v_ids;
}

std::vector<size_t> TetMesh::get_one_ring_vids_for_vertex(size_t vid, std::vector<size_t>& cache)
{
    cache.clear();
    for (size_t t_id : m_vertex_connectivity[vid].m_conn_tets) {
        for (size_t j = 0; j < 4; j++) {
            cache.push_back(m_tet_connectivity[t_id][j]);
        }
    }
    return cache;
}

std::vector<size_t> TetMesh::get_one_ring_vids_for_vertex_adj(
    size_t vid,
    std::vector<size_t>& cache)
{
    cache.clear();
    for (size_t t_id : m_vertex_connectivity[vid].m_conn_tets) {
        for (size_t j = 0; j < 4; j++) {
            cache.push_back(m_tet_connectivity[t_id][j]);
        }
    }
    return cache;
}

std::vector<TetMesh::Tuple> TetMesh::get_incident_tets_for_edge(const Tuple& t) const
{
    size_t v1_id = m_tet_connectivity[t.m_global_tid][m_local_edges[t.m_local_eid][0]];
    size_t v2_id = m_tet_connectivity[t.m_global_tid][m_local_edges[t.m_local_eid][1]];
    return get_incident_tets_for_edge(v1_id, v2_id);
}

std::vector<TetMesh::Tuple> TetMesh::get_incident_tets_for_edge(
    const size_t vid0,
    const size_t vid1) const
{
    const auto tids = get_incident_tids_for_edge(vid0, vid1);
    std::vector<Tuple> tets;
    tets.reserve(tids.size());
    for (size_t t_id : tids) {
        tets.push_back(tuple_from_tet(t_id));
        assert(tets.back().is_valid(*this));
    }
    return tets;
}

std::vector<size_t> TetMesh::get_incident_tids_for_edge(const Tuple& t) const
{
    size_t v1_id = m_tet_connectivity[t.m_global_tid][m_local_edges[t.m_local_eid][0]];
    size_t v2_id = m_tet_connectivity[t.m_global_tid][m_local_edges[t.m_local_eid][1]];
    return get_incident_tids_for_edge(v1_id, v2_id);
}

std::vector<size_t> TetMesh::get_incident_tids_for_edge(const size_t vid0, const size_t vid1) const
{
    auto tids = set_intersection(
        m_vertex_connectivity[vid0].m_conn_tets,
        m_vertex_connectivity[vid1].m_conn_tets);
    return tids;
}

std::vector<TetMesh::Tuple> TetMesh::get_one_ring_tets_for_edge(const Tuple& t) const
{
    size_t v1_id = m_tet_connectivity[t.m_global_tid][m_local_edges[t.m_local_eid][0]];
    size_t v2_id = m_tet_connectivity[t.m_global_tid][m_local_edges[t.m_local_eid][1]];

    auto tids = m_vertex_connectivity[v1_id].m_conn_tets;
    tids.insert(
        tids.end(),
        m_vertex_connectivity[v2_id].m_conn_tets.begin(),
        m_vertex_connectivity[v2_id].m_conn_tets.end());
    vector_unique(tids);

    std::vector<Tuple> tets;
    for (size_t t_id : tids) {
        tets.emplace_back(tuple_from_tet(t_id));
    }
    return tets;
}


void TetMesh::consolidate_mesh()
{
    // The slots handed out since the last consolidation: past them the attributes are already
    // default (see reset_range), unless the mesh was initialized since (m_attr_tail_clean).
    constexpr size_t kAll = std::numeric_limits<size_t>::max();
    const size_t v_used = m_attr_tail_clean ? vert_capacity() : kAll;
    const size_t t_used = m_attr_tail_clean ? tet_capacity() : kAll / 6;
    auto v_cnt = 0;
    std::vector<size_t> map_v_ids(vert_capacity(), -1);
    for (auto i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;
        map_v_ids[i] = v_cnt;
        v_cnt++;
    }
    if (m_surface_history) m_surface_history->renumber(map_v_ids);
    if (m_curve_history) m_curve_history->renumber(map_v_ids);
    if (m_volume_history) m_volume_history->recorder->renumber(map_v_ids);
    auto t_cnt = 0;
    std::vector<size_t> map_t_ids(tet_capacity(), -1);
    for (auto i = 0; i < tet_capacity(); i++) {
        if (m_tet_connectivity[i].m_is_removed) continue;
        map_t_ids[i] = t_cnt;
        t_cnt++;
    }

    v_cnt = 0;
    for (auto i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;
        if (v_cnt != i) {
            assert(v_cnt < i);
            m_vertex_connectivity[v_cnt] = m_vertex_connectivity[i];
            if (p_vertex_attrs) {
                p_vertex_attrs->move(i, v_cnt);
            }
        }
        for (size_t& t_id : m_vertex_connectivity[v_cnt].m_conn_tets) t_id = map_t_ids[t_id];
        v_cnt++;
    }
    t_cnt = 0;
    for (int i = 0; i < tet_capacity(); i++) {
        if (m_tet_connectivity[i].m_is_removed) continue;

        if (t_cnt != i) {
            assert(t_cnt < i);
            m_tet_connectivity[t_cnt] = m_tet_connectivity[i];
            m_tet_connectivity[t_cnt].hash = 0;
            if (p_tet_attrs) {
                p_tet_attrs->move(i, t_cnt);
            }

            if (p_face_attrs) {
                for (auto j = 0; j < 4; j++) {
                    p_face_attrs->move(i * 4 + j, t_cnt * 4 + j);
                }
            }
            if (p_edge_attrs) {
                for (auto j = 0; j < 6; j++) {
                    p_edge_attrs->move(i * 6 + j, t_cnt * 6 + j);
                }
            }
        }
        for (size_t& v_id : m_tet_connectivity[t_cnt].m_indices) v_id = map_v_ids[v_id];
        t_cnt++;
    }

    m_vertex_connectivity.set_live(v_cnt);
    m_tet_connectivity.set_live(t_cnt);

    // Re-establish spare capacity for the next round of operations (only [0,live)
    // is live; the rest is preallocated headroom that operations consume).
    const size_t vcap = reserved_capacity(v_cnt);
    const size_t tcap = reserved_capacity(t_cnt);

    m_vertex_connectivity.resize(vcap);
    m_tet_connectivity.resize(tcap);
    resize_vertex_mutex(vcap);

    // Clear the spare region the compaction left behind as well: the slots past the live range
    // still hold the records moved out of them, and the next operations are handed those slots
    // as fresh.
    if (p_vertex_attrs) {
        p_vertex_attrs->resize(vcap);
        p_vertex_attrs->reset_range(v_cnt, v_used);
    }
    if (p_edge_attrs) {
        p_edge_attrs->resize(6 * tcap);
        p_edge_attrs->reset_range(6 * t_cnt, 6 * t_used);
    }
    if (p_face_attrs) {
        p_face_attrs->resize(4 * tcap);
        p_face_attrs->reset_range(4 * t_cnt, 4 * t_used);
    }
    if (p_tet_attrs) {
        p_tet_attrs->resize(tcap);
        p_tet_attrs->reset_range(t_cnt, t_used);
    }
    m_attr_tail_clean = true;

    assert(check_mesh_connectivity_validity());
}

std::vector<std::array<size_t, 3>> TetMesh::vertex_adjacent_boundary_faces(const Tuple& tup) const
{
    auto v = tup.vid(*this);
    auto result_faces = std::set<std::array<size_t, 3>>();
    for (const size_t t : m_vertex_connectivity[v].m_conn_tets) {
        const auto& tet = m_tet_connectivity[t];
        for (auto j = 0; j < 4; j++) {
            if (tet[m_map_vertex2oppo_face[j]] == v)
                continue; // only consider those not connecting to it.
            const auto& f = m_local_faces[j];
            std::array<size_t, 3> face{{tet[f[0]], tet[f[1]], tet[f[2]]}};
            std::sort(face.begin(), face.end());
            auto it = result_faces.find(face);
            if (it == result_faces.end()) { // delete those appearing twice.
                result_faces.insert(face);
            } else {
                result_faces.erase(it);
            }
        }
    }
    return std::vector<std::array<size_t, 3>>(result_faces.begin(), result_faces.end());
}

// concurrent

int TetMesh::release_vertex_mutex_to(size_t mark)
{
    auto& stack = mutex_release_stack.local();
    int num_released = 0;
    while (stack.size() > mark) {
        unlock_vertex_mutex(stack.back());
        stack.pop_back();
        num_released++;
    }
    return num_released;
}

int TetMesh::release_vertex_mutex_in_stack()
{
    return release_vertex_mutex_to(0);
}

bool TetMesh::lock_vertex_ball(
    const size_t* seeds,
    size_t n_seeds,
    int threadid,
    int n,
    size_t mark)
{
    auto& stack = mutex_release_stack.local();
    auto& scr = m_ring_lock_scratch.local();

    stack.reserve(128);

    const size_t cap = m_vertex_connectivity.capacity();
    if (scr.stamp.size() < cap) {
        scr.stamp.resize(cap, 0);
    }
    if (++scr.epoch == 0) { // wrapped: every stale stamp would read as current
        std::fill(scr.stamp.begin(), scr.stamp.end(), 0);
        scr.epoch = 1;
    }
    const uint32_t epoch = scr.epoch;

    // Take `vid` into the ball. Already-owned vertices are marked but not re-locked, which is
    // what makes the BFS expand through them -- the flaw in the hand-written two-ring lockers
    // this replaces was to `continue` past them and never look at their neighbours.
    const auto claim = [&](size_t vid) {
        if (scr.stamp[vid] == epoch) {
            return true;
        }
        scr.stamp[vid] = epoch;
        if (m_vertex_mutex[vid].get_owner() == threadid) {
            return true;
        }
        if (!try_set_vertex_mutex(vid, threadid)) {
            return false;
        }
        stack.push_back(vid);
        return true;
    };

    scr.frontier.clear();
    for (size_t i = 0; i < n_seeds; ++i) {
        if (!claim(seeds[i]) || m_vertex_connectivity[seeds[i]].m_is_removed) {
            release_vertex_mutex_to(mark);
            return false;
        }
        scr.frontier.push_back(seeds[i]);
    }

    for (int depth = 0; depth < n; ++depth) {
        scr.next.clear();
        for (const size_t v : scr.frontier) {
            // Safe to read: `v` is held by this thread. Spelled out rather than calling
            // get_one_ring_vids_for_vertex(v, cache), which returns a copy of the cache and
            // would put a heap allocation on the per-vertex path of every lock acquisition.
            scr.one_ring.clear();
            for (const size_t t_id : m_vertex_connectivity[v].m_conn_tets) {
                for (size_t j = 0; j < 4; j++) {
                    scr.one_ring.push_back(m_tet_connectivity[t_id][j]);
                }
            }
            for (const size_t w : scr.one_ring) {
                if (scr.stamp[w] == epoch) {
                    continue;
                }
                if (!claim(w)) {
                    release_vertex_mutex_to(mark);
                    return false;
                }
                scr.next.push_back(w);
            }
        }
        if (scr.next.empty()) {
            break;
        }
        scr.frontier.swap(scr.next);
    }
    return true;
}

bool TetMesh::try_set_vertex_mutex_n_ring(size_t vid, int threadid, int n)
{
    return lock_vertex_ball(&vid, 1, threadid, n, mutex_release_stack.local().size());
}

bool TetMesh::try_set_vertex_mutex_n_ring(const Tuple& v, int threadid, int n)
{
    return try_set_vertex_mutex_n_ring(v.vid(*this), threadid, n);
}

bool TetMesh::try_set_edge_mutex_n_ring(const Tuple& e, int threadid, int n)
{
    const size_t mark = mutex_release_stack.local().size();

    // The second endpoint is read off the incident tet, so claim the first one and re-check
    // the edge before trusting that read.
    const size_t v1 = e.vid(*this);
    if (!try_set_vertex_mutex_n_ring(v1, threadid, 0) || !e.is_valid(*this)) {
        release_vertex_mutex_to(mark);
        return false;
    }

    const size_t seeds[2] = {v1, switch_vertex(e).vid(*this)};
    return lock_vertex_ball(seeds, 2, threadid, n, mark);
}

bool TetMesh::try_set_face_mutex_n_ring(size_t v1, size_t v2, size_t v3, int threadid, int n)
{
    const size_t seeds[3] = {v1, v2, v3};
    return lock_vertex_ball(seeds, 3, threadid, n, mutex_release_stack.local().size());
}

// Not balls: these skip expanding through a vertex the thread already owns, so they claim
// materially less than their names suggest. That is deliberate and load-bearing -- see the
// "Ring lockers -- NOT balls" note on their declarations in TetMesh.h, which carries the
// reasoning and the measurement. lock_vertex_ball above is the honest version, for callers
// that ask for a radius explicitly.

bool TetMesh::try_set_vertex_mutex_two_ring(const Tuple& v, int threadid)
{
    auto& stack = mutex_release_stack.local();
    for (auto v_one_ring : get_one_ring_vertices_for_vertex(v)) {
        if (m_vertex_mutex[v_one_ring.vid(*this)].get_owner() == threadid) continue;
        if (try_set_vertex_mutex(v_one_ring, threadid)) {
            stack.push_back(v_one_ring.vid(*this));
            for (auto v_two_ring : get_one_ring_vertices_for_vertex(v_one_ring)) {
                if (m_vertex_mutex[v_two_ring.vid(*this)].get_owner() == threadid) continue;
                if (try_set_vertex_mutex(v_two_ring, threadid)) {
                    stack.push_back(v_two_ring.vid(*this));
                } else {
                    return false;
                }
            }
        } else {
            return false;
        }
    }
    return true;
}

bool TetMesh::try_set_vertex_mutex_two_ring_vid(const Tuple& v, int threadid)
{
    auto& cache = get_one_ring_cache.local();
    auto& stack = mutex_release_stack.local();
    for (auto v_one_ring : get_one_ring_vids_for_vertex(v.vid(*this), cache)) {
        if (m_vertex_mutex[v_one_ring].get_owner() == threadid) continue;
        if (try_set_vertex_mutex(v_one_ring, threadid)) {
            {
                stack.push_back(v_one_ring);
            }
            for (auto v_two_ring : get_one_ring_vids_for_vertex(v_one_ring, cache)) {
                if (m_vertex_mutex[v_two_ring].get_owner() == threadid) continue;
                if (try_set_vertex_mutex(v_two_ring, threadid)) {
                    stack.push_back(v_two_ring);
                } else {
                    return false;
                }
            }
        } else {
            return false;
        }
    }
    return true;
}

bool TetMesh::try_set_vertex_mutex_two_ring_vid(size_t v, int threadid)
{
    auto& cache = get_one_ring_cache.local();
    auto& stack = mutex_release_stack.local();
    for (auto v_one_ring : get_one_ring_vids_for_vertex(v, cache)) {
        if (m_vertex_mutex[v_one_ring].get_owner() == threadid) continue;
        if (try_set_vertex_mutex(v_one_ring, threadid)) {
            stack.push_back(v_one_ring);
            for (auto v_two_ring : get_one_ring_vids_for_vertex(v_one_ring, cache)) {
                if (m_vertex_mutex[v_two_ring].get_owner() == threadid) continue;
                if (try_set_vertex_mutex(v_two_ring, threadid)) {
                    stack.push_back(v_two_ring);
                } else {
                    return false;
                }
            }
        } else {
            return false;
        }
    }
    return true;
}


bool TetMesh::try_set_edge_mutex_two_ring(const Tuple& e, int threadid)
{
    const Tuple& v1 = e;
    auto& stack = mutex_release_stack.local();

    stack.reserve(128);

    // try v1
    auto acquire_lock = [&]() {
        if (m_vertex_mutex[v1.vid(*this)].get_owner() != threadid) {
            if (try_set_vertex_mutex(v1, threadid)) {
                stack.push_back(v1.vid(*this));
            } else {
                return false;
            }
        }
        if (!v1.is_valid(*this)) {
            return false;
        }

        // try v2
        Tuple v2 = switch_vertex(v1);
        if (m_vertex_mutex[v2.vid(*this)].get_owner() != threadid) {
            if (try_set_vertex_mutex(v2, threadid)) {
                stack.push_back(v2.vid(*this));
            } else {
                return false;
            }
        }
        if (!v2.is_valid(*this)) {
            return false;
        }

        // try v1 two ring
        return (
            try_set_vertex_mutex_two_ring_vid(v1, threadid) &&
            try_set_vertex_mutex_two_ring_vid(v2, threadid));
    };

    if (!acquire_lock()) {
        release_vertex_mutex_in_stack();
        return false;
    }
    return true;
}

bool TetMesh::try_set_face_mutex_two_ring(const Tuple& f, int threadid)
{
    Tuple v1 = f;
    bool release_flag = false;
    auto& stack = mutex_release_stack.local();


    // try v1
    if (m_vertex_mutex[v1.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v1, threadid)) {
            stack.push_back(v1.vid(*this));
        } else {
            release_flag = true;
        }
    }
    if (!v1.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v2
    Tuple v2 = switch_vertex(f);
    if (m_vertex_mutex[v2.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v2, threadid)) {
            stack.push_back(v2.vid(*this));
        } else {
            release_flag = true;
        }
    }
    if (!v2.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v3
    Tuple v3 = switch_edge(v2).switch_vertex(*this);
    if (m_vertex_mutex[v3.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v3, threadid)) {
            stack.push_back(v3.vid(*this));
        } else {
            release_flag = true;
        }
    }
    if (!v3.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v1 two ring
    release_flag = !try_set_vertex_mutex_two_ring_vid(v1, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v2 two ring
    release_flag = !try_set_vertex_mutex_two_ring_vid(v2, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v3 two ring
    release_flag = !try_set_vertex_mutex_two_ring_vid(v3, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }
    return true;
}

bool TetMesh::try_set_face_mutex_two_ring(
    const Tuple& v1,
    const Tuple& v2,
    const Tuple& v3,
    int threadid)
{
    bool release_flag = false;
    auto& stack = mutex_release_stack.local();

    // try v1
    if (m_vertex_mutex[v1.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v1, threadid)) {
            stack.push_back(v1.vid(*this));
        } else {
            release_flag = true;
        }
    }
    if (!v1.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v2
    // if (!vector_contains(stack, v2.vid(*this))) {
    if (m_vertex_mutex[v2.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v2, threadid)) {
            stack.push_back(v2.vid(*this));
        } else {
            release_flag = true;
        }
    }
    if (!v2.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v3
    if (m_vertex_mutex[v3.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v3, threadid)) {
            stack.push_back(v3.vid(*this));
        } else {
            release_flag = true;
        }
    }
    if (!v3.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v1 two ring
    release_flag = !try_set_vertex_mutex_two_ring_vid(v1, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v2 two ring
    release_flag = !try_set_vertex_mutex_two_ring_vid(v2, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v3 two ring
    release_flag = !try_set_vertex_mutex_two_ring_vid(v3, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }
    return true;
}

bool TetMesh::try_set_face_mutex_two_ring(size_t v1, size_t v2, size_t v3, int threadid)
{
    bool release_flag = false;
    auto& stack = mutex_release_stack.local();

    auto try_all = [&]() {
        for (auto vv : {v1, v2, v3}) {
            if (m_vertex_mutex[vv].get_owner() != threadid) {
                if (try_set_vertex_mutex(vv, threadid)) {
                    stack.push_back(vv);
                } else {
                    return false;
                }
            }
        }

        for (auto vv : {v1, v2, v3}) {
            if (try_set_vertex_mutex_two_ring_vid(vv, threadid) == false) {
                return false;
            };
        }
        return true;
    };


    if (try_all() == false) {
        release_vertex_mutex_in_stack();
        return false;
    }

    return true;
}

bool TetMesh::try_set_vertex_mutex_one_ring(const Tuple& v, int threadid)
{
    auto& stack = mutex_release_stack.local();
    auto& cache = get_one_ring_cache.local();
    // Claiming the seed and claiming its ring are separate steps. They used to be nested, so a
    // caller that already held the seed got `true` back having claimed NOTHING -- the whole
    // ring skipped, reported as success. Unreachable through the executor, which always calls
    // this with an empty release stack, but it is a trap for anything that composes lock
    // acquisitions, and the fix is inert until something does.
    if (m_vertex_mutex[v.vid(*this)].get_owner() != threadid) {
        if (!try_set_vertex_mutex(v, threadid)) {
            release_vertex_mutex_in_stack();
            return false;
        }
        stack.push_back(v.vid(*this));
    }
    for (auto v_one_ring : get_one_ring_vids_for_vertex(v.vid(*this), cache)) {
        if (m_vertex_mutex[v_one_ring].get_owner() != threadid) {
            if (try_set_vertex_mutex(v_one_ring, threadid)) {
                stack.push_back(v_one_ring);
            } else {
                release_vertex_mutex_in_stack();
                return false;
            }
        }
    }
    return true;
}

void TetMesh::for_each_edge(const std::function<void(const TetMesh::Tuple&)>& func)
{
    if (NUM_THREADS == 0) {
        // TODO: Try get_edges() here and see if it performs better.
        for (int i = 0; i < tet_capacity(); i++) {
            if (!tuple_from_tet(i).is_valid(*this)) continue;
            for (int j = 0; j < 6; j++) {
                auto tup = tuple_from_edge(i, j);
                if (tup.eid(*this) == 6 * i + j) {
                    func(tup);
                }
            }
        }
    } else {
        // TODO: This can probably be optimized by avoiding computing eid that often.
        threading::parallel_for(
            threading::range(0, tet_capacity()),
            [&](const threading::range& r) {
                for (size_t i = r.begin(); i < r.end(); i++) {
                    if (!tuple_from_tet(i).is_valid(*this)) continue;
                    for (int j = 0; j < 6; j++) {
                        auto tup = tuple_from_edge(i, j);
                        if (tup.eid(*this) == 6 * i + j) {
                            func(tup);
                        }
                    }
                }
            },
            NUM_THREADS);
    }
}


void TetMesh::for_each_tetra(const std::function<void(const TetMesh::Tuple&)>& func)
{
    if (NUM_THREADS == 0) {
        // std::cout << "in serial for each tet" << std::endl;
        for (int i = 0; i < tet_capacity(); i++) {
            auto tup = tuple_from_tet(i);
            if (!tup.is_valid(*this)) continue;
            func(tup);
        }
    } else {
        // std::cout << "in parallel for each tet" << std::endl;

        threading::parallel_for(
            threading::range(0, tet_capacity()),
            [&](const threading::range& r) {
                for (size_t i = r.begin(); i < r.end(); i++) {
                    auto tup = tuple_from_tet(i);
                    if (!tup.is_valid(*this)) continue;
                    func(tup);
                }
            },
            NUM_THREADS);
    }
}


void TetMesh::for_each_vertex(const std::function<void(const TetMesh::Tuple&)>& func)
{
    if (NUM_THREADS == 0) {
        // std::cout << "in serial for each vertex" << std::endl;
        for (int i = 0; i < vert_capacity(); i++) {
            auto tup = tuple_from_vertex(i);
            if (!tup.is_valid(*this)) continue;
            func(tup);
        }
    } else {
        // std::cout << "in parallel for each vertex" << std::endl;
        threading::parallel_for(
            threading::range(0, vert_capacity()),
            [&](const threading::range& r) {
                for (size_t i = r.begin(); i < r.end(); i++) {
                    auto tup = tuple_from_vertex(i);
                    if (!tup.is_valid(*this)) continue;
                    func(tup);
                }
            },
            NUM_THREADS);
    }
}

std::shared_ptr<history::TrackedSurfaceRecorder> TetMesh::start_surface_history(
    std::function<Eigen::Vector3d(size_t)> position)
{
    m_surface_history = std::make_shared<history::TrackedSurfaceRecorder>(
        tracked_faces(),
        std::move(position),
        [this](const std::array<size_t, 3>& f) { return orient_tracked_face(f); },
        tracked_feature_edges());
    return m_surface_history;
}

void TetMesh::stop_surface_history()
{
    m_surface_history.reset();
    stop_volume_history();
}

std::shared_ptr<history::VolumeRecorder> TetMesh::start_volume_history(
    std::function<Eigen::Vector3d(size_t)> position,
    std::function<std::optional<history::ExactPoint>(size_t)> exact)
{
    if (!m_surface_history) {
        log_and_throw_error("start_volume_history: the surface history is not being recorded");
    }
    m_volume_history = std::make_shared<VolumeRecording>();
    m_volume_history->recorder = std::make_shared<history::VolumeRecorder>();
    m_volume_history->position = std::move(position);
    m_volume_history->exact = std::move(exact);
    return m_volume_history->recorder;
}

void TetMesh::history_record_moves(const std::vector<size_t>& vids)
{
    if (m_surface_history) {
        history::TrackedSurfaceRecorder::Change c;
        c.kind = history::EditKind::move_vertices;
        c.written = vids;
        m_surface_history->commit(std::move(c));
    }
    if (m_curve_history) {
        history::TrackedCurveRecorder::Change c;
        c.kind = history::EditKind::move_vertices;
        c.written = vids;
        m_curve_history->commit(std::move(c));
    }
}

void TetMesh::set_volume_history_low(std::function<Eigen::Vector3d(size_t)> low)
{
    if (m_volume_history) m_volume_history->low = std::move(low);
}

void TetMesh::stop_volume_history()
{
    m_volume_history.reset();
}

size_t TetMesh::resync_surface_history()
{
    return m_surface_history ? m_surface_history->resync(tracked_faces()) : 0;
}

std::vector<std::array<size_t, 3>> TetMesh::tracked_faces() const
{
    std::vector<std::array<size_t, 3>> faces;
    for (size_t tid = 0; tid < tet_capacity(); ++tid) {
        if (m_tet_connectivity[tid].m_is_removed) continue;
        for (int j = 0; j < 4; ++j) {
            if (!is_tracked_face(tid, j)) continue;
            std::array<size_t, 3> f;
            for (int k = 0; k < 3; ++k) f[k] = m_tet_connectivity[tid][m_local_faces[j][k]];
            std::sort(f.begin(), f.end());
            faces.push_back(f);
        }
    }
    std::sort(faces.begin(), faces.end());
    faces.erase(std::unique(faces.begin(), faces.end()), faces.end());
    for (auto& f : faces) f = orient_tracked_face(f);
    return faces;
}

std::array<size_t, 3> TetMesh::face_out_of(const size_t tid, const std::array<size_t, 3>& face)
    const
{
    std::array<size_t, 3> want = face;
    std::sort(want.begin(), want.end());
    int j = 0;
    for (; j < 4; ++j) {
        std::array<size_t, 3> f;
        for (int k = 0; k < 3; ++k) f[k] = m_tet_connectivity[tid][m_local_faces[j][k]];
        std::sort(f.begin(), f.end());
        if (f == want) break;
    }
    assert(j < 4);
    // (t0, t1, t2) faces t3, inwards. A face with its apex after it is an even or an odd
    // permutation of the tet's order, and faces in or out with it.
    const auto& lf = m_local_faces[j];
    const std::array<int, 4> order = {{lf[0], lf[1], lf[2], 6 - lf[0] - lf[1] - lf[2]}};
    int inversions = 0;
    for (int a = 0; a < 4; ++a) {
        for (int b = a + 1; b < 4; ++b) inversions += order[a] > order[b];
    }
    std::array<size_t, 3> f;
    for (int k = 0; k < 3; ++k) f[k] = m_tet_connectivity[tid][lf[k]];
    if (inversions % 2 == 0) std::swap(f[1], f[2]);
    return f;
}

std::vector<std::array<size_t, 3>> TetMesh::tracked_faces_around(
    const std::vector<size_t>& vs,
    const bool all) const
{
    struct Candidate
    {
        std::array<size_t, 3> face;
        size_t tid;
        int j;
    };
    std::vector<Candidate> candidates;
    for (const size_t v : vs) {
        for (const size_t tid : m_vertex_connectivity[v].m_conn_tets) {
            for (int j = 0; j < 4; ++j) {
                std::array<size_t, 3> f;
                int among = 0;
                for (int k = 0; k < 3; ++k) {
                    f[k] = m_tet_connectivity[tid][m_local_faces[j][k]];
                    among += std::find(vs.begin(), vs.end(), f[k]) != vs.end();
                }
                if (all ? among < 3 : among == 0) continue;
                std::sort(f.begin(), f.end());
                candidates.push_back({f, tid, j});
            }
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
        return a.face < b.face;
    });
    std::vector<std::array<size_t, 3>> faces;
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (i > 0 && candidates[i].face == candidates[i - 1].face) continue;
        if (is_tracked_face(candidates[i].tid, candidates[i].j))
            faces.push_back(candidates[i].face);
    }
    return faces;
}

size_t TetMesh::face_id_in(const std::array<size_t, 3>& f, const size_t tid) const
{
    std::array<int, 3> local;
    for (int k = 0; k < 3; ++k) local[k] = m_tet_connectivity[tid].find(f[k]);
    std::sort(local.begin(), local.end());
    return 4 * tid + size_t(
                         std::find(m_local_faces.begin(), m_local_faces.end(), local) -
                         m_local_faces.begin());
}

std::vector<TetMesh::VertexFace> TetMesh::faces_at_vertex(const size_t v) const
{
    std::vector<std::tuple<std::array<size_t, 3>, size_t, int>> candidates;
    for (const size_t tid : m_vertex_connectivity[v].m_conn_tets) {
        for (int j = 0; j < 4; ++j) {
            std::array<size_t, 3> f;
            for (int k = 0; k < 3; ++k) f[k] = m_tet_connectivity[tid][m_local_faces[j][k]];
            if (f[0] != v && f[1] != v && f[2] != v) continue;
            std::sort(f.begin(), f.end());
            candidates.emplace_back(f, tid, j);
        }
    }
    // By face, then tet: each face's first is its lowest tet, whose local face names it.
    std::sort(candidates.begin(), candidates.end());
    std::vector<VertexFace> faces;
    for (size_t i = 0; i < candidates.size(); ++i) {
        const auto& [f, tid, j] = candidates[i];
        if (i > 0 && f == std::get<0>(candidates[i - 1])) {
            faces.back().tets.push_back(tid);
            continue;
        }
        faces.push_back({f, 4 * tid + size_t(j), {tid}});
    }
    return faces;
}

void TetMesh::surface_history_before(const std::vector<size_t>& vs, const bool all)
{
    m_surface_history_before.local() = tracked_faces_around(vs, all);
}

std::array<size_t, 2> TetMesh::surface_history_commit(
    const history::EditKind kind,
    std::vector<size_t> v,
    const std::vector<size_t>& vs_after,
    const bool all)
{
    history::TrackedSurfaceRecorder::Change c;
    c.kind = kind;
    c.v = std::move(v);
    if (kind != history::EditKind::move_vertices) {
        c.before = std::move(m_surface_history_before.local());
        c.after = tracked_faces_around(vs_after, all);
    }
    if (p_vertex_attrs) p_vertex_attrs->append_recorded(c.written);
    return m_surface_history->commit(std::move(c));
}

std::shared_ptr<history::TrackedCurveRecorder> TetMesh::start_curve_history(
    std::function<Eigen::Vector3d(size_t)> position)
{
    std::vector<std::array<size_t, 1>> points;
    for (const size_t v : tracked_feature_points()) points.push_back({{v}});
    m_curve_history = std::make_shared<history::TrackedCurveRecorder>(
        tracked_edges(),
        std::move(position),
        [](const std::array<size_t, 2>& e) { return e; },
        points);
    return m_curve_history;
}

void TetMesh::stop_curve_history()
{
    m_curve_history.reset();
}

size_t TetMesh::resync_curve_history(const std::vector<std::array<size_t, 2>>& edges)
{
    return m_curve_history ? m_curve_history->resync(edges) : 0;
}

std::vector<std::array<size_t, 2>> TetMesh::tracked_edges_around(
    const std::vector<size_t>& vs) const
{
    std::vector<std::array<size_t, 2>> out;
    std::vector<size_t> seen;
    for (const size_t v : vs) {
        if (v >= vert_capacity() || m_vertex_connectivity[v].m_is_removed) continue;
        seen.clear();
        // v's fan is sorted, so the first of its tets to hold an edge at v is the edge's lowest.
        for (const size_t tid : m_vertex_connectivity[v].m_conn_tets) {
            const auto& t = m_tet_connectivity[tid];
            for (int j = 0; j < 6; ++j) {
                const size_t a = t[m_local_edges[j][0]], b = t[m_local_edges[j][1]];
                if (a != v && b != v) continue;
                const size_t u = a == v ? b : a;
                if (std::find(seen.begin(), seen.end(), u) != seen.end()) continue;
                seen.push_back(u);
                if (is_tracked_edge(tid, j)) out.push_back({{std::min(v, u), std::max(v, u)}});
            }
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

std::vector<std::array<size_t, 2>> TetMesh::tracked_edges() const
{
    std::vector<size_t> vs;
    for (size_t v = 0; v < vert_capacity(); ++v) {
        if (!m_vertex_connectivity[v].m_is_removed) vs.push_back(v);
    }
    return tracked_edges_around(vs);
}

void TetMesh::curve_history_before(const std::vector<size_t>& vs)
{
    m_curve_history_before.local() = tracked_edges_around(vs);
}

void TetMesh::curve_history_commit(
    const history::EditKind kind,
    std::vector<size_t> v,
    const std::vector<size_t>& vs_after)
{
    history::TrackedCurveRecorder::Change c;
    c.kind = kind;
    c.v = std::move(v);
    if (kind != history::EditKind::move_vertices) {
        c.before = std::move(m_curve_history_before.local());
        c.after = tracked_edges_around(vs_after);
    }
    if (p_vertex_attrs) p_vertex_attrs->append_recorded(c.written);
    m_curve_history->commit(std::move(c));
}

history::VolumeCapture TetMesh::volume_capture(const std::vector<size_t>& vs) const
{
    history::VolumeCapture c;
    std::vector<size_t> tids;
    for (const size_t v : vs) {
        const auto& ring = m_vertex_connectivity[v].m_conn_tets;
        tids.insert(tids.end(), ring.begin(), ring.end());
    }
    std::sort(tids.begin(), tids.end());
    tids.erase(std::unique(tids.begin(), tids.end()), tids.end());
    for (const size_t tid : tids) {
        const auto& t = m_tet_connectivity[tid];
        c.tets.push_back({{t[0], t[1], t[2], t[3]}});
        c.tags.push_back(tet_tags(tid));
    }
    c.vertices = vertices_of_tets(tids);
    for (const size_t v : c.vertices) c.positions.push_back(m_volume_history->position(v));
    if (m_volume_history->low) {
        for (const size_t v : c.vertices) c.positions_lo.push_back(m_volume_history->low(v));
    }
    if (m_volume_history->exact) {
        bool any = false;
        std::vector<std::optional<history::ExactPoint>> ex;
        ex.reserve(c.vertices.size());
        for (const size_t v : c.vertices) {
            ex.push_back(m_volume_history->exact(v));
            any = any || ex.back().has_value();
        }
        if (any) c.exact = std::move(ex);
    }
    c.surface = m_surface_history->vertex_ids(c.vertices);
    return c;
}

void TetMesh::volume_history_before(const std::vector<size_t>& vs)
{
    m_volume_history->before.local() = volume_capture(vs);
}

void TetMesh::volume_history_commit(
    const history::VolumeOp op,
    const std::array<size_t, 2> surface_edits,
    const std::vector<size_t>& op_vertices,
    const std::vector<size_t>& vs_after)
{
    auto& before = m_volume_history->before.local();
    if (surface_edits[1] > surface_edits[0]) {
        m_volume_history->recorder
            ->commit(op, surface_edits, op_vertices, before, volume_capture(vs_after));
    }
    before = {};
}

std::vector<size_t> TetMesh::tets_of_face(const std::array<size_t, 3>& f) const
{
    return set_intersection(
        set_intersection(
            m_vertex_connectivity[f[0]].m_conn_tets,
            m_vertex_connectivity[f[1]].m_conn_tets),
        m_vertex_connectivity[f[2]].m_conn_tets);
}

std::vector<size_t> TetMesh::vertices_of_tets(const std::vector<size_t>& tids) const
{
    std::vector<size_t> vs;
    for (const size_t t : tids) {
        for (int k = 0; k < 4; ++k) vs.push_back(m_tet_connectivity[t][k]);
    }
    std::sort(vs.begin(), vs.end());
    vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
    return vs;
}

} // namespace wmtk
