#include <igl/is_edge_manifold.h>
#include <igl/writeDMAT.h>
#include <wmtk/TriMesh.h>
#include <wmtk/utils/VectorUtils.h>
#include <wmtk/AttributeCollection.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/TrackedRecorder.hpp>
#include <wmtk/threading/parallel_for.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/TupleUtils.hpp>

#include <algorithm>
#include <limits>
#include <optional>

using namespace wmtk;

namespace {

/// Local edge index of the edge whose endpoints sit at local vertex indices a and b.
/// The local edge is the one opposite the third local vertex, so the indices sum to 3.
inline size_t local_eid_from(int a, int b)
{
    assert(a >= 0 && a <= 2 && b >= 0 && b <= 2 && a != b);
    return static_cast<size_t>(3 - a - b);
}

/// What one pass over an edge's two endpoint fans found. See scan_edge_fan().
struct EdgeFanScan
{
    size_t count = 0;
    size_t first = size_t(-1); ///< smallest incident fid
    size_t succ = size_t(-1); ///< smallest incident fid strictly greater than `after`
};

/**
 * The faces incident to an edge, without materialising them.
 *
 * A face is incident to (v0,v1) exactly when it appears in both endpoints' fans, and
 * m_conn_tris is kept sorted, so a single lockstep pass visits those faces in increasing
 * fid order -- which is the order that defines "the next face around this edge". Reporting
 * the count, the smallest, and the smallest above `after` is everything switch_face,
 * edge_valence and is_boundary_edge need, so none of them allocates.
 *
 * `after` defaults to size_t(-1), for which `succ` is never set: callers that only want a
 * count leave it alone. `stop_at` bounds the scan for the same reason -- is_boundary_edge
 * only cares whether a second face exists, and a fan can be large at a pole.
 */
inline EdgeFanScan scan_edge_fan(
    const std::vector<size_t>& a,
    const std::vector<size_t>& b,
    const size_t after = size_t(-1),
    const size_t stop_at = std::numeric_limits<size_t>::max())
{
    assert(std::is_sorted(a.begin(), a.end()));
    assert(std::is_sorted(b.begin(), b.end()));

    EdgeFanScan s;
    size_t i = 0, j = 0;
    while (i < a.size() && j < b.size()) {
        if (a[i] < b[j]) {
            ++i;
            continue;
        }
        if (b[j] < a[i]) {
            ++j;
            continue;
        }
        const size_t f = a[i];
        ++s.count;
        if (s.first == size_t(-1)) {
            s.first = f;
        }
        if (s.succ == size_t(-1) && f > after) {
            s.succ = f;
        }
        if (s.count >= stop_at) {
            break;
        }
        ++i;
        ++j;
    }
    return s;
}

} // namespace

void TriMesh::Tuple::update_hash(const TriMesh& m)
{
    m_hash = m.m_tri_connectivity[m_fid].hash;
}

void TriMesh::Tuple::print_info()
{
    logger().trace("tuple: {} {} {}", m_vid, m_eid, m_fid);
}

size_t TriMesh::Tuple::eid(const TriMesh& m) const
{
    /*
     * The edge ID is constructed from the min face ID incident to the edge and in there the local
     * edge ID:
     * eid = 3 * min_fid + local_eid
     */

    // const std::optional<Tuple> t_opp = switch_face(m);
    // if (t_opp.has_value()) {
    //     size_t fid2 = t_opp.value().fid(m);
    //     size_t min_fid = std::min(m_fid, fid2);
    //     if (min_fid == fid2) {
    //         int i = m.m_tri_connectivity[fid2].find(m_vid);
    //         int j = m.m_tri_connectivity[fid2].find(switch_vertex(m).vid(m));
    //         return min_fid * 3 + 3 - i - j;
    //     }
    // }
    // return m_fid * 3 + m_eid;

    const size_t v_opp = switch_vertex(m).vid(m);

    // Walk the smaller of the two endpoint fans: the faces carrying both vertices are the
    // same set either way, and both fans are sorted, so the first hit is the minimum fid
    // whichever one is scanned. switch_faces() below already picks the smaller fan; this
    // one always took m_vid's, which on a high-valence vertex is the expensive choice.
    const std::vector<size_t>& v0_fids = m.m_vertex_connectivity[m_vid].m_conn_tris;
    const std::vector<size_t>& v1_fids = m.m_vertex_connectivity[v_opp].m_conn_tris;
    const std::vector<size_t>& fids = v0_fids.size() <= v1_fids.size() ? v0_fids : v1_fids;

    // find face that contain m_vid and v_opp
    for (const size_t f : fids) {
        const auto& f_vids = m.m_tri_connectivity[f].m_indices;

        int local_v0 = -1;
        int local_v1 = -1;
        for (size_t i = 0; i < f_vids.size(); ++i) {
            if (f_vids[i] == m_vid) {
                local_v0 = (int)i;
            } else if (f_vids[i] == v_opp) {
                local_v1 = (int)i;
            }
        }
        // Both tests are needed now: when the smaller fan is v_opp's, a face in it is
        // guaranteed to carry v_opp but not m_vid, which is the reverse of the assumption
        // the old single-fan version could make.
        if (local_v0 == -1 || local_v1 == -1) {
            continue;
        }
        size_t local_eid = 3 - (local_v0 + local_v1);
        // fids are sorted --> return smallest fid
        return 3 * f + local_eid;
    }

    log_and_throw_error(
        "Invalid Tuple: no face contains both vertices of the edge. Vertices are {}, {}, tuple "
        "face ID is {}",
        m_vid,
        v_opp,
        m_fid);
}


TriMesh::Tuple TriMesh::Tuple::switch_vertex(const TriMesh& m) const
{
    assert(is_valid(m));

    const size_t loc_v0 = m.m_tri_connectivity[m_fid][0];
    const size_t v1 = m.m_tri_connectivity[m_fid][1];
    const size_t v2 = m.m_tri_connectivity[m_fid][2];

    Tuple loc = *this;
    switch (m_eid) {
    case 0:
        assert(m_vid == v1 || m_vid == v2);
        loc.m_vid = m_vid == v1 ? v2 : v1;
        break;
    case 1:
        assert(m_vid == loc_v0 || m_vid == v2);
        loc.m_vid = m_vid == loc_v0 ? v2 : loc_v0;
        break;
    case 2:
        assert(m_vid == loc_v0 || m_vid == v1);
        loc.m_vid = m_vid == loc_v0 ? v1 : loc_v0;
        break;
    default:;
    }
    assert(loc.is_valid(m));

    return loc;
}

TriMesh::Tuple TriMesh::Tuple::switch_edge(const TriMesh& m) const
{
    assert(is_valid(m));

    const int lvid = m.m_tri_connectivity[m_fid].find(m_vid);
    assert(lvid == 0 || lvid == 1 || lvid == 2);

    Tuple loc = *this;
    switch (lvid) {
    case 0:
        assert(m_eid == 1 || m_eid == 2);
        loc.m_eid = m_eid == 1 ? 2 : 1;
        break;
    case 1:
        assert(m_eid == 0 || m_eid == 2);
        loc.m_eid = m_eid == 0 ? 2 : 0;
        break;
    case 2:
        assert(m_eid == 0 || m_eid == 1);
        loc.m_eid = m_eid == 0 ? 1 : 0;
        break;
    default:;
    }
    assert(loc.is_valid(m));
    return loc;
}

std::optional<TriMesh::Tuple> TriMesh::Tuple::switch_face(const TriMesh& m) const
{
    assert(is_valid(m));

    const size_t loc_v0 = m_vid;
    const size_t v1 = this->switch_vertex(m).m_vid;

    // Step one place along the edge's fan in increasing fid order, wrapping once. The fan
    // never has to be built: one lockstep pass over the two endpoint fans yields both the
    // next fid above this one and the smallest, which is where the wrap lands.
    const auto s = scan_edge_fan(
        m.m_vertex_connectivity[loc_v0].m_conn_tris,
        m.m_vertex_connectivity[v1].m_conn_tris,
        m_fid);

    assert(s.count >= 1 && "a tuple's own face is incident to its own edge");
    if (s.count == 1) {
        return {}; // boundary
    }

    const size_t next_fid = (s.succ != size_t(-1)) ? s.succ : s.first;
    assert(next_fid != m_fid);

    Tuple loc = *this;
    loc.m_fid = next_fid;

    const int lv0_2 = m.m_tri_connectivity[next_fid].find(loc_v0);
    const int lv1_2 = m.m_tri_connectivity[next_fid].find(v1);
    assert(lv0_2 != -1 && lv1_2 != -1);
    loc.m_eid = local_eid_from(lv0_2, lv1_2);

    loc.update_hash(m);
    assert(loc.is_valid(m));
    return loc;
}

std::vector<TriMesh::Tuple> TriMesh::Tuple::switch_faces(const TriMesh& m) const
{
    assert(is_valid(m));

    std::vector<Tuple> faces;

    size_t loc_v0 = m_vid;
    size_t v1 = this->switch_vertex(m).m_vid;

    const std::vector<size_t>& v0_fids = m.m_vertex_connectivity[loc_v0].m_conn_tris;
    const std::vector<size_t>& v1_fids = m.m_vertex_connectivity[v1].m_conn_tris;
    // get the smaller vector of the two
    const std::vector<size_t>& fids = v0_fids.size() <= v1_fids.size() ? v0_fids : v1_fids;

    // Both fans are sorted, so scanning one of them and keeping the faces that also carry
    // the other endpoint yields the edge's fan in increasing fid order, minus this face.
    // Callers such as collapse_edge_conn take fids[0], so that order is part of the
    // contract rather than an accident.
    assert(std::is_sorted(fids.begin(), fids.end()));

    // find faces that contain v0 and v1
    for (const size_t f : fids) {
        if (f == m_fid) {
            continue;
        }

        const auto& f_vids = m.m_tri_connectivity[f].m_indices;

        int local_v0 = -1;
        int local_v1 = -1;
        for (size_t i = 0; i < f_vids.size(); ++i) {
            if (f_vids[i] == loc_v0) {
                local_v0 = (int)i;
            } else if (f_vids[i] == v1) {
                local_v1 = (int)i;
            }
        }
        if (local_v0 == -1 || local_v1 == -1) {
            continue;
        }
        faces.emplace_back(loc_v0, local_eid_from(local_v0, local_v1), f, m);
    }

    return faces;
}

bool TriMesh::Tuple::is_valid_unlocked(const TriMesh& m) const
{
    if (m_fid + 1 == 0) {
        return false;
    }
    if (m.m_vertex_connectivity[m_vid].m_is_removed || m.m_tri_connectivity[m_fid].m_is_removed) {
        return false;
    }
    // Condition 3: tuple m_hash check
    return m_hash == m.m_tri_connectivity[m_fid].hash;
}

bool TriMesh::Tuple::is_valid(const TriMesh& m) const
{
    if (!is_valid_unlocked(m)) {
        return false;
    }
#ifndef NDEBUG
    //  Condition 0: Elements exist
    assert(m_vid < m.vert_capacity());
    assert(m_eid <= 2);
    assert(m_fid <= m.tri_capacity());

    // Condition 1: tid and vid are consistent
    const int lvid = m.m_tri_connectivity[m_fid].find(m_vid);
    assert(lvid == 0 || lvid == 1 || lvid == 2);

    // Condition 2: eid is valid
    const size_t loc_v0 = m.m_tri_connectivity[m_fid][0];
    const size_t v1 = m.m_tri_connectivity[m_fid][1];
    const size_t v2 = m.m_tri_connectivity[m_fid][2];
    switch (m_eid) {
    case 0: assert(m_vid == v1 || m_vid == v2); break;
    case 1: assert(m_vid == loc_v0 || m_vid == v2); break;
    case 2: assert(m_vid == loc_v0 || m_vid == v1); break;
    default: assert(false);
    }
#endif

    return true;
}

void TriMesh::vertex_fan_components(
    const size_t vid,
    std::vector<size_t>& component_of,
    std::vector<size_t>& representatives) const
{
    component_of.clear();
    representatives.clear();

    const std::vector<size_t>& fan = m_vertex_connectivity[vid].m_conn_tris;
    if (fan.empty()) {
        return;
    }

    // Union-find over positions in the fan. Two faces belong to the same component when
    // they share an edge containing vid, i.e. when vid is adjacent to the same other
    // vertex in both -- so grouping by that other vertex is enough, and it handles a
    // non-manifold edge correctly since all its faces land in the same group.
    //
    // A fan is a handful of faces, so every lookup below is a linear scan of a flat
    // vector; a std::map would cost a node allocation per insert to save scans of three
    // or four elements.
    std::vector<size_t> parent(fan.size());
    for (size_t i = 0; i < fan.size(); ++i) {
        parent[i] = i;
    }
    const auto find_root = [&parent](size_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };

    std::vector<std::pair<size_t, size_t>> seen; // (other endpoint, first fan position)
    seen.reserve(2 * fan.size());
    for (size_t i = 0; i < fan.size(); ++i) {
        const int lv = m_tri_connectivity[fan[i]].find(vid);
        assert(lv != -1);
        const auto& idx = m_tri_connectivity[fan[i]].m_indices;
        // TODO: This is more complex than necessary. Directly iterate through a triangle and
        // continue if idx[k] == vid. The `find` call can be avoided.
        for (int k = 1; k <= 2; ++k) {
            const size_t other = idx[(lv + k) % 3];
            bool found = false;
            for (const auto& [o, pos] : seen) {
                if (o != other) {
                    continue;
                }
                found = true;
                const size_t ra = find_root(i);
                const size_t rb = find_root(pos);
                if (ra != rb) {
                    parent[ra] = rb;
                }
                break;
            }
            if (!found) {
                seen.emplace_back(other, i);
            }
        }
    }

    // Each component is named by its smallest fid. fan is sorted, so the first face seen
    // for a root is already the smallest, and the representatives come out in increasing
    // order without a sort.
    std::vector<std::pair<size_t, size_t>> root_rep; // (root, representative fid)
    for (size_t i = 0; i < fan.size(); ++i) {
        const size_t r = find_root(i);
        bool found = false;
        for (const auto& [root, rep] : root_rep) {
            if (root == r) {
                found = true;
                break;
            }
        }
        if (!found) {
            root_rep.emplace_back(r, fan[i]);
        }
    }
    assert(std::is_sorted(root_rep.begin(), root_rep.end(), [](const auto& a, const auto& b) {
        return a.second < b.second;
    }));

    representatives.reserve(root_rep.size());
    for (const auto& [root, rep] : root_rep) {
        representatives.push_back(rep);
    }

    component_of.resize(fan.size());
    for (size_t i = 0; i < fan.size(); ++i) {
        const size_t r = find_root(i);
        for (size_t c = 0; c < root_rep.size(); ++c) {
            if (root_rep[c].first == r) {
                component_of[i] = c;
                break;
            }
        }
    }
}

size_t TriMesh::edge_valence(const Tuple& t) const
{
    const size_t v0 = t.vid(*this);
    const size_t v1 = t.switch_vertex(*this).vid(*this);
    return scan_edge_fan(
               m_vertex_connectivity[v0].m_conn_tris,
               m_vertex_connectivity[v1].m_conn_tris)
        .count;
}

bool TriMesh::is_boundary_edge(const Tuple& t) const
{
    const size_t v0 = t.vid(*this);
    const size_t v1 = t.switch_vertex(*this).vid(*this);
    // Stop as soon as a second face turns up: this runs once per one-ring edge of both
    // endpoints on every collapse attempt, and the answer never depends on how many faces
    // there are beyond two.
    return scan_edge_fan(
               m_vertex_connectivity[v0].m_conn_tris,
               m_vertex_connectivity[v1].m_conn_tris,
               size_t(-1),
               2)
               .count == 1;
}

bool TriMesh::is_manifold_edge(const Tuple& t) const
{
    const size_t v0 = t.vid(*this);
    const size_t v1 = t.switch_vertex(*this).vid(*this);
    // Three is enough to answer "exactly two", so a pole never costs more than an
    // ordinary edge here.
    return scan_edge_fan(
               m_vertex_connectivity[v0].m_conn_tris,
               m_vertex_connectivity[v1].m_conn_tris,
               size_t(-1),
               3)
               .count == 2;
}
#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS

namespace {

/// One face per line, rotated to start at its smallest vid. Rotation keeps the cyclic
/// order -- and so the orientation -- while removing the choice of starting corner, which
/// the operations are free to change and which nothing downstream depends on.
void append_face(std::string& s, std::array<size_t, 3> vids)
{
    const size_t start = std::min_element(vids.begin(), vids.end()) - vids.begin();
    s += "f";
    for (int k = 0; k < 3; ++k) {
        s += " " + std::to_string(vids[(start + k) % 3]);
    }
    s += "\n";
}

std::string canonical_form(
    const std::vector<char>& vert_alive,
    const std::vector<std::array<size_t, 3>>& faces,
    const std::vector<char>& face_alive)
{
    std::string s;
    for (size_t v = 0; v < vert_alive.size(); ++v) {
        if (vert_alive[v]) s += "v " + std::to_string(v) + "\n";
    }
    for (size_t f = 0; f < faces.size(); ++f) {
        if (face_alive[f]) append_face(s, faces[f]);
    }
    return s;
}

} // namespace

std::string TriMesh::debug_canonical_form() const
{
    std::vector<char> vert_alive(vert_capacity(), 0);
    for (size_t v = 0; v < vert_capacity(); ++v) {
        vert_alive[v] = !m_vertex_connectivity[v].m_is_removed;
    }
    std::vector<std::array<size_t, 3>> faces(tri_capacity());
    std::vector<char> face_alive(tri_capacity(), 0);
    for (size_t f = 0; f < tri_capacity(); ++f) {
        faces[f] = m_tri_connectivity[f].m_indices;
        face_alive[f] = !m_tri_connectivity[f].m_is_removed;
    }
    return canonical_form(vert_alive, faces, face_alive);
}

std::string TriMesh::debug_reference_collapse(const size_t v_removed, const size_t v_kept) const
{
    std::vector<char> vert_alive(vert_capacity(), 0);
    for (size_t v = 0; v < vert_capacity(); ++v) {
        vert_alive[v] = !m_vertex_connectivity[v].m_is_removed;
    }
    std::vector<std::array<size_t, 3>> faces(tri_capacity());
    std::vector<char> face_alive(tri_capacity(), 0);
    for (size_t f = 0; f < tri_capacity(); ++f) {
        faces[f] = m_tri_connectivity[f].m_indices;
        face_alive[f] = !m_tri_connectivity[f].m_is_removed;
    }

    // Drop every face carrying both endpoints -- those are the ones the collapse degenerates
    // -- then rename the removed endpoint everywhere else.
    for (size_t f = 0; f < faces.size(); ++f) {
        if (!face_alive[f]) continue;
        const bool has_removed =
            std::find(faces[f].begin(), faces[f].end(), v_removed) != faces[f].end();
        const bool has_kept = std::find(faces[f].begin(), faces[f].end(), v_kept) != faces[f].end();
        if (has_removed && has_kept) {
            face_alive[f] = 0;
        } else if (has_removed) {
            for (size_t& v : faces[f]) {
                if (v == v_removed) v = v_kept;
            }
        }
    }
    vert_alive[v_removed] = 0;

    // Two faces can now carry the same triple. Keep the smallest fid of each group, which
    // is what collapse_edge_conn does.
    //
    // Restricted to faces at the surviving vertex, and not the whole mesh, because that is
    // the contract: a collapse merges the duplicates it creates, it does not garbage-collect
    // ones that were already there. A pre-existing duplicate pair elsewhere must survive
    // untouched -- Thingi10K 314748 has exactly one, which is how this came up.
    {
        std::map<std::array<size_t, 3>, size_t> first_with_key;
        for (size_t f = 0; f < faces.size(); ++f) {
            if (!face_alive[f]) continue;
            if (std::find(faces[f].begin(), faces[f].end(), v_kept) == faces[f].end()) continue;
            std::array<size_t, 3> key = faces[f];
            std::sort(key.begin(), key.end());
            if (!first_with_key.try_emplace(key, f).second) face_alive[f] = 0;
        }
    }

    // Anything left with no face at all is retired.
    {
        std::vector<char> referenced(vert_alive.size(), 0);
        for (size_t f = 0; f < faces.size(); ++f) {
            if (!face_alive[f]) continue;
            for (const size_t v : faces[f]) referenced[v] = 1;
        }
        for (size_t v = 0; v < vert_alive.size(); ++v) {
            if (!referenced[v]) vert_alive[v] = 0;
        }
    }

    return canonical_form(vert_alive, faces, face_alive);
}

std::string TriMesh::debug_reference_swap(
    const size_t v0,
    const size_t v1,
    const size_t fa,
    const size_t fb) const
{
    std::vector<char> vert_alive(vert_capacity(), 0);
    for (size_t v = 0; v < vert_capacity(); ++v) {
        vert_alive[v] = !m_vertex_connectivity[v].m_is_removed;
    }
    std::vector<std::array<size_t, 3>> faces(tri_capacity());
    std::vector<char> face_alive(tri_capacity(), 0);
    for (size_t f = 0; f < tri_capacity(); ++f) {
        faces[f] = m_tri_connectivity[f].m_indices;
        face_alive[f] = !m_tri_connectivity[f].m_is_removed;
    }

    const auto apex = [&](size_t f) {
        for (const size_t v : faces[f]) {
            if (v != v0 && v != v1) return v;
        }
        assert(false);
        return size_t(-1);
    };
    const size_t a = apex(fa);
    const size_t b = apex(fb);

    // Substituting in place keeps each vertex in the slot it occupied, which is how
    // swap_edge does it and is what preserves the orientation of both triangles.
    for (size_t& v : faces[fa]) {
        if (v == v1) v = b;
    }
    for (size_t& v : faces[fb]) {
        if (v == v0) v = a;
    }

    return canonical_form(vert_alive, faces, face_alive);
}

std::string TriMesh::debug_reference_split_face(
    const size_t fid,
    const size_t v0,
    const size_t v1,
    const size_t v2,
    const size_t new_v,
    const size_t tri_cap) const
{
    std::vector<char> vert_alive(std::max(vert_capacity(), new_v + 1), 0);
    for (size_t v = 0; v < vert_capacity(); ++v) {
        vert_alive[v] = !m_vertex_connectivity[v].m_is_removed;
    }
    vert_alive[new_v] = 1;

    std::vector<std::array<size_t, 3>> faces(tri_cap);
    std::vector<char> face_alive(tri_cap, 0);
    for (size_t f = 0; f < tri_cap; ++f) {
        faces[f] = m_tri_connectivity[f].m_indices;
        face_alive[f] = !m_tri_connectivity[f].m_is_removed;
    }

    // The face becomes three, each the original with one vertex replaced by the new one.
    // Replacing in place preserves orientation. The slot order matters: split_face keeps
    // the v0 child in the original fid and appends the v1 and v2 children in that order,
    // which is the order get_next_empty_slot_t hands out.
    const std::array<size_t, 3> original = faces[fid];
    const auto child = [&original](size_t replaced, size_t with) {
        std::array<size_t, 3> c = original;
        for (size_t& v : c) {
            if (v == replaced) v = with;
        }
        return c;
    };

    faces[fid] = child(v0, new_v);
    faces.push_back(child(v1, new_v));
    face_alive.push_back(1);
    faces.push_back(child(v2, new_v));
    face_alive.push_back(1);

    return canonical_form(vert_alive, faces, face_alive);
}

std::string TriMesh::debug_reference_split(
    const size_t v0,
    const size_t v1,
    const size_t new_v,
    const size_t tri_cap) const
{
    std::vector<char> vert_alive(std::max(vert_capacity(), new_v + 1), 0);
    for (size_t v = 0; v < vert_capacity(); ++v) {
        vert_alive[v] = !m_vertex_connectivity[v].m_is_removed;
    }
    vert_alive[new_v] = 1;

    std::vector<std::array<size_t, 3>> faces(tri_cap);
    std::vector<char> face_alive(tri_cap, 0);
    for (size_t f = 0; f < tri_cap; ++f) {
        faces[f] = m_tri_connectivity[f].m_indices;
        face_alive[f] = !m_tri_connectivity[f].m_is_removed;
    }

    // Each face on the edge becomes two: the original with v1 renamed to new_v, and a new
    // one with v0 renamed to new_v. Same rule split_edge applies, and the new faces are
    // appended in increasing order of the face they came from, which is the order
    // get_next_empty_slot_t hands out.
    std::vector<std::array<size_t, 3>> appended;
    for (size_t f = 0; f < tri_cap; ++f) {
        if (!face_alive[f]) continue;
        const bool has_v0 = std::find(faces[f].begin(), faces[f].end(), v0) != faces[f].end();
        const bool has_v1 = std::find(faces[f].begin(), faces[f].end(), v1) != faces[f].end();
        if (!has_v0 || !has_v1) continue;

        std::array<size_t, 3> child = faces[f];
        for (size_t& v : child) {
            if (v == v0) v = new_v;
        }
        appended.push_back(child);

        for (size_t& v : faces[f]) {
            if (v == v1) v = new_v;
        }
    }
    for (const auto& child : appended) {
        faces.push_back(child);
        face_alive.push_back(1);
    }

    return canonical_form(vert_alive, faces, face_alive);
}

#endif // WMTK_DEBUG_BRUTE_FORCE_OPS

size_t TriMesh::vertex_component_count(const size_t vid) const
{
    std::vector<size_t> component_of, representatives;
    vertex_fan_components(vid, component_of, representatives);
    return representatives.size();
}

std::optional<TriMesh::Tuple> TriMesh::switch_component(const Tuple& t) const
{
    assert(t.is_valid(*this));

    const size_t vid = t.vid(*this);

    std::vector<size_t> component_of, representatives;
    vertex_fan_components(vid, component_of, representatives);

    // Nowhere to go when the fan is one piece.
    if (representatives.size() <= 1) return {};

    const std::vector<size_t>& fan = m_vertex_connectivity[vid].m_conn_tris;
    const size_t here = std::lower_bound(fan.begin(), fan.end(), t.fid(*this)) - fan.begin();
    assert(here < fan.size() && fan[here] == t.fid(*this));

    // Representatives are in increasing order, so "the next component" is the next one
    // along, wrapping once -- the same traversal the caller gets from repeated calls.
    const size_t next_rep = representatives[(component_of[here] + 1) % representatives.size()];

    const int lv_next = m_tri_connectivity[next_rep].find(vid);
    assert(lv_next != -1);

    // Same convention as get_one_ring_tris_for_vertex: the tuple owns `vid`.
    return Tuple(vid, (lv_next + 2) % 3, next_rep, *this);
}

// a valid mesh can have triangles that are is_removed == true
bool wmtk::TriMesh::check_mesh_connectivity_validity() const
{
    std::vector<std::vector<size_t>> conn_tris(vert_capacity());
    for (size_t i = 0; i < tri_capacity(); i++) {
        if (m_tri_connectivity[i].m_is_removed) continue;
        for (int j = 0; j < 3; j++) conn_tris[m_tri_connectivity[i][j]].push_back(i);
    }

    for (unsigned i = 0; i < vert_capacity(); ++i)
        std::sort(conn_tris[i].begin(), conn_tris[i].end());

    // check conn_tets duplication, order, amount ...
    for (size_t i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;

        assert(
            m_vertex_connectivity[i].m_conn_tris == conn_tris[i] &&
            "m_vertex_connectivity[i].m_conn_tris!=conn_tris[i]");
        if (m_vertex_connectivity[i].m_conn_tris != conn_tris[i]) return false;
    }

    // Edge adjacency and vertex fan components are derived from m_conn_tris on demand
    // rather than stored, so there is no second structure here that could fall out of step
    // with the one checked above. What the operations get wrong instead is the
    // connectivity itself, which WMTK_DEBUG_BRUTE_FORCE_OPS catches by comparing each
    // split, collapse and swap against a from-scratch reference.
    return true;
}

bool wmtk::TriMesh::check_edge_manifold() const
{
    for (const Tuple& e : get_edges()) {
        if (edge_valence(e) > 2) return false;
    }
    return true;
}

bool TriMesh::split_edge(const Tuple& t, std::vector<Tuple>& new_tris)
{
    if (!split_edge_before(t)) {
        return false;
    }
    if (!t.is_valid(*this)) {
        return false;
    }
    if (dry_run()) return true;
    // get local eid for return tuple construction
    const size_t eid = t.local_eid(*this);
    const size_t t_fid = t.fid(*this);
    // get the vids
    const size_t vid1 = t.vid(*this);
    const size_t vid2 = t.switch_vertex(*this).vid(*this);
    if (m_curve_history) curve_history_before({vid1, vid2});
    std::vector<size_t> fids;
    fids.reserve(2);
    std::vector<size_t> vid3s;
    vid3s.reserve(2);

    // find neighboring faces sharing vid1 and vid2
    for (const size_t f : m_vertex_connectivity[vid1].m_conn_tris) {
        size_t v3;
        bool v2_found = false;
        for (const size_t v : m_tri_connectivity[f].m_indices) {
            if (v == vid2) {
                v2_found = true;
                continue;
            }
            if (v != vid1) {
                v3 = v;
            }
        }

        if (!v2_found) {
            continue;
        }
        fids.push_back(f);
        vid3s.push_back(v3);
    }
    assert(!(fids.empty() || vid3s.empty()));

    // record the vids that will be modified for roll backs on failure
    std::vector<std::pair<size_t, VertexConnectivity>> old_vertices(2);
    std::vector<std::pair<size_t, TriangleConnectivity>> old_tris;
    old_vertices[0] = std::make_pair(vid1, m_vertex_connectivity[vid1]);
    old_vertices[1] = std::make_pair(vid2, m_vertex_connectivity[vid2]);
    for (size_t i = 0; i < vid3s.size(); ++i) {
        old_vertices.emplace_back(vid3s[i], m_vertex_connectivity[vid3s[i]]);
        old_tris.emplace_back(fids[i], m_tri_connectivity[fids[i]]);
    }

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (!check_mesh_connectivity_validity()) {
        log_and_throw_error("split_edge: connectivity was already invalid on entry");
    }
    // Before the slots are reserved: past this point tri_capacity() counts them, and they
    // are live but unfilled.
    const size_t bf_tri_cap = tri_capacity();
#endif

    const size_t new_vid = get_next_empty_slot_v();
    std::vector<size_t> new_fids(fids.size());
    for (size_t i = 0; i < fids.size(); ++i) {
        new_fids[i] = get_next_empty_slot_t();
    }

    // abort before mutating if we ran out of preallocated slots; mark any reserved
    // slots removed so they don't become live-but-empty phantoms.
    {
        bool slots_ok = (new_vid != INVALID_SLOT);
        for (size_t f : new_fids)
            if (f == INVALID_SLOT) slots_ok = false;
        if (!slots_ok) {
            if (new_vid != INVALID_SLOT) m_vertex_connectivity[new_vid].m_is_removed = true;
            for (size_t f : new_fids)
                if (f != INVALID_SLOT) m_tri_connectivity[f].m_is_removed = true;
            return false;
        }
    }

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    const std::string brute_force_expected = debug_reference_split(vid1, vid2, new_vid, bf_tri_cap);
#endif

    // first work on the vids
    // the old triangles are connected to the vertex of t
    // fid1_vid3
    for (size_t i = 0; i < fids.size(); ++i) {
        m_vertex_connectivity[vid3s[i]].m_conn_tris.push_back(new_fids[i]);
        std::sort(
            m_vertex_connectivity[vid3s[i]].m_conn_tris.begin(),
            m_vertex_connectivity[vid3s[i]].m_conn_tris.end());
    }

    // vid2
    for (size_t i = 0; i < fids.size(); ++i) {
        vector_erase(m_vertex_connectivity[vid2].m_conn_tris, fids[i]);
        m_vertex_connectivity[vid2].m_conn_tris.push_back(new_fids[i]);
    }

    std::sort(
        m_vertex_connectivity[vid2].m_conn_tris.begin(),
        m_vertex_connectivity[vid2].m_conn_tris.end());

    // new_vid
    for (size_t i = 0; i < fids.size(); ++i) {
        m_vertex_connectivity[new_vid].m_conn_tris.push_back(fids[i]);
    }
    for (size_t i = 0; i < fids.size(); ++i) {
        m_vertex_connectivity[new_vid].m_conn_tris.push_back(new_fids[i]);
    }
    std::sort(
        m_vertex_connectivity[new_vid].m_conn_tris.begin(),
        m_vertex_connectivity[new_vid].m_conn_tris.end());


    // now the triangles
    // need to update the hash
    // fid1 fid2 update m_indices and hash
    for (size_t i = 0; i < fids.size(); ++i) {
        const size_t fid = fids[i];
        const size_t vid3 = vid3s[i];
        const size_t new_fid = new_fids[i];

        const size_t tj = m_tri_connectivity[fid].find(vid2);
        m_tri_connectivity[fid].m_indices[tj] = new_vid;
        m_tri_connectivity[fid].hash++;
        const size_t ti = m_tri_connectivity[fid].find(vid1);
        const size_t tk = m_tri_connectivity[fid].find(vid3);
        // new_fid1 m_indices in same order
        m_tri_connectivity[new_fid].m_indices[ti] = new_vid;
        m_tri_connectivity[new_fid].m_indices[tj] = vid2;
        m_tri_connectivity[new_fid].m_indices[tk] = vid3;
        m_tri_connectivity[new_fid].hash++;
    }

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (debug_canonical_form() != brute_force_expected) {
        log_and_throw_error(
            "split_edge({},{}) disagrees with the brute-force reference.\nexpected:\n{}\ngot:\n{}",
            vid1,
            vid2,
            brute_force_expected,
            debug_canonical_form());
    }
#endif

    // make the new tuple
    size_t min_fid = m_vertex_connectivity[new_vid].m_conn_tris[0]; // making use of sorted vector


    int l = m_tri_connectivity[min_fid].find(new_vid);
    auto new_vertex = Tuple(new_vid, (l + 2) % 3, min_fid, *this);
    auto return_tuple = Tuple(vid1, eid, t_fid, *this);
    assert(new_vertex.is_valid(*this));
    assert(return_tuple.is_valid(*this));

    new_tris = get_one_ring_tris_for_vertex(new_vertex);
    start_protect_attributes();

    // roll back if not successful
    if (!split_edge_after(return_tuple) || !invariants(new_tris)) {
        // rollback topo
        // restore old v, t
        for (const auto& old_v : old_vertices) {
            m_vertex_connectivity[old_v.first] = old_v.second;
        }
        for (const auto& old_t : old_tris) {
            m_tri_connectivity[old_t.first] = old_t.second;
        }
        // erase new_vid new_fids
        m_vertex_connectivity[new_vid].m_conn_tris.clear();
        m_vertex_connectivity[new_vid].m_is_removed = true;
        for (size_t i = 0; i < fids.size(); ++i) {
            m_tri_connectivity[new_fids[i]].m_is_removed = true;
        }
        rollback_protected_attributes();
        return false;
    }
    if (m_history) {
        history::Edit e{history::EditKind::split_edge, {vid1, vid2, new_vid}, {}, {}};
        for (size_t i = 0; i < fids.size(); ++i) {
            e.faces.push_back(fids[i]);
            e.faces.push_back(new_fids[i]);
        }
        commit_history(std::move(e));
    }
    if (m_curve_history) {
        curve_history_commit(
            history::EditKind::split_edge,
            {vid1, vid2, new_vid},
            {vid1, vid2, new_vid});
    }
    release_protect_attributes();
    return true;
}

// bool TriMesh::collapse_edge(const Tuple& loc0, std::vector<Tuple>& new_tris)
// {
//     if (!collapse_edge_before(loc0)) {
//         return false;
//     }
//     // get fid for the return tuple
//     // take the face that shares the same vertex the loc0 tuple is pointing to
//     // or if that face doesn't exit
//     // take the face that shares the same vertex of loc0
//     auto new_fid =
//         loc0.switch_vertex(*this).switch_edge(*this).switch_face(*this).has_value()
//             ?
//             (loc0.switch_vertex(*this).switch_edge(*this).switch_face(*this).value()).fid(*this)
//             : (loc0.switch_edge(*this).switch_face(*this).value()).fid(*this);
//     // get the vids
//     size_t vid1 = loc0.vid(*this);
//     size_t vid2 = switch_vertex(loc0).vid(*this);

//     // record the vids that will be erased for roll backs on failure
//     std::vector<std::pair<size_t, VertexConnectivity>> old_vertices(2);
//     old_vertices[0] = std::make_pair(vid1, m_vertex_connectivity[vid1]);
//     old_vertices[1] = std::make_pair(vid2, m_vertex_connectivity[vid2]);

//     // get the fids
//     auto n1_fids = m_vertex_connectivity[vid1].m_conn_tris;

//     auto n2_fids = m_vertex_connectivity[vid2].m_conn_tris;

//     // get the fids that will be modified
//     auto n12_intersect_fids = set_intersection(n1_fids, n2_fids);
//     // check if the triangles intersection is the one adjcent to the edge
//     size_t test_fid1 = loc0.fid(*this);
//     TriMesh::Tuple loc1 = switch_face(loc0).value_or(loc0);
//     size_t test_fid2 = loc1.fid(*this);
//     //"faces at the edge is not correct"
//     assert(
//         vector_contains(n12_intersect_fids, test_fid1) &&
//         vector_contains(n12_intersect_fids, test_fid2));
//     // now mark the vertices as removed so the assertion for tuple validity in switch operations
//     // won't fail
//     m_vertex_connectivity[vid1].m_is_removed = true;
//     m_vertex_connectivity[vid2].m_is_removed = true;
//     for (size_t fid : n12_intersect_fids) {
//         m_tri_connectivity[fid].m_is_removed = true;
//     }

//     std::vector<size_t> n12_union_fids;
//     std::set_union(
//         n1_fids.begin(),
//         n1_fids.end(),
//         n2_fids.begin(),
//         n2_fids.end(),
//         std::back_inserter(n12_union_fids));

//     // record the fids that will be modified/erased for roll back on failure
//     vector_unique(n12_union_fids);
//     std::vector<std::pair<size_t, TriangleConnectivity>> old_tris(n12_union_fids.size());

//     for (int i = 0; i < old_tris.size(); i++) {
//         size_t fid = n12_union_fids[i];
//         old_tris[i] = std::make_pair(fid, m_tri_connectivity[fid]);
//         m_tri_connectivity[fid].hash++;
//     }
//     // modify the triangles
//     // the m_conn_tris needs to be sorted
//     size_t new_vid = get_next_empty_slot_v();
//     for (size_t fid : n1_fids) {
//         if (m_tri_connectivity[fid].m_is_removed)
//             continue;
//         else {
//             int j = m_tri_connectivity[fid].find(vid1);
//             m_tri_connectivity[fid].m_indices[j] = new_vid;
//         }
//     }
//     for (size_t fid : n2_fids) {
//         if (m_tri_connectivity[fid].m_is_removed)
//             continue;
//         else {
//             int j = m_tri_connectivity[fid].find(vid2);
//             m_tri_connectivity[fid].m_indices[j] = new_vid;
//         }
//     }

//     // now work on vids
//     // add in the new vertex

//     for (size_t fid : n12_union_fids) {
//         if (m_tri_connectivity[fid].m_is_removed)
//             continue;
//         else
//             m_vertex_connectivity[new_vid].m_conn_tris.push_back(fid);
//     }
//     // This is sorting too, and it is important to sort
//     vector_unique(m_vertex_connectivity[new_vid].m_conn_tris);

//     // remove the erased fids from the vertices' (the one of the triangles that is not the end
//     // points of the edge) connectivity list
//     std::vector<std::pair<size_t, size_t>> same_edge_vid_fid;
//     for (size_t fid : n12_intersect_fids) {
//         auto f_vids = m_tri_connectivity[fid].m_indices;
//         for (size_t f_vid : f_vids) {
//             if (f_vid != vid1 && f_vid != vid2) {
//                 same_edge_vid_fid.emplace_back(f_vid, fid);
//                 assert(vector_contains(m_vertex_connectivity[f_vid].m_conn_tris, fid));
//                 vector_erase(m_vertex_connectivity[f_vid].m_conn_tris, fid);
//             }
//         }
//     }

//     // ? ? tuples changes. this needs to be done before post check since checked are done on tuples
//     // update the old tuple version number
//     // create an edge tuple for each changed edge
//     // call back check will be done on this vector of tuples

//     assert(m_vertex_connectivity[new_vid].m_conn_tris.size() != 0);

//     const size_t gfid = m_vertex_connectivity[new_vid].m_conn_tris[0];
//     int j = m_tri_connectivity[gfid].find(new_vid);
//     auto new_t = Tuple(new_vid, (j + 2) % 3, gfid, *this);
//     int j_ret = m_tri_connectivity[new_fid].find(new_vid);
//     auto return_t = Tuple(new_vid, (j_ret + 2) % 3, new_fid, *this);
//     assert(new_t.is_valid(*this));
//     new_tris = get_one_ring_tris_for_vertex(new_t);

//     start_protect_attributes();

//     if (!collapse_edge_after(return_t) || !invariants(new_tris)) {
//         // if call back check failed roll back
//         // restore the changes for connected triangles and vertices
//         // resotre the version-number
//         // removed restore to false

//         for (auto rollback : old_tris) {
//             size_t fid = rollback.first;
//             m_tri_connectivity[fid] = rollback.second;
//         }
//         for (auto rollback : old_vertices) {
//             size_t vid = rollback.first;
//             m_vertex_connectivity[vid] = rollback.second;
//         }
//         m_vertex_connectivity[new_vid].m_conn_tris.clear();
//         m_vertex_connectivity[new_vid].m_is_removed = true;
//         for (auto vid_fid : same_edge_vid_fid) {
//             size_t vid = vid_fid.first;
//             size_t fid = vid_fid.second;
//             m_vertex_connectivity[vid].m_conn_tris.push_back(fid);
//             std::sort(
//                 m_vertex_connectivity[vid].m_conn_tris.begin(),
//                 m_vertex_connectivity[vid].m_conn_tris.end());
//         }
//         for (size_t fid : n12_intersect_fids) {
//             m_tri_connectivity[fid].m_is_removed = false;
//         }

//         rollback_protected_attributes();
//         return false;
//     }
//     release_protect_attributes();
//     return true;
// }

bool TriMesh::collapse_edge(const Tuple& loc0, std::vector<Tuple>& new_tris)
{
    if (!collapse_edge_before(loc0)) {
        return false;
    }

    // A collapse consuming every face at both endpoints -- the two edges of a lone triangle,
    // say -- would leave the surviving vertex live but faceless, which no tuple can point
    // at. The link condition used to rule this out on the way in; refuse it explicitly so
    // it stays ruled out when the link condition is off.
    {
        const size_t vid1 = loc0.vid(*this);
        const size_t vid2 = loc0.switch_vertex(*this).vid(*this);
        const auto& n1 = m_vertex_connectivity[vid1].m_conn_tris;
        const auto& n2 = m_vertex_connectivity[vid2].m_conn_tris;
        const size_t shared = set_intersection(n1, n2).size();
        if (shared == n1.size() && shared == n2.size()) {
            return false;
        }
    }
    if (dry_run()) return true; // checks done, the change would come next

    // collapse_edge_conn retires the tuple's own vertex and keeps the other.
    const size_t v_removed = loc0.vid(*this);
    const size_t v_kept = loc0.switch_vertex(*this).vid(*this);
    if (m_curve_history) curve_history_before({v_removed, v_kept});

    Tuple return_t;
    size_t new_vid;
    std::vector<std::pair<size_t, TriangleConnectivity>> old_tris;
    std::vector<std::pair<size_t, VertexConnectivity>> old_vertices;
    std::vector<std::pair<size_t, size_t>> same_edge_vid_fid;
    std::vector<size_t> n12_intersect_fids;

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (!check_mesh_connectivity_validity()) {
        log_and_throw_error("collapse_edge: connectivity was already invalid on entry");
    }
    // collapse_edge_conn retires the tuple's own vertex and keeps the other.
    const size_t bf_removed = loc0.vid(*this);
    const size_t bf_kept = loc0.switch_vertex(*this).vid(*this);
    const std::string brute_force_expected = debug_reference_collapse(bf_removed, bf_kept);
#endif

    collapse_edge_conn(
        loc0,
        new_tris,
        return_t,
        new_vid,
        old_tris,
        old_vertices,
        same_edge_vid_fid,
        n12_intersect_fids);

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (debug_canonical_form() != brute_force_expected) {
        log_and_throw_error(
            "collapse_edge({}->{}) disagrees with the brute-force reference.\nexpected:\n{}\ngot:"
            "\n{}",
            bf_removed,
            bf_kept,
            brute_force_expected,
            debug_canonical_form());
    }
#endif

    start_protect_attributes();

    if (!collapse_edge_after(return_t) || !invariants(new_tris)) {
        // if call back check failed roll back
        // restore the changes for connected triangles and vertices
        // resotre the version-number
        // removed restore to false

        // for (auto rollback : old_tris) {
        //     size_t fid = rollback.first;
        //     m_tri_connectivity[fid] = rollback.second;
        // }
        // for (auto rollback : old_vertices) {
        //     size_t vid = rollback.first;
        //     m_vertex_connectivity[vid] = rollback.second;
        // }
        // m_vertex_connectivity[new_vid].m_conn_tris.clear();
        // m_vertex_connectivity[new_vid].m_is_removed = true;
        // for (auto vid_fid : same_edge_vid_fid) {
        //     size_t vid = vid_fid.first;
        //     size_t fid = vid_fid.second;
        //     m_vertex_connectivity[vid].m_conn_tris.push_back(fid);
        //     std::sort(
        //         m_vertex_connectivity[vid].m_conn_tris.begin(),
        //         m_vertex_connectivity[vid].m_conn_tris.end());
        // }
        // for (size_t fid : n12_intersect_fids) {
        //     m_tri_connectivity[fid].m_is_removed = false;
        // }
        collapse_edge_rollback(
            new_vid,
            old_tris,
            old_vertices,
            same_edge_vid_fid,
            n12_intersect_fids);

        rollback_protected_attributes();
        return false;
    }
    if (m_history) {
        commit_history({history::EditKind::collapse_edge, {v_removed, v_kept}, {}, {}});
    }
    if (m_curve_history) {
        curve_history_commit(history::EditKind::collapse_edge, {v_removed, v_kept}, {v_kept});
    }
    release_protect_attributes();
    return true;
}

void TriMesh::collapse_edge_rollback(
    size_t& new_vid,
    std::vector<std::pair<size_t, TriangleConnectivity>>& old_tris,
    std::vector<std::pair<size_t, VertexConnectivity>>& old_vertices,
    std::vector<std::pair<size_t, size_t>>& same_edge_vid_fid,
    std::vector<size_t>& n12_intersect_fids)
{
    for (auto rollback : old_tris) {
        size_t fid = rollback.first;
        m_tri_connectivity[fid] = rollback.second;
    }
    for (auto rollback : old_vertices) {
        size_t vid = rollback.first;
        m_vertex_connectivity[vid] = rollback.second;
    }

    // CHANGE: no new vertex
    // m_vertex_connectivity[new_vid].m_conn_tris.clear();
    // m_vertex_connectivity[new_vid].m_is_removed = true;


    for (auto vid_fid : same_edge_vid_fid) {
        size_t vid = vid_fid.first;
        size_t fid = vid_fid.second;
        m_vertex_connectivity[vid].m_conn_tris.push_back(fid);
        std::sort(
            m_vertex_connectivity[vid].m_conn_tris.begin(),
            m_vertex_connectivity[vid].m_conn_tris.end());
    }
    for (size_t fid : n12_intersect_fids) {
        m_tri_connectivity[fid].m_is_removed = false;
    }

    rollback_protected_attributes();
}


void TriMesh::collapse_edge_conn(
    const Tuple& loc0,
    std::vector<Tuple>& new_tris,
    Tuple& return_t,
    size_t& new_vid,
    std::vector<std::pair<size_t, TriangleConnectivity>>& old_tris,
    std::vector<std::pair<size_t, VertexConnectivity>>& old_vertices,
    std::vector<std::pair<size_t, size_t>>& same_edge_vid_fid,
    std::vector<size_t>& n12_intersect_fids)
{
    // get fid for the return tuple
    // take the face that shares the same vertex the loc0 tuple is pointing to
    // or if that face doesn't exit
    // take the face that shares the same vertex of loc0
    const SmartTuple smart_loc0(*this, loc0);
    const SmartTuple opp_edge = smart_loc0.switch_vertex().switch_edge();
    const auto opp_edge_opp_faces = opp_edge.tuple().switch_faces(*this);
    size_t new_fid = -1;
    if (!opp_edge_opp_faces.empty()) {
        new_fid = opp_edge_opp_faces[0].fid(*this);
    } else {
        const SmartTuple inc_edge = smart_loc0.switch_edge();
        const auto inc_edge_opp_faces = inc_edge.tuple().switch_faces(*this);
        if (!inc_edge_opp_faces.empty()) {
            new_fid = inc_edge_opp_faces[0].fid(*this);
        }
        // Otherwise both of loc0's other edges are on the boundary, so no face of the
        // collapsed edge's star survives to carry the return tuple. That is reachable
        // whenever the collapsed triangle is only attached to the rest of the mesh through
        // its vertices -- one wing of a bowtie, say. The link condition used to make it
        // unreachable, which is why this arm used to be an assert. Resolved below, once the
        // survivor's face list is known.
    }

    // get the vids
    const size_t vid1 = loc0.vid(*this);
    const size_t vid2 = switch_vertex(loc0).vid(*this);

    // record the vids that will be erased for roll backs on failure
    old_vertices.resize(2);
    old_vertices[0] = std::make_pair(vid1, m_vertex_connectivity[vid1]);
    old_vertices[1] = std::make_pair(vid2, m_vertex_connectivity[vid2]);

    // get the fids
    const auto n1_fids = m_vertex_connectivity[vid1].m_conn_tris;
    const auto n2_fids = m_vertex_connectivity[vid2].m_conn_tris;

    // get the fids that will be modified
    n12_intersect_fids = set_intersection(n1_fids, n2_fids);
#ifndef NDEBUG
    {
        // check if the triangles intersection is the one adjcent to the edge
        assert(vector_contains(n12_intersect_fids, loc0.fid(*this)));
        for (const Tuple& loc1 : loc0.switch_faces(*this)) {
            assert(vector_contains(n12_intersect_fids, loc1.fid(*this)));
        }
        //"faces at the edge is not correct"
    }
#endif // !NDEBUG

    // now mark the vertices as removed so the assertion for tuple validity in switch operations
    // won't fail

    // CHANGE: preserve v2 now, do not generate new vertex for collapse
    m_vertex_connectivity[vid1].m_is_removed = true;
    // m_vertex_connectivity[vid2].m_is_removed = true;
    for (size_t fid : n12_intersect_fids) {
        m_tri_connectivity[fid].m_is_removed = true;
    }

    std::vector<size_t> n12_union_fids;
    std::set_union(
        n1_fids.begin(),
        n1_fids.end(),
        n2_fids.begin(),
        n2_fids.end(),
        std::back_inserter(n12_union_fids));

    // record the fids that will be modified/erased for roll back on failure
    vector_unique(n12_union_fids);
    old_tris.resize(n12_union_fids.size());

    for (int i = 0; i < old_tris.size(); i++) {
        size_t fid = n12_union_fids[i];
        old_tris[i] = std::make_pair(fid, m_tri_connectivity[fid]);
        m_tri_connectivity[fid].hash++;
    }
    // modify the triangles
    // the m_conn_tris needs to be sorted

    // CHANGE: new_vid now is v2
    // new_vid = get_next_empty_slot_v();
    new_vid = vid2;

    for (size_t fid : n1_fids) {
        if (m_tri_connectivity[fid].m_is_removed)
            continue;
        else {
            int j = m_tri_connectivity[fid].find(vid1);

            // CHANGE: new_vid now is v2
            // m_tri_connectivity[fid].m_indices[j] = new_vid;
            m_tri_connectivity[fid].m_indices[j] = vid2;
        }
    }
    // CHANGE: no need to update
    // for (size_t fid : n2_fids) {
    //     if (m_tri_connectivity[fid].m_is_removed)
    //         continue;
    //     else {
    //         int j = m_tri_connectivity[fid].find(vid2);
    //         m_tri_connectivity[fid].m_indices[j] = new_vid;
    //     }
    // }

    // now work on vids
    // add in the new vertex

    // CHANGE: change vf connectivity f v2 instead of adding new

    // add preserved v1 faces to v2
    // clear v2 conn first
    m_vertex_connectivity[vid2].m_conn_tris.clear();
    for (size_t fid : n12_union_fids) {
        if (m_tri_connectivity[fid].m_is_removed) {
            continue;
        } else {
            m_vertex_connectivity[vid2].m_conn_tris.push_back(fid);
        }
    }

    // this is sorting
    vector_unique(m_vertex_connectivity[vid2].m_conn_tris);

    // for (size_t fid : n12_union_fids) {
    //     if (m_tri_connectivity[fid].m_is_removed)
    //         continue;
    //     else
    //         m_vertex_connectivity[new_vid].m_conn_tris.push_back(fid);
    // }
    // // This is sorting too, and it is important to sort
    // vector_unique(m_vertex_connectivity[new_vid].m_conn_tris);

    // remove the erased fids from the vertices' (the one of the triangles that is not the end
    // points of the edge) connectivity list

    for (size_t fid : n12_intersect_fids) {
        auto f_vids = m_tri_connectivity[fid].m_indices;
        for (size_t f_vid : f_vids) {
            if (f_vid != vid1 && f_vid != vid2) {
                same_edge_vid_fid.emplace_back(f_vid, fid);
                assert(vector_contains(m_vertex_connectivity[f_vid].m_conn_tris, fid));
                vector_erase(m_vertex_connectivity[f_vid].m_conn_tris, fid);
            }
        }
    }

    // Merge duplicate triangles.
    //
    // Two faces end up with the same vertex triple exactly when some edge {x,y} was in the
    // link of both endpoints -- which is what the second half of check_link_condition()
    // forbids. With the link condition off that can happen, and a simplicial complex cannot
    // hold the same triangle twice: tuple_from_vids() would throw and every fan-based
    // routine would have to tolerate the pair. Keep the smallest fid of each group and drop
    // the rest. The dropped faces' own attributes go with them.
    {
        std::map<std::array<size_t, 3>, size_t> first_with_key;
        std::vector<size_t> merged_away;
        // m_conn_tris is sorted, so the first face seen for a key is the smallest fid.
        for (const size_t fid : m_vertex_connectivity[vid2].m_conn_tris) {
            std::array<size_t, 3> key = m_tri_connectivity[fid].m_indices;
            std::sort(key.begin(), key.end());
            if (!first_with_key.try_emplace(key, fid).second) {
                merged_away.push_back(fid);
            }
        }
        for (const size_t fid : merged_away) {
            m_tri_connectivity[fid].m_is_removed = true;
            for (const size_t f_vid : m_tri_connectivity[fid].m_indices) {
                if (f_vid == vid1 || f_vid == vid2) continue;
                // Recorded the same way as the faces at the collapsed edge, so the existing
                // rollback path restores them without knowing why they went away.
                same_edge_vid_fid.emplace_back(f_vid, fid);
                vector_erase(m_vertex_connectivity[f_vid].m_conn_tris, fid);
            }
            vector_erase(m_vertex_connectivity[vid2].m_conn_tris, fid);
        }
    }

    // Retire vertices left with no incident face.
    //
    // A vertex joined to the collapsed edge by a single triangle loses it here; if it has
    // nothing else it is live but faceless, which no navigation can express. Capturing it
    // in old_vertices first means the existing rollback un-removes it: the restore puts
    // back m_is_removed == false, and the same_edge_vid_fid replay that follows refills its
    // face list.
    {
        std::set<size_t> candidates;
        for (const auto& [v, f] : same_edge_vid_fid) candidates.insert(v);
        for (const size_t v : candidates) {
            if (!m_vertex_connectivity[v].m_is_removed &&
                m_vertex_connectivity[v].m_conn_tris.empty()) {
                old_vertices.emplace_back(v, m_vertex_connectivity[v]);
                m_vertex_connectivity[v].m_is_removed = true;
            }
        }
    }

    // ? ? tuples changes. this needs to be done before post check since checked are done on tuples
    // update the old tuple version number
    // create an edge tuple for each changed edge
    // call back check will be done on this vector of tuples

    assert(m_vertex_connectivity[new_vid].m_conn_tris.size() != 0);

    // CHANGE: new_vid to vid2,


    const size_t gfid = m_vertex_connectivity[new_vid].m_conn_tris[0];
    int j = m_tri_connectivity[gfid].find(new_vid);
    auto new_t = Tuple(new_vid, (j + 2) % 3, gfid, *this);
    // new_fid was picked before the mutation. It may have been left unset because nothing
    // in the star survives, or it may since have been merged away as a duplicate; either
    // way the survivor's own first face is a valid home for the return tuple.
    if (new_fid == size_t(-1) || m_tri_connectivity[new_fid].m_is_removed) {
        new_fid = gfid;
    }
    int j_ret = m_tri_connectivity[new_fid].find(new_vid);
    return_t = Tuple(new_vid, (j_ret + 2) % 3, new_fid, *this);
    assert(new_t.is_valid(*this));
    new_tris = get_one_ring_tris_for_vertex(new_t);
}


bool TriMesh::swap_edge(const Tuple& t, std::vector<Tuple>& new_tris)
{
    if (!swap_edge_before(t)) {
        return false;
    }

    // get the vids
    size_t vid1 = t.vid(*this);
    size_t vid2 = t.switch_vertex(*this).vid(*this);

    const auto t_opps = t.switch_faces(*this);
    if (t_opps.size() != 1) {
        // should be already checked in swap_edge_before
        return false; // can't sawp on boundary or non-manifold edge
    }
    if (dry_run()) return true;

    Tuple tmp_tuple;
    tmp_tuple = t_opps[0];
    assert(tmp_tuple.is_valid(*this));
    tmp_tuple = tmp_tuple.switch_edge(*this);
    size_t vid3 = tmp_tuple.switch_vertex(*this).vid(*this);
    auto tmp_tuple2 = t.switch_edge(*this);
    assert(tmp_tuple2.is_valid(*this));
    size_t vid4 = tmp_tuple2.switch_vertex(*this).vid(*this);
    if (m_curve_history) curve_history_before({vid1, vid2, vid3, vid4});
    // record the vids that will be changed for roll backs on failure
    // namely the 4 vertices of the 2 triangles
    std::vector<std::pair<size_t, VertexConnectivity>> old_vertices(4);
    old_vertices[0] = std::make_pair(vid1, m_vertex_connectivity[vid1]);
    old_vertices[1] = std::make_pair(vid2, m_vertex_connectivity[vid2]);
    old_vertices[2] = std::make_pair(vid3, m_vertex_connectivity[vid3]);
    old_vertices[3] = std::make_pair(vid4, m_vertex_connectivity[vid4]);

    // check if the triangles intersection is the one adjcent to the edge
    size_t test_fid1 = t.fid(*this);
    size_t test_fid2 = t_opps[0].fid(*this);

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (!check_mesh_connectivity_validity()) {
        log_and_throw_error("swap_edge: connectivity was already invalid on entry");
    }
    const std::string brute_force_expected = debug_reference_swap(vid1, vid2, test_fid1, test_fid2);
#endif
    // record the fids that will be changed for roll backs on failure
    std::vector<std::pair<size_t, TriangleConnectivity>> old_tris(2);
    old_tris[0] = std::make_pair(test_fid1, m_tri_connectivity[test_fid1]);
    old_tris[1] = std::make_pair(test_fid2, m_tri_connectivity[test_fid2]);

    // first work on triangles, there are only 2
    int j = m_tri_connectivity[test_fid1].find(vid2);
    m_tri_connectivity[test_fid1].m_indices[j] = vid3;
    m_tri_connectivity[test_fid1].hash++;

    j = m_tri_connectivity[test_fid2].find(vid1);
    m_tri_connectivity[test_fid2].m_indices[j] = vid4;
    m_tri_connectivity[test_fid2].hash++;

    // then work on the vertices
    vector_erase(m_vertex_connectivity[vid1].m_conn_tris, test_fid2);
    vector_erase(m_vertex_connectivity[vid2].m_conn_tris, test_fid1);
    m_vertex_connectivity[vid3].m_conn_tris.push_back(test_fid1);
    vector_unique(m_vertex_connectivity[vid3].m_conn_tris);
    m_vertex_connectivity[vid4].m_conn_tris.push_back(test_fid2);
    vector_unique(m_vertex_connectivity[vid4].m_conn_tris);

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (debug_canonical_form() != brute_force_expected) {
        log_and_throw_error(
            "swap_edge({},{}) disagrees with the brute-force reference.\nexpected:\n{}\ngot:\n{}",
            vid1,
            vid2,
            brute_force_expected,
            debug_canonical_form());
    }
#endif

    // change the tuple to the new edge tuple
    auto new_t = tuple_from_edge(vid4, vid3, test_fid2);

    assert(new_t.switch_vertex(*this).vid(*this) != vid1);
    assert(new_t.switch_vertex(*this).vid(*this) != vid2);
    assert(new_t.is_valid(*this));
    new_tris = {new_t, new_t.switch_faces(*this)[0]};
    start_protect_attributes();
    if (!swap_edge_after(new_t) || !invariants(new_tris)) {
        // restore the vertex and faces
        for (const auto& old_v : old_vertices) {
            m_vertex_connectivity[old_v.first] = old_v.second;
        }
        for (const auto& old_tri : old_tris) {
            m_tri_connectivity[old_tri.first] = old_tri.second;
        }
        rollback_protected_attributes();

        return false;
    }
    if (m_history) {
        commit_history(
            {history::EditKind::swap_edge, {vid1, vid2, vid3, vid4}, {test_fid1, test_fid2}, {}});
    }
    if (m_curve_history) {
        curve_history_commit(history::EditKind::swap_edge, {}, {vid1, vid2, vid3, vid4});
    }
    release_protect_attributes();
    return true;
}

bool TriMesh::smooth_vertex(const Tuple& loc0)
{
    if (!smooth_before(loc0)) return false;
    if (dry_run()) return true;

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    // Smoothing moves a vertex without touching connectivity, so the reference is simply
    // that nothing about the mesh changed. Worth checking: a subclass whose smooth_after
    // reached into the topology would be caught here rather than much later.
    if (!check_mesh_connectivity_validity()) {
        log_and_throw_error("smooth_vertex: connectivity was already invalid on entry");
    }
    const std::string brute_force_expected = debug_canonical_form();
#endif

    start_protect_attributes();
    const bool ok = smooth_after(loc0) && invariants(get_one_ring_tris_for_vertex(loc0));
    if (m_check_smoothing_stays_in_star) check_smoothing_stayed_in_star(loc0.vid(*this));
    if (!ok) {
        rollback_protected_attributes();
        return false;
    }
    if (m_history) commit_history({history::EditKind::move_vertices, {}, {}, {}});
    if (m_curve_history) curve_history_commit(history::EditKind::move_vertices, {}, {});
    release_protect_attributes();

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (debug_canonical_form() != brute_force_expected) {
        log_and_throw_error(
            "smooth_vertex({}) changed the connectivity, which it must not.\nexpected:\n{}\ngot:"
            "\n{}",
            loc0.vid(*this),
            brute_force_expected,
            debug_canonical_form());
    }
#endif
    return true;
}

void TriMesh::check_smoothing_stayed_in_star(const size_t vid)
{
    const auto tri_has = [&](size_t fid, size_t skip) {
        for (size_t k = 0; k < 3; ++k) {
            if (k != skip && m_tri_connectivity[fid][k] == vid) return true;
        }
        return false;
    };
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
        // Edge 3 * fid + l is the edge of triangle fid opposite its l-th vertex.
        kind = "edge";
        bad = first_outside(p_edge_attrs, [&](size_t e) { return tri_has(e / 3, e % 3); });
    }
    if (!bad) {
        kind = "triangle";
        bad = first_outside(p_face_attrs, [&](size_t f) { return tri_has(f, 3); });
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

bool TriMesh::split_face(const Tuple& t, std::vector<Tuple>& new_tris)
{
    if (!split_face_before(t)) {
        return false;
    }
    if (!t.is_valid(*this)) {
        return false;
    }
    if (dry_run()) return true;

    // get local eid for return tuple construction
    const size_t local_eid = t.local_eid(*this);

    /**
     *
     *
     *         v2
     *         /|\
     *        / | \
     *       /  |  \
     *      /f1 ^ f0\
     *     /  /   \  \
     *    //   f2    \\
     *  v0 ----------- v1
     *
     */

    const size_t fid = t.fid(*this);

    std::array<size_t, 3> vid;
    vid[0] = t.vid(*this);
    vid[1] = t.switch_vertex(*this).vid(*this);
    vid[2] = t.switch_edge(*this).switch_vertex(*this).vid(*this);
    if (m_curve_history) curve_history_before({vid[0], vid[1], vid[2]});

    // record the vids that will be modified for roll backs on failure
    std::array<std::pair<size_t, VertexConnectivity>, 3> old_vertices;
    old_vertices[0] = {vid[0], m_vertex_connectivity[vid[0]]};
    old_vertices[1] = {vid[1], m_vertex_connectivity[vid[1]]};
    old_vertices[2] = {vid[2], m_vertex_connectivity[vid[2]]};
    std::pair<size_t, TriangleConnectivity> old_tri;
    old_tri = std::make_pair(fid, m_tri_connectivity[fid]);

    const auto conn_tris = [this, &vid](size_t i) -> std::vector<size_t>& {
        return m_vertex_connectivity[vid[i]].m_conn_tris;
    };

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (!check_mesh_connectivity_validity()) {
        log_and_throw_error("split_face: connectivity was already invalid on entry");
    }
    // Before the slots are reserved, for the same reason as split_edge.
    const size_t bf_tri_cap = tri_capacity();
#endif

    // update vertex connectivity
    const size_t new_vid = get_next_empty_slot_v();
    const size_t new_fid1 = get_next_empty_slot_t();
    const size_t new_fid2 = get_next_empty_slot_t();

    // abort before mutating if we ran out of preallocated slots; mark any reserved
    // slots removed so they don't become live-but-empty phantoms.
    {
        if (new_vid == INVALID_SLOT || new_fid1 == INVALID_SLOT || new_fid2 == INVALID_SLOT) {
            if (new_vid != INVALID_SLOT) m_vertex_connectivity[new_vid].m_is_removed = true;
            if (new_fid1 != INVALID_SLOT) m_tri_connectivity[new_fid1].m_is_removed = true;
            if (new_fid2 != INVALID_SLOT) m_tri_connectivity[new_fid2].m_is_removed = true;
            return false;
        }
    }

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    // After the slots are known, before any of the connectivity moves.
    const std::string brute_force_expected =
        debug_reference_split_face(fid, vid[0], vid[1], vid[2], new_vid, bf_tri_cap);
#endif

    vector_erase(conn_tris(0), fid);
    conn_tris(0).emplace_back(new_fid1);
    conn_tris(0).emplace_back(new_fid2);
    std::sort(conn_tris(0).begin(), conn_tris(0).end());
    conn_tris(1).emplace_back(new_fid2);
    std::sort(conn_tris(1).begin(), conn_tris(1).end());
    conn_tris(2).emplace_back(new_fid1);
    std::sort(conn_tris(2).begin(), conn_tris(2).end());

    m_vertex_connectivity[new_vid].m_conn_tris.reserve(3);
    m_vertex_connectivity[new_vid].m_conn_tris.emplace_back(fid);
    m_vertex_connectivity[new_vid].m_conn_tris.emplace_back(new_fid1);
    m_vertex_connectivity[new_vid].m_conn_tris.emplace_back(new_fid2);
    std::sort(
        m_vertex_connectivity[new_vid].m_conn_tris.begin(),
        m_vertex_connectivity[new_vid].m_conn_tris.end());

    // now the triangles
    // need to update the hash of fid
    const size_t i = m_tri_connectivity[fid].find(vid[0]);
    const size_t j = m_tri_connectivity[fid].find(vid[1]);
    const size_t k = m_tri_connectivity[fid].find(vid[2]);
    m_tri_connectivity[fid].m_indices[i] = new_vid;
    m_tri_connectivity[fid].hash++;
    // new_fid1/2 m_indices in same order
    m_tri_connectivity[new_fid1].m_indices[i] = vid[0];
    m_tri_connectivity[new_fid1].m_indices[j] = new_vid;
    m_tri_connectivity[new_fid1].m_indices[k] = vid[2];
    m_tri_connectivity[new_fid2].m_indices[i] = vid[0];
    m_tri_connectivity[new_fid2].m_indices[j] = vid[1];
    m_tri_connectivity[new_fid2].m_indices[k] = new_vid;

#ifdef WMTK_DEBUG_BRUTE_FORCE_OPS
    if (debug_canonical_form() != brute_force_expected) {
        log_and_throw_error(
            "split_face({}) disagrees with the brute-force reference.\nexpected:\n{}\ngot:\n{}",
            fid,
            brute_force_expected,
            debug_canonical_form());
    }
#endif

    // make the new tuple
    Tuple new_vertex_tuple(new_vid, (k + 2) % 3, new_fid2, *this);
    Tuple return_tuple(vid[0], local_eid, new_fid2, *this);
    assert(return_tuple.is_valid(*this));

    new_tris = get_one_ring_tris_for_vertex(new_vertex_tuple);
    start_protect_attributes();

    // roll back if not successful
    if (!split_face_after(return_tuple) || !invariants(new_tris)) {
        // rollback topo
        // restore old v, t
        for (const auto& old_v : old_vertices) {
            m_vertex_connectivity[old_v.first] = old_v.second;
        }
        m_tri_connectivity[old_tri.first] = old_tri.second;

        // erase new_vid new_fids
        m_vertex_connectivity[new_vid].m_conn_tris.clear();
        m_vertex_connectivity[new_vid].m_is_removed = true;
        m_tri_connectivity[new_fid1].m_is_removed = true;
        m_tri_connectivity[new_fid2].m_is_removed = true;
        rollback_protected_attributes();
        return false;
    }
    if (m_history) {
        commit_history(
            {history::EditKind::split_face,
             {vid[0], vid[1], vid[2], new_vid},
             {fid, new_fid1, new_fid2},
             {}});
    }
    if (m_curve_history) {
        // No tracked edge changes: a face split makes no edge of the old face's.
        curve_history_commit(history::EditKind::split_face, {}, {vid[0], vid[1], vid[2], new_vid});
    }
    release_protect_attributes();
    return true;
}

void TriMesh::consolidate_mesh()
{
    // The slots handed out since the last consolidation: past them the attributes are already
    // default (see reset_range), unless the mesh was initialized since (m_attr_tail_clean).
    constexpr size_t kAll = std::numeric_limits<size_t>::max();
    const size_t v_used = m_attr_tail_clean ? vert_capacity() : kAll;
    const size_t t_used = m_attr_tail_clean ? tri_capacity() : kAll / 3;
    auto v_cnt = 0;
    std::vector<size_t> map_v_ids(vert_capacity(), -1);
    for (auto i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;
        map_v_ids[i] = v_cnt;
        v_cnt++;
    }
    auto t_cnt = 0;
    std::vector<size_t> map_t_ids(tri_capacity(), -1);
    for (auto i = 0; i < tri_capacity(); i++) {
        if (m_tri_connectivity[i].m_is_removed) continue;
        map_t_ids[i] = t_cnt;
        t_cnt++;
    }
    v_cnt = 0;
    for (auto i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;
        if (v_cnt != i) {
            assert(v_cnt < i);
            m_vertex_connectivity[v_cnt] = m_vertex_connectivity[i];
            if (p_vertex_attrs) p_vertex_attrs->move(i, v_cnt);
        }
        for (size_t& t_id : m_vertex_connectivity[v_cnt].m_conn_tris) t_id = map_t_ids[t_id];
        v_cnt++;
    }
    t_cnt = 0;
    for (int i = 0; i < tri_capacity(); i++) {
        if (m_tri_connectivity[i].m_is_removed) continue;

        if (t_cnt != i) {
            assert(t_cnt < i);
            m_tri_connectivity[t_cnt] = m_tri_connectivity[i];
            m_tri_connectivity[t_cnt].hash = 0;
            if (p_face_attrs) p_face_attrs->move(i, t_cnt);

            for (auto j = 0; j < 3; j++) {
                if (p_edge_attrs) p_edge_attrs->move(i * 3 + j, t_cnt * 3 + j);
            }
        }
        for (size_t& v_id : m_tri_connectivity[t_cnt].m_indices) v_id = map_v_ids[v_id];
        t_cnt++;
    }

    m_vertex_connectivity.set_live(v_cnt);
    m_tri_connectivity.set_live(t_cnt);

    // Re-establish spare capacity for the next round of operations.
    const size_t vcap = reserved_capacity(v_cnt);
    const size_t tcap = reserved_capacity(t_cnt);

    m_vertex_connectivity.resize(vcap);
    m_vertex_connectivity.shrink_to_fit();
    m_tri_connectivity.resize(tcap);
    m_tri_connectivity.shrink_to_fit();

    resize_mutex(vcap);

    // Resize user class attributes to the preallocated capacity, and clear the spare region the
    // compaction left behind: the slots past the live range still hold the records moved out of
    // them, and the next operations are handed those slots as fresh.
    if (p_vertex_attrs) {
        p_vertex_attrs->resize(vcap);
        p_vertex_attrs->reset_range(v_cnt, v_used);
    }
    if (p_edge_attrs) {
        p_edge_attrs->resize(tcap * 3);
        p_edge_attrs->reset_range(t_cnt * 3, t_used * 3);
    }
    if (p_face_attrs) {
        p_face_attrs->resize(tcap);
        p_face_attrs->reset_range(t_cnt, t_used);
    }
    m_attr_tail_clean = true;

    // assert(check_edge_manifold());
    assert(check_mesh_connectivity_validity());

    if (m_curve_history) m_curve_history->renumber(map_v_ids);
    if (m_history) {
        m_history->append({history::EditKind::consolidate, {}, {}, {}});
        std::vector<Eigen::Vector3d> positions(v_cnt);
        for (size_t v = 0; v < size_t(v_cnt); ++v) positions[v] = m_history_position(v);
        m_history->rebase(std::move(positions));
    }
}

std::shared_ptr<history::Recorder> TriMesh::start_history(
    std::function<Eigen::Vector3d(size_t)> position)
{
    history::SurfaceHistory h;
    const size_t nv = vert_capacity();
    const size_t nf = tri_capacity();
    h.vertices.assign(nv, Eigen::Vector3d::Zero());
    h.vertex_alive.assign(nv, 0);
    for (size_t v = 0; v < nv; ++v) {
        if (m_vertex_connectivity[v].m_is_removed) continue;
        h.vertex_alive[v] = 1;
        h.vertices[v] = position(v);
    }
    h.faces.assign(nf, {{0, 0, 0}});
    h.face_alive.assign(nf, 0);
    for (size_t f = 0; f < nf; ++f) {
        // A removed slot keeps whatever it last held; the snapshot does not carry that.
        if (m_tri_connectivity[f].m_is_removed) continue;
        const auto& t = m_tri_connectivity[f].m_indices;
        h.faces[f] = {{t[0], t[1], t[2]}};
        h.face_alive[f] = 1;
    }
    m_history = std::make_shared<history::Recorder>(std::move(h));
    m_history_position = std::move(position);
    return m_history;
}

void TriMesh::stop_history()
{
    m_history.reset();
    m_history_position = nullptr;
}

std::shared_ptr<history::TrackedCurveRecorder> TriMesh::start_curve_history(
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

void TriMesh::history_record_moves(const std::vector<size_t>& vids)
{
    if (!m_curve_history) return;
    history::TrackedCurveRecorder::Change c;
    c.kind = history::EditKind::move_vertices;
    c.written = vids;
    m_curve_history->commit(std::move(c));
}

void TriMesh::stop_curve_history()
{
    m_curve_history.reset();
}

size_t TriMesh::resync_curve_history(const std::vector<std::array<size_t, 2>>& edges)
{
    return m_curve_history ? m_curve_history->resync(edges) : 0;
}

std::vector<std::array<size_t, 2>> TriMesh::tracked_edges_around(
    const std::vector<size_t>& vs) const
{
    std::vector<std::array<size_t, 2>> out;
    for (const size_t v : vs) {
        if (v >= vert_capacity() || m_vertex_connectivity[v].m_is_removed) continue;
        for (const size_t f : m_vertex_connectivity[v].m_conn_tris) {
            const auto& t = m_tri_connectivity[f];
            const int j = t.find(v);
            for (const int k : {1, 2}) {
                // Local edge l is opposite corner l: the edge from v to corner (j + k) % 3 is
                // opposite the third corner.
                const int a = (j + k) % 3, l = 3 - j - a;
                if (!is_tracked_edge(Tuple(v, size_t(l), f, *this))) continue;
                out.push_back({{std::min(v, t[a]), std::max(v, t[a])}});
            }
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

std::vector<std::array<size_t, 2>> TriMesh::tracked_edges() const
{
    std::vector<size_t> vs;
    for (size_t v = 0; v < vert_capacity(); ++v) {
        if (!m_vertex_connectivity[v].m_is_removed) vs.push_back(v);
    }
    return tracked_edges_around(vs);
}

void TriMesh::curve_history_before(const std::vector<size_t>& vs)
{
    m_curve_history_before.local() = tracked_edges_around(vs);
}

void TriMesh::curve_history_commit(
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

void TriMesh::remove_tris_by_ids(const std::vector<size_t>& fids)
{
    // An edge's attributes live with its lowest triangle (Tuple::eid), which only the operations
    // maintain. Where that triangle goes and the other stays, the edge's attributes move to the
    // other's slot first, or the edge would read whatever that slot last held -- as
    // TetMesh::remove_tets_by_ids does for faces and edges.
    if (p_edge_attrs != nullptr) {
        std::vector<bool> removed(tri_capacity(), false);
        for (const size_t fid : fids) removed[fid] = true;
        for (const size_t fid : fids) {
            const auto& t = m_tri_connectivity[fid];
            for (int l = 0; l < 3; ++l) {
                // Local edge l is opposite corner l.
                const size_t a = t[(l + 1) % 3], b = t[(l + 2) % 3];
                const auto fan = set_intersection(
                    m_vertex_connectivity[a].m_conn_tris,
                    m_vertex_connectivity[b].m_conn_tris);
                if (fan.size() != 2 || fan.front() != fid || removed[fan.back()]) continue;
                const size_t other = fan.back();
                const size_t lo =
                    3 - m_tri_connectivity[other].find(a) - m_tri_connectivity[other].find(b);
                p_edge_attrs->move(3 * fid + l, 3 * other + lo);
            }
        }
    }
    for (const size_t fid : fids) {
        m_tri_connectivity[fid].m_is_removed = true;
        for (int j = 0; j < 3; j++) {
            vector_erase(m_vertex_connectivity[m_tri_connectivity[fid][j]].m_conn_tris, fid);
        }
    }
    for (auto& v : m_vertex_connectivity) {
        if (v.m_is_removed) continue;
        if (v.m_conn_tris.empty()) v.m_is_removed = true;
    }
    if (m_curve_history) m_curve_history->resync(tracked_edges());
}

void TriMesh::commit_history(history::Edit&& e)
{
    std::vector<size_t> written;
    if (p_vertex_attrs) p_vertex_attrs->append_recorded(written);
    std::sort(written.begin(), written.end());
    written.erase(std::unique(written.begin(), written.end()), written.end());
    for (const size_t v : written) {
        if (v >= vert_capacity() || m_vertex_connectivity[v].m_is_removed) continue;
        e.moves.push_back({v, m_history_position(v)});
    }
    m_history->append(std::move(e));
}


std::vector<size_t> TriMesh::get_one_ring_vids_for_vertex_duplicate(const size_t& vid) const
{
    std::vector<size_t> one_ring;
    get_one_ring_vids_for_vertex_duplicate(vid, one_ring);
    return one_ring;
}

void wmtk::TriMesh::get_one_ring_vids_for_vertex_duplicate(
    const size_t& vid,
    std::vector<size_t>& one_ring) const
{
    const auto& conn_tri = m_vertex_connectivity[vid].m_conn_tris;

    one_ring.clear();
    one_ring.reserve(conn_tri.size() * 4);
    for (size_t tri : conn_tri) {
        for (size_t j : m_tri_connectivity[tri].m_indices) {
            one_ring.push_back(j);
        }
    }
}

std::vector<size_t> TriMesh::get_incident_fids_for_edge(const Tuple& t) const
{
    return get_incident_fids_for_edge(t.vid(*this), t.switch_vertex(*this).vid(*this));
}

std::vector<size_t> TriMesh::get_incident_fids_for_edge(const size_t vid0, const size_t vid1) const
{
    const auto& v0 = get_one_ring_fids_for_vertex(vid0);
    const auto& v1 = get_one_ring_fids_for_vertex(vid1);
    return set_intersection(v0, v1);
}

std::vector<TriMesh::Tuple> TriMesh::get_one_ring_tris_for_vertex(const TriMesh::Tuple& t) const
{
    std::vector<TriMesh::Tuple> one_ring;
    size_t vid = t.vid(*this);
    auto& conn_tri = m_vertex_connectivity[vid].m_conn_tris;
    one_ring.reserve(conn_tri.size());
    for (size_t tri : conn_tri) {
        int j = m_tri_connectivity[tri].find(vid);
        one_ring.emplace_back(vid, (j + 2) % 3, tri, *this);
        assert(one_ring[one_ring.size() - 1].is_valid(*this));
    }

    return one_ring;
}

const std::vector<size_t>& TriMesh::get_one_ring_fids_for_vertex(const Tuple& t) const
{
    return get_one_ring_fids_for_vertex(t.vid(*this));
}

const std::vector<size_t>& TriMesh::get_one_ring_fids_for_vertex(const size_t vid) const
{
    return m_vertex_connectivity[vid].m_conn_tris;
}

std::vector<wmtk::TriMesh::Tuple> TriMesh::get_one_ring_edges_for_vertex(
    const wmtk::TriMesh::Tuple& t) const
{
    size_t vid = t.vid(*this);
    const auto one_ring_tris = get_one_ring_tris_for_vertex(t);
    // On a manifold interior vertex the ring has exactly as many edges as triangles; a
    // boundary vertex has one more. Reserving the upper bound costs nothing and removes
    // the reallocation chain that a high-valence vertex used to pay for twice.
    std::vector<Tuple> one_ring_edges;
    std::vector<size_t> one_ring_vertices;
    one_ring_edges.reserve(one_ring_tris.size() + 1);
    one_ring_vertices.reserve(one_ring_tris.size() + 1);
    for (Tuple tri : one_ring_tris) {
        // find the vertex
        while (tri.vid(*this) != vid) {
            tri = tri.switch_vertex(*this).switch_edge(*this);
        }

        // push first edge if not there
        if (!vector_contains(one_ring_vertices, tri.switch_vertex(*this).vid(*this))) {
            one_ring_vertices.push_back(tri.switch_vertex(*this).vid(*this));
            one_ring_edges.push_back(tri.switch_vertex(*this));
        }

        // push second edge if not there
        tri = tri.switch_edge(*this);
        if (!vector_contains(one_ring_vertices, tri.switch_vertex(*this).vid(*this))) {
            one_ring_vertices.push_back(tri.switch_vertex(*this).vid(*this));
            one_ring_edges.push_back(tri.switch_vertex(*this));
        }
    }

    assert(one_ring_vertices.size() == one_ring_edges.size());

    /**
     * The code below is a faster implementation but it did not give the exact same
     * result for QSLIM. Leaving it commented out for now.
     */

    // const size_t vid = t.vid(*this);
    //
    // std::map<size_t, Tuple> vid_tup;
    // for (const size_t fid : m_vertex_connectivity[vid].m_conn_tris) {
    //     const auto& vids = m_tri_connectivity[fid].m_indices;
    //     const int loc_v0 = m_tri_connectivity[fid].find(vid);
    //     assert(loc_v0 >= 0);
    //     const int loc_v1 = (loc_v0 + 1) % 3;
    //     const size_t v1 = vids[loc_v1];
    //     if (vid_tup.count(v1) == 0) {
    //         const int e1 = 3 - (loc_v0 + loc_v1);
    //         vid_tup[v1] = Tuple(v1, e1, fid, *this);
    //     }
    //
    //     const int loc_v2 = (loc_v0 + 2) % 3;
    //     const size_t v2 = vids[loc_v2];
    //     if (vid_tup.count(v2) == 0) {
    //         const int e2 = 3 - (loc_v0 + loc_v1);
    //         vid_tup[v2] = Tuple(v2, e2, fid, *this);
    //     }
    // }
    //
    // std::vector<Tuple> one_ring_edges;
    // one_ring_edges.reserve(vid_tup.size());
    // for (const auto& [v, edge_tuple] : vid_tup) {
    //     one_ring_edges.emplace_back(edge_tuple);
    // }

    return one_ring_edges;
}

std::vector<wmtk::TriMesh::Tuple> wmtk::TriMesh::get_one_ring_edges_for_vertex(
    const size_t vid) const
{
    const Tuple t = tuple_from_vertex(vid);
    return get_one_ring_edges_for_vertex(t);
}

std::array<wmtk::TriMesh::Tuple, 3> TriMesh::oriented_tri_vertices(
    const wmtk::TriMesh::Tuple& t) const
{
    std::array<TriMesh::Tuple, 3> incident_verts;
    size_t fid = t.fid(*this);
    const auto& indices = m_tri_connectivity[fid].m_indices;

    incident_verts[0] = Tuple(indices[0], 2, fid, *this);
    incident_verts[1] = Tuple(indices[1], 0, fid, *this);
    incident_verts[2] = Tuple(indices[2], 1, fid, *this);
    return incident_verts;
}

std::array<size_t, 3> TriMesh::oriented_tri_vids(const Tuple& t) const
{
    size_t fid = t.fid(*this);
    return oriented_tri_vids(fid);
}

std::array<size_t, 3> TriMesh::oriented_tri_vids(const size_t fid) const
{
    std::array<size_t, 3> incident_verts;
    const auto& indices = m_tri_connectivity[fid].m_indices;

    incident_verts[0] = indices[0];
    incident_verts[1] = indices[1];
    incident_verts[2] = indices[2];

    return incident_verts;
}

std::array<TriMesh::Tuple, 2> TriMesh::get_edge_vertices(const Tuple& t) const
{
    return std::array<TriMesh::Tuple, 2>{{t, t.switch_vertex(*this)}};
}

std::array<size_t, 2> TriMesh::get_edge_vids(const Tuple& t) const
{
    return std::array<size_t, 2>{{t.vid(*this), t.switch_vertex(*this).vid(*this)}};
}

std::tuple<TriMesh::Tuple, size_t> TriMesh::tuple_from_edge(const std::array<size_t, 2>& vids) const
{
    const auto found = try_tuple_from_edge(vids);
    // Most callers ask for an edge they know exists, and a miss is a bug worth catching. The
    // ones for which absence is a legitimate answer -- collapse_edge_after, asking for an edge
    // the collapse may have just removed -- call try_tuple_from_edge instead.
    assert(found.has_value());
    return found.value_or(std::make_tuple(Tuple(), std::numeric_limits<size_t>::max()));
}

std::optional<std::tuple<TriMesh::Tuple, size_t>> TriMesh::try_tuple_from_edge(
    const std::array<size_t, 2>& vids) const
{
    const std::vector<size_t>& fids = m_vertex_connectivity[vids[0]].m_conn_tris;

    // find face that contains both vertices
    size_t local_eid = std::numeric_limits<size_t>::max();
    size_t fid = std::numeric_limits<size_t>::max();
    for (const size_t f : fids) {
        const auto& f_vids = m_tri_connectivity[f].m_indices;

        int local_v0 = -1;
        int local_v1 = -1;
        for (size_t i = 0; i < f_vids.size(); ++i) {
            if (f_vids[i] == vids[0]) {
                local_v0 = (int)i;
            } else if (f_vids[i] == vids[1]) {
                local_v1 = (int)i;
            }
        }
        if (local_v1 == -1) {
            continue;
        }
        assert(local_v0 != -1);
        local_eid = 3 - (local_v0 + local_v1);
        fid = f;
        break;
    }
    if (local_eid == std::numeric_limits<size_t>::max()) {
        // No face carries both vertices. This used to fall through and build an eid out of two
        // SIZE_MAX sentinels -- 3 * fid + local_eid wraps to SIZE_MAX - 3, which is neither a
        // valid id nor the -1 the callers test for, so the miss was reported as a plausible
        // index and written to.
        return std::nullopt;
    }

    const Tuple edge(vids[0], local_eid, fid, *this);
    const size_t eid = 3 * fid + local_eid;
    return std::make_tuple(edge, eid);
}


void TriMesh::init(size_t n_vertices, const std::vector<std::array<size_t, 3>>& tris)
{
    // Preallocate spare capacity; only [0, live) is filled, the rest is headroom
    // that operations consume (and fail past). See reserved_capacity().
    const size_t vcap = reserved_capacity(n_vertices);
    const size_t tcap = reserved_capacity(tris.size());
    m_vertex_connectivity.resize(vcap);
    m_tri_connectivity.resize(tcap);
    size_t hash_cnt = 0;
    for (int i = 0; i < tris.size(); i++) {
        m_tri_connectivity[i].m_indices = tris[i];

        m_tri_connectivity[i].hash = hash_cnt;
        for (int j = 0; j < 3; j++) {
            m_vertex_connectivity[tris[i][j]].m_conn_tris.push_back(i);
        }
    }
    m_vertex_connectivity.set_live(n_vertices);
    m_tri_connectivity.set_live(tris.size());
    m_attr_tail_clean = false;

    resize_mutex(vcap);

    // Resize user class attributes to the preallocated capacity
    if (p_vertex_attrs) p_vertex_attrs->resize(vcap);
    if (p_edge_attrs) p_edge_attrs->resize(tcap * 3);
    if (p_face_attrs) p_face_attrs->resize(tcap);
}

void TriMesh::init_with_isolated_vertices(
    size_t n_vertices,
    const std::vector<std::array<size_t, 3>>& tris)
{
    // See the declaration. As TetMesh::init_with_isolated_vertices(): clear, then build. Each fan
    // is filled in increasing fid order, so it is sorted, as every fan is kept.
    const size_t vcap = reserved_capacity(n_vertices);
    const size_t tcap = reserved_capacity(tris.size());
    m_vertex_connectivity.clear();
    m_vertex_connectivity.resize(vcap);
    m_tri_connectivity.clear();
    m_tri_connectivity.resize(tcap);
    m_vertex_connectivity.set_live(n_vertices);
    m_tri_connectivity.set_live(tris.size());
    for (size_t i = 0; i < tris.size(); i++) {
        m_tri_connectivity[i].m_indices = tris[i];
        for (int j = 0; j < 3; j++) {
            assert(tris[i][j] < vert_capacity());
            m_vertex_connectivity[tris[i][j]].m_conn_tris.push_back(i);
        }
    }
    for (size_t i = 0; i < vert_capacity(); i++) {
        if (m_vertex_connectivity[i].m_conn_tris.empty()) {
            m_vertex_connectivity[i].m_is_removed = true;
        }
    }

    resize_mutex(vcap);

    // Resize user class attributes to the preallocated capacity, cleared first.
    if (p_vertex_attrs) {
        p_vertex_attrs->clear();
        p_vertex_attrs->resize(vcap);
    }
    if (p_edge_attrs) {
        p_edge_attrs->clear();
        p_edge_attrs->resize(tcap * 3);
    }
    if (p_face_attrs) {
        p_face_attrs->clear();
        p_face_attrs->resize(tcap);
    }
}

void wmtk::TriMesh::init(const MatrixXi& F)
{
    size_t n_vertices = F.maxCoeff() + 1;

    std::vector<std::array<size_t, 3>> tris;
    tris.resize(F.rows());

    for (int i = 0; i < F.rows(); ++i) {
        for (int j = 0; j < 3; ++j) {
            tris[i][j] = F(i, j);
        }
    }

    TriMesh::init(n_vertices, tris);
}

std::vector<TriMesh::Tuple> TriMesh::get_vertices() const
{
    const size_t n_vertices = vert_capacity();
    std::vector<Tuple> all_vertices_tuples;
    all_vertices_tuples.reserve(n_vertices);

    for (size_t i = 0; i < n_vertices; i++) {
        if (m_vertex_connectivity[i].m_is_removed) continue;

        const std::vector<size_t>& v_conn_fids = m_vertex_connectivity[i].m_conn_tris;
        size_t fid = *min_element(v_conn_fids.begin(), v_conn_fids.end());

        // get the 3 vid
        const std::array<size_t, 3>& f_conn_verts = m_tri_connectivity[fid].m_indices;
        assert(i == f_conn_verts[0] || i == f_conn_verts[1] || i == f_conn_verts[2]);

        // The local edge opposite the vertex's own local index, i.e. (lvid + 2) % 3. The
        // second test used to be a plain `if`, so its `else` ran whenever the vertex was
        // not local index 1 -- overwriting the lvid == 0 case with 1 and leaving that
        // branch dead. Both edges do contain the vertex, so the tuple stayed valid and
        // nothing caught it; it was simply not the edge this is documented to return.
        size_t eid = -1;
        if (i == f_conn_verts[0]) {
            eid = 2;
        } else if (i == f_conn_verts[1]) {
            eid = 0;
        } else {
            eid = 1;
        }

        Tuple v_tuple = Tuple(i, eid, fid, *this);
        assert(v_tuple.is_valid(*this));
        all_vertices_tuples.push_back(v_tuple);
    }
    return all_vertices_tuples;
}

std::vector<TriMesh::Tuple> TriMesh::get_faces() const
{
    std::vector<Tuple> all_faces_tuples;
    all_faces_tuples.reserve(tri_capacity());
    for (size_t i = 0; i < tri_capacity(); i++) {
        if (m_tri_connectivity[i].m_is_removed) continue;
        // get the 3 vid
        const std::array<size_t, 3>& f_conn_verts = m_tri_connectivity[i].m_indices;
        size_t vid = f_conn_verts[0];
        Tuple f_tuple = Tuple(vid, 2, i, *this);
        assert(f_tuple.is_valid(*this));
        all_faces_tuples.push_back(f_tuple);
    }
    return all_faces_tuples;
}

std::vector<TriMesh::Tuple> TriMesh::get_edges() const
{
    std::vector<TriMesh::Tuple> all_edges_tuples;
    all_edges_tuples.reserve(tri_capacity() * 3);
    for (int fid = 0; fid < tri_capacity(); fid++) {
        if (m_tri_connectivity[fid].m_is_removed) {
            continue;
        }
        for (int j = 0; j < 3; j++) {
            const size_t loc_eid = (j + 2) % 3;
            const size_t vid = m_tri_connectivity[fid].m_indices[j];
            const Tuple tup(vid, loc_eid, fid, *this);
            if (tup.eid(*this) == 3 * fid + loc_eid) {
                all_edges_tuples.emplace_back(tup);
            }
        }
    }

    return all_edges_tuples;
}

TriMesh::Tuple TriMesh::tuple_from_edge(size_t vid1, size_t vid2, size_t fid) const
{
    auto a = m_tri_connectivity[fid].find(vid1);
    auto b = m_tri_connectivity[fid].find(vid2);
    assert(a != -1 && b != -1);
    // 0,1 - >2, 1,2-> 0, 0,2->1
    return Tuple(vid1, 3 - (a + b), fid, *this);
}

TriMesh::Tuple wmtk::TriMesh::tuple_from_vids(size_t vid0, size_t vid1, size_t vid2) const
{
    const auto& vf0 = m_vertex_connectivity[vid0];
    const auto& vf1 = m_vertex_connectivity[vid1];
    const auto& vf2 = m_vertex_connectivity[vid2];

    // Three-way intersection in one pass over the smallest fan. The old form built the
    // pairwise intersection into a heap vector and then intersected that with the third
    // fan, allocating twice to find a single face; the fans are sorted, so a membership
    // test against the other two is enough.
    const std::vector<size_t>* fans[3] = {&vf0.m_conn_tris, &vf1.m_conn_tris, &vf2.m_conn_tris};
    const std::vector<size_t>* smallest = fans[0];
    for (int i = 1; i < 3; ++i) {
        if (fans[i]->size() < smallest->size()) {
            smallest = fans[i];
        }
    }
    const auto in_fan = [](const std::vector<size_t>& fan, const size_t f) {
        return std::binary_search(fan.begin(), fan.end(), f);
    };

    size_t fid = std::numeric_limits<size_t>::max();
    size_t n_found = 0;
    for (const size_t f : *smallest) {
        if (in_fan(vf0.m_conn_tris, f) && in_fan(vf1.m_conn_tris, f) &&
            in_fan(vf2.m_conn_tris, f)) {
            fid = f;
            ++n_found;
        }
    }

    if (n_found != 1) {
        log_and_throw_error("Cannot find face with vids ({},{},{})", vid0, vid1, vid2);
    }

    const auto& tc = m_tri_connectivity[fid].m_indices;
    size_t local_vid = -1;
    for (int i = 0; i < 3; ++i) {
        if (tc[i] == vid0) {
            local_vid = i;
            break;
        }
    }
    assert(local_vid != -1);

    const size_t local_vid_next = (local_vid + 1) % 3;
    const size_t local_vid_prev = (local_vid + 2) % 3;
    if (tc[local_vid_next] == vid1) {
        return Tuple(vid0, local_vid_prev, fid, *this);
    } else {
        assert(tc[local_vid_prev] == vid1);
        return Tuple(vid0, local_vid_next, fid, *this);
    }

    Tuple t;


    return Tuple();
}

simplex::Vertex wmtk::TriMesh::simplex_from_vertex(const Tuple& t) const
{
    return simplex::Vertex(t.vid(*this));
}

simplex::Edge wmtk::TriMesh::simplex_from_edge(const Tuple& t) const
{
    return simplex::Edge(t.vid(*this), t.switch_vertex(*this).vid(*this));
}

simplex::Face wmtk::TriMesh::simplex_from_face(const Tuple& t) const
{
    return simplex_from_face(t.fid(*this));
}

simplex::Face wmtk::TriMesh::simplex_from_face(const size_t fid) const
{
    const auto vs = oriented_tri_vids(fid);
    return simplex::Face(vs[0], vs[1], vs[2]);
}

TriMesh::Tuple wmtk::TriMesh::tuple_from_simplex(const simplex::Face& s) const
{
    const auto& v = s.vertices();
    return tuple_from_vids(v[0], v[1], v[2]);
}

simplex::SimplexCollection wmtk::TriMesh::simplex_incident_triangles(const simplex::Vertex& v) const
{
    const auto fids = m_vertex_connectivity[v.vertices()[0]].m_conn_tris;
    simplex::SimplexCollection sc;

    for (const size_t fid : fids) {
        const auto vids = oriented_tri_vids(fid);
        sc.add(simplex::Face(vids[0], vids[1], vids[2]));
    }
    sc.sort_and_clean();
    return sc;
}

simplex::SimplexCollection wmtk::TriMesh::simplex_incident_triangles(const simplex::Edge& e) const
{
    const simplex::Vertex loc_v0(e.vertices()[0]);
    const simplex::Vertex v1(e.vertices()[1]);

    const auto sc0 = simplex_incident_triangles(loc_v0);
    const auto sc1 = simplex_incident_triangles(v1);

    return simplex::SimplexCollection::get_intersection(sc0, sc1);
}

simplex::SimplexCollection wmtk::TriMesh::simplex_link_vertices(const simplex::Vertex& v) const
{
    const auto tris = simplex_incident_triangles(v);
    simplex::SimplexCollection sc;
    sc.reserve_vertices(tris.faces().size() * 2);
    for (const simplex::Face& f : tris.faces()) {
        for (const size_t vid : f.vertices()) {
            if (vid != v.vertices()[0]) {
                sc.add(simplex::Vertex(vid));
            }
        }
    }
    sc.sort_and_clean();

    return sc;
}

simplex::SimplexCollection wmtk::TriMesh::simplex_link_vertices(const simplex::Edge& e) const
{
    const auto tris = simplex_incident_triangles(e);
    simplex::SimplexCollection sc;
    sc.reserve_vertices(tris.faces().size());
    for (const simplex::Face& f : tris.faces()) {
        sc.add(f.opposite_vertex(e));
    }
    sc.sort_and_clean();

    return sc;
}

simplex::SimplexCollection wmtk::TriMesh::simplex_link_edges(const simplex::Vertex& v) const
{
    const auto tris = simplex_incident_triangles(v);
    simplex::SimplexCollection sc;
    sc.reserve_edges(tris.faces().size());
    for (const simplex::Face& f : tris.faces()) {
        sc.add(f.opposite_edge(v));
    }
    sc.sort_and_clean();

    return sc;
}

// Atomically reserve `n` contiguous fresh triangle slots from the preallocated
// storage. Returns the first index, or -1 if that would exceed the preallocated
// capacity (the caller must abort the operation). See TetMesh::request_tet_slots.
size_t TriMesh::request_tri_slots(size_t n)
{
    return m_tri_connectivity.request(n);
}

size_t TriMesh::cell_slot_bound(const Tuple& t) const
{
    const auto& tri = m_tri_connectivity[t.fid(*this)];
    size_t n = 0;
    for (int j = 0; j < 3; ++j) {
        n += m_vertex_connectivity[tri[j]].m_conn_tris.size();
    }
    return n;
}

void TriMesh::reserve_free_slots(size_t cells, size_t verts)
{
    bool grown = false;
    if (m_tri_connectivity.capacity() - m_tri_connectivity.live() < cells) {
        const size_t cap = m_tri_connectivity.capacity();
        const size_t newcap = std::max(m_tri_connectivity.live() + cells, cap + cap / 2);
        m_tri_connectivity.resize(newcap);
        if (p_face_attrs) p_face_attrs->resize(newcap);
        if (p_edge_attrs) p_edge_attrs->resize(3 * newcap);
        grown = true;
    }
    if (m_vertex_connectivity.capacity() - m_vertex_connectivity.live() < verts) {
        const size_t cap = m_vertex_connectivity.capacity();
        const size_t newcap = std::max(m_vertex_connectivity.live() + verts, cap + cap / 2);
        m_vertex_connectivity.resize(newcap);
        resize_mutex(newcap);
        if (p_vertex_attrs) p_vertex_attrs->resize(newcap);
        grown = true;
    }
    if (grown) on_slot_storage_grown();
}

size_t TriMesh::request_vert_slots(size_t n)
{
    return m_vertex_connectivity.request(n);
}

size_t TriMesh::get_next_empty_slot_t()
{
    return request_tri_slots(1);
}

size_t TriMesh::get_next_empty_slot_v()
{
    return request_vert_slots(1);
}

bool TriMesh::swap_edge_before(const Tuple& t)
{
    const auto opps = t.switch_faces(*this);
    if (opps.size() != 1) {
        return false;
    }

    const size_t v3 = ((t.switch_edge(*this)).switch_vertex(*this)).vid(*this);
    const size_t v4 = opps[0].switch_edge(*this).switch_vertex(*this).vid(*this);
    if (!set_intersection(
             m_vertex_connectivity[v4].m_conn_tris,
             m_vertex_connectivity[v3].m_conn_tris)
             .empty())
        return false;
    return true;
}


// link check, prerequisite for edge collapse
bool wmtk::TriMesh::check_link_condition(const Tuple& edge) const
{
    assert(edge.is_valid(*this));
    size_t vid1 = edge.vid(*this);
    size_t vid2 = switch_vertex(edge).vid(*this);
    const auto vid1_ring = get_one_ring_edges_for_vertex(edge);
    const auto vid2_ring = get_one_ring_edges_for_vertex(switch_vertex(edge));


    size_t dummy = std::numeric_limits<size_t>::max();

    std::vector<size_t> lk_vid1; // link vertices of vid1
    std::vector<size_t> lk_vid2; // link vertices of vid2

    std::vector<std::pair<size_t, size_t>> lk_e_vid1; // link edges of vid1
    std::vector<std::pair<size_t, size_t>> lk_e_vid2; // link edges of vid2

    for (const Tuple& e_vid : vid1_ring) {
        // switch_faces(...).empty() asks whether the edge has exactly one face, which
        // is_boundary_edge now answers with a single array comparison instead of building
        // two vectors. This runs once per one-ring edge of both endpoints, on every
        // collapse attempt.
        if (is_boundary_edge(e_vid)) {
            lk_vid1.push_back(dummy);
            lk_e_vid1.emplace_back(e_vid.vid(*this), dummy);
        }
        lk_vid1.push_back(e_vid.vid(*this));
    }
    // collect link edges
    std::vector<Tuple> vid1_tris = get_one_ring_tris_for_vertex(edge);
    for (const Tuple& v1_tri_t : vid1_tris) {
        auto indices = m_tri_connectivity[v1_tri_t.fid(*this)].m_indices;
        auto l = m_tri_connectivity[v1_tri_t.fid(*this)].find(vid1);
        assert(l != -1);
        auto i0 = indices[(l + 1) % 3], i1 = indices[(l + 2) % 3];
        lk_e_vid1.emplace_back(std::min(i0, i1), std::max(i0, i1));
    }
    vector_unique(lk_vid1);

    for (const Tuple& e_vid : vid2_ring) {
        if (is_boundary_edge(e_vid)) {
            lk_vid2.push_back(dummy);
            lk_e_vid2.emplace_back(e_vid.vid(*this), dummy);
        }
        lk_vid2.push_back(e_vid.vid(*this));
    }
    // collect link edges
    std::vector<Tuple> vid2_tris = get_one_ring_tris_for_vertex(switch_vertex(edge));
    for (const Tuple& v2_tri_t : vid2_tris) {
        auto indices = m_tri_connectivity[v2_tri_t.fid(*this)].m_indices;
        auto l = m_tri_connectivity[v2_tri_t.fid(*this)].find(vid2);
        assert(l != -1);
        auto i0 = indices[(l + 1) % 3], i1 = indices[(l + 2) % 3];
        lk_e_vid2.emplace_back(std::min(i0, i1), std::max(i0, i1));
    }
    vector_unique(lk_vid2);


    auto lk_vid12 = set_intersection(lk_vid1, lk_vid2);
    std::vector<size_t> lk_edge;
    lk_edge.push_back((edge.switch_edge(*this)).switch_vertex(*this).vid(*this));
    if (is_boundary_edge(edge)) {
        lk_edge.push_back(dummy);
    } else {
        for (const Tuple& opp : edge.switch_faces(*this)) {
            lk_edge.push_back(opp.switch_edge(*this).switch_vertex(*this).vid(*this));
        }
    }
    vector_sort(lk_edge);
    bool v_link =
        (lk_vid12.size() == lk_edge.size() &&
         std::equal(lk_vid12.begin(), lk_vid12.end(), lk_edge.begin()));

    // check edge link condition
    // in 2d edge link for an edge is always empty

    if (!v_link) {
        return false;
    }

    // bool e_link = true;
    std::vector<std::pair<size_t, size_t>> res;
    std::sort(lk_e_vid1.begin(), lk_e_vid1.end());
    std::sort(lk_e_vid2.begin(), lk_e_vid2.end());
    std::set_intersection(
        lk_e_vid1.begin(),
        lk_e_vid1.end(),
        lk_e_vid2.begin(),
        lk_e_vid2.end(),
        std::back_inserter(res));
    if (res.size() > 0) {
        return false;
    }

    return true;
}

int TriMesh::release_vertex_mutex_to(size_t mark)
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

int TriMesh::release_vertex_mutex_in_stack()
{
    return release_vertex_mutex_to(0);
}

bool TriMesh::lock_vertex_ball(
    const size_t* seeds,
    size_t n_seeds,
    int threadid,
    int n,
    size_t mark)
{
    auto& stack = mutex_release_stack.local();
    auto& scr = m_ring_lock_scratch.local();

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
            // Safe to read: `v` is held by this thread.
            get_one_ring_vids_for_vertex_duplicate(v, scr.one_ring);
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

bool TriMesh::try_set_vertex_mutex_n_ring(size_t vid, int threadid, int n)
{
    return lock_vertex_ball(&vid, 1, threadid, n, mutex_release_stack.local().size());
}

bool TriMesh::try_set_vertex_mutex_n_ring(const Tuple& v, int threadid, int n)
{
    return try_set_vertex_mutex_n_ring(v.vid(*this), threadid, n);
}

bool TriMesh::try_set_edge_mutex_n_ring(const Tuple& e, int threadid, int n)
{
    const size_t mark = mutex_release_stack.local().size();

    // The second endpoint is read off the incident face, so claim the first one and re-check
    // the edge before trusting that read.
    const size_t v1 = e.vid(*this);
    if (!try_set_vertex_mutex_n_ring(v1, threadid, 0) || !e.is_valid(*this)) {
        release_vertex_mutex_to(mark);
        return false;
    }

    const size_t seeds[2] = {v1, switch_vertex(e).vid(*this)};
    return lock_vertex_ball(seeds, 2, threadid, n, mark);
}

// Not balls: these skip expanding through a vertex the thread already owns, so they claim
// materially less than their names suggest. That is deliberate and load-bearing -- see the
// "Ring lockers -- NOT balls" note on their declarations in TriMesh.h, which carries the
// reasoning and the measurement. lock_vertex_ball above is the honest version, for callers
// that ask for a radius explicitly.

bool TriMesh::try_set_vertex_mutex_two_ring(const Tuple& v, int threadid)
{
    for (const Tuple& v_one_ring : get_one_ring_edges_for_vertex(v)) {
        if (m_vertex_mutex[v_one_ring.vid(*this)].get_owner() == threadid) {
            continue;
        }
        if (try_set_vertex_mutex(v_one_ring, threadid)) {
            mutex_release_stack.local().push_back(v_one_ring.vid(*this));
            for (const Tuple& v_two_ring : get_one_ring_edges_for_vertex(v_one_ring)) {
                if (m_vertex_mutex[v_two_ring.vid(*this)].get_owner() == threadid) {
                    continue;
                }
                if (try_set_vertex_mutex(v_two_ring, threadid)) {
                    mutex_release_stack.local().push_back(v_two_ring.vid(*this));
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

bool TriMesh::try_set_edge_mutex_two_ring(const Tuple& e, int threadid)
{
    Tuple v1 = e;
    bool release_flag = false;

    // try v1
    if (m_vertex_mutex[v1.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v1, threadid)) {
            mutex_release_stack.local().push_back(v1.vid(*this));
        } else {
            release_flag = true;
        }
    }

    // Only once v1 is ours, as in TetMesh: while another thread holds it, that thread may be
    // rewriting e's triangle, and is_valid()'s debug checks would read it mid-change.
    if (!release_flag && !v1.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v2
    Tuple v2 = switch_vertex(e);
    if (m_vertex_mutex[v2.vid(*this)].get_owner() != threadid) {
        if (try_set_vertex_mutex(v2, threadid)) {
            mutex_release_stack.local().push_back(v2.vid(*this));
        } else {
            release_flag = true;
        }
    }
    if (!release_flag && !v2.is_valid(*this)) {
        release_flag = true;
    }
    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v1 two ring
    release_flag = !try_set_vertex_mutex_two_ring(v1, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    // try v2 two ring
    release_flag = !try_set_vertex_mutex_two_ring(v2, threadid);

    if (release_flag) {
        release_vertex_mutex_in_stack();
        return false;
    }

    return true;
}

bool wmtk::TriMesh::try_set_vertex_mutex_one_ring(const Tuple& v, int threadid)
{
    auto& stack = mutex_release_stack.local();
    auto vid = v.vid(*this);
    // Claiming the seed and claiming its ring are separate steps. They used to be nested, so a
    // caller that already held the seed got `true` back having claimed NOTHING -- the whole
    // ring skipped, reported as success. Unreachable through the executor, which always calls
    // this with an empty release stack, but it is a trap for anything that composes lock
    // acquisitions, and the fix is inert until something does.
    if (m_vertex_mutex[vid].get_owner() != threadid) {
        if (!try_set_vertex_mutex(v, threadid)) {
            release_vertex_mutex_in_stack();
            return false;
        }
        stack.push_back(vid);
    }
    for (auto v_one_ring : get_one_ring_vids_for_vertex_duplicate(vid)) {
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

bool TriMesh::try_set_face_mutex_one_ring(const Tuple& f, int threadid)
{
    const auto verts = oriented_tri_vertices(f);
    for (const Tuple& v : verts) {
        if (m_vertex_mutex[v.vid(*this)].get_owner() != threadid) {
            release_vertex_mutex_in_stack();
            return false;
        }
        if (try_set_vertex_mutex(v, threadid)) {
            mutex_release_stack.local().push_back(v.vid(*this));
        } else {
            release_vertex_mutex_in_stack();
            return false;
        }
        if (!v.is_valid(*this)) {
            release_vertex_mutex_in_stack();
            return false;
        }
    }

    for (const Tuple& v : verts) {
        if (!try_set_vertex_mutex_one_ring(v, threadid)) {
            release_vertex_mutex_in_stack();
            return false;
        }
    }

    return true;
}

void wmtk::TriMesh::for_each_edge(const std::function<void(const TriMesh::Tuple&)>& func)
{
    threading::parallel_for(
        threading::range(0, tri_capacity()),
        [&](const threading::range& r) {
            for (size_t i = r.begin(); i < r.end(); i++) {
                if (!tuple_from_tri(i).is_valid(*this)) {
                    continue;
                }
                for (int j = 0; j < 3; j++) {
                    auto tup = tuple_from_edge(i, j);
                    if (tup.eid(*this) == 3 * i + j) {
                        func(tup);
                    }
                }
            }
        },
        NUM_THREADS);
}

void wmtk::TriMesh::for_each_vertex(const std::function<void(const TriMesh::Tuple&)>& func)
{
    threading::parallel_for(
        threading::range(0, vert_capacity()),
        [&](const threading::range& r) {
            for (size_t i = r.begin(); i < r.end(); i++) {
                auto tup = tuple_from_vertex(i);
                if (!tup.is_valid(*this)) {
                    continue;
                }
                func(tup);
            }
        },
        NUM_THREADS);
}

void wmtk::TriMesh::for_each_face(const std::function<void(const TriMesh::Tuple&)>& func)
{
    threading::parallel_for(
        threading::range(0, tri_capacity()),
        [&](const threading::range& r) {
            for (size_t i = r.begin(); i < r.end(); i++) {
                auto tup = tuple_from_tri(i);
                if (!tup.is_valid(*this)) {
                    continue;
                }
                func(tup);
            }
        },
        NUM_THREADS);
}


simplex::SimplexCollection TriMesh::get_surface_edges_for_vertex(const size_t vid) const
{
    using namespace simplex;

    SimplexCollection sc;

    if (!vertex_is_on_surface(vid)) {
        // no face can be on the surface if the vertex is not on the surface
        return sc;
    }

    const auto edges = get_one_ring_edges_for_vertex(vid);
    for (const Tuple& t : edges) {
        const simplex::Edge e(vid, t.vid(*this));
        if (get_order_of_edge(e.vertices()) == 1) {
            sc.add(e);
        }
    }

    sc.sort_and_clean();

    return sc;
}

size_t TriMesh::get_order_of_edge(const std::array<size_t, 2>& vids) const
{
    return edge_is_on_surface(vids) ? 1 : 0;
}

size_t TriMesh::get_order_of_vertex(const size_t vid) const
{
    const auto edges = get_one_ring_edges_for_vertex(vid);
    size_t surface_count = 0;
    for (const Tuple& t : edges) {
        if (get_order_of_edge({{vid, t.vid(*this)}}) > 0) {
            ++surface_count;
        }
    }
    if (surface_count == 0) {
        // vertex is not on the surface
        return 0;
    }
    if (surface_count == 2) {
        // vertex is on the surface
        return 1;
    }
    // vertex is on the surface boundary or non-manifold
    return 2;
}

bool TriMesh::substructure_link_condition(const Tuple& e_tuple) const
{
    const size_t u_id = e_tuple.vid(*this);
    const size_t v_id = e_tuple.switch_vertex(*this).vid(*this);

    using namespace simplex;

    const size_t edge_order = get_order_of_edge({{u_id, v_id}});
    const size_t u_order = substructure_order_of_vertex(u_id);
    const size_t v_order = substructure_order_of_vertex(v_id);

    // If the edge is lower order than both vertices, we know for sure that this edge must not
    // be collapsed. Example: edge in space (order 0) connecting two surfaces (order 1).
    // This check also covers the case that both vertices are order 3
    if (edge_order < u_order && edge_order < v_order) {
        return false;
    }

    const auto u_locs = get_one_ring_fids_for_vertex(u_id);
    const auto v_locs = get_one_ring_fids_for_vertex(v_id);
    const auto e_locs = set_intersection(u_locs, v_locs);

    SimplexCollection link_u_0;
    SimplexCollection link_u_1;
    SimplexCollection link_v_0;
    SimplexCollection link_v_1;
    SimplexCollection link_e_0;
    SimplexCollection link_e_1;

    constexpr size_t w_id = -1; // dummy vertex
    const Vertex w(w_id);

    const SimplexCollection u_surface_edges = get_surface_edges_for_vertex(u_id);
    const SimplexCollection v_surface_edges = get_surface_edges_for_vertex(v_id);

    // vertex u links
    {
        const Vertex u(u_id);
        link_u_0.reserve_edges(u_locs.size());
        link_u_0.reserve_vertices(u_locs.size() * 2);
        for (const size_t fid : u_locs) {
            const Face f = simplex_from_face(fid);
            const Edge e = f.opposite_edge(u);
            link_u_0.add_with_faces(e);
        }

        link_u_1.reserve_edges(u_surface_edges.faces().size());
        link_u_1.reserve_vertices(u_surface_edges.faces().size() * 2);

        for (const Edge& e : u_surface_edges.edges()) {
            const Face fw(e, w_id);
            const Edge ew = fw.opposite_edge(u);
            link_u_0.add_with_faces(ew);

            const Vertex e_opp = e.opposite_vertex(u);
            link_u_1.add(e_opp);
        }
        link_u_0.sort_and_clean();
        link_u_1.sort_and_clean();
    }
    // vertex v links
    {
        const Vertex v(v_id);
        link_v_0.reserve_edges(v_locs.size());
        link_v_0.reserve_vertices(v_locs.size() * 2);
        for (const size_t fid : v_locs) {
            const Face f = simplex_from_face(fid);
            const Edge e = f.opposite_edge(v);
            link_v_0.add_with_faces(e);
        }

        link_v_1.reserve_edges(v_surface_edges.faces().size());
        link_v_1.reserve_vertices(v_surface_edges.faces().size() * 2);

        for (const Edge& e : v_surface_edges.edges()) {
            const Face fw(e, w_id);
            const Edge ew = fw.opposite_edge(v);
            link_v_0.add_with_faces(ew);

            const Vertex e_opp = e.opposite_vertex(v);
            link_v_1.add(e_opp);
        }
        link_v_0.sort_and_clean();
        link_v_1.sort_and_clean();
    }
    // edge links
    {
        const Edge e(u_id, v_id);
        link_e_0.reserve_edges(e_locs.size());
        link_e_0.reserve_vertices(e_locs.size() * 2);
        for (const size_t fid : e_locs) {
            const Face face = simplex_from_face(fid);
            const Vertex v_opp = face.opposite_vertex(e);
            link_e_0.add(v_opp);
        }

        if (edge_order > 0) {
            link_e_0.add(w);
        }
        link_e_0.sort_and_clean();
    }

    const auto link_uv_0 = SimplexCollection::get_intersection(link_u_0, link_v_0);
    if (link_uv_0 != link_e_0) {
        return false;
    }
    const auto link_uv_1 = SimplexCollection::get_intersection(link_u_1, link_v_1);
    if (!link_uv_1.empty()) {
        return false;
    }

    return true;
}