#pragma once

#include "History.hpp"

#include <wmtk/utils/Rational.hpp>

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace wmtk::history {

/// A position in exact rationals: an application's vertex not rounded to doubles yet.
using ExactPoint = std::array<wmtk::Rational, 3>;

/// The tet operations a volume history records.
enum class VolumeOp : uint8_t {
    collapse = 0,
    swap_32 = 1,
    swap_44 = 2,
    swap_56 = 3,
    swap_23 = 4,
    smooth = 5,
};

/**
 * @brief One operation that changed the tracked surface of a tet mesh, as the tets around it saw
 * it: the tets before and after, their regions, and where their vertices were.
 *
 * Vertices are local to the edit, numbered from 0: a volume map follows points in space, so no
 * vertex identity is needed from one edit to the next. The edit links to the surface history by
 * the range of its edits the operation made, and by the surface vertex of each local vertex, so
 * the tracked faces among the tets, and the surface map's local map of the operation, can be
 * found there.
 */
struct VolumeEdit
{
    VolumeOp op = VolumeOp::collapse;
    /// The surface history's edits the operation made: [first_edit, first_edit + n_edits).
    uint64_t first_edit = 0;
    uint64_t n_edits = 0;
    /// Per local vertex: the vertex it is, an id that lasts the whole history (what a file
    /// writes a position against once, while it does not change); its position before the
    /// operation, and its vertex on the tracked surface before and after it (kNoVertex: off it).
    std::vector<uint64_t> vertices;
    std::vector<Eigen::Vector3d> positions;
    /// The low parts of `positions` (VertexMove::lo): a position is positions[v] +
    /// positions_lo[v] in double-double, the exact position of a vertex not rounded yet to 106
    /// bits. Empty when all zero. Loading sets them from `exact` (rounded to 106 bits); an edit
    /// put together in memory may give low parts alone, which then count as exact positions.
    std::vector<Eigen::Vector3d> positions_lo;
    std::vector<uint64_t> surface_before, surface_after;
    /// The vertices the operation moved, and where to; with the low parts of where to in
    /// moved_lo (empty when all zero).
    std::vector<std::pair<uint32_t, Eigen::Vector3d>> moved;
    std::vector<Eigen::Vector3d> moved_lo;
    /// The tets around the operation before it, positively oriented, and the region of each
    /// (an index into VolumeHistory::regions).
    std::vector<std::array<uint32_t, 4>> tets;
    std::vector<uint32_t> regions;
    /// After it: those tets but `removed` (indices into `tets`), and `added`.
    std::vector<uint32_t> removed;
    std::vector<std::array<uint32_t, 4>> added;
    std::vector<uint32_t> added_regions;
    /// collapse: {removed, kept}; smooth: {the vertex}; swaps: none.
    std::vector<uint32_t> op_vertices;

    /// The tets after the operation, with their regions.
    std::vector<std::array<uint32_t, 4>> tets_after(
        std::vector<uint32_t>* regions_after = nullptr) const;
    /// The positions after the operation, and their low parts (all zero if none).
    std::vector<Eigen::Vector3d> positions_after() const;
    std::vector<Eigen::Vector3d> positions_after_lo() const;
    /// The low part of local vertex v's position before (zero if none).
    Eigen::Vector3d low(size_t v) const
    {
        return v < positions_lo.size() ? positions_lo[v] : Eigen::Vector3d(Eigen::Vector3d::Zero());
    }

    /// Exact positions, by local vertex, where a vertex's position is not a double: an
    /// application's vertex not rounded yet (tetwild's and simwild's after the insertion), whose
    /// `positions` entry is then its rounding. Its tets are positive at these positions, and may
    /// be flat or turned over at the roundings. Version 4 of the file (as rationals, or as low
    /// parts); version 3 has low parts only, version 2 neither.
    std::map<uint32_t, ExactPoint> exact;
    /// Where moved vertices moved to, exactly, where that is not a double.
    std::map<uint32_t, ExactPoint> moved_exact;
    bool has_exact() const { return !exact.empty() || !moved_exact.empty(); }
    /// Every vertex's position, exactly, before and after the operation.
    std::vector<ExactPoint> exact_positions() const;
    std::vector<ExactPoint> exact_positions_after() const;
};

/// What a volume history's edits index into: the surface history recorded alongside, by its
/// number of edits and a hash of it (surface_key()). A volume map checks it.
struct SurfaceKey
{
    uint64_t edits = 0;
    uint64_t hash = 0;
    bool operator==(const SurfaceKey& o) const { return edits == o.edits && hash == o.hash; }
    bool operator!=(const SurfaceKey& o) const { return !(*this == o); }
};
/// The key of a surface history: its number of edits, and a hash of them and of the size of its
/// snapshot -- the same for a history and the one saved from it and loaded.
SurfaceKey surface_key(const SurfaceHistory& h);

/**
 * @brief The tets around every operation that changed a tet mesh's tracked surface, which,
 * with the surface history, is what a map of the volume needs: every other operation leaves
 * each region where it is in space.
 */
struct VolumeHistory
{
    /// The regions, each the set of tags of its tets, sorted.
    std::vector<std::vector<int64_t>> regions;
    /// The application's labels of the tags, where it has them: how the tet mesh files it
    /// writes name their groups (simwild: a physical group per tag, labelled as
    /// io::collect_tags labels them, and the untagged tets "ambient" unless a tag is).
    std::map<int64_t, std::string> tag_names;
    /// In the order of the surface edits they made.
    std::vector<VolumeEdit> edits;
    /// The surface history file these edits index into, and the offset of the recorder's first
    /// edit in it (the input's own edits come first there).
    uint64_t surface_edit_offset = 0;
    /// That surface history's key, which a volume map checks the one it is given against; unset
    /// for a history put together in memory, which is not checked.
    std::optional<SurfaceKey> surface;

    /// To and from a volume history file (read_history, write_history), and its bytes in memory:
    /// what a memory call returns as report["volume_history"]. Loading checks every edit and
    /// throws on damaged bytes; to_bytes() refuses an edit a recorder would not make.
    void save(const std::string& path) const;
    static VolumeHistory load(const std::string& path);
    std::vector<uint8_t> to_bytes() const;
    static VolumeHistory from_bytes(const std::vector<uint8_t>& bytes);
};

/// Rounds h's exact positions (VolumeEdit::exact, moved_exact) to 106 bits -- each its double
/// plus a double low part, which the file stores in 24 bytes -- wherever that keeps every tet
/// of every edit holding the vertex turned the way its exact positions turn it (never flat):
/// the same vertex at the same exact position rounds the same way in every edit, and one that
/// would flatten or turn over a tet keeps its rational. Returns the positions kept exact.
size_t round_exact_to_dd(VolumeHistory& h);

/// Whether `bytes` are a volume history's, by their header -- what read_history and
/// write_history take as well as a surface's or curves' history. Throws, `name` in the message,
/// for a volume history of a version this build does not read.
bool is_volume_history(
    const std::vector<uint8_t>& bytes,
    const std::string& name = "the history given");

/// The tets around an operation, by mesh vertex ids, with their tags; each vertex's position and
/// surface vertex (kNoVertex: none). What a VolumeRecorder commits.
struct VolumeCapture
{
    std::vector<std::array<size_t, 4>> tets;
    std::vector<std::vector<int64_t>> tags;
    std::vector<size_t> vertices;
    std::vector<Eigen::Vector3d> positions;
    /// Their low parts (VertexMove::lo); empty when the mesh gives none.
    std::vector<Eigen::Vector3d> positions_lo;
    std::vector<uint64_t> surface;
    /// Empty, or per vertex its exact position where that is not its double (else none).
    std::vector<std::optional<ExactPoint>> exact;
};

/**
 * @brief Records a VolumeHistory alongside a TrackedSurfaceRecorder. An operation captures the
 * tets around it before it changes the mesh and at its commit point (TetMesh does both), and
 * commits them here with the range of surface edits its surface commit made; one that made none
 * is not recorded. Commits may come concurrently: they are kept, encoded, in the order they
 * come, and ordered by surface edit when read. The mesh's vertices get ids of their own here,
 * which a consolidation (renumber) does not change, so a vertex's position is written again only
 * when it moved.
 */
class VolumeRecorder
{
public:
    VolumeRecorder();
    ~VolumeRecorder();

    using Capture = VolumeCapture;
    void commit(
        VolumeOp op,
        std::array<size_t, 2> surface_edits,
        const std::vector<size_t>& op_vertices,
        const Capture& before,
        const Capture& after);

    /// The mesh renumbered its vertices: old_to_new[v], size_t(-1) for a vertex gone.
    void renumber(const std::vector<size_t>& old_to_new);

    /// What was recorded, decoded, sorted by surface edit.
    VolumeHistory history() const;
    /// The bytes of what was recorded, as VolumeHistory::to_bytes gives them, with the offset of
    /// its surface edits in the surface history recorded alongside, that history's key, and the
    /// tag names.
    std::vector<uint8_t> to_bytes(
        uint64_t surface_edit_offset,
        const SurfaceKey& surface,
        const std::map<int64_t, std::string>& tag_names) const;
    /// The edits recorded, and the bytes they take.
    size_t size() const;
    size_t bytes() const;

private:
    /// The region of a set of tags, sorted, each once; a new one if it is new. Under the lock.
    uint32_t region_of(const std::vector<int64_t>& tags);

    mutable std::mutex m_mutex;
    std::vector<std::vector<int64_t>> m_regions;
    /// Mesh vertex -> the recorder's id of it.
    std::vector<uint64_t> m_id_of;
    uint64_t m_next_id = 0;
    /// The edits, encoded in the order they came (see VolumeHistory.cpp).
    std::vector<uint8_t> m_bytes;
    size_t m_count = 0;
    struct Encoder;
    std::unique_ptr<Encoder> m_encoder;
};

} // namespace wmtk::history
