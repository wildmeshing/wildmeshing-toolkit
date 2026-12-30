#pragma once

#include "SurfaceMap.hpp"

#include <wmtk/history/History.hpp>

#include <wmtk/utils/dd.hpp>

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace wmtk::components::tracking {

/// A point on a curve network: a segment id, and barycentric coordinates with respect to the
/// segment's corners in the order the segment stores them.
struct CurvePoint
{
    uint64_t segment;
    Eigen::Vector2d bary;
    /// The low part of bary: the coordinate is bary + lo in double-double (106 bits), zero for a
    /// point given as doubles. Last, so {segment, bary} still initialises a point.
    Eigen::Vector2d lo = Eigen::Vector2d::Zero();
};

/// Where a curve map stops being a bijection. Counted, never fatal: the map still answers.
struct CurveMapWarnings
{
    /// Operations that changed the curves' topology -- welded two curves, merged or opened a
    /// junction, closed a loop -- whose segments are mapped by relabelling alone, where they
    /// still exist; a chain a collapse contracted, by arc length onto what it became.
    size_t topology = 0;
    /// Segments that became one with another -- duplicates a weld or a collapse leaves: both map
    /// onto it, and it maps back onto the first.
    size_t merged_segments = 0;
    /// Segments an embed laid on more than one segment before it, where input segments overlap:
    /// they map back onto the first.
    size_t overlapping = 0;
    /// A mapped point on a segment an operation removed with nothing to map it to, or that fell
    /// outside every segment it could go to.
    size_t unlocated = 0;
    /// Segments a change no operation describes removed or added
    /// (history::EditKind::replace_faces): points there have nowhere to go.
    size_t replaced = 0;

    size_t total() const { return topology + merged_segments + overlapping + unlocated + replaced; }
};

/**
 * @brief How a local map follows an operation that moves a junction, an end or a feature point
 * along the curves, welds two places on them into one, or folds a chain back on itself.
 *
 * - arc_length: as every other operation, chain by chain by arc length, one to one.
 * - nearest: each point on the segments the operation changes goes to the nearest point of the
 *   segments on the other side.
 *
 * Arc length assumes the chain before and the chain after run along the same curve. They do not
 * where two input curves lie on each other within the envelope -- a stroke drawn twice, or two
 * strokes crossing at a grazing angle -- and the operations slide a junction along the overlap,
 * weld the two curves, or collapse the tip of a stroke that runs out and back: arc length then
 * spreads the stretch the junction moved, or the way out and back, over what the curve became,
 * and a point maps far along the curve from where it is, by up to the length of the overlap. A
 * curve drawing whose strokes overlap shows it everywhere (hundreds of envelope widths); nearest
 * keeps every point within the envelope of where it is. It gives up the one-to-one map there:
 * where two curves became one, both map onto it and it maps back onto one of them.
 */
enum class CurveAnchors {
    arc_length,
    nearest,
};

/// How a CurveMap is built.
struct CurveMapOptions
{
    /// How the map follows a vertex smoothing step (EditKind::move_vertices): barycentric keeps
    /// each point at its segment and barycentric coordinates, riding along with the vertex;
    /// flatten keeps it where it was along the curve, by arc length between the vertices that
    /// stay, as every other operation is mapped.
    Smoothing smoothing = Smoothing::flatten;
    /// How the map follows an operation that moves a junction, an end or a feature point, welds
    /// two places on the curves into one, or leaves a chain folded back on itself (a turn of
    /// more than 120 degrees between consecutive segments): see CurveAnchors.
    CurveAnchors anchors = CurveAnchors::arc_length;
};

/**
 * @brief The map between the first and the last state of a CurveHistory.
 *
 * Built from the history alone, one local map per operation: BijectiveRemesh in one dimension,
 * where a joint flattening is exact. An operation changes the segments around a few vertices;
 * between the vertices it leaves in place -- untouched ones, and junctions, ends and feature
 * points, which split the curves into chains -- the curve before and the curve after are two
 * polylines between the same two vertices, and the local map takes one onto the other by
 * normalised arc length: a bijection by construction, with constant stretch along the chain. A
 * split, a collapse and a smoothing step are all mapped so. An operation that changes the
 * topology leaves chains with no counterpart; their segments are mapped by relabelling where
 * they still exist, and counted (CurveMapWarnings::topology). A chain a collapse contracted --
 * two anchors collapsed into one, or a loop of three closed into a doubled segment -- holds the
 * collapsed segment, which no longer exists: it maps by arc length onto what the chain became,
 * the segments it merged into or the survivor alone. A relabel and a consolidation
 * renumber segments; an embed maps each point to the same place on the segment it lies on.
 */
class CurveMap
{
public:
    explicit CurveMap(const history::CurveHistory& h, const CurveMapOptions& options = {});

    /// Points on the last state, mapped onto the first. `warnings`, if given, gets what this call
    /// found. The map is not changed: any number of threads may map through it at once.
    std::vector<CurvePoint> to_input(
        std::vector<CurvePoint> points,
        CurveMapWarnings* warnings = nullptr) const;
    /// Points on the first state, mapped onto the last; see to_input.
    std::vector<CurvePoint> to_output(
        std::vector<CurvePoint> points,
        CurveMapWarnings* warnings = nullptr) const;

    /// What building the map found.
    const CurveMapWarnings& build_warnings() const { return m_build_warnings; }
    /// The edits (indices into the history) whose local map raised a build warning.
    const std::vector<size_t>& warned_edits() const { return m_warned_edits; }

    /// The curves at the start and at the end, every slot, as the history holds them.
    const std::vector<Eigen::Vector3d>& input_vertices() const { return m_in_vertices; }
    const std::vector<std::array<uint64_t, 2>>& input_segments() const { return m_in_segments; }
    const std::vector<uint8_t>& input_segment_alive() const { return m_in_alive; }
    const std::vector<Eigen::Vector3d>& output_vertices() const { return m_out_vertices; }
    const std::vector<std::array<uint64_t, 2>>& output_segments() const { return m_out_segments; }
    const std::vector<uint8_t>& output_segment_alive() const { return m_out_alive; }

    /// Each feature point of the first state (History::features) and the vertex of the last
    /// state it became -- its vertex followed through collapses, relabels and embeds -- or
    /// history::kNoVertex if it is gone.
    const std::vector<std::array<uint64_t, 2>>& feature_points() const { return m_features; }
    /// The feature points of the last state.
    const std::vector<uint64_t>& output_feature_points() const { return m_out_features; }

    /// How many operations needed a local map, by kind (index: history::EditKind).
    const std::array<size_t, 16>& steps_by_kind() const { return m_steps_by_kind; }
    /// How many local maps went by nearest point (Step::near_before).
    size_t nearest_steps() const { return m_nearest_steps; }

private:
    /// A polyline: segments end to end, each run from its first corner to its second or back.
    struct Chain
    {
        std::vector<uint64_t> segments;
        std::vector<uint8_t> forward;
        /// The arc length at each segment's start, and each segment's length, as measure() counts
        /// them. Starts and total in double-double: a segment 1e-18 long, as an insertion
        /// leaves, then still has its own stretch of the chain.
        std::vector<dd> start;
        std::vector<double> length;
        dd total = dd(0.);
    };
    /// Sets a chain's starts and total from its segments' lengths -- measured in double-double
    /// from the positions with their low parts, so two vertices an arrangement set apart by
    /// less than their rounding have their real distance -- a segment of no length even so
    /// counting for a billionth of the chain's mean segment, or all alike, if the chain has no
    /// length. The map then stays one to one.
    static void measure(Chain& c);
    /// A segment's image: another segment, its corners the same way round or not; kNone for
    /// none.
    struct Image
    {
        uint64_t segment;
        bool flipped;
    };
    /// Where a segment is on a step's chains: the pair, and its place on the chain.
    using Place = std::pair<uint32_t, uint32_t>;
    struct Step
    {
        history::EditKind kind;
        /// Local maps: chains before and after, paired, and where each segment is on them,
        /// sorted by segment. A chain a collapse contracted is paired with what it became, which
        /// maps back as it does, so after_at does not hold it.
        std::vector<std::pair<Chain, Chain>> chains;
        std::vector<std::pair<uint64_t, Place>> before_at, after_at;
        /// Local maps: segments mapped by relabelling, or to nothing, sorted by segment. Any
        /// other segment maps to itself.
        std::vector<std::pair<uint64_t, Image>> forward, backward;
        /// consolidate, relabel: every segment's new id, and back; any other has none.
        std::vector<Image> old_to_new, new_to_old;
        /// embed: the segments before and after, by their corners' positions, and which of the
        /// other side's each lies on -- for those whose segments after lie end to end, the
        /// chains above instead: each segment before paired with them.
        std::vector<std::array<Eigen::Vector3d, 2>> before, after;
        /// Their low parts (history::VertexMove::lo); empty when all zero.
        std::vector<std::array<Eigen::Vector3d, 2>> before_lo, after_lo;
        std::vector<std::vector<uint64_t>> to_after, to_before;
        /// CurveAnchors::nearest, where an operation moves a junction, an end or a feature point,
        /// welds two places on the curves or folds a chain back: the changed segments before and
        /// after, by segment, with their corners' positions. A point on one goes to the nearest
        /// point of the other side, instead of along the chains.
        std::vector<std::pair<uint64_t, std::array<Eigen::Vector3d, 2>>> near_before, near_after;
    };

    void build_local(
        history::CurveReplay& r,
        const history::Edit& e,
        Step& step,
        bool flatten,
        bool nearest);
    void build_renumbering(history::CurveReplay& r, const history::Edit& e, Step& step);
    void build_embed(history::CurveReplay& r, const history::Edit& e, Step& step);
    void build_replace(history::CurveReplay& r, const history::Edit& e, Step& step);

    /// One point through one step, or back; false if it has no image.
    static bool forward(const Step& s, CurvePoint& p);
    static bool backward(const Step& s, CurvePoint& p);
    /// Points through every step, forward or back, counting those left without an image in
    /// `warnings`. A local step moves only the points on its own segments, which an index finds.
    void map(std::vector<CurvePoint>& points, bool to_output, CurveMapWarnings& warnings) const;
    /// The point at the same fraction of arc length along `to` as `bary + lo` on segment i of
    /// `from`, in double-double.
    static CurvePoint along(
        const Chain& from,
        size_t i,
        const Eigen::Vector2d& bary,
        const Eigen::Vector2d& lo,
        const Chain& to);

    std::vector<Step> m_steps;
    CurveMapWarnings m_build_warnings;
    std::vector<size_t> m_warned_edits;
    std::vector<Eigen::Vector3d> m_in_vertices, m_out_vertices;
    std::vector<std::array<uint64_t, 2>> m_in_segments, m_out_segments;
    std::vector<uint8_t> m_in_alive, m_out_alive;
    std::vector<std::array<uint64_t, 2>> m_features;
    std::vector<uint64_t> m_out_features;
    std::array<size_t, 16> m_steps_by_kind = {};
    size_t m_nearest_steps = 0;
};

} // namespace wmtk::components::tracking
