#pragma once

#include "SurfaceMap.hpp"

#include <wmtk/history/VolumeHistory.hpp>

#include <Eigen/Core>

#include <array>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace wmtk::components::tracking {

/// A point of a tet mesh: where it is, and its region, an index into the volume history's
/// regions (VolumeHistory::regions, each a set of tags) -- or kAnyRegion: the region of the tet
/// holding it, where an operation's tets first do (a point on a surface between two regions
/// then goes either way). A position that is not a number (the default) is no point: a map
/// leaves it as it is.
struct VolumePoint
{
    static constexpr uint32_t kAnyRegion = uint32_t(-1);
    Eigen::Vector3d position = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    uint32_t region = kAnyRegion;
    /// The low part of the position: the point is position + lo in double-double (106 bits).
    /// A point given with a low part and no `tail` starts from position + lo; a mapped point
    /// gets the sum of its tail, rounded, so position + lo is it to 106 bits even where the
    /// tail holds more. Zero for a point given as doubles. After region, so {position, region}
    /// still initialises a point.
    Eigen::Vector3d lo = Eigen::Vector3d::Zero();
    /// Further terms of the position, past its doubles: the point is position + sum of tail,
    /// exactly -- a floating-point expansion, each term below the last place of the one before.
    /// Empty for most points. A mapped point gets terms where doubles cannot say which point it
    /// came from to VolumeMapOptions::source_accuracy (a point in a tet thinner than a unit in
    /// the last place of its coordinates); `position` alone is still the point to within a
    /// unit in the last place. A map given a point with terms starts from that point.
    std::vector<Eigen::Vector3d> tail;
    /// The point exactly, where no sum of doubles will do: set on a surface vertex
    /// (VolumeMap::surfaces_to_output / surfaces_to_input) that
    /// - is on a slanted outer face of the mesh, which its terms would leave: as many as the
    ///   surface has there, along its border as a rule (none in a mesh that fills a box, whose
    ///   faces are along the axes); or
    /// - needs terms below the doubles' range, 2^-1074 -- one closer to another vertex, or with
    ///   triangles thinner, than that, as a map back of a forward map's output can leave them,
    ///   cutting near its own cuts: rare.
    /// Then `position` and `tail` are its rounding (two such vertices may share them; `tail` is
    /// not extended as other vertices' are), and this is the vertex: the output stays the exact
    /// image, its vertices apart, its triangles the right way round and its border on the mesh's.
    /// A surface given vertices with it starts from them exactly; a point map (to_output /
    /// to_input) starts from it where the point has further terms, else from `position`, within
    /// 2^-1074 of it.
    std::shared_ptr<const history::ExactPoint> exact;
};

/// Surfaces in a tet mesh's volume -- planes, sheets meeting along curves, the boundaries of
/// organs or materials -- as triangles, each of a sheet, its vertices shared where the
/// triangles meet. A triangle's region is the region it lies in (VolumePoint::region), or
/// kAnyRegion: those of the tets it is in, found as it goes. Vertices may carry further terms
/// (VolumePoint::tail); their regions are not used.
struct VolumeSurfaceMesh
{
    struct Triangle
    {
        std::array<uint32_t, 3> v = {{0, 0, 0}};
        uint32_t sheet = 0;
        uint32_t region = VolumePoint::kAnyRegion;
    };
    std::vector<VolumePoint> vertices;
    std::vector<Triangle> triangles;
};

/// What mapping surfaces found.
struct VolumeSurfaceStats
{
    size_t vertices_in = 0, triangles_in = 0, vertices_out = 0, triangles_out = 0;
    /// Convex polygons before the output's triangulation, and those with more than three corners.
    size_t polygons_out = 0, polygons_out_large = 0;
    /// Operations whose tets a polygon met, and polygon pieces mapped through them.
    size_t ops_touched = 0, pieces_mapped = 0;
    /// Operations whose map has no polygon map (failed to build), whose polygons were left where
    /// they were; and vertices two pieces of one operation placed apart (none, for a map that is
    /// one function).
    size_t ops_failed = 0, inconsistent_vertices = 0;
    /// Operations a polygon met whose tets are flat or turned over at the positions the history
    /// stores -- roundings of the application's: doubles in a file of version 2, double-doubles
    /// in one of version 3 -- left out: the polygons go through them unmapped.
    size_t skipped_flat_ops = 0;
    /// Vertices put into an edge of a polygon that did not have them (a neighbour's cut), so no
    /// polygon has a corner inside another's edge; and the grid cells searched for the vertices
    /// that may be inside the edges, over all operations (a cost: about the length of the edges
    /// in the operations' box, over the grid's cell).
    size_t inserted_on_edges = 0, edge_cells = 0;
    /// Output vertices stored with further terms.
    size_t tailed = 0;
    /// Vertices an operation placed with more than kLimbs limbs, to be rounded to 4, 8 or 12
    /// doubles; those rounded; and roundings refused because a triangle at the rounded point
    /// would meet a triangle near it (a finer rounding is then tried).
    /// Candidates not rounded keep their exact coordinates. Not warnings.
    size_t capping_candidates = 0, capping_rounded = 0, capping_refused_meeting = 0;
    /// Pairs of triangles, near each other, checked for that (a cost).
    size_t capping_pairs = 0;
    /// Output vertices checked to map back to where their exact points map, to the map's
    /// source_accuracy (VolumeMapOptions::certify; stage 0): every vertex its terms do not hold
    /// exactly; those of them the double-double bounds could not decide, checked exactly; and
    /// the exact checks done again for vertices given more terms since (by stage 1 or 2).
    size_t stage0_checked = 0, stage0_exact = 0, stage0_rechecked = 0;
    /// Output triangles with zero area (or repeated corners) in doubles alone (without their
    /// expansion tails), and output vertices sharing identical double coordinates with an earlier
    /// vertex (separated only by their tails). Both are 0 in the certified exact geometry
    /// (position + tail).
    size_t degenerate_in_doubles = 0, duplicate_vertices_in_doubles = 0;
    /// Vertices written exactly (VolumePoint::exact): no sum of doubles kept them apart from
    /// another vertex, or their triangles the right way round. Not a warning.
    size_t exact_vertices = 0;
    /// Give-up / fallback counters (all 0 in a clean run):
    /// - stage0_unresolved: vertices that did not map back to source_accuracy with the most
    ///   terms allowed (8), or whose map gave no image to compare;
    /// - emission_stage1_unresolved: vertices/triangles still unresolved when stage 1A/1B hit
    ///   its pass cap;
    /// - emission_stage2_unresolved: vertices still unresolved when stage 2 hit its pass cap;
    /// - weld_dropped_triangles: triangles dropped by the final subnormal-distance vertex weld;
    /// - triangulate_degenerate: polygons skipped (zero exact normal) or trailing triangles
    ///   dropped in triangulate_convex;
    /// - triangulate_fan_fallback: polygons where ear-clipping fell back to a fan.
    size_t stage0_unresolved = 0;
    /// With VolumeMapOptions::check_fast_bounds: vertices stage 0's double-double bounds passed
    /// whose exact images are not where the bounds claim (0: the bounds hold).
    size_t stage0_fast_wrong = 0;
    size_t emission_stage1_unresolved = 0, emission_stage2_unresolved = 0;
    size_t weld_dropped_triangles = 0;
    size_t triangulate_degenerate = 0, triangulate_fan_fallback = 0;
    double seconds = 0;

    /// Total count of non-ideal / give-up events (nonzero triggers a warning, or throws in
    /// strict mode).
    size_t warnings() const
    {
        return ops_failed + skipped_flat_ops + inconsistent_vertices + stage0_unresolved +
               stage0_fast_wrong + emission_stage1_unresolved + emission_stage2_unresolved +
               weld_dropped_triangles + triangulate_degenerate + triangulate_fan_fallback;
    }
};

/// What building and using a volume map found.
struct VolumeMapStats
{
    /// Operations whose map was built (each is built when points first need it, and kept for
    /// the next while VolumeMapOptions::cache_bytes has room).
    size_t built = 0;
    /// Operations whose map could not be built: their points keep their place, which is not a
    /// bijection of the region there. With the reason, by count.
    size_t failed = 0;
    std::map<std::string, size_t> failures;
    /// Patch pairs mapped on their real geometry, and on a fallback embedding.
    size_t real_pairs = 0, fallback_pairs = 0;
    /// Pairs evaluated exactly: a patch off the doubles, a centre no double is, or a tet or cone
    /// too thin for doubles (RadialPair::doubles).
    size_t exact_pairs = 0;
    /// Pairs on real geometry with no common centre: not the identity on the fixed faces' cones.
    size_t two_centres = 0;
    /// Collapses mapped through the decomposition that splits chords.
    size_t decompositions = 0;
    /// Sides of collapses mapped by the exact atlas (VolumeMapOptions::collapse_atlas), and
    /// sides it was tried on and could not map (they go the other ways).
    size_t atlas_pairs = 0, atlas_refused = 0;
    std::map<std::string, size_t> atlas_refusals;
    /// The largest distance, over the size of the operation, between where an atlas pair and
    /// the surface map's cell take a point of a tracked face (both map it the same way, up to
    /// the cell's rounding): checked on a few points of each face when the pair is built.
    double atlas_cap_deviation = 0;
    /// Operations whose map is a bijection of the volume that does not keep the tracked surface:
    /// a face the surface map's cells map lies inside a patch, not on its boundary -- at the
    /// boundary of an open sheet, where both sides of the surface are one side of the patch, or
    /// where no pair keeping the surface could be built (a weld), and one pair over the whole
    /// operation maps it.
    size_t surface_not_kept = 0;
    /// Operations a tet of which, before or after, is flat or turned the other way round at
    /// the positions the history holds -- an application's exact positions rounded to doubles,
    /// as tetwild's and simwild's vertices not rounded yet after the insertion: the tets there
    /// overlap, a position in them is in two, and a point mapped there and back may come back
    /// off, by up to the size of the tets around (docs/tracking.md, "Volumes").
    size_t inverted_ops = 0;
    /// Points that ended in a tet of another region, which a bijection of each region never
    /// does -- through a map that does not keep the surface, the point is in that region from
    /// then on; points whose op map failed.
    size_t region_changed = 0, through_failed = 0;
    /// Points stored with further terms (VolumePoint::tail) so they map back to where they
    /// came from (VolumeMapOptions::certify), the most terms one took, and points that still
    /// did not come back to source_accuracy with the most terms allowed.
    size_t tailed = 0, most_terms = 0, uncertified = 0;
    /// Steps of points carried past doubles (an operation's map applied to one point): taken
    /// in double-doubles, where their bounds decide every sign, and exactly (GMP rationals).
    size_t dd_steps = 0, exact_steps = 0;
    /// Points carried as doubles located in an operation's tets only exactly: neither the
    /// doubles' bound nor the double-doubles' could tell which tet holds them.
    size_t exact_locates = 0;
    /// The operations' maps kept for later calls (VolumeMapOptions::cache_bytes), and about the
    /// bytes they take, now.
    size_t kept = 0, kept_bytes = 0;
};

/// How a VolumeMap keeps what it builds.
struct VolumeMapOptions
{
    /// Where the exact collapse atlas (volume_atlas.hpp) maps a side of a collapse of a tracked
    /// vertex: never; where the radial map on the side's real geometry cannot, in place of the
    /// fallback embeddings and the chord decomposition; or first, before the radial map. The
    /// atlas lays the flattened face out as the surface map's cell lays out the umbrella, so the
    /// tracked faces map as the surface map maps them, and it maps in exact rationals. A side it
    /// cannot map (no single cell over the side's umbrella, a chord at the survivor, no lift)
    /// goes the other ways.
    enum class Atlas { never, fallback, first };
    Atlas collapse_atlas = Atlas::never;
    /// The operations' maps are built when points first go through them, and kept, for the
    /// points of later calls, up to about this many bytes in all; past it, those used longest
    /// ago are dropped, to be built again if needed. 0 keeps none past the call that built it.
    size_t cache_bytes = size_t(256) << 20;
    /// Every mapped point is stored precisely enough to say which point it came from, and that
    /// is checked: the stored point (VolumePoint::position and tail) is mapped back and must
    /// return to the point it started as, to within `source_accuracy` of the diagonal of the
    /// operations' box; one that does not is stored with one more term, and checked again,
    /// until it does (VolumeMapStats::tailed, uncertified). Mapping costs about twice as much.
    /// Off: a mapped point is stored as its doubles alone.
    bool certify = true;
    /// What certify checks, as a fraction of the diagonal. An accuracy: it decides how
    /// precisely points are stored, never where a point goes.
    double source_accuracy = 0x1p-50;
    /// For tests, slow: what certify's double-double bounds decide (map_surfaces' stage 0) is
    /// also checked exactly -- each vertex they pass is mapped back exactly, and its exact point
    /// and its emitted one must map to within the bounds' claims; one that does not is counted
    /// (VolumeSurfaceStats::stage0_fast_wrong, a warning).
    bool check_fast_bounds = false;
};

/**
 * @brief The map between the first and the last state of a tet mesh's volume, region by region,
 * rebuilt from its surface history and its volume history (history::VolumeHistory).
 *
 * An operation that does not change the tracked surface leaves every region where it is: the
 * identity in space. One that does gets a local map on the tets around it, built per region
 * from pairs of patches (before -> after): each patch embedded star-shaped -- its real geometry
 * when it is, else a fallback embedding (see volume::spherical) -- and points carried along rays
 * from the centres by the boundary map, the identity on the faces the operation keeps and the
 * surface map's local map (SurfaceMap, CollapsePatch::removed_star) on the tracked faces it
 * changes. Both sides of the surface use the same surface map, so they agree on it. A collapse
 * whose side has a chord goes through a decomposition (split, collapse, unsplit), a swap that
 * cannot be one pair through an exact split and a collapse.
 *
 * The const queries -- to_output(), to_input(), build_all(), op_kinds(), stats() -- may be
 * called on one map from several threads at once: what they share, the operations built and
 * kept and the stats, is kept under a mutex, and each call counts its points' stats apart and
 * adds them at its end.
 */
class VolumeMap
{
public:
    VolumeMap(
        const history::SurfaceHistory& surface,
        history::VolumeHistory volume,
        const VolumeMapOptions& options = {});
    ~VolumeMap();
    VolumeMap(VolumeMap&&) noexcept;

    /// Points of the first state, mapped onto the last.
    std::vector<VolumePoint> to_output(std::vector<VolumePoint> points) const;
    /// Points of the last state, mapped onto the first.
    std::vector<VolumePoint> to_input(std::vector<VolumePoint> points) const;

    /// Surfaces of the first state mapped onto the last, exactly: each operation's map is
    /// piecewise affine -- on its tets, the cones from a radial pair's centre over its faces
    /// and over the pieces of the surface map's cells on a face it maps by them, an atlas pair's
    /// pieces, a split's pieces, its tets after -- and the surfaces are cut, as convex planar
    /// polygons, into those pieces in exact arithmetic and mapped by mapping their corners with
    /// the exact point map. So every point of the output is the image of the point it came from,
    /// as to_output() takes it to rounding; pieces sharing an edge share its vertices (a vertex
    /// one cuts into a shared edge goes into every polygon on it); ties -- a polygon in a cutting
    /// plane -- go one way for all planes. A vertex an operation moved is rounded in its tet's
    /// barycentric coordinates to dyadic precision (20 limbs), never in space, so it stays on the
    /// faces it is on. Polygons with more than three corners are triangulated at the end by exact
    /// ear-clipping on their corners alone (no Steiner vertices). Output vertices are emitted as
    /// certified floating-point expansions (`position` + `tail`); doubles alone (`position`) may
    /// have zero-area triangles or coincident vertices where slivers are thinner than 1 ULP
    /// (`VolumeSurfaceStats::degenerate_in_doubles`, `duplicate_vertices_in_doubles`). An
    /// operation whose map failed to build leaves its polygons where they are
    /// (`VolumeSurfaceStats::ops_failed`), and so does one whose tets are flat or turned over at
    /// the positions an older history stores (`skipped_flat_ops`). Any non-zero warning counter
    /// logs a warning, and throws `std::runtime_error` when `strict` is true. `num_threads`: the
    /// tasks the checks of the output vertices' further terms run on (0 or 1: the calling thread
    /// alone); the output is the same for any number.
    VolumeSurfaceMesh surfaces_to_output(
        const VolumeSurfaceMesh& s,
        VolumeSurfaceStats* stats = nullptr,
        bool strict = false,
        int num_threads = 0) const;
    /// Surfaces of the last state mapped onto the first, the same way.
    VolumeSurfaceMesh surfaces_to_input(
        const VolumeSurfaceMesh& s,
        VolumeSurfaceStats* stats = nullptr,
        bool strict = false,
        int num_threads = 0) const;

    const history::VolumeHistory& history() const { return m_volume; }
    /// The region of a tag set, if the history has it.
    std::optional<uint32_t> region_of(std::vector<int64_t> tags) const;
    /// The region of a tet a mesh file lists in the groups `names` -- the tags' labels
    /// (VolumeHistory::tag_names), as io::collect_tags gives them; none, or "ambient" when no tag
    /// has that label, for a tet with no tag -- if the history has it.
    std::optional<uint32_t> region_of_groups(const std::set<std::string>& names) const;
    const SurfaceMap& surface_map() const { return m_surface; }
    /// What building and using the map found so far.
    VolumeMapStats stats() const;
    /// Builds every operation's map, for the stats.
    void build_all() const;
    /// The kinds of the patch pairs operation k's map is made of ("single", "move", "swap
    /// side", a decomposition's steps, ...); none if it cannot be built. For tests and reports.
    std::vector<std::string> op_kinds(size_t k) const;

    /// For diagnosis: operation k's map alone, on `samples` random points of the tets its pairs
    /// change. Per point: the kinds of the pairs that mapped it, joined by '+', whether one of
    /// them is on a fallback embedding, the map's conformal distortion and Jacobian determinant
    /// there (central differences), and how far mapping the image back lands from the point,
    /// over the operation's size. Points whose differences leave the operation's tets are left
    /// out. Empty if the operation has no map.
    struct ProbePoint
    {
        std::string kinds;
        bool fallback = false;
        double conformal = 0, det = 0, roundtrip = 0;
    };
    std::vector<ProbePoint> probe(size_t k, size_t samples, unsigned seed) const;
    /// For diagnosis: point x through operation k alone, there and back, step by step.
    std::string trace(size_t k, const Eigen::Vector3d& x) const;

    /// One operation's map, and its tracked faces before and after (in VolumeMap.cpp).
    struct OpMap;
    struct Faces;

private:
    std::vector<VolumePoint> map(std::vector<VolumePoint> points, bool forward) const;
    VolumeSurfaceMesh map_surfaces(
        const VolumeSurfaceMesh& s,
        bool forward,
        VolumeSurfaceStats* stats,
        bool strict,
        int num_threads) const;
    /// One pass of map(): the points mapped, and each moved point's place exactly (nothing for
    /// one no operation moved), which map() then stores (and certifies). `count`: whether its
    /// points' stats are added to the map's (not for certify's checks). `terms`: per point,
    /// the doubles it is carried at through the operations (0: doubles, the default; k: exact
    /// coordinates through each pair, rounded to k doubles), else 1 + its tail's size if it
    /// has one. `failed`: if given, per point, whether an operation's map failed for it (the
    /// stats' through_failed), the point left where it was for that operation.
    std::vector<VolumePoint> map_once(
        std::vector<VolumePoint> points,
        bool forward,
        std::vector<std::optional<history::ExactPoint>>& exact,
        bool count = true,
        const std::vector<size_t>* terms = nullptr,
        const std::vector<history::ExactPoint>* init_exact = nullptr,
        std::vector<char>* failed = nullptr) const;
    /// Operation k's map, from the cache or built; nothing if it cannot be built. The stats
    /// count each operation once, however often it is built.
    std::shared_ptr<const OpMap> op(size_t k) const;

    history::VolumeHistory m_volume;
    VolumeMapOptions m_options;
    SurfaceMap m_surface;
    /// Per volume edit: its tracked faces before and after, and the box of its positions,
    /// before and after it, which a point must be in to be in its tets.
    std::vector<std::unique_ptr<Faces>> m_faces;
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> m_boxes;
    /// The grid a call finds the points in an operation's box with: over the boxes of all the
    /// operations -- a point outside them is in none -- its cells as wide as the median box.
    Eigen::Vector3d m_grid_lo = Eigen::Vector3d::Zero(), m_grid_hi = Eigen::Vector3d::Zero();
    double m_grid_cell = 1;
    /// What the const queries share (VolumeMap.cpp): which operations were built and which
    /// failed, the maps kept, and the stats, with the mutex they are kept under.
    struct Shared;
    std::unique_ptr<Shared> m_shared;
};

} // namespace wmtk::components::tracking
