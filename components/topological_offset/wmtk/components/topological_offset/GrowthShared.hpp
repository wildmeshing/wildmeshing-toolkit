// What the growth loops on triangle meshes (Growth2d.hpp) and tet meshes (Growth3d.hpp) share.
#pragma once

#include "GrowthExact.hpp"
#include "LabelChangeTest.hpp"
#include "Parameters.h"
#include "TrackedFeatures.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace wmtk::components::topological_offset {

using label_change::detail::sorted;

// The fixed numbers of the method; those of the exact tests are in GrowthExact.cpp. "tau" is the
// tolerance at a vertex, "l" the smallest target length.

/// The passes from I that are undone at most; each halves the sizing where it failed, so 12 take it
/// from 4096 l to l. The pass after them is kept with its faults, with a warning.
constexpr size_t max_undone_passes = 12;
/// The sweeps of max_tol cuts in a round. They end by themselves, when one lowers the number of
/// front simplices past max_tol no more; this only bounds the round.
constexpr int max_sweeps = 100;
/// The vertices taken from queue 1 in a round, per vertex of the mesh, those of undone trials too.
/// A round ends by itself; past this number it takes no more, with a warning, and goes on to the
/// exit test.
constexpr size_t max_taken_per_vertex = 100;
/// The accuracy, in units of tau, of the farthest point of an edge: small against tau. The point is
/// read in doubles; it places a rise cut, orders the max_tol cuts, and trial_ok() compares it.
constexpr double farthest_point_accuracy = .1;
/// The largest |f - delta| of a triangle past max_tol is read in doubles at its 45 points
/// (i, j, k) / 8, i + j + k = 8, an estimate from below. trial_ok() compares it; whether a rule
/// cuts the triangle is decided exactly.
constexpr int triangle_grid = 8;
/// The accuracy, in units of tau, of the crossing of the two level sets in a triangle, in doubles.
constexpr double crossing_accuracy = 1e-3;
/// No vertex is made nearer than this to a vertex at a crossing of the two level sets, whose
/// tolerances are tau and l / 2: a vertex that near is on both.
inline double crossing_spacing(const double tau, const double l)
{
    return .5 * std::min(tau, .5 * l);
}
/// A gap cut splits an edge at the middle: each halves the simplices in the gap, so gap cuts end,
/// at l.
constexpr double gap_cut_at = .5;
/// A trial at a vertex may leave another one off the level set, if that one is nearer to it by
/// this, in units of tau. So a chain of trials, each caused by the one before, ends.
constexpr double min_trial_gain = 1.;
/// Above 1 by more than the rounding, so that no edge is split for its length at the start sizing.
constexpr double not_split_margin = 1.000001;
/// The sizing is halved at a place where the front is off, as the offset without Growth and the
/// engine do.
constexpr double sizing_factor = .5;

/// The cut rules: at the level set, at a point farther than delta + max_tol, at one nearer than
/// delta - max_tol.
enum class CutRule { None, Root, Rise, Dip };
inline bool past_max_tol(const CutRule r)
{
    return r == CutRule::Rise || r == CutRule::Dip;
}

/// The queues take the smallest f first, compared exactly through f^2, then the smallest vertex id.
using Key = std::pair<Rational, size_t>; // (f^2, vertex)
struct QueueOrder
{
    bool operator()(const Key& x, const Key& y) const
    {
        return grow_exact::f_order_less(x.first, int64_t(x.second), y.first, int64_t(y.second));
    }
};
using Queue = std::set<Key, QueueOrder>;

/// The vertices 0, ..., size() - 1 of the mesh by the cubes of side l that hold them. Growth moves no
/// vertex and uses no id twice, so a vertex is added once and passed over when it is gone.
class VertexCubes
{
public:
    explicit VertexCubes(const double l)
        : m_l(l)
    {}
    size_t size() const { return m_size; }
    void clear();
    void push_back(const Vector3d& p);
    /// Whether a vertex v with is_live(v) is nearer than l to x, in doubles.
    template <class IsLive>
    bool has_near(const Vector3d& x, const IsLive& is_live) const
    {
        const Cube c = cube(x);
        for (int64_t i = c[0] - 1; i <= c[0] + 1; ++i)
            for (int64_t j = c[1] - 1; j <= c[1] + 1; ++j)
                for (int64_t k = c[2] - 1; k <= c[2] + 1; ++k) {
                    const auto it = m_cubes.find(Cube{{i, j, k}});
                    if (it == m_cubes.end()) continue;
                    for (const auto& [v, p] : it->second)
                        if (is_live(v) && (p - x).norm() < m_l) return true;
                }
        return false;
    }

private:
    using Cube = std::array<int64_t, 3>;
    Cube cube(const Vector3d& p) const;

    double m_l;
    size_t m_size = 0;
    std::map<Cube, std::vector<std::pair<size_t, Vector3d>>> m_cubes;
};

/// An edge by its sorted vertices.
using E2 = std::array<size_t, 2>;
/// The rise, dip and root cut of an edge from its first vertex, read when first asked, for the ends'
/// ids `at`.
using OptionalCut = std::optional<grow_exact::Cut>;
struct EdgeCuts
{
    std::array<size_t, 2> at{};
    std::array<std::optional<OptionalCut>, 3> cut;
};
/// The number of simplices of St(s) that fail the pre-condition, and the edges their gap cut splits:
/// (s, w) and `opposite`.
struct GapCut
{
    size_t n = 0;
    std::set<size_t> w;
    std::set<E2> opposite;
};

/// The trial under way.
struct Trial
{
    bool on = false; // growth takes the trial's own vertices only, but see takes_all
    long vertex = -1; // the front vertex it is for, -1 for a max_tol cut
    double vertex_off = 0; // |f - delta| there before
    double distance_off = 0; // the largest |f - delta| of the front simplex it cuts
    bool takes_all = false; // it takes the other front vertices off the level set too
    std::set<size_t> taken; // the front vertices off the level set that it took
    std::set<size_t> around; // the vertices of the cells at what is cut
    std::set<size_t> changed; // the vertices whose stars it may have changed
    std::vector<size_t> left_off; // the vertices it leaves off the level set
    size_t first_vertex = 0, first_cell = 0; // the ids from there on are its own
};
/// How a trial ends: by trial_ok(), kept in any case, or undone in any case.
enum class TrialEnd { Test, Keep, Undo };

/// Whether O can claim the open cells of a gap at once: yes, not without a change of topology, or
/// not as one of them is forbidden or has a forbidden face.
enum class GapKind { Fillable, ChangesTopology, Forbidden };

/// The front, for the log and the warnings at the end of a run.
struct FrontCounts
{
    size_t vertices = 0;
    size_t off = 0; // off the level set, those left out not counted
    double farthest_off = 0; // the largest |f - delta| of those
    /// Front vertices off the level set too that the exit test leaves out, and the largest
    /// |f - delta| of those.
    struct LeftOut
    {
        size_t n = 0;
        double farthest = 0;
    };
    LeftOut touching; // O would touch itself at them
    LeftOut at_forbidden; // at a gap with a forbidden part
    /// No allowed cell off O is at them: the front lies on a forbidden region there, or on the
    /// boundary of the domain. Those of I are not counted: I is the front where O has one side only.
    LeftOut no_cell;
    LeftOut of_input; // vertices of I with an allowed cell off O at them, for any of the reasons
    size_t left_out() const { return touching.n + at_forbidden.n + no_cell.n + of_input.n; }
    size_t past = 0; // its simplices past max_tol
};
/// The folds left on the front at the end of a run: edges in 3D, vertices in 2D.
struct FoldCounts
{
    /// All front simplices at it are surfaces of the input mesh, of I or of another body: the front
    /// lies on them, and the fold is the input's own.
    size_t on_input = 0;
    size_t at_forbidden = 0; // the others that reachable_folds() leaves out
    size_t others = 0; // those that reachable_folds() counts
};
/// What a round did, for its line in the log.
struct RoundLog
{
    FrontCounts front; // after Growth; not read after an undone pass from I
    size_t folds = 0, folds_after = 0; // after Growth and after the remeshing, those left out too
    std::string first_pass = "-"; // of a pass from I: kept, or undone and by what
    bool done = false;
    double t_grow = 0, t_exit = 0, t_remesh = 0; // seconds
};
void log_round(int round, const RoundLog& r, int dim);
/// The faults of the front for the last line of a run, those that the exit test accepts too: the
/// vertices off the level set, those left out, and the folds.
std::string
faults_left(const FrontCounts& front, const FoldCounts& folds, double tau, bool converged);
/// Warns of every fault left on the front but the folds of the input and the vertices off the level
/// set, of which the last line warns, and if no cell was claimed.
void warn_of_faults(const FrontCounts& front, const FoldCounts& folds, size_t claimed, int dim);

/// Copies entry i of the mesh's `live` to `kept`, or back.
template <class Live, class Kept>
void copy_entry(Live& live, Kept& kept, const size_t i, const bool back)
{
    if (i >= kept.size()) kept.resize(i + 1);
    if (back)
        live[i] = kept[i];
    else
        kept[i] = live[i];
}

/// Per entry of offsets the first entry of its group; entries whose inputs touch are one group.
/// `shared`: per vertex on the inputs of several entries, those (m_shared_vertex_entries).
std::vector<size_t> entry_groups(size_t n, const std::map<size_t, std::vector<size_t>>& shared);
/// EXPERIMENTAL_t_ops_allow_contact, for the whole run: whether O may touch itself, a pair of output
/// tags; throws if only some of the entries of offsets, and of their pairs, are listed so.
bool may_touch_itself(const Parameters& p);
/// EXPERIMENTAL_t_ops_allow_contact, for the whole run: the features that an entry [t, name,
/// "forbid"], t an output tag, forbids; throws if two entries of offsets do not list the same.
/// Warns of what neither of the two reads.
std::set<std::string> read_forbidden(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id);
/// The tracked features that a selection names, joined by " ; ".
std::set<std::string> names_in_selection(const std::string& selection);

/// Throws, for the config key `key`, on a name that no feature has.
void check_feature_names(
    const std::string& key,
    const TrackedFeatures& tf,
    const std::set<std::string>& names);

/// A cell of a debug frame, by the rows of its vertices.
struct FrameCell
{
    std::vector<int> vertices;
    int label;
    bool forbidden;
    int feature;
};
/// Writes the frame: point data f; cell data band (the label), forbidden, dim, feature.
void write_growth_frame(
    const std::string& path,
    const Eigen::MatrixXd& V,
    const Eigen::VectorXd& f,
    const std::vector<FrameCell>& cells);
/// Writes the tracked features, by their number in the frames, as json: name, dimension, numbers of
/// vertices, edges, faces and tets, and whether the feature is forbidden.
void write_features(
    const std::string& path,
    const TrackedFeatures& tf,
    const std::set<std::string>& forbid_names,
    const std::vector<std::array<size_t, 4>>& counts);

} // namespace wmtk::components::topological_offset
