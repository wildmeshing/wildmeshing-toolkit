// What the growth loops on triangle meshes (Growth2d.hpp) and tet meshes (Growth3d.hpp) share.
#pragma once

#include "Parameters.h"
#include "TrackedFeatures.hpp"

#include <wmtk/Types.hpp>
#include <wmtk/utils/Rational.hpp>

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

namespace wmtk::components::topological_growth {

template <size_t N>
std::array<size_t, N> sorted(std::array<size_t, N> a)
{
    std::sort(a.begin(), a.end());
    return a;
}

using CellTag = std::set<int64_t>;

/// Labels: 1 on I, 2 on the rest of O (the band), 0 outside. Closed: a face of a simplex of O is in
/// O, and I wins. Every engine operation restores the closure with this (close_labels()).
inline int closed_label(const int a, const int b)
{
    if (a == 1 || b == 1) return 1;
    if (a == 2 || b == 2) return 2;
    return 0;
}

/// Sorts by simplex and merges the labels of one simplex with closed_label().
template <typename Simplex>
void combine(std::vector<std::pair<Simplex, int>>& labels)
{
    std::sort(labels.begin(), labels.end());
    size_t n = 0;
    for (const auto& [x, label] : labels) {
        if (n > 0 && labels[n - 1].first == x)
            labels[n - 1].second = closed_label(labels[n - 1].second, label);
        else
            labels[n++] = {x, label};
    }
    labels.resize(n);
}

template <typename Simplex>
int label_of(const std::vector<std::pair<Simplex, int>>& labels, const Simplex& x)
{
    const auto it =
        std::lower_bound(labels.begin(), labels.end(), x, [](const auto& a, const Simplex& b) {
            return a.first < b;
        });
    return it != labels.end() && it->first == x ? it->second : 0;
}

/// The simplex of the same dimension that simplex x lay in before the split of `split` made vertex
/// v, both sorted: v stands for the one vertex of `split` that x lacks. None if x lacks several.
template <size_t N>
std::optional<std::array<size_t, N>>
before_split(std::array<size_t, N> x, const size_t v, const std::vector<size_t>& split)
{
    const auto at = std::find(x.begin(), x.end(), v);
    if (at == x.end()) return x;
    size_t n = 0, lacks = v;
    for (const size_t u : split) {
        if (std::find(x.begin(), x.end(), u) != x.end()) continue;
        ++n;
        lacks = u;
    }
    if (n != 1) return std::nullopt;
    *at = lacks;
    return sorted(x);
}

// The fixed numbers of the method; those of the exact tests are in GrowthExact.cpp.

/// The passes from I undone at most: each halves the sizing where it failed, 12 take 4096 l to l.
constexpr size_t max_undone_passes = 12;
/// Bounds the sweeps of max_tol cuts in a round, which end by themselves.
constexpr int max_sweeps = 100;
/// Bounds the vertices taken from queue 1 in a round, per mesh vertex, undone trials included. Only
/// this ends a round in one open case (GrowthOperation3d::cut_star()); past it, a warning.
constexpr size_t max_taken_per_vertex = 100;
/// The accuracy, in units of tau, of the farthest point of an edge, which is read in doubles.
constexpr double farthest_point_accuracy = .1;
/// |f - delta| of a triangle is read in doubles at its points (i, j, k) / 8: a lower estimate.
constexpr int triangle_grid = 8;
/// In units of tau, in doubles.
constexpr double crossing_accuracy = 1e-3;
/// No vertex is made nearer than this to a vertex at a crossing of the two level sets, whose
/// tolerances are tau and l / 2: a vertex that near is on both.
inline double crossing_spacing(const double tau, const double l)
{
    return .5 * std::min(tau, .5 * l);
}
/// A gap cut splits an edge at the middle, halving the simplices in the gap, so gap cuts end at l.
constexpr double gap_cut_at = .5;
/// A trial may leave another vertex off the level set only if that one is nearer to it by this, in
/// units of tau, so a chain of trials ends.
constexpr double min_trial_gain = 1.;
/// Above 1 by more than the rounding, so that no edge is split for its length at the start sizing.
constexpr double not_split_margin = 1.000001;
constexpr double sizing_factor = .5;

/// The points of rise and give-up cuts, by the cubes of side l that hold them.
class CutPoints
{
public:
    explicit CutPoints(const double l)
        : m_l(l)
    {}
    void clear() { m_cubes.clear(); }
    void push_back(const Vector3d& p) { m_cubes[cube(p)].push_back(p); }
    /// Whether one of them is nearer than l to x, in doubles.
    bool has_near(const Vector3d& x) const;

private:
    using Cube = std::array<int64_t, 3>;
    Cube cube(const Vector3d& p) const;

    double m_l;
    std::map<Cube, std::vector<Vector3d>> m_cubes;
};

using E2 = std::array<size_t, 2>;
/// n: the simplices of St(s) that fail the pre-condition. Their gap cut splits (s, w), `opposite`.
struct GapCut
{
    size_t n = 0;
    std::set<size_t> w;
    std::set<E2> opposite;
};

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

/// Whether O can claim a gap's open cells at once, not without a change of topology, or not at all.
enum class GapKind { Fillable, ChangesTopology, Forbidden };

/// The stall refinement: the largest energy above stop_energy at the last reading, and the wait.
struct Stall
{
    double worst = 0.;
    int cooldown = 0;
};

/// The front, for the log and the warnings at the end of a run.
struct FrontCounts
{
    size_t vertices = 0;
    size_t off = 0; // off the level set, those left out not counted
    double farthest_off = 0; // the largest |f - delta| of those
    /// Vertices off the level set that the exit test leaves out, and their largest |f - delta|.
    struct LeftOut
    {
        size_t n = 0;
        double farthest = 0;
    };
    LeftOut touching; // O would touch itself at them
    LeftOut at_forbidden; // at a gap with a forbidden part
    /// No allowed cell off O is at them: the front lies on a forbidden region or the domain's
    /// boundary. I's are not counted: I is the front where O has one side only.
    LeftOut no_cell;
    LeftOut of_input; // vertices of I with an allowed cell off O at them, for any of the reasons
    size_t left_out() const { return touching.n + at_forbidden.n + no_cell.n + of_input.n; }
    size_t past = 0; // its simplices past max_tol
};
/// The folds left on the front at the end of a run: edges in 3D, vertices in 2D.
struct FoldCounts
{
    /// All front simplices at it are surfaces of the input mesh: the fold is the input's own.
    size_t on_input = 0;
    size_t at_forbidden = 0; // the others that reachable_folds() leaves out
    size_t others = 0; // those that reachable_folds() counts
};
struct RoundLog
{
    FrontCounts front; // after Growth; not read after an undone pass from I
    size_t folds = 0, folds_after = 0; // after Growth and after the remeshing, those left out too
    std::string first_pass = "-"; // of a pass from I: kept, or undone and by what
    bool done = false;
    double t_grow = 0, t_exit = 0, t_remesh = 0; // seconds
};
void log_round(int round, const RoundLog& r, int dim);
/// The last line of a run: the vertices off the level set, those left out, and the folds.
std::string
faults_left(const FrontCounts& front, const FoldCounts& folds, double tau, bool converged);
/// Warns of the faults left that the last line does not give, and if no cell was claimed.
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
/// Per entry of offsets, its output tags for simwild::add_tags(); adds those the mesh lacks.
template <class Mesh>
std::vector<std::set<int64_t>> output_tag_ids(Mesh& mesh, const Parameters& p)
{
    std::vector<std::set<int64_t>> ids;
    for (const Parameters::Offset& o : p.offsets) {
        ids.push_back(mesh.string_set_to_cell_tag(o.output_tags));
        for (const int64_t t : ids.back())
            if (mesh.m_overlay_tag_ids.count(t))
                log_and_throw_error(
                    "offsets[{}]: output_tags {} name the overlay {}; the offset keeps the "
                    "overlays "
                    "of the cells it covers, so name the background (ambient) or bodies",
                    ids.size() - 1,
                    o.output_tags,
                    mesh.m_tag_id_to_name.at(t));
        if (ids.back().count(simwild::kAmbient) && ids.back().size() > 1)
            log_and_throw_error(
                "offsets[{}]: output_tags {} name ambient beside a body tag; the background "
                "carries no tag but overlays",
                ids.size() - 1,
                o.output_tags);
    }
    return ids;
}

/// The tracked features that a selection names, joined by " ; ".
std::set<std::string> names_in_selection(const std::string& selection);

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
/// Writes the tracked features as json, by their number in the frames.
void write_features(
    const std::string& path,
    const TrackedFeatures& tf,
    const std::set<std::string>& forbid_names,
    const std::vector<std::array<size_t, 4>>& counts);

namespace grow_exact {

/// The sign of size - l; a d-simplex's size is 2 d |sigma| over the sum of its facets' volumes.
int size_sign(const std::array<Vector2r, 3>& tri, const Rational& l);
int size_sign(const std::array<Vector3r, 4>& tet, const Rational& l);

/// Whether the Z2 homology of a set of simplices, relative to those left out, is 0. x[d]: the
/// d-simplices, each with the places in x[d - 1] of its facets in the set; reduced in place.
bool acyclic(std::array<std::vector<std::vector<size_t>>, 4>& x);

} // namespace grow_exact

} // namespace wmtk::components::topological_growth
