// What the growth loops on triangle meshes (Growth2d.hpp) and tet meshes (Growth3d.hpp) share.
#pragma once

#include "LabelChangeTest.hpp"
#include "Parameters.h"
#include "TOpsGrowExact.hpp"
#include "TrackedFeatures.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace wmtk::components::topological_offset {

using label_change::detail::sorted;

// The fixed numbers of the method.

/// The passes from I that are undone at most; each halves the target length where it failed, so 12
/// take it from 4096 l to l. The pass after them is kept as it is.
constexpr size_t max_undone_passes = 12;
/// The sweeps of max_tol cuts in a round. They end by themselves, when one lowers the number of
/// front simplices past max_tol no more; this only bounds the round.
constexpr int max_sweeps = 100;
/// A round ends, and so do the cuts at a vertex; more vertices taken from queue 1 (per vertex of the
/// mesh) or more passes of cuts than this contradict that, and throw.
constexpr size_t max_pops_per_vertex = 100;
constexpr int max_cut_passes = 1000;
/// The accuracy, in units of tau, of the farthest point of an edge, which orders the cuts and
/// places a rise cut, and of the crossing of two level sets in a triangle, which places a vertex.
/// Whether a rule applies is decided exactly, without them.
constexpr double farthest_point_accuracy = .1;
constexpr double crossing_accuracy = 1e-3;
/// Above 1 by more than the rounding, so that no edge is split for its length at the start sizing.
constexpr double not_split_margin = 1.000001;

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

/// The offset's output tags, by id; throws on a name that is no tag.
std::set<int64_t> read_output_tags(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id);
/// EXPERIMENTAL_t_ops_allow_contact: an entry [t, name, "forbid"], t an output tag, forbids the
/// feature named; a pair of output tags lets O touch itself. Logs the entries it does not read.
void read_allow_contact(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id,
    const std::set<int64_t>& out_ids,
    bool& self_touch,
    std::set<std::string>& forbid_names);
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
