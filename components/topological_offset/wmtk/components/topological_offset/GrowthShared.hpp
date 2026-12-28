#pragma once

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

// A hash of a simplex's sorted vertices, for the feature memo and the other maps that are read by
// find, written by emplace or [] and erased, never walked in order, so a hashed map answers every
// read as an ordered one would. Why: the ordered maps' lookups were 44 % of a collapse pass.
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

// Q1 and Q2 take the smallest f first, compared exactly through f^2 (rational at a vertex), then
// the vertex id.
using Key = std::pair<Rational, size_t>; // (f^2, index)
struct QueueOrder
{
    bool operator()(const Key& x, const Key& y) const
    {
        return grow_exact::f_order_less(x.first, int64_t(x.second), y.first, int64_t(y.second));
    }
};

// The entry's output tags, by id (Parameters::Offset::output_tags); throws on a name that is no
// tag.
std::set<int64_t> read_output_tags(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id);
// EXPERIMENTAL_t_ops_allow_contact: an entry [t, name, "forbid"], t an output tag, forbids the
// feature named; a pair of output tags lets O touch itself. Logs the entries it does not read.
void read_allow_contact(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id,
    const std::set<int64_t>& out_ids,
    bool& self_touch,
    std::set<std::string>& forbid_names);
// EXPERIMENTAL_t_ops_growth_termination_len, which must be set (> 0).
double read_termination_len(const Parameters& p);
// settle_mark: 0 "vertex", 1 "edge", 2 "face"; throws on anything else.
int read_settle_level(const Parameters& p);

// A cell of a frame of Growth, by the rows of its vertices: its label (1 in I, 2 in the rest of O,
// 0 off O), whether the tags forbid it, and its tracked feature.
struct FrameCell
{
    std::vector<int> vertices;
    int label;
    bool forbidden;
    int feature;
};
// Writes the frame: point data f; cell data band (the label), forbidden, dim, feature.
void write_growth_frame(
    const std::string& path,
    const Eigen::MatrixXd& V,
    const Eigen::VectorXd& f,
    const std::vector<FrameCell>& cells);
// The tracked features, by their number (the frames' feature), as json: name, dimension, numbers of
// vertices, edges, faces and tets, and whether the feature is forbidden.
void write_features(
    const std::string& path,
    const TrackedFeatures& tf,
    const std::vector<char>& forbidden,
    const std::vector<std::array<size_t, 4>>& counts);

} // namespace wmtk::components::topological_offset
