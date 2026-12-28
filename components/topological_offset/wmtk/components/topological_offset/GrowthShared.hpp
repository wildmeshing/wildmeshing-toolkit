#pragma once

#include "Parameters.h"
#include "TOpsGrowExact.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>

namespace wmtk::components::topological_offset {

// 12-16 night, exact: a hash of a simplex's sorted vertices, for the feature memo and the
// band maps of t_ops_grow(), which are read by find, written by emplace or [] and erased, never
// walked in order, so a hashed map answers every read as the ordered one did. MEASURED (macOS
// sample, n37 wall, round 1 R3b): 44% of the pass in the ordered maps' lookups.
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

// "The loop takes the vertices of Q1, and those of Q2, by the smallest f first, compared exactly
// through f^2, which is rational at a vertex, then by the vertex index" (main.tex,
// Implementation).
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

} // namespace wmtk::components::topological_offset
