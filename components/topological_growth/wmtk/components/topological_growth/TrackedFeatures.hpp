#pragma once

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace wmtk::components::topological_growth {

/// A hash of a simplex's sorted vertices, for maps that are only looked up, never walked in order.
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

/// The tracked features, numbered in the order met, read from the input's tags.
struct TrackedFeatures
{
    std::map<std::vector<int64_t>, int> ids;
    std::vector<std::string> names;
    std::vector<int> dims;
    /// Each simplex's feature by its sorted vertices. It reads only the tags of the closed star,
    /// which splits carry over: entries hold until the remeshing; then the caller empties the maps.
    std::unordered_map<size_t, int, SimplexHash> of_v;
    std::unordered_map<std::array<size_t, 2>, int, SimplexHash> of_e;
    std::unordered_map<std::array<size_t, 3>, int, SimplexHash> of_f;
    std::unordered_map<std::array<size_t, 4>, int, SimplexHash> of_t;
};

// A feature's key: tag-id sets, each as its size then the ids; the outside is {-1}.
using FKey = std::vector<int64_t>;
inline void put_set(FKey& key, const std::vector<int64_t>& s)
{
    key.push_back(int64_t(s.size()));
    key.insert(key.end(), s.begin(), s.end());
}

inline std::string tf_set_name(
    const std::map<int64_t, std::string>& id_to_name,
    const std::vector<int64_t>& s)
{
    if (s.size() == 1 && s[0] == -1) return "outside";
    if (s.empty()) return "untagged";
    std::vector<std::string> ns;
    for (const int64_t id : s) {
        const auto it = id_to_name.find(id);
        ns.push_back(it == id_to_name.end() ? std::to_string(id) : it->second);
    }
    std::sort(ns.begin(), ns.end());
    return fmt::format("{}", fmt::join(ns, "+"));
}

inline std::string tf_names_of(
    const std::map<int64_t, std::string>& id_to_name,
    const std::set<std::vector<int64_t>>& sets,
    const char* sep)
{
    std::vector<std::string> ns;
    for (const auto& s : sets) ns.push_back(tf_set_name(id_to_name, s));
    std::sort(ns.begin(), ns.end());
    return fmt::format("{}", fmt::join(ns, sep));
}

/// The feature with this key, numbered (and named by `name`) when first met.
inline int
tf_id(TrackedFeatures& tf, const FKey& key, const int dim, const std::function<std::string()>& name)
{
    const auto it = tf.ids.find(key);
    if (it != tf.ids.end()) return it->second;
    const int id = int(tf.names.size());
    tf.ids.emplace(key, id);
    tf.names.push_back(name());
    tf.dims.push_back(dim);
    return id;
}

inline std::vector<int64_t> tf_cell_set(const std::set<int64_t>& tags)
{
    return {tags.begin(), tags.end()};
}

} // namespace wmtk::components::topological_growth
