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

namespace wmtk::components::topological_offset {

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

/// The tracked features of EXPERIMENTAL_t_ops_grow, numbered in the order met and named as the grow
/// log prints them: the struct both meshes fill (TopoOffsetTriMesh::tracked_feature_*,
/// Growth2d; TopoOffsetTetMesh::tracked_feature_*, Growth3d), read from the tags with
/// `skip` (the bands' output tags) left out.
struct TrackedFeatures
{
    std::set<int64_t> skip;
    std::map<std::vector<int64_t>, int> ids;
    std::vector<std::string> names;
    std::vector<int> dims;
    /// Each simplex's feature, kept by its sorted vertices. A feature reads only the tags in the
    /// simplex's closed star, which a split carries to the pieces, so an entry stays true while
    /// only splits change the mesh; after a collapse or a swap the caller erases the entries of the
    /// faces of the cells removed and made.
    std::unordered_map<size_t, int, SimplexHash> of_v;
    std::unordered_map<std::array<size_t, 2>, int, SimplexHash> of_e;
    std::unordered_map<std::array<size_t, 3>, int, SimplexHash> of_f;
    std::unordered_map<std::array<size_t, 4>, int, SimplexHash> of_t;
};

// A feature's key is made of tag-id sets (a set is written as its size, then the ids; the outside
// of the mesh is the set {-1}).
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

/// A top cell's tag set (a triangle's in 2D, a tet's in 3D) without the skipped tags, sorted.
inline std::vector<int64_t> tf_cell_set(const TrackedFeatures& tf, const std::set<int64_t>& tags)
{
    std::vector<int64_t> s;
    for (const int64_t id : tags) {
        if (!tf.skip.count(id)) s.push_back(id);
    }
    return s; // sorted: a std::set
}

} // namespace wmtk::components::topological_offset
