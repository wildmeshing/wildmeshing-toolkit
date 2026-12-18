#pragma once

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace wmtk::components::topological_offset {

/// The tracked features of EXPERIMENTAL_t_ops_grow, numbered in the order met and named as the grow
/// log prints them: the struct both meshes fill (TopoOffsetTriMesh::tracked_feature_*,
/// TOpsGrow2d.cpp; TopoOffsetTetMesh::tracked_feature_*, TOpsGrow3d.cpp), read from the tags with
/// `skip` (the bands' output tags) left out.
struct TrackedFeatures
{
    std::set<int64_t> skip;
    std::map<std::vector<int64_t>, int> ids;
    std::vector<std::string> names;
    std::vector<int> dims;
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
