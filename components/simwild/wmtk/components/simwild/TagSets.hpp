#pragma once

#include <cstdint>
#include <iterator>
#include <set>

namespace wmtk::components::simwild {

/**
 * The background as an operation names it: in a tag set an operation tests a cell against or
 * writes onto it (fill_holes_tags, tight_seal_tag_sets, replace_tags_out, ...), never stored on a
 * cell. simwild keeps the background as a cell with no body tag -- none at all, or overlays only
 * (overlay_tags) -- and these functions are the only places that rule is applied: is_ambient()
 * on the way in, add_tags() on the way out.
 */
constexpr int64_t kAmbient = -2;

/// Whether the cell is the background: it carries no tag but overlays.
inline bool is_ambient(const std::set<int64_t>& cell, const std::set<int64_t>& overlays)
{
    for (const int64_t t : cell)
        if (!overlays.count(t)) return false;
    return true;
}

/// Whether the cell carries every tag of `query`, kAmbient meaning the cell is the background.
inline bool has_tags(
    const std::set<int64_t>& cell,
    const std::set<int64_t>& query,
    const std::set<int64_t>& overlays)
{
    for (const int64_t t : query) {
        if (t == kAmbient ? !is_ambient(cell, overlays) : !cell.count(t)) return false;
    }
    return true;
}

/// Gives the cell the tags of `query`. kAmbient makes it the background: its body tags go, its
/// overlays stay. A body tag added to the background needs nothing removed, as the background is
/// stored as the absence of one.
inline void
add_tags(std::set<int64_t>& cell, const std::set<int64_t>& query, const std::set<int64_t>& overlays)
{
    if (query.count(kAmbient)) {
        for (auto it = cell.begin(); it != cell.end();)
            it = overlays.count(*it) ? std::next(it) : cell.erase(it);
    }
    for (const int64_t t : query)
        if (t != kAmbient) cell.insert(t);
}

/// Takes the tags of `query` from the cell. The background cannot be taken away -- only a body
/// tag given to the cell ends it -- so kAmbient removes nothing.
inline void remove_tags(std::set<int64_t>& cell, const std::set<int64_t>& query)
{
    for (const int64_t t : query)
        if (t != kAmbient) cell.erase(t);
}

} // namespace wmtk::components::simwild
