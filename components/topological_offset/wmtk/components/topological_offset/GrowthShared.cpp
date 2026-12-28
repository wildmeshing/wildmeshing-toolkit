#include "GrowthShared.hpp"

#include <wmtk/utils/Logger.hpp>

namespace wmtk::components::topological_offset {

std::set<int64_t> read_output_tags(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id)
{
    std::set<int64_t> out_ids;
    for (const std::string& name : p.offsets[0].output_tags) {
        const auto it = tag_name_to_id.find(name);
        if (it == tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: output tag {} is not a tag", name);
        }
        out_ids.insert(it->second);
    }
    return out_ids;
}

void read_allow_contact(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id,
    const std::set<int64_t>& out_ids,
    bool& self_touch,
    std::set<std::string>& forbid_names)
{
    std::string unread;
    for (const auto& [n1, n2, type] : p.t_ops_allow_contact) {
        const auto i1 = tag_name_to_id.find(n1);
        if (i1 == tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_allow_contact: unknown tag {}", n1);
        }
        if (type == "forbid") {
            if (out_ids.count(i1->second)) forbid_names.insert(n2);
            continue;
        }
        // The band may touch itself iff an entry pairs its output tags (a pair (x, x): x's
        // boundary may touch itself): two parts of the band merge.
        const auto i2 = tag_name_to_id.find(n2);
        bool read = false;
        if (i2 != tag_name_to_id.end()) {
            // The weld pair (output tag, selection) that EXPERIMENTAL_t_ops_no_march adds
            // (Parameters.h) says only that I is in O from the start, also when the output tag is
            // the selection itself. Read as a pair of two output tags it let the band touch
            // itself unasked (Uday 12-15: "self-contact should never be allowed, unless
            // explicitly asked"; MEASURED 12-15, m6 with output tag = selection "balls": the
            // log's "may touch itself: yes" with no contact entry, and the 40 balls' bands
            // merged). A self pair written in the config ("through" unless typed) still counts.
            if (type == "weld" && out_ids.count(i1->second) && n2 == p.offsets[0].selection) {
                read = true;
            } else {
                if (out_ids.count(i1->second) && out_ids.count(i2->second)) {
                    self_touch = true;
                    read = true;
                }
                // The pair (output tag, selection) that EXPERIMENTAL_t_ops_no_march adds itself
                // (Parameters.h): I is in O from the start, nothing to read.
                read = read || (out_ids.count(i1->second) && n2 == p.offsets[0].selection);
            }
        }
        if (!read) unread += fmt::format(" [{}, {}, {}]", n1, n2, type);
    }
    if (!unread.empty()) {
        logger().warn(
            "\t[grow] entries not read (everything is allowed unless an entry [band, feature, "
            "\"forbid\"] forbids it; [band, band] lets the band touch itself):{}",
            unread);
    }
}

double read_termination_len(const Parameters& p)
{
    const double l_term = p.t_ops_growth_termination_len;
    if (!(l_term > 0.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: EXPERIMENTAL_t_ops_growth_termination_len must be set (> 0)");
    return l_term;
}

int read_settle_level(const Parameters& p)
{
    const std::string& mark = p.settle_mark;
    const int settle_level = mark == "vertex" ? 0 : mark == "edge" ? 1 : mark == "face" ? 2 : -1;
    if (settle_level < 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: settle_mark is \"vertex\", \"edge\" or \"face\" in the "
            "growth loop, not \"{}\"; a growth config must set it (the default, "
            "\"vertex_edge\", is the offset loop's)",
            mark);
    return settle_level;
}

} // namespace wmtk::components::topological_offset
