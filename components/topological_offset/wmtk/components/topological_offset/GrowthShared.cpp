#include "GrowthShared.hpp"

#include <paraviewo/VTUWriter.hpp>
#include <wmtk/utils/Logger.hpp>

#include <fstream>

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
        // O may touch itself iff an entry pairs its output tags (a pair (x, x): x's boundary may
        // touch itself): two parts of O merge.
        const auto i2 = tag_name_to_id.find(n2);
        bool read = false;
        if (i2 != tag_name_to_id.end()) {
            // The pair (output tag, selection) that EXPERIMENTAL_t_ops_no_march adds says only that
            // I is in O from the start, also when the output tag is the selection itself; it does
            // not let O touch itself. Self-contact only when asked: a self pair written in the
            // config ("through" unless typed) still counts.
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

void write_growth_frame(
    const std::string& path,
    const Eigen::MatrixXd& V,
    const Eigen::VectorXd& f,
    const std::vector<FrameCell>& cells)
{
    using paraviewo::CellType;
    const std::array<CellType, 4> types{
        {CellType::Vertex, CellType::Line, CellType::Triangle, CellType::Tetrahedron}};
    std::vector<paraviewo::CellElement> elements;
    Eigen::MatrixXd data(cells.size(), 4);
    for (size_t i = 0; i < cells.size(); ++i) {
        const FrameCell& c = cells[i];
        const size_t dim = c.vertices.size() - 1;
        elements.push_back({c.vertices, types[dim]});
        data.row(i) << c.label, c.forbidden, dim, c.feature;
    }
    paraviewo::VTUWriter writer;
    writer.add_field("f", f);
    writer.add_cell_field("band", data.col(0));
    writer.add_cell_field("forbidden", data.col(1));
    writer.add_cell_field("dim", data.col(2));
    writer.add_cell_field("feature", data.col(3));
    writer.write_mesh(path, V, elements);
}

void write_features(
    const std::string& path,
    const TrackedFeatures& tf,
    const std::vector<char>& forbidden,
    const std::vector<std::array<size_t, 4>>& counts)
{
    nlohmann::json features = nlohmann::json::array();
    for (size_t i = 0; i < tf.names.size(); ++i)
        features.push_back(
            {{"id", i},
             {"name", tf.names[i]},
             {"dim", tf.dims[i]},
             {"vertices", counts[i][0]},
             {"edges", counts[i][1]},
             {"faces", counts[i][2]},
             {"tets", counts[i][3]},
             {"forbidden", {int(forbidden[i])}}});
    std::ofstream(path) << features.dump(1) << "\n";
}

} // namespace wmtk::components::topological_offset
