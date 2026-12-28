#include "GrowthShared.hpp"

#include <wmtk/utils/VectorUtils.h>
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
        if (it == tag_name_to_id.end())
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: output tag {} is not a tag", name);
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
        const auto i1 = tag_name_to_id.find(n1), i2 = tag_name_to_id.find(n2);
        if (i1 == tag_name_to_id.end())
            log_and_throw_error("EXPERIMENTAL_t_ops_allow_contact: unknown tag {}", n1);
        const bool output = out_ids.count(i1->second) > 0;
        if (type == "forbid") {
            if (output) forbid_names.insert(n2);
            continue;
        }
        const bool both = output && i2 != tag_name_to_id.end() && out_ids.count(i2->second) > 0;
        // The pair (output tag, input tag) that EXPERIMENTAL_t_ops_no_march adds, as "weld", says
        // only that I is in O from the start, also if the output tag is the input's.
        const bool input = output && i2 != tag_name_to_id.end() && n2 == p.offsets[0].selection;
        if (both && !(input && type == "weld")) self_touch = true;
        if (!both && !input) unread += fmt::format(" [{}, {}, {}]", n1, n2, type);
    }
    if (!unread.empty())
        logger().warn(
            "\t[grow] entries not read (everything is allowed unless an entry [output tag, "
            "feature, \"forbid\"] forbids it; [output tag, output tag] lets the offset touch "
            "itself):{}",
            unread);
}

std::set<std::string> names_in_selection(const std::string& selection)
{
    std::set<std::string> names;
    for (size_t i = 0, j; i <= selection.size(); i = j + 3) {
        j = std::min(selection.find(" ; ", i), selection.size());
        names.insert(selection.substr(i, j - i));
    }
    return names;
}

void check_feature_names(
    const std::string& key,
    const TrackedFeatures& tf,
    const std::set<std::string>& names)
{
    for (const std::string& name : names)
        if (!vector_contains(tf.names, name))
            log_and_throw_error(
                "{}: no tracked feature is named '{}'; the features: {}",
                key,
                name,
                fmt::join(tf.names, " ; "));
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
    const std::set<std::string>& forbid_names,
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
             {"forbidden", {int(forbid_names.count(tf.names[i]))}}});
    std::ofstream(path) << features.dump(1) << "\n";
}

} // namespace wmtk::components::topological_offset
