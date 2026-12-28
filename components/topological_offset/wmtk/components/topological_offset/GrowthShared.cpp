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
        if (output && i2 != tag_name_to_id.end() && out_ids.count(i2->second) > 0)
            self_touch = true;
        else
            unread += fmt::format(" [{}, {}, {}]", n1, n2, type);
    }
    if (!unread.empty())
        logger().warn(
            "\t[grow] entries not read (everything is allowed unless an entry [output tag, "
            "feature, \"forbid\"] forbids it; [output tag, output tag] lets the offset touch "
            "itself):{}",
            unread);
}

void log_round(const int round, const RoundLog& r, const int dim)
{
    const std::string front =
        r.front.vertices == 0
            ? "not read"
            : fmt::format(
                  "vertices {}, off the level set {}, left out {}, front edges{} past max_tol {}",
                  r.front.vertices,
                  r.front.off,
                  r.front.left_out,
                  dim == 3 ? " and triangles" : "",
                  r.front.past);
    logger().info(
        "\t[grow] round {}: front {}, fold {} after Growth {}, after remeshing {}, first pass {}, "
        "exit {}, seconds Growth {:.3f}, exit test {:.3f}, remeshing {:.3f}",
        round,
        front,
        dim == 3 ? "edges" : "vertices",
        r.folds,
        r.folds_after,
        r.first_pass,
        r.done ? "yes" : "no",
        r.t_grow,
        r.t_exit,
        r.t_remesh);
}

void warn_of_faults(
    const FrontCounts& front,
    const size_t folds,
    const size_t claimed,
    const int dim)
{
    if (claimed == 0) logger().warn("\t[grow] no offset was made: no cell was claimed");
    if (front.left_out > 0)
        logger().warn(
            "\t[grow] {} of {} front vertices cannot reach the level set on this mesh; the exit "
            "test leaves them out",
            front.left_out,
            front.vertices);
    if (front.off > 0)
        logger().warn(
            "\t[grow] {} of {} front vertices are off the level set. The exit test accepts that "
            "only where the mesh is at its smallest size: to refine further there, lower "
            "EXPERIMENTAL_t_ops_growth_termination_len (or min_sizing_scalar, if that limits it)",
            front.off,
            front.vertices);
    if (front.past > 0)
        logger().warn(
            "\t[grow] {} front edges{} have a point past max_tol",
            front.past,
            dim == 3 ? " and triangles" : "");
    if (folds > 0) logger().warn("\t[grow] {} folds are left on the front", folds);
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
