#include "GrowthShared.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <paraviewo/VTUWriter.hpp>
#include <wmtk/utils/Logger.hpp>

#include <cmath>
#include <fstream>
#include <numeric>

namespace wmtk::components::topological_offset {

std::vector<size_t> entry_groups(
    const size_t n,
    const std::map<size_t, std::vector<size_t>>& shared)
{
    std::vector<size_t> group(n);
    std::iota(group.begin(), group.end(), size_t(0));
    for (const auto& [v, entries] : shared)
        for (const size_t k : entries) {
            const size_t a = group[entries[0]], b = group[k];
            std::replace(group.begin(), group.end(), std::max(a, b), std::min(a, b));
        }
    return group;
}

bool may_touch_itself(const Parameters& p)
{
    const size_t n = p.offsets.size();
    std::set<std::pair<size_t, size_t>> touch; // the entries of offsets (j, k), j <= k
    for (const auto& [n1, n2, type] : p.t_ops_allow_contact)
        for (size_t j = 0; j < n && type != "forbid"; ++j)
            for (size_t k = 0; k < n; ++k)
                if (p.offsets[j].output_tags.count(n1) && p.offsets[k].output_tags.count(n2))
                    touch.insert(std::minmax(j, k));
    if (!touch.empty() && touch.size() < n * (n + 1) / 2)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_allow_contact: whether offsets may touch holds for the whole run; "
            "list [output tag, output tag] for every entry of offsets and every two, or for none");
    return !touch.empty();
}

std::set<std::string> read_forbidden(
    const Parameters& p,
    const std::map<std::string, int64_t>& tag_name_to_id)
{
    const std::vector<Parameters::Offset>& offsets = p.offsets;
    const auto output = [&](const std::string& name) {
        return std::any_of(offsets.begin(), offsets.end(), [&](const Parameters::Offset& o) {
            return o.output_tags.count(name) > 0;
        });
    };
    std::vector<std::set<std::string>> names(offsets.size()); // per entry
    std::string unread;
    for (const auto& [n1, n2, type] : p.t_ops_allow_contact) {
        if (!tag_name_to_id.count(n1))
            log_and_throw_error("EXPERIMENTAL_t_ops_allow_contact: unknown tag {}", n1);
        if (type == "forbid") {
            for (size_t k = 0; k < offsets.size(); ++k)
                if (offsets[k].output_tags.count(n1)) names[k].insert(n2);
        } else if (!output(n1) || !output(n2)) {
            unread += fmt::format(" [{}, {}]", n1, n2);
        }
    }
    if (!unread.empty())
        logger().warn(
            "\t[grow] entries not read (everything is allowed unless an entry [output tag, "
            "feature, \"forbid\"] forbids it; [output tag, output tag] lets the offset touch "
            "itself):{}",
            unread);
    for (size_t k = 1; k < offsets.size(); ++k) {
        std::vector<std::string> one; // of one of the two entries only
        std::set_symmetric_difference(
            names[0].begin(),
            names[0].end(),
            names[k].begin(),
            names[k].end(),
            std::back_inserter(one));
        if (!one.empty())
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_allow_contact: the forbidden features hold for the whole run, "
                "but only one of offsets[0] and offsets[{}] forbids: {}; list them for the output "
                "tags of both",
                k,
                fmt::join(one, " ; "));
    }
    return names[0];
}

bool CutPoints::has_near(const Vector3d& x) const
{
    const Cube c = cube(x);
    for (int64_t i = c[0] - 1; i <= c[0] + 1; ++i)
        for (int64_t j = c[1] - 1; j <= c[1] + 1; ++j)
            for (int64_t k = c[2] - 1; k <= c[2] + 1; ++k) {
                const auto it = m_cubes.find(Cube{{i, j, k}});
                if (it == m_cubes.end()) continue;
                for (const Vector3d& p : it->second)
                    if ((p - x).norm() < m_l) return true;
            }
    return false;
}

CutPoints::Cube CutPoints::cube(const Vector3d& p) const
{
    Cube c;
    for (int i = 0; i < 3; ++i) c[size_t(i)] = int64_t(std::floor(p[i] / m_l));
    return c;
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
                  r.front.left_out(),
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

// The exit test accepts a vertex off the level set only where the mesh is at its smallest size.
std::string faults_left(
    const FrontCounts& front,
    const FoldCounts& folds,
    const double tau,
    const bool converged)
{
    const auto out = [&](const FrontCounts::LeftOut& x, const std::string& why) {
        return fmt::format("{} {} (farthest {:.3g} tol)", x.n, why, x.farthest / tau);
    };
    return fmt::format(
        "{} of {} front vertices off the level set{} (farthest {:.3g} tol); left out: {}, {}, {}, "
        "{}; folds: {} on the input, {} at a forbidden region, {} others",
        front.off,
        front.vertices,
        converged && front.off > 0 ? " where the mesh is at its smallest size" : "",
        front.farthest_off / tau,
        out(front.touching, "where the offset would touch itself"),
        out(front.at_forbidden, "at a forbidden region"),
        out(front.no_cell, "with no allowed cell left"),
        out(front.of_input, "on the input"),
        folds.on_input,
        folds.at_forbidden,
        folds.others);
}

void warn_of_faults(
    const FrontCounts& front,
    const FoldCounts& folds,
    const size_t claimed,
    const int dim)
{
    if (claimed == 0) logger().warn("\t[grow] no offset was made: no cell was claimed");
    if (front.left_out() > 0)
        logger().warn(
            "\t[grow] {} of {} front vertices cannot reach the level set on this mesh; the exit "
            "test leaves them out",
            front.left_out(),
            front.vertices);
    if (front.past > 0)
        logger().warn(
            "\t[grow] {} front edges{} have a point past max_tol",
            front.past,
            dim == 3 ? " and triangles" : "");
    if (folds.at_forbidden + folds.others > 0)
        logger().warn(
            "\t[grow] {} folds are left on the front, those on the input not counted; {} of them "
            "are at a forbidden region",
            folds.at_forbidden + folds.others,
            folds.at_forbidden);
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
