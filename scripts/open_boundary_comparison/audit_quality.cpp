// Audit saved native cells using the production quality evaluator (no tetrahedralization).
#include <mshio/mshio.h>
#include <fstream>
#include <iostream>
#include <unordered_set>
#include "../../components/prismatic_mesh/wmtk/components/prismatic_mesh/quality/native_mixed.hpp"

namespace native = wmtk::components::prismatic_mesh::quality::native;

int main(int argc, char** argv)
{
    try {
        if (argc != 3) throw std::runtime_error("Usage: audit_quality input.msh output.json");
        const auto spec = mshio::load_msh(argv[1]);
        std::vector<native::V> points;
        std::unordered_map<size_t, size_t> row;
        for (const auto& b : spec.nodes.entity_blocks)
            for (size_t i = 0; i < b.tags.size(); ++i) {
                row.emplace(b.tags[i], points.size());
                points.emplace_back(b.data[3 * i], b.data[3 * i + 1], b.data[3 * i + 2]);
            }
        std::unordered_set<size_t> shell, input;
        bool has_shell = false, has_input = false;
        for (const auto& f : spec.element_data) {
            if (f.header.string_tags.empty()) continue;
            const auto& name = f.header.string_tags[0];
            if (name != "offset_tag" && name != "tag_0") continue;
            auto& selected = name == "offset_tag" ? shell : input;
            if (name == "offset_tag")
                has_shell = true;
            else
                has_input = true;
            for (const auto& e : f.entries)
                if (e.data.at(0) == 1) selected.insert(e.tag);
        }
        if (!has_shell || !has_input) throw std::runtime_error("Missing region attributes");
        std::map<std::pair<int, int>, std::vector<double>> energies;
        size_t count = 0;
        for (const auto& b : spec.elements.entity_blocks) {
            if (b.entity_dim != 3) continue;
            if (b.element_type != 4 && b.element_type != 6 && b.element_type != 7)
                throw std::runtime_error("Unexpected native cell type");
            const size_t n = mshio::nodes_per_element(b.element_type);
            for (size_t i = 0; i < b.num_elements_in_block; ++i) {
                const auto tag = b.data[i * (n + 1)];
                native::Cell c;
                c.type = b.element_type;
                c.region = input.count(tag) ? 1 : shell.count(tag) ? 2 : 3;
                for (size_t j = 0; j < n; ++j) c.v.push_back(row.at(b.data[i * (n + 1) + j + 1]));
                const double e = native::quality(points, c, 4);
                if (!std::isfinite(e) || !(c.minimum > 0))
                    throw std::runtime_error(
                        "Invalid native cell, element tag " + std::to_string(tag));
                energies[{c.region, c.type}].push_back(e);
                ++count;
            }
        }
        const std::map<int, std::string> regions{{1, "input"}, {2, "shell"}, {3, "background"}};
        const std::map<int, std::string> types{{4, "tet"}, {6, "prism"}, {7, "pyramid"}};
        native::Json stats = native::Json::object();
        for (auto& [key, values] : energies) {
            std::sort(values.begin(), values.end());
            const double position = .95 * (values.size() - 1);
            const size_t lo = size_t(std::floor(position)), hi = size_t(std::ceil(position));
            const long double sum = std::accumulate(values.begin(), values.end(), 0.L);
            stats[regions.at(key.first) + "_" + types.at(key.second)] = {
                {"count", values.size()},
                {"minimum", values.front()},
                {"maximum", values.back()},
                {"mean", double(sum / values.size())},
                {"p95", values[lo] + (position - lo) * (values[hi] - values[lo])}};
        }
        native::Json report{
            {"source", argv[1]},
            {"points", points.size()},
            {"cells", count},
            {"definition",
             "Production native::quality, order-4 quadrature; AMIPS, not AMIPS^3; ideal=3"},
            {"percentile", "Linear interpolation at 0.95*(count-1)"},
            {"all_native_jacobians_positive", true},
            {"statistics", stats}};
        std::ofstream out(argv[2]);
        out << std::setw(2) << report << '\n';
        if (!out) throw std::runtime_error("Could not write audit report");
        std::cout << std::setw(2) << stats << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
