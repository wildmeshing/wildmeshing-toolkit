// Run the production pure-BG relocation on a saved native mesh, preserving all MSH fields.
#include <mshio/mshio.h>
#include <fstream>
#include <iostream>
#include "../../components/prismatic_mesh/wmtk/components/prismatic_mesh/quality/background_optimizer.hpp"

namespace q = wmtk::components::prismatic_mesh::quality;
namespace n = q::native;

q::Json statistics(const n::Mesh& m)
{
    const std::map<int, std::string> regions{{1, "input"}, {2, "shell"}, {3, "background"}};
    const std::map<int, std::string> types{{4, "tet"}, {6, "prism"}, {7, "pyramid"}};
    std::map<std::pair<int, int>, std::vector<double>> groups;
    for (const auto& c : m.cells) groups[{c.region, c.type}].push_back(c.energy);
    q::Json result = q::Json::object();
    for (auto& [key, a] : groups) {
        std::sort(a.begin(), a.end());
        const double p = .95 * (a.size() - 1);
        const size_t lo = size_t(std::floor(p)), hi = size_t(std::ceil(p));
        result[regions.at(key.first) + "_" + types.at(key.second)] = {
            {"count", a.size()},
            {"maximum", a.back()},
            {"minimum", a.front()},
            {"p95", a[lo] + (p - lo) * (a[hi] - a[lo])},
            {"mean", double(std::accumulate(a.begin(), a.end(), 0.L) / a.size())},
            {"over_100", std::count_if(a.begin(), a.end(), [](double e) { return e > 100; })}};
    }
    return result;
}

int main(int argc, char** argv)
{
    try {
        if (argc != 6)
            throw std::runtime_error(
                "Usage: smooth_bg source.msh destination.msh report.json thickness "
                "input_mean_edge");
        const auto start = std::chrono::steady_clock::now();
        auto spec = mshio::load_msh(argv[1]);
        n::Mesh m;
        std::unordered_map<size_t, size_t> row;
        for (const auto& b : spec.nodes.entity_blocks) {
            if (b.parametric) throw std::runtime_error("Parametric nodes unsupported");
            for (size_t i = 0; i < b.tags.size(); ++i) {
                row.emplace(b.tags[i], m.p.size());
                m.p.emplace_back(b.data[3 * i], b.data[3 * i + 1], b.data[3 * i + 2]);
            }
        }
        const size_t nv = m.p.size();
        m.initial = m.base = m.p;
        m.original_n = nv;
        m.input.assign(nv, false);
        m.outer.assign(nv, false);
        m.fixed_vertices.assign(nv, false);
        // No height constraints on pure BG points; every material/input vertex is fixed below.
        m.thickness.assign(nv, NAN);
        m.radius.assign(nv, 0);
        m.sizing.assign(nv, 1);
        m.correspondence.assign(nv, -1);
        m.lo = m.hi = m.p.at(0);
        for (const auto& p : m.p) {
            m.lo = m.lo.cwiseMin(p);
            m.hi = m.hi.cwiseMax(p);
        }
        bool labels_found = false;
        for (const auto& f : spec.node_data)
            if (!f.header.string_tags.empty() && f.header.string_tags[0] == "labels") {
                labels_found = true;
                for (const auto& e : f.entries) m.input.at(row.at(e.tag)) = e.data.at(0) == 1;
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
        if (!labels_found || !has_shell || !has_input)
            throw std::runtime_error("Missing vertex/cell region attributes");
        std::vector<size_t> element_tags;
        for (const auto& b : spec.elements.entity_blocks) {
            if (b.entity_dim != 3) continue;
            if (b.element_type != 4 && b.element_type != 6 && b.element_type != 7)
                throw std::runtime_error("Unexpected native cell type");
            const size_t nc = mshio::nodes_per_element(b.element_type);
            for (size_t i = 0; i < b.num_elements_in_block; ++i) {
                const auto tag = b.data[i * (nc + 1)];
                n::Cell c;
                c.type = b.element_type;
                c.region = input.count(tag) ? 1 : shell.count(tag) ? 2 : 3;
                for (size_t j = 0; j < nc; ++j) c.v.push_back(row.at(b.data[i * (nc + 1) + j + 1]));
                if (!std::isfinite(n::quality(m.p, c)))
                    throw std::runtime_error("Invalid initial native cell");
                element_tags.push_back(tag);
                m.cells.push_back(std::move(c));
            }
        }
        m.rebuild();
        q::Rules rules;
        {
            const auto faces = q::faces_of(m.cells);
            for (const auto& [key, f] : faces)
                if (f.b == size_t(-1))
                    for (size_t v : f.v) m.outer[v] = true;
            rules = q::Rules(m, faces);
        }
        const double h = std::stod(argv[4]), mean = std::stod(argv[5]);
        const double length = std::max(h, .25 * mean);
        q::MixedReference reference(m, h, length, {});
        const auto before = statistics(m);
        std::cout << "Loaded " << nv << " vertices, " << m.cells.size()
                  << " cells; starting production pure-BG relocation" << std::endl;
        const auto relocation = q::relocate_background_quality(m, rules, reference, 18, 0);
        const auto after = statistics(m);
        size_t moved = 0;
        double max_displacement = 0;
        for (size_t v = 0; v < nv; ++v) {
            const double distance = (m.p[v] - m.initial[v]).norm();
            moved += distance > 0;
            max_displacement = std::max(max_displacement, distance);
            if ((m.input[v] || m.shell[v] || m.outer[v]) && m.p[v] != m.initial[v])
                throw std::runtime_error("Input, shell or exterior point moved");
        }
        for (auto& b : spec.nodes.entity_blocks)
            for (size_t i = 0; i < b.tags.size(); ++i)
                for (int d = 0; d < 3; ++d) b.data[3 * i + d] = m.p.at(row.at(b.tags[i]))[d];
        mshio::Data energy;
        energy.header.string_tags = {"AMIPS_native"};
        energy.header.real_tags = {0};
        energy.header.int_tags = {0, 1, int(m.cells.size())};
        for (size_t i = 0; i < m.cells.size(); ++i) {
            mshio::DataEntry e;
            e.tag = element_tags[i];
            e.data = {m.cells[i].energy};
            energy.entries.push_back(std::move(e));
        }
        spec.element_data.push_back(std::move(energy));
        mshio::save_msh(argv[2], spec);
        const double seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        q::Json report{
            {"source", argv[1]},
            {"output", argv[2]},
            {"method", "Production relocate_background_quality; smoothing only, no remeshing"},
            {"thickness", h},
            {"input_mean_edge", mean},
            {"base_length", length},
            {"target", 18},
            {"thickness_weight_on_bg", 0},
            {"before", before},
            {"after", after},
            {"relocation", relocation},
            {"moved_vertices", moved},
            {"maximum_displacement", max_displacement},
            {"shell_and_input_and_exterior_exactly_fixed", true},
            {"connectivity_and_region_tags_preserved", true},
            {"wall_seconds_including_io", seconds}};
        std::ofstream out(argv[3]);
        out << std::setw(2) << report << '\n';
        if (!out) throw std::runtime_error("Cannot write report");
        std::cout << "Before: " << before.dump() << "\nAfter: " << after.dump()
                  << "\nMoved vertices: " << moved << "; wall seconds: " << seconds << std::endl;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
