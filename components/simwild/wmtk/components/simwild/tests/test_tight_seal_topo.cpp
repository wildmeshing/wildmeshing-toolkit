#include <catch2/catch_test_macros.hpp>

#include <wmtk/MeshData.hpp>
#include <wmtk/components/simwild/simwild.hpp>

#include <algorithm>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <vector>

using namespace wmtk;
using namespace wmtk::components::simwild;

// tight_seal_topo fills each hole between regions a and b with the two, each cell taking the
// nearer region (seal_connected_components). These meshes come from a randomized check (11-28):
// Delaunay meshes of random points in the unit square (cube), region a a frame around every hole
// plus random discs (balls), region b other discs, both manifold. Labelling a hole cell by the
// sign of dist(a) - dist(b) at its centroid, as the fill did until then, left a or b non-manifold;
// the fill of tight_seal_geom (labels from the corners, the distances linear in each cell) does
// not on these two, each the smallest of its kind found. The fill can still leave a region
// non-manifold at a vertex where the two distances are equal: the march warns there and leaves it
// (no mending since 2026-12-01).
namespace {

struct TestMesh
{
    int dim;
    std::vector<double> V; // dim coordinates per vertex
    std::vector<int64_t> cells; // dim + 1 vertices per cell
    std::vector<int> tag; // per cell: its label's index, 0 ambient, 1 region a, 2 region b; 3 both
                          // a and b (an overlap) when the labels are the default
    std::vector<std::string> labels = {"ambient", "a", "b"};
};

/// 18 vertices, 30 triangles. The centroid sign labelled a hole triangle against all its corners:
/// a and b alternated around a vertex.
const TestMesh kCornersTri{
    2,
    {
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        1.0,
        1.0,
        1.0,
        0.6951690404808487,
        0.7438871117497502,
        0.7858555248934801,
        0.3529991671289693,
        0.30981966058123434,
        0.9584547310548187,
        0.789542308868463,
        0.533227367654321,
        0.1753388391409868,
        0.169153392935793,
        0.13204261090995817,
        0.477603832225449,
        0.4259907445696145,
        0.1930862904179872,
        0.26912698589978634,
        0.8030017133078575,
        0.7014008188124056,
        0.3846182714403409,
        0.8112232304695189,
        0.5258890631060916,
        0.07614643114213049,
        0.629800159541816,
        0.20365458220760924,
        0.4487885384214719,
        0.9668314875438747,
        0.1823948778853114,
        0.9485982123320277,
        0.9133755192071303,
    },
    {
        1, 10, 0,  6,  3,  2, 3,  16, 1,  16, 10, 1,  8,  9,  0,  10, 8,  0,  14, 2,  0,  9,  14,
        0, 11, 4,  6,  11, 6, 2,  14, 11, 2,  5,  13, 12, 13, 5,  16, 10, 5,  12, 16, 5,  10, 7,
        4, 12, 13, 7,  12, 7, 13, 4,  13, 17, 4,  6,  17, 3,  4,  17, 6,  17, 16, 3,  17, 13, 16,
        4, 15, 12, 11, 15, 4, 15, 10, 12, 15, 14, 9,  15, 11, 14, 8,  15, 9,  15, 8,  10,
    },
    {
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 2, 0, 0, 2, 0, 1,
    }};

/// 19 vertices, 68 tets. The centroid sign pinched a and b at two vertices; the corners do not.
const TestMesh kCornersTet{
    3,
    {
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
        1.0,
        0.0,
        0.0,
        1.0,
        0.0,
        1.0,
        0.0,
        1.0,
        0.0,
        0.0,
        1.0,
        1.0,
        1.0,
        1.0,
        0.0,
        1.0,
        1.0,
        1.0,
        0.31119146312324664,
        0.11388230048329928,
        0.2644953342965286,
        0.2406670906517826,
        0.18257170943080359,
        0.10764814940369327,
        0.14790621456304176,
        0.7332426838483391,
        0.3317795105744774,
        0.1344537191195665,
        0.138045996257259,
        0.22732782007170305,
        0.22661476287477678,
        0.11637733736769817,
        0.42858459859620257,
        0.7714443635662216,
        0.4454627675598247,
        0.11909646857876166,
        0.20953354332928675,
        0.8273624741661251,
        0.32092567302500097,
        0.21948743532795745,
        0.7692171638393912,
        0.16769014173989483,
        0.6557197671949346,
        0.08571750071857642,
        0.6968100621665837,
        0.8101041517905515,
        0.7471176977963828,
        0.7972977277939031,
        0.6881318914828377,
        0.48255687341358455,
        0.06120145234048968,
    },
    {
        14, 10, 5,  4,  17, 14, 5,  7,  17, 14, 10, 5,  14, 17, 6,  7,  17, 13, 6,  2,  13, 17, 3,
        2,  14, 13, 17, 10, 10, 11, 1,  0,  9,  18, 2,  0,  13, 18, 6,  2,  18, 9,  4,  0,  18, 14,
        17, 6,  13, 18, 17, 6,  13, 18, 14, 17, 18, 13, 14, 10, 18, 8,  9,  2,  8,  18, 13, 2,  8,
        9,  2,  0,  8,  11, 9,  0,  18, 8,  13, 10, 11, 8,  9,  10, 15, 14, 6,  4,  18, 15, 6,  4,
        18, 15, 14, 6,  14, 15, 10, 4,  15, 18, 14, 10, 15, 18, 9,  4,  15, 10, 4,  0,  9,  15, 4,
        0,  8,  15, 9,  10, 15, 8,  18, 10, 8,  15, 18, 9,  15, 11, 10, 0,  11, 15, 9,  0,  15, 11,
        9,  10, 17, 16, 3,  1,  16, 8,  2,  0,  16, 13, 17, 3,  16, 13, 3,  2,  16, 8,  13, 2,  16,
        17, 5,  1,  13, 16, 17, 10, 12, 16, 1,  0,  16, 12, 8,  0,  11, 12, 1,  0,  8,  12, 11, 0,
        11, 12, 10, 1,  12, 8,  11, 10, 10, 12, 5,  1,  12, 16, 5,  1,  8,  12, 13, 10, 12, 16, 13,
        10, 12, 16, 8,  13, 12, 17, 10, 5,  12, 16, 17, 5,  16, 12, 17, 10, 5,  10, 1,  4,  10, 1,
        4,  0,  5,  17, 7,  1,  17, 3,  7,  1,  17, 6,  7,  2,  3,  17, 7,  2,  6,  14, 7,  4,  14,
        5,  7,  4,  6,  18, 4,  2,  18, 4,  2,  0,  1,  16, 2,  0,  16, 3,  1,  2,
    },
    {
        1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1,
        1, 1, 0, 1, 1, 1, 2, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1,
        1, 0, 1, 1, 0, 0, 0, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    }};

CellType cell_type(int dim)
{
    return dim == 2 ? CellType::Triangle : CellType::Tetrahedron;
}

MeshData mesh_data(const TestMesh& t)
{
    const int k = t.dim + 1;
    MeshData m;
    m.V = DataMatrix<double>::Zero(Eigen::Index(t.V.size() / size_t(t.dim)), 3);
    for (Eigen::Index v = 0; v < m.V.rows(); ++v) {
        for (int c = 0; c < t.dim; ++c) {
            m.V(v, c) = t.V[size_t(v * t.dim + c)];
        }
    }
    CellData& cells = m.cells[cell_type(t.dim)];
    const Eigen::Index n = Eigen::Index(t.cells.size() / size_t(k));
    cells.connectivity.resize(n, k);
    DataMatrix<uint8_t> values = DataMatrix<uint8_t>::Zero(n, Eigen::Index(t.labels.size()));
    for (Eigen::Index i = 0; i < n; ++i) {
        for (int c = 0; c < k; ++c) {
            cells.connectivity(i, c) = t.cells[size_t(i * k + c)];
        }
        if (t.tag[size_t(i)] == 3 && t.labels.size() == 3) {
            values(i, 1) = values(i, 2) = 1;
        } else {
            values(i, t.tag[size_t(i)]) = 1;
        }
    }
    MeshAttribute tags;
    tags.values = values;
    tags.labels = t.labels;
    cells.attributes["tags"] = tags;
    return m;
}

/// The cells of `m` that carry the tag `name`, as vertex lists.
std::vector<std::vector<int64_t>> region(const MeshData& m, const std::string& name)
{
    const CellData& cells = m.cells.count(CellType::Tetrahedron) > 0
                                ? m.cells.at(CellType::Tetrahedron)
                                : m.cells.at(CellType::Triangle);
    const MeshAttribute& tags = cells.attributes.at("tags");
    const auto column =
        std::find(tags.labels.begin(), tags.labels.end(), name) - tags.labels.begin();
    REQUIRE(size_t(column) < tags.labels.size());
    const DataMatrix<int64_t> values = tags.integers();
    std::vector<std::vector<int64_t>> out;
    for (Eigen::Index i = 0; i < cells.connectivity.rows(); ++i) {
        if (values(i, column) != 0) {
            const auto row = cells.connectivity.row(i);
            out.emplace_back(row.data(), row.data() + row.size());
        }
    }
    return out;
}

/// The vertices at which the region of cells `R` is not manifold, judged by its
/// boundary (the facets of one cell of R): in 2D a vertex with other than two boundary edges; in
/// 3D an end of a boundary edge in other than two boundary faces, or a vertex whose boundary faces
/// form more than one fan, joined through the edges at it.
std::set<int64_t> nonmanifold_vertices(const std::vector<std::vector<int64_t>>& R)
{
    std::map<std::vector<int64_t>, int> count;
    for (const auto& cell : R) {
        for (size_t j = 0; j < cell.size(); ++j) {
            std::vector<int64_t> facet;
            for (size_t c = 0; c < cell.size(); ++c) {
                if (c != j) {
                    facet.push_back(cell[c]);
                }
            }
            std::sort(facet.begin(), facet.end());
            ++count[facet];
        }
    }
    std::vector<std::vector<int64_t>> F;
    for (const auto& [facet, n] : count) {
        if (n == 1) {
            F.push_back(facet);
        }
    }
    std::set<int64_t> bad;
    if (!R.empty() && R.front().size() == 3) {
        std::map<int64_t, int> degree;
        for (const auto& e : F) {
            ++degree[e[0]];
            ++degree[e[1]];
        }
        for (const auto& [v, d] : degree) {
            if (d != 2) {
                bad.insert(v);
            }
        }
        return bad;
    }
    std::map<std::pair<int64_t, int64_t>, int> edges;
    std::map<int64_t, std::vector<size_t>> at;
    for (size_t i = 0; i < F.size(); ++i) {
        for (int a = 0; a < 3; ++a) {
            const int64_t x = F[i][a], y = F[i][(a + 1) % 3];
            ++edges[{std::min(x, y), std::max(x, y)}];
            at[F[i][a]].push_back(i);
        }
    }
    for (const auto& [e, n] : edges) {
        if (n != 2) {
            bad.insert(e.first);
            bad.insert(e.second);
        }
    }
    for (const auto& [v, faces] : at) {
        std::map<size_t, size_t> root;
        for (const size_t f : faces) {
            root[f] = f;
        }
        const auto find = [&](size_t f) {
            while (root[f] != f) {
                f = root[f] = root[root[f]];
            }
            return f;
        };
        std::map<int64_t, std::vector<size_t>> by_other;
        for (const size_t f : faces) {
            for (const int64_t w : F[f]) {
                if (w != v) {
                    by_other[w].push_back(f);
                }
            }
        }
        for (const auto& [w, fs] : by_other) {
            for (const size_t f : fs) {
                root[find(f)] = find(fs.front());
            }
        }
        std::set<size_t> roots;
        for (const size_t f : faces) {
            roots.insert(find(f));
        }
        if (roots.size() > 1) {
            bad.insert(v);
        }
    }
    return bad;
}

/// The number of vertices at which `R` is not manifold (nonmanifold_vertices).
size_t nonmanifold(const std::vector<std::vector<int64_t>>& R)
{
    return nonmanifold_vertices(R).size();
}

/// Seals the holes of `t` between a and b: both regions manifold before and after, every cell in
/// exactly one of them after (each hole is enclosed by a and b).
void check_seal(const TestMesh& t)
{
    const MeshMap meshes{{"m", mesh_data(t)}};
    REQUIRE(nonmanifold(region(meshes.at("m"), "a")) == 0);
    REQUIRE(nonmanifold(region(meshes.at("m"), "b")) == 0);
    const ComponentResult r = simwild(
        {{"operation", "tight_seal_topo"},
         {"input", {"m"}},
         {"tight_seal_tag_sets", nlohmann::json::array({nlohmann::json::array({"a", "b"})})}},
        meshes);
    const MeshData& out = r.first.at("mesh");
    const auto a = region(out, "a");
    const auto b = region(out, "b");
    CHECK(nonmanifold(a) == 0);
    CHECK(nonmanifold(b) == 0);
    CHECK(Eigen::Index(a.size() + b.size()) == out.cell(cell_type(t.dim)).connectivity.rows());
}

} // namespace

TEST_CASE("tight_seal_topo-corners-not-centroid-2d", "[simwild][tight_seal]")
{
    check_seal(kCornersTri);
}

TEST_CASE("tight_seal_topo-corners-not-centroid-3d", "[simwild][tight_seal]")
{
    check_seal(kCornersTet);
}
