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
// plus random discs (balls), region b other discs, both manifold. Over 1455 2D and 283 3D seals,
// labelling a hole cell by the sign of dist(a) - dist(b) at its centroid, as the fill did until
// then, left a or b non-manifold in 180 and 66; the fill of tight_seal_geom (labels from the
// corners, the distances linear in each cell) with the mending at vertices where the two distances
// are equal leaves neither in any. Each mesh below is the smallest of its kind found.
namespace {

struct TestMesh
{
    int dim;
    std::vector<double> V; // dim coordinates per vertex
    std::vector<int64_t> cells; // dim + 1 vertices per cell
    std::vector<int> tag; // per cell: 0 ambient, 1 region a, 2 region b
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

/// 26 vertices, 46 triangles. The centroid sign pinched a and b at a vertex; so did the corners, at a
/// vertex where the two distances are equal (a and b touch there).
const TestMesh kTieTri{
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
        0.9164606516104276,
        0.826744736955711,
        0.5162215630048527,
        0.5896316449910859,
        0.42121059100882574,
        0.5444361978181061,
        0.34431596343798687,
        0.15687970831501163,
        0.16736437853228958,
        0.8357196343085507,
        0.9406289193089876,
        0.7888076979022826,
        0.27752453566703184,
        0.29242538093468085,
        0.7549005386546064,
        0.17716260188834676,
        0.3667456291797442,
        0.9918611432062765,
        0.06177503117005312,
        0.4043942114537129,
        0.73740985257113,
        0.7120543702392497,
        0.45664311792651724,
        0.6451218451166589,
        0.16136233752013263,
        0.4997826822033269,
        0.5814855624842423,
        0.9157383609375619,
        0.8622528479505409,
        0.4052049822508773,
        0.9331639256601705,
        0.17234876304779612,
        0.4914391619497782,
        0.6226912059893199,
        0.1676968502604611,
        0.269611432678149,
        0.055170123283583616,
        0.45850771712706984,
        0.40662431720247827,
        0.8510306747790692,
        0.7396429704386223,
        0.48601252787065397,
        0.8687973430707805,
        0.8672795747237698,
    },
    {
        22, 2,  0,  1,  7,  0,  12, 3,  2,  10, 7,  6,  12, 17, 3,  22, 8,  2,  8,  12, 2,  7,  11,
        6,  11, 19, 18, 11, 7,  1,  19, 11, 1,  7,  21, 0,  10, 21, 7,  23, 17, 12, 8,  23, 12, 16,
        8,  22, 16, 10, 6,  16, 21, 10, 11, 24, 6,  24, 11, 18, 15, 23, 8,  23, 15, 17, 15, 16, 6,
        16, 15, 8,  19, 9,  18, 9,  24, 18, 24, 9,  14, 3,  9,  1,  9,  19, 1,  13, 16, 22, 16, 13,
        21, 13, 22, 0,  21, 13, 0,  5,  24, 14, 24, 5,  6,  14, 25, 17, 17, 25, 3,  20, 5,  14, 20,
        14, 17, 15, 20, 17, 20, 15, 6,  5,  20, 6,  9,  4,  14, 4,  25, 14, 4,  9,  3,  25, 4,  3,
    },
    {
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 1, 1, 0, 0, 2, 0, 0, 1, 1, 0,
        0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 0, 1, 0, 0, 2, 0, 0, 1, 1, 1, 1,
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

/// 25 vertices, 100 tets. The corners pinch a and b at a vertex where the two distances are equal.
const TestMesh kTieTet{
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
        0.41703314850937645,
        0.35331564171126395,
        0.28965824369840665,
        0.41551378400986183,
        0.17658223096247794,
        0.4152231241109049,
        0.03784623498345541,
        0.46664029869022616,
        0.5948985519678465,
        0.9896049230220804,
        0.8982172343805581,
        0.737022222190914,
        0.9370368896318734,
        0.018622517785526926,
        0.4131488054261615,
        0.578239729384726,
        0.6957600149842806,
        0.025124827398682714,
        0.8159774791665463,
        0.081261271149915,
        0.5282880668793674,
        0.620242928317926,
        0.9269979117888673,
        0.5611664002725807,
        0.6469351968001359,
        0.32519926134415245,
        0.923525887655252,
        0.33527569874512364,
        0.11752954279863626,
        0.9119050029912775,
        0.4491805250653278,
        0.3959733340900834,
        0.4836442396794215,
        0.4342400196718923,
        0.5052831331219836,
        0.03660211514747591,
        0.16664932541161892,
        0.10330130268853255,
        0.09911738324576413,
        0.6221459444929667,
        0.9043090903519218,
        0.1634000819737157,
        0.8302291569461527,
        0.5717186163912559,
        0.29289957572674485,
        0.7765742449118302,
        0.5281330470701548,
        0.5675770507677145,
        0.7638427552469111,
        0.39578651866453196,
        0.2685586267439801,
    },
    {
        16, 15, 5,  7,  15, 10, 5,  4,  16, 15, 10, 5,  15, 16, 10, 18, 10, 17, 5,  1,  17, 16, 5,
        1,  17, 16, 10, 5,  16, 17, 10, 18, 16, 17, 3,  1,  17, 14, 3,  1,  17, 14, 16, 3,  20, 19,
        2,  0,  19, 20, 4,  0,  20, 10, 4,  0,  20, 10, 19, 4,  10, 20, 1,  0,  14, 12, 1,  0,  14,
        12, 3,  1,  12, 20, 2,  0,  21, 15, 6,  4,  10, 21, 19, 4,  15, 21, 10, 4,  21, 10, 19, 18,
        21, 15, 10, 18, 9,  14, 1,  0,  20, 9,  1,  0,  9,  12, 14, 0,  12, 9,  20, 0,  17, 9,  14,
        1,  9,  12, 24, 14, 9,  17, 10, 1,  20, 9,  10, 1,  24, 9,  14, 18, 9,  12, 20, 2,  12, 9,
        24, 2,  17, 9,  10, 18, 14, 9,  16, 18, 9,  17, 16, 18, 9,  17, 14, 16, 8,  20, 19, 2,  24,
        8,  19, 2,  8,  9,  20, 2,  9,  8,  24, 2,  8,  9,  24, 18, 10, 8,  19, 18, 8,  20, 10, 19,
        9,  8,  10, 18, 9,  8,  20, 10, 8,  21, 19, 18, 15, 11, 6,  7,  11, 15, 16, 7,  12, 11, 3,
        2,  11, 16, 3,  7,  13, 21, 6,  4,  21, 13, 19, 4,  13, 19, 4,  0,  19, 13, 2,  0,  13, 24,
        19, 2,  8,  13, 24, 19, 13, 8,  21, 19, 8,  13, 21, 18, 22, 12, 24, 2,  11, 22, 6,  2,  22,
        11, 12, 2,  22, 13, 6,  2,  13, 22, 24, 2,  22, 13, 21, 6,  22, 21, 15, 6,  11, 22, 15, 6,
        13, 22, 21, 18, 21, 22, 15, 18, 22, 8,  24, 18, 22, 13, 8,  18, 13, 22, 8,  24, 12, 23, 24,
        14, 23, 22, 12, 24, 23, 22, 11, 12, 23, 14, 16, 18, 23, 24, 14, 18, 23, 22, 24, 18, 12, 23,
        14, 3,  11, 23, 12, 3,  14, 23, 16, 3,  23, 11, 16, 3,  23, 11, 15, 16, 22, 23, 11, 15, 15,
        23, 16, 18, 22, 23, 15, 18, 10, 1,  4,  0,  5,  10, 1,  4,  16, 3,  7,  1,  5,  16, 7,  1,
        15, 5,  7,  4,  6,  15, 7,  4,  12, 3,  1,  2,  1,  12, 2,  0,  11, 6,  7,  2,  3,  11, 7,
        2,  6,  13, 4,  2,  13, 4,  2,  0,
    },
    {
        1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 1,
        1, 1, 1, 1, 2, 1, 1, 2, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 2, 0, 0, 0, 0, 0, 1,
        1, 1, 1, 1, 1, 1, 1, 1, 2, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2,
        2, 2, 0, 2, 2, 1, 1, 1, 1, 0, 2, 0, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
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
    DataMatrix<uint8_t> values = DataMatrix<uint8_t>::Zero(n, 3);
    for (Eigen::Index i = 0; i < n; ++i) {
        for (int c = 0; c < k; ++c) {
            cells.connectivity(i, c) = t.cells[size_t(i * k + c)];
        }
        values(i, t.tag[size_t(i)]) = 1;
    }
    MeshAttribute tags;
    tags.values = values;
    tags.labels = {"ambient", "a", "b"};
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

/// The number of vertices at which the region of cells `R` is not manifold, judged by its
/// boundary (the facets of one cell of R): in 2D a vertex with other than two boundary edges; in
/// 3D an end of a boundary edge in other than two boundary faces, or a vertex whose boundary faces
/// form more than one fan, joined through the edges at it.
size_t nonmanifold(const std::vector<std::vector<int64_t>>& R)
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
        return bad.size();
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
    return bad.size();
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

TEST_CASE("tight_seal_topo-mends-a-tie-2d", "[simwild][tight_seal]")
{
    check_seal(kTieTri);
}

TEST_CASE("tight_seal_topo-corners-not-centroid-3d", "[simwild][tight_seal]")
{
    check_seal(kCornersTet);
}

TEST_CASE("tight_seal_topo-mends-a-tie-3d", "[simwild][tight_seal]")
{
    check_seal(kTieTet);
}
