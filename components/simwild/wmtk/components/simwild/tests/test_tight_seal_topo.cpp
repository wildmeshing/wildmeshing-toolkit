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
// are equal leaves neither in any. Each of the first four meshes below (kCornersTri, kTieTri,
// kCornersTet, kTieTet) is the smallest of its kind found. The others come from randomized checks
// of 11-30 built the same way: kOverlapTieTri for resolve_overlaps (b's discs overlapping a), and
// kThreeColorTieTri / kThreeColorTieTet for tight_seal_geom with three colors, where a zero is a
// vertex with two colors or more nearest; each is the smallest of its kind found.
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

/// 34 vertices, 62 triangles, colors c0, c1, c2 (tags 1, 2, 3; random discs on a Delaunay mesh,
/// 11-30), tight_seal_geom distance 0.23860009453647774. All three colors touch at vertex 29
/// (around it: c0, c1, c2, gap, gap, gap, c2; c2 already non-manifold there): a tie of three. The
/// fill alone left c1 with its filled triangles non-manifold at it; the mending gives the three gap
/// triangles one color.
const TestMesh kThreeColorTieTri{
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
        0.2733222717958451,
        0.37816741165964063,
        0.029258501912588386,
        0.30838023466036424,
        0.24909178443554125,
        0.6680441571439875,
        0.13114051535831783,
        0.031081607192508742,
        0.4327357354246367,
        0.6530296980618127,
        0.3062723136564304,
        0.19670470990289957,
        0.9355237188883465,
        0.03619667171350116,
        0.8125920466785573,
        0.49575887953848974,
        0.9284608077070159,
        0.7227370790147378,
        0.5109812466165148,
        0.4748245890286341,
        0.9512720368495973,
        0.8224388067835484,
        0.11396664707072135,
        0.4123795593199242,
        0.6410511606671697,
        0.3123817618482526,
        0.9786568480467335,
        0.23974135479291925,
        0.7393906163898958,
        0.2640501312948752,
        0.041489592559631916,
        0.43595019909220534,
        0.04878539042513197,
        0.31922262206871965,
        0.6418237456281864,
        0.48263091699800087,
        0.4141211752500482,
        0.5594287438078107,
        0.47620481051520736,
        0.057569491306640797,
        0.042349717374657425,
        0.615944967157633,
        0.6199877013175763,
        0.47831712609834054,
        0.1003124834254997,
        0.8315523847074836,
        0.8326539114261288,
        0.8449986134752951,
        0.03602341253117736,
        0.2902266838752734,
        0.681604877489206,
        0.6224060779709656,
        0.19917669452117126,
        0.8547496258082017,
        0.9866661161704007,
        0.0840124588579898,
        0.7911303805368929,
        0.1504864250173913,
        0.026409847367156236,
        0.872795097546646,
    },
    {
        1,  23, 0,  30, 3,  2,  5,  2,  0,  33, 30, 2,  3,  17, 1,  23, 7,  0,  9,  16, 13,
        16, 9,  23, 9,  7,  23, 30, 27, 3,  8,  27, 30, 29, 8,  13, 29, 27, 8,  8,  22, 13,
        33, 26, 30, 18, 17, 11, 16, 18, 11, 18, 16, 23, 5,  20, 19, 17, 12, 11, 12, 29, 11,
        29, 12, 27, 29, 21, 11, 21, 16, 11, 4,  20, 9,  4,  9,  13, 22, 4,  13, 6,  8,  30,
        6,  22, 8,  26, 6,  30, 6,  4,  22, 18, 32, 17, 32, 18, 23, 28, 20, 5,  28, 5,  0,
        7,  28, 0,  9,  28, 7,  20, 28, 9,  27, 14, 3,  12, 14, 27, 14, 17, 3,  14, 12, 17,
        16, 25, 13, 21, 25, 16, 25, 29, 13, 25, 21, 29, 24, 6,  26, 24, 26, 33, 24, 33, 2,
        5,  24, 2,  24, 5,  19, 6,  15, 4,  20, 15, 19, 4,  15, 20, 15, 24, 19, 24, 15, 6,
        17, 31, 1,  32, 31, 17, 31, 10, 1,  10, 31, 32, 10, 23, 1,  10, 32, 23,
    },
    {0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1, 3, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 1, 1, 1, 1, 0, 1,
     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 3, 0, 0, 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0},
    {"ambient", "c0", "c1", "c2"}};

/// 51 vertices, 96 triangles, from a randomized check of resolve_overlaps (11-30, as above, with
/// region b's discs overlapping a: tag 3). The centroid sign left a and b non-manifold at a vertex
/// each; the fill alone, at a vertex where the two distances are equal; mended, neither.
const TestMesh kOverlapTieTri{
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
        0.34727366352174105,
        0.4077955383068843,
        0.9400532611214305,
        0.23948789198995202,
        0.25239156695936515,
        0.9528958333419149,
        0.985678039083043,
        0.5678991620474151,
        0.700163756525894,
        0.21617816475045637,
        0.8591554138604293,
        0.19861246434338653,
        0.9453053063773021,
        0.9608050517164659,
        0.12315086224825844,
        0.8767145497678719,
        0.3640355039330818,
        0.9107739083370759,
        0.18557905182238665,
        0.9697441712179802,
        0.805653494245754,
        0.5672035823758168,
        0.761295810982239,
        0.4270157294462097,
        0.8061537359925729,
        0.2549925741964323,
        0.899973289299445,
        0.31336140652794664,
        0.7471547141596099,
        0.13088006818606268,
        0.17533255132929004,
        0.19896480736886202,
        0.9930913146609645,
        0.13472432181205007,
        0.5204741321050417,
        0.14069659671039247,
        0.2872697978899773,
        0.5916524181634247,
        0.27590644294651223,
        0.4856990797259594,
        0.41934216923038703,
        0.5783671570803318,
        0.40579883662628125,
        0.23344015374394733,
        0.26665812918051646,
        0.8477433806910979,
        0.5045912141212153,
        0.9230518547842949,
        0.7270120970031114,
        0.6669654144973309,
        0.8327213589024147,
        0.4867721962894598,
        0.3469287762187627,
        0.9527314624683878,
        0.9194228998351458,
        0.2696789978072246,
        0.6747190838895559,
        0.3878375581288436,
        0.5961462378361354,
        0.029422762994279594,
        0.001152543636620873,
        0.8635465745004526,
        0.6747351707662637,
        0.51765049219172,
        0.6608764344930056,
        0.7664447063751061,
        0.9176862115122864,
        0.09694573560560538,
        0.7217374024261415,
        0.8203558555458292,
        0.43600893261002815,
        0.5230745238544342,
        0.984990550268359,
        0.6656662089687916,
        0.29144747502079615,
        0.22375873544448222,
        0.720678951284781,
        0.38226626147253884,
        0.7111298694190549,
        0.31533829561210247,
        0.2774880167818514,
        0.5423073107936661,
        0.6795041148810385,
        0.3251509718138903,
        0.8419814452374015,
        0.6655391090256775,
        0.7748402007145049,
        0.5625834586294487,
        0.7387869856644765,
        0.31584179878617114,
        0.1171560430146028,
        0.05182821334249432,
        0.21632736961192833,
        0.5804886316686108,
    },
    {
        1,  33, 0,  3,  7,  1,  34, 2,  0,  30, 27, 3,  27, 10, 3,  44, 23, 39, 23, 44, 50, 33, 49,
        0,  13, 3,  2,  13, 30, 3,  18, 33, 1,  24, 36, 27, 24, 44, 39, 35, 24, 39, 24, 35, 36, 40,
        7,  3,  10, 40, 3,  23, 4,  39, 30, 12, 27, 12, 24, 27, 24, 12, 26, 13, 6,  30, 26, 6,  13,
        6,  12, 30, 12, 6,  26, 11, 26, 13, 34, 11, 2,  11, 13, 2,  11, 34, 50, 26, 11, 50, 7,  20,
        1,  5,  20, 7,  18, 9,  16, 22, 26, 50, 22, 24, 26, 44, 22, 50, 24, 22, 44, 38, 10, 27, 36,
        38, 27, 40, 46, 7,  46, 40, 10, 38, 46, 10, 19, 23, 50, 49, 19, 0,  19, 34, 0,  34, 19, 50,
        8,  18, 16, 18, 8,  33, 31, 9,  5,  31, 5,  7,  17, 31, 7,  31, 17, 16, 9,  31, 16, 37, 20,
        5,  9,  37, 5,  20, 37, 1,  37, 18, 1,  37, 9,  18, 35, 28, 36, 28, 38, 36, 28, 46, 38, 4,
        41, 25, 41, 19, 49, 41, 4,  23, 19, 41, 23, 48, 8,  16, 17, 48, 16, 15, 48, 17, 8,  21, 33,
        41, 21, 25, 21, 45, 25, 21, 8,  45, 21, 49, 33, 21, 41, 49, 29, 17, 7,  29, 15, 17, 32, 15,
        35, 32, 35, 39, 4,  32, 39, 32, 4,  25, 45, 32, 25, 8,  43, 45, 48, 43, 8,  47, 28, 35, 15,
        47, 35, 29, 47, 15, 42, 48, 15, 32, 42, 15, 42, 43, 48, 42, 32, 45, 43, 42, 45, 14, 47, 29,
        46, 14, 7,  14, 29, 7,  28, 14, 46, 47, 14, 28,
    },
    {1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 2, 0, 0, 2, 1, 1, 3, 1, 0, 0, 1, 1, 1,
     1, 1, 1, 1, 1, 0, 1, 1, 1, 0, 0, 0, 0, 1, 0, 1, 1, 1, 2, 1, 1, 0, 0, 0,
     1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 0, 3, 1, 3, 3, 0, 0, 0, 1, 3, 1, 1,
     1, 1, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};

/// 34 vertices, 156 tets, colors c0, c1, c2 (tags 1, 2, 3; random balls on a Delaunay mesh, 11-30),
/// tight_seal_geom distance 0.11146504553644049. The fill alone left c1 with its filled tets non-manifold along
/// an edge; the mending, at a cluster of vertices where two colors or more are nearest, leaves no
/// color with a new defect.
const TestMesh kThreeColorTieTet{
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
        0.5835733759035873,
        0.6342588765724011,
        0.44052754012230966,
        0.7528585629019554,
        0.40722771266471636,
        0.5989720560446,
        0.4110367004514953,
        0.5232900745262788,
        0.08850425227640912,
        0.9475958931957082,
        0.2054334643656226,
        0.815222275431788,
        0.12643797229171871,
        0.48344196033022413,
        0.6300732793897157,
        0.6171931991356441,
        0.6867895271319586,
        0.7626303513995824,
        0.32207088171703846,
        0.1890637273506175,
        0.46782741005537265,
        0.7524474134709855,
        0.9799871017037194,
        0.9258010460949093,
        0.2366471927467465,
        0.09942057969719098,
        0.8089680013418102,
        0.6489749995372525,
        0.43731602597356334,
        0.24068421168516718,
        0.7973872994323619,
        0.07210132366965516,
        0.7365471813051552,
        0.2663984883003885,
        0.5447537797877007,
        0.24975929392844465,
        0.1055721951444416,
        0.7100718494560191,
        0.9714393169397805,
        0.22187631958437837,
        0.9157234660921056,
        0.36480665177949756,
        0.6366239439216858,
        0.07601395232874375,
        0.6658582172544307,
        0.9681607526791937,
        0.2876050470939999,
        0.28696458926305934,
        0.5234326489417004,
        0.46594797698989954,
        0.5663317886435785,
        0.18666629278212876,
        0.7376797581383531,
        0.08897451586814509,
        0.8836894877982707,
        0.3849300881845674,
        0.41234470434399784,
        0.7161312447997689,
        0.28871209251813434,
        0.4746079241823423,
        0.42641408502456135,
        0.4610061934601475,
        0.8649451767930729,
        0.5587499267748576,
        0.9787116984387728,
        0.4133682896737687,
        0.10813482046595735,
        0.7406694482556367,
        0.34835006522705225,
        0.6976920284940343,
        0.2931653915527964,
        0.44302288260846323,
        0.6342664185159493,
        0.7635842144343489,
        0.5433434972791239,
        0.2037755002326943,
        0.04426850976185981,
        0.016799704159535023,
    },
    {
        25, 10, 4,  6,  25, 29, 6,  4,  25, 29, 10, 6,  33, 22, 0,  2,  33, 10, 6,  4,  33, 10, 2,
        6,  33, 25, 4,  0,  33, 25, 10, 4,  33, 25, 0,  19, 33, 25, 19, 10, 15, 29, 5,  7,  16, 22,
        3,  1,  16, 28, 1,  3,  16, 12, 0,  1,  16, 22, 1,  0,  16, 33, 22, 0,  20, 28, 3,  1,  20,
        28, 7,  3,  20, 15, 5,  7,  20, 15, 7,  28, 20, 12, 1,  5,  20, 16, 1,  12, 20, 16, 28, 1,
        20, 16, 12, 28, 17, 10, 6,  2,  17, 33, 10, 2,  17, 29, 6,  10, 32, 29, 7,  6,  32, 26, 6,
        7,  32, 15, 7,  29, 18, 22, 2,  3,  18, 16, 22, 3,  18, 16, 3,  28, 18, 16, 28, 22, 23, 26,
        7,  6,  23, 17, 6,  2,  23, 17, 26, 6,  23, 18, 22, 2,  21, 29, 4,  5,  21, 25, 4,  29, 21,
        25, 29, 10, 21, 25, 10, 19, 14, 16, 33, 22, 14, 17, 19, 24, 14, 28, 22, 24, 14, 16, 22, 28,
        14, 33, 19, 10, 14, 17, 10, 19, 14, 17, 33, 10, 14, 28, 24, 12, 14, 16, 28, 12, 14, 19, 12,
        24, 14, 19, 0,  12, 14, 33, 0,  19, 14, 16, 12, 0,  14, 16, 0,  33, 13, 15, 28, 7,  13, 32,
        15, 7,  13, 20, 28, 15, 13, 28, 12, 24, 13, 32, 24, 12, 13, 20, 12, 28, 13, 32, 29, 15, 13,
        21, 12, 20, 13, 21, 32, 12, 13, 15, 29, 5,  13, 20, 15, 5,  13, 21, 29, 32, 13, 21, 5,  29,
        13, 21, 20, 5,  9,  28, 24, 22, 9,  18, 28, 22, 9,  13, 24, 28, 9,  13, 32, 24, 9,  32, 7,
        26, 9,  13, 7,  32, 11, 23, 18, 26, 11, 23, 7,  3,  11, 23, 26, 7,  11, 23, 3,  2,  11, 18,
        2,  3,  11, 23, 2,  18, 11, 9,  7,  26, 11, 18, 3,  28, 11, 9,  18, 28, 11, 9,  13, 7,  11,
        9,  28, 13, 11, 28, 3,  7,  11, 13, 28, 7,  27, 23, 18, 22, 27, 23, 26, 18, 27, 9,  22, 18,
        27, 11, 18, 26, 27, 11, 26, 9,  27, 11, 9,  18, 27, 9,  24, 22, 27, 14, 22, 24, 30, 21, 4,
        5,  30, 12, 1,  0,  30, 12, 5,  1,  30, 21, 25, 4,  30, 20, 5,  12, 30, 21, 5,  20, 30, 21,
        20, 12, 30, 25, 0,  4,  30, 21, 19, 25, 30, 19, 12, 0,  30, 25, 19, 0,  8,  21, 29, 10, 8,
        21, 10, 19, 8,  21, 32, 29, 8,  17, 10, 29, 8,  17, 19, 10, 8,  17, 29, 6,  8,  32, 6,  29,
        8,  17, 24, 19, 8,  30, 21, 19, 8,  32, 12, 24, 8,  21, 12, 32, 8,  17, 6,  26, 8,  32, 26,
        6,  8,  9,  32, 24, 8,  19, 24, 12, 8,  30, 19, 12, 8,  30, 12, 21, 8,  9,  26, 32, 31, 23,
        17, 26, 31, 27, 23, 26, 31, 27, 26, 9,  31, 23, 2,  17, 31, 8,  26, 17, 31, 8,  9,  26, 31,
        17, 2,  33, 31, 23, 22, 2,  31, 27, 22, 23, 31, 8,  17, 24, 31, 27, 9,  24, 31, 8,  24, 9,
        31, 14, 17, 33, 31, 27, 14, 22, 31, 14, 24, 17, 31, 27, 24, 14, 31, 33, 2,  22, 31, 14, 33,
        22, 29, 5,  7,  4,  29, 6,  4,  7,  22, 3,  1,  2,  22, 1,  0,  2,  33, 4,  2,  0,  33, 6,
        2,  4,  20, 3,  7,  1,  20, 5,  1,  7,  23, 6,  7,  2,  23, 3,  2,  7,  30, 5,  4,  1,  30,
        1,  4,  0,
    },
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
     0, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 3, 0, 0, 0, 2, 3, 2, 0, 0, 0, 0, 0, 0, 0, 2, 2, 0, 0, 0,
     0, 0, 0, 0, 0, 0, 3, 3, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3,
     3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 0, 0, 1, 2, 0, 0, 0, 0, 0,
     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {"ambient", "c0", "c1", "c2"}};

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

/// Resolves the overlaps of `t`'s regions a and b: both manifold before and after, no cell in both
/// after.
void check_overlaps(const TestMesh& t)
{
    const MeshMap meshes{{"m", mesh_data(t)}};
    REQUIRE(nonmanifold(region(meshes.at("m"), "a")) == 0);
    REQUIRE(nonmanifold(region(meshes.at("m"), "b")) == 0);
    const ComponentResult r = simwild(
        {{"operation", "resolve_overlaps"},
         {"input", {"m"}},
         {"resolve_overlaps_tags", nlohmann::json::array({nlohmann::json::array({"a", "b"})})}},
        meshes);
    const MeshData& out = r.first.at("mesh");
    const auto a = region(out, "a");
    const auto b = region(out, "b");
    CHECK(nonmanifold(a) == 0);
    CHECK(nonmanifold(b) == 0);
    const std::set<std::vector<int64_t>> in_a(a.begin(), a.end());
    CHECK(std::none_of(b.begin(), b.end(), [&](const std::vector<int64_t>& c) {
        return in_a.count(c) > 0;
    }));
}

/// The cells of `m` with any of the tags `names` (a name the mesh does not have holds none).
std::vector<std::vector<int64_t>> cells_with(
    const MeshData& m,
    const std::vector<std::string>& names)
{
    const CellData& cells = m.cells.count(CellType::Tetrahedron) > 0
                                ? m.cells.at(CellType::Tetrahedron)
                                : m.cells.at(CellType::Triangle);
    const MeshAttribute& tags = cells.attributes.at("tags");
    const DataMatrix<int64_t> values = tags.integers();
    std::vector<Eigen::Index> columns;
    for (const std::string& name : names) {
        const auto it = std::find(tags.labels.begin(), tags.labels.end(), name);
        if (it != tags.labels.end()) {
            columns.push_back(it - tags.labels.begin());
        }
    }
    std::vector<std::vector<int64_t>> out;
    for (Eigen::Index i = 0; i < cells.connectivity.rows(); ++i) {
        if (std::any_of(columns.begin(), columns.end(), [&](const Eigen::Index c) {
                return values(i, c) != 0;
            })) {
            const auto row = cells.connectivity.row(i);
            out.emplace_back(row.data(), row.data() + row.size());
        }
    }
    return out;
}

/// tight_seal_geom of `t`'s colors c0, c1, c2 (fill tags f0, f1, f2) at `distance`: each color's
/// region, its own cells and those filled with it, is non-manifold at no vertex of the output where
/// its own cells are manifold (the march's guarantee: no new defect; an input may have some).
void check_geom_seal(const TestMesh& t, const double distance)
{
    const MeshMap meshes{{"m", mesh_data(t)}};
    const ComponentResult r = simwild(
        {{"operation", "tight_seal_geom"},
         {"input", {"m"}},
         {"tight_seal_geom_input_selection", "c0 | c1 | c2"},
         {"tight_seal_geom_fill_selections", {"c0", "c1", "c2"}},
         {"tight_seal_geom_fill_tags",
          nlohmann::json::array(
              {nlohmann::json::array({"f0"}),
               nlohmann::json::array({"f1"}),
               nlohmann::json::array({"f2"})})},
         {"tight_seal_geom_distance", distance}},
        meshes);
    const MeshData& out = r.first.at("mesh");
    CHECK(!cells_with(out, {"f0", "f1", "f2"}).empty());
    for (const std::string k : {"0", "1", "2"}) {
        const std::set<int64_t> own = nonmanifold_vertices(cells_with(out, {"c" + k}));
        const std::set<int64_t> region = nonmanifold_vertices(cells_with(out, {"c" + k, "f" + k}));
        CHECK(std::includes(own.begin(), own.end(), region.begin(), region.end()));
    }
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

TEST_CASE("resolve_overlaps-mends-a-tie-2d", "[simwild][tight_seal]")
{
    check_overlaps(kOverlapTieTri);
}

TEST_CASE("tight_seal_geom-mends-a-three-color-tie-2d", "[simwild][tight_seal]")
{
    check_geom_seal(kThreeColorTieTri, 0.23860009453647774);
}

TEST_CASE("tight_seal_geom-mends-a-three-color-tie-3d", "[simwild][tight_seal]")
{
    check_geom_seal(kThreeColorTieTet, 0.11146504553644049);
}
