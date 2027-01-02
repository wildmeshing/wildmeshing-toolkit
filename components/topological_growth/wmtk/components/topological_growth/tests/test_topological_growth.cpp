// Growth on small inputs, 2D and 3D: each check takes the dimension.
#include <spdlog/sinks/ostream_sink.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <jse/jse.h>
#include <topological_growth_spec.hpp>
#include <wmtk/components/simwild/expression_parser/Parser.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/components/simwild/simwild.hpp>
#include <wmtk/components/topological_growth/Growth2d.hpp>
#include <wmtk/components/topological_growth/Growth3d.hpp>
#include <wmtk/components/topological_growth/topological_growth.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

// Cases too slow for the Debug CI jobs: Release builds only.
#ifdef NDEBUG
const std::string release_only = "";
#else
const std::string release_only = "[.]";
#endif

using namespace wmtk;
using namespace wmtk::components;
using namespace wmtk::components::topological_growth;
using Catch::Matchers::ContainsSubstring;
using nlohmann::json;

namespace {

template <int D>
using GrowthMesh = std::conditional_t<D == 2, GrowthMesh2d, GrowthMesh3d>;
template <int D>
using Growth = std::conditional_t<D == 2, Growth2d, Growth3d>;
template <int D>
constexpr CellType cell_type = D == 2 ? CellType::Triangle : CellType::Tetrahedron;

// ---- Inputs.

/// Cells and their tags as an input, column k of `tags` the tag names[k]; orients the cells.
template <int D>
MeshData tagged_mesh(
    const Eigen::MatrixXd& V,
    Eigen::MatrixXi C,
    const DataMatrix<uint8_t>& tags,
    const std::vector<std::string>& names)
{
    for (Eigen::Index c = 0; c < C.rows(); ++c) {
        Eigen::Matrix<double, D, D> M;
        for (int k = 0; k < D; ++k) M.row(k) = V.row(C(c, k + 1)) - V.row(C(c, 0));
        if (M.determinant() < 0) std::swap(C(c, D - 1), C(c, D));
    }
    MeshData m = io::geometry_data(V, C, cell_type<D>);
    m.cells.at(cell_type<D>).attributes["tags"] = {tags, names, {}};
    return m;
}

template <int D>
MeshData ambient_mesh(const Eigen::MatrixXd& V, const Eigen::MatrixXi& C)
{
    return tagged_mesh<D>(V, C, DataMatrix<uint8_t>::Ones(C.rows(), 1), {"ambient"});
}

void add_tagged(MeshData& m, const CellType type, const Eigen::MatrixXi& of, const std::string& tag)
{
    auto& block = m.cells[type];
    block.connectivity = of.cast<int64_t>();
    block.attributes["tags"] = {
        DataMatrix<uint8_t>(DataMatrix<uint8_t>::Ones(of.rows(), 1)),
        {tag},
        {}};
}

/// One simplex per order of the axes.
template <int D, class Number, class Fn>
void each_simplex_of_cube(const std::array<int, D>& cube, const Number& number, const Fn& fn)
{
    std::array<int, D> axes;
    std::iota(axes.begin(), axes.end(), 0);
    do {
        std::array<int, D> x = cube;
        Eigen::RowVector<int, D + 1> cell;
        cell[0] = number(x);
        for (int k = 0; k < D; ++k) {
            ++x[axes[k]];
            cell[k + 1] = number(x);
        }
        fn(cell);
    } while (std::next_permutation(axes.begin(), axes.end()));
}

/// Cubes of a grid: lo_x, hi_x, lo_y, hi_y, ..., both ends included.
template <int D>
using Box = std::array<int, 2 * D>;
template <int D>
using Boxes = std::vector<std::pair<std::string, Box<D>>>;

/// [-1, 1]^D in n^D cubes; the cubes of a box have its name as their tag, the others "ambient".
template <int D>
MeshData box_grid(const Boxes<D>& boxes, const int n = 8)
{
    const auto number = [&](const std::array<int, D>& x) {
        int v = 0;
        for (int k = D; k-- > 0;) v = (n + 1) * v + x[k];
        return v;
    };
    const auto at = [](int i, const int m) {
        std::array<int, D> x;
        for (int& c : x) {
            c = i % m;
            i /= m;
        }
        return x;
    };
    int nv = 1, nc = 1, per_cube = 1;
    for (int k = 0; k < D; ++k) {
        nv *= n + 1;
        nc *= n;
        per_cube *= k + 1;
    }
    Eigen::MatrixXd V(nv, D);
    for (int v = 0; v < nv; ++v)
        for (int k = 0; k < D; ++k) V(v, k) = at(v, n + 1)[k] * 2. / n - 1.;
    Eigen::MatrixXi C(nc * per_cube, D + 1);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(C.rows(), boxes.size() + 1);
    Eigen::Index row = 0;
    for (int c = 0; c < nc; ++c) {
        const std::array<int, D> cube = at(c, n);
        const auto box = std::find_if(boxes.begin(), boxes.end(), [&](const auto& b) {
            for (int k = 0; k < D; ++k)
                if (cube[k] < b.second[2 * k] || cube[k] > b.second[2 * k + 1]) return false;
            return true;
        });
        each_simplex_of_cube<D>(cube, number, [&](const auto& cell) {
            C.row(row) = cell;
            tags(row++, box - boxes.begin()) = 1;
        });
    }
    std::vector<std::string> names;
    for (const auto& b : boxes) names.push_back(b.first);
    names.push_back("ambient");
    return tagged_mesh<D>(V, C, tags, names);
}

/// The distance from p to a box of box_grid(boxes, 8).
template <int D>
double box_distance(const Eigen::Vector<double, D>& p, const Box<D>& b)
{
    Eigen::Vector<double, D> off;
    for (int k = 0; k < D; ++k)
        off[k] = std::max({b[2 * k] / 4. - 1. - p[k], 0., p[k] - (b[2 * k + 1] + 1) / 4. + 1.});
    return off.norm();
}

// ---- Results.

template <int D>
using Corners = std::array<std::array<double, D>, D + 1>; // sorted

template <int D>
std::set<Corners<D>> cells_tagged(const MeshData& m, const std::string& tag)
{
    const auto& block = m.cells.at(cell_type<D>);
    const auto& tags = block.attributes.at("tags");
    const auto it = std::find(tags.labels.begin(), tags.labels.end(), tag);
    REQUIRE(it != tags.labels.end());
    const auto member = tags.integers();
    std::set<Corners<D>> out;
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        if (member(r, it - tags.labels.begin()) == 0) continue;
        Corners<D> c;
        for (int i = 0; i <= D; ++i)
            for (int k = 0; k < D; ++k) c[i][k] = m.V(block.connectivity(r, i), k);
        std::sort(c.begin(), c.end());
        out.insert(c);
    }
    return out;
}

std::vector<Vector3d> points(const MeshData& m)
{
    std::vector<Vector3d> x(m.V.rows(), Vector3d::Zero());
    for (Eigen::Index v = 0; v < m.V.rows(); ++v) x[v].head(m.V.cols()) = m.V.row(v).transpose();
    return x;
}
template <class Mesh>
std::vector<Vector3d> points(const Mesh& m)
{
    std::vector<Vector3d> x;
    for (const auto& t : m.get_vertices()) {
        const auto& p = m.m_vertex_attribute[t.vid(m)].m_posf;
        x.push_back(Vector3d::Zero());
        x.back().head(p.size()) = p;
    }
    return x;
}

/// Whether one of the points lies strictly between p and q: the edge between them was cut.
bool point_between(const std::vector<Vector3d>& x, const Vector3d& p, const Vector3d& q)
{
    return std::any_of(x.begin(), x.end(), [&](const Vector3d& y) {
        const double t = (y - p).dot(q - p) / (q - p).squaredNorm();
        return 0.01 < t && t < 0.99 && (y - p - t * (q - p)).norm() < 1e-6;
    });
}

// ---- Runs.

json offset_of(const std::string& selection, const std::string& tag, const double distance)
{
    return {{"selection", selection}, {"output_tags", {tag}}, {"target_distance", distance}};
}
json one(const json& x)
{
    return json::array({x});
}
const json touches_itself = {{"self_contact", true}};
json with(json x, const json& y)
{
    for (const auto& [key, value] : y.items()) x[key] = value;
    return x;
}

json tolerances(const json& offsets)
{
    return {{"offsets", offsets}, {"num_threads", 0}};
}

MeshData grow_offsets(const MeshData& m, const json& offsets, const json& keys)
{
    const json j = with(with(tolerances(offsets), {{"input", "m"}, {"max_rounds", 2}}), keys);
    const auto res = topological_growth::topological_growth(j, {{"m", m}});
    CHECK(res.second.at("loop_turns") >= 1);
    return res.first.at("mesh");
}

/// Parameters as the component makes them: the defaults of the specification, then the box of V.
Parameters parameters(json j, const Eigen::MatrixXd& V)
{
    j["application"] = "topological_growth";
    j["input"] = "unused.msh";
    const auto spec = jse::embed::wmtk_topological_growth_spec::topological_growth_spec::spec();
    jse::JSE engine;
    engine.strict = true;
    REQUIRE(engine.verify_json(j, spec));
    Parameters p(engine.inject_defaults(j, spec));
    p.init(V.colwise().minCoeff(), V.colwise().maxCoeff());
    return p;
}

/// The mesh on which Growth runs, up to its first round.
template <int D>
struct Prepared
{
    Parameters params;
    GrowthMesh<D> mesh;

    Prepared(const MeshData& input, const json& j)
        : params(parameters(j, input.V))
        , mesh(params, 0)
    {
        mesh.init_from_input(simwild::read_mesh_data(input));
        for (Parameters::Offset& o : params.offsets)
            o.expression = simwild::expression_parser::parse(o.selection, mesh.m_tag_name_to_id);
        mesh.label_input_complex();
        mesh.consolidate_mesh();
        mesh.construct_offset();
    }
};

// ---- Labels.

using Simplex = std::set<size_t>;

/// Calls fn(vertices, label) for every simplex, the cells last.
template <class Fn>
void each_label(GrowthMesh2d& m, const Fn& fn)
{
    for (const auto& t : m.get_vertices()) fn(Simplex{t.vid(m)}, m.m_vertex_extra[t.vid(m)].label);
    for (const auto& t : m.get_edges())
        fn(Simplex{t.vid(m), t.switch_vertex(m).vid(m)}, m.m_edge_extra[t.eid(m)].label);
    for (const auto& t : m.get_faces()) {
        const auto v = m.oriented_tri_vids(t);
        fn(Simplex(v.begin(), v.end()), m.m_face_extra[t.fid(m)].label);
    }
}
template <class Fn>
void each_label(GrowthMesh3d& m, const Fn& fn)
{
    for (const auto& t : m.get_vertices()) fn(Simplex{t.vid(m)}, m.m_vertex_extra[t.vid(m)].label);
    for (const auto& t : m.get_edges())
        fn(Simplex{t.vid(m), t.switch_vertex(m).vid(m)}, m.m_edge_attribute[t.eid(m)].label);
    for (const auto& t : m.get_faces()) {
        const auto v = m.get_face_vids(t);
        fn(Simplex(v.begin(), v.end()), m.m_face_extra[t.fid(m)].label);
    }
    for (const auto& t : m.get_tets()) {
        const auto v = m.oriented_tet_vids(t);
        fn(Simplex(v.begin(), v.end()), m.m_tet_extra[t.tid(m)].label);
    }
}

/// Puts the cells that `in` accepts in O, with their faces.
template <class Mesh, class In>
void claim(Mesh& m, const In& in)
{
    std::vector<Simplex> claimed;
    size_t n = 0;
    each_label(m, [&](const Simplex& s, int&) { n = std::max(n, s.size()); });
    each_label(m, [&](const Simplex& s, int&) {
        if (s.size() == n && in(s)) claimed.push_back(s);
    });
    each_label(m, [&](const Simplex& s, int& label) {
        const bool of_claimed = std::any_of(claimed.begin(), claimed.end(), [&](const Simplex& c) {
            return std::includes(c.begin(), c.end(), s.begin(), s.end());
        });
        if (of_claimed && label == 0) label = 2;
    });
}

template <int D>
Eigen::Vector<double, D> centroid(const GrowthMesh<D>& m, const Simplex& s)
{
    Eigen::Vector<double, D> c = Eigen::Vector<double, D>::Zero();
    for (const size_t v : s) c += m.m_vertex_attribute[v].m_posf / double(s.size());
    return c;
}

} // namespace

// ---- The mesh.

namespace {
/// A split gives each new simplex the label of the old simplex it lies in.
template <int D, class Split>
void check_split_labels(const Split& split)
{
    const auto labels = [](GrowthMesh<D>& m) {
        std::map<Simplex, int> x;
        each_label(m, [&](const Simplex& s, const int label) { x[s] = label; });
        return x;
    };
    const auto make = []() {
        auto p = std::make_unique<Prepared<D>>(
            box_grid<D>({{"a", Box<D>{}}}, 2),
            tolerances(one(offset_of("a", "new", 0.1))));
        claim(p->mesh, [&](const Simplex& s) {
            const auto c = centroid<D>(p->mesh, s);
            return c[0] > c[1];
        });
        return p;
    };
    const auto before = labels(make()->mesh);
    std::map<int, size_t> n_new;
    for (const auto& [s, _] : before) {
        if (s.size() == 1) continue;
        const auto p = make();
        REQUIRE(split(p->mesh, std::vector<size_t>(s.begin(), s.end())));
        for (const auto& [x, label] : labels(p->mesh)) {
            Simplex in = x;
            for (const size_t v : x) {
                if (before.count({v})) continue;
                in.erase(v);
                in.insert(s.begin(), s.end());
                ++n_new[label];
            }
            CHECK(label == before.at(in));
        }
    }
    CHECK(n_new.size() == 3); // 0 off O, 1 on the input, 2 on the rest of O
}
} // namespace

TEST_CASE("growth-split-labels-2d", "[growth][2d]")
{
    check_split_labels<2>([](GrowthMesh2d& m, const std::vector<size_t>& v) {
        std::vector<TriMesh::Tuple> made;
        if (v.size() == 2)
            return m.split_edge(std::get<0>(m.tuple_from_edge({{v[0], v[1]}})), made);
        return m.split_face(m.tuple_from_vids(v[0], v[1], v[2]), made);
    });
}

TEST_CASE("growth-split-labels", "[growth][3d]")
{
    check_split_labels<3>([](GrowthMesh3d& m, const std::vector<size_t>& v) {
        std::vector<TetMesh::Tuple> made;
        if (v.size() == 2) return m.split_edge(m.tuple_from_edge({{v[0], v[1]}}), made);
        if (v.size() == 3)
            return m.split_face(std::get<0>(m.tuple_from_face({{v[0], v[1], v[2]}})), made);
        return m.split_tet(m.tuple_from_vids(v[0], v[1], v[2], v[3]), made);
    });
}

TEST_CASE("growth-swap-beside-the-background-2d", "[growth][2d]")
{
    // A diagonal of a may be swapped while both diagonals join vertices of its border with the
    // background; with b beside it, the new one would not.
    const auto may_swap = [](const Boxes<2>& boxes) {
        Prepared<2> p(box_grid<2>(boxes), tolerances(one(offset_of("a", "new", 0.1))));
        const size_t u = 30, v = 40; // in the grid at (3, 3) and (4, 4); the others 31 and 39
        return p.mesh.swap_edge_before(std::get<0>(p.mesh.tuple_from_edge({{u, v}})));
    };
    CHECK(may_swap({{"a", {{3, 3, 2, 3}}}}));
    CHECK_FALSE(may_swap({{"a", {{3, 3, 2, 3}}}, {"b", {{4, 5, 2, 3}}}}));
}

TEST_CASE("growth-front-does-not-close-on-the-wall", "[growth][3d]")
{
    // O is a bar on the wall, here the triangle (a, b, w): the collapse a -> b would leave the edge
    // (b, w), so the link condition has to see the wall.
    const size_t a = 37, b = 12, w = 11; // in the grid at (2, 2, 1), (2, 2, 0) and (1, 2, 0)
    Prepared<3> p(
        box_grid<3>({{"a", {{0, 0, 0, 0, 3, 3}}}}, 4),
        tolerances(one(offset_of("a", "new", 0.1))));
    GrowthMesh3d& mesh = p.mesh;
    REQUIRE(mesh.substructure_link_condition(mesh.tuple_from_edge({{a, b}})));
    claim(mesh, [&](const Simplex& s) { return s.count(a) && s.count(b) && s.count(w); });
    mesh.label_offset_boundary();
    mesh.m_growth_remeshes = true;
    mesh.init_vertex_order();
    CHECK(mesh.vertex_is_on_surface(a));
    CHECK(mesh.vertex_is_on_surface(7)); // on the wall, off O
    CHECK_FALSE(mesh.substructure_link_condition(mesh.tuple_from_edge({{a, b}})));
}

namespace {
/// Tets around the edge (0, 1) between the regions a and b, a ring of 3, 4 or 5; the swap replaces
/// the tracked (0, 1, 2), (0, 1, 3) by (0, 2, 3), (1, 2, 3).
struct Flip
{
    int ring;
    std::vector<Vector3d> V;
    std::vector<Simplex> tets;
    std::set<size_t> of_b; // of the vertices past 3, those that are the last one of tets in b

    /// Before and after the swap; (0, 1, 2, 3) is in a.
    bool in_b(const Simplex& tet) const { return of_b.count(*tet.rbegin()) > 0; }

    /// Fills a box around the tets, in a, corner by corner. Off the centre, so that no corner is in
    /// the plane of a triangle but those of its sides.
    void fill_box(const double x_min)
    {
        std::map<Simplex, size_t> boundary; // its triangles, and the fourth vertex of their tets
        const auto add = [&](const Simplex& tet) {
            for (const size_t v : tet) {
                Simplex f = tet;
                f.erase(v);
                if (!boundary.erase(f)) boundary[f] = v;
            }
        };
        const auto side = [&](const Simplex& f, const size_t p) {
            auto i = f.begin();
            const Vector3d &a = V[*i++], &b = V[*i++], &c = V[*i];
            return (b - a).cross(c - a).dot(V[p] - a);
        };
        for (const Simplex& tet : tets) add(tet);
        for (int k = 0; k < 8; ++k) {
            const size_t p = V.size();
            V.emplace_back(k & 1 ? 12. : x_min, k & 2 ? 14. : -11., k & 4 ? 15. : -13.);
            std::vector<Simplex> seen;
            for (const auto& [f, v] : boundary)
                if (side(f, p) * side(f, v) < 0) seen.push_back(f);
            for (Simplex tet : seen) {
                tet.insert(p);
                tets.push_back(tet);
                add(tet);
            }
        }
    }
};

std::vector<Flip> flips()
{
    // The swap of 3 makes two regular tets on (2, 3, 4); (0, 2, 3) is in the plane x = 0.
    const double q3 = std::sqrt(3.), q6 = std::sqrt(6.);
    const Vector3d v2(0., 0., 0.), v3(0., 1., 0.), v0(0., 0.5, q3 / 2.), v4(q6 / 3., 0.5, q3 / 6.);
    const Vector3d v1 = 2. / 3. * (v2 + v3 + v4) - v0;
    std::vector<Flip> x;
    x.push_back({3, {v0, v1, v2, v3, v4}, {{0, 1, 2, 3}, {0, 1, 3, 4}, {0, 1, 2, 4}}, {4}});
    x.push_back(
        {4,
         {{0, 0, 1.3}, {0, 0, -1.3}, {.8, 0, 0}, {-.8, 0, 0}, {0, 1, 0}, {0, -1, 0}},
         {{0, 1, 2, 4}, {0, 1, 3, 4}, {0, 1, 3, 5}, {0, 1, 2, 5}},
         {5}});
    std::vector<Vector3d> V{{0, 0, 2}, {0, 0, -2}, {}, {}, {}, {}, {}};
    const std::array<size_t, 5> ring{{2, 4, 3, 5, 6}};
    for (int i = 0; i < 5; ++i)
        V[ring[i]] = Vector3d(std::cos(2. * M_PI * i / 5.), std::sin(2. * M_PI * i / 5.), 0.);
    x.push_back(
        {5, V, {{0, 1, 2, 4}, {0, 1, 3, 4}, {0, 1, 3, 5}, {0, 1, 5, 6}, {0, 1, 2, 6}}, {5, 6}});
    return x;
}
} // namespace

TEST_CASE("growth-surface-flip", "[growth][3d]")
{
    // The labels a swap across a region's boundary gives; refused where it would change O or close
    // a loop of I.
    struct Fixture
    {
        Parameters params;
        GrowthMesh3d mesh;
        Fixture(const MeshData& input, const json& j)
            : params(parameters(j, input.V))
            , mesh(params, 0)
        {
            mesh.init_from_input(simwild::read_mesh_data(input));
        }
    };
    const auto make = [](const Flip& flip) {
        Eigen::MatrixXd V(flip.V.size(), 3);
        for (size_t v = 0; v < flip.V.size(); ++v) V.row(v) = flip.V[v].transpose();
        Eigen::MatrixXi T(flip.tets.size(), 4);
        DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(T.rows(), 2);
        for (size_t t = 0; t < flip.tets.size(); ++t) {
            int k = 0;
            for (const size_t v : flip.tets[t]) T(t, k++) = int(v);
            tags(t, flip.in_b(flip.tets[t])) = 1;
        }
        // the envelope is not what is tested
        auto x = std::make_unique<Fixture>(
            tagged_mesh<3>(V, T, tags, {"a", "b"}),
            with(tolerances(one(offset_of("a", "new", 100.))), {{"envelope_size", 10.}}));
        GrowthMesh3d& m = x->mesh;
        for (const auto& t : m.get_tets()) m.m_tet_attribute[t.tid(m)].m_quality = m.get_quality(t);
        return x;
    };
    const auto swap = [](GrowthMesh3d& m, const Flip& flip) {
        const auto e = m.tuple_from_edge({{0, 1}});
        std::vector<TetMesh::Tuple> made;
        return flip.ring == 3   ? m.swap_edge(e, made)
               : flip.ring == 4 ? m.swap_edge_44(e, made)
                                : m.swap_edge_56(e, made);
    };
    // The closed labels from those of the tets; the triangles `sheet` are in I by themselves.
    const auto labels_from = [](GrowthMesh3d& m, const auto& of_tet, const auto& sheet) {
        const auto in = [](const Simplex& x, const Simplex& y) {
            return std::includes(y.begin(), y.end(), x.begin(), x.end());
        };
        std::map<Simplex, int> x, tets;
        each_label(m, [&](const Simplex& s, const int) {
            x[s] = 0;
            if (s.size() == 4) tets[s] = of_tet(s);
        });
        for (auto& [s, label] : x) {
            for (const auto& [t, l] : tets)
                if (in(s, t) && (l == 1 || label == 0)) label = l;
            for (const Simplex& f : sheet)
                if (in(s, f)) label = 1;
        }
        return x;
    };
    const auto labels = [](GrowthMesh3d& m) {
        std::map<Simplex, int> x;
        each_label(m, [&](const Simplex& s, const int label) { x[s] = label; });
        return x;
    };

    struct Case
    {
        int a, b; // the labels of the tets of a and of b
        bool sheet; // the replaced triangles are in I by themselves
        bool front; // they are on the front or, of I alone, off the rest of O
    };
    const std::vector<Case> cases = {
        {0, 0, false, false},
        {1, 1, false, false},
        {2, 2, false, false},
        {1, 2, false, false},
        {2, 1, false, false},
        {2, 2, true, false},
        {1, 0, false, true},
        {0, 1, false, true},
        {2, 0, false, true},
        {0, 2, false, true},
        {0, 0, true, true}};
    for (Flip flip : flips()) {
        flip.fill_box(-10.);
        for (const Case& c : cases) {
            INFO(
                "ring of " << flip.ring << ", labels " << c.a << " and " << c.b << ", sheet "
                           << c.sheet);
            const auto x = make(flip);
            GrowthMesh3d& m = x->mesh;
            const auto of_tet = [&](const Simplex& t) { return flip.in_b(t) ? c.b : c.a; };
            const auto sheet = [&](const std::vector<Simplex>& f) {
                return c.sheet ? f : std::vector<Simplex>{};
            };
            const auto before = labels_from(m, of_tet, sheet({Simplex{0, 1, 2}, Simplex{0, 1, 3}}));
            each_label(m, [&](const Simplex& s, int& label) { label = before.at(s); });
            const auto held_as = [&](const std::array<size_t, 3>& f) {
                return m.m_face_attribute[std::get<1>(m.tuple_from_face(f))].labels();
            };
            const auto held = held_as({{0, 1, 2}});

            // The swap of 3 tets makes the edge (2, 3) one of the surface; (0, 1, 2, 3) has it.
            const bool loop = flip.ring == 3 && c.a == 1;
            const bool swapped = swap(m, flip);
            REQUIRE(swapped == (!c.front && !loop));
            if (!swapped) {
                CHECK(labels(m) == before);
                continue;
            }
            const auto after = labels_from(m, of_tet, sheet({Simplex{0, 2, 3}, Simplex{1, 2, 3}}));
            CHECK(after.count({0, 1}) == 0);
            CHECK(labels(m) == after);
            for (const auto& t : m.get_tets()) {
                const auto v = m.oriented_tet_vids(t);
                const std::string name = flip.in_b(Simplex(v.begin(), v.end())) ? "b" : "a";
                CHECK(m.m_tet_attribute[t.tid(m)].tags == CellTag{m.m_tag_name_to_id.at(name)});
            }
            // Tracked are the triangles between a and b, and no other.
            for (const auto& f : m.get_faces()) {
                const auto o = f.switch_tetrahedron(m);
                const bool between =
                    o && m.m_tet_attribute[f.tid(m)].tags != m.m_tet_attribute[o->tid(m)].tags;
                CHECK(m.m_face_attribute[f.fid(m)].m_is_surface_fs == between);
            }
            for (const size_t v : {0, 1}) CHECK(held_as({{v, 2, 3}}) == held);
        }

        // Nor where the tets of one side are not all in O or all off it.
        const auto x = make(flip);
        GrowthMesh3d& m = x->mesh;
        claim(m, [&](const Simplex& t) { return t == flip.tets[2]; });
        const auto before = labels(m);
        CHECK_FALSE(swap(m, flip));
        CHECK(labels(m) == before);
    }

    // Refused with (0, 2, 3) on the domain wall: it would leave the region a.
    Flip flip = flips()[0];
    flip.fill_box(0.);
    const auto x = make(flip);
    GrowthMesh3d& m = x->mesh;
    const auto wall = [&]() {
        const auto& f = m.m_face_attribute[std::get<1>(m.tuple_from_face({{0, 2, 3}}))];
        return f.m_is_bbox_fs >= 0 && !f.m_is_surface_fs;
    };
    REQUIRE(wall());
    CHECK_FALSE(swap(m, flip));
    CHECK(wall());
}

TEST_CASE("growth-cut-points", "[growth]")
{
    // A point nearer than l is found in the cubes around too.
    CutPoints points(1);
    for (const double x : {-.1, 5.}) points.push_back(Vector3d(x, 0, 0));
    CHECK(points.has_near(Vector3d(.5, 0, 0)));
    CHECK(points.has_near(Vector3d(-.1, .6, -.6)));
    CHECK(!points.has_near(Vector3d(1.5, 0, 0)));
    CHECK(!points.has_near(Vector3d(4, 0, 0))); // l away
    points.clear();
    CHECK(!points.has_near(Vector3d(.5, 0, 0)));
}

// ---- The options.

TEST_CASE("growth-smallest-size", "[growth]")
{
    // The refinement of a stalled remeshing reaches l, however long the mesh's target length is.
    const double l = 1e-5;
    const Eigen::MatrixXd V{{0., 0., 0.}, {1., 1., 1.}};
    const json j = with(tolerances(one(offset_of("a", "new", 0.1))), {{"min_edge_length", l}});
    const Parameters p = parameters(j, V);
    REQUIRE(l < 1e-3 * p.l);
    CHECK(p.stuck_refine_floor() == l / p.l);
    // Not where the config gives the floor.
    CHECK(parameters(with(j, {{"stuck_refine_min_scalar", 0.01}}), V).stuck_refine_floor() == 0.01);
}

TEST_CASE("growth-tolerances", "[growth]")
{
    const Eigen::MatrixXd V{{0., 0., 0.}, {1., 1., 1.}};
    const json on = {{"offsets", one(offset_of("a", "new", 0.1))}, {"use_max_tol", true}};
    const auto read = [&](const json& keys) { return parameters(with(on, keys), V); };
    // Each tolerance is a fraction of the distance where no length is given.
    const auto check = [&](const std::string& key, const double fraction, double Parameters::* x) {
        INFO(key);
        CHECK(read({}).*x == fraction * 0.1);
        CHECK(read({{key, 0.003}, {key + "_rel", 0.5}}).*x == 0.003);
        for (const double none : {0., -1.})
            CHECK(read({{key, none}, {key + "_rel", 0.05}}).*x == 0.05 * 0.1);
    };
    check("front_conv", 0.01, &Parameters::front_conv);
    check("max_tol", 0.1, &Parameters::max_tol);
    check("min_edge_length", 0.02, &Parameters::min_edge_length);
    // Off, which is the default: larger than any distance in the mesh, also where a value is given.
    CHECK(!parameters({{"offsets", on["offsets"]}}, V).use_max_tol);
    for (const double given : {-1., 0.003})
        CHECK(read({{"use_max_tol", false}, {"max_tol", given}}).max_tol > std::sqrt(3.));
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto refused = [&](const json& keys, const std::string& what) {
        INFO(keys);
        CHECK_THROWS_WITH(read(keys), ContainsSubstring(what));
    };
    for (const double x : {0.1, inf, nan})
        refused({{"front_conv", x}}, "is not between 0 and target_distance");
    for (const double x : {0., -0.01, 1., inf, nan})
        refused({{"front_conv_rel", x}}, "is not between 0 and target_distance");
    for (const double x : {0.001, inf, nan})
        refused({{"max_tol", x}}, "is not finite and larger than front_conv");
    refused({{"max_tol_rel", 0.01}}, "is not finite and larger than front_conv");
    for (const double x : {inf, nan})
        refused({{"min_edge_length", x}}, "is not positive and finite");
    refused({{"min_edge_length_rel", 0}}, "is not positive and finite");
    for (const double x : {0., -1., 1e-300}) refused({{"length_rel", x}}, "the target length");
    refused({{"num_threads", -1}}, "num_threads -1 is negative");
    refused({{"envelope_size", 0.1}}, "must be below target_distance - front_conv");
}

namespace {
/// The mesh with the engine's stall test, which is protected.
template <int D>
struct StallMesh : GrowthMesh<D>
{
    using Base = GrowthMesh<D>;
    using Base::Base;
    using Base::optimization_stalled;
};

/// stuck_refine_stall_eps 0.1, stop energy 10: a stall if the worst energy falls by at most a tenth
/// of its height above 10 (simwild measures from 1).
template <int D>
void check_stall(Parameters p)
{
    StallMesh<D> mesh(p);
    CHECK(mesh.optimization_stalled(30., 28.5)); // 1.5 of 18.5
    CHECK_FALSE(mesh.optimization_stalled(30., 28.)); // 2 of 18
}
} // namespace

TEST_CASE("growth-stop-energy", "[growth]")
{
    // Growth asks for no quality unless the config does.
    const Eigen::MatrixXd V{{0., 0., 0.}, {1., 1., 1.}};
    const json j = tolerances(one(offset_of("a", "new", 0.1)));
    CHECK(parameters(j, V).stop_energy == 1e30);
    CHECK(parameters(with(j, {{"stop_energy", 100}}), V).stop_energy == 100.);

    check_stall<2>(parameters(with(j, {{"stop_energy", 10}}), V));
    check_stall<3>(parameters(with(j, {{"stop_energy", 10}}), V));
}

namespace {
/// The settings that have a default: `mesh` holds the box a.
template <int D>
void check_growth_settings(const MeshData& mesh)
{
    const auto run = [&](const json& keys) {
        return cells_tagged<D>(grow_offsets(mesh, one(offset_of("a", "new", 0.1)), keys), "new");
    };
    // The envelope has to be smaller than the distance less tau, 0.099, and no smaller bound.
    CHECK_NOTHROW(run({{"envelope_size", 0.02}}));
    CHECK_THROWS(run({{"envelope_size", 0.1}}));
    // No cell meets this stop energy; without the remeshing the offset is as if none were asked.
    const auto remeshed = [&](const bool x) {
        return run({{"stop_energy", 0.1}, {"remeshing_during_optim", x}});
    };
    CHECK(remeshed(false) == run({{"stop_energy", 1e30}}));
    CHECK(remeshed(false) != remeshed(true));
}
} // namespace

TEST_CASE("growth-settings-2d", "[growth][2d]")
{
    check_growth_settings<2>(box_grid<2>({{"a", {{2, 4, 2, 4}}}}));
}

TEST_CASE("growth-settings", "[growth][3d]" + release_only)
{
    check_growth_settings<3>(box_grid<3>({{"a", {{2, 4, 2, 4, 2, 4}}}}));
}

namespace {
/// Several entries of `offsets`: the box a, and b on its right: apart, touching, or touching deep.
template <int D>
void check_growth_several_offsets(const Box<D>& a, const std::map<std::string, Box<D>>& b_at)
{
    const auto mesh = [&](const std::string& where) {
        return box_grid<D>({{"a", a}, {"b", b_at.at(where)}});
    };
    const auto cells = [](const MeshData& m, const std::string& tag) {
        return cells_tagged<D>(m, tag);
    };
    const auto both_of = [](auto x, const auto& y) {
        x.insert(y.begin(), y.end());
        return x;
    };
    const json both = json::array({offset_of("a", "a_new", 0.1), offset_of("b", "b_new", 0.1)});
    // Two entries make the offset of both inputs, each cell tagged by the nearer input's entry.
    for (const std::string& where : {"apart", "touching"}) {
        INFO("b " << where);
        const MeshData two = grow_offsets(mesh(where), both, {});
        const auto of_a = cells(two, "a_new"), of_b = cells(two, "b_new");
        CHECK(!of_a.empty());
        CHECK(!of_b.empty());
        const auto all = both_of(of_a, of_b);
        CHECK(of_a.size() + of_b.size() == all.size());
        const json joint = one(offset_of("a | b", "new", 0.1));
        CHECK(all == cells(grow_offsets(mesh(where), joint, {}), "new"));
        for (const auto& c : all) {
            Eigen::Vector<double, D> x = Eigen::Vector<double, D>::Zero();
            for (const auto& q : c) x += Eigen::Map<const Eigen::Vector<double, D>>(q.data());
            x /= D + 1.;
            const bool nearer_a = box_distance<D>(x, a) <= box_distance<D>(x, b_at.at(where));
            CHECK(nearer_a == (of_a.count(c) == 1));
        }
    }
    // The output tags take the place of the bodies': "ambient" carves b, an existing tag joins.
    const MeshData m = mesh("deep");
    const auto run = [&](const std::string& tag, const json& keys) {
        return grow_offsets(m, one(offset_of("a", tag, 0.1)), keys);
    };
    const json forbid_b = {{"forbidden", {"region b"}}};
    const MeshData fresh = run("new", {}), carved = run("ambient", {});
    // The volume (area) of b, up to the same factor.
    const auto size_of_b = [&](const MeshData& x) {
        double size = 0;
        for (const auto& c : cells(x, "b")) {
            Eigen::Matrix<double, D, D> M;
            for (int i = 0; i < D; ++i)
                for (int k = 0; k < D; ++k) M(i, k) = c[k + 1][i] - c[0][i];
            size += std::abs(M.determinant());
        }
        return size;
    };
    CHECK(size_of_b(fresh) < size_of_b(run("new", forbid_b)));
    CHECK(cells(carved, "b") == cells(fresh, "b"));
    CHECK(cells(carved, "ambient") == both_of(cells(fresh, "ambient"), cells(fresh, "new")));
    const MeshData beside = run("new", forbid_b), joined = run("b", forbid_b);
    CHECK(cells(joined, "b") == both_of(cells(beside, "b"), cells(beside, "new")));
    CHECK(cells(joined, "ambient") == cells(beside, "ambient"));

    const auto refused = [&](const json& offsets, const json& keys, const std::string& what) {
        CHECK_THROWS_WITH(grow_offsets(mesh("apart"), offsets, keys), ContainsSubstring(what));
    };
    // The two keys of topological_offset that a config says in another way here.
    json x = both;
    x[1]["direction"] = "in";
    refused(x, {}, "direction is not a key of topological_growth; select the features");
    refused(both, {{"protected_tags", "b"}}, "list the features of those tags in forbidden");
    x = both;
    x[1]["target_distance"] = 0.2;
    refused(x, {}, "offsets[0] and offsets[1] have different distances");
    x = both;
    x[1]["selection"] = "c";
    refused(x, {}, "Unknown tag in offsets[1].selection");
    x[1] = offset_of("a", "b_new", 0.1);
    refused(x, {}, "two selections may share no cell");
    refused(both, {{"forbidden", {"b"}}}, "forbidden: no tracked feature is named 'b'");
}
} // namespace

TEST_CASE("growth-several-offsets-2d", "[growth][2d]")
{
    check_growth_several_offsets<2>(
        {{1, 2, 3, 4}},
        {{"apart", {{5, 6, 3, 4}}}, {"touching", {{3, 4, 3, 4}}}, {"deep", {{3, 6, 2, 5}}}});
}

TEST_CASE("growth-several-offsets", "[growth][3d]" + release_only)
{
    check_growth_several_offsets<3>(
        {{1, 2, 3, 4, 3, 4}},
        {{"apart", {{5, 6, 3, 4, 3, 4}}},
         {"touching", {{3, 4, 3, 4, 3, 4}}},
         {"deep", {{3, 6, 2, 5, 2, 5}}}});
}

TEST_CASE("growth-on-several-threads", "[growth][3d]" + release_only)
{
    // A run throws if it leaves an inverted cell.
    const MeshData m = box_grid<3>({{"a", {{1, 2, 3, 4, 3, 4}}}, {"b", {{5, 6, 3, 4, 3, 4}}}});
    const json offsets = json::array({offset_of("a", "a_new", 0.1), offset_of("b", "b_new", 0.1)});
    const auto res = topological_growth::topological_growth(
        with(tolerances(offsets), {{"input", "m"}, {"num_threads", 4}}),
        {{"m", m}});
    CHECK(res.second.at("converged") == true);
    CHECK(res.second.at("all_rounded") == true);
}

namespace {
/// Selections by feature name equal the matching expression; tags of faces, edges or points give
/// the offset of the distance to them.
template <int D>
void check_growth_selections(const Box<D>& a, const Box<D>& b)
{
    const double d = 0.1;
    MeshData m = box_grid<D>({{"a", a}, {"b", b}});
    const std::vector<Vector3d> x = points(m);
    // Vertices of the grid off the bodies: v and v + 1 are an edge, with v + 10 a triangle.
    const int wire = D == 2 ? 11 : 335, dot = D == 2 ? 65 : 389, sheet = 383;
    add_tagged(m, CellType::Edge, Eigen::RowVector2i(wire, wire + 1), "wire");
    add_tagged(m, CellType::Point, Eigen::MatrixXi::Constant(1, 1, dot), "dot");
    if (D == 3)
        add_tagged(
            m,
            CellType::Triangle,
            Eigen::RowVector3i(sheet, sheet + 1, sheet + 10),
            "sheet");

    const auto new_cells = [&](const std::string& selection, const int rounds) {
        const json offsets = one(offset_of(selection, "new", d));
        return cells_tagged<D>(grow_offsets(m, offsets, {{"max_rounds", rounds}}), "new");
    };
    const std::map<std::string, std::string> same = {
        {"region a", "a"},
        {"region a ; region b", "a | b"},
        {D == 2 ? "curve a | ambient" : "surface a | ambient", "a & ambient"},
        {D == 2 ? "point at a, ambient, b" : "curve a | ambient | b", "a & ambient & b"}};
    for (const auto& [name, expression] : same) {
        INFO(name);
        const auto cells = new_cells(name, 2);
        CHECK(!cells.empty());
        CHECK(cells == new_cells(expression, 2));
    }
    CHECK_THROWS_WITH(new_cells("region c", 2), ContainsSubstring("named 'region c'"));

    std::vector<std::string> selections = {"wire", "dot", "wire | dot"};
    if (D == 3) selections.insert(selections.end(), {"sheet", "sheet | wire"});
    for (const std::string& selection : selections) {
        INFO(selection);
        const auto selects = [&](const char* tag) { return selection.find(tag) != selection.npos; };
        InputDistance input;
        if (selects("wire")) input.add_segment(x[wire], x[wire + 1]);
        if (selects("dot")) input.add_segment(x[dot], x[dot]);
        if (selects("sheet")) input.add_triangle(x[sheet], x[sheet + 1], x[sheet + 10]);
        input.build();
        double farthest = 0;
        for (const auto& cell : new_cells(selection, 40)) {
            for (const auto& corner : cell) {
                Vector3d p = Vector3d::Zero();
                std::copy(corner.begin(), corner.end(), p.data());
                farthest = std::max(farthest, input(p));
            }
        }
        CHECK(std::abs(farthest - d) <= 0.011 * d); // tau is 0.01 d
    }

    // One that selects nothing is a warning, and the mesh comes back as it is.
    const MeshData out = topological_growth::topological_growth(
                             with(tolerances(one(offset_of("a & !a", "new", d))), {{"input", "m"}}),
                             {{"m", m}})
                             .first.at("mesh");
    CHECK(out.V.rows() == m.V.rows());
    CHECK(
        out.cells.at(cell_type<D>).connectivity.rows() ==
        m.cells.at(cell_type<D>).connectivity.rows());
}
} // namespace

TEST_CASE("growth-selections-2d", "[growth][2d]")
{
    check_growth_selections<2>({{1, 2, 3, 4}}, {{3, 4, 3, 4}});
}

TEST_CASE("growth-selections", "[growth][3d]" + release_only)
{
    check_growth_selections<3>({{1, 2, 3, 4, 3, 4}}, {{3, 4, 3, 4, 3, 4}});
}

TEST_CASE("growth-labelled-envelope", "[growth][3d]" + release_only)
{
    // simwild's labelled envelope: handed on with the offset's boundary; refused if the mesh is
    // outside it.
    const MeshData m = box_grid<3>({{"a", {{3, 4, 3, 4, 3, 4}}}});
    MeshData envelope =
        simwild::simwild({{"input", "m"}, {"max_iterations", 0}, {"num_threads", 0}}, {{"m", m}})
            .first.at("envelope");
    const auto run = [&]() {
        const json keys = {{"input", "m"}, {"envelope", "e"}, {"max_rounds", 2}};
        return topological_growth::topological_growth(
                   with(tolerances(one(offset_of("a", "new", 0.1))), keys),
                   {{"m", m}, {"e", envelope}})
            .first;
    };
    const auto out = run();
    CHECK(!cells_tagged<3>(out.at("mesh"), "new").empty());
    const auto& given = envelope.cells.at(CellType::Triangle);
    const auto& made = out.at("envelope").cells.at(CellType::Triangle);
    CHECK(made.connectivity.rows() > given.connectivity.rows());
    const auto& labels = made.attributes.at("tags").labels;
    CHECK(std::count(labels.begin(), labels.end(), "new") == 1);

    envelope.V.array() += 0.01; // about three times envelope_size
    CHECK_THROWS_WITH(run(), ContainsSubstring("held faces outside the envelopes"));
}

// ---- Claims.

namespace {
/// A body with a well, narrower above its lowest layer: vertices near the axis are 1 from the walls
/// below and 0.65 above. `axis_p` gets one of the upper part.
template <int D>
MeshData body_with_well(std::array<double, D>& axis_p)
{
    // The coordinates across the well, in the lower and in the upper part, and along it.
    const std::vector<double> low = {-9, -1, 0, 1, 1.5, 2.5, 3.5, 11.5},
                              up = {-9, -1, 0.35, 1, 1.5, 2.15, 3.5, 11.5},
                              along = {-9, -2, -1, 0, 0.5, 1, 1.5, 9};
    const int n = int(low.size());
    using Point = std::array<int, D>; // the last coordinate is along the well
    const auto number = [&](const Point& at) {
        int v = 0;
        for (const int i : at) v = n * v + i;
        return v;
    };
    int nv = 1;
    for (int k = 0; k < D; ++k) nv *= n;
    Eigen::MatrixXd V(nv, D);
    std::vector<Eigen::RowVector<int, D + 1>> cells;
    std::vector<bool> in_body;
    for (int v = 0; v < nv; ++v) {
        Point at;
        for (int k = D, rest = v; k-- > 0; rest /= n) at[k] = rest % n;
        for (int k = 0; k + 1 < D; ++k) V(v, k) = (at[D - 1] < 5 ? low : up)[at[k]];
        V(v, D - 1) = along[at[D - 1]];
        if (std::any_of(at.begin(), at.end(), [&](const int i) { return i == n - 1; })) continue;
        const auto between = [&](const int k, const int a, const int b) {
            return a <= at[k] && at[k] < b;
        };
        bool body = between(D - 1, 1, 6), well = !between(D - 1, 1, 2);
        for (int k = 0; k + 1 < D; ++k) {
            body = body && between(k, 1, 6);
            well = well && between(k, 2, 5);
        }
        each_simplex_of_cube<D>(at, number, [&](const auto& cell) {
            cells.push_back(cell);
            in_body.push_back(body && !well);
        });
    }
    Point p;
    p.fill(3);
    p.back() = 5;
    for (int k = 0; k < D; ++k) axis_p[k] = V(number(p), k);
    Eigen::MatrixXi C(cells.size(), D + 1);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(cells.size(), 2);
    for (size_t i = 0; i < cells.size(); ++i) {
        C.row(i) = cells[i];
        tags(i, in_body[i] ? 0 : 1) = 1;
    }
    return tagged_mesh<D>(V, C, tags, {"a", "ambient"});
}

template <class Cells>
int euler_characteristic(const Cells& cells)
{
    std::set<std::vector<std::array<double, 3>>> faces;
    for (const auto& c : cells)
        for (size_t subset = 1; subset < size_t(1) << c.size(); ++subset) {
            auto& f = faces;
            std::vector<std::array<double, 3>> x;
            for (size_t k = 0; k < c.size(); ++k)
                if (subset >> k & 1) {
                    x.push_back({});
                    std::copy(c[k].begin(), c[k].end(), x.back().begin());
                }
            f.insert(x);
        }
    int x = 0;
    for (const auto& f : faces) x += f.size() % 2 ? 1 : -1;
    return x;
}

/// O grows to the well's axis, leaving a gap with no gap cut due; only partial_takes() enters it
/// from the bottom, where the two parts meet.
template <int D>
void check_growth_partial_takes()
{
    std::array<double, D> axis_p;
    const MeshData m = body_with_well<D>(axis_p);
    const MeshData out = grow_offsets(
        m,
        one(offset_of("a", "new", 1.)),
        {{"front_conv", 0.25},
         {"min_edge_length", 100.},
         {"remeshing_during_optim", false},
         {"max_rounds", 20}});
    auto all = cells_tagged<D>(out, "a");
    CHECK(euler_characteristic(all) == 1);
    const auto in_new = cells_tagged<D>(out, "new");
    all.insert(in_new.begin(), in_new.end());
    CHECK(euler_characteristic(all) == 1);
    const auto at_p = [&](const auto& cells) {
        return std::any_of(cells.begin(), cells.end(), [&](const Corners<D>& c) {
            return std::find(c.begin(), c.end(), axis_p) != c.end();
        });
    };
    CHECK(at_p(in_new));
    CHECK(!at_p(cells_tagged<D>(out, "ambient")));
}
} // namespace

TEST_CASE("growth-partial-takes-2d", "[growth][2d]")
{
    check_growth_partial_takes<2>();
}

TEST_CASE("growth-partial-takes", "[growth][3d]")
{
    check_growth_partial_takes<3>();
}

TEST_CASE("growth-front-beside-a-forbidden-body", "[growth][3d]" + release_only)
{
    // The offset of a grows along the forbidden body b that a touches. The remeshing leaves two
    // front vertices on b inside the level set; they must still reach it.
    const Box<3> a = {{3, 3, 3, 3, 3, 3}};
    const double d = 0.15, tau = 0.01 * d;
    const MeshData out = grow_offsets(
        box_grid<3>({{"a", a}, {"b", {{4, 5, 2, 4, 2, 4}}}}),
        one(offset_of("a", "new", d)),
        {{"forbidden", {"region b"}},
         {"use_max_tol", true},
         {"max_tol", 3 * tau},
         {"stop_energy", 30},
         {"max_rounds", 3}});
    std::set<std::array<double, 3>> of_new, free;
    for (const auto& c : cells_tagged<3>(out, "new")) of_new.insert(c.begin(), c.end());
    for (const auto& c : cells_tagged<3>(out, "ambient")) free.insert(c.begin(), c.end());
    size_t n = 0;
    for (const auto& p : of_new) {
        if (!free.count(p)) continue;
        ++n;
        CHECK(std::abs(box_distance<3>(Vector3d(p[0], p[1], p[2]), a) - d) <= 1.001 * tau);
    }
    CHECK(n > 0);
}

// ---- Cuts.

TEST_CASE("growth-cuts-two-front-edges", "[growth][3d]" + release_only)
{
    // Two front edges from one vertex, almost in line, both past max_tol: the cut of either alone
    // folds the front at the other, so one trial makes both cuts.
    const double r = 0.01, distance = 0.1, max_tol = 0.01;
    const auto d = [&](const Vector3d& p) {
        return (p.cwiseAbs().array() - r).max(0.).matrix().norm();
    };
    // A triangulation of the surface of [-1, 1]^3.
    Eigen::Matrix<double, 18, 3, Eigen::RowMajor> P;
    P << -1, -1, -1, 1, -1, -1, -1, 1, -1, 1, 1, -1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, -0.65,
        0, 1, 0.65, -0.01, 1, 0.65, 0.01, 1, 0, 0.06, 1, 0, -0.06, 1, 0, 0, -1, -1, 0, 0, 1, 0, 0,
        0, -1, 0, 0, 1, 0;
    Eigen::Matrix<int, 32, 3, Eigen::RowMajor> F;
    F << 8, 9, 10, 8, 10, 11, 8, 12, 9, 8, 11, 6, 11, 7, 6, 11, 10, 7, 8, 4, 12, 12, 4, 5, 12, 5, 9,
        8, 6, 4, 9, 10, 5, 10, 5, 7, 13, 0, 2, 13, 2, 3, 13, 3, 1, 13, 1, 0, 14, 0, 4, 14, 4, 6, 14,
        6, 2, 14, 2, 0, 15, 1, 3, 15, 3, 7, 15, 7, 5, 15, 5, 1, 16, 0, 1, 16, 1, 5, 16, 5, 4, 16, 4,
        0, 17, 2, 6, 17, 6, 7, 17, 7, 3, 17, 3, 2;
    // The body [-r, r]^3, then layers to the level set and to the box.
    const int n = int(P.rows());
    Eigen::MatrixXd V = Eigen::MatrixXd::Zero(1 + 3 * n, 3);
    for (int i = 0; i < n; ++i) {
        double in = 0., out = 1.;
        for (int k = 0; k < 60; ++k) {
            const double t = (in + out) / 2.;
            (d(t * P.row(i).transpose()) < distance ? in : out) = t;
        }
        V.row(1 + i) = r * P.row(i);
        V.row(1 + n + i) = out * P.row(i);
        V.row(1 + 2 * n + i) = P.row(i);
    }
    Eigen::MatrixXi T(7 * F.rows(), 4);
    for (Eigen::Index i = 0; i < F.rows(); ++i) {
        std::array<int, 3> f = {{F(i, 0) + 1, F(i, 1) + 1, F(i, 2) + 1}};
        std::sort(f.begin(), f.end());
        T.row(i) << 0, f[0], f[1], f[2];
        for (const int k : {0, 1}) {
            const int in = k * n, out = in + n;
            const Eigen::Index at = F.rows() + 6 * i + 3 * k;
            T.row(at) << in + f[0], in + f[1], in + f[2], out + f[2];
            T.row(at + 1) << in + f[0], in + f[1], out + f[1], out + f[2];
            T.row(at + 2) << in + f[0], out + f[0], out + f[1], out + f[2];
        }
    }
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(T.rows(), 2);
    tags.col(0).head(F.rows()).setOnes();
    tags.col(1).tail(T.rows() - F.rows()).setOnes();
    const MeshData grown = grow_offsets(
        tagged_mesh<3>(V, T, tags, {"a", "ambient"}),
        one(offset_of("a", "new", distance)),
        {{"use_max_tol", true},
         {"max_tol", max_tol},
         {"remeshing_during_optim", false},
         {"max_rounds", 1}});
    // The front: the faces of one cell of the offset that are not on the body.
    std::map<std::array<std::array<double, 3>, 3>, int> cells_at;
    for (const auto& c : cells_tagged<3>(grown, "new"))
        for (size_t i = 0; i < 4; ++i)
            ++cells_at[{{c[i == 0 ? 1 : 0], c[i < 2 ? 2 : 1], c[i < 3 ? 3 : 2]}}];
    size_t n_front = 0;
    for (const auto& [f, count] : cells_at) {
        const auto x = [&g = f](const size_t i) { return Vector3d(g[i][0], g[i][1], g[i][2]); };
        if (count != 1 || d((x(0) + x(1) + x(2)) / 3.) < 1e-12) continue;
        ++n_front;
        for (size_t i = 0; i < 3; ++i) CHECK(d((x(i) + x((i + 1) % 3)) / 2.) >= distance - max_tol);
    }
    CHECK(n_front > 0);
}

TEST_CASE("growth-limit-of-the-cuts-at-a-vertex-2d", "[growth][2d]")
{
    // The edge (7, 8) runs just above a corner of the level set: each cut at its farthest point
    // leaves an edge hardly lower, so the cuts at a vertex must be limited.
    const double r = 0.01; // how much higher vertex 8 is than the corner
    Eigen::MatrixXd V(9, 2);
    V << -4, -3, 5, -3, 5, 4, -4, 4, -2, 0, 1.2, 0, 2, 1, -1, 1, 2 - std::sqrt(1 - r * r), 1 + r;
    Eigen::MatrixXi F(12, 3);
    F << 4, 5, 7, 5, 6, 7, 7, 6, 8, 0, 1, 5, 0, 5, 4, 1, 6, 5, 1, 2, 6, 2, 8, 6, 2, 3, 8, 3, 7, 8,
        3, 4, 7, 3, 0, 4;
    MeshData m = ambient_mesh<2>(V, F);
    add_tagged(m, CellType::Edge, Eigen::MatrixXi{{4, 5}}, "a");
    add_tagged(m, CellType::Point, Eigen::MatrixXi::Constant(1, 1, 6), "a");
    const MeshData out = grow_offsets(
        m,
        one(offset_of("a", "new", 1.)),
        with(
            touches_itself,
            {{"front_conv", 1e-4},
             {"use_max_tol", true},
             {"max_tol", 4e-4},
             {"length_rel", 0.05}}));
    CHECK(!cells_tagged<2>(out, "new").empty());
}

TEST_CASE("growth-gap-cut-due-after-the-cuts-2d", "[growth][2d]")
{
    // The input b touches the forbidden a in vertex 20: a gap cut is due after the cuts there.
    Eigen::MatrixXd V(21, 2);
    V << 0, 0, 0, 0.5, 0, 1, 0.5, 0, 0.5, 1, 1, 0, 1, 0.5, 1, 1, 0.805, 0.296, 0.506, 0.202, 0.089,
        0.922, 0.195, 0.82, 0.219, 0.52, 0.5, 0.728, 0.882, 0.826, 0.255, 0.061, 0.366, 0.099,
        0.372, 0.401, 0.534, 0.623, 0.297, 0.323, 0.415, 0.336;
    Eigen::MatrixXi F(32, 3);
    F << 11, 13, 4, 14, 6, 7, 6, 14, 18, 14, 13, 18, 4, 14, 7, 13, 14, 4, 8, 6, 18, 6, 8, 5, 8, 3,
        5, 10, 4, 2, 10, 11, 4, 1, 10, 2, 11, 10, 1, 3, 15, 0, 20, 8, 18, 12, 13, 11, 12, 11, 1, 13,
        12, 18, 16, 3, 9, 16, 15, 3, 20, 16, 9, 12, 19, 17, 19, 20, 17, 16, 19, 15, 19, 16, 20, 19,
        1, 0, 15, 19, 0, 3, 8, 9, 8, 20, 9, 17, 20, 18, 12, 17, 18, 19, 12, 1;
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(32, 3);
    for (int f = 0; f < 32; ++f) tags(f, f < 27 ? 0 : f < 29 ? 1 : 2) = 1;
    const MeshData out = grow_offsets(
        tagged_mesh<2>(V, F, tags, {"ambient", "b", "a"}),
        one(offset_of("b", "new", 0.06)),
        {{"front_conv", 6e-5},
         {"use_max_tol", true},
         {"max_tol", 2.4e-4},
         {"forbidden",
          {"region a", "curve a | ambient", "point at a, ambient", "point at a, ambient, outside"}},
         {"length_rel", 0.05},
         {"max_rounds", 3}});
    CHECK(!cells_tagged<2>(out, "new").empty());
}

namespace {
/// O, the box `o`, gives up its cells at beyond vertices; the edge from p to q it keeps is beyond
/// the level set at its middle only and must be cut there.
template <int D>
void check_growth_give_up_cuts(
    const Box<D>& a,
    const Box<D>& c,
    const Box<D>& o,
    const Vector3d& p,
    const Vector3d& q)
{
    Prepared<D> x(
        box_grid<D>({{"a", a}, {"c", c}}),
        with(
            with(tolerances(one(offset_of("a | c", "new", 0.4))), touches_itself),
            {{"remeshing_during_optim", false}}));
    Growth<D> growth(x.mesh);
    claim(x.mesh, [&](const Simplex& s) {
        return box_distance<D>(centroid<D>(x.mesh, s), o) == 0.;
    });
    REQUIRE(!point_between(points(x.mesh), p, q));
    growth.run();
    CHECK(x.mesh.m_converged);
    CHECK(point_between(points(x.mesh), p, q));
}
} // namespace

TEST_CASE("growth-give-up-cuts-2d", "[growth][2d]")
{
    check_growth_give_up_cuts<2>(
        {{1, 1, 2, 2}},
        {{5, 5, 2, 2}},
        {{2, 4, 3, 4}},
        Vector3d(-0.25, 0., 0.),
        Vector3d(0., 0., 0.));
}

TEST_CASE("growth-give-up-cuts", "[growth][3d]")
{
    // To the root cut of the edge from (-0.25, 0, 0) to (0, 0.25, 0).
    const double s = 0.4 / std::sqrt(2.) - 0.25;
    check_growth_give_up_cuts<3>(
        {{1, 1, 2, 2, 3, 4}},
        {{5, 5, 2, 2, 3, 4}},
        {{2, 4, 3, 4, 3, 4}},
        Vector3d(0., 0., 0.),
        Vector3d(s - 0.25, s, 0.));
}

namespace {
/// The edge between the root cuts at w = (0, 0.9) runs 0.13 past the level set, 0.1 from w, with
/// l = 0.15: a rise cut is due there.
template <int D>
void check_growth_rise_cut_near_a_vertex()
{
    Eigen::MatrixXd V = Eigen::MatrixXd::Zero(D == 2 ? 9 : 19, D);
    V.topLeftCorner(9, 2) << -4, -4, 4, -4, 4, 4, -4, 4, -0.8, 0, 0.8, 0, -0.7, 0.55, 0.7, 0.55, 0,
        0.9;
    Eigen::MatrixXi C(12, 3);
    C << 4, 5, 7, 4, 7, 6, 6, 7, 8, 8, 2, 3, 3, 6, 8, 7, 2, 8, 3, 4, 6, 5, 2, 7, 0, 4, 3, 1, 2, 5,
        0, 1, 5, 0, 5, 4;
    if constexpr (D == 3) {
        const Eigen::MatrixXi F = C;
        C.resize(40, 4);
        for (const int up : {0, 1}) {
            const int n = 9 + 5 * up, t = 20 * up; // the middle, then the corners
            V.row(n) << 0, 0, 8 * up - 4;
            C.block(t, 0, 12, 4) << F, Eigen::VectorXi::Constant(12, n);
            for (int i = 0; i < 4; ++i) {
                const int j = (i + 1) % 4;
                V.row(n + 1 + i) << V(i, 0), V(i, 1), 8 * up - 4;
                C.row(t + 12 + i) << j, i, n + 1 + j, n;
                C.row(t + 16 + i) << i, n + 1 + i, n + 1 + j, n;
            }
        }
    }
    MeshData m = ambient_mesh<D>(V, C);
    Eigen::MatrixXi inputs(2, 1);
    inputs << 4, 5;
    add_tagged(m, CellType::Point, inputs, "a");
    const MeshData out = grow_offsets(
        m,
        one(offset_of("a", "new", 1.)),
        with(
            touches_itself,
            {{"use_max_tol", true},
             {"max_tol", 0.1},
             {"min_edge_length", 0.15},
             {"remeshing_during_optim", false},
             {"max_rounds", 1}}));
    CHECK(point_between(points(out), Vector3d(-0.2, 0.8, 0), Vector3d(0.2, 0.8, 0)));
}
} // namespace

TEST_CASE("growth-rise-cut-near-a-vertex-2d", "[growth][2d]")
{
    // A rise cut is left out near an earlier cut of the pass or trial, not near an old vertex.
    check_growth_rise_cut_near_a_vertex<2>();
}

TEST_CASE("growth-rise-cut-near-a-vertex", "[growth][3d]")
{
    check_growth_rise_cut_near_a_vertex<3>();
}

namespace {
/// Before the pass from the input an edge is cut where it runs beyond the level set by more than
/// tau, or by more than l from a contact with the forbidden b (nearer cuts make folds).
void check_growth_start_cuts(MeshData mesh, const std::string& side, const double h)
{
    const double tau = 0.01, l = 0.02;
    // The grid plane in the gap, moved off the middle, so edges to it run over the middle.
    for (Eigen::Index r = 0; r < mesh.V.rows(); ++r)
        if (mesh.V(r, 0) == 0.) mesh.V(r, 0) = 0.5 * h;
    const Vector3d contact(-h, -h, 0.), free(-h, 0., 0.), over(1.5 * h, 0., 0.);
    for (const double past : {0.03, 0.015}) { // of the middle, off the level set
        INFO("past the level set by " << past);
        const auto out = points(grow_offsets(
            mesh,
            one(offset_of("a | c", "new", h - past)),
            {{"front_conv", tau},
             {"min_edge_length", l},
             {"forbidden", json::array({"region b", side + " ambient | b"})},
             {"self_contact", true},
             {"remeshing_during_optim", false},
             {"max_rounds", 1}}));
        CHECK(point_between(out, free, free + over));
        CHECK(point_between(out, contact, contact + over) == (past > l));
    }
}
} // namespace

TEST_CASE("growth-start-cuts-at-a-contact-2d", "[growth][2d]")
{
    check_growth_start_cuts(
        box_grid<2>({{"a", {{2, 2, 3, 3}}}, {"c", {{5, 5, 3, 3}}}, {"b", {{2, 2, 2, 2}}}}),
        "curve",
        0.25);
}

TEST_CASE("growth-start-cuts-at-a-contact", "[growth][3d]")
{
    check_growth_start_cuts(
        box_grid<3>(
            {{"a", {{0, 0, 1, 1, 1, 2}}}, {"c", {{3, 3, 1, 1, 1, 2}}}, {"b", {{0, 0, 0, 0, 1, 2}}}},
            4),
        "surface",
        0.5);
}

// ---- The remeshing.

TEST_CASE("growth-input-envelope-with-a-tagged-curve-2d", "[growth][2d]")
{
    // A far tagged curve changes no cell of the input a & !b, part of whose boundary has only b's
    // label: an edge stores the curves' names before its envelopes' labels.
    MeshData m =
        box_grid<2>({{"a", {{1, 2, 2, 5}}}, {"both", {{3, 4, 2, 5}}}, {"b", {{5, 6, 2, 5}}}});
    auto& x = m.cells.at(CellType::Triangle).attributes.at("tags");
    const DataMatrix<uint8_t> of = x.integers().template cast<uint8_t>();
    DataMatrix<uint8_t> tags(of.rows(), 3);
    tags << of.col(0) + of.col(1), of.col(2) + of.col(1), of.col(3);
    x = {tags, {"a", "b", "ambient"}, {}};
    // The input's cells after a remeshing.
    const auto input = [](const MeshData& in) {
        const MeshData out =
            grow_offsets(in, one(offset_of("a & !b", "new", 0.1)), {{"stop_energy", 0.1}});
        auto cells = cells_tagged<2>(out, "a");
        for (const auto& c : cells_tagged<2>(out, "b")) cells.erase(c);
        return cells;
    };
    const auto alone = input(m);
    CHECK(!alone.empty());
    add_tagged(m, CellType::Edge, Eigen::MatrixXi{{68, 69}, {69, 70}}, "curve");
    CHECK(alone == input(m));
}

namespace {
/// A body whose corners are no doubles: rounded on reading, before the envelopes are built, they
/// must stay there. `corner`, `side`: its lowest corner and size.
template <int D>
void check_exact_input_positions(MeshData m, const double corner, const double side)
{
    const auto moved = [](const double x) { return std::lround(192 * x) + 1; };
    for (Eigen::Index v = 0; v < m.V.rows(); ++v) {
        if (m.V.row(v).cwiseAbs().maxCoeff() == 1) continue;
        m.V_exact.rows.push_back(v);
        for (int k = 0; k < m.V.cols(); ++k) {
            const long p = k == 0 ? moved(m.V(v, 0)) : std::lround(192 * m.V(v, k));
            m.V_exact.values.push_back(std::to_string(p) + "/192");
        }
        m.V(v, 0) = moved(m.V(v, 0)) / 192.;
    }
    for (const bool zero_width : {false, true}) {
        INFO("zero width " << zero_width);
        const MeshData out = grow_offsets(
            m,
            one(offset_of("a", "new", 0.1)),
            {{"zero_width_envelope", zero_width}, {"stop_energy", 0.1}});
        if (!zero_width) {
            CHECK(out.V_exact.empty());
            continue;
        }
        const std::set<int64_t> exact(out.V_exact.rows.begin(), out.V_exact.rows.end());
        // to_double() may give the double next to the nearest one.
        for (int c = 0; c < (1 << D); ++c) {
            Eigen::RowVectorXd x(D);
            for (int k = 0; k < D; ++k) x[k] = corner + (c >> k & 1) * side;
            x[0] = moved(x[0]) / 192.;
            int n = 0;
            for (Eigen::Index v = 0; v < out.V.rows(); ++v)
                n += (out.V.row(v).head(D) - x).norm() < 1e-15 && exact.count(v) == 0;
            CHECK(n == 1);
        }
    }
}
} // namespace

TEST_CASE("growth-exact-input-positions-2d", "[growth][2d]")
{
    check_exact_input_positions<2>(box_grid<2>({{"a", {{3, 4, 3, 4}}}}), -0.25, 0.5);
}

TEST_CASE("growth-exact-input-positions", "[growth][3d]")
{
    check_exact_input_positions<3>(box_grid<3>({{"a", {{1, 2, 1, 2, 1, 2}}}}, 4), -0.5, 1);
}

namespace {
/// A round as the log lists it; a row of 3D swaps counts as one pass.
struct GrowthRound
{
    bool undone = false;
    std::string passes;
    int refined = 0;
};

/// The pass from the input is undone more than once; every round ends with a remeshing.
template <int D>
std::vector<GrowthRound> undone_growth_rounds()
{
    json j = tolerances(one(offset_of("a | c", "new", D == 2 ? 0.2 : 0.5)));
    j["stop_energy"] = 1;
    j["max_rounds"] = 6;
    std::unique_ptr<Prepared<D>> x;
    if constexpr (D == 2) {
        x = std::make_unique<Prepared<D>>(
            box_grid<2>({{"a", {{2, 2, 2, 2}}}, {"c", {{4, 4, 3, 3}}}}),
            j);
    } else {
        j["front_conv"] = 0.05; // coarser than in 2D, to be fast
        j["min_edge_length"] = 0.1;
        j["length_rel"] = 2;
        x = std::make_unique<Prepared<D>>(
            box_grid<3>({{"a", {{0, 0, 0, 0, 0, 0}}}, {"c", {{2, 2, 1, 1, 0, 0}}}}, 4),
            j);
    }
    std::ostringstream text;
    const auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(text);
    logger().sinks().push_back(sink);
    x->mesh.grow();
    logger().sinks().pop_back();

    std::istringstream log(text.str());
    std::vector<GrowthRound> rounds;
    GrowthRound r;
    for (std::string line; std::getline(log, line);) {
        const auto has = [&](const std::string& y) { return line.find(y) != std::string::npos; };
        for (const std::string pass : {"split", "collapse", "swap", "smoothing"})
            if (has(pass) && has(" prepare time") && !r.passes.ends_with(pass))
                r.passes += " " + pass;
        if (has("[stuck-refine A]")) ++r.refined;
        if (!has("[grow] round") || !has(": front ")) continue;
        r.undone = has("first pass undone");
        rounds.push_back(r);
        r = GrowthRound();
    }
    return rounds;
}

/// The engine's passes in the order of mesh_improvement() with interleaved_smoothing.
void check_remeshing_order(const std::vector<GrowthRound>& rounds)
{
    size_t kept = 0;
    for (const GrowthRound& r : rounds) {
        if (r.undone)
            CHECK(r.passes == " split swap");
        else if (++kept == 1)
            CHECK(r.passes == " collapse swap split smoothing collapse smoothing swap smoothing");
        else
            CHECK(r.passes == " split smoothing collapse smoothing swap smoothing");
    }
    CHECK(kept >= 2);
    CHECK(kept < rounds.size());
}

/// The stall refinement; rounds with an undone pass do not count.
void check_stall_rounds(const std::vector<GrowthRound>& rounds)
{
    size_t undone = 0, kept = 0;
    int refined = 0;
    for (const GrowthRound& r : rounds) {
        ++(r.undone ? undone : kept);
        if (kept < 2)
            CHECK(r.refined == 0);
        else
            refined += r.refined;
    }
    CHECK(undone >= 2); // so many readings that they would make a stall
    CHECK(refined > 0);
}
} // namespace

TEST_CASE("growth-remeshing-rounds-2d", "[growth][2d]")
{
    const auto rounds = undone_growth_rounds<2>();
    check_remeshing_order(rounds);
    check_stall_rounds(rounds);
}

TEST_CASE("growth-remeshing-rounds", "[growth][3d]")
{
    const auto rounds = undone_growth_rounds<3>();
    check_remeshing_order(rounds);
    check_stall_rounds(rounds);
}
