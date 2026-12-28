#include <wmtk/TriMesh.h>
#include <wmtk/history/BinaryIO.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/InputHistory.hpp>
#include <wmtk/history/Replay.hpp>
#include <wmtk/history/VolumeHistory.hpp>
#include <wmtk/io/ComponentIO.hpp>
#include <wmtk/utils/FeatureInputs.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <set>
#include <string>

using namespace wmtk;

namespace {

/// A rows x cols grid of vertices on the unit square, two triangles per cell.
std::vector<Eigen::Vector3d> make_grid(TriMesh& m, int rows, int cols)
{
    std::vector<Eigen::Vector3d> pos;
    std::vector<std::array<size_t, 3>> tris;
    const auto id = [cols](int i, int j) { return size_t(i * cols + j); };
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            pos.emplace_back(double(i) / (rows - 1), double(j) / (cols - 1), 0.0);
        }
    }
    for (int i = 0; i + 1 < rows; ++i) {
        for (int j = 0; j + 1 < cols; ++j) {
            tris.push_back({{id(i, j), id(i + 1, j), id(i + 1, j + 1)}});
            tris.push_back({{id(i, j), id(i + 1, j + 1), id(i, j + 1)}});
        }
    }
    m.init(pos.size(), tris);
    return pos;
}

/// Whether the replay holds the mesh's state: the same live vertex and face slots, and every
/// live face with the same corners in the same order.
bool same_state(const TriMesh& m, const history::Replay& r, std::string& why)
{
    std::vector<uint8_t> v_alive(m.vert_capacity(), 0), f_alive(m.tri_capacity(), 0);
    for (const auto& v : m.get_vertices()) v_alive[v.vid(m)] = 1;
    for (const auto& f : m.get_faces()) f_alive[f.fid(m)] = 1;

    const size_t nv = std::max(v_alive.size(), r.vertex_alive().size());
    for (size_t v = 0; v < nv; ++v) {
        const bool a = v < v_alive.size() && v_alive[v];
        const bool b = v < r.vertex_alive().size() && r.vertex_alive()[v];
        if (a != b) {
            why = "vertex " + std::to_string(v) +
                  (a ? " live in the mesh only" : " live in the replay only");
            return false;
        }
    }
    const size_t nf = std::max(f_alive.size(), r.face_alive().size());
    for (size_t f = 0; f < nf; ++f) {
        const bool a = f < f_alive.size() && f_alive[f];
        const bool b = f < r.face_alive().size() && r.face_alive()[f];
        if (a != b) {
            why = "face " + std::to_string(f) +
                  (a ? " live in the mesh only" : " live in the replay only");
            return false;
        }
        if (!a) continue;
        const auto t = m.oriented_tri_vids(f);
        const auto& u = r.faces()[f];
        if (t[0] != u[0] || t[1] != u[1] || t[2] != u[2]) {
            why = "face " + std::to_string(f) + " differs";
            return false;
        }
    }
    return true;
}

/// Runs `n_ops` random operations on `m`, replaying each recorded edit as it lands and
/// requiring the replay to match the mesh after every one.
void run_and_check(
    TriMesh& m,
    const history::Recorder& rec,
    history::Replay& r,
    int n_ops,
    unsigned seed)
{
    std::mt19937 rng(seed);
    size_t applied = 0;
    size_t committed = 0;
    for (int i = 0; i < n_ops; ++i) {
        const int dice = int(rng() % 20);
        std::vector<TriMesh::Tuple> out;
        if (dice == 0) {
            m.consolidate_mesh();
        } else if (dice < 4) {
            const auto faces = m.get_faces();
            m.split_face(faces[rng() % faces.size()], out);
        } else {
            const auto edges = m.get_edges();
            const auto& e = edges[rng() % edges.size()];
            if (dice < 9) {
                m.split_edge(e, out);
            } else if (dice < 15) {
                m.collapse_edge(e, out);
            } else {
                m.swap_edge(e, out);
            }
        }
        const auto& edits = rec.history().edits;
        for (; applied < edits.size(); ++applied) r.apply(edits[applied]);
        committed = applied;
        std::string why;
        const bool same = same_state(m, r, why);
        INFO("after operation " << i << ", edit " << committed << ": " << why);
        REQUIRE(same);
    }
    REQUIRE(committed > size_t(n_ops) / 4);
    std::set<history::EditKind> kinds;
    for (const auto& e : rec.history().edits) kinds.insert(e.kind);
    // Every kind the TriMesh operations record: the test exercises all of them.
    REQUIRE(kinds.size() == 5);
}

/// Writes a history by hand, byte by byte, as the format lays it out: for files no recording
/// makes.
struct Bytes
{
    std::vector<uint8_t> b;
    Bytes& raw(const std::string& s)
    {
        b.insert(b.end(), s.begin(), s.end());
        return *this;
    }
    Bytes& u8(uint8_t x)
    {
        b.push_back(x);
        return *this;
    }
    Bytes& vi(uint64_t n)
    {
        do {
            uint8_t x = n & 0x7F;
            n >>= 7;
            if (n) x |= 0x80;
            b.push_back(x);
        } while (n);
        return *this;
    }
    Bytes& pos(double x, double y, double z)
    {
        for (const double c : {x, y, z}) {
            const auto* p = reinterpret_cast<const uint8_t*>(&c);
            b.insert(b.end(), p, p + sizeof(double));
        }
        return *this;
    }
    /// "WMTKHIST", version 7, three corners.
    Bytes& header() { return raw("WMTKHIST").u8(7).u8(0).u8(0).u8(0).u8(3); }
    /// No metadata, no output or input vertex ids.
    Bytes& trailer() { return vi(0).vi(0).vi(0); }
};

} // namespace

TEST_CASE("history-replay-matches-random-operations", "[history]")
{
    for (const bool link : {true, false}) {
        for (unsigned seed = 1; seed <= 5; ++seed) {
            INFO("link condition " << link << ", seed " << seed);
            TriMesh m;
            const auto pos = make_grid(m, 9, 9);
            m.set_use_link_condition(link);
            const auto rec = m.start_history([&pos](size_t v) {
                return v < pos.size() ? pos[v] : Eigen::Vector3d::Zero().eval();
            });
            history::Replay r(rec->history());
            run_and_check(m, *rec, r, 400, seed);

            // The same history through the file format.
            const auto path =
                (std::filesystem::temp_directory_path() /
                 ("wmtk_history_random_" + std::to_string(int(link)) + "_" + std::to_string(seed) +
                  "_" + std::to_string(std::random_device{}()) + ".bin"))
                    .string();
            rec->history().save(path);
            const history::SurfaceHistory h = history::SurfaceHistory::load(path);
            std::filesystem::remove(path);
            history::Replay loaded(h);
            loaded.apply_all(h);
            std::string why;
            const bool same = same_state(m, loaded, why);
            INFO("after save and load: " << why);
            REQUIRE(same);
        }
    }
}

TEST_CASE("history-save-load-round-trip", "[history]")
{
    TriMesh m;
    const auto pos = make_grid(m, 5, 5);
    const auto rec = m.start_history([&pos](size_t v) { return pos[v]; });
    std::vector<TriMesh::Tuple> out;
    m.split_edge(m.get_edges()[3], out);
    m.collapse_edge(m.get_edges()[7], out);
    m.swap_edge(m.get_edges()[11], out);
    m.consolidate_mesh();
    rec->history().edits.push_back(
        {history::EditKind::move_vertices, {}, {}, {{2, Eigen::Vector3d(0.25, -1, 3.5)}}});
    rec->history().metadata = R"({"application": "test"})";

    const auto path =
        (std::filesystem::temp_directory_path() /
         ("wmtk_history_round_trip_" + std::to_string(std::random_device{}()) + ".bin"))
            .string();
    rec->history().save(path);
    const history::SurfaceHistory h = history::SurfaceHistory::load(path);
    std::filesystem::remove(path);

    const history::SurfaceHistory& g = rec->history();
    CHECK(h.vertices == g.vertices);
    CHECK(h.vertex_alive == g.vertex_alive);
    CHECK(h.faces == g.faces);
    CHECK(h.face_alive == g.face_alive);
    CHECK(h.metadata == g.metadata);
    REQUIRE(h.edits.size() == g.edits.size());
    for (size_t i = 0; i < h.edits.size(); ++i) {
        CHECK(h.edits[i].kind == g.edits[i].kind);
        CHECK(h.edits[i].v == g.edits[i].v);
        CHECK(h.edits[i].faces == g.edits[i].faces);
        REQUIRE(h.edits[i].moves.size() == g.edits[i].moves.size());
        for (size_t k = 0; k < h.edits[i].moves.size(); ++k) {
            CHECK(h.edits[i].moves[k].vid == g.edits[i].moves[k].vid);
            CHECK(h.edits[i].moves[k].pos == g.edits[i].moves[k].pos);
        }
    }
}

TEST_CASE("history-bytes-are-the-file", "[history]")
{
    // A history in memory is the bytes of its file: save writes to_bytes, read_history reads them
    // back as they are, and from_bytes loads them as load loads the file.
    TriMesh m;
    const auto pos = make_grid(m, 4, 4);
    const auto rec = m.start_history([&pos](size_t v) { return pos[v]; });
    std::vector<TriMesh::Tuple> out;
    m.split_edge(m.get_edges()[2], out);
    m.collapse_edge(m.get_edges()[5], out);
    m.consolidate_mesh();
    rec->history().metadata = R"({"application": "test"})";
    rec->history().output_vertex_ids = {3, history::kNoVertex, 1};
    rec->history().input_vertex_ids = {7, 0, history::kNoVertex, 2};

    const auto dir = std::filesystem::temp_directory_path() /
                     ("wmtk_history_bytes_" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(dir);
    const auto path = dir / "history.wmtkhist";
    rec->history().save(path.string());
    const std::vector<uint8_t> bytes = rec->history().to_bytes();
    std::vector<uint8_t> file;
    {
        std::ifstream in(path, std::ios::binary);
        file.assign(std::istreambuf_iterator<char>(in), {});
    }
    CHECK(file == bytes);
    CHECK(history::read_history(path) == bytes);

    const auto copy = dir / "copy.wmtkhist";
    history::write_history(copy, bytes);
    CHECK(history::read_history(copy) == bytes);
    const history::SurfaceHistory h = history::SurfaceHistory::from_bytes(bytes);
    const history::SurfaceHistory g = history::SurfaceHistory::load(copy.string());
    CHECK(h.to_bytes() == bytes);
    CHECK(g.to_bytes() == bytes);
    CHECK(h.metadata == rec->history().metadata);
    CHECK(h.output_vertex_ids == rec->history().output_vertex_ids);
    CHECK(h.input_vertex_ids == rec->history().input_vertex_ids);
    REQUIRE(h.edits.size() == rec->history().edits.size());

    // Anything that is not a history is refused, by what it is.
    std::vector<uint8_t> other(bytes.begin(), bytes.end());
    other[0] = 'X';
    CHECK_THROWS_WITH(
        history::write_history(dir / "other.wmtkhist", other),
        Catch::Matchers::ContainsSubstring("the history given is not a history"));
    CHECK(!std::filesystem::exists(dir / "other.wmtkhist"));
    CHECK_THROWS_WITH(
        history::SurfaceHistory::from_bytes({bytes.begin(), bytes.begin() + 20}),
        Catch::Matchers::ContainsSubstring("the history given is"));
    {
        std::ofstream o(dir / "mesh.obj");
        o << "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    }
    CHECK_THROWS_WITH(
        history::read_history(dir / "mesh.obj"),
        Catch::Matchers::ContainsSubstring("is not a history"));
    CHECK_THROWS(history::read_history(dir / "missing.wmtkhist"));
    std::filesystem::remove_all(dir);
}

TEST_CASE("history-file-header", "[history]")
{
    // "WMTKHIST", the version, then the corners of a face: version 8 and 3 for a surface. A file
    // of the development version 6, which had no corner count, is refused with what to do.
    TriMesh m;
    const auto pos = make_grid(m, 3, 3);
    const auto rec = m.start_history([&pos](size_t v) { return pos[v]; });
    const auto path = (std::filesystem::temp_directory_path() /
                       ("wmtk_history_header_" + std::to_string(std::random_device{}()) + ".bin"))
                          .string();
    rec->history().save(path);
    std::string bytes;
    {
        std::ifstream in(path, std::ios::binary);
        bytes.assign(std::istreambuf_iterator<char>(in), {});
    }
    REQUIRE(bytes.size() > 13);
    CHECK(bytes.substr(0, 8) == "WMTKHIST");
    CHECK(bytes.substr(8, 5) == std::string("\x08\0\0\0\x03", 5));

    bytes[8] = 6;
    {
        std::ofstream o(path, std::ios::binary | std::ios::trunc);
        o.write(bytes.data(), std::streamsize(bytes.size()));
    }
    CHECK_THROWS_WITH(
        history::SurfaceHistory::load(path),
        Catch::Matchers::ContainsSubstring("has version 6; this build reads versions 7 to 8 only"));
    bytes[8] = 8;
    bytes[12] = 2;
    {
        std::ofstream o(path, std::ios::binary | std::ios::trunc);
        o.write(bytes.data(), std::streamsize(bytes.size()));
    }
    CHECK_THROWS_WITH(
        history::SurfaceHistory::load(path),
        Catch::Matchers::ContainsSubstring("holds faces of 2 corners"));
    std::filesystem::remove(path);
}

TEST_CASE("history-load-refuses-damaged-files", "[history]")
{
    // A history file damaged anywhere -- cut short, or a byte changed -- either loads, if what
    // is left still makes sense, or throws. It never reads out of bounds or allocates without
    // end.
    TriMesh m;
    const auto pos = make_grid(m, 6, 6);
    const auto rec = m.start_history(
        [&pos](size_t v) { return v < pos.size() ? pos[v] : Eigen::Vector3d::Zero().eval(); });
    std::vector<TriMesh::Tuple> out;
    for (int i = 0; i < 24; ++i) {
        const auto edges = m.get_edges();
        const auto& e = edges[(7 * size_t(i)) % edges.size()];
        if (i % 3 == 0) {
            m.split_edge(e, out);
        } else if (i % 3 == 1) {
            m.collapse_edge(e, out);
        } else {
            m.swap_edge(e, out);
        }
    }
    m.consolidate_mesh();
    rec->history().metadata = R"({"application": "test"})";

    const auto dir = std::filesystem::temp_directory_path() /
                     ("wmtk_history_damaged_" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(dir);
    const auto path = (dir / "history.bin").string();
    rec->history().save(path);
    std::string bytes;
    {
        std::ifstream in(path, std::ios::binary);
        bytes.assign(std::istreambuf_iterator<char>(in), {});
    }
    const auto loads = [&](const std::string& data) {
        {
            std::ofstream o(path, std::ios::binary | std::ios::trunc);
            o.write(data.data(), std::streamsize(data.size()));
        }
        try {
            const history::SurfaceHistory h = history::SurfaceHistory::load(path);
            history::Replay r(h);
            r.apply_all(h);
            return true;
        } catch (const std::exception&) {
            return false;
        }
    };
    REQUIRE(loads(bytes));
    // Every prefix is missing something the format requires.
    size_t truncated_loaded = 0;
    for (size_t n = 0; n < bytes.size(); ++n) truncated_loaded += loads(bytes.substr(0, n));
    CHECK(truncated_loaded == 0);
    // Any byte, changed: loaded or refused, but never a crash.
    std::mt19937 rng(1);
    size_t refused = 0;
    for (int i = 0; i < 3000; ++i) {
        std::string d = bytes;
        d[rng() % d.size()] ^= char(1 + rng() % 255);
        refused += !loads(d);
    }
    CHECK(refused > 0);
    std::filesystem::remove_all(dir);
}

TEST_CASE("history-load-refuses-what-a-map-cannot-follow", "[history]")
{
    // Files that pass every bound yet name what is not there: once a crash in the replay or the
    // map built on it, now refused when loading.
    const auto loads = [](const Bytes& bytes) {
        const history::SurfaceHistory h = history::SurfaceHistory::from_bytes(bytes.b);
        history::Replay r(h);
        r.apply_all(h);
    };
    // The snapshot: three vertices and a face on them, vertex 0 alive or not, then a
    // consolidation, which would index the dead corner's new id, none.
    const auto snapshot = [](bool alive) {
        Bytes b;
        b.header().vi(3).u8(alive);
        if (alive) b.pos(0, 0, 0);
        b.u8(1).pos(1, 0, 0).u8(1).pos(0, 1, 0);
        b.vi(1).u8(1).vi(0).vi(1).vi(2).vi(0);
        b.vi(1).u8(uint8_t(history::EditKind::consolidate)).vi(0);
        return b.trailer();
    };
    CHECK_NOTHROW(loads(snapshot(true)));
    CHECK_THROWS_WITH(loads(snapshot(false)), Catch::Matchers::ContainsSubstring("is corrupt"));

    // An embed of one face on corners 5, 6, 7 over face 0, with or without the positions of its
    // corners, which the map takes the face from.
    const auto embed = [](bool placed) {
        Bytes b;
        b.header().vi(3).u8(1).pos(0, 0, 0).u8(1).pos(1, 0, 0).u8(1).pos(0, 1, 0);
        b.vi(1).u8(1).vi(0).vi(1).vi(2).vi(0);
        b.vi(1).u8(uint8_t(history::EditKind::embed)).vi(1).vi(5).vi(6).vi(7).vi(1).vi(0).vi(0);
        if (placed) {
            b.vi(3).vi(5 << 1).pos(0, 0, 0).vi(6 << 1).pos(1, 0, 0).vi(7 << 1).pos(0, 1, 0);
        } else {
            b.vi(0);
        }
        return b.trailer();
    };
    CHECK_NOTHROW(loads(embed(true)));
    CHECK_THROWS_WITH(loads(embed(false)), Catch::Matchers::ContainsSubstring("is corrupt"));
    // The same with a feature edge to a vertex it places nowhere.
    Bytes feature;
    feature.header().vi(3).u8(1).pos(0, 0, 0).u8(1).pos(1, 0, 0).u8(1).pos(0, 1, 0);
    feature.vi(1).u8(1).vi(0).vi(1).vi(2).vi(0);
    feature.vi(1).u8(uint8_t(history::EditKind::embed)).vi(1).vi(0).vi(1).vi(2).vi(1).vi(0);
    feature.vi(1).vi(0).vi(9);
    feature.vi(3).vi(0 << 1).pos(0, 0, 0).vi(1 << 1).pos(1, 0, 0).vi(2 << 1).pos(0, 1, 0);
    feature.trailer().vi(0).vi(0).vi(0).vi(0).vi(0).vi(0).vi(0).vi(0).vi(0).vi(0);
    CHECK_THROWS_WITH(loads(feature), Catch::Matchers::ContainsSubstring("is corrupt"));
}

TEST_CASE("curve-history-from-3d-feature-files", "[history][curves]")
{
    // tetwild's and simwild's feature curves, as read_feature_inputs() reads them, start a curve
    // history at the files as given: the segments of the edge files in order, then the point
    // files' vertices, every one at its position in space. The curves are welded by exact
    // position, as the insertion places them: the end of `a` at (1, 0, 1) and the start of `b`
    // there are one vertex, which the joined curve passes. The feature points are where the
    // curves end or three or more segments meet, where one input's curve ends against another's,
    // a vertex of an edge file on no segment, and every point. Until 2026-11 the curves were not
    // welded, and (1, 0, 1) was two input vertices, two curve ends; until 2026-12 the welded
    // vertex was no feature point.
    const auto edges = [](const std::vector<Eigen::Vector3d>& v,
                          const std::vector<std::array<int64_t, 2>>& e) {
        MeshData m;
        m.V.resize(Eigen::Index(v.size()), 3);
        for (size_t i = 0; i < v.size(); ++i) m.V.row(Eigen::Index(i)) = v[i].transpose();
        auto& E = m.cells[CellType::Edge].connectivity;
        E.resize(Eigen::Index(e.size()), 2);
        for (size_t i = 0; i < e.size(); ++i) E.row(Eigen::Index(i)) << e[i][0], e[i][1];
        return m;
    };
    // `a`: a chain 0-1-2 with a branch 1-3, and 4 on no segment; `b`: a chain of two segments
    // from a's vertex 2; `p`: a point.
    const MeshMap meshes{
        {"a",
         edges(
             {{0, 0, 0}, {1, 0, 0.5}, {1, 0, 1}, {1, 1, 0.5}, {2, 2, 2}},
             {{{0, 1}}, {{1, 2}}, {{1, 3}}})},
        {"b", edges({{1, 0, 1}, {0, 0, 2}, {-1, 0, 2}}, {{{0, 1}}, {{1, 2}}})},
        {"p", edges({{0.5, 0.5, 0.25}}, {})}};
    const io::ComponentIO component_io(&meshes);
    io::ReadProvenance read;
    const utils::FeatureInputs features =
        utils::read_feature_inputs(component_io, "", {"a", "b"}, {"p"}, {}, {}, &read);
    REQUIRE(read.V.rows() == 9);
    REQUIRE(read.cells.rows() == 5);
    CHECK(read.V.row(5).transpose() == Eigen::Vector3d(1, 0, 1));
    CHECK(read.V.row(8).transpose() == Eigen::Vector3d(0.5, 0.5, 0.25));
    CHECK(read.vertex_map == std::vector<int>{0, 1, 2, 3, 4, 2, 5, 6, 7});
    CHECK(read.cell_map == std::vector<int>{0, 1, 2, 3, 4});
    CHECK(features.edge_vertices.size() == 7);
    CHECK(
        features.edges ==
        std::vector<std::array<size_t, 2>>{{{0, 1}}, {{1, 2}}, {{1, 3}}, {{2, 5}}, {{5, 6}}});
    CHECK(features.edge_input == std::vector<int>{0, 0, 0, 1, 1});
    CHECK(features.points.size() == 2); // a's vertex 4, and p's point

    const history::CurveHistory h = history::curves_from_features(read, features);
    REQUIRE(h.vertices.size() == 9);
    for (Eigen::Index v = 0; v < read.V.rows(); ++v) {
        CHECK(h.vertices[size_t(v)] == read.V.row(v).transpose());
    }
    REQUIRE(h.faces.size() == 5);
    CHECK(h.faces[3] == std::array<uint64_t, 2>{{5, 6}});
    CHECK(h.faces[4] == std::array<uint64_t, 2>{{6, 7}});
    // Ends 0 and 3, the junction 1, 2 where `a` ends and `b` starts (each input's curve ends
    // there), 4 on no segment, b's end 7, the point 8; not b's middle 6.
    std::vector<uint64_t> points;
    for (const auto& f : h.features) points.push_back(f[0]);
    CHECK(points == std::vector<uint64_t>{0, 1, 2, 3, 4, 7, 8});
    history::CurveReplay r(h);
    r.apply_all(h);
    CHECK(r.vertices()[2] == Eigen::Vector3d(1, 0, 1));
    CHECK(r.vertices()[7] == Eigen::Vector3d(0.5, 0.5, 0.25));
    CHECK(r.faces_of(2).size() == 2); // a's 1-2 and b's first segment
}

TEST_CASE("history-low-parts", "[history]")
{
    // Version 8: a position may carry a low part (VertexMove::lo, History::vertices_lo), the
    // exact position of a vertex not rounded yet to 106 bits. A split's new vertex at the
    // double-double midpoint of its edge is written as a flag, low part included; at the double
    // midpoint (low part zero), as a flag too.
    history::SurfaceHistory h;
    h.vertices = {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0, 1, 0)};
    h.vertices_lo = {
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d(1e-17, 0, 0),
        Eigen::Vector3d(0, -3e-18, 0)};
    h.vertex_alive = {1, 1, 1};
    h.faces = {{0, 1, 2}};
    h.face_alive = {1};
    history::Edit split{history::EditKind::split_edge, {1, 2, 3}, {0, 1}, {}};
    // The double-double midpoint of (1 + 1e-17, 0, 0) and (0, 1 - 3e-18, 0).
    split.moves.push_back({3, Eigen::Vector3d(0.5, 0.5, 0), Eigen::Vector3d(5e-18, -1.5e-18, 0)});
    h.edits.push_back(split);
    history::Edit move{history::EditKind::move_vertices, {}, {}, {}};
    move.moves.push_back({0, Eigen::Vector3d(0.25, 0.25, 0), Eigen::Vector3d(1e-18, 2e-18, 0)});
    move.moves.push_back({2, Eigen::Vector3d(0, 1, 0), Eigen::Vector3d::Zero()});
    h.edits.push_back(move);
    const auto bytes = h.to_bytes();
    const auto g = history::SurfaceHistory::from_bytes(bytes);
    REQUIRE(g.vertices_lo.size() == 3);
    for (int v = 0; v < 3; ++v) CHECK(g.vertices_lo[v] == h.vertices_lo[v]);
    REQUIRE(g.edits.size() == 2);
    for (size_t e = 0; e < 2; ++e) {
        REQUIRE(g.edits[e].moves.size() == h.edits[e].moves.size());
        for (size_t m = 0; m < h.edits[e].moves.size(); ++m) {
            CHECK(g.edits[e].moves[m].vid == h.edits[e].moves[m].vid);
            CHECK(g.edits[e].moves[m].pos == h.edits[e].moves[m].pos);
            CHECK(g.edits[e].moves[m].lo == h.edits[e].moves[m].lo);
        }
    }
    // The replay carries the low parts.
    history::Replay r(g);
    r.apply_all(g);
    CHECK(r.vertices_lo()[3] == Eigen::Vector3d(5e-18, -1.5e-18, 0));
    CHECK(r.vertices_lo()[0] == Eigen::Vector3d(1e-18, 2e-18, 0));
    // Written without the low parts, the history takes 3 x 3 doubles less for the snapshot, and
    // as many for the move of vertex 0; the split's midpoint is a flag either way.
    history::SurfaceHistory plain = h;
    plain.vertices_lo.clear();
    plain.edits[0].moves[0].lo.setZero();
    plain.edits[1].moves[0].lo.setZero();
    CHECK(bytes.size() == plain.to_bytes().size() + 2 * 3 * 8 + 3 * 8);
}

TEST_CASE("history-reads-version-7", "[history]")
{
    // A history of version 7, the format before low parts: one triangle, an edge split at the
    // midpoint, flagged.
    std::vector<uint8_t> bytes;
    history::detail::Writer w(bytes);
    w.bytes("WMTKHIST", 8);
    w.put(uint32_t(7));
    w.put(uint8_t(3));
    w.varint(3);
    for (const Eigen::Vector3d p :
         {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0, 1, 0)}) {
        w.put(uint8_t(1));
        w.position(p);
    }
    w.varint(1);
    w.put(uint8_t(1));
    for (const uint64_t v : {0, 1, 2}) w.varint(v);
    w.varint(0); // features
    w.varint(1); // edits
    w.put(uint8_t(history::EditKind::split_edge));
    for (const uint64_t v : {1, 2, 3}) w.varint(v);
    w.varint(1);
    w.varint(0);
    w.varint(1);
    w.varint(1); // one move
    w.varint(3 << 1 | 1); // vertex 3, at the midpoint
    w.varint(0); // metadata
    w.varint(0);
    w.varint(0);
    const auto h = history::SurfaceHistory::from_bytes(bytes);
    REQUIRE(h.edits.size() == 1);
    REQUIRE(h.edits[0].moves.size() == 1);
    CHECK(h.edits[0].moves[0].vid == 3);
    CHECK(h.edits[0].moves[0].pos == Eigen::Vector3d(0.5, 0.5, 0));
    CHECK(h.edits[0].moves[0].lo == Eigen::Vector3d::Zero());
    CHECK(h.vertices_lo.empty());
}

TEST_CASE("history-preserves-signed-zero-bits", "[history]")
{
    // surface_key() hashes raw IEEE-754 double bits of move positions, so serialization must
    // preserve -0.0 vs +0.0 bit-for-bit rather than folding a move with -0.0 into the predicted
    // midpoint flag (whose coordinate is +0.0).
    const auto bit_equal = [](const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
        return std::memcmp(a.data(), b.data(), 3 * sizeof(double)) == 0;
    };

    history::SurfaceHistory h;
    h.vertices = {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0, 1, 0)};
    h.vertices_lo = {
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d(0.0, -0.0, 0.0),
        Eigen::Vector3d::Zero()};
    h.vertex_alive = {1, 1, 1};
    h.faces = {{0, 1, 2}};
    h.face_alive = {1};

    // Predicted midpoint of edge (0, 1) is (0.5, +0.0, +0.0); move carries -0.0 in y.
    history::Edit split{history::EditKind::split_edge, {0, 1, 3}, {0, 1}, {}};
    split.moves.push_back({3, Eigen::Vector3d(0.5, -0.0, 0.0), Eigen::Vector3d::Zero()});
    h.edits.push_back(split);

    // Move whose low part carries -0.0 in z.
    history::Edit move{history::EditKind::move_vertices, {}, {}, {}};
    move.moves.push_back({2, Eigen::Vector3d(0, 1, 0), Eigen::Vector3d(0.0, 0.0, -0.0)});
    h.edits.push_back(move);

    const auto g = history::SurfaceHistory::from_bytes(h.to_bytes());
    REQUIRE(g.vertices_lo.size() == 3);
    CHECK(bit_equal(g.vertices_lo[1], h.vertices_lo[1]));
    REQUIRE(g.edits.size() == 2);
    REQUIRE(g.edits[0].moves.size() == 1);
    REQUIRE(g.edits[1].moves.size() == 1);
    CHECK(bit_equal(g.edits[0].moves[0].pos, h.edits[0].moves[0].pos));
    CHECK(bit_equal(g.edits[1].moves[0].lo, h.edits[1].moves[0].lo));
    CHECK(history::surface_key(g) == history::surface_key(h));
}
