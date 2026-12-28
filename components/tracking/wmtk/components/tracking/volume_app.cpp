#include "volume_app.hpp"

#include "VolumeMap.hpp"
#include "tracking.hpp"
#include "volume_io.hpp"

#include <wmtk/utils/getRSS.h>
#include <wmtk/history/Replay.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/Rational.hpp>
#include <wmtk/utils/resolve_path.hpp>

#include <igl/Timer.h>
#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <sstream>

namespace wmtk::components::tracking {

namespace {

VolumeMap load_map(
    const history::SurfaceHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root)
{
    const std::string path = json_params["volume_history"];
    if (path.empty()) log_and_throw_error("volume operations need volume_history");
    auto vh = history::VolumeHistory::load(wmtk::utils::resolve_path(root, path).string());
    logger().info(
        "loaded {} operations around the tracked surface, {} regions",
        vh.edits.size(),
        vh.regions.size());
    return VolumeMap(h, std::move(vh), volume_map_options(json_params));
}

void log_stats(const VolumeMap& map)
{
    const auto& s = map.stats();
    logger().info(
        "operation maps built: {}, failed: {}; patch pairs on their real geometry: {}, on a "
        "fallback embedding: {}; evaluated exactly: {}; real with two centres: {}; "
        "decompositions: {}",
        s.built,
        s.failed,
        s.real_pairs,
        s.fallback_pairs,
        s.exact_pairs,
        s.two_centres,
        s.decompositions);
    if (s.tailed + s.uncertified > 0) {
        logger().info(
            "points stored with further terms to map back to where they came from: {} (at most "
            "{} terms); not certified with the most terms: {}",
            s.tailed,
            s.most_terms,
            s.uncertified);
    }
    if (s.atlas_pairs + s.atlas_refused > 0) {
        logger().info(
            "collapse sides mapped by the exact atlas: {}; tried and refused: {}; tracked "
            "faces off the surface map's by at most {:.2g} of an operation's size",
            s.atlas_pairs,
            s.atlas_refused,
            s.atlas_cap_deviation);
        for (const auto& [why, n] : s.atlas_refusals)
            logger().info("  atlas refused {}: {}", n, why);
    }
    for (const auto& [why, n] : s.failures) logger().warn("  {} operation(s): {}", n, why);
    if (s.dd_steps + s.exact_steps + s.exact_locates > 0) {
        logger().info(
            "steps past doubles: {} in double-doubles, {} exactly; locations only exact: {}",
            s.dd_steps,
            s.exact_steps,
            s.exact_locates);
    }
    logger().info("operation maps kept for later calls: {}, {:.1f} MB", s.kept, s.kept_bytes / 1e6);
    if (s.surface_not_kept > 0) {
        logger().warn(
            "{} operation(s) mapped as a bijection of the volume that does not keep the tracked "
            "surface (the boundary of an open sheet, a weld)",
            s.surface_not_kept);
    }
    if (s.inverted_ops > 0) {
        logger().warn(
            "{} operation(s) with a tet flat or inverted at the positions the history holds (an "
            "application's exact positions rounded): a point mapped there and back may come "
            "back off",
            s.inverted_ops);
    }
    if (s.region_changed + s.through_failed > 0) {
        logger().warn(
            "points that changed region: {}; through an operation with no map: {}",
            s.region_changed,
            s.through_failed);
    }
}

double percentile(std::vector<double> x, const double p)
{
    if (x.empty()) return 0;
    std::sort(x.begin(), x.end());
    return x[std::min(x.size() - 1, size_t(p / 100 * double(x.size())))];
}

} // namespace

VolumeMapOptions volume_map_options(const nlohmann::json& json_params)
{
    VolumeMapOptions o;
    // certify (default true): map every point back and store with further terms one that does
    // not return to source_accuracy of the diagonal
    if (json_params.contains("certify")) o.certify = json_params["certify"].get<bool>();
    if (json_params.contains("source_accuracy")) {
        o.source_accuracy = json_params["source_accuracy"].get<double>();
    }
    if (!json_params.contains("collapse_atlas")) return o;
    const std::string a = json_params["collapse_atlas"];
    if (a == "never") {
        o.collapse_atlas = VolumeMapOptions::Atlas::never;
    } else if (a == "fallback") {
        o.collapse_atlas = VolumeMapOptions::Atlas::fallback;
    } else if (a == "first") {
        o.collapse_atlas = VolumeMapOptions::Atlas::first;
    } else {
        log_and_throw_error("collapse_atlas: never, fallback or first, not {}", a);
    }
    return o;
}

nlohmann::json volume_info(
    const history::SurfaceHistory& h,
    history::VolumeHistory volume,
    const MeshData* tet_mesh,
    const MeshData* output_tet_mesh,
    const size_t n,
    const VolumeMapOptions& options)
{
    igl::Timer timer;
    timer.start();
    logger().info(
        "{} operations around the tracked surface, {} regions",
        volume.edits.size(),
        volume.regions.size());
    nlohmann::json report;
    report["operations"] = volume.edits.size();
    report["regions"] = volume.regions;
    const VolumeMap map(h, std::move(volume), options);
    report["build_time_sec"] = timer.getElapsedTimeInSec();
    logger().info(
        "surface map and tracked faces in {:.3}s; memory {} MB",
        timer.getElapsedTimeInSec(),
        getCurrentRSS() >> 20);
    if (tet_mesh == nullptr) {
        timer.start();
        map.build_all();
        logger().info("every operation's map built in {:.3}s", timer.getElapsedTimeInSec());
        log_stats(map);
        report["build_all_time_sec"] = timer.getElapsedTimeInSec();
        report["stats"] = stats_report(map.stats());
        return report;
    }
    // Points near the tracked surface of the mesh the history starts from: in the tets with a
    // vertex on a face between two regions, by volume, at random barycentric coordinates.
    const TetMeshData in = tet_mesh_data(*tet_mesh);
    std::vector<std::pair<std::array<uint64_t, 3>, size_t>> face_tets;
    face_tets.reserve(4 * in.tets.size());
    for (size_t t = 0; t < in.tets.size(); ++t) {
        for (int k = 0; k < 4; ++k) {
            std::array<uint64_t, 3> f;
            for (int c = 0, i = 0; c < 4; ++c) {
                if (c != k) f[i++] = in.tets[t][c];
            }
            std::sort(f.begin(), f.end());
            face_tets.emplace_back(f, t);
        }
    }
    std::sort(face_tets.begin(), face_tets.end());
    std::vector<char> on_surface(in.vertices.size(), 0);
    for (size_t i = 0; i + 1 < face_tets.size(); ++i) {
        const auto& [f, a] = face_tets[i];
        const auto& [g, b] = face_tets[i + 1];
        if (f == g && in.groups[a] != in.groups[b]) {
            for (const uint64_t v : f) on_surface[v] = 1;
        }
    }
    face_tets = {};
    // One region all round (tetwild): near the tracked surface where the volume history
    // starts -- the vertices at the surface history's positions there.
    bool any_interface =
        std::any_of(on_surface.begin(), on_surface.end(), [](char c) { return c; });
    if (!any_interface) {
        history::Replay r(h);
        for (uint64_t k = 0; k < map.history().surface_edit_offset && k < h.edits.size(); ++k) {
            r.apply(h.edits[k]);
        }
        std::set<std::array<double, 3>> surface;
        for (uint64_t v = 0; v < r.vertices().size(); ++v) {
            if (r.vertex_alive()[v])
                surface.insert({{r.vertices()[v][0], r.vertices()[v][1], r.vertices()[v][2]}});
        }
        for (size_t v = 0; v < in.vertices.size(); ++v) {
            const auto& x = in.vertices[v];
            on_surface[v] = surface.count({{x[0], x[1], x[2]}}) > 0;
        }
    }
    std::vector<size_t> at_surface;
    std::vector<double> vol;
    for (size_t t = 0; t < in.tets.size(); ++t) {
        const auto& T = in.tets[t];
        if (!(on_surface[T[0]] || on_surface[T[1]] || on_surface[T[2]] || on_surface[T[3]]))
            continue;
        at_surface.push_back(t);
        const auto& P = in.vertices;
        vol.push_back(
            std::abs((P[T[1]] - P[T[0]]).dot((P[T[2]] - P[T[0]]).cross(P[T[3]] - P[T[0]]))));
    }
    if (at_surface.empty()) log_and_throw_error("tet_mesh has no tracked surface to sample near");
    Eigen::Vector3d lo = in.vertices[0], hi = lo;
    for (const auto& v : in.vertices) {
        lo = lo.cwiseMin(v);
        hi = hi.cwiseMax(v);
    }
    const double diag = (hi - lo).norm();
    std::mt19937 rng(1);
    std::discrete_distribution<size_t> pick(vol.begin(), vol.end());
    std::uniform_real_distribution<double> u(0, 1);
    std::vector<VolumePoint> pts(4 * n);
    std::vector<size_t> from(n);
    const double eps = 1e-9 * diag;
    for (size_t i = 0; i < n; ++i) {
        from[i] = at_surface[pick(rng)];
        Eigen::Vector4d w(u(rng), u(rng), u(rng), u(rng));
        w /= w.sum();
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        for (int k = 0; k < 4; ++k) p += w[k] * in.vertices[in.tets[from[i]][k]];
        pts[i].position = p;
        for (int k = 0; k < 3; ++k)
            pts[n * (k + 1) + i].position = p + eps * Eigen::Vector3d::Unit(k);
    }
    logger().info("sampled; memory {} MB", getCurrentRSS() >> 20);
    timer.start();
    const auto there = map.to_output(pts);
    const double t_forward = timer.getElapsedTimeInSec();
    timer.start();
    const auto back = map.to_input(there);
    const double t_back = timer.getElapsedTimeInSec();
    logger().info("mapped there and back; memory {} MB", getCurrentRSS() >> 20);
    std::vector<double> conf, det, disp, trip;
    size_t moved = 0, kept = 0, located = 0;
    std::shared_ptr<const TetMeshData> out;
    std::optional<TetLocator> loc;
    if (output_tet_mesh != nullptr) {
        out = std::make_shared<const TetMeshData>(tet_mesh_data(*output_tet_mesh));
        loc.emplace(out);
    }
    for (size_t i = 0; i < n; ++i) {
        const Eigen::Vector3d y = there[i].position;
        Eigen::Matrix3d J;
        for (int k = 0; k < 3; ++k) J.col(k) = (there[n * (k + 1) + i].position - y) / eps;
        const Eigen::Vector3d sv = J.jacobiSvd().singularValues();
        const double d = (y - pts[i].position).norm() / diag;
        trip.push_back((back[i].position - pts[i].position).norm() / diag);
        if (loc) {
            const auto [t, b] = loc->locate(y);
            located += t >= 0;
            const auto& want = in.group_sets[in.groups[from[i]]];
            const auto g = std::find(out->group_sets.begin(), out->group_sets.end(), want);
            kept += g != out->group_sets.end() &&
                    loc->in_group(y, uint32_t(g - out->group_sets.begin()));
        }
        if (there[i].position == pts[i].position) continue; // never in an operation's tets
        ++moved;
        conf.push_back(sv[0] / sv[2]);
        det.push_back(J.determinant());
        disp.push_back(d);
    }
    log_stats(map);
    const size_t nonpositive =
        std::count_if(det.begin(), det.end(), [](double x) { return x <= 0; });
    logger().info(
        "{} points near the tracked surface, {} moved; forward {:.3}s, back {:.3}s",
        n,
        moved,
        t_forward,
        t_back);
    logger().info(
        "composite, moved points: conformal p50 {:.3f} p99 {:.3g} max {:.3g} | det J p1 {:.3g}, "
        "<= 0: {} | moved / bbox diagonal p99 {:.2g} max {:.2g}",
        percentile(conf, 50),
        percentile(conf, 99),
        percentile(conf, 100),
        percentile(det, 1),
        nonpositive,
        percentile(disp, 99),
        percentile(disp, 100));
    if (loc) logger().info("regions kept: {} of {} ({} located in the output)", kept, n, located);
    const size_t off =
        std::count_if(trip.begin(), trip.end(), [](double x) { return x > 0x1p-50; });
    logger().info(
        "round trip / bbox diagonal: p99 {:.2g} max {:.2g}; {} of {} off by more than 2^-50",
        percentile(trip, 99),
        percentile(trip, 100),
        off,
        trip.size());
    report["stats"] = stats_report(map.stats());
    report["samples"] = n;
    report["moved"] = moved;
    report["to_output_time_sec"] = t_forward;
    report["to_input_time_sec"] = t_back;
    report["conformal"] = {
        {"p50", percentile(conf, 50)},
        {"p99", percentile(conf, 99)},
        {"max", percentile(conf, 100)}};
    report["det_j"] = {{"p1", percentile(det, 1)}, {"nonpositive", nonpositive}};
    // in the bounding-box diagonal of tet_mesh
    report["displacement"] = {{"p99", percentile(disp, 99)}, {"max", percentile(disp, 100)}};
    report["round_trip"] = {{"p99", percentile(trip, 99)}, {"max", percentile(trip, 100)}};
    if (loc) {
        report["regions_kept"] = kept;
        report["located"] = located;
    }
    return report;
}

void map_volume_points(
    const history::SurfaceHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root)
{
    using wmtk::utils::resolve_path;
    const std::string points_path = resolve_path(root, json_params["points"]).string();
    const std::string output_points = json_params["output_points"];
    if (output_points.empty()) log_and_throw_error("map_volume: output_points is required");
    std::ifstream in(points_path);
    if (!in) log_and_throw_error("Could not read {}", points_path);
    std::vector<std::vector<double>> rows;
    std::string line;
    const auto parse_doubles_line = [](const char* p) {
        std::vector<double> out;
        while (*p) {
            while (*p == ' ' || *p == '\t' || *p == '\r') ++p;
            if (!*p) break;
            char* end = nullptr;
            const double d = std::strtod(p, &end);
            if (end == p) break;
            out.push_back(d);
            p = end;
        }
        return out;
    };
    while (std::getline(in, line)) {
        line = line.substr(0, line.find('#'));
        std::vector<double> row = parse_doubles_line(line.c_str());
        if (row.empty()) continue;
        if (row.size() != 5 && (row.size() < 3 || row.size() % 3 != 0)) {
            log_and_throw_error(
                "{}: `x y z [x y z]...` or `tet b0 b1 b2 b3` per line",
                points_path);
        }
        rows.push_back(std::move(row));
    }
    const bool forward = json_params["direction"] == "to_output";
    std::ofstream out(output_points);
    if (!out) log_and_throw_error("Could not write {}", output_points);
    out.precision(17);
    const std::string tet_mesh = json_params["tet_mesh"];
    const std::string output_tet_mesh = json_params["output_tet_mesh"];
    if (!rows.empty() && rows[0].size() == 5) {
        // tets of the meshes: tet_mesh the history starts from, output_tet_mesh it ends at
        if (tet_mesh.empty() || output_tet_mesh.empty()) {
            log_and_throw_error("map_volume: tet points need tet_mesh and output_tet_mesh");
        }
        const std::string vh = json_params["volume_history"];
        if (vh.empty()) log_and_throw_error("volume operations need volume_history");
        const VolumeTracking tracking(
            h,
            history::VolumeHistory::load(resolve_path(root, vh).string()),
            read_tet_mesh(resolve_path(root, tet_mesh).string()),
            read_tet_mesh(resolve_path(root, output_tet_mesh).string()));
        std::vector<TetPoint> pts;
        for (const auto& r : rows) {
            if (r.size() != 5) log_and_throw_error("{}: mixed point kinds", points_path);
            pts.push_back(
                {r[0] < 0 ? kNoId : uint64_t(r[0]),
                 Eigen::Vector4d(r[1], r[2], r[3], r[4]),
                 Eigen::Vector4d::Zero(),
                 {}});
        }
        size_t lost = 0;
        for (const TetPoint& p : forward ? tracking.to_output(pts) : tracking.to_input(pts)) {
            lost += p.tet == kNoId;
            out << (p.tet == kNoId ? std::string("-1") : std::to_string(p.tet));
            for (int k = 0; k < 4; ++k) out << " " << p.bary[k];
            out << "\n";
        }
        log_stats(tracking.map());
        logger().info(
            "{} points mapped, {} with no tet, written to {}",
            pts.size(),
            lost,
            output_points);
        return;
    }
    const VolumeMap map = load_map(h, json_params, root);
    std::vector<VolumePoint> pts;
    for (const auto& r : rows) {
        if (r.size() == 5) log_and_throw_error("{}: mixed point kinds", points_path);
        VolumePoint p;
        p.position = Eigen::Vector3d(r[0], r[1], r[2]);
        // further terms (VolumePoint::tail), as map_volume_surfaces writes them
        for (size_t k = 3; k + 2 < r.size(); k += 3) p.tail.emplace_back(r[k], r[k + 1], r[k + 2]);
        pts.push_back(std::move(p));
    }
    const auto there = forward ? map.to_output(pts) : map.to_input(pts);
    for (const VolumePoint& p : there) {
        out << p.position[0] << " " << p.position[1] << " " << p.position[2];
        if (json_params.contains("write_tails") && json_params["write_tails"].get<bool>()) {
            for (const auto& t : p.tail) out << " " << t[0] << " " << t[1] << " " << t[2];
            out << "\n";
            continue;
        }
        if (p.region != VolumePoint::kAnyRegion) {
            for (const int64_t t : map.history().regions[p.region]) out << " " << t;
        }
        out << "\n";
    }
    log_stats(map);
    logger().info("{} points mapped, written to {}", pts.size(), output_points);
}


namespace {
/// A rational as "p/q" (or "p"), and back, exactly.
std::string rational_str(const wmtk::Rational& r)
{
    std::vector<char> buf(
        mpz_sizeinbase(mpq_numref(r.value), 10) + mpz_sizeinbase(mpq_denref(r.value), 10) + 3);
    mpq_get_str(buf.data(), 10, r.value);
    return std::string(buf.data());
}

bool rational_of(const std::string& s, wmtk::Rational& r)
{
    if (s.empty() || mpq_set_str(r.value, s.c_str(), 10) != 0) return false;
    if (mpz_sgn(mpq_denref(r.value)) == 0) return false;
    mpq_canonicalize(r.value);
    return true;
}
} // namespace

VolumeSurfaceMesh read_volume_surface(const std::string& path)
{
    std::ifstream in(path);
    if (!in) log_and_throw_error("Could not read {}", path);
    VolumeSurfaceMesh s;
    std::vector<std::pair<int64_t, std::array<std::string, 3>>> exact_lines;
    std::string line;
    while (std::getline(in, line)) {
        line = line.substr(0, line.find('#'));
        std::istringstream ss(line);
        std::string kind;
        if (!(ss >> kind)) continue;
        if (kind == "v") {
            const char* p_str = line.c_str();
            while (*p_str == ' ' || *p_str == '\t' || *p_str == '\r') ++p_str;
            if (*p_str == 'v') ++p_str;
            std::vector<double> x;
            while (*p_str) {
                while (*p_str == ' ' || *p_str == '\t' || *p_str == '\r') ++p_str;
                if (!*p_str) break;
                char* end = nullptr;
                const double d = std::strtod(p_str, &end);
                if (end == p_str || !std::isfinite(d)) {
                    log_and_throw_error("{}: `v x y z [x y z]...` with finite numbers", path);
                }
                x.push_back(d);
                p_str = end;
            }
            if (x.size() < 3 || x.size() % 3 != 0)
                log_and_throw_error("{}: `v x y z [x y z]...`", path);
            if (s.vertices.size() >= size_t(std::numeric_limits<uint32_t>::max())) {
                log_and_throw_error("{}: too many vertices", path);
            }
            VolumePoint p;
            p.position = Eigen::Vector3d(x[0], x[1], x[2]);
            for (size_t k = 3; k < x.size(); k += 3) p.tail.emplace_back(x[k], x[k + 1], x[k + 2]);
            s.vertices.push_back(std::move(p));
        } else if (kind == "f") {
            int64_t a, b, c, sheet, region = -1;
            if (!(ss >> a >> b >> c >> sheet))
                log_and_throw_error("{}: `f a b c sheet [region]`", path);
            std::string extra;
            if (ss >> extra) {
                char* end = nullptr;
                region = std::strtoll(extra.c_str(), &end, 10);
                if (end == extra.c_str() || *end != '\0' || (ss >> extra)) {
                    log_and_throw_error("{}: `f a b c sheet [region]`", path);
                }
            }
            const int64_t u32_max = int64_t(std::numeric_limits<uint32_t>::max());
            if (a < 0 || a > u32_max || b < 0 || b > u32_max || c < 0 || c > u32_max) {
                log_and_throw_error("{}: triangle vertex index out of range", path);
            }
            if (sheet < 0 || sheet > u32_max) {
                log_and_throw_error("{}: triangle sheet id out of range", path);
            }
            if (region < -1 || region > u32_max) {
                log_and_throw_error("{}: triangle region out of range", path);
            }
            VolumeSurfaceMesh::Triangle t;
            t.v = {{uint32_t(a), uint32_t(b), uint32_t(c)}};
            t.sheet = uint32_t(sheet);
            t.region = region < 0 ? VolumePoint::kAnyRegion : uint32_t(region);
            s.triangles.push_back(t);
        } else if (kind == "e") {
            // a vertex's exact point (VolumePoint::exact), its coordinates as p/q
            int64_t v;
            std::string x[3], extra;
            if (!(ss >> v >> x[0] >> x[1] >> x[2]) || (ss >> extra)) {
                log_and_throw_error("{}: `e vertex x y z`, the coordinates p/q", path);
            }
            exact_lines.emplace_back(v, std::array<std::string, 3>{{x[0], x[1], x[2]}});
        } else {
            log_and_throw_error("{}: lines are `v ...`, `f ...` or `e ...`", path);
        }
    }
    for (const auto& t : s.triangles) {
        for (const uint32_t v : t.v) {
            if (v >= s.vertices.size())
                log_and_throw_error("{}: a triangle's vertex out of range", path);
        }
    }
    for (const auto& [v, xs] : exact_lines) {
        if (v < 0 || v >= int64_t(s.vertices.size())) {
            log_and_throw_error("{}: an exact point's vertex out of range", path);
        }
        history::ExactPoint x;
        for (int d = 0; d < 3; ++d) {
            if (!rational_of(xs[d], x[d])) {
                log_and_throw_error("{}: `{}` is not a rational p/q", path, xs[d]);
            }
        }
        s.vertices[size_t(v)].exact = std::make_shared<const history::ExactPoint>(std::move(x));
    }
    return s;
}

void write_volume_surface(const VolumeSurfaceMesh& s, const std::string& path)
{
    std::ofstream out(path);
    if (!out) log_and_throw_error("Could not write {}", path);
    out.precision(17);
    const bool obj = path.size() > 4 && path.substr(path.size() - 4) == ".obj";
    if (obj) {
        size_t n_tailed = 0;
        for (const auto& p : s.vertices) n_tailed += !p.tail.empty() || p.exact;
        if (n_tailed > 0) {
            logger().warn(
                "write_volume_surface: writing {} drops multi-precision tails on {} of {} "
                "vertices; thin triangles may have zero area or coincident vertices in doubles "
                "(write a .vsurf file to keep the certified exact geometry)",
                path,
                n_tailed,
                s.vertices.size());
        }
    }
    for (const auto& p : s.vertices) {
        out << "v " << p.position[0] << " " << p.position[1] << " " << p.position[2];
        if (!obj) {
            for (const auto& t : p.tail) out << " " << t[0] << " " << t[1] << " " << t[2];
        }
        out << "\n";
    }
    if (!obj) {
        for (size_t v = 0; v < s.vertices.size(); ++v) {
            const auto& x = s.vertices[v].exact;
            if (!x) continue;
            out << "e " << v << " " << rational_str((*x)[0]) << " " << rational_str((*x)[1]) << " "
                << rational_str((*x)[2]) << "\n";
        }
    }
    if (obj) {
        std::map<uint32_t, std::vector<size_t>> by_sheet;
        for (size_t i = 0; i < s.triangles.size(); ++i) by_sheet[s.triangles[i].sheet].push_back(i);
        for (const auto& [sheet, ts] : by_sheet) {
            out << "g sheet_" << sheet << "\n";
            for (const size_t i : ts) {
                const auto& t = s.triangles[i];
                out << "f " << t.v[0] + 1 << " " << t.v[1] + 1 << " " << t.v[2] + 1 << "\n";
            }
        }
        return;
    }
    for (const auto& t : s.triangles) {
        out << "f " << t.v[0] << " " << t.v[1] << " " << t.v[2] << " " << t.sheet << " "
            << (t.region == VolumePoint::kAnyRegion ? int64_t(-1) : int64_t(t.region)) << "\n";
    }
}

void map_volume_surfaces(
    const history::SurfaceHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root)
{
    using wmtk::utils::resolve_path;
    const std::string points_path = resolve_path(root, json_params["points"]).string();
    const std::string output_points = json_params["output_points"];
    if (output_points.empty())
        log_and_throw_error("map_volume_surfaces: output_points is required");
    const VolumeSurfaceMesh in = read_volume_surface(points_path);
    const bool forward = json_params["direction"] == "to_output";
    const bool strict = json_params.value("strict", false);
    const int num_threads = json_params.value("num_threads", 0);
    const VolumeMap map = load_map(h, json_params, root);
    VolumeSurfaceStats st;
    const VolumeSurfaceMesh out = forward ? map.surfaces_to_output(in, &st, strict, num_threads)
                                          : map.surfaces_to_input(in, &st, strict, num_threads);
    write_volume_surface(out, output_points);
    nlohmann::json report = {
        {"vertices_in", st.vertices_in},
        {"triangles_in", st.triangles_in},
        {"vertices_out", st.vertices_out},
        {"triangles_out", st.triangles_out},
        {"polygons_out", st.polygons_out},
        {"polygons_out_large", st.polygons_out_large},
        {"ops_touched", st.ops_touched},
        {"pieces_mapped", st.pieces_mapped},
        {"ops_failed", st.ops_failed},
        {"skipped_flat_ops", st.skipped_flat_ops},
        {"inconsistent_vertices", st.inconsistent_vertices},
        {"inserted_on_edges", st.inserted_on_edges},
        {"edge_cells", st.edge_cells},
        {"tailed", st.tailed},
        {"capping_candidates", st.capping_candidates},
        {"capping_rounded", st.capping_rounded},
        {"capping_refused_meeting", st.capping_refused_meeting},
        {"capping_pairs", st.capping_pairs},
        {"stage0_checked", st.stage0_checked},
        {"stage0_exact", st.stage0_exact},
        {"stage0_rechecked", st.stage0_rechecked},
        {"degenerate_in_doubles", st.degenerate_in_doubles},
        {"duplicate_vertices_in_doubles", st.duplicate_vertices_in_doubles},
        {"exact_vertices", st.exact_vertices},
        {"stage0_unresolved", st.stage0_unresolved},
        {"emission_stage1_unresolved", st.emission_stage1_unresolved},
        {"emission_stage2_unresolved", st.emission_stage2_unresolved},
        {"weld_dropped_triangles", st.weld_dropped_triangles},
        {"triangulate_degenerate", st.triangulate_degenerate},
        {"triangulate_fan_fallback", st.triangulate_fan_fallback},
        {"seconds", st.seconds},
        {"stats", stats_report(map.stats())}};
    std::ofstream js(output_points + ".json");
    js << report.dump(2) << "\n";
    log_stats(map);
    logger().info(
        "surfaces: {} triangles in, {} out ({} polygons, {} with more than three corners), {} "
        "operations touched, {} failed, {} skipped (flat at the history's positions), {} "
        "vertices placed apart, in {:.3}s; written to {}",
        st.triangles_in,
        st.triangles_out,
        st.polygons_out,
        st.polygons_out_large,
        st.ops_touched,
        st.ops_failed,
        st.skipped_flat_ops,
        st.inconsistent_vertices,
        st.seconds,
        output_points);
}

} // namespace wmtk::components::tracking
