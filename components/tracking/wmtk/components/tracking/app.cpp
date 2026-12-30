#include "CurveMap.hpp"
#include "SurfaceMap.hpp"
#include "surface_io.hpp"
#include "tracking.hpp"
#include "transfer.hpp"
#include "volume_app.hpp"

#include <igl/Timer.h>
#include <jse/jse.h>
#include <fstream>
#include <sstream>
#include <wmtk/history/History.hpp>
#include <wmtk/io/ComponentIO.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/resolve_path.hpp>

#include <tracking_spec.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <optional>

namespace wmtk::components::tracking {

namespace {

void log_warnings(const char* what, const MapWarnings& w)
{
    logger().info(
        "{}: {} warning(s) -- not a disk {}, flat triangle {}, inverted {}, merged faces {}, "
        "unlocated {}, replaced faces {}, broken curve segments {}, imprecise {}",
        what,
        w.total(),
        w.not_a_disk,
        w.flat_triangle,
        w.inverted,
        w.merged_faces,
        w.unlocated,
        w.replaced,
        w.broken_segments,
        w.imprecise);
    if (w.total() > 0) logger().warn("{}: the map is not a bijection everywhere", what);
}

/// The diagonal of the bounding box of the corners of the live faces.
template <size_t K>
double diagonal(
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<std::array<uint64_t, K>>& faces,
    const std::vector<uint8_t>& alive)
{
    Eigen::AlignedBox3d box;
    for (size_t f = 0; f < faces.size(); ++f) {
        if (!alive[f]) continue;
        for (const uint64_t v : faces[f]) box.extend(V[v]);
    }
    return box.isEmpty() ? 0 : box.diagonal().norm();
}

/// The envelope the recording application held its output to, from the parameters it saved:
/// `eps` where it gives one (simwild), otherwise eps_rel of the input's bounding-box diagonal,
/// which every application with history_output has. None if the parameters say neither.
std::optional<double> envelope_eps(const std::string& metadata, const double diagonal)
{
    const auto params = nlohmann::json::parse(metadata, nullptr, false);
    if (!params.is_object()) return std::nullopt;
    if (params.contains("eps") && params["eps"].is_number() && params["eps"].get<double>() > 0) {
        return params["eps"].get<double>();
    }
    if (params.contains("eps_rel") && params["eps_rel"].is_number() &&
        params["eps_rel"].get<double>() > 0 && diagonal > 0) {
        return params["eps_rel"].get<double>() * diagonal;
    }
    return std::nullopt;
}

/// A drift above both is reported as large: farther than this many mean output lengths, which
/// a local map that slides a point within the patch it replaced stays well below, and than this
/// fraction of the input's bounding-box diagonal, so that a coarse output is not held to its own
/// few edges.
constexpr double kLargeDriftLengths = 10;
constexpr double kLargeDriftDiagonal = 0.01;

/**
 * @brief How far the map moves points: `drift`, each output point's distance from its preimage
 * on the input. Reported -- the mean, the 99th percentile and the largest -- in three units:
 * mean output lengths `length` (an edge's, or a segment's on curves), fractions of the input's
 * bounding-box diagonal, and the recording's envelope `eps`, where its parameters give one.
 * Large drift is warned about: the map stretches far there (on curves, a fold the operations
 * cut away, or a junction that slid).
 */
nlohmann::json drift_report(
    std::vector<double> drift,
    const double length,
    const double diagonal,
    const std::optional<double>& eps,
    const char* what,
    const char* unit)
{
    std::sort(drift.begin(), drift.end());
    double mean = 0;
    for (const double d : drift) mean += d;
    mean /= double(drift.size());
    const double p99 = drift[drift.size() * 99 / 100], max = drift.back();
    const auto in = [&](const double u) {
        return nlohmann::json{{"mean", mean / u}, {"p99", p99 / u}, {"max", max / u}};
    };
    nlohmann::json report = {{"lengths", in(length)}, {"mean_length", length}};
    logger().info(
        "{} lie from their preimages: mean {:.3g}, 99th percentile {:.3g}, max {:.3g} output {} "
        "lengths (mean {:.3g})",
        what,
        mean / length,
        p99 / length,
        max / length,
        unit,
        length);
    if (diagonal > 0) {
        report["diagonals"] = in(diagonal);
        report["diagonal"] = diagonal;
        logger().info(
            "  in the input's bounding-box diagonal ({:.3g}): mean {:.3g}, 99th percentile {:.3g}, "
            "max {:.3g}",
            diagonal,
            mean / diagonal,
            p99 / diagonal,
            max / diagonal);
    }
    if (eps) {
        report["eps"] = in(*eps);
        report["envelope_eps"] = *eps;
        logger().info(
            "  in the envelope's eps ({:.3g}): mean {:.3g}, 99th percentile {:.3g}, max {:.3g}",
            *eps,
            mean / *eps,
            p99 / *eps,
            max / *eps);
    }
    const bool large =
        max > kLargeDriftLengths * length && diagonal > 0 && max > kLargeDriftDiagonal * diagonal;
    report["large"] = large;
    if (large) {
        logger().warn(
            "{}: some lie far from their preimages -- {:.3g} output {} lengths, {:.3g} of the "
            "input's diagonal: the map stretches there, a bijection still (see the notes on "
            "drift in docs/tracking.md)",
            what,
            max / length,
            unit,
            max / diagonal);
    }
    return report;
}

/// The 3D position of a point on a complex.
Eigen::Vector3d position(
    const SurfacePoint& p,
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<std::array<uint64_t, 3>>& F)
{
    const auto& f = F[p.face];
    return p.bary[0] * V[f[0]] + p.bary[1] * V[f[1]] + p.bary[2] * V[f[2]];
}

/// One point per line, whitespace-separated numbers, '#' starting a comment. See the spec.
std::vector<std::vector<double>> read_points(const std::string& path, const size_t n)
{
    std::ifstream in(path);
    if (!in) log_and_throw_error("Could not read {}", path);
    std::vector<std::vector<double>> rows;
    std::string line;
    for (size_t number = 1; std::getline(in, line); ++number) {
        line = line.substr(0, line.find('#'));
        std::istringstream ss(line);
        std::vector<double> row;
        for (double x; ss >> x;) row.push_back(x);
        if (row.empty()) continue;
        if (row.size() != n) {
            log_and_throw_error("{}:{}: {} numbers, expected {}", path, number, row.size(), n);
        }
        rows.push_back(std::move(row));
    }
    return rows;
}

uint64_t id_of(const double x)
{
    return x < 0 ? kNoId : uint64_t(x);
}

std::string id_text(const uint64_t id)
{
    return id == kNoId ? std::string("-1") : std::to_string(id);
}

/// The map operation: points on the input to the output, or back.
SurfaceMapOptions options_of(const nlohmann::json& json_params)
{
    SurfaceMapOptions options;
    if (json_params["smoothing"] == "barycentric") options.smoothing = Smoothing::barycentric;
    if (json_params["scaffold"] == "ring") options.scaffold = Scaffold::ring;
    if (json_params["collapse_patch"] == "removed_star") {
        options.collapse_patch = CollapsePatch::removed_star;
    }
    if (json_params["anchors"] == "nearest") options.anchors = CurveAnchors::nearest;
    options.certify = json_params["certify"];
    options.source_accuracy = json_params["source_accuracy"];
    return options;
}

void map_points(
    const history::SurfaceHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root)
{
    using wmtk::utils::resolve_path;
    const std::string points_path = resolve_path(root, json_params["points"]).string();
    if (std::string(json_params["output_points"]).empty()) {
        log_and_throw_error("map: output_points is required");
    }
    const std::string output_points = resolve_path(root, json_params["output_points"]).string();
    const bool forward = json_params["direction"] == "to_output";
    igl::Timer timer;
    timer.start();
    const Tracking tracking(h, options_of(json_params));
    logger().info("map built in {:.3}s", timer.getElapsedTimeInSec());
    // A point named by a face is `face b0 b1 b2`, one named by vertices `v0 v1 v2 b0 b1 b2`.
    const size_t n_in = tracking.input_by_vertices() ? 6 : 4;
    const size_t n_out = tracking.output_by_vertices() ? 6 : 4;
    std::ofstream out(output_points);
    if (!out) log_and_throw_error("Could not write {}", output_points);
    out.precision(17);
    size_t lost = 0, total = 0;
    MapWarnings warnings;
    timer.start();
    // Further terms of points, if given: points_path.tail, a line `row n t...` adds the sum of n
    // terms (three coordinates each) to the point on line `row` (from 0).
    std::vector<Eigen::Vector3d> lows;
    if (std::ifstream tails(points_path + ".tail"); tails) {
        std::string line;
        while (std::getline(tails, line)) {
            std::istringstream ss(line);
            size_t row = 0, n = 0;
            if (!(ss >> row >> n)) continue;
            if (row >= lows.size()) lows.resize(row + 1, Eigen::Vector3d::Zero());
            for (size_t i = 0; i < n; ++i) {
                Eigen::Vector3d t;
                if (ss >> t[0] >> t[1] >> t[2]) lows[row] += t;
            }
        }
    }
    const auto low = [&](const size_t row) {
        return row < lows.size() ? lows[row] : Eigen::Vector3d(Eigen::Vector3d::Zero());
    };
    // Further terms of the mapped points, in the same format, beside them: a point the doubles
    // do not tell precisely enough (an ill-conditioned map) has one.
    std::ofstream out_tails(output_points + ".tail");
    if (!out_tails) log_and_throw_error("Could not write {}.tail", output_points);
    out_tails.precision(17);
    size_t row_out = 0, with_term = 0;
    const auto write_low = [&](const Eigen::Vector3d& lo) {
        if ((lo.array() != 0).any()) {
            out_tails << row_out << " 1 " << lo[0] << " " << lo[1] << " " << lo[2] << "\n";
            ++with_term;
        }
        ++row_out;
    };
    if (forward) {
        std::vector<InputPoint> pts;
        for (const auto& r : read_points(points_path, n_in)) {
            InputPoint p;
            if (tracking.input_by_vertices()) {
                p.vertices = {{id_of(r[0]), id_of(r[1]), id_of(r[2])}};
                p.bary = Eigen::Vector3d(r[3], r[4], r[5]);
                p.lo = low(pts.size());
            } else {
                p.face = id_of(r[0]);
                p.bary = Eigen::Vector3d(r[1], r[2], r[3]);
                p.lo = low(pts.size());
            }
            pts.push_back(p);
        }
        total = pts.size();
        for (const OutputPoint& p : tracking.to_output(pts, &warnings)) {
            const bool none =
                tracking.output_by_vertices() ? p.vertices[0] == kNoId : p.face == kNoId;
            lost += none;
            if (tracking.output_by_vertices()) {
                for (const uint64_t v : p.vertices) out << id_text(none ? kNoId : v) << " ";
            } else {
                out << id_text(p.face) << " ";
            }
            out << p.bary[0] << " " << p.bary[1] << " " << p.bary[2] << "\n";
            write_low(p.lo);
        }
    } else {
        std::vector<OutputPoint> pts;
        for (const auto& r : read_points(points_path, n_out)) {
            OutputPoint p;
            if (tracking.output_by_vertices()) {
                p.vertices = {{id_of(r[0]), id_of(r[1]), id_of(r[2])}};
                p.bary = Eigen::Vector3d(r[3], r[4], r[5]);
                p.lo = low(pts.size());
            } else {
                p.face = id_of(r[0]);
                p.bary = Eigen::Vector3d(r[1], r[2], r[3]);
                p.lo = low(pts.size());
            }
            pts.push_back(p);
        }
        total = pts.size();
        for (const InputPoint& p : tracking.to_input(pts, &warnings)) {
            const bool none =
                tracking.input_by_vertices() ? p.vertices[0] == kNoId : p.face == kNoId;
            lost += none;
            if (tracking.input_by_vertices()) {
                for (const uint64_t v : p.vertices) out << id_text(none ? kNoId : v) << " ";
            } else {
                out << id_text(p.face) << " ";
            }
            out << p.bary[0] << " " << p.bary[1] << " " << p.bary[2] << "\n";
            write_low(p.lo);
        }
    }
    logger().info(
        "{} points mapped to the {} in {:.3}s, {} without an image, {} with a further term; "
        "written to {}",
        total,
        forward ? "output" : "input",
        timer.getElapsedTimeInSec(),
        lost,
        with_term,
        output_points);
    log_warnings("mapping", warnings);
}

/// Further terms of segment ends (SurfaceSegment::tail), in a file of their own beside the
/// segments: a line `row end n t...` gives end `end` (0 or 1) of the segment on line `row`
/// (from 0) n terms of three coordinates each. Segments without a line have none.
void write_tails(std::ostream& out, const size_t row, const SurfaceSegment& s)
{
    if (!s.tail) return;
    for (int end = 0; end < 2; ++end) {
        const BaryTail& t = (*s.tail)[end];
        if (t.empty()) continue;
        out << row << " " << end << " " << t.size();
        for (const Eigen::Vector3d& x : t) out << " " << x[0] << " " << x[1] << " " << x[2];
        out << "\n";
    }
}

void read_tails(const std::string& path, const std::vector<SurfaceSegment*>& rows)
{
    std::ifstream in(path);
    if (!in) return;
    std::string line;
    for (size_t number = 1; std::getline(in, line); ++number) {
        std::istringstream ss(line);
        size_t row = 0, n = 0;
        int end = 0;
        if (!(ss >> row >> end >> n)) continue;
        if (row >= rows.size() || end < 0 || end > 1) {
            log_and_throw_error("{}:{}: no segment end {} {}", path, number, row, end);
        }
        BaryTail t(n);
        for (Eigen::Vector3d& x : t) {
            if (!(ss >> x[0] >> x[1] >> x[2])) {
                log_and_throw_error("{}:{}: expected {} terms", path, number, n);
            }
        }
        SurfaceSegment& s = *rows[row];
        auto both = s.tail ? *s.tail : std::array<BaryTail, 2>{};
        both[end] = std::move(t);
        s.tail = std::make_shared<const std::array<BaryTail, 2>>(std::move(both));
    }
}

/// The map_curves operation: curves on the input to the output, or back. Each line of the file is
/// a segment, `curve face a0 a1 a2 b0 b1 b2`; a curve's segments are in order.
void map_surface_curves(
    const history::SurfaceHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root)
{
    using wmtk::utils::resolve_path;
    if (std::string(json_params["output_points"]).empty()) {
        log_and_throw_error("map_curves: output_points is required");
    }
    const std::string output_points = resolve_path(root, json_params["output_points"]).string();
    const bool forward = json_params["direction"] == "to_output";
    igl::Timer timer;
    timer.start();
    const SurfaceMap map(h, options_of(json_params));
    logger().info("map built in {:.3}s", timer.getElapsedTimeInSec());
    std::vector<SurfaceCurve> curves;
    const std::string points_path = resolve_path(root, json_params["points"]).string();
    std::vector<std::pair<size_t, size_t>> order; // curve and place of each line
    for (const auto& r : read_points(points_path, 8)) {
        // A curve id is a non-negative integer, one of the curves' own (not a count to allocate).
        if (!(r[0] >= 0 && r[0] < 1e9 && r[0] == std::floor(r[0]))) {
            log_and_throw_error(
                "{}: segment {} (from 1): curve id {} is not a non-negative integer below 1e9",
                points_path,
                order.size() + 1,
                r[0]);
        }
        const size_t c = size_t(r[0]);
        if (c >= curves.size()) curves.resize(c + 1);
        order.emplace_back(c, curves[c].size());
        curves[c].push_back(
            {id_of(r[1]), {Eigen::Vector3d(r[2], r[3], r[4]), Eigen::Vector3d(r[5], r[6], r[7])}});
    }
    std::vector<SurfaceSegment*> rows;
    for (const auto& [c, i] : order) rows.push_back(&curves[c][i]);
    read_tails(points_path + ".tail", rows);
    timer.start();
    MapWarnings warnings;
    const auto mapped =
        forward ? map.curves_to_output(curves, &warnings) : map.curves_to_input(curves, &warnings);
    const double time = timer.getElapsedTimeInSec();
    std::ofstream out(output_points);
    if (!out) log_and_throw_error("Could not write {}", output_points);
    out.precision(17);
    size_t in = 0, total = 0;
    for (const SurfaceCurve& c : curves) in += c.size();
    std::ofstream tails(output_points + ".tail");
    if (!tails) log_and_throw_error("Could not write {}.tail", output_points);
    tails.precision(17);
    for (size_t c = 0; c < mapped.size(); ++c) {
        for (size_t part = 0; part < mapped[c].size(); ++part) {
            for (const SurfaceSegment& s : mapped[c][part]) {
                out << c << " " << part << " " << s.face;
                for (const auto& b : s.bary) out << " " << b[0] << " " << b[1] << " " << b[2];
                out << "\n";
                write_tails(tails, total, s);
                ++total;
            }
        }
    }
    logger().info(
        "{} curves mapped to the {} in {:.3}s: {} segments became {}; written to {}",
        curves.size(),
        forward ? "output" : "input",
        time,
        in,
        total,
        output_points);
    log_warnings("mapping", warnings);
}

void log_warnings(const char* what, const CurveMapWarnings& w)
{
    logger().info(
        "{}: {} warning(s) -- topology {}, merged segments {}, overlapping {}, unlocated {}, "
        "replaced segments {}",
        what,
        w.total(),
        w.topology,
        w.merged_segments,
        w.overlapping,
        w.unlocated,
        w.replaced);
    if (w.total() > 0) logger().warn("{}: the map is not a bijection everywhere", what);
}

CurveMapOptions curve_options_of(const nlohmann::json& json_params)
{
    CurveMapOptions options;
    if (json_params["smoothing"] == "barycentric") options.smoothing = Smoothing::barycentric;
    if (json_params["anchors"] == "nearest") options.anchors = CurveAnchors::nearest;
    return options;
}

/// The 3D position of a point on curves.
Eigen::Vector3d position(
    const CurvePoint& p,
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<std::array<uint64_t, 2>>& S)
{
    return p.bary[0] * V[S[p.segment][0]] + p.bary[1] * V[S[p.segment][1]];
}

/// The map operation on curves: points on the input to the output, or back.
void map_curve_points(
    const history::CurveHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root)
{
    using wmtk::utils::resolve_path;
    const std::string points_path = resolve_path(root, json_params["points"]).string();
    if (std::string(json_params["output_points"]).empty()) {
        log_and_throw_error("map: output_points is required");
    }
    const std::string output_points = resolve_path(root, json_params["output_points"]).string();
    const bool forward = json_params["direction"] == "to_output";
    igl::Timer timer;
    timer.start();
    const CurveTracking tracking(h, curve_options_of(json_params));
    logger().info("map built in {:.3}s", timer.getElapsedTimeInSec());
    std::ofstream out(output_points);
    if (!out) log_and_throw_error("Could not write {}", output_points);
    out.precision(17);
    size_t lost = 0, total = 0;
    CurveMapWarnings warnings;
    timer.start();
    if (forward) {
        std::vector<InputCurvePoint> pts;
        for (const auto& r : read_points(points_path, 3)) {
            pts.push_back({id_of(r[0]), Eigen::Vector2d(r[1], r[2])});
        }
        total = pts.size();
        for (const OutputCurvePoint& p : tracking.to_output(pts, &warnings)) {
            const bool none =
                tracking.output_by_vertices() ? p.vertices[0] == kNoId : p.segment == kNoId;
            lost += none;
            if (tracking.output_by_vertices()) {
                for (const uint64_t v : p.vertices) out << id_text(none ? kNoId : v) << " ";
            } else {
                out << id_text(p.segment) << " ";
            }
            out << p.bary[0] << " " << p.bary[1] << "\n";
        }
    } else {
        std::vector<OutputCurvePoint> pts;
        for (const auto& r : read_points(points_path, tracking.output_by_vertices() ? 4 : 3)) {
            OutputCurvePoint p;
            if (tracking.output_by_vertices()) {
                p.vertices = {{id_of(r[0]), id_of(r[1])}};
                p.bary = Eigen::Vector2d(r[2], r[3]);
            } else {
                p.segment = id_of(r[0]);
                p.bary = Eigen::Vector2d(r[1], r[2]);
            }
            pts.push_back(p);
        }
        total = pts.size();
        for (const InputCurvePoint& p : tracking.to_input(pts, &warnings)) {
            lost += p.segment == kNoId;
            out << id_text(p.segment) << " " << p.bary[0] << " " << p.bary[1] << "\n";
        }
    }
    logger().info(
        "{} points mapped to the {} in {:.3}s, {} without an image; written to {}",
        total,
        forward ? "output" : "input",
        timer.getElapsedTimeInSec(),
        lost,
        output_points);
    log_warnings("mapping", warnings);
}

/// The operations on a curve history (triwild's, tetwild's or simwild's curve_history_output);
/// `history_path` names it in messages. Returns
/// info's report, and on the memory route the feature points of features, which the file route
/// writes to output_points; map writes its points and returns an empty one.
nlohmann::json curves(
    const history::CurveHistory& h,
    const std::string& history_path,
    const nlohmann::json& json_params,
    const std::filesystem::path& root,
    const bool memory)
{
    igl::Timer timer;
    const std::string operation = json_params["operation"];
    if (operation == "map") {
        map_curve_points(h, json_params, root);
        return nlohmann::json::object();
    }
    if (operation == "transfer") {
        log_and_throw_error("transfer carries a surface's fields; {} holds curves", history_path);
    }

    timer.start();
    const CurveTracking tracking(h, curve_options_of(json_params));
    const double build_time = timer.getElapsedTimeInSec();
    const CurveMap& map = tracking.map();
    const auto& steps = map.steps_by_kind();
    logger().info(
        "map built in {:.3}s: {} splits, {} collapses, {} vertex moves, {} relabels, {} embeds, "
        "{} consolidations",
        timer.getElapsedTimeInSec(),
        steps[size_t(history::EditKind::split_edge)],
        steps[size_t(history::EditKind::collapse_edge)],
        steps[size_t(history::EditKind::move_vertices)],
        steps[size_t(history::EditKind::relabel)],
        steps[size_t(history::EditKind::embed)],
        steps[size_t(history::EditKind::consolidate)]);
    log_warnings("building the map", map.build_warnings());
    for (size_t i = 0; i < std::min<size_t>(map.warned_edits().size(), 5); ++i) {
        const size_t k = map.warned_edits()[i];
        const auto& e = h.edits[k];
        logger().warn(
            "  edit {} (kind {}): vertices {}, faces {}",
            k,
            int(e.kind),
            nlohmann::json(e.v).dump(),
            nlohmann::json(e.faces).dump());
    }

    const std::vector<FeaturePoint> features = tracking.feature_points();
    const size_t kept = size_t(std::count_if(features.begin(), features.end(), [](const auto& f) {
        return f.output_vertex != kNoId;
    }));
    logger().info(
        "{} feature points on the input (curve ends, junctions, input points), {} of them at an "
        "output vertex",
        features.size(),
        kept);
    if (operation == "features" && memory) {
        // Each feature point as its input vertex and the output vertex it became, -1 for none:
        // an Int64 array of two columns, as a list of pairs.
        nlohmann::json pairs = nlohmann::json::array();
        for (const FeaturePoint& f : features) {
            pairs.push_back(
                {f.input_vertex == kNoId ? int64_t(-1) : int64_t(f.input_vertex),
                 f.output_vertex == kNoId ? int64_t(-1) : int64_t(f.output_vertex)});
        }
        return {{"feature_points", std::move(pairs)}, {"feature_points_at_output_vertex", kept}};
    }
    if (operation == "features") {
        if (std::string(json_params["output_points"]).empty()) {
            log_and_throw_error("features: output_points is required");
        }
        const std::string output_points =
            wmtk::utils::resolve_path(root, json_params["output_points"]).string();
        std::ofstream out(output_points);
        if (!out) log_and_throw_error("Could not write {}", output_points);
        for (const FeaturePoint& f : features) {
            out << id_text(f.input_vertex) << " " << id_text(f.output_vertex) << "\n";
        }
        logger().info("feature points written to {}", output_points);
        return nlohmann::json::object();
    }

    nlohmann::json report;
    report["edits"] = h.edits.size();
    report["build_time_sec"] = build_time;
    report["splits"] = steps[size_t(history::EditKind::split_edge)];
    report["collapses"] = steps[size_t(history::EditKind::collapse_edge)];
    report["vertex_moves"] = steps[size_t(history::EditKind::move_vertices)];
    report["relabels"] = steps[size_t(history::EditKind::relabel)];
    report["embeds"] = steps[size_t(history::EditKind::embed)];
    report["consolidations"] = steps[size_t(history::EditKind::consolidate)];
    report["nearest_steps"] = map.nearest_steps();
    report["build_warnings"] = warnings_report(map.build_warnings());
    report["feature_points"] = features.size();
    report["feature_points_at_output_vertex"] = kept;

    // info: the output's segment midpoints to the input and back, and how far they lie from
    // their preimages (drift_report).
    const auto& V = map.output_vertices();
    const auto& S = map.output_segments();
    std::vector<CurvePoint> midpoints;
    double length = 0;
    for (uint64_t f = 0; f < S.size(); ++f) {
        if (!map.output_segment_alive()[f]) continue;
        midpoints.push_back({f, Eigen::Vector2d::Constant(0.5)});
        length += (V[S[f][0]] - V[S[f][1]]).norm();
    }
    timer.start();
    CurveMapWarnings to_input_warnings, to_output_warnings;
    const auto in = map.to_input(midpoints, &to_input_warnings);
    log_warnings("output midpoints to the input", to_input_warnings);
    report["to_input_warnings"] = warnings_report(to_input_warnings);
    // Back to the output, the midpoints that reached the input: one that did not is lost, and
    // counted once, in to_input's warnings.
    std::vector<size_t> reached;
    std::vector<CurvePoint> found;
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i].segment >= map.input_segments().size()) continue;
        reached.push_back(i);
        found.push_back(in[i]);
    }
    const auto back = map.to_output(found, &to_output_warnings);
    log_warnings("and back to the output", to_output_warnings);
    report["to_output_warnings"] = warnings_report(to_output_warnings);
    double max_err = 0;
    size_t lost = midpoints.size() - found.size();
    std::vector<double> drift;
    for (size_t k = 0; k < found.size(); ++k) {
        const size_t i = reached[k];
        drift.push_back((position(midpoints[i], V, S) -
                         position(found[k], map.input_vertices(), map.input_segments()))
                            .norm());
        if (back[k].segment >= S.size()) {
            ++lost;
            continue;
        }
        max_err =
            std::max(max_err, (position(back[k], V, S) - position(midpoints[i], V, S)).norm());
    }
    logger().info(
        "{} output midpoints mapped to the input and back in {:.3}s: max displacement {:.3g}, {} "
        "lost",
        midpoints.size(),
        timer.getElapsedTimeInSec(),
        max_err,
        lost);
    report["midpoints"] = midpoints.size();
    report["round_trip_max_displacement"] = max_err;
    report["round_trip_lost"] = lost;
    if (!drift.empty() && length > 0) {
        const double d =
            diagonal(map.input_vertices(), map.input_segments(), map.input_segment_alive());
        report["drift"] = drift_report(
            std::move(drift),
            length / double(midpoints.size()),
            d,
            envelope_eps(h.metadata, d),
            "output midpoints",
            "segment");
    }
    return report;
}

void run(nlohmann::json json_params, io::ComponentIO& component_io)
{
    component_io.prepare(json_params, "tracking");
    using wmtk::utils::resolve_path;
    // On the memory route the history is the bytes of one, a producer's report["history"],
    // never a file name; the spec describes the file route's option, a path.
    std::vector<uint8_t> history_bytes;
    if (json_params.contains("history") && json_params["history"].is_binary()) {
        if (!component_io.memory()) {
            throw std::runtime_error(
                "tracking: history is a file on the file route; the bytes of one are taken "
                "on the memory route");
        }
        history_bytes = json_params["history"].get_binary();
        json_params["history"] = "";
    } else if (component_io.memory() && json_params.contains("history")) {
        throw std::runtime_error(
            "tracking: on the memory route history is the bytes of a history -- a "
            "component's report[\"history\"], or history::read_history / wm.read_history of a "
            "file -- not a file name");
    }
    // And volume_history the bytes of a volume history, a producer's report["volume_history"].
    std::vector<uint8_t> volume_history_bytes;
    if (json_params.contains("volume_history") && json_params["volume_history"].is_binary()) {
        if (!component_io.memory()) {
            throw std::runtime_error(
                "tracking: volume_history is a file on the file route; the bytes of one are "
                "taken on the memory route");
        }
        volume_history_bytes = json_params["volume_history"].get_binary();
        json_params["volume_history"] = "";
    } else if (component_io.memory() && json_params.contains("volume_history")) {
        throw std::runtime_error(
            "tracking: on the memory route volume_history is the bytes of a volume history -- a "
            "component's report[\"volume_history\"], or history::read_history / "
            "wm.read_history of a file -- not a file name");
    }
    {
        const auto spec = jse::embed::wmtk_tracking_spec::tracking_spec::spec();
        jse::JSE spec_engine;
        if (!spec_engine.verify_json(json_params, spec)) {
            log_and_throw_error(spec_engine.log2str());
        }
        json_params = spec_engine.inject_defaults(json_params, spec);
    }
    if (component_io.memory()) {
        // map and map_volume read and write text files of points; in memory, points are mapped
        // through Tracking, CurveTracking and VolumeTracking (wm.Tracking, wm.CurveTracking and
        // wm.VolumeTracking in Python).
        const std::string op = json_params["operation"];
        if (op == "map" || op == "map_curves" || op == "map_volume") {
            throw std::runtime_error(
                "tracking: operation " + op +
                " reads and writes files of points; on the memory route only info, transfer, "
                "features and volume run, and points are mapped through Tracking, CurveTracking "
                "and VolumeTracking (wm.Tracking, wm.CurveTracking, wm.VolumeTracking)");
        }
        // The memory route writes no files: the meshes come back in the result. volume's
        // output_tet_mesh is a mesh given, not one written.
        json_params["output_obj"] = "";
        if (op != "volume") json_params["output_tet_mesh"] = "";
    }
    const std::filesystem::path root = json_params["input_dir"];
    {
        std::string log_file_name = json_params["log_file"];
        if (!log_file_name.empty()) {
            set_file_logger(resolve_path(root, log_file_name).string());
            logger().flush_on(spdlog::level::info);
        }
    }

    const std::string history_path = component_io.memory()
                                         ? std::string("the history given")
                                         : resolve_path(root, json_params["history"]).string();
    igl::Timer timer;
    timer.start();
    // A surface's history or curves' (triwild's, or a curve_history_output): the header says
    // which.
    if ((component_io.memory() ? history::face_size(history_bytes)
                               : history::face_size(history_path)) == 2) {
        const history::CurveHistory h = component_io.memory()
                                            ? history::CurveHistory::from_bytes(history_bytes)
                                            : history::CurveHistory::load(history_path);
        logger().info(
            "loaded {} edits on curves from {} in {:.3}s",
            h.edits.size(),
            history_path,
            timer.getElapsedTimeInSec());
        component_io.result.second =
            curves(h, history_path, json_params, root, component_io.memory());
        return;
    }
    if (json_params["operation"] == "features") {
        log_and_throw_error(
            "features lists a curve history's feature points; {} holds a surface",
            history_path);
    }
    timer.start();
    const history::SurfaceHistory h = component_io.memory()
                                          ? history::SurfaceHistory::from_bytes(history_bytes)
                                          : history::SurfaceHistory::load(history_path);
    logger().info(
        "loaded {} edits from {} in {:.3}s",
        h.edits.size(),
        history_path,
        timer.getElapsedTimeInSec());

    if (json_params["operation"] == "map_curves") {
        map_surface_curves(h, json_params, root);
        return;
    }
    if (json_params["operation"] == "map") {
        map_points(h, json_params, root);
        return;
    }
    if (json_params["operation"] == "volume") {
        // The volume history and the meshes: files on the file route, the bytes and meshes of
        // the call on the memory route.
        const std::string volume_path = json_params["volume_history"];
        if (!component_io.memory() && volume_path.empty()) {
            log_and_throw_error("volume operations need volume_history");
        }
        if (component_io.memory() && volume_history_bytes.empty()) {
            throw std::runtime_error(
                "tracking: volume needs volume_history, the bytes of the volume history");
        }
        history::VolumeHistory volume =
            component_io.memory()
                ? history::VolumeHistory::from_bytes(volume_history_bytes)
                : history::VolumeHistory::load(resolve_path(root, volume_path).string());
        std::optional<MeshData> read_in, read_out;
        const MeshData *in = nullptr, *out = nullptr;
        const std::string tet_mesh = json_params["tet_mesh"];
        const std::string output_tet_mesh = json_params["output_tet_mesh"];
        if (!tet_mesh.empty()) {
            in = component_io.memory()
                     ? &component_io.mesh(tet_mesh)
                     : &read_in.emplace(read_tet_mesh(resolve_path(root, tet_mesh).string()));
        }
        if (!output_tet_mesh.empty()) {
            out = component_io.memory() ? &component_io.mesh(output_tet_mesh)
                                        : &read_out.emplace(read_tet_mesh(
                                              resolve_path(root, output_tet_mesh).string()));
        }
        component_io.result.second = volume_info(
            h,
            std::move(volume),
            in,
            out,
            json_params["samples"],
            volume_map_options(json_params));
        return;
    }
    if (json_params["operation"] == "map_volume") {
        map_volume_points(h, json_params, root);
        return;
    }
    if (json_params["operation"] == "map_volume_surfaces") {
        map_volume_surfaces(h, json_params, root);
        return;
    }

    timer.start();
    const SurfaceMap map(h, options_of(json_params));
    const double build_time = timer.getElapsedTimeInSec();
    const auto& cells = map.cells_by_kind();
    logger().info(
        "map built in {:.3}s: {} edge splits, {} face splits, {} collapses, {} swaps, {} "
        "consolidations",
        timer.getElapsedTimeInSec(),
        cells[size_t(history::EditKind::split_edge)],
        cells[size_t(history::EditKind::split_face)],
        cells[size_t(history::EditKind::collapse_edge)],
        cells[size_t(history::EditKind::swap_edge)],
        cells[size_t(history::EditKind::consolidate)]);
    logger().info(
        "{} side(s) of collapses along the boundary or a feature curve; {} vertex moves, {} of "
        "them keeping barycentric coordinates",
        map.curve_collapses(),
        cells[size_t(history::EditKind::move_vertices)] + map.kept_moves(),
        map.kept_moves());
    if (map.folded_cells() > 0) {
        logger().info(
            "{} local maps span a patch the remesher folded over; the map stretches there",
            map.folded_cells());
    }
    log_warnings("building the map", map.build_warnings());
    for (size_t i = 0; i < std::min<size_t>(map.warned_edits().size(), 5); ++i) {
        const size_t k = map.warned_edits()[i];
        const auto& e = h.edits[k];
        logger().warn(
            "  edit {} (kind {}): vertices {}, faces {}",
            k,
            int(e.kind),
            nlohmann::json(e.v).dump(),
            nlohmann::json(e.faces).dump());
    }

    if (json_params["operation"] == "transfer") {
        const std::string input_name = json_params["input"];
        std::string input;
        SurfaceData in;
        if (component_io.memory()) {
            // The memory route never resolves a name as a file: the input is a mesh given.
            if (input_name.empty()) {
                throw std::runtime_error(
                    "tracking: a transfer on the memory route needs input, the mesh the "
                    "history starts from");
            }
            input = "input " + input_name;
            in = surface_from_mesh(component_io.mesh(input_name), input, true);
        } else {
            // The input: as given, or the files the history's application read, from its
            // parameters.
            std::vector<std::string> inputs;
            if (!input_name.empty()) {
                inputs.push_back(resolve_path(root, input_name).string());
            } else {
                const auto app = nlohmann::json::parse(h.metadata, nullptr, false);
                if (app.is_discarded() || !app.contains("input")) {
                    log_and_throw_error("{} names no input; give one", history_path);
                }
                // On the memory route the input was a mesh of the call, named by its key: a
                // file of that name here is some other file.
                if (app.value("route", "file") == "memory") {
                    log_and_throw_error(
                        "{} was recorded on the memory route, where its input was a mesh, not a "
                        "file; give input",
                        history_path);
                }
                const std::filesystem::path app_root =
                    app.contains("input_dir") ? std::filesystem::path(std::string(app["input_dir"]))
                                              : std::filesystem::path();
                const auto& in_json = app["input"];
                for (const auto& p :
                     in_json.is_array() ? in_json : nlohmann::json::array({in_json})) {
                    inputs.push_back(resolve_path(app_root, std::string(p)).string());
                    // A history recorded on the memory route names the input meshes, not files.
                    if (!std::filesystem::exists(inputs.back())) {
                        log_and_throw_error(
                            "{} names the input {}, which is not a file here; give one",
                            history_path,
                            inputs.back());
                    }
                }
            }
            input = nlohmann::json(inputs).dump();
            in = read_surface(inputs);
        }
        std::string why;
        if (!matches_input(map, in, why)) {
            log_and_throw_error(
                "{} is not the surface {} starts from: {}",
                input,
                history_path,
                why);
        }
        timer.start();
        MapWarnings warnings;
        const SurfaceData out = transfer_fields(map, in, &warnings);
        log_warnings("output centroids to the input", warnings);
        const std::string output = json_params["output"];
        if (component_io.memory()) {
            component_io.result.first["mesh"] = mesh_from_surface(out);
        } else {
            write_surface_msh(output, out);
        }
        const std::string tet_mesh = json_params["tet_mesh"];
        const std::string output_tet_mesh = json_params["output_tet_mesh"];
        if (!tet_mesh.empty()) {
            if (output_tet_mesh.empty() && !component_io.memory())
                log_and_throw_error("tet_mesh given without output_tet_mesh");
            // The surface's vertices by the tet mesh's own ids, which the history saved.
            if (h.output_vertex_ids.empty()) {
                log_and_throw_error(
                    "tet_mesh: {} ends at a surface output, not at a tet mesh's tracked surface",
                    history_path);
            }
            const auto rows = output_rows(map, h.output_vertex_ids);
            if (component_io.memory()) {
                MeshData with_fields = component_io.mesh(tet_mesh);
                add_surface(with_fields, out, rows, "tet_mesh " + tet_mesh);
                component_io.result.first["tet_mesh"] = std::move(with_fields);
            } else {
                write_surface_into_msh(
                    resolve_path(root, tet_mesh).string(),
                    output_tet_mesh,
                    out,
                    rows);
                logger().info(
                    "fields written onto the tracked surface of {}: {}",
                    tet_mesh,
                    output_tet_mesh);
            }
        }
        const std::string output_obj = json_params["output_obj"];
        if (!output_obj.empty()) {
            write_surface_obj(output_obj, out, json_params["uv_field"], json_params["texture"]);
            logger().info("textured output written to {}", output_obj);
        }
        std::vector<std::string> fields;
        for (const auto* f : {&out.face_fields, &out.corner_fields}) {
            for (const auto& [name, field] : *f) fields.push_back(name);
        }
        logger().info(
            "{} field(s) carried from {} faces onto {} in {:.3}s{}",
            fields.size(),
            in.faces.size(),
            out.faces.size(),
            timer.getElapsedTimeInSec(),
            component_io.memory() ? std::string() : "; written to " + output);
        component_io.result.second = {
            {"build_time_sec", build_time},
            {"build_warnings", warnings_report(map.build_warnings())},
            {"input_faces", in.faces.size()},
            {"output_faces", out.faces.size()},
            {"fields", fields},
            {"to_input_warnings", warnings_report(warnings)}};
        return;
    }

    nlohmann::json report;
    report["edits"] = h.edits.size();
    report["build_time_sec"] = build_time;
    report["edge_splits"] = cells[size_t(history::EditKind::split_edge)];
    report["face_splits"] = cells[size_t(history::EditKind::split_face)];
    report["collapses"] = cells[size_t(history::EditKind::collapse_edge)];
    report["swaps"] = cells[size_t(history::EditKind::swap_edge)];
    report["consolidations"] = cells[size_t(history::EditKind::consolidate)];
    report["curve_collapses"] = map.curve_collapses();
    report["vertex_moves"] = cells[size_t(history::EditKind::move_vertices)] + map.kept_moves();
    report["kept_moves"] = map.kept_moves();
    report["folded_cells"] = map.folded_cells();
    report["nearest_steps"] = map.nearest_steps();
    report["build_warnings"] = warnings_report(map.build_warnings());

    // info: the shape of the output's triangles, by how many feature edges they have.
    {
        const auto& V = map.output_vertices();
        const auto& F = map.output_faces();
        const auto& fe = map.output_feature_edges();
        std::array<std::vector<double>, 3> min_angles; // 0, 1, 2+ feature edges
        for (uint64_t f = 0; f < F.size(); ++f) {
            if (!map.output_face_alive()[f]) continue;
            double a_min = 180;
            int n_feature = 0;
            for (int k = 0; k < 3; ++k) {
                const Eigen::Vector3d& p = V[F[f][k]];
                const Eigen::Vector3d u = V[F[f][(k + 1) % 3]] - p, w = V[F[f][(k + 2) % 3]] - p;
                const double c = u.dot(w) / (u.norm() * w.norm());
                a_min = std::min(a_min, std::acos(std::clamp(c, -1., 1.)) * 180 / M_PI);
                uint64_t a = F[f][k], b = F[f][(k + 1) % 3];
                if (a > b) std::swap(a, b);
                n_feature += fe.count({{a, b}}) > 0;
            }
            min_angles[std::min(n_feature, 2)].push_back(a_min);
        }
        const char* what[3] = {"no feature edge", "one feature edge", "two or more"};
        const char* key[3] = {"no_feature_edge", "one_feature_edge", "two_or_more"};
        for (int c = 0; c < 3; ++c) {
            auto& a = min_angles[c];
            if (a.empty()) continue;
            std::sort(a.begin(), a.end());
            const auto below = [&a](double t) {
                return size_t(std::lower_bound(a.begin(), a.end(), t) - a.begin());
            };
            report["output_faces"][key[c]] = {
                {"faces", a.size()},
                {"min_angle", a.front()},
                {"min_angle_1st_percentile", a[a.size() / 100]},
                {"below_1_deg", below(1)},
                {"below_5_deg", below(5)},
                {"below_10_deg", below(10)}};
            logger().info(
                "output faces with {}: {} -- min angle {:.3g} deg, 1st percentile {:.3g}, below "
                "1 deg {}, below 5 deg {}, below 10 deg {}",
                what[c],
                a.size(),
                a.front(),
                a[a.size() / 100],
                below(1),
                below(5),
                below(10));
        }
    }

    // info: the output's face centroids to the input and back.
    std::vector<SurfacePoint> centroids;
    for (uint64_t f = 0; f < map.output_faces().size(); ++f) {
        if (map.output_face_alive()[f]) centroids.push_back({f, Eigen::Vector3d::Constant(1. / 3)});
    }
    timer.start();
    MapWarnings to_input_warnings, to_output_warnings;
    const auto in = map.to_input(centroids, &to_input_warnings);
    log_warnings("output centroids to the input", to_input_warnings);
    report["to_input_warnings"] = warnings_report(to_input_warnings);
    // Back to the output, the centroids that reached the input: one that did not is lost, and
    // counted once, in to_input's warnings.
    std::vector<size_t> reached;
    std::vector<SurfacePoint> found;
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i].face >= map.input_faces().size()) continue;
        reached.push_back(i);
        found.push_back(in[i]);
    }
    const auto back = map.to_output(found, &to_output_warnings);
    log_warnings("and back to the output", to_output_warnings);
    report["to_output_warnings"] = warnings_report(to_output_warnings);
    double max_err = 0;
    size_t lost = centroids.size() - found.size();
    for (size_t k = 0; k < found.size(); ++k) {
        if (back[k].face >= map.output_faces().size()) {
            ++lost;
            continue;
        }
        const size_t i = reached[k];
        const double err = (position(back[k], map.output_vertices(), map.output_faces()) -
                            position(centroids[i], map.output_vertices(), map.output_faces()))
                               .norm();
        max_err = std::max(max_err, err);
    }
    logger().info(
        "{} output centroids mapped to the input and back in {:.3}s: max displacement {:.3g}, {} "
        "lost",
        centroids.size(),
        timer.getElapsedTimeInSec(),
        max_err,
        lost);
    report["centroids"] = centroids.size();
    report["round_trip_max_displacement"] = max_err;
    report["round_trip_lost"] = lost;

    // How far the map moves points: each output centroid from its preimage on the input, in 3D
    // (drift_report).
    double edges = 0;
    size_t n_edges = 0;
    std::vector<double> drift;
    for (size_t i = 0; i < centroids.size(); ++i) {
        const auto& t = map.output_faces()[centroids[i].face];
        for (int k = 0; k < 3; ++k) {
            edges += (map.output_vertices()[t[k]] - map.output_vertices()[t[(k + 1) % 3]]).norm();
        }
        n_edges += 3;
        if (in[i].face >= map.input_faces().size()) continue;
        drift.push_back((position(centroids[i], map.output_vertices(), map.output_faces()) -
                         position(in[i], map.input_vertices(), map.input_faces()))
                            .norm());
    }
    if (!drift.empty() && n_edges > 0) {
        const double d = diagonal(map.input_vertices(), map.input_faces(), map.input_face_alive());
        report["drift"] = drift_report(
            std::move(drift),
            edges / double(n_edges),
            d,
            envelope_eps(h.metadata, d),
            "output centroids",
            "edge");
    }
    component_io.result.second = std::move(report);
}

} // namespace

void tracking(nlohmann::json json_params)
{
    io::ComponentIO context;
    run(std::move(json_params), context);
}
ComponentResult tracking(nlohmann::json json_params, const MeshMap& meshes)
{
    io::ComponentIO context(&meshes);
    run(std::move(json_params), context);
    return std::move(context.result);
}

} // namespace wmtk::components::tracking
