// wm.Tracking, wm.CurveTracking and wm.VolumeTracking: the tracking component's maps between an
// application's input and its output, built from a history -- the bytes a memory call returns as
// report["history"] (and report["volume_history"]), or the file the file route writes -- and
// mapping NumPy arrays of points either way.

#include "mesh_conversion.hpp"

#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h>
#include <pybind11_json/pybind11_json.hpp>

#include <wmtk/components/tracking/tracking.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/VolumeHistory.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/Rational.hpp>

#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace py = pybind11;
using namespace pybind11::literals;

namespace wmtk::python {
namespace {

using components::tracking::CollapsePatch;
using components::tracking::CurveAnchors;
using components::tracking::CurveMapOptions;
using components::tracking::CurveMapWarnings;
using components::tracking::CurveTracking;
using components::tracking::InputCurvePoint;
using components::tracking::InputPoint;
using components::tracking::kNoId;
using components::tracking::MapWarnings;
using components::tracking::OutputCurvePoint;
using components::tracking::OutputPoint;
using components::tracking::Scaffold;
using components::tracking::Smoothing;
using components::tracking::SurfaceMapOptions;
using components::tracking::TetPoint;
using components::tracking::Tracking;
using components::tracking::VolumeMapOptions;
using components::tracking::VolumePoint;
using components::tracking::VolumeSurfaceMesh;
using components::tracking::VolumeSurfaceStats;
using components::tracking::VolumeTracking;

std::vector<uint8_t> bytes_of(const py::bytes& history)
{
    const std::string data = history;
    return {data.begin(), data.end()};
}

CurveAnchors anchors_of(const std::string& anchors)
{
    if (anchors == "arc_length") return CurveAnchors::arc_length;
    if (anchors == "nearest") return CurveAnchors::nearest;
    throw py::value_error("anchors is 'arc_length' or 'nearest', not '" + anchors + "'");
}

Smoothing smoothing_of(const std::string& smoothing)
{
    if (smoothing == "flatten") return Smoothing::flatten;
    if (smoothing == "barycentric") return Smoothing::barycentric;
    throw py::value_error("smoothing is 'flatten' or 'barycentric', not '" + smoothing + "'");
}

SurfaceMapOptions surface_options(
    const std::string& smoothing,
    const std::string& scaffold,
    const std::string& collapse_patch,
    const std::string& anchors)
{
    SurfaceMapOptions options;
    options.smoothing = smoothing_of(smoothing);
    options.anchors = anchors_of(anchors);
    if (scaffold == "ring") {
        options.scaffold = Scaffold::ring;
    } else if (scaffold != "box") {
        throw py::value_error("scaffold is 'box' or 'ring', not '" + scaffold + "'");
    }
    if (collapse_patch == "removed_star") {
        options.collapse_patch = CollapsePatch::removed_star;
    } else if (collapse_patch != "both_stars") {
        throw py::value_error(
            "collapse_patch is 'both_stars' or 'removed_star', not '" + collapse_patch + "'");
    }
    return options;
}

/// Whether `bytes` start as a surface's or curves' history does, whatever follows.
bool is_face_history(const std::vector<uint8_t>& bytes)
{
    return bytes.size() >= 8 && std::memcmp(bytes.data(), "WMTKHIST", 8) == 0;
}

/// A history of faces of `n` corners (history::face_size) is to be mapped by the class for
/// `corners`: the other class maps the other kind.
void require_kind(const int n, const int corners)
{
    if (n == corners) return;
    throw py::value_error(
        n == 2 ? "the history is of curves (triwild's, or a curve_history_output): map it with "
                 "CurveTracking"
               : "the history is of a surface: map it with Tracking");
}

/// The bytes of a history are to be mapped by the class for `corners` faces: a volume history is
/// VolumeTracking's.
void require_kind(const std::vector<uint8_t>& bytes, const int corners)
{
    if (history::is_volume_history(bytes)) {
        throw py::value_error(
            "the history is a volume history (volume_history_output): map it with "
            "VolumeTracking, with the surface history it was recorded with");
    }
    require_kind(history::face_size(bytes), corners);
}

/// A surface history and a volume history, each where it is to be: ValueError for a history of
/// the other kind; damaged bytes throw when they are loaded, RuntimeError.
void require_volume_pair(
    const std::vector<uint8_t>& surface_history,
    const std::vector<uint8_t>& volume_history)
{
    if (history::is_volume_history(surface_history)) {
        throw py::value_error(
            "surface_history is a volume history: give the surface history (history_output) "
            "first, then the volume history (volume_history_output)");
    }
    if (history::face_size(surface_history) != 3) {
        throw py::value_error(
            "surface_history is of curves (triwild's, or a curve_history_output), not the surface "
            "a volume history follows");
    }
    if (is_face_history(volume_history)) {
        throw py::value_error(
            "volume_history is a surface's or curves' history, not a volume history "
            "(volume_history_output)");
    }
}

VolumeMapOptions
volume_options(const int64_t cache_bytes, const bool certify, const double source_accuracy)
{
    if (cache_bytes < 0) throw py::value_error("cache_bytes is not negative");
    if (!(source_accuracy > 0) || !std::isfinite(source_accuracy)) {
        throw py::value_error("source_accuracy is a positive number");
    }
    VolumeMapOptions options;
    options.cache_bytes = size_t(cache_bytes);
    options.certify = certify;
    options.source_accuracy = source_accuracy;
    return options;
}

/// What VolumeTracking's constructors' options mean, for their docstrings.
constexpr const char* kVolumeOptionsDoc =
    " cache_bytes: about how many bytes of operation maps to keep for later calls, 0 for none. "
    "certify (default True): each mapped point is mapped back and must return to the point it "
    "started as, to within source_accuracy (default 2^-50) of the diagonal of the operations' "
    "box; one that does not is mapped again more precisely, and stored with a further term "
    "(what with_lo returns), until it does -- about twice the cost of mapping. False: each "
    "point is mapped once, at the precision it is given at (its low part, if any), and not "
    "checked: stats counts no tailed or uncertified points. source_accuracy only decides how "
    "precisely points are stored, never where a point goes.";

/**
 * @brief A map, built by `build` with the GIL released: building may take long, and logs through
 * the process-wide logger a memory call swaps for its own, so it holds the lock component calls
 * hold (wmtk::detail::ComponentLoggerScope) and runs between them. A damaged history throws
 * before anything is built: RuntimeError in Python.
 */
template <typename Map, typename Build>
std::unique_ptr<Map> built(Build&& build)
{
    py::gil_scoped_release release;
    wmtk::detail::ComponentLoggerScope lock(false);
    return build();
}

uint64_t id_of(const int64_t id)
{
    return id < 0 ? kNoId : uint64_t(id);
}
int64_t id_out(const uint64_t id)
{
    return id == kNoId || id > uint64_t(std::numeric_limits<int64_t>::max()) ? -1 : int64_t(id);
}

/**
 * @brief The ids of n points: shape (n,) for `columns` 0, (n, columns) otherwise, of an integer
 * dtype, -1 for none. `naming` says why that shape, in the error for another.
 */
DataMatrix<int64_t> read_ids(py::handle value, const int columns, const std::string& naming)
{
    if (!py::isinstance<py::array>(value)) {
        throw py::type_error("ids must be a NumPy array of integers");
    }
    const auto a = py::reinterpret_borrow<py::array>(value);
    if (a.dtype().kind() != 'i' && a.dtype().kind() != 'u') {
        throw py::type_error(
            "ids must have an integer dtype, not " + std::string(py::str(a.dtype())));
    }
    const bool shaped = columns == 0 ? a.ndim() == 1 : a.ndim() == 2 && a.shape(1) == columns;
    if (!shaped) {
        throw py::value_error(
            "ids must be of shape " +
            (columns == 0 ? std::string("(n,)") : "(n, " + std::to_string(columns) + ")") + ": " +
            naming);
    }
    DataMatrix<int64_t> ids = integers(a, true);
    for (Eigen::Index i = 0; i < ids.size(); ++i) {
        if (ids.data()[i] < -1) {
            throw py::value_error(
                "ids holds " + std::to_string(ids.data()[i]) +
                ": an id is not negative, or -1 for none");
        }
    }
    return ids;
}

/// The barycentric coordinates of n points, (n, k) of a floating dtype.
DataMatrix<double> read_bary(py::handle value, const Eigen::Index n, const int k)
{
    if (!py::isinstance<py::array>(value)) {
        throw py::type_error("bary must be a NumPy array of floats");
    }
    const auto a = py::reinterpret_borrow<py::array>(value);
    if (a.dtype().kind() != 'f') {
        throw py::type_error(
            "bary must have a floating dtype, not " + std::string(py::str(a.dtype())));
    }
    if (a.ndim() != 2 || a.shape(0) != n || a.shape(1) != k) {
        throw py::value_error(
            "bary must be of shape (n, " + std::to_string(k) + "), one row per id: here (" +
            std::to_string(n) + ", " + std::to_string(k) + ")");
    }
    return matrix<double>(a);
}

/// Ids of n points as NumPy returns them: (n,) for one a point, (n, k) for k; -1 for none.
template <size_t K>
py::array ids_array(const std::vector<std::array<uint64_t, K>>& ids, const bool one)
{
    const py::ssize_t n = py::ssize_t(ids.size());
    py::array_t<int64_t> out(
        one ? std::vector<py::ssize_t>{n} : std::vector<py::ssize_t>{n, py::ssize_t(K)});
    int64_t* data = out.mutable_data();
    for (size_t i = 0; i < ids.size(); ++i) {
        if (one) {
            data[i] = id_out(ids[i][0]);
            continue;
        }
        for (size_t k = 0; k < K; ++k) data[K * i + k] = id_out(ids[i][k]);
    }
    return out;
}

/// The coordinates of mapped points, NaN for one with no image.
template <typename Point>
py::array bary_array(const std::vector<Point>& points, const std::vector<uint8_t>& found)
{
    constexpr int K = decltype(Point::bary)::RowsAtCompileTime;
    py::array_t<double> out(std::vector<py::ssize_t>{py::ssize_t(points.size()), py::ssize_t(K)});
    double* data = out.mutable_data();
    for (size_t i = 0; i < points.size(); ++i) {
        for (int k = 0; k < K; ++k) {
            data[K * i + k] =
                found[i] ? points[i].bary[k] : std::numeric_limits<double>::quiet_NaN();
        }
    }
    return out;
}

/// The low parts of the coordinates (InputPoint::lo, OutputPoint::lo, InputCurvePoint::lo,
/// OutputCurvePoint::lo, TetPoint::lo), as bary_array.
template <typename Point>
py::array lo_array(const std::vector<Point>& points, const std::vector<uint8_t>& found)
{
    constexpr py::ssize_t K = decltype(Point::lo)::RowsAtCompileTime;
    py::array_t<double> out({py::ssize_t(points.size()), K});
    auto a = out.mutable_unchecked<2>();
    for (size_t i = 0; i < points.size(); ++i) {
        for (py::ssize_t k = 0; k < K; ++k) {
            a(py::ssize_t(i), k) =
                found[i] ? points[i].lo[k] : std::numeric_limits<double>::quiet_NaN();
        }
    }
    return out;
}

py::tuple result(py::array ids, py::array bary, const bool warnings, const nlohmann::json& report)
{
    if (!warnings) return py::make_tuple(ids, bary);
    return py::make_tuple(ids, bary, pyjson::from_json(report));
}

/// Faces of a side as NumPy holds them: (m, K) Int64, -1 for an id the side does not name.
template <size_t K>
py::array faces_array(const std::vector<std::array<uint64_t, K>>& faces)
{
    return ids_array(faces, false);
}

constexpr const char* kIds =
    "ids: int64 (n,), a face (segment) per point, or (n, 3) -- (n, 2) on curves -- vertices "
    "where the side names points by the vertices of a mesh (output_by_vertices, "
    "input_by_vertices); -1 for none. bary: float64 (n, 3) -- (n, 2) on curves -- barycentric "
    "coordinates in the order of the face's corners, or of the vertices given. Returns (ids, "
    "bary) on the other side, in its naming, -1 and NaN for a point with no image; with "
    "warnings=True, (ids, bary, warnings), what this call found where the map is not a "
    "bijection. The GIL is released while mapping: several threads may map through one object.";

constexpr const char* kLo =
    " bary_lo: float64 (n, 3) or None, the low parts of bary: a point is bary + bary_lo in "
    "double-double (106 bits), as a point mapped with with_lo=True comes back. A point on a face "
    "of a tet mesh's insertion 1e-18 wide is placed there only so. with_lo=True: returns (ids, "
    "bary, bary_lo) -- (ids, bary, bary_lo, warnings) with warnings=True -- bary_lo zero where "
    "the doubles of bary are the point.";

/// Surface points either way: `forward` from the input to the output, else back. A side names
/// its points by faces, or by three vertices of a tet mesh (input_by_vertices,
/// output_by_vertices); InputPoint and OutputPoint hold both.
template <bool forward>
py::tuple surface_points(
    const Tracking& t,
    py::handle ids,
    py::handle bary,
    const bool warnings,
    py::object bary_lo,
    const bool with_lo)
{
    using From = std::conditional_t<forward, InputPoint, OutputPoint>;
    using To = std::conditional_t<forward, OutputPoint, InputPoint>;
    const bool by_vertices = forward ? t.input_by_vertices() : t.output_by_vertices();
    const char* naming =
        forward ? (by_vertices ? "this history names input points by three vertices of the mesh "
                                 "it starts from (input_by_vertices)"
                               : "this history names input points by triangles of its input files")
                : (by_vertices ? "this history names output points by three vertices of the "
                                 "output tet mesh (output_by_vertices)"
                               : "this history names output points by triangles of its output");
    const DataMatrix<int64_t> I = read_ids(ids, by_vertices ? 3 : 0, naming);
    const DataMatrix<double> B = read_bary(bary, I.rows(), 3);
    const bool given_lo = !bary_lo.is_none();
    const DataMatrix<double> L = given_lo ? read_bary(bary_lo, I.rows(), 3) : DataMatrix<double>();
    std::vector<From> pts(size_t(I.rows()));
    for (Eigen::Index i = 0; i < I.rows(); ++i) {
        if (by_vertices) {
            for (int k = 0; k < 3; ++k) pts[i].vertices[k] = id_of(I(i, k));
        } else {
            pts[i].face = id_of(I(i, 0));
        }
        pts[i].bary = B.row(i).transpose();
        if (given_lo) pts[i].lo = L.row(i).transpose();
    }
    std::vector<To> out;
    MapWarnings w;
    {
        py::gil_scoped_release release;
        if constexpr (forward) {
            out = t.to_output(pts, &w);
        } else {
            out = t.to_input(pts, &w);
        }
    }
    const bool out_vertices = forward ? t.output_by_vertices() : t.input_by_vertices();
    std::vector<std::array<uint64_t, 3>> named(out.size());
    std::vector<uint8_t> found(out.size());
    for (size_t i = 0; i < out.size(); ++i) {
        named[i] = out_vertices ? out[i].vertices : std::array<uint64_t, 3>{{out[i].face}};
        found[i] = named[i][0] != kNoId;
        if (!found[i]) named[i] = {{kNoId, kNoId, kNoId}};
    }
    if (with_lo) {
        if (!warnings) {
            return py::make_tuple(
                ids_array(named, !out_vertices),
                bary_array(out, found),
                lo_array(out, found));
        }
        return py::make_tuple(
            ids_array(named, !out_vertices),
            bary_array(out, found),
            lo_array(out, found),
            pyjson::from_json(components::tracking::warnings_report(w)));
    }
    return result(
        ids_array(named, !out_vertices),
        bary_array(out, found),
        warnings,
        components::tracking::warnings_report(w));
}

py::tuple curve_to_output(
    const CurveTracking& t,
    py::handle ids,
    py::handle bary,
    const bool warnings,
    py::object bary_lo,
    const bool with_lo)
{
    const DataMatrix<int64_t> I =
        read_ids(ids, 0, "input points are named by segments of the input curve files");
    const DataMatrix<double> B = read_bary(bary, I.rows(), 2);
    const bool given_lo = !bary_lo.is_none();
    const DataMatrix<double> L = given_lo ? read_bary(bary_lo, I.rows(), 2) : DataMatrix<double>();
    std::vector<InputCurvePoint> pts(size_t(I.rows()));
    for (Eigen::Index i = 0; i < I.rows(); ++i) {
        pts[i].segment = id_of(I(i, 0));
        pts[i].bary = B.row(i).transpose();
        if (given_lo) pts[i].lo = L.row(i).transpose();
    }
    std::vector<OutputCurvePoint> out;
    CurveMapWarnings w;
    {
        py::gil_scoped_release release;
        out = t.to_output(pts, &w);
    }
    const bool out_vertices = t.output_by_vertices();
    std::vector<std::array<uint64_t, 2>> named(out.size());
    std::vector<uint8_t> found(out.size());
    for (size_t i = 0; i < out.size(); ++i) {
        named[i] = out_vertices ? out[i].vertices : std::array<uint64_t, 2>{{out[i].segment}};
        found[i] = named[i][0] != kNoId;
        if (!found[i]) named[i] = {{kNoId, kNoId}};
    }
    if (with_lo) {
        if (!warnings) {
            return py::make_tuple(
                ids_array(named, !out_vertices),
                bary_array(out, found),
                lo_array(out, found));
        }
        return py::make_tuple(
            ids_array(named, !out_vertices),
            bary_array(out, found),
            lo_array(out, found),
            pyjson::from_json(components::tracking::warnings_report(w)));
    }
    return result(
        ids_array(named, !out_vertices),
        bary_array(out, found),
        warnings,
        components::tracking::warnings_report(w));
}

py::tuple curve_to_input(
    const CurveTracking& t,
    py::handle ids,
    py::handle bary,
    const bool warnings,
    py::object bary_lo,
    const bool with_lo)
{
    const bool by_vertices = t.output_by_vertices();
    const DataMatrix<int64_t> I = read_ids(
        ids,
        by_vertices ? 2 : 0,
        by_vertices ? "this history names output points by two vertices of the output mesh "
                      "(output_by_vertices)"
                    : "this history names output points by segments of its output");
    const DataMatrix<double> B = read_bary(bary, I.rows(), 2);
    const bool given_lo = !bary_lo.is_none();
    const DataMatrix<double> L = given_lo ? read_bary(bary_lo, I.rows(), 2) : DataMatrix<double>();
    std::vector<OutputCurvePoint> pts(size_t(I.rows()));
    for (Eigen::Index i = 0; i < I.rows(); ++i) {
        if (by_vertices) {
            for (int k = 0; k < 2; ++k) pts[i].vertices[k] = id_of(I(i, k));
        } else {
            pts[i].segment = id_of(I(i, 0));
        }
        pts[i].bary = B.row(i).transpose();
        if (given_lo) pts[i].lo = L.row(i).transpose();
    }
    std::vector<InputCurvePoint> out;
    CurveMapWarnings w;
    {
        py::gil_scoped_release release;
        out = t.to_input(pts, &w);
    }
    std::vector<std::array<uint64_t, 1>> named(out.size());
    std::vector<uint8_t> found(out.size());
    for (size_t i = 0; i < out.size(); ++i) {
        named[i] = {{out[i].segment}};
        found[i] = out[i].segment != kNoId;
    }
    if (with_lo) {
        if (!warnings) {
            return py::make_tuple(
                ids_array(named, true),
                bary_array(out, found),
                lo_array(out, found));
        }
        return py::make_tuple(
            ids_array(named, true),
            bary_array(out, found),
            lo_array(out, found),
            pyjson::from_json(components::tracking::warnings_report(w)));
    }
    return result(
        ids_array(named, true),
        bary_array(out, found),
        warnings,
        components::tracking::warnings_report(w));
}

/// Tet points either way: tets int64 (n,), -1 for none, and bary float64 (n, 4).
py::tuple volume_tets(
    const VolumeTracking& t,
    py::handle tets,
    py::handle bary,
    const bool forward,
    py::object bary_lo,
    const bool with_lo)
{
    const DataMatrix<int64_t> I = read_ids(tets, 0, "a tet per point");
    const DataMatrix<double> B = read_bary(bary, I.rows(), 4);
    const bool given_lo = !bary_lo.is_none();
    const DataMatrix<double> L = given_lo ? read_bary(bary_lo, I.rows(), 4) : DataMatrix<double>();
    if (!t.has_meshes()) {
        throw py::value_error(
            "this VolumeTracking was built without the meshes, which tets are of: build it with "
            "them, or map positions (map_positions)");
    }
    std::vector<TetPoint> pts(size_t(I.rows()));
    for (Eigen::Index i = 0; i < I.rows(); ++i) {
        pts[i].tet = id_of(I(i, 0));
        pts[i].bary = B.row(i).transpose();
        if (given_lo) pts[i].lo = L.row(i).transpose();
    }
    std::vector<TetPoint> out;
    {
        py::gil_scoped_release release;
        out = forward ? t.to_output(pts) : t.to_input(pts);
    }
    std::vector<std::array<uint64_t, 1>> named(out.size());
    std::vector<uint8_t> found(out.size());
    for (size_t i = 0; i < out.size(); ++i) {
        named[i] = {{out[i].tet}};
        found[i] = out[i].tet != kNoId;
    }
    if (with_lo) {
        return py::make_tuple(ids_array(named, true), bary_array(out, found), lo_array(out, found));
    }
    return py::make_tuple(ids_array(named, true), bary_array(out, found));
}

/// Positions either way: xyz float64 (n, 3), and optionally each one's region, int64 (n,).
py::tuple volume_positions(
    const VolumeTracking& t,
    py::handle xyz,
    const std::string& direction,
    py::handle regions,
    py::object xyz_lo,
    const bool with_lo)
{
    if (direction != "to_output" && direction != "to_input") {
        throw py::value_error("direction is 'to_output' or 'to_input', not '" + direction + "'");
    }
    if (!py::isinstance<py::array>(xyz)) {
        throw py::type_error("xyz must be a NumPy array of floats");
    }
    const auto a = py::reinterpret_borrow<py::array>(xyz);
    if (a.dtype().kind() != 'f') {
        throw py::type_error(
            "xyz must have a floating dtype, not " + std::string(py::str(a.dtype())));
    }
    if (a.ndim() != 2 || a.shape(1) != 3) {
        throw py::value_error("xyz must be of shape (n, 3), a position per row");
    }
    const DataMatrix<double> X = matrix<double>(a);
    std::vector<Eigen::Vector3d> positions(size_t(X.rows()));
    for (Eigen::Index i = 0; i < X.rows(); ++i) positions[i] = X.row(i).transpose();
    std::vector<Eigen::Vector3d> positions_lo;
    if (!xyz_lo.is_none()) {
        const DataMatrix<double> L = read_bary(xyz_lo, X.rows(), 3);
        if (!L.allFinite()) {
            throw py::value_error("xyz_lo must contain only finite numbers");
        }
        positions_lo.resize(size_t(X.rows()));
        for (Eigen::Index i = 0; i < X.rows(); ++i) positions_lo[i] = L.row(i).transpose();
    }
    std::vector<uint32_t> given;
    if (!regions.is_none()) {
        const DataMatrix<int64_t> R =
            read_ids(regions, 0, "a region per position, as map_positions returns them");
        if (R.rows() != X.rows()) {
            throw py::value_error(
                "regions must be of shape (n,), one per position: here (" +
                std::to_string(X.rows()) + ",)");
        }
        const size_t n_regions = t.map().history().regions.size();
        for (Eigen::Index i = 0; i < R.rows(); ++i) {
            if (R(i, 0) >= int64_t(n_regions)) {
                throw py::value_error(
                    "regions holds " + std::to_string(R(i, 0)) + ": the history has " +
                    std::to_string(n_regions) + " regions");
            }
            given.push_back(R(i, 0) < 0 ? VolumePoint::kAnyRegion : uint32_t(R(i, 0)));
        }
    }
    std::vector<VolumePoint> out;
    {
        py::gil_scoped_release release;
        out = t.map_positions(positions, direction == "to_output", given, positions_lo);
    }
    py::array_t<double> moved(std::vector<py::ssize_t>{py::ssize_t(out.size()), 3});
    py::array_t<int64_t> region(std::vector<py::ssize_t>{py::ssize_t(out.size())});
    double* m = moved.mutable_data();
    int64_t* r = region.mutable_data();
    for (size_t i = 0; i < out.size(); ++i) {
        for (int k = 0; k < 3; ++k) m[3 * i + k] = out[i].position[k];
        r[i] = out[i].region == VolumePoint::kAnyRegion ? -1 : int64_t(out[i].region);
    }
    if (with_lo) {
        py::array_t<double> moved_lo(std::vector<py::ssize_t>{py::ssize_t(out.size()), 3});
        double* ml = moved_lo.mutable_data();
        for (size_t i = 0; i < out.size(); ++i) {
            for (int k = 0; k < 3; ++k) ml[3 * i + k] = out[i].lo[k];
        }
        return py::make_tuple(moved, region, moved_lo);
    }
    return py::make_tuple(moved, region);
}

/// A rational as Python's fractions.Fraction, and one from anything Fraction takes (a Fraction,
/// an int, a float, a string "p/q"), exactly.
py::object to_fraction(const wmtk::Rational& r)
{
    std::vector<char> buf(
        mpz_sizeinbase(mpq_numref(r.value), 10) + mpz_sizeinbase(mpq_denref(r.value), 10) + 3);
    mpq_get_str(buf.data(), 10, r.value);
    return py::module_::import("fractions").attr("Fraction")(py::str(buf.data()));
}

wmtk::Rational from_fraction(py::handle x)
{
    const std::string s =
        py::str(py::module_::import("fractions").attr("Fraction")(x)).cast<std::string>();
    wmtk::Rational r;
    if (mpq_set_str(r.value, s.c_str(), 10) != 0) {
        throw py::value_error("V_exact: not a rational number: " + s);
    }
    mpq_canonicalize(r.value);
    return r;
}

/// Surfaces through the volume, either way: V float64 (n, 3), F int64 (m, 3), optional sheets
/// int64 (m,), optional regions int64 (m,) (-1 for any), optional V_tail float64 (n, 3) or
/// (n, k, 3), optional V_exact {vertex: (x, y, z)} of rationals (VolumePoint::exact). Returns
/// (V, F, sheets, regions), appending V_tail (n_out, max_terms, 3) when with_tail=True, the
/// vertices written exactly {vertex: (Fraction, Fraction, Fraction)} when with_exact=True, and
/// a stats dict when stats=True.
py::tuple volume_surfaces(
    const VolumeTracking& t,
    py::handle vertices,
    py::handle triangles,
    const bool forward,
    py::handle sheets,
    py::handle regions,
    py::handle v_tail,
    const bool with_tail,
    const bool with_stats,
    const bool strict,
    const int num_threads,
    py::handle v_exact,
    const bool with_exact)
{
    if (num_threads < 0) {
        throw py::value_error(
            "num_threads must not be negative: here " + std::to_string(num_threads));
    }
    if (!py::isinstance<py::array>(vertices)) {
        throw py::type_error("V must be a NumPy array of floats");
    }
    const auto va = py::reinterpret_borrow<py::array>(vertices);
    if (va.dtype().kind() != 'f') {
        throw py::type_error(
            "V must have a floating dtype, not " + std::string(py::str(va.dtype())));
    }
    if (va.ndim() != 2 || va.shape(1) != 3) {
        throw py::value_error("V must be of shape (n, 3), a vertex position per row");
    }
    const DataMatrix<double> V = matrix<double>(va);
    if (!V.allFinite()) {
        throw py::value_error("V must contain only finite numbers");
    }

    if (!py::isinstance<py::array>(triangles)) {
        throw py::type_error("F must be a NumPy array of integers");
    }
    const auto fa = py::reinterpret_borrow<py::array>(triangles);
    if (fa.dtype().kind() != 'i' && fa.dtype().kind() != 'u') {
        throw py::type_error(
            "F must have an integer dtype, not " + std::string(py::str(fa.dtype())));
    }
    if (fa.ndim() != 2 || fa.shape(1) != 3) {
        throw py::value_error("F must be of shape (m, 3), three vertex indices per triangle");
    }
    const DataMatrix<int64_t> F = integers(fa, true);

    const Eigen::Index nv = V.rows();
    const Eigen::Index nf = F.rows();
    if (nv > int64_t(std::numeric_limits<uint32_t>::max())) {
        throw py::value_error("V has too many vertices");
    }

    VolumeSurfaceMesh in;
    in.vertices.resize(size_t(nv));
    for (Eigen::Index i = 0; i < nv; ++i) {
        in.vertices[size_t(i)].position = V.row(i).transpose();
    }

    if (!v_tail.is_none()) {
        if (!py::isinstance<py::array>(v_tail)) {
            throw py::type_error("V_tail must be a NumPy array of floats");
        }
        const auto ta = py::reinterpret_borrow<py::array>(v_tail);
        if (ta.dtype().kind() != 'f') {
            throw py::type_error(
                "V_tail must have a floating dtype, not " + std::string(py::str(ta.dtype())));
        }
        const auto tc = py::array_t<double, py::array::c_style | py::array::forcecast>::ensure(ta);
        if (tc.ndim() == 2 && tc.shape(0) == nv && tc.shape(1) == 3) {
            auto r = tc.unchecked<2>();
            for (Eigen::Index i = 0; i < nv; ++i) {
                const Eigen::Vector3d term(r(i, 0), r(i, 1), r(i, 2));
                if (!term.allFinite()) {
                    throw py::value_error("V_tail must contain only finite numbers");
                }
                if ((term.array() != 0.0).any()) {
                    in.vertices[size_t(i)].tail.push_back(term);
                }
            }
        } else if (tc.ndim() == 3 && tc.shape(0) == nv && tc.shape(2) == 3) {
            const py::ssize_t nt = tc.shape(1);
            auto r = tc.unchecked<3>();
            for (Eigen::Index i = 0; i < nv; ++i) {
                py::ssize_t last_nz = -1;
                for (py::ssize_t k = 0; k < nt; ++k) {
                    const double x = r(i, k, 0), y = r(i, k, 1), z = r(i, k, 2);
                    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                        throw py::value_error("V_tail must contain only finite numbers");
                    }
                    if (x != 0.0 || y != 0.0 || z != 0.0) {
                        last_nz = k;
                    }
                }
                if (last_nz >= 0) {
                    auto& tl = in.vertices[size_t(i)].tail;
                    tl.reserve(size_t(last_nz + 1));
                    for (py::ssize_t k = 0; k <= last_nz; ++k) {
                        tl.emplace_back(r(i, k, 0), r(i, k, 1), r(i, k, 2));
                    }
                }
            }
        } else {
            throw py::value_error(
                "V_tail must be of shape (n, 3) or (n, k, 3), one entry per vertex: here n = " +
                std::to_string(nv));
        }
    }

    if (!v_exact.is_none()) {
        if (!py::isinstance<py::dict>(v_exact)) {
            throw py::type_error("V_exact must be a dict {vertex index: (x, y, z)} of rationals");
        }
        for (const auto& [key, value] : py::reinterpret_borrow<py::dict>(v_exact)) {
            const int64_t i = key.cast<int64_t>();
            if (i < 0 || i >= nv) {
                throw py::value_error(
                    "V_exact holds vertex index " + std::to_string(i) + " out of range [0, " +
                    std::to_string(nv) + ")");
            }
            const auto xyz = py::reinterpret_borrow<py::sequence>(value);
            if (xyz.size() != 3) {
                throw py::value_error("V_exact: a vertex's exact point is (x, y, z)");
            }
            in.vertices[size_t(i)].exact =
                std::make_shared<const wmtk::history::ExactPoint>(wmtk::history::ExactPoint{
                    {from_fraction(xyz[0]), from_fraction(xyz[1]), from_fraction(xyz[2])}});
        }
    }

    DataMatrix<int64_t> S;
    if (!sheets.is_none()) {
        S = read_ids(sheets, 0, "a sheet id per triangle");
        if (S.rows() != nf) {
            throw py::value_error(
                "sheets must be of shape (m,), one per triangle: here (" + std::to_string(nf) +
                ",)");
        }
        for (Eigen::Index i = 0; i < nf; ++i) {
            if (S(i, 0) < 0 || S(i, 0) > int64_t(std::numeric_limits<uint32_t>::max())) {
                throw py::value_error(
                    "sheets holds " + std::to_string(S(i, 0)) + ": a sheet id is not negative");
            }
        }
    }

    DataMatrix<int64_t> R;
    if (!regions.is_none()) {
        R = read_ids(regions, 0, "a region per triangle, -1 for any");
        if (R.rows() != nf) {
            throw py::value_error(
                "regions must be of shape (m,), one per triangle: here (" + std::to_string(nf) +
                ",)");
        }
        const size_t n_regions = t.map().history().regions.size();
        for (Eigen::Index i = 0; i < nf; ++i) {
            if (R(i, 0) >= int64_t(n_regions)) {
                throw py::value_error(
                    "regions holds " + std::to_string(R(i, 0)) + ": the history has " +
                    std::to_string(n_regions) + " regions");
            }
        }
    }

    in.triangles.resize(size_t(nf));
    for (Eigen::Index i = 0; i < nf; ++i) {
        auto& tri = in.triangles[size_t(i)];
        for (int k = 0; k < 3; ++k) {
            const int64_t vid = F(i, k);
            if (vid < 0 || vid >= nv) {
                throw py::value_error(
                    "F holds vertex index " + std::to_string(vid) + " out of range [0, " +
                    std::to_string(nv) + ")");
            }
            tri.v[size_t(k)] = uint32_t(vid);
        }
        tri.sheet = sheets.is_none() ? uint32_t(0) : uint32_t(S(i, 0));
        tri.region =
            (regions.is_none() || R(i, 0) < 0) ? VolumePoint::kAnyRegion : uint32_t(R(i, 0));
    }

    VolumeSurfaceMesh out;
    VolumeSurfaceStats st;
    {
        py::gil_scoped_release release;
        out = forward ? t.surfaces_to_output(in, &st, strict, num_threads)
                      : t.surfaces_to_input(in, &st, strict, num_threads);
    }

    const py::ssize_t n_out = py::ssize_t(out.vertices.size());
    const py::ssize_t m_out = py::ssize_t(out.triangles.size());
    py::array_t<double> V_out(std::vector<py::ssize_t>{n_out, 3});
    py::array_t<int64_t> F_out(std::vector<py::ssize_t>{m_out, 3});
    py::array_t<int64_t> sheets_out(std::vector<py::ssize_t>{m_out});
    py::array_t<int64_t> regions_out(std::vector<py::ssize_t>{m_out});

    double* vp = V_out.mutable_data();
    size_t max_terms = 0;
    for (size_t i = 0; i < out.vertices.size(); ++i) {
        for (int k = 0; k < 3; ++k) vp[3 * i + k] = out.vertices[i].position[k];
        max_terms = std::max(max_terms, out.vertices[i].tail.size());
    }
    int64_t* fp = F_out.mutable_data();
    int64_t* sp = sheets_out.mutable_data();
    int64_t* rp = regions_out.mutable_data();
    for (size_t i = 0; i < out.triangles.size(); ++i) {
        const auto& tri = out.triangles[i];
        for (int k = 0; k < 3; ++k) fp[3 * i + k] = int64_t(tri.v[size_t(k)]);
        sp[i] = int64_t(tri.sheet);
        rp[i] = tri.region == VolumePoint::kAnyRegion ? -1 : int64_t(tri.region);
    }

    auto make_stats = [&]() {
        const nlohmann::json report = {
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
            {"seconds", st.seconds}};
        return pyjson::from_json(report);
    };

    py::list result;
    result.append(V_out);
    result.append(F_out);
    result.append(sheets_out);
    result.append(regions_out);
    if (with_tail) {
        py::array_t<double> tail_out(std::vector<py::ssize_t>{n_out, py::ssize_t(max_terms), 3});
        double* tp = tail_out.mutable_data();
        std::memset(tp, 0, size_t(n_out) * max_terms * 3 * sizeof(double));
        for (size_t i = 0; i < out.vertices.size(); ++i) {
            const auto& tl = out.vertices[i].tail;
            for (size_t k = 0; k < tl.size(); ++k) {
                for (int d = 0; d < 3; ++d) {
                    tp[(i * max_terms + k) * 3 + size_t(d)] = tl[k][d];
                }
            }
        }
        result.append(tail_out);
    }
    if (with_exact) {
        py::dict exact_out;
        for (size_t i = 0; i < out.vertices.size(); ++i) {
            const auto& x = out.vertices[i].exact;
            if (!x) continue;
            exact_out[py::int_(i)] =
                py::make_tuple(to_fraction((*x)[0]), to_fraction((*x)[1]), to_fraction((*x)[2]));
        }
        result.append(exact_out);
    }
    if (with_stats) result.append(make_stats());
    return py::tuple(result);
}

} // namespace

void bind_tracking(py::module_& module)
{
    py::class_<Tracking>(
        module,
        "Tracking",
        "The map between a surface application's input and its output, both ways, built from the "
        "history it recorded (its history_output): the bytes a memory call returns as "
        "report['history'], or Tracking.load(path) of the file the file route writes. Points on "
        "the input are named by triangles of the input files, or, for a history that starts at a "
        "tet mesh (input_by_vertices), by three of its vertices; points on the output by "
        "triangles of a surface output, or by three vertices of a tet output "
        "(output_by_vertices). Mapping never changes the object.")
        .def(
            py::init([](const py::bytes& history,
                        const std::string& smoothing,
                        const std::string& scaffold,
                        const std::string& collapse_patch,
                        const std::string& anchors) {
                const std::vector<uint8_t> bytes = bytes_of(history);
                const SurfaceMapOptions options =
                    surface_options(smoothing, scaffold, collapse_patch, anchors);
                require_kind(bytes, 3);
                return built<Tracking>([&] {
                    return std::make_unique<Tracking>(
                        history::SurfaceHistory::from_bytes(bytes),
                        options);
                });
            }),
            "history"_a,
            "smoothing"_a = "flatten",
            "scaffold"_a = "box",
            "collapse_patch"_a = "both_stars",
            "anchors"_a = "arc_length",
            "Build the map from the bytes of a surface history. smoothing ('flatten' or "
            "'barycentric'), scaffold ('box' or 'ring'), collapse_patch ('both_stars' or "
            "'removed_star') and anchors ('arc_length' or 'nearest') as the tracking component's "
            "options. anchors='nearest' is for sheets that lie on each other within the envelope: "
            "a point goes to the nearest place where an operation moves a curve of the surface, "
            "merges two sheets or folds one over, instead of far along the sheet or nowhere; the "
            "map is not one to one there.")
        .def_static(
            "load",
            [](const std::filesystem::path& path,
               const std::string& smoothing,
               const std::string& scaffold,
               const std::string& collapse_patch,
               const std::string& anchors) {
                const SurfaceMapOptions options =
                    surface_options(smoothing, scaffold, collapse_patch, anchors);
                require_kind(history::read_history(path), 3);
                return built<Tracking>([&] {
                    return std::make_unique<Tracking>(
                        history::SurfaceHistory::load(path.string()),
                        options);
                });
            },
            "path"_a,
            "smoothing"_a = "flatten",
            "scaffold"_a = "box",
            "collapse_patch"_a = "both_stars",
            "anchors"_a = "arc_length",
            "Build the map from a history file, as from its bytes (wm.read_history).")
        .def(
            "to_output",
            &surface_points<true>,
            "ids"_a,
            "bary"_a,
            "warnings"_a = false,
            "bary_lo"_a = py::none(),
            "with_lo"_a = false,
            (std::string("Points on the input, to the output. ") + kIds + kLo).c_str())
        .def(
            "to_input",
            &surface_points<false>,
            "ids"_a,
            "bary"_a,
            "warnings"_a = false,
            "bary_lo"_a = py::none(),
            "with_lo"_a = false,
            (std::string(
                 "Points on the output, to the input: the inverse map. Vertices may be "
                 "given in any order, the coordinates following them. ") +
             kIds + kLo)
                .c_str())
        .def_property_readonly(
            "output_by_vertices",
            &Tracking::output_by_vertices,
            "Whether output points are named by three vertices of a tet mesh, not by triangles.")
        .def_property_readonly(
            "input_by_vertices",
            &Tracking::input_by_vertices,
            "Whether input points are named by three vertices of the tet mesh the history starts "
            "from, not by triangles of input files.")
        .def_property_readonly(
            "input_faces",
            [](const Tracking& t) { return faces_array(t.input_faces()); },
            "int64 (m, 3): the triangles of the input files, in order, as the history holds them.")
        .def_property_readonly(
            "input_triangles",
            [](const Tracking& t) { return faces_array(t.input_triangles()); },
            "int64 (m, 3): the input's tracked faces, in the ids input points use.")
        .def_property_readonly(
            "output_triangles",
            [](const Tracking& t) { return faces_array(t.output_triangles()); },
            "int64 (k, 3): the output's tracked faces, in the ids output points use.")
        .def_property_readonly(
            "build_warnings",
            [](const Tracking& t) {
                return pyjson::from_json(
                    components::tracking::warnings_report(t.map().build_warnings()));
            },
            "What building the map found where it is not a bijection, by kind.");

    py::class_<CurveTracking>(
        module,
        "CurveTracking",
        "The map between a curve application's input curves and its output's (triwild, and "
        "tetwild's and simwild's feature curves), both ways, built from the history it recorded: "
        "the bytes of report['history'] (tetwild's and simwild's report['curve_history']), or "
        "CurveTracking.load(path). Points on the input are named by segments of the input curve "
        "files -- the segments of all of them, in order, a polyline's consecutive vertex pairs "
        "-- and points on the output by the two vertices of a tracked edge of the output mesh "
        "(output_by_vertices). Mapping never changes the object.")
        .def(
            py::init([](const py::bytes& history,
                        const std::string& smoothing,
                        const std::string& anchors) {
                const std::vector<uint8_t> bytes = bytes_of(history);
                CurveMapOptions options;
                options.smoothing = smoothing_of(smoothing);
                options.anchors = anchors_of(anchors);
                require_kind(bytes, 2);
                return built<CurveTracking>([&] {
                    return std::make_unique<CurveTracking>(
                        history::CurveHistory::from_bytes(bytes),
                        options);
                });
            }),
            "history"_a,
            "smoothing"_a = "flatten",
            "anchors"_a = "arc_length",
            "Build the map from the bytes of a curve history. smoothing: 'flatten' or "
            "'barycentric'. anchors: 'arc_length' or 'nearest', how the map follows an operation "
            "that moves a junction, an end or a feature point, welds two places on the curves, or "
            "folds a chain back on itself: nearest is for input curves that lie on each other "
            "within the envelope (strokes drawn twice), which arc length maps far along the "
            "curve; the map is not one to one there.")
        .def_static(
            "load",
            [](const std::filesystem::path& path,
               const std::string& smoothing,
               const std::string& anchors) {
                CurveMapOptions options;
                options.smoothing = smoothing_of(smoothing);
                options.anchors = anchors_of(anchors);
                require_kind(history::read_history(path), 2);
                return built<CurveTracking>([&] {
                    return std::make_unique<CurveTracking>(
                        history::CurveHistory::load(path.string()),
                        options);
                });
            },
            "path"_a,
            "smoothing"_a = "flatten",
            "anchors"_a = "arc_length",
            "Build the map from a curve history file, as from its bytes.")
        .def(
            "to_output",
            &curve_to_output,
            "ids"_a,
            "bary"_a,
            "warnings"_a = false,
            "bary_lo"_a = py::none(),
            "with_lo"_a = false,
            (std::string("Points on the input curves, to the output. ") + kIds +
             " bary_lo: float64 (n, 2) or None, the low parts of bary in double-double. "
             "with_lo=True: returns (ids, bary, bary_lo), or with warnings appended.")
                .c_str())
        .def(
            "to_input",
            &curve_to_input,
            "ids"_a,
            "bary"_a,
            "warnings"_a = false,
            "bary_lo"_a = py::none(),
            "with_lo"_a = false,
            (std::string(
                 "Points on the output curves, to the input: the inverse map. The two "
                 "vertices may be given in either order, the coordinates following "
                 "them. ") +
             kIds +
             " bary_lo: float64 (n, 2) or None, the low parts of bary in double-double. "
             "with_lo=True: returns (ids, bary, bary_lo), or with warnings appended.")
                .c_str())
        .def_property_readonly(
            "output_by_vertices",
            &CurveTracking::output_by_vertices,
            "Whether output points are named by two vertices of a mesh, not by segments.")
        .def_property_readonly(
            "input_segments",
            [](const CurveTracking& t) { return faces_array(t.input_segments()); },
            "int64 (m, 2): the segments of the input curve files, in order.")
        .def_property_readonly(
            "output_segments",
            [](const CurveTracking& t) { return faces_array(t.output_segments()); },
            "int64 (k, 2): the output's tracked edges, in the ids output points use.")
        .def(
            "feature_points",
            [](const CurveTracking& t) {
                std::vector<std::array<uint64_t, 2>> pairs;
                for (const auto& f : t.feature_points()) {
                    pairs.push_back({{f.input_vertex, f.output_vertex}});
                }
                return faces_array(pairs);
            },
            "int64 (p, 2): the input's feature points -- curve ends, junctions, input points -- "
            "each a vertex of the input files (the curve files', in order, then the point "
            "files') and the output vertex it ended at, -1 for none.")
        .def_property_readonly(
            "build_warnings",
            [](const CurveTracking& t) {
                return pyjson::from_json(
                    components::tracking::warnings_report(t.map().build_warnings()));
            },
            "What building the map found where it is not a bijection, by kind.");

    py::class_<VolumeTracking>(
        module,
        "VolumeTracking",
        "The map of a tet mesh's volume, region by region, between the mesh its volume history "
        "starts from and the one it ends at (tetwild or simwild with volume_history_output), "
        "both ways: built from the surface history and the volume history the application "
        "recorded -- the bytes a memory call returns as report['history'] and "
        "report['volume_history'], or VolumeTracking.load() of the files -- and the two meshes, "
        "which name points by their tets: the mesh the histories start from (history_input) and "
        "the one they end at (simwild's mesh, tetwild's history_output, the mesh before its "
        "filter). A point keeps its region, the tets with the same tags. Without the meshes it "
        "maps positions only (map_positions). Mapping releases the GIL and changes only the "
        "operation maps it keeps (cache_bytes), under a lock: threads may share one object.")
        .def(
            py::init([](const py::bytes& surface_history,
                        const py::bytes& volume_history,
                        py::handle input_mesh,
                        py::handle output_mesh,
                        const int64_t cache_bytes,
                        const bool certify,
                        const double source_accuracy) {
                const std::vector<uint8_t> surface = bytes_of(surface_history);
                const std::vector<uint8_t> volume = bytes_of(volume_history);
                require_volume_pair(surface, volume);
                const VolumeMapOptions options =
                    volume_options(cache_bytes, certify, source_accuracy);
                const MeshData in = mesh_data(dictionary(input_mesh, "input_mesh"));
                const MeshData out = mesh_data(dictionary(output_mesh, "output_mesh"));
                return built<VolumeTracking>([&] {
                    return std::make_unique<VolumeTracking>(
                        history::SurfaceHistory::from_bytes(surface),
                        history::VolumeHistory::from_bytes(volume),
                        in,
                        out,
                        options);
                });
            }),
            "surface_history"_a,
            "volume_history"_a,
            "input_mesh"_a,
            "output_mesh"_a,
            "cache_bytes"_a = int64_t(VolumeMapOptions().cache_bytes),
            "certify"_a = VolumeMapOptions().certify,
            "source_accuracy"_a = VolumeMapOptions().source_accuracy,
            (std::string(
                 "Build the map from the bytes of both histories and the two meshes, as "
                 "wm.read_mesh and the memory calls return them.") +
             kVolumeOptionsDoc)
                .c_str())
        .def(
            py::init([](const py::bytes& surface_history,
                        const py::bytes& volume_history,
                        const int64_t cache_bytes,
                        const bool certify,
                        const double source_accuracy) {
                const std::vector<uint8_t> surface = bytes_of(surface_history);
                const std::vector<uint8_t> volume = bytes_of(volume_history);
                require_volume_pair(surface, volume);
                const VolumeMapOptions options =
                    volume_options(cache_bytes, certify, source_accuracy);
                return built<VolumeTracking>([&] {
                    return std::make_unique<VolumeTracking>(
                        history::SurfaceHistory::from_bytes(surface),
                        history::VolumeHistory::from_bytes(volume),
                        options);
                });
            }),
            "surface_history"_a,
            "volume_history"_a,
            "cache_bytes"_a = int64_t(VolumeMapOptions().cache_bytes),
            "certify"_a = VolumeMapOptions().certify,
            "source_accuracy"_a = VolumeMapOptions().source_accuracy,
            (std::string(
                 "Build the map from the bytes of both histories alone, without the "
                 "meshes: it maps positions (map_positions) and surfaces "
                 "(surfaces_to_output, surfaces_to_input) only.") +
             kVolumeOptionsDoc)
                .c_str())
        .def_static(
            "load",
            [](const std::filesystem::path& surface_history,
               const std::filesystem::path& volume_history,
               const std::filesystem::path& input_mesh,
               const std::filesystem::path& output_mesh,
               const int64_t cache_bytes,
               const bool certify,
               const double source_accuracy) {
                const VolumeMapOptions options =
                    volume_options(cache_bytes, certify, source_accuracy);
                require_volume_pair(
                    history::read_history(surface_history),
                    history::read_history(volume_history));
                return built<VolumeTracking>([&] {
                    return std::make_unique<VolumeTracking>(VolumeTracking::load(
                        surface_history.string(),
                        volume_history.string(),
                        input_mesh.string(),
                        output_mesh.string(),
                        options));
                });
            },
            "surface_history"_a,
            "volume_history"_a,
            "input_mesh"_a,
            "output_mesh"_a,
            "cache_bytes"_a = int64_t(VolumeMapOptions().cache_bytes),
            "certify"_a = VolumeMapOptions().certify,
            "source_accuracy"_a = VolumeMapOptions().source_accuracy,
            (std::string(
                 "Build the map from the files the file route writes: the two histories "
                 "and the two meshes (<output>_history_input.msh, and simwild's "
                 "<output>.msh or tetwild's <output>_history_output.msh).") +
             kVolumeOptionsDoc)
                .c_str())
        .def(
            "to_output",
            [](const VolumeTracking& t,
               py::handle tets,
               py::handle bary,
               py::object bary_lo,
               const bool with_lo) {
                return volume_tets(t, tets, bary, true, std::move(bary_lo), with_lo);
            },
            "tets"_a,
            "bary"_a,
            "bary_lo"_a = py::none(),
            "with_lo"_a = false,
            "Points of the input mesh to the output mesh. tets: int64 (n,), a row of the input "
            "mesh's tets per point, -1 for none; bary: float64 (n, 4), barycentric coordinates in "
            "the order of its corners; bary_lo: float64 (n, 4) or None, the low parts of bary in "
            "double-double. Returns (tets, bary) -- or (tets, bary, bary_lo) with with_lo=True -- "
            "in the output mesh, a tet of the point's own region, -1 and NaN for a point with no "
            "tet there (outside the mesh, or no point: no tet, coordinates that are not numbers).")
        .def(
            "to_input",
            [](const VolumeTracking& t,
               py::handle tets,
               py::handle bary,
               py::object bary_lo,
               const bool with_lo) {
                return volume_tets(t, tets, bary, false, std::move(bary_lo), with_lo);
            },
            "tets"_a,
            "bary"_a,
            "bary_lo"_a = py::none(),
            "with_lo"_a = false,
            "Points of the output mesh to the input mesh, the inverse map; as to_output.")
        .def(
            "map_positions",
            &volume_positions,
            "xyz"_a,
            "direction"_a = "to_output",
            "regions"_a = py::none(),
            "xyz_lo"_a = py::none(),
            "with_lo"_a = false,
            "Positions where the volume history starts to where it ends (direction 'to_output'), "
            "or back ('to_input'). xyz: float64 (n, 3); xyz_lo: float64 (n, 3) or None, the low "
            "parts of xyz in double-double. regions: int64 (n,), each position's region (an index "
            "into regions) as a call the other way returned it, -1 for the region of the tet an "
            "operation first finds it in -- the default for all. Returns (xyz, region) -- or "
            "(xyz, region, xyz_lo) with with_lo=True -- where they end and the region each ends "
            "in, -1 for a position no operation took. A position that is not a number comes back "
            "as it is.")
        .def(
            "surfaces_to_output",
            [](const VolumeTracking& t,
               py::handle V,
               py::handle F,
               py::handle sheets,
               py::handle regions,
               py::handle V_tail,
               const bool with_tail,
               const bool stats,
               const bool strict,
               const int num_threads,
               py::handle V_exact,
               const bool with_exact) {
                return volume_surfaces(
                    t,
                    V,
                    F,
                    true,
                    sheets,
                    regions,
                    V_tail,
                    with_tail,
                    stats,
                    strict,
                    num_threads,
                    V_exact,
                    with_exact);
            },
            "V"_a,
            "F"_a,
            "sheets"_a = py::none(),
            "regions"_a = py::none(),
            "V_tail"_a = py::none(),
            "with_tail"_a = false,
            "stats"_a = false,
            "strict"_a = false,
            "num_threads"_a = 0,
            "V_exact"_a = py::none(),
            "with_exact"_a = false,
            "Exact surface arrangement mapping from the input volume to the output volume. "
            "IMPORTANT: certified exact, intersection-free geometry is represented by the "
            "floating-point expansion V + sum(V_tail), and exactly by V_exact where that has no "
            "expansion; it requires with_tail=True and with_exact=True (pass V_tail and V_exact "
            "when mapping back). The rounded double coordinates V alone can have zero-area "
            "triangles and coincident vertices where slivers are thinner than 1 ULP "
            "(reported in stats['degenerate_in_doubles'] and "
            "stats['duplicate_vertices_in_doubles']). "
            "V: float64 (n, 3) finite vertex positions; F: int64 (m, 3) triangle vertex indices; "
            "sheets: optional int64 (m,) sheet id per triangle (default 0); regions: optional "
            "int64 (m,) region index per triangle (-1 for any, the default); V_tail: optional "
            "float64 (n, 3) or (n, k, 3) finite expansion tail terms per vertex; strict: if True, "
            "raise RuntimeError when any warning counter in stats is nonzero; num_threads: the "
            "threads the checks of the output vertices' further terms run on (0, the default, or "
            "1: the calling thread; the result is the same for any number); V_exact: optional "
            "dict {vertex index: (x, y, z)} of exact rational points (fractions.Fraction, int, "
            "float or 'p/q' strings), each the vertex in place of V + sum(V_tail). Returns "
            "(V, F, sheets, regions) -- appending V_tail (n_out, max_terms, 3) when "
            "with_tail=True, then the vertices written exactly {vertex index: (Fraction, "
            "Fraction, Fraction)} when with_exact=True (those no sum of doubles keeps on a slanted "
            "outer face of the mesh, as a sheet's border is, or, rarely, apart from another vertex "
            "or the right way round: V + sum(V_tail) is their rounding, off the face; pass them "
            "as V_exact when mapping back), and a stats dict when stats=True. Releases the GIL "
            "while mapping.")
        .def(
            "surfaces_to_input",
            [](const VolumeTracking& t,
               py::handle V,
               py::handle F,
               py::handle sheets,
               py::handle regions,
               py::handle V_tail,
               const bool with_tail,
               const bool stats,
               const bool strict,
               const int num_threads,
               py::handle V_exact,
               const bool with_exact) {
                return volume_surfaces(
                    t,
                    V,
                    F,
                    false,
                    sheets,
                    regions,
                    V_tail,
                    with_tail,
                    stats,
                    strict,
                    num_threads,
                    V_exact,
                    with_exact);
            },
            "V"_a,
            "F"_a,
            "sheets"_a = py::none(),
            "regions"_a = py::none(),
            "V_tail"_a = py::none(),
            "with_tail"_a = false,
            "stats"_a = false,
            "strict"_a = false,
            "num_threads"_a = 0,
            "V_exact"_a = py::none(),
            "with_exact"_a = false,
            "Exact surface arrangement mapping from the output volume back to the input volume; "
            "arguments, with_tail=True and with_exact=True precision requirement, and return "
            "value as surfaces_to_output.")
        .def_property_readonly(
            "has_meshes",
            &VolumeTracking::has_meshes,
            "Whether it has the meshes, which to_output and to_input name points by.")
        .def_property_readonly(
            "regions",
            [](const VolumeTracking& t) { return t.map().history().regions; },
            "The regions, each the tags of its tets, sorted: what a region index names.")
        .def_property_readonly(
            "tag_names",
            [](const VolumeTracking& t) { return t.map().history().tag_names; },
            "The labels the application's mesh files give the tags, by tag (simwild's; none for "
            "tetwild's one region).")
        .def_property_readonly(
            "stats",
            [](const VolumeTracking& t) {
                return pyjson::from_json(components::tracking::stats_report(t.map().stats()));
            },
            "What building and using the map found so far: the operation maps built, failed "
            "(with the reasons), kept, and the points that changed region or went through an "
            "operation with no map.");
}

} // namespace wmtk::python
