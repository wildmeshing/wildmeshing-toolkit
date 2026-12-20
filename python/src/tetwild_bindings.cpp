// TetWild's local operations (split, collapse, swap, smooth) on a conforming tet mesh the caller
// already has, for callers that keep some vertices fixed: tetwild_local_passes.

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <wmtk/components/tetwild/TetWildMesh.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace py = pybind11;
using namespace pybind11::literals;

namespace wmtk::python {
namespace {
using components::tetwild::Parameters;
using components::tetwild::TetWildMesh;

// Vertex tags survive consolidation. A nonzero tag holds its vertex in place. Positive tags name
// the vertices of the kept triangles: no tet may join two or three of them except along a kept
// edge or face, and never all four. Negative tags hold other vertices (an outer boundary, say).
// Zero is a free vertex; every vertex a split adds is free.
class FixedVertexMesh final : public TetWildMesh
{
public:
    AttributeCollection<int64_t> tag;
    std::set<std::array<int64_t, 2>> edges;
    std::set<std::array<int64_t, 3>> faces;
    size_t split_limit = 0;
    double region = 0; // single-thread driver, one candidate cavity at a time

    explicit FixedVertexMesh(Parameters& params)
        : TetWildMesh(params, nullptr, 1)
    {
        m_vertex_attr_group.add(&tag);
    }

    bool locked_edge(const Tuple& t) const
    {
        return tag.at(t.vid(*this)) && tag.at(t.switch_vertex(*this).vid(*this));
    }

    bool smooth_before(const Tuple& t) override
    {
        return !tag.at(t.vid(*this)) && TetWildMesh::smooth_before(t);
    }
    bool collapse_edge_before(const Tuple& t) override
    {
        return !tag.at(t.vid(*this)) && TetWildMesh::collapse_edge_before(t);
    }
    bool split_edge_before(const Tuple& t) override
    {
        // Locked long edges cannot be bisected. Do not recursively bisect
        // new spokes against them in the same sizing pass.
        return t.vid(*this) < split_limit && t.switch_vertex(*this).vid(*this) < split_limit &&
               !locked_edge(t) && TetWildMesh::split_edge_before(t);
    }
    bool swap_edge_before(const Tuple& t) override
    {
        return !locked_edge(t) && TetWildMesh::swap_edge_before(t);
    }
    bool swap_edge_44_before(const Tuple& t) override
    {
        return !locked_edge(t) && TetWildMesh::swap_edge_44_before(t);
    }
    bool swap_edge_56_before(const Tuple& t) override
    {
        return !locked_edge(t) && TetWildMesh::swap_edge_56_before(t);
    }
    bool swap_face_before(const Tuple& t) override
    {
        auto f = get_face_vids(t);
        if (tag.at(f[0]) && tag.at(f[1]) && tag.at(f[2])) return false;
        return TetWildMesh::swap_face_before(t);
    }

    bool invariants(const std::vector<Tuple>& changed) override
    {
        for (const auto& t : changed) {
            std::array<int64_t, 4> ids{};
            size_t n = 0;
            for (size_t v : oriented_tet_vids(t)) {
                if (tag.at(v) > 0) ids[n++] = tag.at(v);
            }
            if (n < 2) continue;
            std::sort(ids.begin(), ids.begin() + n);
            if (n == 4 || (n == 2 && !edges.count({ids[0], ids[1]})) ||
                (n == 3 && !faces.count({ids[0], ids[1], ids[2]})))
                return false;
        }
        return TetWildMesh::invariants(changed);
    }

    double& label(size_t id) { return tet_finalize(id).m_winding_number_input; }

    // The only edges shared by distinct label regions are locked. Reject
    // mixed cavities as an additional guard against crossing an interface.
    bool swap_before_interior(const std::vector<size_t>& ids) override
    {
        region = label(ids.front());
        for (auto i : ids)
            if (std::abs(label(i) - region) > 1e-8) return false;
        return true;
    }
    bool swap_after_cells(const std::vector<size_t>& ids, bool) override
    {
        for (auto i : ids) label(i) = region;
        return true;
    }
    bool split_before_cells(const Tuple&, const std::vector<Tuple>& parents) override
    {
        region = label(parents.front().tid(*this));
        for (auto& p : parents)
            if (std::abs(label(p.tid(*this)) - region) > 1e-8) return false;
        return true;
    }
    bool split_after_cells(size_t, size_t, size_t v, const std::vector<Tuple>& children) override
    {
        tag[v] = 0;
        for (auto& c : children) label(c.tid(*this)) = region;
        return true;
    }
};

struct LocalPassesResult
{
    std::vector<double> points;
    std::vector<int64_t> cells;
    std::vector<double> labels;
    std::vector<int64_t> tags;
};

LocalPassesResult local_passes(
    const std::vector<double>& points,
    const std::vector<std::array<size_t, 4>>& cells,
    const std::vector<std::array<size_t, 3>>& surface,
    const std::vector<double>& winding,
    const std::vector<double>& lengths,
    const std::vector<int64_t>& tags,
    const int iterations)
{
    const size_t nv = tags.size(), nt = cells.size();
    std::vector<Vector3r> exact(nv);
    Vector3d lo, hi;
    for (size_t i = 0; i < nv; ++i) {
        const Vector3d p(points[3 * i], points[3 * i + 1], points[3 * i + 2]);
        if (!i) lo = hi = p;
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
        for (int j = 0; j < 3; ++j) exact[i][j] = Rational(p[j]);
    }

    Parameters params;
    params.l = *std::max_element(lengths.begin(), lengths.end());
    params.w_amips = 1;
    params.allow_surface_swap = false;
    params.output_enabled = false;
    params.colored_smoothing = false;
    params.init(lo, hi);
    params.box_min = lo;
    params.box_max = hi;
    FixedVertexMesh mesh(params);
    // The kept triangles are held by tags and edit guards, with no projection or envelope
    // tolerance. Supply the existing volume without reinsertion.
    mesh.init_from_Volumeremesher(
        exact,
        {},
        std::vector<bool>(nv, true),
        cells,
        std::vector<bool>(4 * nt, false));
    for (size_t i = 0; i < nv; ++i) {
        mesh.tag[i] = tags[i];
        mesh.m_vertex_attribute[i].m_sizing_scalar = lengths[i] / params.l;
    }
    for (auto f : surface) {
        std::sort(f.begin(), f.end());
        mesh.faces.insert({tags[f[0]], tags[f[1]], tags[f[2]]});
        for (int i = 0; i < 3; ++i)
            for (int j = i + 1; j < 3; ++j) mesh.edges.insert({tags[f[i]], tags[f[j]]});
    }
    for (size_t i = 0; i < nt; ++i) mesh.label(i) = winding[i];
    for (const auto& t : mesh.get_tets())
        if (mesh.is_inverted(t))
            throw std::invalid_argument("tetwild_local_passes: an input tet is inverted or flat");
    mesh.compute_vertex_partition_morton();
    for (int i = 0; i < iterations; ++i) {
        mesh.split_limit = mesh.vert_capacity();
        mesh.local_operations({1, 1, 1, params.num_smoothing_passes});
        mesh.consolidate_mesh();
    }

    LocalPassesResult result;
    const size_t out_nv = mesh.vert_capacity(), out_nt = mesh.tet_capacity();
    result.points.reserve(3 * out_nv);
    result.tags.reserve(out_nv);
    for (size_t i = 0; i < out_nv; ++i) {
        const auto& p = mesh.m_vertex_attribute[i].m_posf;
        result.points.insert(result.points.end(), p.data(), p.data() + 3);
        result.tags.push_back(mesh.tag[i]);
    }
    result.cells.reserve(4 * out_nt);
    result.labels.reserve(out_nt);
    for (size_t i = 0; i < out_nt; ++i) {
        for (size_t v : mesh.oriented_tet_vids(i)) result.cells.push_back(int64_t(v));
        result.labels.push_back(mesh.label(i));
    }
    return result;
}

template <typename T>
using Array = py::array_t<T, py::array::c_style | py::array::forcecast>;

/// A ValueError unless `a` has `rows` rows (any for -1) and `cols` columns (a vector for 0).
template <typename T>
void check_shape(
    const Array<T>& a,
    const char* name,
    const py::ssize_t rows,
    const py::ssize_t cols)
{
    const bool shape = cols == 0 ? a.ndim() == 1 : a.ndim() == 2 && a.shape(1) == cols;
    if (!shape || (rows >= 0 && a.shape(0) != rows)) {
        throw py::value_error(
            std::string("tetwild_local_passes: ") + name + " must have shape (" +
            (rows >= 0 ? std::to_string(rows) : std::string("n")) +
            (cols == 0 ? std::string(",)") : ", " + std::to_string(cols) + ")"));
    }
}

/// Rows of vertex ids, each in [0, nv).
template <size_t N>
std::vector<std::array<size_t, N>> vertex_ids(const Array<int64_t>& a, const char* name, size_t nv)
{
    std::vector<std::array<size_t, N>> result(a.shape(0));
    const int64_t* data = a.data();
    for (size_t i = 0; i < result.size(); ++i) {
        for (size_t j = 0; j < N; ++j) {
            const int64_t v = data[N * i + j];
            if (v < 0 || uint64_t(v) >= nv) {
                throw py::value_error(
                    std::string("tetwild_local_passes: ") + name + " has a vertex id outside [0, " +
                    std::to_string(nv) + ")");
            }
            result[i][j] = size_t(v);
        }
    }
    return result;
}

std::optional<spdlog::level::level_enum> parse_level(const std::optional<std::string>& name)
{
    if (!name) return std::nullopt;
    const auto level = spdlog::level::from_str(*name);
    if (level == spdlog::level::off && *name != "off") {
        throw py::value_error(
            "log_level must be one of trace, debug, info, warning, error, critical, off");
    }
    return level;
}
} // namespace

void bind_tetwild(py::module_& module)
{
    module.def(
        "tetwild_local_passes",
        [](const Array<double>& points,
           const Array<int64_t>& cells,
           const Array<int64_t>& triangles,
           const Array<double>& labels,
           const Array<double>& target_lengths,
           const Array<int64_t>& tags,
           const int iterations,
           const std::optional<std::string>& log_level) {
            check_shape(points, "points", -1, 3);
            const py::ssize_t nv = points.shape(0);
            check_shape(cells, "cells", -1, 4);
            check_shape(triangles, "triangles", -1, 3);
            check_shape(labels, "labels", cells.shape(0), 0);
            check_shape(target_lengths, "target_lengths", nv, 0);
            check_shape(tags, "tags", nv, 0);
            if (nv == 0 || cells.shape(0) == 0)
                throw py::value_error("tetwild_local_passes: the mesh has no tets");
            if (iterations < 0)
                throw py::value_error("tetwild_local_passes: iterations must be nonnegative");
            const auto level = parse_level(log_level);

            const auto cell_ids = vertex_ids<4>(cells, "cells", size_t(nv));
            const auto surface = vertex_ids<3>(triangles, "triangles", size_t(nv));
            const std::vector<double> xyz(points.data(), points.data() + 3 * nv);
            const std::vector<double> winding(labels.data(), labels.data() + labels.shape(0));
            const std::vector<double> lengths(target_lengths.data(), target_lengths.data() + nv);
            for (const double l : lengths)
                if (!(std::isfinite(l) && l > 0))
                    throw py::value_error(
                        "tetwild_local_passes: target_lengths must be finite and positive");
            const std::vector<int64_t> vertex_tags(tags.data(), tags.data() + nv);

            LocalPassesResult result;
            {
                py::gil_scoped_release release;
                // The process-wide loggers, swapped for console ones for the call as a memory
                // component call does; `log_level` sets their level until it returns.
                detail::ComponentLoggerScope logging(true);
                if (level) {
                    logger().set_level(*level);
                    opt_logger().set_level(*level);
                }
                result =
                    local_passes(xyz, cell_ids, surface, winding, lengths, vertex_tags, iterations);
            }
            const py::ssize_t out_nv = py::ssize_t(result.tags.size());
            const py::ssize_t out_nt = py::ssize_t(result.labels.size());
            py::array_t<double> out_points({out_nv, py::ssize_t(3)});
            py::array_t<int64_t> out_cells({out_nt, py::ssize_t(4)});
            py::array_t<double> out_labels(out_nt);
            py::array_t<int64_t> out_tags(out_nv);
            std::copy(result.points.begin(), result.points.end(), out_points.mutable_data());
            std::copy(result.cells.begin(), result.cells.end(), out_cells.mutable_data());
            std::copy(result.labels.begin(), result.labels.end(), out_labels.mutable_data());
            std::copy(result.tags.begin(), result.tags.end(), out_tags.mutable_data());
            return py::make_tuple(out_points, out_cells, out_labels, out_tags);
        },
        "points"_a,
        "cells"_a,
        "triangles"_a,
        "labels"_a,
        "target_lengths"_a,
        "tags"_a,
        "iterations"_a = 3,
        py::kw_only(),
        "log_level"_a = py::none(),
        "TetWild's local operations on a conforming tet mesh, with some vertices fixed: each "
        "iteration splits, collapses, swaps and smooths once, as tetwild's optimization does, "
        "then compacts the mesh. Nothing is inserted, projected or held to an envelope; the "
        "tags hold the mesh instead.\n\n"
        "points: float64 (nv, 3). cells: int64 (nt, 4), positively oriented. triangles: int64 "
        "(nf, 3), the faces of the mesh to keep. labels: float64 (nt,), a region value per tet "
        "(a winding number, say): an operation only joins tets whose labels agree to within "
        "1e-8, and the tets it makes take that label. target_lengths: float64 (nv,), the edge "
        "length wanted at each vertex (finite, positive). tags: int64 (nv,): 0 for a free vertex; "
        "nonzero for a vertex that stays exactly where it is, which no collapse removes and no "
        "smoothing moves. An edge between two tagged vertices is never split or swapped, nor a "
        "face of three swapped. Positive tags name the vertices of `triangles` (give each a "
        "distinct one): the operations keep every one of those edges and faces, and make no tet "
        "that joins two or three positively tagged vertices other than along one of them, or "
        "joins four. Negative tags hold other vertices, the outer boundary say. iterations: the "
        "number of rounds (3 by default).\n\n"
        "Returns (points, cells, labels, tags) of the result, with its own vertex numbering; "
        "tags carry over, so they map the fixed vertices to their new ids, and the vertices "
        "splits add have tag 0. Raises ValueError for an inverted or flat input tet.\n\n"
        "Logs through the wmtk logger to standard output, at its configured level "
        "(WMTK_LOGGER_LEVEL) or at `log_level` for this call ('off' for none). Runs with the "
        "GIL released, one call at a time per process, as component calls do.");
}
} // namespace wmtk::python
