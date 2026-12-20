// AMIPS smoothing, edge/face swaps and point insertion on a linear tet mesh, for callers that keep
// some vertices fixed and some surface (edges and faces among flagged vertices) exactly as it is:
// amips_smooth, amips_swap_pass and amips_insert_pass. Each pass is one batch of local moves that
// never raises the AMIPS energy of what it changes.

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <wmtk/utils/AMIPS.h>
#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace py = pybind11;
using namespace pybind11::literals;

// Floating point: wmtk builds with -ffp-contract=off -frounding-math (VolumeRemesher's compile
// options, which its exact predicates need). These passes evaluate as a default clang build does,
// fusing a*b+c into one multiply-add, so that they reproduce bit for bit the results of the
// standalone builds of this code that callers have used: python/src/CMakeLists.txt drops
// -frounding-math for this file, and the pragma below turns contraction on. The pragma follows
// every include, so that Eigen's code, the toolkit's, and every template instantiated here keep
// the build's contraction and compute what their copies elsewhere in the module do. The cross
// product, which a default build fuses inside Eigen, is written out below instead.
// GCC and MSVC have no such pragma and keep the build's model.
#if defined(__clang__)
#pragma clang fp contract(on)
#endif

namespace wmtk::python {
namespace {
namespace fused {
// The toolkit's AMIPS energy, gradient and Hessian (wmtk/utils/AMIPS.cpp, which includes only
// AMIPS.h, included above), compiled again here under the contraction above.
#include <wmtk/utils/AMIPS.cpp>
} // namespace fused

using fused::wmtk::AMIPS_energy;
using fused::wmtk::AMIPS_hessian;
using fused::wmtk::AMIPS_jacobian;

using Id = int64_t;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Tet = std::array<double, 12>;
using Edge = std::array<Id, 2>;
using Face = std::array<Id, 3>;
using Cell = std::array<Id, 4>;
using Star = std::vector<Id>;

// Eigen's cross product (MatrixBase::cross, the same expression) written out, so that the
// contraction above reaches it as a default build contracts Eigen's own.
Vec cross(const Vec& a, const Vec& b)
{
    return Vec(
        a.coeff(1) * b.coeff(2) - a.coeff(2) * b.coeff(1),
        a.coeff(2) * b.coeff(0) - a.coeff(0) * b.coeff(2),
        a.coeff(0) * b.coeff(1) - a.coeff(1) * b.coeff(0));
}

// ---------------------------------------------------------------------------------------------
// Smoothing: Newton steps on one free vertex at a time, a sweep over all of them at a time.

struct Energy
{
    double sum = 0;
    double worst = 0;
};

// Each incident tet is translated to put the current vertex at the origin.
// The remaining vertices follow an even permutation of the input indices.
bool evaluate(std::vector<Tet>& ring, const Vec& step, Energy& energy)
{
    for (auto& t : ring) {
        Eigen::Map<Vec>(t.data()) = step;
        Eigen::Map<const Vec> a(t.data() + 3), b(t.data() + 6), c(t.data() + 9);
        if (!((a - step).dot(cross(b - step, c - step)) > 0)) return false;
        const double q = AMIPS_energy(t);
        if (!std::isfinite(q)) return false;
        energy.sum += q;
        energy.worst = std::max(energy.worst, q);
    }
    return true;
}

// ring holds the three opposite vertices relative to position in slots 3 through 11. Moves
// position by a damped Newton step that lowers both the sum and the maximum of the ring's
// energies; returns the relative gain of the sum, or -1 for an invalid ring.
double smooth_vertex(Vec& position, std::vector<Tet>& ring)
{
    Energy old;
    if (!evaluate(ring, Vec::Zero(), old)) return -1;
    Vec g = Vec::Zero();
    Mat h = Mat::Zero();
    for (const auto& t : ring) {
        Vec grad;
        Mat hess;
        AMIPS_jacobian(t, grad);
        AMIPS_hessian(t, hess);
        g += grad;
        h += hess;
    }
    Eigen::LLT<Mat> solver(h);
    if (solver.info() != Eigen::Success) return 0;
    const Vec direction = solver.solve(-g);
    if (!direction.allFinite() || !(g.dot(direction) < 0)) return 0;
    for (double alpha = 1; alpha >= 1e-6; alpha *= 0.5) {
        const Vec candidate = position + alpha * direction;
        Energy trial;
        if (evaluate(ring, candidate - position, trial) && trial.sum < old.sum &&
            trial.worst <= old.worst) {
            position = candidate;
            return (old.sum - trial.sum) / old.sum;
        }
    }
    return 0;
}

// points (3 x nv, column major) is updated in place. Returns the sweep at which the largest
// relative gain fell to `tolerance` or below, `limit` if none did, or -1 for an invalid star.
int smooth(
    double* points,
    Id nv,
    const Id* cells,
    Id nt,
    const uint8_t* fixed,
    int limit,
    double tolerance)
{
    Eigen::Map<Eigen::Matrix<double, 3, Eigen::Dynamic>> x(points, 3, nv);
    std::vector<std::vector<std::array<Id, 3>>> stars(nv);
    for (Id i = 0; i < nt; ++i) {
        const auto* t = cells + 4 * i;
        for (int j = 0; j < 4; ++j) {
            if (fixed[t[j]]) continue;
            std::array<Id, 3> face{t[(j + 1) % 4], t[(j + 2) % 4], t[(j + 3) % 4]};
            if (j % 2) std::swap(face[0], face[1]);
            stars[t[j]].push_back(face);
        }
    }
    std::vector<Tet> ring;
    for (int sweep = 1; sweep <= limit; ++sweep) {
        double max_gain = 0;
        for (Id v = 0; v < nv; ++v) {
            const auto& star = stars[v];
            if (star.empty()) continue;
            ring.resize(star.size());
            for (size_t i = 0; i < star.size(); ++i)
                for (int j = 0; j < 3; ++j)
                    Eigen::Map<Vec>(ring[i].data() + 3 * (j + 1)) = x.col(star[i][j]) - x.col(v);

            Vec position = x.col(v);
            const double gain = smooth_vertex(position, ring);
            if (gain < 0) return -1;
            x.col(v) = position;
            max_gain = std::max(max_gain, gain);
        }
        if (max_gain <= tolerance) return sweep;
    }
    return limit;
}

// ---------------------------------------------------------------------------------------------
// Swaps: one batch of disjoint 2-3, 3-2 and 4-4 moves, best first.

template <class T>
T sorted(T key)
{
    std::sort(key.begin(), key.end());
    return key;
}

// Oriented outward from a positive tet.
Face opposite(const Cell& t, int j)
{
    Face f{t[(j + 1) % 4], t[(j + 2) % 4], t[(j + 3) % 4]};
    if (j % 2) std::swap(f[0], f[1]);
    return f;
}

struct Candidate
{
    Star old;
    std::vector<Cell> replacement;
    double gain;
    Edge diagonal;
    Face triangle;
};

struct Rebuilt
{
    std::vector<Id> cells; // 4 per cell
    std::vector<Id> parents; // one per cell
    std::vector<double> added; // 3 per new vertex
};

// Error codes, as the standalone builds returned them: -1 a nonpositive or nonfinite input
// energy, -2 a face in more than two tets.
Id swap_pass(
    const double* points,
    const Id* cells,
    Id nt,
    const uint8_t* surface,
    const double* winding,
    Rebuilt& result,
    Id* counts)
{
    Eigen::Map<const Eigen::Matrix<double, 3, Eigen::Dynamic>> x(
        points,
        3,
        *std::max_element(cells, cells + 4 * nt) + 1);
    auto quality = [&](const Cell& t) {
        std::array<double, 12> data{};
        for (int i = 1; i < 4; ++i)
            Eigen::Map<Eigen::Vector3d>(data.data() + 3 * i) = x.col(t[i]) - x.col(t[0]);
        Eigen::Map<const Eigen::Vector3d> a(data.data() + 3), b(data.data() + 6),
            c(data.data() + 9);
        const double det = a.dot(cross(b, c));
        if (!(det > 1e-14 * a.norm() * b.norm() * c.norm())) return -1.;
        return AMIPS_energy(data);
    };
    std::vector<Cell> mesh(nt);
    std::map<Edge, Star> edges;
    std::map<Face, Star> faces;
    std::vector<double> q(nt);
    for (Id i = 0; i < nt; ++i) {
        auto& t = mesh[i];
        std::copy_n(cells + 4 * i, 4, t.begin());
        q[i] = quality(t);
        if (!(q[i] > 0) || !std::isfinite(q[i])) return -1;
        for (int j = 0; j < 4; ++j) {
            faces[sorted(opposite(t, j))].push_back(i);
            for (int k = 0; k < j; ++k) edges[sorted(Edge{t[j], t[k]})].push_back(i);
        }
    }
    const double mean = std::accumulate(q.begin(), q.end(), 0.) / nt;
    std::vector<Candidate> candidates;
    auto consider = [&](const Star& star, Id apex, Edge edge, Face tri) {
        double worst = 0, sum = 0;
        for (Id id : star) {
            if (std::abs(winding[id] - winding[star.front()]) > 1e-10) return;
            worst = std::max(worst, q[id]);
            sum += q[id];
        }
        // Cone the oriented cavity boundary to the chosen vertex. A negative
        // child means the vertex cannot see that facet from inside the cavity.
        Candidate move{star, {}, 0, edge, tri};
        double next = 0, peak = 0;
        for (Id id : star)
            for (int j = 0; j < 4; ++j) {
                Face f = opposite(mesh[id], j);
                if (std::find(f.begin(), f.end(), apex) != f.end()) continue;
                const auto& incident = faces.at(sorted(f));
                if (incident.size() == 2 &&
                    std::find(
                        star.begin(),
                        star.end(),
                        incident[0] == id ? incident[1] : incident[0]) != star.end())
                    continue;
                Cell child{apex, f[0], f[1], f[2]};
                double value = quality(child);
                if (!(value > 0 && value < worst * (1 - 1e-10))) return;
                peak = std::max(peak, value);
                next += value;
                move.replacement.push_back(child);
            }
        const size_t expected = star.size() == 4 ? 4 : 5 - star.size();
        if (move.replacement.size() != expected) return;
        // Compare both local and whole-mesh means with the changed cell count.
        if (next * star.size() >= sum * expected ||
            next - sum > mean * (double(expected) - star.size()))
            return;
        move.gain = worst - peak;
        candidates.push_back(std::move(move));
    };
    for (const auto& [f, star] : faces) {
        if (star.size() > 2) return -2;
        if (star.size() != 2 || (surface[f[0]] && surface[f[1]] && surface[f[2]])) continue;
        Edge d{};
        for (int i = 0; i < 2; ++i)
            for (Id v : mesh[star[i]])
                if (!std::binary_search(f.begin(), f.end(), v)) d[i] = v;
        if ((surface[d[0]] && surface[d[1]]) || edges.count(sorted(d))) continue;
        consider(star, d[0], sorted(d), {});
    }
    for (const auto& [e, star] : edges) {
        if ((star.size() != 3 && star.size() != 4) || (surface[e[0]] && surface[e[1]])) continue;
        // Require a closed cyclic link. Each link vertex occurs twice.
        std::map<Id, int> link;
        for (Id id : star)
            for (Id v : mesh[id])
                if (v != e[0] && v != e[1]) ++link[v];
        if (link.size() != star.size()) continue;
        Star ring;
        for (auto [v, count] : link)
            if (count == 2) ring.push_back(v);
        if (ring.size() != star.size()) continue;
        if (star.size() == 3) {
            Face f{ring[0], ring[1], ring[2]};
            if (faces.count(f) || (surface[f[0]] && surface[f[1]] && surface[f[2]])) continue;
            consider(star, f[0], {}, f);
        } else {
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j) {
                    Edge d{ring[i], ring[j]};
                    if (edges.count(d) || (surface[d[0]] && surface[d[1]])) continue;
                    consider(star, d[0], d, {});
                }
        }
    }
    std::stable_sort(
        candidates.begin(),
        candidates.end(),
        [](const Candidate& a, const Candidate& b) { return a.gain > b.gain; });
    std::vector<bool> used(nt);
    auto emit = [&](const Cell& t, Id parent) {
        result.cells.insert(result.cells.end(), t.begin(), t.end());
        result.parents.push_back(parent);
    };
    for (const auto& move : candidates) {
        if (std::any_of(move.old.begin(), move.old.end(), [&](Id i) { return used[i]; })) continue;
        // Disjoint cavities can still propose the same new simplex.
        if (move.old.size() == 3) {
            if (!faces.try_emplace(move.triangle).second) continue;
        } else if (!edges.try_emplace(move.diagonal).second)
            continue;
        for (Id id : move.old) used[id] = true;
        for (const Cell& t : move.replacement) emit(t, move.old.front());
        ++counts[move.old.size() - 2];
    }
    for (Id i = 0; i < nt; ++i)
        if (!used[i]) emit(mesh[i], i);
    return Id(result.parents.size());
}

// ---------------------------------------------------------------------------------------------
// Insertion: a point by coning the boundary of a star-shaped cavity. Grow a ball across one or
// two adjacent facets at a time, never swallowing an old vertex.

struct Side
{
    Face face;
    Id neighbor;
    double energy;
};
struct Insertion
{
    Vec point;
    Star removed;
    std::vector<Face> boundary;
    double score = 0;
};

double cone_energy(const Vec& p, const Face& f, const double* points)
{
    std::array<double, 12> data{};
    for (int j = 0; j < 3; ++j)
        Eigen::Map<Vec>(data.data() + 3 * (j + 1)) = Eigen::Map<const Vec>(points + 3 * f[j]) - p;
    Eigen::Map<const Vec> a(data.data() + 3), b(data.data() + 6), c(data.data() + 9);
    if (!(a.dot(cross(b, c)) > 1e-12 * a.norm() * b.norm() * c.norm()))
        return std::numeric_limits<double>::infinity();
    return AMIPS_energy(data);
}

// Error code, as the standalone builds returned it: -1 a facet in more than two tets.
Id insert_pass(
    const double* points,
    Id nv,
    const Id* cells,
    Id nt,
    const uint8_t* surface,
    const double* winding,
    const double* q,
    const Id* targets,
    Id n_targets,
    Id budget,
    Rebuilt& result)
{
    Id n_added = 0;
    std::vector<Cell> mesh(nt);
    std::vector<Cell> neighbor(nt, Cell{-1, -1, -1, -1});
    std::map<Face, std::pair<Id, int>> facets;
    for (Id i = 0; i < nt; ++i) {
        std::copy_n(cells + 4 * i, 4, mesh[i].begin());
        for (int j = 0; j < 4; ++j) {
            Face f = sorted(opposite(mesh[i], j));
            if (surface[f[0]] && surface[f[1]] && surface[f[2]]) continue;
            auto [it, fresh] = facets.try_emplace(f, i, j);
            if (!fresh) {
                auto [k, l] = it->second;
                if (neighbor[k][l] != -1) return -1;
                neighbor[k][l] = i;
                neighbor[i][j] = k;
            }
        }
    }
    const double mean = std::accumulate(q, q + nt, 0.) / nt;
    std::vector<bool> used(nt);
    auto emit = [&](const Cell& t, Id parent) {
        result.cells.insert(result.cells.end(), t.begin(), t.end());
        result.parents.push_back(parent);
    };
    auto point = [&](Id v) { return Eigen::Map<const Vec>(points + 3 * v); };
    for (Id k = 0; k < n_targets && n_added < budget; ++k) {
        Id seed = targets[k];
        if (used[seed]) continue;
        Insertion best;
        auto explore = [&](const Vec& p) {
            std::map<Face, Side> boundary;
            Star cavity;
            double sum = 0;
            Id next = seed;
            while (next >= 0 && cavity.size() < 24 && !used[next] &&
                   std::abs(winding[next] - winding[seed]) <= 1e-10) {
                const auto& t = mesh[next];
                // Attachment must be precisely a disk of shared faces. With
                // one shared face the opposite vertex must be new. With two,
                // their opposite edge must be new and the buried edge free.
                Star opposite_ids, shared;
                for (int j = 0; j < 4; ++j)
                    (boundary.count(sorted(opposite(t, j))) ? opposite_ids : shared)
                        .push_back(t[j]);
                if (!cavity.empty()) {
                    if (opposite_ids.empty() || opposite_ids.size() > 2) break;
                    if (shared.size() == 2 && surface[shared[0]] && surface[shared[1]]) break;
                    bool conflict = false;
                    for (Id old : cavity) {
                        bool contains = true;
                        for (Id v : opposite_ids)
                            contains &=
                                std::find(mesh[old].begin(), mesh[old].end(), v) != mesh[old].end();
                        if (contains) {
                            conflict = true;
                            break;
                        }
                    }
                    if (conflict) break;
                }
                for (int j = 0; j < 4; ++j) {
                    Face f = opposite(t, j);
                    Face key = sorted(f);
                    if (!boundary.erase(key))
                        boundary.emplace(
                            key,
                            Side{f, neighbor[next][j], cone_energy(p, f, points)});
                }
                cavity.push_back(next);
                sum += q[next];
                double peak = 0, total = 0, priority = 0;
                next = -1;
                for (const auto& [key, s] : boundary) {
                    peak = std::max(peak, s.energy);
                    total += s.energy;
                    if (s.neighbor >= 0 && !used[s.neighbor] && s.energy > priority) {
                        priority = s.energy;
                        next = s.neighbor;
                    }
                }
                const double threshold = sum + mean * (double(boundary.size()) - cavity.size());
                if (!std::isfinite(total) || total > threshold * 1.2 || peak > q[seed] * 1.5)
                    continue;
                // Relocate a promising trial point before rejecting its cavity.
                Vec trial = p;
                if (total >= threshold || peak >= q[seed] * .98) {
                    std::vector<std::array<double, 12>> ring(boundary.size());
                    for (int iteration = 0; iteration < 3; ++iteration) {
                        size_t i = 0;
                        for (const auto& [key, s] : boundary) {
                            for (int j = 0; j < 3; ++j)
                                Eigen::Map<Vec>(ring[i].data() + 3 * (j + 1)) =
                                    point(s.face[j]) - trial;
                            ++i;
                        }
                        if (smooth_vertex(trial, ring) < 1e-5) break;
                    }
                    peak = total = 0;
                    for (const auto& [key, s] : boundary) {
                        double e = cone_energy(trial, s.face, points);
                        peak = std::max(peak, e);
                        total += e;
                    }
                }
                if (!std::isfinite(total) || peak >= q[seed] * .98) continue;
                const double gain = threshold - total;
                if (gain <= 0 || total * cavity.size() >= sum * boundary.size()) continue;
                double score = q[seed] - peak + 0.05 * gain;
                if (score <= best.score) continue;
                best = {trial, cavity, {}, score};
                for (const auto& [key, s] : boundary) best.boundary.push_back(s.face);
            }
        };
        const auto& t = mesh[seed];
        explore((point(t[0]) + point(t[1]) + point(t[2]) + point(t[3])) / 4.);
        for (int j = 0; j < 4; ++j) {
            auto f = opposite(t, j);
            Vec center = (point(f[0]) + point(f[1]) + point(f[2])) / 3.;
            Vec normal = cross(point(f[1]) - point(f[0]), point(f[2]) - point(f[0]));
            // Sample inward from each facet, including short surface facets
            // with an apex far from the face normal.
            for (double scale : {0.35, 0.7, 1.1})
                explore(center - normal.normalized() * (scale * std::sqrt(normal.norm())));
            for (double a : {0.15, 0.4}) explore(center + a * (point(t[j]) - center));
            for (int l = 0; l < j; ++l)
                if (!surface[t[l]] || !surface[t[j]]) explore((point(t[l]) + point(t[j])) / 2.);
        }
        if (best.removed.empty()) continue;
        Id id = nv + n_added;
        result.added.insert(result.added.end(), best.point.data(), best.point.data() + 3);
        ++n_added;
        for (Id old : best.removed) used[old] = true;
        for (auto f : best.boundary) emit({id, f[0], f[1], f[2]}, seed);
    }
    for (Id i = 0; i < nt; ++i)
        if (!used[i]) emit(mesh[i], i);
    return Id(result.parents.size());
}

// ---------------------------------------------------------------------------------------------
// Arrays

template <typename T>
using Array = py::array_t<T, py::array::c_style | py::array::forcecast>;

/// A ValueError unless `a` has `rows` rows (any for -1) and `cols` columns (a vector for 0).
template <typename T>
void check_shape(
    const Array<T>& a,
    const std::string& function,
    const char* name,
    const py::ssize_t rows,
    const py::ssize_t cols)
{
    const bool shape = cols == 0 ? a.ndim() == 1 : a.ndim() == 2 && a.shape(1) == cols;
    if (!shape || (rows >= 0 && a.shape(0) != rows)) {
        throw py::value_error(
            function + ": " + name + " must have shape (" +
            (rows >= 0 ? std::to_string(rows) : std::string("n")) +
            (cols == 0 ? std::string(",)") : ", " + std::to_string(cols) + ")"));
    }
}

/// points (nv, 3) and cells (nt, 4), nt > 0, every id in [0, nv).
void check_mesh(
    const Array<double>& points,
    const Array<int64_t>& cells,
    const std::string& function)
{
    check_shape(points, function, "points", -1, 3);
    check_shape(cells, function, "cells", -1, 4);
    if (cells.shape(0) == 0) throw py::value_error(function + ": the mesh has no tets");
    const int64_t* ids = cells.data();
    const auto [lo, hi] = std::minmax_element(ids, ids + cells.size());
    if (*lo < 0 || *hi >= points.shape(0))
        throw py::value_error(
            function + ": cells has a vertex id outside [0, " + std::to_string(points.shape(0)) +
            ")");
}

template <typename T>
py::array_t<T> numpy(const std::vector<T>& values, const py::ssize_t cols)
{
    const py::ssize_t rows = cols ? py::ssize_t(values.size()) / cols : py::ssize_t(values.size());
    py::array_t<T> result =
        cols ? py::array_t<T>({rows, cols}) : py::array_t<T>(py::ssize_t(values.size()));
    std::copy(values.begin(), values.end(), result.mutable_data());
    return result;
}
} // namespace

void bind_amips_passes(py::module_& module)
{
    module.def(
        "amips_smooth",
        [](const Array<double>& points,
           const Array<int64_t>& cells,
           const Array<uint8_t>& fixed,
           const int max_sweeps,
           const double tolerance) {
            check_mesh(points, cells, "amips_smooth");
            check_shape(fixed, "amips_smooth", "fixed", points.shape(0), 0);
            if (max_sweeps < 0)
                throw py::value_error("amips_smooth: max_sweeps must be nonnegative");
            py::array_t<double> x({points.shape(0), py::ssize_t(3)});
            std::copy_n(points.data(), points.size(), x.mutable_data());
            int sweeps;
            {
                py::gil_scoped_release release;
                sweeps = smooth(
                    x.mutable_data(),
                    points.shape(0),
                    cells.data(),
                    cells.shape(0),
                    fixed.data(),
                    max_sweeps,
                    tolerance);
            }
            if (sweeps < 0)
                throw py::value_error(
                    "amips_smooth: a free vertex has an inverted, flat or nonfinite tet around it");
            return py::make_tuple(x, sweeps);
        },
        "points"_a,
        "cells"_a,
        "fixed"_a,
        "max_sweeps"_a = 20,
        "tolerance"_a = 1e-5,
        "Smooth a tet mesh's free vertices for AMIPS. A sweep visits every vertex in order and "
        "takes one damped Newton step on the sum of the AMIPS energies of its tets, accepted "
        "only if it keeps them positive and lowers both their sum and their maximum. Sweeps stop "
        "after the first in which no vertex lowered its sum by more than `tolerance` (relative), "
        "or after `max_sweeps`.\n\n"
        "points: float64 (nv, 3). cells: int64 (nt, 4), positively oriented. fixed: uint8 or "
        "bool (nv,), nonzero for a vertex that does not move.\n\n"
        "Returns (points, sweeps): the smoothed points, a new array, and the number of sweeps "
        "run. Raises ValueError when a free vertex has an inverted, flat or nonfinite tet around "
        "it. Runs with the GIL released; logs nothing.");
    module.def(
        "amips_swap_pass",
        [](const Array<double>& points,
           const Array<int64_t>& cells,
           const Array<uint8_t>& locked,
           const Array<double>& labels) {
            check_mesh(points, cells, "amips_swap_pass");
            check_shape(locked, "amips_swap_pass", "locked", points.shape(0), 0);
            check_shape(labels, "amips_swap_pass", "labels", cells.shape(0), 0);
            Rebuilt result;
            std::vector<Id> counts(3, 0);
            Id n;
            {
                py::gil_scoped_release release;
                n = swap_pass(
                    points.data(),
                    cells.data(),
                    cells.shape(0),
                    locked.data(),
                    labels.data(),
                    result,
                    counts.data());
            }
            if (n == -1)
                throw py::value_error(
                    "amips_swap_pass: a tet is inverted, flat or has a nonfinite energy");
            if (n == -2) throw py::value_error("amips_swap_pass: a face is in more than two tets");
            return py::make_tuple(
                numpy(result.cells, 4),
                numpy(result.parents, 0),
                numpy(counts, 0));
        },
        "points"_a,
        "cells"_a,
        "locked"_a,
        "labels"_a,
        "One batch of disjoint edge and face swaps (2-3, 3-2 and 4-4) that lower the AMIPS "
        "energy. A move replaces a cavity of tets by the cone of its boundary to one of its "
        "vertices; it is taken only if every new tet is positive and better than the cavity's "
        "worst, and if it lowers the cavity's mean energy without raising the mesh's. Moves are "
        "taken best first (the drop of the worst energy), each on tets no earlier move "
        "changed. Points do not move and none are added.\n\n"
        "points: float64 (nv, 3). cells: int64 (nt, 4), positively oriented, each face in at most "
        "two tets. locked: uint8 or bool (nv,): a face of three locked vertices is never swapped "
        "away, and an edge between two locked vertices is neither removed nor made, nor a face "
        "of three; the boundary of the mesh is kept too. labels: float64 (nt,), a region value "
        "per tet: a move only joins tets whose labels agree to within 1e-10.\n\n"
        "Returns (cells, parents, counts): the new cells (int64 (m, 4), the new tets of each move, "
        "then the tets no move changed, in order); for each, the input tet it comes from (int64 "
        "(m,), the first of its cavity's, so labels[parents] labels the result); and the numbers "
        "of 2-3, 3-2 and 4-4 moves (int64 (3,)). Raises ValueError for an inverted, flat or "
        "nonfinite tet. Runs with the GIL released; logs nothing.");
    module.def(
        "amips_insert_pass",
        [](const Array<double>& points,
           const Array<int64_t>& cells,
           const Array<uint8_t>& locked,
           const Array<double>& labels,
           const Array<double>& quality,
           const Array<int64_t>& targets,
           const int64_t budget) {
            check_mesh(points, cells, "amips_insert_pass");
            check_shape(locked, "amips_insert_pass", "locked", points.shape(0), 0);
            check_shape(labels, "amips_insert_pass", "labels", cells.shape(0), 0);
            check_shape(quality, "amips_insert_pass", "quality", cells.shape(0), 0);
            check_shape(targets, "amips_insert_pass", "targets", -1, 0);
            for (py::ssize_t i = 0; i < targets.shape(0); ++i)
                if (targets.data()[i] < 0 || targets.data()[i] >= cells.shape(0))
                    throw py::value_error(
                        "amips_insert_pass: targets has a tet id outside [0, " +
                        std::to_string(cells.shape(0)) + ")");
            if (budget < 0) throw py::value_error("amips_insert_pass: budget must be nonnegative");
            Rebuilt result;
            Id n;
            {
                py::gil_scoped_release release;
                n = insert_pass(
                    points.data(),
                    points.shape(0),
                    cells.data(),
                    cells.shape(0),
                    locked.data(),
                    labels.data(),
                    quality.data(),
                    targets.data(),
                    targets.shape(0),
                    budget,
                    result);
            }
            if (n == -1)
                throw py::value_error("amips_insert_pass: a face is in more than two tets");
            return py::make_tuple(
                numpy(result.added, 3),
                numpy(result.cells, 4),
                numpy(result.parents, 0));
        },
        "points"_a,
        "cells"_a,
        "locked"_a,
        "labels"_a,
        "quality"_a,
        "targets"_a,
        "budget"_a,
        "One batch of point insertions that lower the AMIPS energy around bad tets. For each "
        "target tet in order (until `budget` points are added), trial points inside it are "
        "tried, each growing a star-shaped cavity of up to 24 tets across shared faces, coned "
        "to the point (a few Newton steps move the point when that helps). The best cavity whose "
        "new tets are all positive and below 0.98 times the target's energy, and which lowers "
        "the cavity's mean energy and its total (counting the mesh's mean for each tet it adds), "
        "is taken. A target in an earlier insertion's cavity is skipped.\n\n"
        "points: float64 (nv, 3). cells: int64 (nt, 4), positively oriented. locked: uint8 or "
        "bool (nv,): no cavity crosses a face of three locked vertices or buries an edge between "
        "two, and no trial point is the midpoint of such an edge. labels: float64 (nt,): a "
        "cavity only joins tets whose labels agree with the target's to within 1e-10. quality: "
        "float64 (nt,), each tet's AMIPS energy. targets: int64 (k,), the tets to try, worst "
        "first say. budget: the most points to add.\n\n"
        "Returns (added, cells, parents): the new points (float64 (a, 3), a <= budget, vertex "
        "nv + i for row i); the new cells (int64 (m, 4), each insertion's tets, then the tets no "
        "insertion changed, in order); and for each the input tet it comes from (int64 (m,), the "
        "target, so labels[parents] labels the result). Raises ValueError for a face in more "
        "than two tets. Runs with the GIL released; logs nothing.");
}
} // namespace wmtk::python
