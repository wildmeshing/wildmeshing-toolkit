// Experimental surface-only correspondence cleanup in the actual ambient tet mesh.
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <wmtk/components/prismatic_mesh/prismatic_mesh.hpp>
#include <wmtk/io/mesh_io.hpp>

using namespace wmtk;
using namespace wmtk::components::prismatic_mesh;
using Edge = std::array<size_t, 2>;
using Face = std::array<size_t, 3>;
using json = nlohmann::json;

template <class T>
T key(T v)
{
    std::sort(v.begin(), v.end());
    return v;
}
static Vector3d point(const MatrixXd& v, size_t i)
{
    return v.row(i);
}

// Closest point on a triangle, used only to keep new surface rail points on their
// original carrier. The native tet operations still check exact signed volumes.
static Vector3d closest(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
{
    const Vector3d ab = b - a, ac = c - a, ap = p - a;
    double d1 = ab.dot(ap), d2 = ac.dot(ap);
    if (d1 <= 0 && d2 <= 0) return a;
    Vector3d bp = p - b;
    double d3 = ab.dot(bp), d4 = ac.dot(bp);
    if (d3 >= 0 && d4 <= d3) return b;
    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + (d1 / (d1 - d3)) * ab;
    Vector3d cp = p - c;
    double d5 = ab.dot(cp), d6 = ac.dot(cp);
    if (d6 >= 0 && d5 <= d6) return c;
    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + (d2 / (d2 - d6)) * ac;
    double va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
        return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
    double inv = 1 / (va + vb + vc);
    return a + (vb * inv) * ab + (vc * inv) * ac;
}

int main(int argc, char** argv)
{
    try {
        if (argc != 2) throw std::runtime_error("usage: prepare_surface config.json");
        std::ifstream stream(argv[1]);
        json cfg;
        stream >> cfg;
        auto data = io::read_mesh(cfg.at("input").get<std::string>());
        auto input = load_prismatic_data(data);
        if (!data.V_exact.empty())
            throw std::runtime_error("prototype requires rounded input positions");
        const double radius = cfg.at("radius"), tolerance = cfg.value("carrier_tolerance", 1e-8);
        auto& triangles = data.cells.at(CellType::Triangle);
        auto& lines = data.cells.at(CellType::Edge);
        const auto& ft = triangles.attributes.at("tags");
        const auto& et = lines.attributes.at("tags");
        auto column = [](const MeshAttribute& a, const std::string& label) {
            auto it = std::find(a.labels.begin(), a.labels.end(), label);
            if (it == a.labels.end()) throw std::runtime_error("missing label " + label);
            return size_t(it - a.labels.begin());
        };
        auto fbits = ft.integers(), ebits = et.integers();
        const size_t fc = column(ft, cfg.value("sheet_tag", "sheet")),
                     ec = column(et, cfg.value("rod_tag", "rod"));
        const size_t protected_curve_column =
            column(et, cfg.value("protected_curve_tag", cfg.value("rod_tag", "rod")));
        std::vector<Face> faces;
        std::vector<std::vector<int64_t>> face_tags;
        for (int i = 0; i < triangles.connectivity.rows(); ++i) {
            Face f;
            for (int j = 0; j < 3; ++j) f[j] = triangles.connectivity(i, j);
            faces.push_back(f);
            std::vector<int64_t> bits(fbits.cols());
            for (int j = 0; j < fbits.cols(); ++j) bits[j] = fbits(i, j);
            face_tags.push_back(bits);
        }
        std::map<size_t, std::set<size_t>> curve;
        std::vector<Edge> rod_edges;
        std::set<size_t> protected_curve_vertices;
        for (int i = 0; i < lines.connectivity.rows(); ++i)
            if (ebits(i, protected_curve_column))
                for (int j = 0; j < 2; ++j)
                    protected_curve_vertices.insert(lines.connectivity(i, j));
        for (int i = 0; i < lines.connectivity.rows(); ++i)
            if (ebits(i, ec)) {
                Edge e{size_t(lines.connectivity(i, 0)), size_t(lines.connectivity(i, 1))};
                rod_edges.push_back(e);
                curve[e[0]].insert(e[1]);
                curve[e[1]].insert(e[0]);
            }
        std::vector<Face> carrier;
        std::map<Edge, int> surface_degree;
        std::map<size_t, Vector3d> normal;
        std::set<size_t> sheet_vertices;
        for (size_t i = 0; i < faces.size(); ++i)
            if (face_tags[i][fc]) {
                auto f = faces[i];
                carrier.push_back(f);
                Vector3d n = (point(input.vertices, f[1]) - point(input.vertices, f[0]))
                                 .cross(point(input.vertices, f[2]) - point(input.vertices, f[0]));
                for (size_t v : f) {
                    sheet_vertices.insert(v);
                    if (!normal.count(v))
                        normal[v] = n;
                    else
                        normal[v] += normal[v].dot(n) >= 0 ? n : -n;
                }
                for (int j = 0; j < 3; ++j) ++surface_degree[key(Edge{f[j], f[(j + 1) % 3]})];
            }
        const MatrixXd reference = input.vertices;
        auto project = [&](const Vector3d& p) {
            Vector3d best = p;
            double distance = std::numeric_limits<double>::infinity();
            for (auto f : carrier) {
                Vector3d q = closest(
                    p,
                    point(reference, f[0]),
                    point(reference, f[1]),
                    point(reference, f[2]));
                if ((q - p).squaredNorm() < distance) {
                    distance = (q - p).squaredNorm();
                    best = q;
                }
            }
            return best;
        };
        std::set<size_t> joints, boundary_frames;
        for (const auto& [v, ns] : curve)
            if (ns.size() != 2) joints.insert(v);
        for (const auto& [e, n] : surface_degree)
            if (n > 2)
                for (size_t v : e)
                    if (curve.count(v)) joints.insert(v);
        // Edge degrees alone miss two closed surface fans sharing one vertex.
        // A regular surface point must have one connected circular link.
        for (const auto& [v, ns] : curve) {
            std::map<size_t, std::set<size_t>> link;
            for (auto f : carrier) {
                if (std::find(f.begin(), f.end(), v) == f.end()) continue;
                std::vector<size_t> opposite;
                for (size_t u : f)
                    if (u != v) opposite.push_back(u);
                link[opposite[0]].insert(opposite[1]);
                link[opposite[1]].insert(opposite[0]);
            }
            std::set<size_t> visited;
            std::vector<size_t> todo;
            if (!link.empty()) todo.push_back(link.begin()->first);
            while (!todo.empty()) {
                size_t u = todo.back();
                todo.pop_back();
                if (!visited.insert(u).second) continue;
                for (size_t w : link.at(u)) todo.push_back(w);
            }
            bool circular = true, interval = true;
            size_t ends = 0;
            for (const auto& [u, adjacent] : link) {
                circular &= adjacent.size() == 2;
                interval &= adjacent.size() == 1 || adjacent.size() == 2;
                ends += adjacent.size() == 1;
            }
            const bool boundary_rod = ns.size() == 2 && interval && ends == 2 &&
                                      std::all_of(ns.begin(), ns.end(), [&](size_t u) {
                                          return surface_degree[key(Edge{v, u})] == 1;
                                      });
            if (visited.size() != link.size() || link.empty() || (!circular && !boundary_rod))
                joints.insert(v);
            if (boundary_rod && !joints.count(v)) boundary_frames.insert(v);
        }
        std::map<size_t, Vector3d> side;
        for (const auto& [v, ns] : curve)
            if (!joints.count(v)) {
                auto it = ns.begin();
                size_t a = *it++, b = *it;
                Vector3d t = (point(reference, b) - point(reference, a)).normalized();
                Vector3d n = normal.at(v).normalized();
                Vector3d s = n.cross(t);
                if (s.norm() < 1e-10) {
                    joints.insert(v);
                    continue;
                }
                side[v] = s.normalized();
                if (boundary_frames.count(v)) {
                    Vector3d inward = Vector3d::Zero();
                    for (auto f : carrier)
                        if (std::find(f.begin(), f.end(), v) != f.end())
                            for (size_t u : f)
                                if (!curve.count(u))
                                    inward += point(reference, u) - point(reference, v);
                    if (side[v].dot(inward) < 0) side[v] = -side[v];
                }
            }
        auto valid_surface = [&](size_t removed, size_t survivor) {
            std::set<Face> seen;
            for (size_t i = 0; i < faces.size(); ++i) {
                auto f = faces[i];
                bool changed = false;
                for (auto& v : f)
                    if (v == removed) {
                        v = survivor;
                        changed = true;
                    }
                auto k = key(f);
                if (k[0] == k[1] || k[1] == k[2]) continue;
                if (!seen.insert(k).second) return false;
                if (!face_tags[i][fc] ||
                    (!changed && std::find(f.begin(), f.end(), survivor) == f.end()))
                    continue;
                Vector3d a = point(input.vertices, f[0]), b = point(input.vertices, f[1]),
                         c = point(input.vertices, f[2]);
                Vector3d before =
                    (point(reference, faces[i][1]) - point(reference, faces[i][0]))
                        .cross(point(reference, faces[i][2]) - point(reference, faces[i][0]));
                if ((b - a).cross(c - a).dot(before) <= 1e-24) return false;
                for (Vector3d p :
                     {a,
                      b,
                      c,
                      Vector3d((a + b) * .5),
                      Vector3d((b + c) * .5),
                      Vector3d((c + a) * .5),
                      Vector3d((a + b + c) / 3.)})
                    if ((project(p) - p).norm() > tolerance) return false;
            }
            return true;
        };
        auto assign_components = [&]() {
            sheet_vertices.clear();
            for (size_t i = 0; i < faces.size(); ++i)
                if (face_tags[i][fc])
                    for (size_t v : faces[i]) sheet_vertices.insert(v);
            std::map<std::pair<size_t, int>, std::vector<size_t>> groups;
            for (size_t v : sheet_vertices) {
                if (input.vertex_tags[v] != 2 || input.corr_input_vertex[v] < 0) continue;
                size_t p = input.corr_input_vertex[v];
                if (!side.count(p) || joints.count(p)) continue;
                double d = (point(input.vertices, v) - point(input.vertices, p)).dot(side.at(p));
                if (std::abs(d) < 1e-10) continue;
                groups[{p, d > 0 ? 1 : -1}].push_back(v);
            }
            input.offset_components.clear();
            input.vertex_component_ids.assign(input.vertices.rows(), -1);
            input.singular_vertex_tags.assign(input.vertices.rows(), -1);
            input.target_positions = input.vertices;
            for (const auto& [k, vs] : groups) {
                OffsetComponent c;
                c.input_vertex = k.first;
                c.vertices = vs;
                c.singular = false;
                c.optimal_normal = side.at(k.first) * k.second;
                c.target_position =
                    project(point(input.vertices, k.first) + radius * c.optimal_normal);
                size_t id = input.offset_components.size();
                input.offset_components.push_back(c);
                for (size_t v : vs) {
                    input.vertex_component_ids[v] = id;
                    input.singular_vertex_tags[v] = 0;
                    input.target_positions.row(v) = c.target_position.transpose();
                }
            }
            return groups;
        };
        json report = {
            {"method",
             "native rod offset; surface-only same-parent smoothing/collapse in the full tet mesh"},
            {"rod_tag", cfg.value("rod_tag", "rod")},
            {"sheet_tag", cfg.value("sheet_tag", "sheet")},
            {"surface_rod_edges", rod_edges.size()},
            {"joint_rows", joints},
            {"operations", json::array()}};
        report["collapse_rejections"] = json::object();
        size_t background_moves = 0;
        size_t rescued_collapses = 0, rescue_moves = 0;
        auto rescue_collapse = [&](size_t removed, size_t survivor) {
            // Move only off-sheet interior points to make the hypothetical
            // contracted tets positive. Roll all moves back unless the native
            // collapse itself commits after its exact predicates/link check.
            const MatrixXd saved = input.vertices;
            std::vector<std::array<size_t, 4>> children;
            std::vector<double> scales;
            auto determinant = [&](const std::array<size_t, 4>& t) {
                Vector3d a = point(input.vertices, t[0]);
                return (point(input.vertices, t[1]) - a)
                    .dot((point(input.vertices, t[2]) - a).cross(point(input.vertices, t[3]) - a));
            };
            for (size_t tid : input.mesh->get_one_ring_tids_for_vertex(removed)) {
                auto t = input.mesh->oriented_tet_vids(tid);
                if (std::find(t.begin(), t.end(), survivor) != t.end()) continue;
                double scale = determinant(t);
                for (auto& v : t)
                    if (v == removed) v = survivor;
                children.push_back(t);
                scales.push_back(scale);
            }
            auto penalty = [&]() {
                double value = 0;
                for (size_t i = 0; i < children.size(); ++i) {
                    double e = std::max(0., 1e-6 - determinant(children[i]) / scales[i]);
                    value += e * e;
                }
                return value;
            };
            const Vector3d lo = reference.colwise().minCoeff(), hi = reference.colwise().maxCoeff();
            size_t moves = 0;
            for (int iteration = 0; iteration < 32; ++iteration) {
                double before = penalty();
                if (before == 0) break;
                size_t worst = 0;
                double ratio = std::numeric_limits<double>::infinity();
                for (size_t i = 0; i < children.size(); ++i) {
                    double r = determinant(children[i]) / scales[i];
                    if (r < ratio) {
                        ratio = r;
                        worst = i;
                    }
                }
                auto t = children[worst];
                Vector3d p[4];
                for (int j = 0; j < 4; ++j) p[j] = point(input.vertices, t[j]);
                Vector3d g[4];
                g[1] = (p[2] - p[0]).cross(p[3] - p[0]);
                g[2] = (p[3] - p[0]).cross(p[1] - p[0]);
                g[3] = (p[1] - p[0]).cross(p[2] - p[0]);
                g[0] = -g[1] - g[2] - g[3];
                bool accepted = false;
                for (int j = 0; j < 4 && !accepted; ++j) {
                    size_t v = t[j];
                    if (sheet_vertices.count(v) || protected_curve_vertices.count(v) ||
                        g[j].squaredNorm() < 1e-30)
                        continue;
                    Vector3d start = point(input.vertices, v);
                    if (((start - lo).array().abs() < 1e-10).any() ||
                        ((start - hi).array().abs() < 1e-10).any())
                        continue;
                    Vector3d delta =
                        (1.2e-6 * scales[worst] - determinant(t)) * g[j] / g[j].squaredNorm();
                    if (delta.norm() > .3 * radius) delta *= .3 * radius / delta.norm();
                    for (int back = 0; back < 18; ++back) {
                        input.vertices.row(v) = (start + std::ldexp(1., -back) * delta).transpose();
                        bool valid = true;
                        for (size_t tid : input.mesh->get_one_ring_tids_for_vertex(v))
                            if (!tet_volume_above_threshold(
                                    input.vertices,
                                    input.mesh->oriented_tet_vids(tid),
                                    0)) {
                                valid = false;
                                break;
                            }
                        if (valid && penalty() < before * (1 - 1e-8)) {
                            accepted = true;
                            ++moves;
                            break;
                        }
                        input.vertices.row(v) = start.transpose();
                    }
                }
                if (!accepted) break;
            }
            if (moves && try_collapse_offset_edge(input, removed, survivor, 0)) {
                ++rescued_collapses;
                rescue_moves += moves;
                return true;
            }
            input.vertices = saved;
            return false;
        };
        auto relax_background = [&]() {
            std::vector<size_t> blocked;
            for (const auto& [k, vs] : assign_components())
                if (vs.size() > 1) blocked.insert(blocked.end(), vs.begin(), vs.end());
            size_t accepted = 0;
            const Vector3d lo = reference.colwise().minCoeff(), hi = reference.colwise().maxCoeff();
            auto quality = [&](const std::array<size_t, 4>& t) {
                Vector3d a = point(input.vertices, t[0]), b = point(input.vertices, t[1]),
                         c = point(input.vertices, t[2]), d = point(input.vertices, t[3]);
                double determinant = (b - a).dot((c - a).cross(d - a)), sum = 0;
                if (determinant <= 0) return std::numeric_limits<double>::infinity();
                for (int i = 0; i < 4; ++i)
                    for (int j = i + 1; j < 4; ++j)
                        sum += (point(input.vertices, t[i]) - point(input.vertices, t[j]))
                                   .squaredNorm();
                return sum / std::pow(determinant, 2. / 3.);
            };
            for (size_t v = 0; v < size_t(input.vertices.rows()); ++v) {
                if (sheet_vertices.count(v) || protected_curve_vertices.count(v)) continue;
                Vector3d start = point(input.vertices, v);
                if (((start - lo).array().abs() < 1e-10).any() ||
                    ((start - hi).array().abs() < 1e-10).any())
                    continue;
                bool near = false;
                for (size_t b : blocked)
                    if ((start - point(input.vertices, b)).norm() < 3 * radius) {
                        near = true;
                        break;
                    }
                if (!near) continue;
                auto star = input.mesh->get_one_ring_tids_for_vertex(v);
                if (star.empty()) continue;
                std::set<size_t> neighbors;
                double before = 0;
                for (size_t tid : star) {
                    auto t = input.mesh->oriented_tet_vids(tid);
                    before = std::max(before, quality(t));
                    neighbors.insert(t.begin(), t.end());
                }
                neighbors.erase(v);
                Vector3d target = Vector3d::Zero();
                for (size_t w : neighbors) target += point(input.vertices, w);
                target /= neighbors.size();
                for (int back = 1; back < 14; ++back) {
                    input.vertices.row(v) =
                        (start + std::ldexp(1., -back) * (target - start)).transpose();
                    bool valid = true;
                    double after = 0;
                    for (size_t tid : star) {
                        auto t = input.mesh->oriented_tet_vids(tid);
                        if (!tet_volume_above_threshold(input.vertices, t, 0)) {
                            valid = false;
                            break;
                        }
                        after = std::max(after, quality(t));
                    }
                    if (valid && after < before * (1 - 1e-6)) {
                        ++accepted;
                        break;
                    }
                    input.vertices.row(v) = start.transpose();
                }
            }
            return accepted;
        };
        auto initial_groups = assign_components();
        size_t before = 0;
        for (auto& [k, vs] : initial_groups) before += vs.size();
        for (int pass = 0; pass < cfg.value("passes", 12); ++pass) {
            auto groups = assign_components();
            size_t moved = 0, collapsed = 0;
            for (auto& [k, vs] : groups)
                for (size_t v : vs) {
                    Vector3d start = point(input.vertices, v),
                             goal = input.offset_components.at(input.vertex_component_ids[v])
                                        .target_position;
                    for (int back = 0; back < 20; ++back) {
                        Vector3d candidate =
                            project(start + std::ldexp(1., -back) * (goal - start));
                        input.target_positions.row(v) = candidate.transpose();
                        double step = smooth_offset_vertex(input, v, 0, 0, 0);
                        if (step > 0 && valid_surface(v, v)) {
                            ++moved;
                            break;
                        }
                        input.vertices.row(v) = start.transpose();
                    }
                }
            std::set<Edge> candidates;
            for (size_t i = 0; i < faces.size(); ++i)
                if (face_tags[i][fc])
                    for (int j = 0; j < 3; ++j) {
                        auto e = key(Edge{faces[i][j], faces[i][(j + 1) % 3]});
                        if (input.vertex_component_ids[e[0]] >= 0 &&
                            input.vertex_component_ids[e[0]] == input.vertex_component_ids[e[1]])
                            candidates.insert(e);
                    }
            for (auto e : candidates)
                for (int direction = 0; direction < 2; ++direction) {
                    size_t removed = e[direction], survivor = e[1 - direction];
                    if (input.vertex_component_ids[removed] < 0 ||
                        input.vertex_component_ids[survivor] < 0)
                        continue;
                    auto reject = [&](const std::string& reason) {
                        report["collapse_rejections"][reason] =
                            report["collapse_rejections"].value(reason, 0) + 1;
                    };
                    if (!valid_surface(removed, survivor)) {
                        reject("surface_carrier_or_orientation");
                        continue;
                    }
                    auto edge = input.mesh->tuple_from_edge({removed, survivor});
                    if (!input.mesh->link_condition(edge)) {
                        reject("ambient_link_condition");
                        continue;
                    }
                    if (!try_collapse_offset_edge(input, removed, survivor, 0) &&
                        !rescue_collapse(removed, survivor)) {
                        reject("tet_positivity_or_component");
                        continue;
                    }
                    std::vector<Face> next;
                    std::vector<std::vector<int64_t>> tags;
                    for (size_t i = 0; i < faces.size(); ++i) {
                        auto f = faces[i];
                        for (auto& v : f)
                            if (v == removed) v = survivor;
                        auto k = key(f);
                        if (k[0] != k[1] && k[1] != k[2]) {
                            next.push_back(f);
                            tags.push_back(face_tags[i]);
                        }
                    }
                    faces = std::move(next);
                    face_tags = std::move(tags);
                    ++collapsed;
                    report["operations"].push_back(
                        {{"removed_vid", input.source_vertex_ids[removed]},
                         {"survivor_vid", input.source_vertex_ids[survivor]}});
                    break;
                }
            std::cout << "surface pass " << pass << ": " << moved << " moves, " << collapsed
                      << " collapses\n";
            if (!collapsed) {
                size_t bg = relax_background();
                background_moves += bg;
                std::cout << "background relax: " << bg << " accepted moves\n";
                if (!bg && (pass > 0 || !moved)) break;
            }
        }
        auto groups = assign_components();
        json frames = json::array();
        size_t remaining = 0, bijective = 0;
        for (const auto& [v, ns] : curve) {
            json frame = {
                {"parent_row", v},
                {"parent_vid", input.source_vertex_ids[v]},
                {"center", {input.vertices(v, 0), input.vertices(v, 1), input.vertices(v, 2)}},
                {"joint", joints.count(v) != 0},
                {"fixed_surface_directions", boundary_frames.count(v) ? 1 : 2},
                {"sides", json::array()}};
            bool unique = !joints.count(v);
            for (int s : {-1, 1}) {
                if (boundary_frames.count(v) && s == -1) continue;
                const auto it = groups.find({v, s});
                std::vector<size_t> vs = it == groups.end() ? std::vector<size_t>{} : it->second;
                remaining += vs.size();
                unique = unique && vs.size() == 1;
                json rail = json::array();
                for (size_t w : vs)
                    rail.push_back(
                        {{"row", w},
                         {"vid", input.source_vertex_ids[w]},
                         {"point",
                          {input.vertices(w, 0), input.vertices(w, 1), input.vertices(w, 2)}}});
                frame["sides"].push_back({{"sign", s}, {"vertices", rail}});
            }
            frame["bijective"] = unique;
            frame["bijective_one_side"] = unique && boundary_frames.count(v);
            frame["bijective_two_sides"] = unique && !boundary_frames.count(v);
            if (unique) ++bijective;
            frames.push_back(frame);
        }
        for (auto f : faces)
            if (!input.mesh->try_tuple_from_face(f))
                throw std::runtime_error("surface face lost in ambient tetrahedral mesh");
        for (int i = 0; i < input.tetrahedra.rows(); ++i) {
            std::array<size_t, 4> t;
            for (int j = 0; j < 4; ++j) t[j] = input.tetrahedra(i, j);
            if (!tet_volume_above_threshold(input.vertices, t, 0))
                throw std::runtime_error("nonpositive output tet");
        }
        for (const auto& [v, ns] : curve)
            if (point(input.vertices, v) != point(reference, v))
                throw std::runtime_error("original curve moved");
        MeshData out;
        out.V = input.vertices;
        out.cells[CellType::Tetrahedron].connectivity = input.tetrahedra.cast<int64_t>();
        DataMatrix<uint8_t> ambient = DataMatrix<uint8_t>::Ones(input.tetrahedra.rows(), 1);
        out.cells[CellType::Tetrahedron].attributes["tags"] = {ambient, {"ambient"}};
        out.cells[CellType::Edge] = lines;
        auto& fb = out.cells[CellType::Triangle];
        fb.connectivity.resize(faces.size(), 3);
        DataMatrix<uint8_t> ftags(faces.size(), fbits.cols());
        for (size_t i = 0; i < faces.size(); ++i) {
            for (int j = 0; j < 3; ++j) fb.connectivity(i, j) = faces[i][j];
            for (int j = 0; j < fbits.cols(); ++j) ftags(i, j) = face_tags[i][j];
        }
        fb.attributes["tags"] = {ftags, ft.labels};
        DataMatrix<int64_t> ids(input.vertices.rows(), 1), labels(input.vertices.rows(), 1),
            correspondence(input.vertices.rows(), 1);
        for (int i = 0; i < ids.rows(); ++i) {
            ids(i, 0) = input.source_vertex_ids[i];
            labels(i, 0) = input.vertex_tags[i];
            correspondence(i, 0) = input.corr_input_vid[i];
        }
        out.vertex_attributes["vid"].values = ids;
        out.vertex_attributes["labels"].values = labels;
        out.vertex_attributes["corr_input_vid"].values = correspondence;
        io::write_mesh(cfg.at("output").get<std::string>(), out);
        report["rail_vertices_before"] = before;
        report["rail_vertices_after"] = remaining;
        report["background_relaxation_moves"] = background_moves;
        report["geometry_rescued_collapses"] = rescued_collapses;
        report["committed_rescue_background_moves"] = rescue_moves;
        report["bijective_regular_frames"] = bijective;
        report["frames"] = frames;
        report["all_tets_exactly_positive"] = true;
        report["curve_geometry_preserved"] = true;
        double maximum_carrier_error = 0;
        for (size_t i = 0; i < faces.size(); ++i) {
            if (!face_tags[i][fc]) continue;
            Vector3d a = point(input.vertices, faces[i][0]);
            Vector3d b = point(input.vertices, faces[i][1]);
            Vector3d c = point(input.vertices, faces[i][2]);
            for (Vector3d p :
                 {a,
                  b,
                  c,
                  Vector3d((a + b) * .5),
                  Vector3d((b + c) * .5),
                  Vector3d((c + a) * .5),
                  Vector3d((a + b + c) / 3.)})
                maximum_carrier_error = std::max(maximum_carrier_error, (project(p) - p).norm());
        }
        report["carrier_tolerance"] = tolerance;
        report["maximum_surface_carrier_sample_error"] = maximum_carrier_error;
        report["surface_carrier_preserved"] = maximum_carrier_error <= tolerance + 1e-12;
        report["surface_carrier_exact"] = maximum_carrier_error <= 1e-8;
        report["source_rod_edges"] = rod_edges;
        std::ofstream(cfg.at("report").get<std::string>()) << report.dump(2) << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
