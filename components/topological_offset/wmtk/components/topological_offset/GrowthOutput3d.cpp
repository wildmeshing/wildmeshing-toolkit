#include "Growth3d.hpp"

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numeric>
#include <tuple>

namespace {

// Log only: the closest point of a triangle to p (Ericson, Real-Time Collision Detection, 5.1.5),
// for the distance of a fold edge to the forbidden simplices.
Eigen::Vector3d closest_on_triangle(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c)
{
    const Eigen::Vector3d ab = b - a, ac = c - a, ap = p - a;
    const double d1 = ab.dot(ap), d2 = ac.dot(ap);
    if (d1 <= 0 && d2 <= 0) return a;
    const Eigen::Vector3d bp = p - b;
    const double d3 = ab.dot(bp), d4 = ac.dot(bp);
    if (d3 >= 0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + (d1 / (d1 - d3)) * ab;
    const Eigen::Vector3d cp = p - c;
    const double d5 = ab.dot(cp), d6 = ac.dot(cp);
    if (d6 >= 0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + (d2 / (d2 - d6)) * ac;
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
        return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
    const double den = va + vb + vc;
    if (!(std::abs(den) > 0)) return a;
    return a + ab * (vb / den) + ac * (vc / den);
}

} // namespace

namespace wmtk::components::topological_offset {

void Growth3d::dump_operation(
    const std::string& queue,
    const size_t op,
    const long s,
    const char* what)
{
    if (!m_dump.is_open()) return;
    std::string b =
        fmt::format("F {} {} {} {} {}\n", m_dump_round, queue, op, s, what) + m_dump_cuts;
    m_dump_cuts.clear();
    std::vector<char> seen(m_dump_cells.size(), 0);
    std::set<size_t> vs;
    for (const size_t t : all_tids()) {
        const auto q = m_mesh.oriented_tet_vids(t);
        if (t >= m_dump_cells.size())
            m_dump_cells.resize(t + 1, {{0, 0, 0, 0, -1}}), seen.resize(t + 1, 0);
        seen[t] = 1;
        const std::array<long, 5> x{
            {long(q[0]),
             long(q[1]),
             long(q[2]),
             long(q[3]),
             long(m_mesh.m_tet_attribute[t].label)}};
        for (const size_t v : q) {
            if (v >= m_dump_vertices.size()) m_dump_vertices.resize(v + 1, {{1e300, 1e300, 1e300}});
            const Vector3d& p = P(v);
            if (m_dump_vertices[v][0] != p.x() || m_dump_vertices[v][1] != p.y() ||
                m_dump_vertices[v][2] != p.z())
                vs.insert(v);
        }
        if (m_dump_cells[t] == x) continue;
        m_dump_cells[t] = x;
        b += fmt::format("+ {} {} {} {} {} {}\n", t, x[0], x[1], x[2], x[3], x[4]);
    }
    for (size_t t = 0; t < m_dump_cells.size(); ++t)
        if (!seen[t] && m_dump_cells[t][4] >= 0)
            m_dump_cells[t][4] = -1, b += fmt::format("- {}\n", t);
    for (const size_t v : vs) {
        const Vector3d& p = P(v);
        m_dump_vertices[v] = {{p.x(), p.y(), p.z()}};
        b += fmt::format(
            "V {} {:.17g} {:.17g} {:.17g} {:.9g}\n",
            v,
            p.x(),
            p.y(),
            p.z(),
            (std::sqrt(f2(v).to_double()) - m_delta) / m_tol);
    }
    if (m_trial_on || m_dump_to_trial) {
        m_trial_dump += b;
        return;
    }
    m_dump << b;
}

// The shortest edge in units of l: of O, and with an end in O. As 2D's.
std::pair<double, double> Growth3d::shortest_edges()
{
    double of_o = std::numeric_limits<double>::infinity(), at_o = of_o;
    for (const auto& [a, b] : all_edges()) {
        if (!inO_v(a) && !inO_v(b)) continue;
        const double r = (P(a) - P(b)).norm() / m_l_term;
        at_o = std::min(at_o, r);
        if (inO_e(a, b)) of_o = std::min(of_o, r);
    }
    return std::make_pair(of_o, at_o);
}

Growth3d::Topo Growth3d::topology(const std::function<bool(int)>& member)
{
    std::map<std::vector<size_t>, size_t> node;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (member(m_mesh.m_vertex_extra[v].label))
            node.emplace(std::vector<size_t>{v}, node.size());
    }
    for (const auto& [a, b] : all_edges()) {
        if (member(m_mesh.m_edge_attribute[eid_of(a, b)].label))
            node.emplace(std::vector<size_t>{a, b}, node.size());
    }
    for (const F3& f : all_faces()) {
        if (member(m_mesh.m_face_extra[fid_of(f)].label))
            node.emplace(std::vector<size_t>{f[0], f[1], f[2]}, node.size());
    }
    for (const size_t tid : all_tids()) {
        if (member(m_mesh.m_tet_attribute[tid].label)) {
            const T4 vs = sorted_tet(tid);
            node.emplace(std::vector<size_t>{vs[0], vs[1], vs[2], vs[3]}, node.size());
        }
    }
    std::vector<size_t> parent(node.size());
    std::iota(parent.begin(), parent.end(), 0);
    const std::function<size_t(size_t)> find = [&](size_t i) {
        while (parent[i] != i) i = parent[i] = parent[parent[i]];
        return i;
    };
    std::vector<int64_t> g(node.size(), 0);
    Topo r;
    bool closed = true;
    for (size_t d = 1; d <= 4; ++d) {
        for (const auto& [s, i] : node) {
            if (s.size() != d) continue;
            int64_t gi = 1;
            for (unsigned mask = 1; mask + 1 < (1u << d); ++mask) {
                std::vector<size_t> u;
                for (size_t a = 0; a < d; ++a) {
                    if (mask & (1u << a)) u.push_back(s[a]);
                }
                const auto it = node.find(u);
                if (it == node.end()) {
                    closed = false;
                    continue;
                }
                gi -= g[it->second];
                parent[find(i)] = find(it->second);
            }
            g[i] = gi;
            r.chi += gi;
        }
    }
    std::set<size_t> roots;
    for (size_t i = 0; i < node.size(); ++i) roots.insert(find(i));
    r.b0 = roots.size();
    if (!closed) return r;
    const auto in = [&](std::vector<size_t> s) {
        std::sort(s.begin(), s.end());
        return node.count(s) > 0;
    };
    std::map<size_t, size_t> cell; // tet off the set -> union-find index
    std::vector<size_t> up;
    for (const size_t tid : all_tids()) {
        const T4 t = sorted_tet(tid);
        if (in({t[0], t[1], t[2], t[3]})) continue;
        cell.emplace(tid, up.size());
        up.push_back(up.size());
    }
    const std::function<size_t(size_t)> find_up = [&](size_t i) {
        while (up[i] != i) i = up[i] = up[up[i]];
        return i;
    };
    const auto join = [&](const std::vector<size_t>& ts) {
        for (size_t j = 1; j < ts.size(); ++j)
            up[find_up(cell.at(ts[j]))] = find_up(cell.at(ts[0]));
    };
    for (const Tuple& t : m_mesh.get_vertices()) {
        if (!in({t.vid(m_mesh)})) join(tids_at(t.vid(m_mesh)));
    }
    for (const auto& [a, b] : all_edges()) {
        if (!in({a, b})) join(tids_at_edge(a, b));
    }
    std::set<size_t> reaches;
    for (const F3& f : all_faces()) {
        const std::vector<size_t> ts = tids_at_face(f);
        if (!in({f[0], f[1], f[2]})) join(ts);
        if (ts.size() != 1) continue;
        bool off = !in({f[0], f[1], f[2]});
        for (const auto& [a, b] : edges_of_face(f)) off = off || !in({a, b});
        for (const size_t v : f) off = off || !in({v});
        if (off) reaches.insert(ts[0]);
    }
    std::set<size_t> comps, reach_comps;
    for (const auto& [tid, i] : cell) comps.insert(find_up(i));
    for (const size_t tid : reaches) reach_comps.insert(find_up(cell.at(tid)));
    r.b2 = int64_t(comps.size() - reach_comps.size());
    r.b1 = int64_t(r.b0) + r.b2 - r.chi;
    return r;
}

std::string Growth3d::topo_fmt(const Topo& t)
{
    return t.b1 < 0 ? fmt::format("({}, {}; not closed)", t.b0, t.chi)
                    : fmt::format("({}, {}; b1 {}, b2 {})", t.b0, t.chi, t.b1, t.b2);
}

std::string Growth3d::topo_str()
{
    const Topo o = topology([](const int l) { return l != 0; });
    const Topo i = topology([](const int l) { return l == 1; });
    return fmt::format("O {}, I {}{}", topo_fmt(o), topo_fmt(i), o == i ? "" : " DIFFERENT");
}

std::string Growth3d::counts_str()
{
    size_t nv = 0, ne = 0, nf = 0, nt = 0;
    for (const Tuple& t : m_mesh.get_vertices()) nv += inO_v(t.vid(m_mesh));
    for (const auto& [a, b] : all_edges()) ne += inO_e(a, b);
    for (const F3& f : all_faces()) nf += inO_f(f);
    for (const size_t tid : all_tids()) nt += inO_t(tid);
    return fmt::format("O holds {} vertices, {} edges, {} faces, {} tets", nv, ne, nf, nt);
}

void Growth3d::write_cells(
    const std::string& path,
    const std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>>& cells)
{
    std::map<size_t, size_t> idx;
    std::vector<size_t> vids;
    for (const Tuple& t : m_mesh.get_vertices()) {
        idx[t.vid(m_mesh)] = vids.size();
        vids.push_back(t.vid(m_mesh));
    }
    std::ofstream o(path);
    o << "<?xml version=\"1.0\"?>\n<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" "
         "byte_order=\"LittleEndian\">\n<UnstructuredGrid>\n";
    o << fmt::format(
        "<Piece NumberOfPoints=\"{}\" NumberOfCells=\"{}\">\n",
        vids.size(),
        cells.size());
    o << "<PointData Scalars=\"f\"><DataArray type=\"Float64\" Name=\"f\" format=\"ascii\">\n";
    for (const size_t v : vids) o << fmt::format("{:.17g}\n", dist(v));
    o << "</DataArray></PointData>\n<Points><DataArray type=\"Float64\" "
         "NumberOfComponents=\"3\" format=\"ascii\">\n";
    for (const size_t v : vids)
        o << fmt::format("{:.17g} {:.17g} {:.17g}\n", P(v)[0], P(v)[1], P(v)[2]);
    o << "</DataArray></Points>\n<Cells>\n<DataArray type=\"Int64\" Name=\"connectivity\" "
         "format=\"ascii\">\n";
    for (const auto& [vs, d] : cells) {
        for (const size_t v : vs) o << idx.at(v) << " ";
        o << "\n";
    }
    o << "</DataArray>\n<DataArray type=\"Int64\" Name=\"offsets\" format=\"ascii\">\n";
    size_t off = 0;
    for (const auto& [vs, d] : cells) o << (off += vs.size()) << "\n";
    o << "</DataArray>\n<DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">\n";
    const std::array<int, 5> vtk = {{0, 1, 3, 5, 10}};
    for (const auto& [vs, d] : cells) o << vtk[vs.size()] << "\n";
    o << "</DataArray>\n</Cells>\n<CellData Scalars=\"band\">\n";
    const std::array<const char*, 4> names = {{"band", "forbidden", "dim", "band_id"}};
    for (int k = 0; k < 4; ++k) {
        o << fmt::format("<DataArray type=\"Int32\" Name=\"{}\" format=\"ascii\">\n", names[k]);
        for (const auto& [vs, d] : cells) o << d[size_t(k)] << "\n";
        o << "</DataArray>\n";
    }
    o << "<DataArray type=\"Int32\" Name=\"feature\" format=\"ascii\">\n";
    for (const auto& [vs, d] : cells) {
        o << (vs.size() == 1   ? feature_v(vs[0])
              : vs.size() == 2 ? feature_e(vs[0], vs[1])
              : vs.size() == 3 ? feature_f({{vs[0], vs[1], vs[2]}})
                               : feature_t(tid_of(tkey({{vs[0], vs[1], vs[2], vs[3]}}))))
          << "\n";
    }
    o << "</DataArray>\n";
    o << "</CellData>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
}

void Growth3d::frame(const std::string& path, const bool whole)
{
    std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>> cells;
    std::set<std::vector<size_t>> on_O_tet; // the faces, edges and vertices of O's tets
    for (const size_t tid : all_tids()) {
        const int l = m_mesh.m_tet_attribute[tid].label;
        const T4 vs = sorted_tet(tid);
        if (l != 0) {
            for (unsigned mask = 1; mask + 1 < 16u; ++mask) {
                std::vector<size_t> u;
                for (size_t a = 0; a < 4; ++a) {
                    if (mask & (1u << a)) u.push_back(vs[a]);
                }
                on_O_tet.insert(u);
            }
        }
        if (whole || l != 0) {
            const T4 o = m_mesh.oriented_tet_vids(tid); // positively oriented when the mesh is
            cells.push_back(
                {{o[0], o[1], o[2], o[3]}, {{l, allowed_tet(tid) ? 0 : 1, 3, int(l != 0)}}});
        }
    }
    const auto keep = [&](const std::vector<size_t>& s, const int l, const bool allowed) {
        if (l != 0) return !on_O_tet.count(s);
        return whole && !allowed;
    };
    for (const F3& f : all_faces()) {
        const int l = m_mesh.m_face_extra[fid_of(f)].label;
        const std::vector<size_t> s{f[0], f[1], f[2]};
        const bool a = allowed_face(f);
        if (keep(s, l, a)) cells.push_back({s, {{l, a ? 0 : 1, 2, int(l != 0)}}});
    }
    for (const auto& [x, y] : all_edges()) {
        const int l = m_mesh.m_edge_attribute[eid_of(x, y)].label;
        const std::vector<size_t> s{x, y};
        const bool a = allowed_edge(x, y);
        if (keep(s, l, a)) cells.push_back({s, {{l, a ? 0 : 1, 1, int(l != 0)}}});
    }
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        const int l = m_mesh.m_vertex_extra[v].label;
        const bool a = allowed_vertex(v);
        if (keep({v}, l, a)) cells.push_back({{v}, {{l, a ? 0 : 1, 0, int(l != 0)}}});
    }
    write_cells(path, cells);
}

void Growth3d::band_frame(const int round)
{
    if (!m_frames) return;
    const std::string p = fmt::format("{}_grow_r{:03d}.vtu", m_out, round);
    frame(p, false);
    m_band_frames.push_back(p.substr(p.find_last_of("/\\") + 1));
    std::ofstream f(m_out + "_grow_band.pvd");
    f << "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\" "
         "byte_order=\"LittleEndian\">\n  <Collection>\n";
    for (size_t i = 0; i < m_band_frames.size(); ++i) {
        f << fmt::format(
            "    <DataSet timestep=\"{}\" group=\"\" part=\"0\" file=\"{}\"/>\n",
            i,
            m_band_frames[i]);
    }
    f << "  </Collection>\n</VTKFile>\n";
}

// The tracked features of the input, each with its simplex counts and permission (the
// number is the "feature" cell value of the frames); a forbidden name that names no feature is
// an error. As 2D's.
std::vector<std::array<size_t, 4>> Growth3d::feature_counts()
{
    std::vector<std::array<size_t, 4>> c;
    const auto add = [&](const int id, const int d) {
        if (c.size() <= size_t(id)) c.resize(size_t(id) + 1, {{0, 0, 0, 0}});
        ++c[size_t(id)][size_t(d)];
    };
    for (const size_t tid : all_tids()) add(feature_t(tid), 3);
    for (const F3& f : all_faces()) add(feature_f(f), 2);
    for (const auto& [a, b] : all_edges()) add(feature_e(a, b), 1);
    for (const Tuple& t : m_mesh.get_vertices()) add(feature_v(t.vid(m_mesh)), 0);
    c.resize(m_tfs.names.size(), {{0, 0, 0, 0}});
    return c;
}

std::string Growth3d::features_json(const std::vector<std::array<size_t, 4>>& c)
{
    std::string s;
    for (size_t i = 0; i < m_tfs.names.size(); ++i) {
        s += fmt::format(
            "{}{{\"id\": {}, \"name\": \"{}\", \"dim\": {}, \"vertices\": {}, \"edges\": {}, "
            "\"faces\": {}, \"tets\": {}, \"forbidden\": [{}]}}",
            i == 0 ? "" : ",\n",
            i,
            m_tfs.names[i],
            m_tfs.dims[i],
            c[i][0],
            c[i][1],
            c[i][2],
            c[i][3],
            int(m_forbidden[i]));
    }
    return "[\n" + s + "\n]\n";
}

// The round's log after R3: the front's f / delta, edge length / (l s), the worst AMIPS, and
// the simplices of O (of I) with a face outside O (outside I), which must be none. As 2D's.
std::string Growth3d::remesh_state()
{
    double fmin = std::numeric_limits<double>::infinity(), fmax = -fmin, lmin = fmin, lmax = -fmin,
           qmax = 0.;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!on_front(v)) continue;
        fmin = std::min(fmin, dist(v) / m_delta);
        fmax = std::max(fmax, dist(v) / m_delta);
    }
    size_t open = 0;
    const auto lab_v = [&](const size_t v) { return m_mesh.m_vertex_extra[v].label; };
    const auto lab_e = [&](const size_t a, const size_t b) {
        return m_mesh.m_edge_attribute[eid_of(a, b)].label;
    };
    const auto lab_f = [&](const F3& f) { return m_mesh.m_face_extra[fid_of(f)].label; };
    // a face of a simplex with label l: in O if l != 0, in I if l == 1
    const auto under = [](const int l, const int lf) {
        return l == 0 || (lf != 0 && (l != 1 || lf == 1));
    };
    for (const E2& ab : all_edges()) {
        const double r = (P(ab[0]) - P(ab[1])).norm() / (m_mesh.m_params.l * sizing(ab[0], ab[1]));
        lmin = std::min(lmin, r);
        lmax = std::max(lmax, r);
        const int l = lab_e(ab[0], ab[1]);
        open += !under(l, lab_v(ab[0])) || !under(l, lab_v(ab[1]));
    }
    for (const F3& f : all_faces()) {
        const int l = lab_f(f);
        for (const auto& [x, y] : edges_of_face(f)) open += !under(l, lab_e(x, y));
    }
    for (const size_t tid : all_tids()) {
        qmax =
            std::max(qmax, std::cbrt(m_mesh.get_quality(m_mesh.oriented_tet_vids(tid)))); // AMIPS
        const int l = m_mesh.m_tet_attribute[tid].label;
        for (const F3& f : faces_of(sorted_tet(tid))) open += !under(l, lab_f(f));
    }
    return fmt::format(
        "front f/delta {:.4f} to {:.4f}, edge length / (l s) {:.4g} to {:.4g}, worst AMIPS "
        "{:.4g}, simplices of O or of I with a face outside it {} (must be 0)",
        fmin,
        fmax,
        lmin,
        lmax,
        qmax,
        open);
}

void Growth3d::log_folds(const size_t rnd, const char* when, const bool at_growth)
{
    std::vector<std::array<size_t, 3>> ff;
    const size_t nfold = m_mesh.count_folds(&ff, true).folds;
    std::vector<E2> fe;
    for (size_t i = 0; i + 1 < ff.size(); i += 2) {
        std::vector<size_t> c;
        for (const size_t v : ff[i])
            if (std::find(ff[i + 1].begin(), ff[i + 1].end(), v) != ff[i + 1].end()) c.push_back(v);
        if (c.size() == 2) fe.push_back(ekey(c[0], c[1]));
    }
    const auto X = [&](const size_t v) -> Eigen::Vector3d {
        return m_mesh.m_vertex_attribute[v].m_posf;
    };
    std::vector<std::array<size_t, 3>> ftri;
    std::vector<E2> fseg;
    std::vector<size_t> fpt;
    if (!fe.empty()) {
        for (const size_t tid : all_tids())
            if (!allowed_tet(tid))
                for (const F3& f : faces_of(sorted_tet(tid))) ftri.push_back(f);
        for (const F3& f : all_faces())
            if (!allowed_face(f)) ftri.push_back(f);
        for (const E2& e : all_edges())
            if (!allowed_edge(e[0], e[1])) fseg.push_back(e);
        for (const Tuple& t : m_mesh.get_vertices())
            if (!allowed_vertex(t.vid(m_mesh))) fpt.push_back(t.vid(m_mesh));
    }
    size_t far = 0, fresh = 0;
    for (const E2& e : fe) {
        const Eigen::Vector3d q = 0.5 * (X(e[0]) + X(e[1]));
        double d = std::numeric_limits<double>::infinity();
        for (const auto& f : ftri)
            d = std::min(d, (closest_on_triangle(q, X(f[0]), X(f[1]), X(f[2])) - q).norm());
        for (const E2& g : fseg)
            d = std::min(d, (closest_on_triangle(q, X(g[0]), X(g[1]), X(g[1])) - q).norm());
        for (const size_t v : fpt) d = std::min(d, (X(v) - q).norm());
        far += d > 2 * m_l_term;
        fresh += !m_folds_after_growth.count(e);
    }
    if (at_growth) m_folds_after_growth = std::set<E2>(fe.begin(), fe.end());
    size_t nfront = 0, nin = 0, nfail = 0;
    std::string fail_list;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!on_front(v)) continue;
        ++nfront;
        nin += vf(v).side == grow_exact::Side::Inside;
        const bool by = beyond(v) && !fixed_input_vertex(v);
        const bool gd = !by && !fixed_input_vertex(v) && breaks_c(v);
        if (by || gd) {
            ++nfail;
            if (fail_list.size() < 600)
                fail_list += fmt::format(
                    " [v{} at {:.4g} {:.4g} {:.4g}: {}{}]",
                    v,
                    m_mesh.m_vertex_attribute[v].m_posf[0],
                    m_mesh.m_vertex_attribute[v].m_posf[1],
                    m_mesh.m_vertex_attribute[v].m_posf[2],
                    by ? "beyond" : "gap cut due",
                    vf(v).side == grow_exact::Side::Inside ? ", inside" : "");
        }
    }
    logger().info(
        "\t[grow] round {} NOFOLD {}: fold edges {} (pairs {}), farther than 2 l from the "
        "forbidden simplices {}, not fold edges after this round's Growth phase {}; front "
        "vertices {}, inside {}, failing the exit test {}:{}",
        rnd,
        when,
        nfold,
        fe.size(),
        far,
        at_growth ? std::string("-") : std::to_string(fresh),
        nfront,
        nin,
        nfail,
        fail_list);
}

void Growth3d::log_round()
{
    const size_t forbidden_now = forbidden_in_O();
    m_forbidden_max = std::max(m_forbidden_max, forbidden_now);
    // The topology of O and I (topo_str()) is logged once, at the start, not each round. Why: it
    // feeds the log only, and each round it took 8 to 11 % of a run.
    logger().info(
        "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
        "{} nothing to take; {} gap cuts, splits of edges {}; breaking simplices not smaller "
        "than l left when the take runs {} (summed over the takes); metric cuts {}; claimed "
        "simplices outside D(s) {} (must be 0); claimed tets with a face their band forbids "
        "{} (must be 0); "
        "{}; tets not positively oriented after the batches: {}; round {:.3f} s, total "
        "{:.3f} s",
        m_round,
        m_F.size(),
        m_batches,
        m_st.n_claimed,
        m_st.simplices,
        m_st.n_nothing,
        m_st.passes,
        m_st.split_e,
        m_st.left,
        m_st.cuts,
        m_st.outside_D,
        forbidden_now,
        counts_str(),
        m_stopped ? "SOME (see above)" : "none",
        elapsed() - m_t_round,
        elapsed());
    {
        // Log only: where the round's time goes.
        const double pass_time = m_rs.t_a + m_rs.t_b + m_rs.t_c + m_rs.t_smooth;
        logger().info(
            "\t[grow] round {} time (s): growth {:.3f} (R1 search 0.000, R2 search 0.000, "
            "crease 0.000, c(t) integrals 0.000, face hold 0.000, rest {:.3f}); exit check "
            "{:.3f}; R3 {:.3f} (split {:.3f}, collapse {:.3f}, quality step 0.000, swap "
            "{:.3f}, smooth {:.3f}, rest {:.3f}); round {:.3f}; tets at the end {}",
            m_round,
            m_time_grow,
            m_time_grow,
            m_time_exit,
            m_t_r3,
            m_rs.t_a,
            m_rs.t_b,
            m_rs.t_c,
            m_rs.t_smooth,
            m_t_r3 - pass_time,
            elapsed() - m_t_round,
            m_mesh.get_tets().size());
    }
    {
        logger().info(
            "\t[grow] round {} (R1 and R2): takes from queue1 {}, of them after a "
            "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
            "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
            "simplex still broke (C) with size >= l_k after the pass {}; vertices breaking "
            "(C) again after their own restoring take (wait for the next round) 0",
            m_round,
            m_q1_takes,
            m_q1_after_q2,
            m_q2_pushed.size(),
            m_q2_no_restore.size(),
            m_q2_takes,
            m_st.passes,
            m_st.no_take);
    }
    {
        size_t untested = 0;
        std::string per;
        for (const auto& [f, k] : m_rs.env_untested) {
            untested += k;
            per += fmt::format("{} {}: {}", per.empty() ? " (" : ",", m_tfs.names[size_t(f)], k);
        }
        if (!per.empty()) per += ")";
        logger().info(
            "\t[grow] round {} (R3): R3a length splits {}, split attempts "
            "refused for a front vertex newly breaking (C) 0; R3b length collapses {}, edges "
            "still shorter than 4/5 l s {}, refused by the loop's rules (over the pass, per "
            "try): vertex of O on no edge of O {}, vertex of O's substructure off it {}, at a "
            "point of it {}, where it would not be kept {}, a new front face off the tolerance "
            "band {}, link condition of O {}, the same rules read for I {}, b newly on the "
            "front off the level set {}, Rule "
            "V 0, a new tet flat {}, a front vertex newly breaking (C) 0; R3c swaps of edges "
            "{}, of faces {}, refused: the removed edge off a tracked surface of stored order "
            "other than 0 or on the box, or between two tracked faces of unlike tags {}, in "
            "O's substructure {}, in I's {}, a front vertex newly "
            "breaking (C) 0; front vertices "
            "breaking (C) with size >= l_k after R3 {}; vertices whose (C) state as R3 kept it "
            "disagrees with a fresh reading 0 (must be 0); tracked curve edges, the wall left "
            "out, {}, tracked surface faces, the wall left out, {}, not tested by the held "
            "collapse {}{}; worst AMIPS where R3 starts {:.4g}, after R3a {:.4g}, after R3b "
            "{:.4g}, after R3c {:.4g}; {}; R3 {:.3f} s, R3a {:.3f} s, R3b {:.3f} s, R3c {:.3f} "
            "s",
            m_round,
            m_rs.splits,
            m_rs.collapses,
            m_rs.short_left,
            m_rs.c_o_alone,
            m_rs.c_off_o,
            m_rs.c_o_branch,
            m_rs.c_o_bend,
            m_rs.c_band,
            m_rs.c_o_link,
            m_rs.c_i,
            m_rs.c_join,
            m_rs.c_flat,
            m_rs.swaps,
            m_rs.face_swaps,
            m_rs.s_tracked,
            m_rs.s_o,
            m_rs.s_i,
            m_rs.c_after,
            m_rs.env_edges,
            m_rs.env_faces,
            untested,
            per,
            m_rs.q_start,
            m_rs.q_a,
            m_rs.q_b,
            m_rs.q_c,
            remesh_state(),
            m_t_r3,
            m_rs.t_a,
            m_rs.t_b,
            m_rs.t_c);
    }
    {
        // A claim writes only simplices not in O, so this stays 0.
        if (m_claimed_twice > 0) {
            std::array<size_t, 4> n{{0, 0, 0, 0}};
            for (const Tuple& t : m_mesh.get_vertices()) n[0] += inO_v(t.vid(m_mesh));
            for (const auto& [a, b] : all_edges()) n[1] += inO_e(a, b);
            for (const F3& f : all_faces()) n[2] += inO_f(f);
            for (const size_t tid : all_tids()) n[3] += inO_t(tid);
            logger().info(
                "\t[grow] round {} bands: band 1 holds {} vertices, {} edges, {} faces, {} "
                "tets; simplices of O with no band 0; claims of a simplex already in a band {}",
                m_round,
                n[0],
                n[1],
                n[2],
                n[3],
                m_claimed_twice);
        }
    }
}

// The count at the end: vertices un-rounded, and tets inverted in double positions (what the output
// holds).
void Growth3d::log_end()
{
    {
        size_t unr = 0, dinv = 0;
        for (const size_t v : m_mesh.all_vertex_ids())
            unr += !m_mesh.m_vertex_attribute[v].m_is_rounded;
        for (const Tuple& t : m_mesh.get_tets()) dinv += m_mesh.is_inverted_f(t);
        logger().info(
            "\t[grow] at the end: vertices un-rounded {}, tets inverted in double positions {}",
            unr,
            dinv);
    }
    // Log only: where O touches itself at the end: Lk_O(x) not empty and neither a 2-ball nor a
    // 2-sphere (by the manifold rule only at vertices of I_{<k}); a simplex at x that a tag
    // forbids; and whether each vertex of I_{<k} has its whole star in O.
    {
        const auto forb_in_star = [&](const size_t x) {
            bool r = !allowed_vertex(x);
            for (const size_t y : link(x)) r = r || !allowed_edge(x, y);
            for (const F3& f : faces_at(x)) r = r || !allowed_face(f);
            for (const size_t t : tids_at(x)) r = r || !allowed_tet(t);
            return r;
        };
        size_t n_touch = 0, touch_low = 0, touch_forb = 0, n_low = 0, open = 0, open_forb = 0,
               open_allowed = 0;
        for (const Tuple& tv : m_mesh.get_vertices()) {
            const size_t x = tv.vid(m_mesh);
            if (!inO_v(x)) continue;
            const bool low = low_v(x);
            if (low) {
                ++n_low;
                bool whole = true, left = false; // left: an allowed tet at x not in O
                for (const size_t t : tids_at(x)) {
                    whole = whole && inO_t(t);
                    left = left || (!inO_t(t) && allowed_tet(t));
                }
                open += !whole;
                open_forb += !whole && forb_in_star(x);
                open_allowed += left;
            }
            if (link_shape(x, LabelState{}) != 2) continue;
            const bool forb = forb_in_star(x);
            ++n_touch;
            touch_low += low;
            touch_forb += forb;
            logger().info(
                "\t[grow] LINKS touch: vertex {} at ({:.6g}, {:.6g}, {:.6g}), in I_{{<k}} {}, a "
                "forbidden simplex in its star {}",
                x,
                P(x)[0],
                P(x)[1],
                P(x)[2],
                low ? "yes" : "no",
                forb ? "yes" : "no");
        }
        logger().info(
            "\t[grow] LINKS end: O touches itself at {} vertices, in I_{{<k}} {}, with a forbidden "
            "simplex in the star {}; vertices of I_{{<k}} {}, star not wholly in O {}, of them "
            "with a forbidden simplex in the star {}, with an allowed tet at it not in O {}; fold "
            "edges {}",
            n_touch,
            touch_low,
            touch_forb,
            n_low,
            open,
            open_forb,
            open_allowed,
            m_mesh.count_folds(nullptr, true).folds);
        logger().info(
            "\t[grow] LINKS run: refused by the manifold rule (links) at an edge with both ends in "
            "I_{{<k}}: claims {}, give-ups {}",
            m_refused_at_edge[0],
            m_refused_at_edge[1]);
    }
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; {} gap cuts, splits "
        "of edges {}; breaking simplices not smaller than l left when the take runs, in the last "
        "round {}; metric cuts {}; claimed simplices outside D(s) {} (must be 0); claimed "
        "tets with a face their band forbids at the start {}, the most after a round {} (must be "
        "0); shortest edge of O {:.4g} l_k, with an end in O {:.4g} l_k; total {:.3f} s",
        m_converged ? "converged"
        : m_stopped ? "stopped"
                    : "round cap",
        m_converged || m_stopped ? m_round : m_max_rounds,
        m_run_st.simplices,
        m_run_st.passes,
        m_run_st.split_e,
        m_left_last,
        m_run_st.cuts,
        m_run_st.outside_D,
        m_forbidden_start,
        m_forbidden_max,
        short_o,
        short_at_o,
        elapsed());
}

} // namespace wmtk::components::topological_offset
