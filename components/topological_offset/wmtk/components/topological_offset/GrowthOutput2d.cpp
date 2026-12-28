#include "Growth2d.hpp"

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

// Log only: the distance of p to the segment (a, b), for the distance of a fold vertex to the
// forbidden simplices.
double nf_dist_seg(const Eigen::Vector2d& p, const Eigen::Vector2d& a, const Eigen::Vector2d& b)
{
    const Eigen::Vector2d d = b - a;
    const double l2 = d.squaredNorm();
    const double t = l2 > 0 ? std::clamp((p - a).dot(d) / l2, 0., 1.) : 0.;
    return (a + t * d - p).norm();
}

} // namespace

namespace wmtk::components::topological_offset {

void Growth2d::od_ev(const std::string& what)
{
    if (!m_od_o.is_open()) return;
    std::vector<char> seen(m_od_f.size(), 0);
    std::set<size_t> vs;
    std::string b = fmt::format(
        "F {} {} {} {} {} {}\n",
        m_od_round,
        m_od_queue,
        m_od_pass,
        m_od_op,
        m_od_s,
        what);
    for (const Tuple& ft : m_mesh.get_faces()) {
        const size_t f = ft.fid(m_mesh);
        const auto t = m_mesh.oriented_tri_vids(f);
        if (f >= m_od_f.size()) m_od_f.resize(f + 1, {{0, 0, 0, -1}}), seen.resize(f + 1, 0);
        seen[f] = 1;
        const std::array<long, 4> x{
            {long(t[0]), long(t[1]), long(t[2]), long(m_mesh.m_face_extra[f].label)}};
        for (const size_t v : t) {
            if (v >= m_od_v.size()) m_od_v.resize(v + 1, {{1e300, 1e300}});
            if (m_od_v[v][0] != P(v).x() || m_od_v[v][1] != P(v).y()) vs.insert(v);
        }
        if (m_od_f[f] == x) continue;
        m_od_f[f] = x;
        b += fmt::format("+ {} {} {} {} {}\n", f, x[0], x[1], x[2], x[3]);
    }
    for (size_t f = 0; f < m_od_f.size(); ++f)
        if (!seen[f] && m_od_f[f][3] >= 0) m_od_f[f][3] = -1, b += fmt::format("- {}\n", f);
    for (const size_t v : vs) {
        m_od_v[v] = {{P(v).x(), P(v).y()}};
        b += fmt::format(
            "V {} {:.17g} {:.17g} {:.9g}\n",
            v,
            P(v).x(),
            P(v).y(),
            (std::sqrt(f2(v).to_double()) - m_delta) / m_tol);
    }
    if (m_kc_on || m_kc_buf) {
        m_kc_dump += b;
        return;
    }
    m_od_o << b;
    if (what != "start") return;
    std::set<size_t> in; // the vertices of I's triangles and edges
    for (const Tuple& ft : m_mesh.get_faces())
        if (m_mesh.m_face_extra[ft.fid(m_mesh)].label == 1)
            for (const size_t v : m_mesh.oriented_tri_vids(ft)) in.insert(v);
    for (const Tuple& e : m_mesh.get_edges()) {
        const size_t a = e.vid(m_mesh), c = e.switch_vertex(m_mesh).vid(m_mesh);
        if (m_mesh.m_edge_extra[e.eid(m_mesh)].label != 1) continue;
        const auto fs = m_mesh.get_incident_fids_for_edge(a, c);
        if (std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
                return m_mesh.m_face_extra[f].label == 1;
            }))
            continue;
        in.insert(a), in.insert(c);
        m_od_o << fmt::format("I {} {}\n", a, c);
    }
    for (const Tuple& v : m_mesh.get_vertices())
        if (m_mesh.m_vertex_extra[v.vid(m_mesh)].label == 1 && !in.count(v.vid(m_mesh)))
            m_od_o << fmt::format("I {}\n", v.vid(m_mesh));
}

// The shortest edge in units of l_k: of O, and of the edges
// with an end in O (O and the gaps at it).
std::pair<double, double> Growth2d::shortest_edges()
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

// Topology of a set of simplices that need not be closed: its order complex (the chains of
// its face poset), which has the homotopy type of the set's open cells when the rest is
// closed and is the subdivided complex when the set is closed. (components, Euler
// characteristic), O against I each round. Without self-touch every claim keeps O's topology
// (DESIGN.md, the cone condition, PROVEN), so the two agree; with it, a merge changes it.
// member(label) of each simplex.
std::pair<size_t, long long> Growth2d::topology(const std::function<bool(int)>& member)
{
    std::map<std::vector<size_t>, size_t> node;
    const auto key = [](std::vector<size_t> s) {
        std::sort(s.begin(), s.end());
        return s;
    };
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (member(m_mesh.m_vertex_extra[v].label)) node.emplace(key({v}), node.size());
    }
    for (const auto& [a, b] : all_edges()) {
        if (member(m_mesh.m_edge_extra[eid_of(a, b)].label)) node.emplace(key({a, b}), node.size());
    }
    for (const size_t fid : all_fids()) {
        const auto vs = m_mesh.oriented_tri_vids(fid);
        if (member(m_mesh.m_face_extra[fid].label))
            node.emplace(key({vs[0], vs[1], vs[2]}), node.size());
    }
    std::vector<size_t> parent(node.size());
    std::iota(parent.begin(), parent.end(), 0);
    const std::function<size_t(size_t)> find = [&](size_t i) {
        while (parent[i] != i) i = parent[i] = parent[parent[i]];
        return i;
    };
    int64_t arcs = 0, chains = 0;
    const auto has = [&](const std::vector<size_t>& s) {
        const auto it = node.find(s);
        return it == node.end() ? size_t(-1) : it->second;
    };
    for (const auto& [s, i] : node) {
        if (s.size() == 1) continue;
        // the faces of s in the set
        std::vector<std::vector<size_t>> sub;
        for (size_t a = 0; a < s.size(); ++a) sub.push_back({s[a]});
        if (s.size() == 3) {
            for (size_t a = 0; a < 3; ++a) {
                for (size_t b = a + 1; b < 3; ++b) sub.push_back({s[a], s[b]});
            }
        }
        for (const auto& u : sub) {
            const size_t j = has(u);
            if (j == size_t(-1)) continue;
            ++arcs;
            parent[find(i)] = find(j);
            if (u.size() == 2) {
                for (const size_t w : u) {
                    if (has({w}) != size_t(-1)) ++chains;
                }
            }
        }
    }
    std::set<size_t> roots;
    for (size_t i = 0; i < node.size(); ++i) roots.insert(find(i));
    const int64_t chi = int64_t(node.size()) - arcs + chains;
    return std::make_pair(roots.size(), chi);
}

// O against I.
std::string Growth2d::topo_str()
{
    const auto o = topology([](const int l) { return l != 0; });
    const auto i = topology([](const int l) { return l == 1; });
    return fmt::format(
        "O ({}, {}), I ({}, {}){}",
        o.first,
        o.second,
        i.first,
        i.second,
        o == i ? "" : " DIFFERENT");
}

std::string Growth2d::counts_str()
{
    size_t nv = 0, ne = 0, nf = 0;
    for (const Tuple& t : m_mesh.get_vertices()) nv += inO_v(t.vid(m_mesh));
    for (const auto& [a, b] : all_edges()) ne += inO_e(a, b);
    for (const size_t fid : all_fids()) nf += inO_f(fid);
    return fmt::format("O holds {} vertices, {} edges, {} faces", nv, ne, nf);
}

void Growth2d::write_cells(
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
         "NumberOfComponents=\"3\" "
         "format=\"ascii\">\n";
    for (const size_t v : vids) o << fmt::format("{:.17g} {:.17g} 0\n", P(v)[0], P(v)[1]);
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
    for (const auto& [vs, d] : cells) o << (vs.size() == 1 ? 1 : vs.size() == 2 ? 3 : 5) << "\n";
    o << "</DataArray>\n</Cells>\n<CellData Scalars=\"band\">\n";
    const std::array<const char*, 4> names = {{"band", "forbidden", "dim", "band_id"}};
    for (int k = 0; k < 4; ++k) {
        o << fmt::format("<DataArray type=\"Int32\" Name=\"{}\" format=\"ascii\">\n", names[k]);
        for (const auto& [vs, d] : cells) o << d[k] << "\n";
        o << "</DataArray>\n";
    }
    o << "<DataArray type=\"Int32\" Name=\"feature\" format=\"ascii\">\n";
    for (const auto& [vs, d] : cells) {
        o << (vs.size() == 1   ? feature_v(vs[0])
              : vs.size() == 2 ? feature_e(vs[0], vs[1])
                               : feature_f(fid_of(vs[0], vs[1], vs[2])))
          << "\n";
    }
    o << "</DataArray>\n";
    o << "</CellData>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
}

// whole: every simplex; else O's alone. band_id: 1 in O, 0 off O.
void Growth2d::frame(const std::string& path, const bool whole)
{
    std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>> cells;
    for (const size_t fid : all_fids()) {
        const auto vs = m_mesh.oriented_tri_vids(fid);
        const int l = m_mesh.m_face_extra[fid].label;
        if (whole || l != 0)
            cells.push_back(
                {{vs[0], vs[1], vs[2]}, {{l, allowed_face(fid) ? 0 : 1, 2, int(l != 0)}}});
    }
    for (const auto& [a, b] : all_edges()) {
        const int l = m_mesh.m_edge_extra[eid_of(a, b)].label;
        if (whole || l != 0)
            cells.push_back({{a, b}, {{l, allowed_edge(a, b) ? 0 : 1, 1, int(l != 0)}}});
    }
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        const int l = m_mesh.m_vertex_extra[v].label;
        if (whole || l != 0)
            cells.push_back({{v}, {{l, allowed_vertex(v) ? 0 : 1, 0, int(l != 0)}}});
    }
    write_cells(path, cells);
}

void Growth2d::band_frame(const int round)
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
// an error, so a misspelt name cannot leave everything allowed.
std::vector<std::array<size_t, 3>> Growth2d::feature_counts()
{
    std::vector<std::array<size_t, 3>> c;
    const auto add = [&](const int id, const int d) {
        if (c.size() <= size_t(id)) c.resize(size_t(id) + 1, {{0, 0, 0}});
        ++c[size_t(id)][size_t(d)];
    };
    for (const size_t fid : all_fids()) add(feature_f(fid), 2);
    for (const auto& [a, b] : all_edges()) add(feature_e(a, b), 1);
    for (const Tuple& t : m_mesh.get_vertices()) add(feature_v(t.vid(m_mesh)), 0);
    c.resize(m_tfs.names.size(), {{0, 0, 0}});
    return c;
}

std::string Growth2d::features_json(const std::vector<std::array<size_t, 3>>& c)
{
    std::string s;
    for (size_t i = 0; i < m_tfs.names.size(); ++i) {
        s += fmt::format(
            "{}{{\"id\": {}, \"name\": \"{}\", \"dim\": {}, \"vertices\": {}, \"edges\": {}, "
            "\"faces\": {}, \"forbidden\": [{}]}}",
            i == 0 ? "" : ",\n",
            i,
            m_tfs.names[i],
            m_tfs.dims[i],
            c[i][0],
            c[i][1],
            c[i][2],
            int(m_forbidden[i]));
    }
    return "[\n" + s + "\n]\n";
}

// The round's log after R3: the front's f / delta, edge length / (l s), the worst AMIPS,
// and the simplices of O (of I) with a face outside O (outside I), which must be none.
std::string Growth2d::remesh_state()
{
    double fmin = std::numeric_limits<double>::infinity(), fmax = -fmin, lmin = fmin, lmax = -fmin,
           qmax = 0.;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!on_front(v)) continue;
        const double r = dist_at(P(v)) / m_delta;
        fmin = std::min(fmin, r);
        fmax = std::max(fmax, r);
    }
    size_t open = 0;
    const auto lab_v = [&](const size_t v) { return m_mesh.m_vertex_extra[v].label; };
    const auto lab_e = [&](const size_t a, const size_t b) {
        return m_mesh.m_edge_extra[eid_of(a, b)].label;
    };
    // a face of a simplex with label l: in O if l != 0, in I if l == 1
    const auto under = [](const int l, const int lf) {
        return l == 0 || (lf != 0 && (l != 1 || lf == 1));
    };
    for (const auto& [a, b] : all_edges()) {
        const double r = (P(a) - P(b)).norm() / (m_mesh.m_params.l * sizing(a, b));
        lmin = std::min(lmin, r);
        lmax = std::max(lmax, r);
        const int l = lab_e(a, b);
        open += !under(l, lab_v(a)) || !under(l, lab_v(b));
    }
    for (const size_t fid : all_fids()) {
        const auto vs = m_mesh.oriented_tri_vids(fid);
        qmax = std::max(qmax, amips_q(vs));
        const int l = m_mesh.m_face_extra[fid].label;
        for (int j = 0; j < 3; ++j) {
            open += !under(l, lab_v(vs[j])) || !under(l, lab_e(vs[j], vs[(j + 1) % 3]));
        }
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

void Growth2d::nf_tally(const size_t rnd, const char* when, const bool at_growth)
{
    std::vector<size_t> fv;
    const size_t nfold = m_mesh.count_folds(&fv, true).folds;
    const auto X = [&](const size_t v) -> Eigen::Vector2d {
        return m_mesh.m_vertex_attribute[v].m_posf;
    };
    std::vector<std::array<size_t, 2>> fseg;
    std::vector<size_t> fpt;
    if (!fv.empty()) {
        for (const size_t fid : all_fids())
            if (!allowed_face(fid)) {
                const auto t = m_mesh.oriented_tri_vids(fid);
                for (int i = 0; i < 3; ++i) fseg.push_back({{t[i], t[(i + 1) % 3]}});
            }
        for (const auto& e : all_edges())
            if (!allowed_edge(e[0], e[1])) fseg.push_back(e);
        for (const Tuple& t : m_mesh.get_vertices())
            if (!allowed_vertex(t.vid(m_mesh))) fpt.push_back(t.vid(m_mesh));
    }
    size_t far = 0, fresh = 0;
    for (const size_t v : fv) {
        const Eigen::Vector2d q = X(v);
        double d = std::numeric_limits<double>::infinity();
        for (const auto& g : fseg) d = std::min(d, nf_dist_seg(q, X(g[0]), X(g[1])));
        for (const size_t w : fpt) d = std::min(d, (X(w) - q).norm());
        far += d > 2 * m_l_term;
        fresh += !m_nf_growth_folds.count(v);
    }
    if (at_growth) m_nf_growth_folds = std::set<size_t>(fv.begin(), fv.end());
    size_t nfront = 0, nin = 0, nfail = 0;
    std::string fail_list;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!on_front(v)) continue;
        ++nfront;
        nin += vf(v).side == grow_exact::Side::Inside;
        const bool by = beyond(v) && !held_i(v);
        const bool gd = !by && !held_i(v) && breaks_c(v);
        if (by || gd) {
            ++nfail;
            if (fail_list.size() < 600)
                fail_list += fmt::format(
                    " [v{} at {:.4g} {:.4g}: {}{}]",
                    v,
                    m_mesh.m_vertex_attribute[v].m_posf[0],
                    m_mesh.m_vertex_attribute[v].m_posf[1],
                    by ? "beyond" : "gap cut due",
                    vf(v).side == grow_exact::Side::Inside ? ", inside" : "");
        }
    }
    logger().info(
        "\t[grow] round {} NOFOLD {}: fold vertices {} (listed {}), farther than 2 l from the "
        "forbidden simplices {}, not fold vertices after this round's Growth phase {}; front "
        "vertices {}, inside {}, failing the exit test {}:{}",
        rnd,
        when,
        nfold,
        fv.size(),
        far,
        at_growth ? std::string("-") : std::to_string(fresh),
        nfront,
        nin,
        nfail,
        fail_list);
}

void Growth2d::log_round()
{
    const size_t forbidden_now = forbidden_in_O();
    m_forbidden_max = std::max(m_forbidden_max, forbidden_now);
    // The topology of O and I (topo_str()) is not in the round's line: it only feeds the log,
    // and computed in every round it took 8 to 11 % of a run (MEASURED, vertex convergence:
    // screw15_out, v05_input1_out, r2_sphere_convex_a). It is logged once, at the start.
    logger().info(
        "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
        "{} nothing to take; {} gap cuts, splits of edges {}; breaking simplices not smaller "
        "than l left when the take runs {} (summed over the takes); metric cuts {}; claimed "
        "simplices outside D(s) {} (must be 0); claimed triangles with a face their band "
        "forbids {} (must be 0); "
        "{}; triangles not positively oriented after the batches: {}; round {:.3f} s, total "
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
        logger().info(
            "\t[grow] round {} (R1 and R2): takes from queue1 {}, of them after a "
            "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
            "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
            "simplex still broke (C) with diameter >= l_k after the pass {}; vertices breaking "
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
        logger().info(
            "\t[grow] round {} (R3): R3a length splits {}, split "
            "attempts refused for a front vertex newly breaking (C) 0; R3b length "
            "collapses {}, edges still shorter than 4/5 l s {}, refused by the loop's rules "
            "(over the pass, per try): vertex of O on no edge of O {}, vertex of O's boundary "
            "or one-dimensional part off them {}, vertex of them with other than two of their "
            "edges {}, vertex of them where they are not straight 0, vertex of O's boundary "
            "whose new front edge leaves the tolerance band {}, link condition of O {}, the "
            "same rules read for I {}, b newly on the front off the level set {}, Rule V 0, a "
            "new triangle flat "
            "{}, a front vertex newly breaking (C) 0; R3c swaps {}, refused: O's boundary or "
            "one-dimensional part {}, I's {}, two tracked features {}, two labels {}, a new "
            "triangle "
            "flat {}, a front vertex newly breaking (C) 0; front vertices breaking (C) with "
            "diameter >= l_k after R3 {}; vertices whose (C) state as R3 kept it disagrees "
            "with a fresh reading 0 (must be 0); tracked curve edges, the wall left out, {}, "
            "not tested by the envelope {}{}; {}; R3 {:.3f} s, R3a, R3b and R3c alone {:.3f} "
            "s",
            m_round,
            m_rs.splits,
            m_rs.collapses,
            m_rs.short_left,
            m_rs.c_o_alone,
            m_rs.c_off_o,
            m_rs.c_o_branch,
            m_rs.c_band,
            m_rs.c_o_link,
            m_rs.c_i,
            m_rs.c_join,
            m_rs.c_flat,
            m_rs.swaps,
            m_rs.s_o,
            m_rs.s_i,
            m_rs.s_feature,
            m_rs.s_label,
            m_rs.s_flat,
            m_rs.c_after,
            m_rs.env_edges,
            [&] {
                size_t n = 0;
                for (const auto& [f, k] : m_rs.env_untested) n += k;
                return n;
            }(),
            [&] {
                std::string t;
                for (const auto& [f, k] : m_rs.env_untested)
                    t +=
                        fmt::format("{} {}: {}", t.empty() ? " (" : ",", m_tfs.names[size_t(f)], k);
                return t.empty() ? t : t + ")";
            }(),
            remesh_state(),
            m_t_r3,
            m_rs.t_passes);
    }
    {
        // A claim writes only simplices not in O (claim(), lk_after()), so this stays 0.
        if (m_in_two_bands > 0) {
            std::array<size_t, 3> n{{0, 0, 0}};
            for (const Tuple& t : m_mesh.get_vertices()) n[0] += inO_v(t.vid(m_mesh));
            for (const auto& [a, b] : all_edges()) n[1] += inO_e(a, b);
            for (const size_t fid : all_fids()) n[2] += inO_f(fid);
            logger().info(
                "\t[grow] round {} bands: band 1 holds {} vertices, {} edges, {} faces; "
                "simplices of O with no band 0; claims of a simplex already in a band {}",
                m_round,
                n[0],
                n[1],
                n[2],
                m_in_two_bands);
        }
    }
}

void Growth2d::log_end()
{
    // Task GD2D, log only: the run's sums and the end state
    logger().info(
        "\t[grow] GD2D run: Rule 1 (purity): take candidates dropped, edges {}, vertices {}; "
        "removed by give-ups, edges 0, vertices 0",
        m_run_st.gd_drop_e,
        m_run_st.gd_drop_v);
    // Rule 1 (purity) at the end: label-2 edges and vertices that are a face of no label-2
    // triangle. The front: the edges of O with a triangle not in O at them or on dOmega, as the
    // outside of the domain is forbidden. It is a 1-manifold when every vertex has 0 or 2 front
    // edges. The manifold rule (ball) at the end: vertices of O with a triangle of O whose Lk_O
    // fails the arc test.
    size_t imp_e = 0, imp_v = 0, nm_v = 0, arc_bad = 0;
    std::map<size_t, size_t> fdeg;
    for (const auto& [a, b] : all_edges()) {
        if (!inO_e(a, b)) continue;
        const std::vector<size_t> fs = m_mesh.get_incident_fids_for_edge(a, b);
        bool by2 = false, off = fs.size() == 1;
        for (const size_t f : fs) {
            by2 = by2 || m_mesh.m_face_extra[f].label == 2;
            off = off || !inO_f(f);
        }
        if (m_mesh.m_edge_extra[eid_of(a, b)].label == 2 && !by2) ++imp_e;
        if (off) {
            ++fdeg[a];
            ++fdeg[b];
        }
    }
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!inO_v(v)) continue;
        bool by2 = false, anyO = false;
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) {
            by2 = by2 || m_mesh.m_face_extra[f].label == 2;
            anyO = anyO || inO_f(f);
        }
        if (m_mesh.m_vertex_extra[v].label == 2 && !by2) ++imp_v;
        const GdLink lk = gd_link(v);
        const size_t d = fdeg.count(v) ? fdeg[v] : 0;
        nm_v += d != 0 && d != 2;
        if (!anyO) continue;
        std::set<GdE> D;
        for (const auto& [f, e] : lk)
            if (inO_f(f)) D.insert(e);
        if (!gd_arc(D, gd_circle(lk))) ++arc_bad;
    }
    logger().info(
        "\t[grow] GD2D end: label-2 edges a face of no label-2 triangle {}, label-2 vertices "
        "a face of no label-2 triangle {}; front vertices with a front edge count not 0 or 2 "
        "{}; vertices of O whose Lk_O fails the arc test {}",
        imp_e,
        imp_v,
        nm_v,
        arc_bad);
    { // Task LINKS2D, log only: the run's sums and the manifold rule (links) at the end
        for (size_t j = 0; j < 2; ++j)
            logger().info(
                "\t[grow] LINKS run {}: tested {}, made {}, refused: by the manifold rule (links) "
                "at s {}, at another vertex only {}, by the meeting set only {}",
                j == 0 ? "claims" : "give-ups",
                m_run_st.lk_op[j][0],
                m_run_st.lk_op[j][1],
                m_run_st.lk_op[j][2],
                m_run_st.lk_op[j][3],
                m_run_st.lk_op[j][4]);
        size_t r2_bad = 0;
        for (const Tuple& tv : m_mesh.get_vertices())
            r2_bad += inO_v(tv.vid(m_mesh)) && !lk_rule2(LkState(), tv.vid(m_mesh));
        logger().info(
            "\t[grow] LINKS end: vertices of O where the manifold rule (links) fails: {}",
            r2_bad);
        // Where O touches itself at the end (main.tex, sec:onedim, Touches): Lk_{O_k}(x) non-empty
        // and neither an arc nor the circle. A forbidden simplex in St(x): x, an edge or a triangle
        // at x that a tagged object forbids to x's band. And the vertices of I_{<k} whose closed
        // star is not wholly in O; an allowed triangle left out there must be smaller than l_k.
        const auto forb_in_star = [&](const size_t x) {
            bool r = !allowed_vertex(x);
            for (const size_t y : link(x)) r = r || !allowed_edge(x, y);
            for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(x)) r = r || !allowed_face(f);
            return r;
        };
        size_t n_touch = 0, touch_low = 0, touch_forb = 0, n_low = 0, open = 0, open_forb = 0,
               open_allowed = 0;
        double open_size = 0; // the largest such triangle's inscribed disk's diameter
        for (const Tuple& tv : m_mesh.get_vertices()) {
            const size_t x = tv.vid(m_mesh);
            if (!inO_v(x)) continue;
            const bool low = low_v(x);
            if (low) {
                ++n_low;
                bool whole = true, left = false; // left: an allowed triangle at x not in O
                for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(x)) {
                    whole = whole && inO_f(f);
                    if (inO_f(f) || !allowed_face(f)) continue;
                    left = true;
                    const auto t = m_mesh.oriented_tri_vids(f);
                    const Vector2d u = P(t[1]) - P(t[0]), w = P(t[2]) - P(t[0]);
                    const double perim = u.norm() + w.norm() + (u - w).norm();
                    open_size =
                        std::max(open_size, 2.0 * std::abs(u.x() * w.y() - u.y() * w.x()) / perim);
                }
                open_allowed += left;
                if (!whole) {
                    ++open;
                    open_forb += forb_in_star(x);
                }
            }
            if (lk_shape(LkState(), x) != 2) continue;
            const bool forb = forb_in_star(x);
            ++n_touch;
            touch_low += low;
            touch_forb += forb;
            logger().info(
                "\t[grow] LINKS touch: vertex {} at ({:.6g}, {:.6g}), in I_{{<k}} {}, a forbidden "
                "simplex in its star {}",
                x,
                P(x).x(),
                P(x).y(),
                low ? "yes" : "no",
                forb ? "yes" : "no");
        }
        logger().info(
            "\t[grow] LINKS end: O touches itself at {} vertices, in I_{{<k}} {}, with a forbidden "
            "simplex in the star {}; vertices of I_{{<k}} {}, star not wholly in O {}, of them "
            "with a "
            "forbidden simplex in the star {}, with an allowed triangle at it not in O {} (the "
            "largest {:.4g} l_k); folds "
            "of the front {}",
            n_touch,
            touch_low,
            touch_forb,
            n_low,
            open,
            open_forb,
            open_allowed,
            open_size / m_l_term,
            m_mesh.count_folds(nullptr, true).folds);
    }
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; {} gap cuts, splits "
        "of edges {}; breaking simplices not smaller than l left when the take runs, in the last "
        "round {}; metric cuts {}; claimed simplices outside D(s) {} (must be 0); "
        "claimed triangles with a face their band forbids at the start {}, the most after a "
        "round {} (must be 0); "
        "shortest edge of O {:.4g} l_k, with an end in O {:.4g} l_k; total {:.3f} s",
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
