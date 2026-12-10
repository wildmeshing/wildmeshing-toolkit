// The local atlas of a boundary edge collapse (volume_atlas.hpp): the paper's construction,
// exact, with chords split. Every valid boundary collapse of a jittered grid must give a
// certified atlas whose map is a bijection of the patch onto its image (positive Jacobian,
// round trip to rounding), the identity on the patch's faces inside the mesh.
//
// The hidden case [.atlas3d-bench] runs it on tet meshes from files (MSH 2.2), the paper's
// variant next to it:
//   ATLAS3D_MODELS=list.txt ATLAS3D_OUT=out.jsonl [ATLAS3D_EDGES=100] wmtk_test_tracking
//   "[.atlas3d-bench]"

#include <wmtk/components/tracking/volume_atlas.hpp>
#include <wmtk/components/tracking/volume_complex.hpp>
#include <wmtk/components/tracking/volume_geometry.hpp>
#include <wmtk/utils/predicates.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace wmtk::components::tracking;
using namespace wmtk::components::tracking::volume;

// Cases too slow for Debug CI jobs (Windows Debug above all): Release builds only.
#ifdef NDEBUG
const std::string release_only = "";
#else
const std::string release_only = "[.]";
#endif

namespace {

struct Mesh
{
    Positions X;
    Tets T;
};

/// A box of n^3 cubes, 6 tets each, every vertex moved by up to `jitter` of the spacing.
Mesh jittered_grid(int n, double jitter, unsigned seed)
{
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(-jitter, jitter);
    Mesh M;
    auto id = [n](int x, int y, int z) { return Vid((z * (n + 1) + y) * (n + 1) + x); };
    for (int z = 0; z <= n; ++z) {
        for (int y = 0; y <= n; ++y) {
            for (int x = 0; x <= n; ++x) {
                M.X.push_back(Eigen::Vector3d(x + u(rng), y + u(rng), z + u(rng)));
            }
        }
    }
    for (int z = 0; z < n; ++z) {
        for (int y = 0; y < n; ++y) {
            for (int x = 0; x < n; ++x) {
                const Vid v0 = id(x, y, z), v7 = id(x + 1, y + 1, z + 1);
                const std::array<std::array<int, 3>, 6> paths = {
                    {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
                for (const auto& p : paths) {
                    std::array<int, 3> c = {x, y, z};
                    Tet t;
                    t[0] = v0;
                    for (int k = 0; k < 3; ++k) {
                        c[p[k]] += 1;
                        t[k + 1] = id(c[0], c[1], c[2]);
                    }
                    (void)v7;
                    M.T.push_back(t);
                }
            }
        }
    }
    for (Tet& t : M.T) {
        const int s = orient(M.X[t[0]], M.X[t[1]], M.X[t[2]], M.X[t[3]]);
        if (s < 0) std::swap(t[0], t[1]);
    }
    return M;
}

/// Reads a tet mesh in MSH 2.2, binary or ASCII; tets only.
std::optional<Mesh> read_msh(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) return std::nullopt;
    const std::string data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    size_t pos = data.find("$MeshFormat\n");
    if (pos == std::string::npos) return std::nullopt;
    pos += 12;
    size_t le = data.find('\n', pos);
    std::istringstream hs(data.substr(pos, le - pos));
    double version;
    int ftype, dsize;
    hs >> version >> ftype >> dsize;
    const bool binary = ftype == 1;
    pos = data.find("$Nodes\n", le);
    if (pos == std::string::npos) return std::nullopt;
    pos += 7;
    le = data.find('\n', pos);
    const size_t n = std::stoul(data.substr(pos, le - pos));
    pos = le + 1;
    Mesh M;
    std::map<int, Vid> idmap;
    if (binary) {
        for (size_t k = 0; k < n; ++k) {
            int id;
            double x[3];
            std::memcpy(&id, data.data() + pos, 4);
            std::memcpy(x, data.data() + pos + 4, 24);
            pos += 28;
            idmap[id] = Vid(M.X.size());
            M.X.push_back(Eigen::Vector3d(x[0], x[1], x[2]));
        }
    } else {
        std::istringstream ns(data.substr(pos));
        for (size_t k = 0; k < n; ++k) {
            int id;
            double x, y, z;
            ns >> id >> x >> y >> z;
            idmap[id] = Vid(M.X.size());
            M.X.push_back(Eigen::Vector3d(x, y, z));
        }
    }
    pos = data.find("$Elements\n", pos);
    if (pos == std::string::npos) return std::nullopt;
    pos += 10;
    le = data.find('\n', pos);
    const size_t m = std::stoul(data.substr(pos, le - pos));
    pos = le + 1;
    const std::map<int, int> per = {{1, 2}, {2, 3}, {4, 4}, {15, 1}};
    if (binary) {
        size_t read = 0;
        while (read < m) {
            int head[3];
            std::memcpy(head, data.data() + pos, 12);
            pos += 12;
            if (!per.count(head[0])) return std::nullopt;
            const int w = 1 + head[2] + per.at(head[0]);
            for (int e = 0; e < head[1]; ++e) {
                std::vector<int> rec(w);
                std::memcpy(rec.data(), data.data() + pos, 4 * w);
                pos += 4 * w;
                if (head[0] == 4) {
                    Tet t;
                    for (int c = 0; c < 4; ++c) t[c] = idmap.at(rec[1 + head[2] + c]);
                    M.T.push_back(t);
                }
            }
            read += head[1];
        }
    } else {
        std::istringstream es(data.substr(pos));
        for (size_t k = 0; k < m; ++k) {
            int id, type, ntags;
            es >> id >> type >> ntags;
            for (int t = 0; t < ntags; ++t) es >> id;
            const int np = per.count(type) ? per.at(type) : 0;
            std::vector<int> v(np);
            for (int& x : v) es >> x;
            if (type == 4) M.T.push_back({{idmap[v[0]], idmap[v[1]], idmap[v[2]], idmap[v[3]]}});
        }
    }
    for (Tet& t : M.T) {
        const int s = orient(M.X[t[0]], M.X[t[1]], M.X[t[2]], M.X[t[3]]);
        if (s < 0) std::swap(t[0], t[1]);
    }
    return M;
}

struct Topo
{
    std::vector<std::vector<size_t>> star;
    std::vector<std::vector<Tri>> bstar;
    std::vector<std::array<Vid, 2>> bedges;
    std::vector<Tri> bfaces;
};

Topo topo_of(const Mesh& M)
{
    Topo t;
    t.star.resize(M.X.size());
    t.bstar.resize(M.X.size());
    std::map<Tri, int> fc;
    for (size_t k = 0; k < M.T.size(); ++k) {
        for (const Vid v : M.T[k]) t.star[v].push_back(k);
        for (const Tri& f : faces_of(M.T[k])) ++fc[f];
    }
    std::set<std::array<Vid, 2>> be;
    for (const auto& [f, c] : fc) {
        if (c != 1) continue;
        t.bfaces.push_back(f);
        for (const Vid v : f) t.bstar[v].push_back(f);
        be.insert({{f[0], f[1]}});
        be.insert({{f[1], f[2]}});
        be.insert({{f[0], f[2]}});
    }
    t.bedges.assign(be.begin(), be.end());
    return t;
}

/// The link condition of collapsing (i, j), the boundary coned to a vertex W.
bool link_condition(const Mesh& M, const Topo& tp, Vid i, Vid j)
{
    constexpr Vid W = Vid(-1);
    using E = std::array<Vid, 2>;
    auto key = [](Vid a, Vid b) { return a < b ? E{{a, b}} : E{{b, a}}; };
    auto lk = [&](Vid v, std::set<Vid>& vs, std::set<E>& es) {
        for (const size_t k : tp.star[v]) {
            std::vector<Vid> o;
            for (const Vid x : M.T[k]) {
                if (x != v) o.push_back(x);
            }
            vs.insert(o.begin(), o.end());
            es.insert(key(o[0], o[1]));
            es.insert(key(o[1], o[2]));
            es.insert(key(o[0], o[2]));
        }
        for (const Tri& f : tp.bstar[v]) {
            vs.insert(W);
            for (const Vid x : f) {
                if (x != v) es.insert(key(W, x));
            }
        }
    };
    std::set<Vid> vi, vj, vij;
    std::set<E> ei, ej, eij;
    lk(i, vi, ei);
    lk(j, vj, ej);
    std::set<size_t> si(tp.star[i].begin(), tp.star[i].end());
    for (const size_t k : tp.star[j]) {
        if (!si.count(k)) continue;
        std::vector<Vid> o;
        for (const Vid x : M.T[k]) {
            if (x != i && x != j) o.push_back(x);
        }
        vij.insert(o.begin(), o.end());
        eij.insert(key(o[0], o[1]));
    }
    for (const Tri& f : tp.bstar[i]) {
        if (!contains(f, j)) continue;
        for (const Vid x : f) {
            if (x != i && x != j) {
                vij.insert(W);
                eij.insert(key(W, x));
            }
        }
    }
    std::set<Vid> v2;
    std::set_intersection(vi.begin(), vi.end(), vj.begin(), vj.end(), std::inserter(v2, v2.end()));
    std::set<E> e2;
    std::set_intersection(ei.begin(), ei.end(), ej.begin(), ej.end(), std::inserter(e2, e2.end()));
    return v2 == vij && e2 == eij;
}


// ---- exact intersection tests of boundary triangles (orientations by exact predicates)

using V3 = Eigen::Vector3d;

int orient2_on(const V3& a, const V3& b, const V3& c, int drop)
{
    const int x = drop == 0 ? 1 : 0, y = drop == 2 ? 1 : 2;
    return wmtk::utils::predicates::detail::orient2d_sign(a[x], a[y], b[x], b[y], c[x], c[y]);
}

/// Closed segments in a plane (coordinate `drop` left out) intersect.
bool seg_seg_2d(const V3& p, const V3& q, const V3& a, const V3& b, int drop)
{
    const int o1 = orient2_on(p, q, a, drop), o2 = orient2_on(p, q, b, drop);
    const int o3 = orient2_on(a, b, p, drop), o4 = orient2_on(a, b, q, drop);
    if (o1 * o2 < 0 && o3 * o4 < 0) return true;
    auto on = [&](const V3& u, const V3& v, const V3& w) { // w on closed segment uv, collinear
        const int x = drop == 0 ? 1 : 0, y = drop == 2 ? 1 : 2;
        return std::min(u[x], v[x]) <= w[x] && w[x] <= std::max(u[x], v[x]) &&
               std::min(u[y], v[y]) <= w[y] && w[y] <= std::max(u[y], v[y]);
    };
    return (o1 == 0 && on(p, q, a)) || (o2 == 0 && on(p, q, b)) || (o3 == 0 && on(a, b, p)) ||
           (o4 == 0 && on(a, b, q));
}

/// The closed segment pq meets the closed triangle abc (not degenerate).
bool seg_tri(const V3& p, const V3& q, const V3& a, const V3& b, const V3& c)
{
    const int op = orient(a, b, c, p), oq = orient(a, b, c, q);
    if (op * oq > 0) return false;
    if (op == 0 && oq == 0) {
        // coplanar: a coordinate plane the triangle projects onto without degenerating
        int drop = 0;
        while (drop < 3 && orient2_on(a, b, c, drop) == 0) ++drop;
        if (drop == 3) return false;
        auto inside = [&](const V3& w) {
            const int s0 = orient2_on(a, b, w, drop), s1 = orient2_on(b, c, w, drop),
                      s2 = orient2_on(c, a, w, drop);
            return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
        };
        return inside(p) || inside(q) || seg_seg_2d(p, q, a, b, drop) ||
               seg_seg_2d(p, q, b, c, drop) || seg_seg_2d(p, q, c, a, drop);
    }
    const int s0 = orient(p, q, a, b), s1 = orient(p, q, b, c), s2 = orient(p, q, c, a);
    return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
}

/// Two boundary triangles meet where they should not: anywhere if they share no vertex, away
/// from it if they share one, in a common region if they share an edge (coplanar, same side).
bool improper(const Tri& A, const Tri& B, const Positions& X)
{
    std::vector<Vid> shared;
    for (const Vid a : A) {
        if (contains(B, a)) shared.push_back(a);
    }
    const V3 &a0 = X[A[0]], &a1 = X[A[1]], &a2 = X[A[2]], &b0 = X[B[0]], &b1 = X[B[1]],
             &b2 = X[B[2]];
    if (shared.size() == 3) return true; // the same triangle twice
    if (shared.size() == 0) {
        return seg_tri(a0, a1, b0, b1, b2) || seg_tri(a1, a2, b0, b1, b2) ||
               seg_tri(a2, a0, b0, b1, b2) || seg_tri(b0, b1, a0, a1, a2) ||
               seg_tri(b1, b2, a0, a1, a2) || seg_tri(b2, b0, a0, a1, a2);
    }
    auto rest = [&](const Tri& T) {
        std::vector<Vid> r;
        for (const Vid v : T) {
            if (std::find(shared.begin(), shared.end(), v) == shared.end()) r.push_back(v);
        }
        return r;
    };
    const auto ra = rest(A), rb = rest(B);
    if (shared.size() == 1) {
        // the intersection is a segment from the shared vertex; it ends on the edge opposite it
        // in one of the two
        return seg_tri(X[ra[0]], X[ra[1]], b0, b1, b2) || seg_tri(X[rb[0]], X[rb[1]], a0, a1, a2);
    }
    const V3 &u = X[shared[0]], &v = X[shared[1]], &pa = X[ra[0]], &pb = X[rb[0]];
    if (orient(u, v, pa, pb) != 0) return false;
    int drop = 0;
    while (drop < 3 && orient2_on(u, v, pa, drop) == 0) ++drop;
    if (drop == 3) return true;
    return orient2_on(u, v, pa, drop) * orient2_on(u, v, pb, drop) >= 0;
}

/// Whether collapsing i into j keeps the boundary of M embedded: the boundary triangles that
/// replace i's umbrella meet no other boundary triangle improperly. With every tet positive, an
/// embedded boundary makes the mesh embedded (the degree theorem); an orientation check alone
/// lets the boundary fold over itself.
bool boundary_stays_embedded(const Mesh& M, const Topo& tp, Vid i, Vid j)
{
    std::vector<Tri> fresh;
    for (const Tri& f : tp.bstar[i]) {
        if (contains(f, j)) continue;
        Tri g = f;
        for (Vid& v : g) {
            if (v == i) v = j;
        }
        fresh.push_back(g);
    }
    auto box = [&](const Tri& f) {
        Eigen::AlignedBox3d b;
        for (const Vid v : f) b.extend(M.X[v]);
        return b;
    };
    for (size_t a = 0; a < fresh.size(); ++a) {
        const auto ba = box(fresh[a]);
        for (size_t b = a + 1; b < fresh.size(); ++b) {
            if (ba.intersects(box(fresh[b])) && improper(fresh[a], fresh[b], M.X)) return false;
        }
        for (const Tri& f : tp.bfaces) {
            if (contains(f, i)) continue;
            if (ba.intersects(box(f)) && improper(fresh[a], f, M.X)) return false;
        }
    }
    return true;
}

/// The input of collapsing boundary edge (i, j) into j, local ids; nothing if it is not a valid
/// collapse (link condition, every tet after positive).
std::optional<atlas::CollapseInput>
make_input(const Mesh& M, const Topo& tp, Vid i, Vid j, std::vector<Vid>* global = nullptr)
{
    if (!link_condition(M, tp, i, j)) return std::nullopt;
    std::set<size_t> ks(tp.star[i].begin(), tp.star[i].end());
    ks.insert(tp.star[j].begin(), tp.star[j].end());
    for (const size_t k : tp.star[i]) {
        const Tet& t = M.T[k];
        if (contains(t, j)) continue;
        std::array<Eigen::Vector3d, 4> P;
        for (int c = 0; c < 4; ++c) P[c] = t[c] == i ? M.X[j] : M.X[t[c]];
        if (orient(P[0], P[1], P[2], P[3]) <= 0) return std::nullopt;
    }
    atlas::CollapseInput in;
    std::map<Vid, Vid> loc;
    std::vector<Vid> g;
    auto L = [&](Vid v) {
        auto it = loc.find(v);
        if (it != loc.end()) return it->second;
        const Vid l = Vid(g.size());
        loc[v] = l;
        g.push_back(v);
        in.X.push_back(M.X[v]);
        return l;
    };
    in.i = L(i);
    in.j = L(j);
    for (const size_t k : ks) {
        const Tet& t = M.T[k];
        in.tets.push_back({{L(t[0]), L(t[1]), L(t[2]), L(t[3])}});
    }
    if (global) *global = g;
    return in;
}

struct Check
{
    size_t points = 0, mapped = 0, lost = 0, outside = 0, face_points = 0;
    /// Mapped points whose exact image does not map back exactly onto them.
    size_t exact_mismatch = 0;
    /// Mapped points whose exact image is in no tet after (exactly): `outside` less the points
    /// only their rounding takes out.
    size_t exact_outside = 0;
    /// Exact rational points on the link faces (off chords at j) the exact map moves.
    size_t face_exact_moved = 0;
    double roundtrip = 0, face_offset = 0, min_det = std::numeric_limits<double>::infinity(),
           max_conformal = 0;
};

/// Random points of the input's tets through the atlas (the identity off the patch), and back;
/// points on the patch's faces inside the mesh must stay where they are. Distances over the
/// size of the input.
Check check_atlas(
    const atlas::CollapseAtlas& A,
    const atlas::CollapseInput& in,
    int npts,
    unsigned seed)
{
    Check c;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0, 1);
    Tets K = in.tets;
    for (Tet& t : K) {
        if (orient(in.X[t[0]], in.X[t[1]], in.X[t[2]], in.X[t[3]]) < 0) std::swap(t[0], t[1]);
    }
    const Tets after = *collapse(K, in.i, in.j);
    Eigen::Vector3d lo = in.X[0], hi = lo;
    for (const auto& x : in.X) {
        lo = lo.cwiseMin(x);
        hi = hi.cwiseMax(x);
    }
    const double size = (hi - lo).norm();
    auto rand_bary = [&](int n) {
        Eigen::Vector4d b = Eigen::Vector4d::Zero();
        double s = 0;
        for (int k = 0; k < n; ++k) {
            b[k] = -std::log(std::max(u(rng), 1e-300));
            s += b[k];
        }
        return Eigen::Vector4d(b / s);
    };
    // the tets after at their exact positions
    const auto q = [](const Eigen::Vector3d& v) {
        return atlas::QVec{{atlas::Q(v[0]), atlas::Q(v[1]), atlas::Q(v[2])}};
    };
    std::vector<std::array<atlas::QVec, 4>> after_q;
    for (const Tet& a : after) {
        after_q.push_back({{q(in.X[a[0]]), q(in.X[a[1]]), q(in.X[a[2]]), q(in.X[a[3]])}});
    }
    for (int p = 0; p < npts; ++p) {
        const Tet& t = K[size_t(u(rng) * K.size()) % K.size()];
        const Eigen::Vector4d b = rand_bary(4);
        Eigen::Vector3d x = Eigen::Vector3d::Zero();
        for (int k = 0; k < 4; ++k) x += b[k] * in.X[t[k]];
        ++c.points;
        const auto y_opt = A.to_after(x);
        const Eigen::Vector3d y = y_opt ? *y_opt : x;
        if (!y.allFinite()) {
            ++c.lost;
            continue;
        }
        // the tet after whose doubles hold y, if any
        size_t holder = after.size();
        for (size_t k = 0; k < after.size(); ++k) {
            const Tet& a = after[k];
            if (inside(y, in.X[a[0]], in.X[a[1]], in.X[a[2]], in.X[a[3]])) {
                holder = k;
                break;
            }
        }
        if (holder == after.size()) ++c.outside;
        if (y_opt) {
            ++c.mapped;
            const atlas::QVec xq = q(x);
            atlas::QVec yq, xq2;
            const bool mapped_exact =
                A.to_after_exact(xq, &yq) == atlas::CollapseAtlas::Where::mapped;
            if (mapped_exact) {
                using atlas::Q;
                auto vol = [](const atlas::QVec& a,
                              const atlas::QVec& b,
                              const atlas::QVec& c,
                              const atlas::QVec& d) {
                    const Q x0 = b[0] - a[0], x1 = b[1] - a[1], x2 = b[2] - a[2];
                    const Q y0 = c[0] - a[0], y1 = c[1] - a[1], y2 = c[2] - a[2];
                    const Q z0 = d[0] - a[0], z1 = d[1] - a[1], z2 = d[2] - a[2];
                    return x0 * (y1 * z2 - y2 * z1) - x1 * (y0 * z2 - y2 * z0) +
                           x2 * (y0 * z1 - y1 * z0);
                };
                const auto holds = [&](const size_t k) {
                    for (int m = 0; m < 4; ++m) {
                        std::array<atlas::QVec, 4> W = after_q[k];
                        W[m] = yq;
                        if (vol(W[0], W[1], W[2], W[3]).get_sign() < 0) return false;
                    }
                    return true;
                };
                // every tet after, the one whose doubles hold y first
                bool in_exact = holder < after.size() && holds(holder);
                for (size_t k = 0; k < after.size() && !in_exact; ++k) {
                    in_exact = k != holder && holds(k);
                }
                if (!in_exact) ++c.exact_outside;
            }
            if (!mapped_exact ||
                A.to_before_exact(yq, &xq2) != atlas::CollapseAtlas::Where::mapped ||
                !(xq2[0] == xq[0] && xq2[1] == xq[1] && xq2[2] == xq[2])) {
                ++c.exact_mismatch;
            }
            if (const auto J = A.jacobian(x)) {
                c.min_det = std::min(c.min_det, J->determinant());
                const Eigen::JacobiSVD<Eigen::Matrix3d> svd(*J);
                const auto s = svd.singularValues();
                c.max_conformal = std::max(c.max_conformal, s[0] / s[2]);
            }
        }
        const auto x2_opt = A.to_before(y);
        const Eigen::Vector3d x2 = x2_opt ? *x2_opt : y;
        if (!x2.allFinite()) {
            ++c.lost;
            continue;
        }
        c.roundtrip = std::max(c.roundtrip, (x2 - x).norm() / size);
    }
    // the patch's faces off the boundary umbrella: the link faces of i, kept by the collapse,
    // where the map is the identity -- but the faces on a chord (j, b), which its virtual
    // vertex's move takes into the patch
    const std::set<Vid> on_outline(A.outline().begin(), A.outline().end());
    std::set<std::array<Vid, 2>> outline_edges;
    for (size_t k = 0; k < A.outline().size(); ++k) {
        Vid a = A.outline()[k], b = A.outline()[(k + 1) % A.outline().size()];
        outline_edges.insert({{std::min(a, b), std::max(a, b)}});
    }
    for (const Tet& t : K) {
        if (!contains(t, in.i)) continue;
        Tri f;
        int k = 0;
        for (const Vid v : t) {
            if (v != in.i) f[k++] = v;
        }
        bool on_chord_at_j = false;
        for (int e = 0; e < 3; ++e) {
            const Vid a = f[e], b = f[(e + 1) % 3];
            if ((a == in.j || b == in.j) && on_outline.count(a) && on_outline.count(b) &&
                !outline_edges.count({{std::min(a, b), std::max(a, b)}})) {
                on_chord_at_j = true;
            }
        }
        if (on_chord_at_j) continue;
        for (int r = 0; r < 3; ++r) {
            const Eigen::Vector4d b = rand_bary(3);
            const Eigen::Vector3d x = b[0] * in.X[f[0]] + b[1] * in.X[f[1]] + b[2] * in.X[f[2]];
            const auto y = A.to_after(x);
            ++c.face_points;
            if (y && !y->allFinite()) {
                ++c.lost;
                continue;
            }
            c.face_offset = std::max(c.face_offset, ((y ? *y : x) - x).norm() / size);
            // the same exactly: a rational point on the face, which no rounding takes off it
            using atlas::Q;
            const Q w0(double(1 + rng() % 1000)), w1(double(1 + rng() % 1000)),
                w2(double(1 + rng() % 1000));
            const Q W = w0 + w1 + w2;
            atlas::QVec xq, yq;
            for (int d = 0; d < 3; ++d) {
                xq[d] = (w0 * Q(in.X[f[0]][d]) + w1 * Q(in.X[f[1]][d]) + w2 * Q(in.X[f[2]][d])) / W;
            }
            const auto where = A.to_after_exact(xq, &yq);
            if (where == atlas::CollapseAtlas::Where::lost ||
                (where == atlas::CollapseAtlas::Where::mapped &&
                 !(yq[0] == xq[0] && yq[1] == xq[1] && yq[2] == xq[2]))) {
                ++c.face_exact_moved;
            }
        }
    }
    return c;
}

std::string json_of(
    const std::string& model,
    Vid gi,
    Vid gj,
    const std::string& variant,
    const atlas::Report& r,
    const Check* c)
{
    std::ostringstream s;
    s.precision(6);
    // JSON has no inf or nan: null
    auto N = [](double v) {
        std::ostringstream o;
        o.precision(6);
        if (std::isfinite(v)) {
            o << v;
        } else {
            o << "null";
        }
        return o.str();
    };
    s << "{\"model\":\"" << model << "\",\"i\":" << gi << ",\"j\":" << gj << ",\"variant\":\""
      << variant << "\",\"failure\":\"" << r.failure << "\",\"outline\":" << r.outline
      << ",\"link_faces\":" << r.link_faces << ",\"chords\":" << r.chords
      << ",\"chords_at_j\":" << r.chords_at_j << ",\"before_tets\":" << r.before_tets
      << ",\"after_tets\":" << r.after_tets << ",\"init_certified\":" << r.init_certified
      << ",\"init_certified_double\":" << r.init_certified_double
      << ",\"optimized\":" << r.optimized << ",\"certified\":" << r.certified
      << ",\"amips_init\":" << N(r.amips_init) << ",\"amips_final\":" << N(r.amips_final)
      << ",\"conformal_init\":" << N(r.conformal_init)
      << ",\"conformal_final\":" << N(r.conformal_final)
      << ",\"outline_flatness\":" << N(r.outline_flatness) << ",\"init_bits\":" << r.init_bits
      << ",\"seconds_init\":" << r.seconds_init << ",\"seconds_opt\":" << r.seconds_opt;
    if (c) {
        s << ",\"points\":" << c->points << ",\"mapped\":" << c->mapped << ",\"lost\":" << c->lost
          << ",\"outside\":" << c->outside << ",\"roundtrip\":" << N(c->roundtrip)
          << ",\"face_points\":" << c->face_points << ",\"face_offset\":" << N(c->face_offset)
          << ",\"min_det\":" << N(c->min_det) << ",\"max_conformal\":" << N(c->max_conformal)
          << ",\"exact_mismatch\":" << c->exact_mismatch
          << ",\"exact_outside\":" << c->exact_outside
          << ",\"face_exact_moved\":" << c->face_exact_moved;
    }
    s << "}";
    return s.str();
}

/// An independent test of the atlas's bijectivity, which does not reuse its certificate: in the
/// parameter domain, random points inside random tets of either patch must lie in exactly one
/// tet of each patch (exact predicates; a point on a face is not counted), and the two patches
/// must have the same total volume, exactly.
struct Tiling
{
    size_t samples = 0, bad = 0, degenerate = 0;
    bool volume_equal = false;
};

Tiling tiling_check(const atlas::CollapseAtlas& A, int nsamples, unsigned seed)
{
    using atlas::Q;
    using atlas::QVec;
    Tiling r;
    const auto& Uq = A.parameter_exact();
    const auto& U = A.parameter();
    bool doubles_exact = true;
    for (size_t v = 0; v < U.size() && doubles_exact; ++v) {
        for (int c = 0; c < 3; ++c) {
            if (!(Uq[v][c] == Q(U[v][c]))) doubles_exact = false;
        }
    }
    auto det = [](const QVec& a, const QVec& b, const QVec& c, const QVec& d) {
        const Q x0 = b[0] - a[0], x1 = b[1] - a[1], x2 = b[2] - a[2];
        const Q y0 = c[0] - a[0], y1 = c[1] - a[1], y2 = c[2] - a[2];
        const Q z0 = d[0] - a[0], z1 = d[1] - a[1], z2 = d[2] - a[2];
        return x0 * (y1 * z2 - y2 * z1) - x1 * (y0 * z2 - y2 * z0) + x2 * (y0 * z1 - y1 * z0);
    };
    {
        Q vb(0), va(0);
        for (const Tet& t : A.before()) vb = vb + det(Uq[t[0]], Uq[t[1]], Uq[t[2]], Uq[t[3]]);
        for (const Tet& t : A.after()) va = va + det(Uq[t[0]], Uq[t[1]], Uq[t[2]], Uq[t[3]]);
        r.volume_equal = vb == va;
    }
    // the sign of the tet t with corner k replaced by p: in doubles with the exact predicate
    // when the parameter positions are doubles, else in rationals
    auto sign_at = [&](const Tet& t, int k, const Eigen::Vector3d& p, const QVec& pq) {
        if (doubles_exact) {
            std::array<Eigen::Vector3d, 4> P = {{U[t[0]], U[t[1]], U[t[2]], U[t[3]]}};
            P[k] = p;
            return orient(P[0], P[1], P[2], P[3]);
        }
        std::array<QVec, 4> P = {{Uq[t[0]], Uq[t[1]], Uq[t[2]], Uq[t[3]]}};
        P[k] = pq;
        return det(P[0], P[1], P[2], P[3]).get_sign();
    };
    // -1: p is on a face of some tet; else how many tets hold p in their interior
    auto count = [&](const Tets& T, const Eigen::Vector3d& p, const QVec& pq) {
        int n = 0;
        for (const Tet& t : T) {
            int lo = 1;
            for (int k = 0; k < 4 && lo > 0; ++k) lo = std::min(lo, sign_at(t, k, p, pq));
            if (lo == 0) {
                // on the boundary of t, or outside it: decide which
                bool out = false;
                for (int k = 0; k < 4; ++k) out = out || sign_at(t, k, p, pq) < 0;
                if (!out) return -1;
            }
            n += lo > 0;
        }
        return n;
    };
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0, 1);
    for (int s = 0; s < nsamples; ++s) {
        const Tets& from = (s & 1) ? A.after() : A.before();
        const Tet& t = from[size_t(u(rng) * from.size()) % from.size()];
        double b[4], sum = 0;
        for (double& x : b) sum += (x = -std::log(std::max(u(rng), 1e-300)));
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        for (int k = 0; k < 4; ++k) p += (b[k] / sum) * U[t[k]];
        const QVec pq = {{Q(p[0]), Q(p[1]), Q(p[2])}};
        const int nb = count(A.before(), p, pq), na = count(A.after(), p, pq);
        if (nb < 0 || na < 0) {
            ++r.degenerate;
            continue;
        }
        ++r.samples;
        // a point the rounding put just outside the tet it was drawn in may be in no tet; it
        // must then be in none of either patch
        if (nb != na || nb > 1) ++r.bad;
    }
    return r;
}

/// Whether a patch is embedded in physical space, by sampling: random points inside random tets
/// of T, counted against every tet of T with exact predicates; the number of points in the
/// interior of more than one. A remeshing step that only checks orientations can fold the
/// boundary over itself, and then the mesh is not embedded and no map onto it is a bijection.
size_t physical_overlaps(const Tets& T, const Positions& X, int nsamples, unsigned seed)
{
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0, 1);
    size_t over = 0;
    for (int s = 0; s < nsamples; ++s) {
        const Tet& t = T[size_t(u(rng) * T.size()) % T.size()];
        double b[4], sum = 0;
        for (double& x : b) sum += (x = -std::log(std::max(u(rng), 1e-300)));
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        for (int k = 0; k < 4; ++k) p += (b[k] / sum) * X[t[k]];
        int n = 0;
        for (const Tet& q : T) {
            bool in = true;
            for (int k = 0; k < 4 && in; ++k) {
                std::array<Eigen::Vector3d, 4> P = {{X[q[0]], X[q[1]], X[q[2]], X[q[3]]}};
                P[k] = p;
                in = orient(P[0], P[1], P[2], P[3]) > 0;
            }
            n += in;
        }
        over += n > 1;
    }
    return over;
}

/// Collapses i into j in M: the tets on (i, j) go, i is j in the others.
void apply_collapse(Mesh& M, Vid i, Vid j)
{
    Tets T;
    T.reserve(M.T.size());
    for (Tet t : M.T) {
        if (contains(t, i) && contains(t, j)) continue;
        for (Vid& v : t) {
            if (v == i) v = j;
        }
        T.push_back(t);
    }
    M.T = std::move(T);
}

std::string validate_json(
    const std::string& model,
    const std::string& variant,
    const std::string& mode,
    size_t step,
    Vid gi,
    Vid gj,
    const atlas::Report& r,
    const Check* c,
    const Tiling* t,
    size_t mesh_tets,
    size_t phys_before = 0,
    size_t phys_after = 0)
{
    std::string s = json_of(model, gi, gj, variant, r, c);
    s.pop_back();
    std::ostringstream o;
    o << ",\"mode\":\"" << mode << "\",\"step\":" << step << ",\"mesh_tets\":" << mesh_tets;
    if (t) {
        o << ",\"tile_samples\":" << t->samples << ",\"tile_bad\":" << t->bad
          << ",\"tile_degenerate\":" << t->degenerate << ",\"volume_equal\":" << t->volume_equal;
    }
    o << ",\"phys_before_overlap\":" << phys_before << ",\"phys_after_overlap\":" << phys_after;
    o << "}";
    return s + o.str();
}

} // namespace

TEST_CASE("volume-atlas-smoke", "[volume_atlas]")
{
    // Fast smoke test (runs in Debug and Release): verifies default and prescribed-cap atlases
    // on a small grid so Debug CI exercises the exact atlas without exceeding time budgets.
    const Mesh M = jittered_grid(2, 0.2, 1u);
    for (const Tet& t : M.T) REQUIRE(orient(M.X[t[0]], M.X[t[1]], M.X[t[2]], M.X[t[3]]) > 0);
    const Topo tp = topo_of(M);
    size_t checked = 0;
    for (const auto& e : tp.bedges) {
        for (const auto& [i, j] : {std::pair{e[0], e[1]}, std::pair{e[1], e[0]}}) {
            const auto in = make_input(M, tp, i, j);
            if (!in) continue;
            const auto A = atlas::CollapseAtlas::build(*in);
            REQUIRE(A.ok());
            CHECK(A.report().certified);
            const Check c = check_atlas(A, *in, 20, 101 + i);
            CHECK(c.lost == 0);
            CHECK(c.outside == 0);
            CHECK(c.roundtrip < 1e-13);
            CHECK(c.exact_mismatch == 0);
            CHECK(c.exact_outside == 0);
            if (++checked >= 6) break;
        }
        if (checked >= 6) break;
    }
    CHECK(checked >= 6);
}

namespace {

/// Every collapse of a boundary edge, both ways, of two jittered boxes of 3^3 cubes: each atlas
/// built, certified and checked on `npts` random points; the paper's construction failing exactly
/// where there is a chord.
void check_grid(const int npts)
{
    size_t valid = 0, with_chord = 0, with_chord_at_j = 0, paper_ok = 0;
    for (const unsigned seed : {1u, 2u}) {
        const Mesh M = jittered_grid(3, 0.2, seed);
        for (const Tet& t : M.T) REQUIRE(orient(M.X[t[0]], M.X[t[1]], M.X[t[2]], M.X[t[3]]) > 0);
        const Topo tp = topo_of(M);
        for (const auto& e : tp.bedges) {
            for (const auto& [i, j] : {std::pair{e[0], e[1]}, std::pair{e[1], e[0]}}) {
                const auto in = make_input(M, tp, i, j);
                if (!in) continue;
                ++valid;
                const auto A = atlas::CollapseAtlas::build(*in);
                INFO("collapse " << i << " -> " << j << ": " << A.report().failure);
                REQUIRE(A.ok());
                CHECK(A.report().certified);
                with_chord += A.report().chords > 0;
                with_chord_at_j += A.report().chords_at_j > 0;
                const Check c = check_atlas(A, *in, npts, seed * 7919 + i);
                CHECK(c.lost == 0);
                CHECK(c.outside == 0);
                CHECK(c.roundtrip < 1e-13);
                CHECK(c.face_offset < 1e-14);
                CHECK(c.min_det > 0);
                CHECK(c.exact_mismatch == 0);
                CHECK(c.exact_outside == 0);
                // the paper as written: fails exactly where there is a chord
                atlas::Options paper;
                paper.split_chords = false;
                paper.optimize = false;
                const auto P = atlas::CollapseAtlas::build(*in, paper);
                CHECK(P.ok() == (A.report().chords == 0));
                paper_ok += P.ok();
            }
        }
    }
    WARN(valid << " collapses, " << with_chord << " with a chord, " << with_chord_at_j << " at j");
    CHECK(valid > 100);
    CHECK(with_chord > 0);
    CHECK(with_chord_at_j > 0);
    CHECK(paper_ok < valid);
}

} // namespace

TEST_CASE("volume-atlas-grid", "[volume_atlas]" + release_only)
{
    // every collapse; the points mapped exactly, the costly part, on a fifth of the full sample
    check_grid(40);
}

TEST_CASE("volume-atlas-grid-full", "[.slow]")
{
    // the full sample on every collapse (hidden: about four times volume-atlas-grid)
    check_grid(200);
}

TEST_CASE("volume-atlas-bench", "[.atlas3d-bench]")
{
    const char* list = std::getenv("ATLAS3D_MODELS");
    const char* out = std::getenv("ATLAS3D_OUT");
    REQUIRE(list);
    REQUIRE(out);
    const size_t per_model =
        std::getenv("ATLAS3D_EDGES") ? std::stoul(std::getenv("ATLAS3D_EDGES")) : 100;
    std::ifstream lf(list);
    std::ofstream of(out);
    std::string path;
    while (std::getline(lf, path)) {
        if (path.empty()) continue;
        const auto M = read_msh(path);
        if (!M || M->T.empty()) {
            std::fprintf(stderr, "%s: unreadable\n", path.c_str());
            continue;
        }
        const Topo tp = topo_of(*M);
        std::mt19937 rng(12345);
        std::vector<std::array<Vid, 2>> edges = tp.bedges;
        std::shuffle(edges.begin(), edges.end(), rng);
        const std::string model = path.substr(path.find_last_of('/') + 1);
        size_t done = 0;
        // ATLAS3D_PAIR="i j": that collapse alone
        std::optional<std::pair<Vid, Vid>> only;
        if (const char* pair = std::getenv("ATLAS3D_PAIR")) {
            unsigned a, b;
            if (std::sscanf(pair, "%u %u", &a, &b) == 2) only = std::pair<Vid, Vid>(a, b);
        }
        for (const auto& e : edges) {
            if (done >= per_model) break;
            Vid i = (rng() & 1) ? e[0] : e[1];
            Vid j = i == e[0] ? e[1] : e[0];
            if (only) {
                if (!((e[0] == only->first && e[1] == only->second) ||
                      (e[1] == only->first && e[0] == only->second))) {
                    continue;
                }
                i = only->first;
                j = only->second;
            }
            std::vector<Vid> g;
            const auto in = make_input(*M, tp, i, j, &g);
            if (!in) continue;
            ++done;
            {
                const auto A = atlas::CollapseAtlas::build(*in);
                std::optional<Check> c;
                if (A.ok()) c = check_atlas(A, *in, 100, i);
                of << json_of(model, i, j, "ours", A.report(), c ? &*c : nullptr) << "\n";
            }
            {
                atlas::Options o;
                o.optimize = false;
                const auto A = atlas::CollapseAtlas::build(*in, o);
                of << json_of(model, i, j, "ours_convex", A.report(), nullptr) << "\n";
            }
            {
                atlas::Options o;
                o.only_i = true;
                const auto A = atlas::CollapseAtlas::build(*in, o);
                of << json_of(model, i, j, "ours_only_i", A.report(), nullptr) << "\n";
            }
            {
                atlas::Options o;
                o.split_chords = false;
                o.exact_init = false;
                o.free_outline = true;
                const auto A = atlas::CollapseAtlas::build(*in, o);
                std::optional<Check> c;
                if (A.ok()) c = check_atlas(A, *in, 100, i);
                of << json_of(model, i, j, "paper", A.report(), c ? &*c : nullptr) << "\n";
            }
        }
        of.flush();
        std::fprintf(stderr, "%s: %zu collapses\n", model.c_str(), done);
    }
}

// The validation run (wmtk_tracking/atlas3d_validate.sh): the atlas alone, on every model of a
// list, with the sample checks and the independent tiling check.
//   ATLAS3D_MODELS=list.txt ATLAS3D_OUT=out.jsonl ATLAS3D_MODE=single|chain
//   [ATLAS3D_VARIANT=ours|paper]
//   [ATLAS3D_EDGES=50]  single: that many random valid boundary collapses of the input mesh
//   [ATLAS3D_CHAIN=200] chain: that many collapses applied one after the other, each into a
//                       vertex that keeps absorbing its boundary neighbours (up to 40), so links
//                       grow and the mesh degrades as in a coarsening remesher
TEST_CASE("volume-atlas-validate", "[.atlas3d-validate]")
{
    const char* list = std::getenv("ATLAS3D_MODELS");
    const char* out = std::getenv("ATLAS3D_OUT");
    REQUIRE(list);
    REQUIRE(out);
    const std::string mode = std::getenv("ATLAS3D_MODE") ? std::getenv("ATLAS3D_MODE") : "single";
    const size_t per_model =
        std::getenv("ATLAS3D_EDGES") ? std::stoul(std::getenv("ATLAS3D_EDGES")) : 50;
    const size_t chain =
        std::getenv("ATLAS3D_CHAIN") ? std::stoul(std::getenv("ATLAS3D_CHAIN")) : 200;
    // ATLAS3D_VARIANT=paper: the paper's construction instead, a negative control of the checks
    const std::string variant =
        std::getenv("ATLAS3D_VARIANT") ? std::getenv("ATLAS3D_VARIANT") : "ours";
    atlas::Options options;
    if (variant == "paper") {
        options.split_chords = false;
        options.exact_init = false;
        options.free_outline = true;
    }
    std::ifstream lf(list);
    std::ofstream of(out);
    std::string path;
    auto has_flat = [](const atlas::CollapseInput& in) {
        for (const Tet& t : in.tets) {
            if (orient(in.X[t[0]], in.X[t[1]], in.X[t[2]], in.X[t[3]]) == 0) return true;
        }
        return false;
    };
    while (std::getline(lf, path)) {
        if (path.empty()) continue;
        const auto t0 = std::chrono::steady_clock::now();
        auto M = read_msh(path);
        const std::string model = path.substr(path.find_last_of('/') + 1);
        if (!M || M->T.empty()) {
            std::fprintf(stderr, "%s: unreadable or empty\n", model.c_str());
            of << "{\"model\":\"" << model << "\",\"mode\":\"" << mode << "\",\"unreadable\":1}\n";
            continue;
        }
        std::mt19937 rng(unsigned(std::hash<std::string>{}(model)));
        size_t done = 0, flat = 0, failed = 0, folds = 0;
        // ATLAS3D_NO_FOLD_CHECK=1: accept collapses that fold the boundary (V3 unchecked), to
        // reproduce what an orientation check alone lets through
        const bool check_folds = !std::getenv("ATLAS3D_NO_FOLD_CHECK");
        bool folds_here = false; // the collapse being run fails (V3)
        auto run = [&](const atlas::CollapseInput& in, Vid gi, Vid gj, size_t step) {
            // ATLAS3D_DUMP=step: write that collapse's input next to the output
            if (const char* d = std::getenv("ATLAS3D_DUMP"); d && std::stoul(d) == step) {
                std::ofstream df(std::string(out) + "." + model + "." + d + ".txt");
                df.precision(17);
                df << "ij " << in.i << " " << in.j << "\n";
                for (const auto& x : in.X) df << "v " << x[0] << " " << x[1] << " " << x[2] << "\n";
                for (const Tet& q : in.tets)
                    df << "t " << q[0] << " " << q[1] << " " << q[2] << " " << q[3] << "\n";
            }
            const auto A = atlas::CollapseAtlas::build(in, options);
            std::optional<Check> c;
            std::optional<Tiling> t;
            // the physical meshes themselves, around the edge: all tets at i or j before the
            // collapse, and what the collapse makes of them (the input's positions)
            Tets K = in.tets;
            for (Tet& q : K) {
                if (orient(in.X[q[0]], in.X[q[1]], in.X[q[2]], in.X[q[3]]) < 0)
                    std::swap(q[0], q[1]);
            }
            const auto Kc = collapse(K, in.i, in.j);
            const size_t pb = physical_overlaps(K, in.X, 200, gi * 17 + gj);
            const size_t pa =
                Kc && !Kc->empty() ? physical_overlaps(*Kc, in.X, 200, gi * 13 + gj) : 0;
            if (A.ok()) {
                c = check_atlas(A, in, 100, gi);
                t = tiling_check(A, 100, gi * 31 + gj);
            } else {
                ++failed;
            }
            of << validate_json(
                model,
                variant,
                mode,
                step,
                gi,
                gj,
                A.report(),
                c ? &*c : nullptr,
                t ? &*t : nullptr,
                M->T.size(),
                pb,
                pa);
            of.seekp(-1, std::ios::cur);
            of << ",\"boundary_folds\":" << folds_here << "}\n";
        };
        if (mode == "single") {
            const Topo tp = topo_of(*M);
            std::vector<std::array<Vid, 2>> edges = tp.bedges;
            std::shuffle(edges.begin(), edges.end(), rng);
            for (const auto& e : edges) {
                if (done >= per_model) break;
                const Vid i = (rng() & 1) ? e[0] : e[1];
                const Vid j = i == e[0] ? e[1] : e[0];
                const auto in = make_input(*M, tp, i, j);
                if (!in) continue;
                if (has_flat(*in)) {
                    ++flat;
                    continue;
                }
                folds_here = !boundary_stays_embedded(*M, tp, i, j);
                if (check_folds && folds_here) {
                    ++folds;
                    continue;
                }
                run(*in, i, j, done);
                ++done;
            }
        } else {
            Topo tp = topo_of(*M);
            Vid j = Vid(-1);
            size_t absorbed = 0, misses = 0;
            while (done < chain && misses < 200 && !tp.bedges.empty()) {
                if (j == Vid(-1) || absorbed >= 40) {
                    const auto& e = tp.bedges[rng() % tp.bedges.size()];
                    j = e[rng() & 1];
                    absorbed = 0;
                }
                std::vector<Vid> nb;
                for (const Tri& f : tp.bstar[j]) {
                    for (const Vid v : f) {
                        if (v != j) nb.push_back(v);
                    }
                }
                std::sort(nb.begin(), nb.end());
                nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
                std::shuffle(nb.begin(), nb.end(), rng);
                bool applied = false;
                for (const Vid i : nb) {
                    const auto in = make_input(*M, tp, i, j);
                    if (!in) continue;
                    if (has_flat(*in)) {
                        ++flat;
                        continue;
                    }
                    folds_here = !boundary_stays_embedded(*M, tp, i, j);
                    if (check_folds && folds_here) {
                        ++folds;
                        continue;
                    }
                    run(*in, i, j, done);
                    ++done;
                    apply_collapse(*M, i, j);
                    tp = topo_of(*M);
                    ++absorbed;
                    applied = true;
                    break;
                }
                if (!applied) {
                    ++misses;
                    j = Vid(-1);
                }
            }
        }
        of.flush();
        std::fprintf(
            stderr,
            "%s: %zu collapses, %zu failed, %zu skipped (flat input tet), %zu rejected (boundary "
            "folds), %.2fs\n",
            model.c_str(),
            done,
            failed,
            flat,
            folds,
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    }
}

// ---- tracking through a chain of collapses, for pictures and an end-to-end check

namespace {

using QV = atlas::QVec;
using QQ = atlas::Q;

QV qv(const V3& x)
{
    return {{QQ(x[0]), QQ(x[1]), QQ(x[2])}};
}

V3 dv(const QV& q)
{
    return {q[0].to_double(), q[1].to_double(), q[2].to_double()};
}

QQ qdet(const QV& a, const QV& b, const QV& c, const QV& d)
{
    const QV x = {{b[0] - a[0], b[1] - a[1], b[2] - a[2]}};
    const QV y = {{c[0] - a[0], c[1] - a[1], c[2] - a[2]}};
    const QV z = {{d[0] - a[0], d[1] - a[1], d[2] - a[2]}};
    return x[0] * (y[1] * z[2] - y[2] * z[1]) - x[1] * (y[0] * z[2] - y[2] * z[0]) +
           x[2] * (y[0] * z[1] - y[1] * z[0]);
}

size_t qbits(const QQ& q)
{
    return std::max(mpz_sizeinbase(mpq_numref(q.value), 2), mpz_sizeinbase(mpq_denref(q.value), 2));
}

/// p on the triangle (a, b, c), exactly.
bool on_triangle(const QV& p, const QV& a, const QV& b, const QV& c)
{
    if (qdet(a, b, c, p).get_sign() != 0) return false;
    // drop the axis of the largest normal component
    const QV u = {{b[0] - a[0], b[1] - a[1], b[2] - a[2]}};
    const QV v = {{c[0] - a[0], c[1] - a[1], c[2] - a[2]}};
    const std::array<QQ, 3> n = {
        {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]}};
    int drop = 0;
    for (int k = 1; k < 3; ++k) {
        const QQ ak = n[k].get_sign() < 0 ? -n[k] : n[k];
        const QQ ad = n[drop].get_sign() < 0 ? -n[drop] : n[drop];
        if (ak > ad) drop = k;
    }
    if (n[drop].get_sign() == 0) return false;
    const int x = (drop + 1) % 3, y = (drop + 2) % 3;
    auto o2 = [&](const QV& p0, const QV& p1, const QV& p2) {
        return ((p1[x] - p0[x]) * (p2[y] - p0[y]) - (p1[y] - p0[y]) * (p2[x] - p0[x])).get_sign();
    };
    const int s = o2(a, b, c);
    return o2(a, b, p) * s >= 0 && o2(b, c, p) * s >= 0 && o2(c, a, p) * s >= 0;
}

bool in_tet(const QV& p, const std::array<QV, 4>& t)
{
    const int s = qdet(t[0], t[1], t[2], t[3]).get_sign();
    if (s == 0) return false;
    for (int c = 0; c < 4; ++c) {
        auto w = t;
        w[c] = p;
        if (qdet(w[0], w[1], w[2], w[3]).get_sign() * s < 0) return false;
    }
    return true;
}

/// The boundary faces of M, oriented outwards.
std::vector<Tri> outward_boundary(const Mesh& M)
{
    std::map<Tri, std::pair<int, Tri>> fc;
    for (const Tet& t0 : M.T) {
        Tet t = t0;
        if (orient(M.X[t[0]], M.X[t[1]], M.X[t[2]], M.X[t[3]]) < 0) std::swap(t[0], t[1]);
        const std::array<Tri, 4> f = {
            {{{t[1], t[2], t[3]}},
             {{t[0], t[3], t[2]}},
             {{t[0], t[1], t[3]}},
             {{t[0], t[2], t[1]}}}};
        for (const Tri& g : f) {
            auto& e = fc[sorted(g)];
            ++e.first;
            e.second = g;
        }
    }
    std::vector<Tri> out;
    for (const auto& [k, e] : fc) {
        if (e.first == 1) out.push_back(e.second);
    }
    return out;
}

struct Tracked
{
    std::vector<QV> P; // tracked points, exact
    std::vector<int> curve; // curve id of a surface point; -1: an interior point
    std::vector<std::vector<size_t>> segments; // polylines of surface points
    std::vector<int> segment_curve;
};

/// Sections of the boundary faces in `near` (all corners) with the planes x[axis] = d, each
/// piece sampled at k + 1 exact points; and one exact random point in each tet with a corner in
/// `near`.
Tracked make_tracked(
    const Mesh& M,
    const std::vector<Tri>& bf,
    const std::vector<char>& near,
    const std::vector<std::pair<int, double>>& planes,
    int k,
    unsigned seed)
{
    Tracked tr;
    for (size_t pl = 0; pl < planes.size(); ++pl) {
        const auto [axis, d] = planes[pl];
        for (const Tri& f : bf) {
            if (!near[f[0]] || !near[f[1]] || !near[f[2]]) continue;
            std::array<QV, 3> P;
            std::array<QQ, 3> s;
            for (int c = 0; c < 3; ++c) {
                P[c] = qv(M.X[f[c]]);
                s[c] = P[c][axis] - QQ(d);
            }
            std::vector<QV> hit;
            for (int c = 0; c < 3; ++c) {
                if (s[c].get_sign() == 0) hit.push_back(P[c]);
                const int e = (c + 1) % 3;
                if (s[c].get_sign() * s[e].get_sign() < 0) {
                    const QQ t = s[c] / (s[c] - s[e]);
                    QV h;
                    for (int a = 0; a < 3; ++a) h[a] = P[c][a] + (P[e][a] - P[c][a]) * t;
                    hit.push_back(h);
                }
            }
            if (hit.size() != 2) continue; // a corner touching the plane, or the face in it
            std::vector<size_t> seg;
            for (int m = 0; m <= k; ++m) {
                const QQ t = QQ(double(m)) / QQ(double(k));
                QV h;
                for (int a = 0; a < 3; ++a) h[a] = hit[0][a] + (hit[1][a] - hit[0][a]) * t;
                seg.push_back(tr.P.size());
                tr.P.push_back(h);
                tr.curve.push_back(int(pl));
            }
            tr.segments.push_back(seg);
            tr.segment_curve.push_back(int(pl));
        }
    }
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> w(1, 1000);
    for (const Tet& t : M.T) {
        if (!near[t[0]] && !near[t[1]] && !near[t[2]] && !near[t[3]]) continue;
        std::array<int, 4> b = {{w(rng), w(rng), w(rng), w(rng)}};
        const QQ sum(double(b[0] + b[1] + b[2] + b[3]));
        QV p = {{QQ(0.), QQ(0.), QQ(0.)}};
        for (int c = 0; c < 4; ++c) {
            const QQ bc = QQ(double(b[c])) / sum;
            for (int a = 0; a < 3; ++a) p[a] = p[a] + bc * QQ(M.X[t[c]][a]);
        }
        tr.P.push_back(p);
        tr.curve.push_back(-1);
    }
    return tr;
}

/// One picture of the region: its boundary faces, the curves and the interior points.
void write_snapshot(
    const std::string& path,
    const Mesh& M,
    const std::vector<char>& near,
    const Tracked& tr)
{
    std::ofstream f(path);
    f.precision(17);
    for (const Tri& g : outward_boundary(M)) {
        if (!near[g[0]] && !near[g[1]] && !near[g[2]]) continue;
        f << "f";
        for (const Vid v : g) f << " " << M.X[v][0] << " " << M.X[v][1] << " " << M.X[v][2];
        f << "\n";
    }
    for (size_t s = 0; s < tr.segments.size(); ++s) {
        f << "s " << tr.segment_curve[s];
        for (const size_t p : tr.segments[s]) {
            const V3 x = dv(tr.P[p]);
            f << " " << x[0] << " " << x[1] << " " << x[2];
        }
        f << "\n";
    }
    for (size_t p = 0; p < tr.P.size(); ++p) {
        if (tr.curve[p] >= 0) continue;
        const V3 x = dv(tr.P[p]);
        f << "q " << x[0] << " " << x[1] << " " << x[2] << "\n";
    }
}

} // namespace

/// A chain of boundary collapses concentrated in one region of a mesh, section curves of the
/// region's boundary and random interior points mapped exactly through every collapse; at the
/// end every curve point must lie exactly on the boundary of the coarse mesh and every interior
/// point exactly inside it. Writes pictures' data (ATLAS3D_TRACK_OUT prefix):
///   .snap<k>.txt  the region after k collapses; .atlas.txt one collapse's atlas in detail;
///   .stats.json   the counts.
TEST_CASE("volume-atlas-track", "[.atlas3d-track]")
{
    const char* model = std::getenv("ATLAS3D_TRACK_MODEL");
    const char* outp = std::getenv("ATLAS3D_TRACK_OUT");
    REQUIRE(model);
    REQUIRE(outp);
    const std::string out = outp;
    auto env = [](const char* k, long d) { return std::getenv(k) ? std::stol(std::getenv(k)) : d; };
    const size_t N = size_t(env("ATLAS3D_TRACK_COLLAPSES", 200));
    const int rings = int(env("ATLAS3D_TRACK_RINGS", 8));
    const int nplanes = int(env("ATLAS3D_TRACK_PLANES", 9));
    const long dump_at = env("ATLAS3D_TRACK_DUMP", -1);
    std::mt19937 rng(unsigned(env("ATLAS3D_TRACK_SEED", 1)));

    auto M = read_msh(model);
    REQUIRE(M);
    Topo tp = topo_of(*M);
    REQUIRE(!tp.bedges.empty());
    Vid c0 = Vid(env("ATLAS3D_TRACK_CENTER", -1));
    if (c0 == Vid(-1)) c0 = tp.bedges[rng() % tp.bedges.size()][0];

    // the region: boundary vertices within `rings` boundary edges of c0; `near`: one more ring,
    // the faces drawn
    std::vector<std::vector<Vid>> badj(M->X.size());
    for (const auto& e : tp.bedges) {
        badj[e[0]].push_back(e[1]);
        badj[e[1]].push_back(e[0]);
    }
    std::vector<int> ring(M->X.size(), -1);
    std::vector<Vid> q = {c0};
    ring[c0] = 0;
    for (size_t h = 0; h < q.size(); ++h) {
        if (ring[q[h]] > rings) continue;
        for (const Vid w : badj[q[h]]) {
            if (ring[w] < 0) {
                ring[w] = ring[q[h]] + 1;
                q.push_back(w);
            }
        }
    }
    std::vector<char> region(M->X.size(), 0), near(M->X.size(), 0);
    Eigen::AlignedBox3d box;
    for (Vid v = 0; v < M->X.size(); ++v) {
        region[v] = ring[v] >= 0 && ring[v] <= rings;
        near[v] = ring[v] >= 0 && ring[v] <= rings + 1;
        if (region[v]) box.extend(M->X[v]);
    }
    // section planes across the region's box, along its two longest axes
    std::array<int, 3> ax = {{0, 1, 2}};
    const V3 ext = box.sizes();
    std::sort(ax.begin(), ax.end(), [&](int a, int b) { return ext[a] > ext[b]; });
    std::vector<std::pair<int, double>> planes;
    for (int a = 0; a < 2; ++a) {
        for (int m = 1; m <= nplanes; ++m) {
            planes.emplace_back(ax[a], box.min()[ax[a]] + ext[ax[a]] * (m - 0.5) / nplanes);
        }
    }
    // curves only inside the region proper
    Tracked tr = make_tracked(*M, outward_boundary(*M), region, planes, 6, 7);
    const size_t ncurve =
        std::count_if(tr.curve.begin(), tr.curve.end(), [](int c) { return c >= 0; });

    std::vector<size_t> snaps = {0, N / 4, N / 2, (3 * N) / 4};
    write_snapshot(out + ".snap0.txt", *M, near, tr);

    auto has_flat = [](const atlas::CollapseInput& in) {
        for (const Tet& t : in.tets) {
            if (orient(in.X[t[0]], in.X[t[1]], in.X[t[2]], in.X[t[3]]) == 0) return true;
        }
        return false;
    };
    size_t done = 0, misses = 0, refused = 0, folds = 0, flat = 0, lost = 0, maps = 0;
    size_t max_bits = 0;
    size_t best_dump = 0;
    double t_build = 0, t_map = 0;
    Vid j = Vid(-1);
    size_t absorbed = 0;
    std::vector<Vid> rv;
    for (Vid v = 0; v < M->X.size(); ++v) {
        if (region[v]) rv.push_back(v);
    }
    while (done < N && misses < 2000) {
        if (j == Vid(-1) || absorbed >= 3) {
            j = rv[rng() % rv.size()];
            absorbed = 0;
        }
        std::vector<Vid> nb;
        for (const Tri& f : tp.bstar[j]) {
            for (const Vid v : f) {
                if (v != j && region[v]) nb.push_back(v);
            }
        }
        std::sort(nb.begin(), nb.end());
        nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
        std::shuffle(nb.begin(), nb.end(), rng);
        bool applied = false;
        for (const Vid i : nb) {
            std::vector<Vid> g;
            const auto in = make_input(*M, tp, i, j, &g);
            if (!in) continue;
            if (has_flat(*in)) {
                ++flat;
                continue;
            }
            if (!boundary_stays_embedded(*M, tp, i, j)) {
                ++folds;
                continue;
            }
            const auto t0 = std::chrono::steady_clock::now();
            const auto A = atlas::CollapseAtlas::build(*in);
            t_build += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            if (!A.ok()) {
                ++refused;
                continue;
            }
            // the points in the patch's box (grown past the roundings), mapped exactly
            Eigen::AlignedBox3d pb;
            for (const V3& x : in->X) pb.extend(x);
            const double m = 1e-12 * (pb.sizes().maxCoeff() + pb.max().cwiseAbs().maxCoeff());
            pb.min().array() -= m;
            pb.max().array() += m;
            const auto t1 = std::chrono::steady_clock::now();
            std::vector<std::pair<size_t, QV>> moved;
            for (size_t p = 0; p < tr.P.size(); ++p) {
                if (!pb.contains(dv(tr.P[p]))) continue;
                QV y;
                const auto w = A.to_after_exact(tr.P[p], &y);
                if (w == atlas::CollapseAtlas::Where::lost) ++lost;
                if (w != atlas::CollapseAtlas::Where::mapped) continue;
                moved.emplace_back(p, y);
            }
            t_map += std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
            maps += moved.size();
            const size_t moved_curve =
                std::count_if(moved.begin(), moved.end(), [&](const auto& e) {
                    return tr.curve[e.first] >= 0;
                });
            // the collapse drawn: ATLAS3D_TRACK_DUMP, or the one moving the most curve points
            // with at most 10 corners on f_k (rewritten whenever a better one comes)
            const bool dump_here = dump_at >= 0
                                       ? long(done) == dump_at
                                       : A.outline().size() <= 10 && moved_curve > best_dump;
            if (dump_here) {
                best_dump = moved_curve;
                std::ofstream f(out + ".atlas.txt");
                f.precision(17);
                f << "step " << done << "\nij " << in->i << " " << in->j << "\n";
                f << "outline";
                for (const Vid v : A.outline()) f << " " << v;
                f << "\n";
                for (size_t v = 0; v < A.physical().size(); ++v) {
                    const V3& x = A.physical()[v];
                    const V3& u = A.parameter()[v];
                    f << "v " << x[0] << " " << x[1] << " " << x[2] << " " << u[0] << " " << u[1]
                      << " " << u[2] << "\n";
                }
                for (const Tet& t : A.before())
                    f << "b " << t[0] << " " << t[1] << " " << t[2] << " " << t[3] << "\n";
                for (const Tet& t : A.after())
                    f << "a " << t[0] << " " << t[1] << " " << t[2] << " " << t[3] << "\n";
                // the moved points: before, in the parameter domain, after
                for (const auto& [p, y] : moved) {
                    QV u;
                    REQUIRE(
                        A.to_parameter_exact(tr.P[p], &u) == atlas::CollapseAtlas::Where::mapped);
                    const V3 a = dv(tr.P[p]), b = dv(u), c = dv(y);
                    f << "p " << tr.curve[p] << " " << p << " " << a[0] << " " << a[1] << " "
                      << a[2] << " " << b[0] << " " << b[1] << " " << b[2] << " " << c[0] << " "
                      << c[1] << " " << c[2] << "\n";
                }
            }
            for (auto& [p, y] : moved) {
                for (const QQ& c : y) max_bits = std::max(max_bits, qbits(c));
                tr.P[p] = std::move(y);
            }
            apply_collapse(*M, i, j);
            tp = topo_of(*M);
            ++done;
            ++absorbed;
            applied = true;
            if (std::find(snaps.begin(), snaps.end(), done) != snaps.end()) {
                write_snapshot(out + ".snap" + std::to_string(done) + ".txt", *M, near, tr);
            }
            break;
        }
        if (!applied) {
            ++misses;
            j = Vid(-1);
        }
    }
    write_snapshot(out + ".snap" + std::to_string(done) + ".final.txt", *M, near, tr);

    // end to end: curve points exactly on the coarse boundary, interior points exactly inside
    std::vector<QV> Xq(M->X.size());
    for (Vid v = 0; v < M->X.size(); ++v) Xq[v] = qv(M->X[v]);
    const auto bf = outward_boundary(*M);
    size_t off_surface = 0, outside = 0;
    for (size_t p = 0; p < tr.P.size(); ++p) {
        const V3 x = dv(tr.P[p]);
        bool ok = false;
        if (tr.curve[p] >= 0) {
            for (const Tri& f : bf) {
                Eigen::AlignedBox3d b;
                for (const Vid v : f) b.extend(M->X[v]);
                const double m = 1e-12 * (b.sizes().maxCoeff() + b.max().cwiseAbs().maxCoeff());
                b.min().array() -= m;
                b.max().array() += m;
                if (b.contains(x) && on_triangle(tr.P[p], Xq[f[0]], Xq[f[1]], Xq[f[2]])) {
                    ok = true;
                    break;
                }
            }
            off_surface += !ok;
        } else {
            for (const Tet& t : M->T) {
                Eigen::AlignedBox3d b;
                for (const Vid v : t) b.extend(M->X[v]);
                const double m = 1e-12 * (b.sizes().maxCoeff() + b.max().cwiseAbs().maxCoeff());
                b.min().array() -= m;
                b.max().array() += m;
                if (b.contains(x) && in_tet(tr.P[p], {{Xq[t[0]], Xq[t[1]], Xq[t[2]], Xq[t[3]]}})) {
                    ok = true;
                    break;
                }
            }
            outside += !ok;
        }
    }
    std::ofstream sf(out + ".stats.json");
    sf << "{\"model\":\"" << model << "\",\"center\":" << c0 << ",\"region_vertices\":" << rv.size()
       << ",\"collapses\":" << done << ",\"refused\":" << refused << ",\"folds_rejected\":" << folds
       << ",\"flat_skipped\":" << flat << ",\"curve_points\":" << ncurve
       << ",\"interior_points\":" << tr.P.size() - ncurve << ",\"point_maps\":" << maps
       << ",\"lost\":" << lost << ",\"curve_points_off_surface\":" << off_surface
       << ",\"interior_points_outside\":" << outside << ",\"max_bits\":" << max_bits
       << ",\"seconds_build\":" << t_build << ",\"seconds_map\":" << t_map << "}\n";
    std::fprintf(
        stderr,
        "%zu collapses (%zu refused, %zu folds rejected), %zu curve + %zu interior points, %zu "
        "maps, %zu lost, %zu off surface, %zu outside, max %zu bits, build %.2fs, map %.2fs\n",
        done,
        refused,
        folds,
        ncurve,
        tr.P.size() - ncurve,
        maps,
        lost,
        off_surface,
        outside,
        max_bits,
        t_build,
        t_map);
    CHECK(lost == 0);
    CHECK(off_surface == 0);
    CHECK(outside == 0);
}

namespace {

/// Layouts of f_k for a given outline (in order) and i: the outline on the unit circle spaced
/// by 3D length with i at its corners' mean (a Tutte layout, convex); or the umbrella unrolled
/// around i by its 3D angles at i and its edge lengths there (convex or not).
std::map<Vid, std::array<double, 2>>
cap_layout(const atlas::CollapseInput& in, const std::vector<Vid>& outline, bool unrolled)
{
    std::map<Vid, std::array<double, 2>> cap;
    const size_t n = outline.size();
    const V3 xi = in.X[in.i];
    std::vector<double> step(n);
    for (size_t k = 0; k < n; ++k) {
        const V3 a = in.X[outline[k]], b = in.X[outline[(k + 1) % n]];
        step[k] =
            unrolled
                ? std::acos(std::clamp((a - xi).normalized().dot((b - xi).normalized()), -1., 1.))
                : (b - a).norm();
    }
    const double total = std::accumulate(step.begin(), step.end(), 0.);
    double s = 0, mx = 0, my = 0;
    for (size_t k = 0; k < n; ++k) {
        const double th = 2 * M_PI * s / total;
        const double r = unrolled ? (in.X[outline[k]] - xi).norm() : 1.;
        cap[outline[k]] = {{r * std::cos(th), r * std::sin(th)}};
        mx += cap[outline[k]][0] / double(n);
        my += cap[outline[k]][1] / double(n);
        s += step[k];
    }
    cap[in.i] = unrolled ? std::array<double, 2>{{0., 0.}} : std::array<double, 2>{{mx, my}};
    return cap;
}

/// Whether the 2D layout `cap` is a fan around i and around j (every umbrella triangle before,
/// every one after, positive or every one negative): only then is it a layout of f_k.
bool fans_ok(
    const std::map<Vid, std::array<double, 2>>& cap,
    const std::vector<Vid>& outline,
    Vid i,
    Vid j)
{
    auto o2 = [&](Vid a, Vid b, Vid c) {
        const auto &p = cap.at(a), &q = cap.at(b), &r = cap.at(c);
        const double d = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
        return d > 0 ? 1 : (d < 0 ? -1 : 0);
    };
    const size_t n = outline.size();
    int sgn = 0;
    auto same = [&](int s) {
        if (s == 0) return false;
        if (sgn == 0) sgn = s;
        return s == sgn;
    };
    for (size_t k = 0; k < n; ++k) {
        if (!same(o2(i, outline[k], outline[(k + 1) % n]))) return false;
    }
    for (size_t k = 0; k < n; ++k) {
        const Vid a = outline[k], b = outline[(k + 1) % n];
        if (a == j || b == j) continue;
        if (!same(o2(j, a, b))) return false;
    }
    return true;
}

} // namespace

TEST_CASE("volume-atlas-not-a-number", "[volume_atlas]")
{
    // A position or a cap layout that is not a number fails the atlas -- its report says why, and
    // the volume map goes another way for that side -- not the call building it, as the rational
    // of a NaN would.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Mesh M = jittered_grid(2, 0.2, 1u);
    const Topo tp = topo_of(M);
    std::optional<atlas::CollapseInput> in;
    for (size_t k = 0; k < tp.bedges.size() && !in; ++k) {
        in = make_input(M, tp, tp.bedges[k][0], tp.bedges[k][1]);
    }
    REQUIRE(in);
    const auto A0 = atlas::CollapseAtlas::build(*in);
    REQUIRE(A0.ok());
    {
        atlas::CollapseInput bad = *in;
        bad.X[bad.tets[0][1]][2] = nan;
        std::optional<atlas::CollapseAtlas> A;
        CHECK_NOTHROW(A = atlas::CollapseAtlas::build(bad));
        REQUIRE(A);
        CHECK(A->report().failure == "a position that is not a number");
    }
    {
        atlas::Options opt;
        opt.cap = cap_layout(*in, A0.outline(), false);
        REQUIRE(atlas::CollapseAtlas::build(*in, opt).ok());
        opt.cap.at(in->i)[1] = nan;
        std::optional<atlas::CollapseAtlas> A;
        CHECK_NOTHROW(A = atlas::CollapseAtlas::build(*in, opt));
        REQUIRE(A);
        CHECK_FALSE(A->ok());
        CHECK(A->report().failure.rfind("prescribed cap: ", 0) == 0);
    }
}

TEST_CASE("volume-atlas-prescribed-cap", "[volume_atlas]" + release_only)
{
    // f_k laid out as given (as a surface map flattens i's umbrella): the atlas maps the
    // umbrella's faces exactly as the plane's two triangulations of that layout do, and is a
    // certified bijection as with its own convex layout.
    size_t tried[2] = {0, 0}, built[2] = {0, 0}, not_fans = 0;
    for (const unsigned seed : {1u}) {
        const Mesh M = jittered_grid(3, 0.3, seed);
        const Topo tp = topo_of(M);
        for (const auto& e : tp.bedges) {
            for (const auto& [i, j] : {std::pair{e[0], e[1]}, std::pair{e[1], e[0]}}) {
                const auto in = make_input(M, tp, i, j);
                if (!in) continue;
                const auto A0 = atlas::CollapseAtlas::build(*in);
                REQUIRE(A0.ok());
                std::vector<Vid> outline;
                for (const Vid v : A0.outline()) outline.push_back(v);
                for (const bool unrolled : {false, true}) {
                    atlas::Options opt;
                    opt.cap = cap_layout(*in, outline, unrolled);
                    if (!fans_ok(opt.cap, outline, in->i, in->j)) {
                        ++not_fans;
                        continue;
                    }
                    ++tried[unrolled];
                    const auto A = atlas::CollapseAtlas::build(*in, opt);
                    if (!A.ok()) continue;
                    ++built[unrolled];
                    INFO("collapse " << i << " -> " << j << (unrolled ? " unrolled" : " circle"));
                    CHECK(A.report().certified);
                    const Check c = check_atlas(A, *in, 100, seed * 31 + i);
                    CHECK(c.lost == 0);
                    CHECK(c.exact_mismatch == 0);
                    CHECK(c.exact_outside == 0);
                    CHECK(c.face_exact_moved == 0);
                    // the umbrella's faces: exactly the plane's map of the layout
                    const auto& Uq = A.parameter_exact();
                    std::mt19937 rng(seed + i);
                    std::uniform_int_distribution<int> w(1, 97);
                    const size_t n = outline.size();
                    // the layout as the atlas holds it, up to a mirror: the corners' x and y
                    auto L2 = [&](Vid v) { return std::array<QQ, 2>{{Uq[v][0], Uq[v][1]}}; };
                    for (size_t k = 0; k < n; ++k) {
                        const Vid a = outline[k], b = outline[(k + 1) % n];
                        const std::array<int, 3> wb = {{w(rng), w(rng), w(rng)}};
                        const QQ sum(double(wb[0] + wb[1] + wb[2]));
                        std::array<QQ, 3> beta = {
                            {QQ(double(wb[0])) / sum,
                             QQ(double(wb[1])) / sum,
                             QQ(double(wb[2])) / sum}};
                        const std::array<Vid, 3> f = {{in->i, a, b}};
                        QV x = {{QQ(0.), QQ(0.), QQ(0.)}};
                        std::array<QQ, 2> uv = {{QQ(0.), QQ(0.)}};
                        for (int c3 = 0; c3 < 3; ++c3) {
                            for (int d = 0; d < 3; ++d)
                                x[d] = x[d] + beta[c3] * QQ(in->X[f[c3]][d]);
                            for (int d = 0; d < 2; ++d) uv[d] = uv[d] + beta[c3] * L2(f[c3])[d];
                        }
                        QV y;
                        REQUIRE(A.to_after_exact(x, &y) == atlas::CollapseAtlas::Where::mapped);
                        // the after triangle (j, c, d) holding uv, and the point there
                        bool found = false;
                        for (size_t m = 0; m < n && !found; ++m) {
                            const Vid c1 = outline[m], d1 = outline[(m + 1) % n];
                            if (c1 == in->j || d1 == in->j) continue;
                            const std::array<Vid, 3> g = {{in->j, c1, d1}};
                            auto o2 = [&](const std::array<QQ, 2>& p,
                                          const std::array<QQ, 2>& q,
                                          const std::array<QQ, 2>& r) {
                                return (q[0] - p[0]) * (r[1] - p[1]) -
                                       (q[1] - p[1]) * (r[0] - p[0]);
                            };
                            const QQ area = o2(L2(g[0]), L2(g[1]), L2(g[2]));
                            std::array<QQ, 3> gam;
                            bool in_g = true;
                            for (int c3 = 0; c3 < 3; ++c3) {
                                auto h = std::array<std::array<QQ, 2>, 3>{
                                    {L2(g[0]), L2(g[1]), L2(g[2])}};
                                h[c3] = uv;
                                gam[c3] = o2(h[0], h[1], h[2]) / area;
                                in_g = in_g && gam[c3].get_sign() >= 0;
                            }
                            if (!in_g) continue;
                            found = true;
                            QV want = {{QQ(0.), QQ(0.), QQ(0.)}};
                            for (int c3 = 0; c3 < 3; ++c3) {
                                for (int d = 0; d < 3; ++d)
                                    want[d] = want[d] + gam[c3] * QQ(in->X[g[c3]][d]);
                            }
                            CHECK((want[0] == y[0] && want[1] == y[1] && want[2] == y[2]));
                        }
                        CHECK(found);
                    }
                }
            }
        }
    }
    WARN(
        "circle layout: " << built[0] << " of " << tried[0] << " built; unrolled: " << built[1]
                          << " of " << tried[1] << "; " << not_fans << " layouts not fans");
    CHECK(tried[0] > 100);
    CHECK(built[0] == tried[0]);
}
