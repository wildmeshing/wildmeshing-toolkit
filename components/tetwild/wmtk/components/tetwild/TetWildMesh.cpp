#include <wmtk/io/DataWriter.hpp>

#include "TetWildMesh.h"

#include <tuple>

#include "wmtk/utils/Rational.hpp"

#include <wmtk/utils/AMIPS.h>
#include <wmtk/threading/parallel_for.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SizingField.hpp>
#include <wmtk/utils/TetraQualityUtils.hpp>
#include <wmtk/utils/WindingNumber.hpp>
#include <wmtk/utils/io.hpp>

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <spdlog/fmt/ostr.h>
#include <spdlog/fmt/bundled/format.h>
#include <wmtk/utils/predicates.hpp>
#include <igl/winding_number.h>
#include <igl/write_triangle_mesh.h>
#include <igl/read_triangle_mesh.h>
#include <igl/Timer.h>
#include <igl/orientable_patches.h>
#include <wmtk/utils/EnableWarnings.hpp>
#include <wmtk/utils/GeoUtils.h>
// clang-format on

//#include <paraviewo/HDF5VTUWriter.hpp>
#include <bitset>
#include <limits>
#include <paraviewo/VTUWriter.hpp>
#include <queue>
#include <unordered_set>

namespace wmtk::components::tetwild {

void TetWildMesh::optimization_sanity_checks_extra()
{
    // TetWild's open-boundary diagnostic, read from the tags: every edge still carrying the
    // order2 tag must lie in its tube (tag_order2_edges()). Edges the operations made open
    // carry no tag and are not checked.
    if (!m_track_feature_edges || !m_order2_edge_envelope) return;
    for (const Tuple& e : get_edges()) {
        FeatureEdgeAttributes order2 = m_feature_edge_attribute[e.eid(*this)];
        if (!order2.has(FeatureEdgeAttributes::order2)) continue;
        order2.m_kinds = FeatureEdgeAttributes::order2; // its order-2 tubes only
        const size_t v1 = e.vid(*this);
        const size_t v2 = e.switch_vertex(*this).vid(*this);
        if (tagged_edge_leaves_tube(
                order2,
                m_vertex_attribute[v1].m_posf,
                m_vertex_attribute[v2].m_posf) != 0) {
            logger().warn("Open-boundary edge ({},{}) is outside its tube.", v1, v2);
        }
    }
}

size_t TetWildMesh::refine_sizing_around_worst(double max_energy)
{
    const int n_rings = std::max(0, m_params.stuck_refine_rings);
    // Clamped above, as the original TetWild's updateScalarField target does by ratcheting
    // down from 1e6. Without the clamp a single
    // degenerate tet (quality MAX_ENERGY, reported as 4.6e16) sets filter_energy to 4.6e14,
    // and select_worst_cells then picks out only the degenerate tets -- refinement stops
    // seeing the merely-bad ones it exists to fix.
    const double filter_energy = std::min(std::max(max_energy / 100, m_params.stop_energy), 100.);

    // m_quality stores AMIPS^3, so the energy the "max energy" refers to is its cube root.
    // Frozen (freeze()), a tet with a frozen edge -- two frozen vertices or more -- is no tet to
    // refine around: the edge stays as it is, and the shorter the others, the flatter the tet.
    // One of four frozen vertices is as the input made it, whatever the sizing.
    const auto changeable = [this](size_t tid) {
        if (!m_freezing) return true;
        int n_frozen = 0;
        for (const size_t v : oriented_tet_vids(tid))
            if (is_frozen(v)) ++n_frozen;
        return n_frozen < 2;
    };
    const auto worst = utils::select_worst_cells(
        tet_capacity(),
        [&](size_t tid) { return tuple_from_tet(tid).is_valid(*this) && changeable(tid); },
        [this](size_t tid) { return std::cbrt(m_tet_attribute[tid].m_quality); },
        filter_energy,
        m_params.stuck_refine_num_worst);

    if (worst.empty()) {
        return 0;
    }

    // If force-split is on, record the LONGEST edge of each worst tet. split_all_edges
    // force-splits exactly those edges (bypasses the length gate), so a stuck sliver's
    // long edge is split immediately -- WITHOUT changing the sizing field.
    m_force_split_edges.clear();
    if (m_params.stuck_refine_force_split) {
        for (const auto& [_, tid] : worst) {
            const auto e = utils::longest_edge(
                oriented_tet_vids(tid),
                [this](size_t vid) -> const Vector3d& { return m_vertex_attribute[vid].m_posf; });
            m_force_split_edges.insert(e);
        }
    }

    // Seed the region with the worst tets' vertices, then BFS n_rings hops.
    std::vector<size_t> seeds;
    seeds.reserve(4 * worst.size());
    for (const auto& [_, tid] : worst) {
        for (const size_t v : oriented_tet_vids(tid)) {
            seeds.push_back(v);
        }
    }
    const auto one_ring = [this](size_t v) { return get_one_ring_vids_for_vertex_adj(v); };
    auto region = utils::grow_vertex_region(seeds, n_rings, one_ring);
    // A frozen vertex keeps its sizing: lowered, it would only split the edges from it, each
    // split leaving a tet on a frozen edge or face flatter, with nothing a later pass can do
    // about the frozen side.
    if (m_freezing) {
        for (auto it = region.begin(); it != region.end();)
            it = is_frozen(*it) ? region.erase(it) : std::next(it);
    }

    const auto sizing = [this](size_t v) -> double& {
        return m_vertex_attribute[v].m_sizing_scalar;
    };

    // Apply the multiplicative refinement, clamped at the floor.
    const auto refined = utils::apply_sizing_refinement(
        region,
        m_params.stuck_refine_factor,
        m_params.stuck_refine_floor(),
        sizing);
    utils::warn_if_sizing_at_floor(
        m_warned_sizing_floor,
        region.size(),
        refined.size(),
        m_params.stuck_refine_floor(),
        m_params.l,
        m_params.eps,
        worst.back().first);

    // Grade the refined region into its surroundings (monotone, only lowers). Frozen, the
    // frozen vertices keep their sizing through it as through the refinement (above).
    std::vector<std::pair<size_t, double>> frozen_sizing;
    if (m_freezing) {
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (is_frozen(vid))
                frozen_sizing.emplace_back(vid, m_vertex_attribute[vid].m_sizing_scalar);
        }
    }
    gradation_smooth_sizing(m_params.stuck_refine_gradation, refined);
    for (const auto& [vid, s] : frozen_sizing) m_vertex_attribute[vid].m_sizing_scalar = s;

    // m_quality stores AMIPS^3; report its cube root to match the "max energy".
    logger().info(
        "[stuck-refine] worst {} tets (maxE {:.4}), refined {} of {} region vertices, "
        "filter_energy {:.4}",
        worst.size(),
        worst.back().first,
        refined.size(),
        region.size(),
        filter_energy);
    return refined.size();
}

void bfs_orient(const Eigen::MatrixXi& F, Eigen::MatrixXi& FF, Eigen::VectorXi& C)
{
    Eigen::SparseMatrix<int> A;
    igl::orientable_patches(F, C, A);

    // number of faces
    const int m = F.rows();
    // number of patches
    const int num_cc = C.maxCoeff() + 1;
    Eigen::VectorXi seen = Eigen::VectorXi::Zero(m);

    // Edge sets
    const int ES[3][2] = {{1, 2}, {2, 0}, {0, 1}};

    if (((void*)&FF) != ((void*)&F)) FF = F;

    // loop over patches
    for (int c = 0; c < num_cc; c++) {
        std::queue<int> Q;
        // find first member of patch c
        int cnt = 0;
        for (int f = 0; f < FF.rows(); f++) {
            if (C(f) == c) {
                if (cnt == 0) Q.push(f);
                cnt++;
                //                break;
            }
        }
        if (cnt < 5) continue;

        int cnt_inverted = 0;
        assert(!Q.empty());
        while (!Q.empty()) {
            const int f = Q.front();
            Q.pop();
            if (seen(f) > 0) continue;

            seen(f)++;
            // loop over neighbors of f
            for (Eigen::SparseMatrix<int>::InnerIterator it(A, f); it; ++it) {
                // might be some lingering zeros, and skip self-adjacency
                if (it.value() != 0 && it.row() != f) {
                    const int n = it.row();
                    assert(n != f);
                    // loop over edges of f
                    for (int efi = 0; efi < 3; efi++) {
                        // efi'th edge of face f
                        Eigen::Vector2i ef(FF(f, ES[efi][0]), FF(f, ES[efi][1]));
                        // loop over edges of n
                        for (int eni = 0; eni < 3; eni++) {
                            // eni'th edge of face n
                            Eigen::Vector2i en(FF(n, ES[eni][0]), FF(n, ES[eni][1]));
                            // Match (half-edges go same direction)
                            if (ef(0) == en(0) && ef(1) == en(1)) {
                                // flip face n
                                FF.row(n) = FF.row(n).reverse().eval();
                                cnt_inverted++;
                            }
                        }
                    }
                    // add neighbor to queue
                    Q.push(n);
                }
            }
        }
        if (cnt_inverted < cnt / 2) continue;

        for (int f = 0; f < FF.rows(); f++) {
            if (C(f) == c) FF.row(f) = FF.row(f).reverse().eval();
        }
    }
}

Eigen::MatrixXd TetWildMesh::tet_barycenters(const std::vector<Tuple>& tets) const
{
    Eigen::MatrixXd C = Eigen::MatrixXd::Zero(tets.size(), 3);
    for (size_t i = 0; i < tets.size(); i++) {
        const auto vs = oriented_tet_vids(tets[i]);
        for (size_t v : vs) C.row(i) += m_vertex_attribute[v].m_posf;
        C.row(i) /= 4;
    }
    return C;
}

void TetWildMesh::compute_winding_number(
    const std::vector<Tuple>& tets,
    const Eigen::MatrixXd& barycenters,
    const std::vector<Vector3d>& vertices,
    const std::vector<std::array<size_t, 3>>& faces,
    const std::optional<LabelIds>& bounding)
{
    // With filter_inputs, the tracked faces of those inputs only; all of them otherwise, by the
    // code that ran before the key.
    const bool all_inputs = !bounding;
    const auto bounds = [&](const FaceAttributes& f) {
        return all_inputs || f.labels().intersects(*bounding);
    };
    Eigen::MatrixXd V;
    Eigen::MatrixXi F;
    if (!vertices.empty()) {
        V.resize(vertices.size(), 3);
        F.resize(faces.size(), 3);

        for (size_t i = 0; i < (size_t)V.rows(); i++) {
            V.row(i) = vertices[i];
        }
        for (size_t i = 0; i < (size_t)F.rows(); i++) {
            for (size_t j = 0; j < 3; j++) {
                F(i, j) = (int)faces[i][j];
            }
        }
    } else if (m_tracks_orientation) {
        // The tracked surface with the orientation the input gave it, carried through
        // insertion and every operation: no guessing, so this means what the input winding
        // number means, evaluated on the surface the mesh actually conforms to. Coincident
        // sheets appear as often as they cover a face, and opposite ones cancel.
        if (const size_t n = m_inconsistent_orientation_flips.load(); n > 0) {
            logger().warn(
                "tracked winding number: {} surface flips joined faces not oriented alike (the "
                "tracked surface is folded or inconsistently oriented there), so the orientation "
                "may be inconsistent and the winding number not an integer near them",
                n);
        }
        std::vector<std::array<size_t, 3>> outface;
        if (all_inputs) {
            outface = oriented_tracked_faces();
        } else {
            // oriented_tracked_faces(), of the faces bounds() keeps, each as often as the kept
            // inputs' count on it (SurfaceTagAttributes::orientation_of()). Without
            // WMTK_PER_INPUT_ORIENTATION a face's orientation is one count for all its inputs
            // (SurfaceTagAttributes::m_orientation), not one per input: on a face where a kept
            // input coincides with another the count is of both, and the kept inputs' own is not
            // known. Refused there rather than guessed; with the option each input has its own.
#ifndef WMTK_PER_INPUT_ORIENTATION
            size_t n_shared = 0;
            for (const auto& f : get_faces()) {
                const auto& attr = m_face_attribute[f.fid(*this)];
                const LabelIds& set = attr.labels();
                if (attr.m_is_surface_fs && (!bounding || set.intersects(*bounding)) &&
                    set.count() > 1) {
                    ++n_shared;
                }
            }
            if (n_shared > 0) {
                log_and_throw_error(
                    "filter \"tracked\" with filter_inputs: {} tracked faces carry a named input "
                    "and another input. The orientation is stored per face, not per input, so the "
                    "named inputs' winding number cannot be computed there; use filter \"flood\", "
                    "exact without orientation for inputs that do not overlap themselves",
                    n_shared);
            }
#endif
            for (const auto& f : get_faces()) {
                const auto& attr = m_face_attribute[f.fid(*this)];
                const int o = attr.orientation_of(bounding ? *bounding : attr.labels());
                if (!attr.m_is_surface_fs || o == 0 || !bounds(attr)) continue;
                std::array<size_t, 3> v = get_face_vids(f);
                std::sort(v.begin(), v.end());
                if (o < 0) std::swap(v[1], v[2]);
                for (int k = 0; k < std::abs(o); ++k) outface.push_back(v);
            }
        }
        V = Eigen::MatrixXd::Zero(vert_capacity(), 3);
        for (auto v : get_vertices()) {
            auto vid = v.vid(*this);
            V.row(vid) = m_vertex_attribute[vid].m_posf;
        }
        F.resize(outface.size(), 3);
        for (size_t i = 0; i < outface.size(); i++) {
            F.row(i) << (int)outface[i][0], (int)outface[i][1], (int)outface[i][2];
        }
    } else { // use track to filter, orientation unknown: guess it per patch
        auto outface =
            get_faces_by_condition([&](auto& f) { return f.m_is_surface_fs && bounds(f); });
        V = Eigen::MatrixXd::Zero(vert_capacity(), 3);
        for (auto v : get_vertices()) {
            auto vid = v.vid(*this);
            V.row(vid) = m_vertex_attribute[vid].m_posf;
        }
        F.resize(outface.size(), 3);
        for (auto i = 0; i < outface.size(); i++) {
            F.row(i) << (int)outface[i][0], (int)outface[i][1], (int)outface[i][2];
        }
        // logger().info("Output face size {}", outface.size());
        auto F0 = F;
        Eigen::VectorXi C;
        bfs_orient(F0, F, C);
        // logger().info("BFS orient {}", F.rows());
    }

    // `tets` and their `barycenters` are precomputed once by the caller and shared
    // across the winding-number passes (input / tracked).
    Eigen::VectorXd W;
    wmtk::utils::winding_number(V, F, barycenters, W, NUM_THREADS);
    if (wmtk::utils::orient_winding_number(W)) logger().info("Correcting winding number");
    if (!wmtk::utils::any_winding_number_inside(W)) {
        logger().critical("Still Inverting..., Empty Output");
        return;
    }

    // store winding number in mesh
    if (vertices.empty()) {
        // from tracked surface
        for (int i = 0; i < tets.size(); ++i) {
            const size_t tid = tets[i].tid(*this);
            tet_finalize(tid).m_winding_number_tracked = W(i);
        }
        m_has_tracked_winding_number = true;
    } else {
        // from input surface
        for (int i = 0; i < tets.size(); ++i) {
            const size_t tid = tets[i].tid(*this);
            tet_finalize(tid).m_winding_number_input = W(i);
        }
        m_has_input_winding_number = true;
    }
}

void TetWildMesh::compute_input_winding_numbers(
    const std::vector<Tuple>& tets,
    const Eigen::MatrixXd& barycenters,
    const std::vector<Vector3d>& vertices,
    const std::vector<std::array<size_t, 3>>& faces,
    const std::vector<int>& face_input,
    const int n_inputs,
    const std::optional<LabelIds>& bounding)
{
    assert(faces.size() == face_input.size());
    Eigen::MatrixXd V(vertices.size(), 3);
    for (size_t i = 0; i < vertices.size(); ++i) V.row(i) = vertices[i];
    Eigen::MatrixXi F(faces.size(), 3);
    for (size_t i = 0; i < faces.size(); ++i) {
        F.row(i) << int(faces[i][0]), int(faces[i][1]), int(faces[i][2]);
    }

    // Raw: as each input is oriented in its file.
    Eigen::MatrixXd W_per_input;
    wmtk::utils::winding_number_by_group(
        V,
        F,
        face_input,
        n_inputs,
        barycenters,
        W_per_input,
        NUM_THREADS);
    // With filter_inputs, the sum over those inputs only: the others do not bound the domain.
    Eigen::VectorXd W;
    if (!bounding) {
        W = W_per_input.rowwise().sum();
    } else {
        W = Eigen::VectorXd::Zero(W_per_input.rows());
        for (int p = 0; p < n_inputs; ++p) {
            if (p < max_labels && bounding->contains(LabelId(p))) {
                W += W_per_input.col(p);
            }
        }
    }

    for (int p = 0; p < n_inputs; ++p) {
        Eigen::VectorXd w = W_per_input.col(p);
        if (wmtk::utils::orient_winding_number(w)) {
            logger().info("Correcting winding number for input {}", p);
        }
        if (!wmtk::utils::any_winding_number_inside(w)) {
            logger().warn("No winding number above 0.5 for input {}", p);
        }
        W_per_input.col(p) = w;
    }
    if (wmtk::utils::orient_winding_number(W)) logger().info("Correcting winding number");
    const bool whole_inside = wmtk::utils::any_winding_number_inside(W);
    if (!whole_inside) {
        logger().critical("Still Inverting..., Empty Output");
    }

    for (size_t i = 0; i < tets.size(); ++i) {
        auto& a = tet_finalize(tets[i].tid(*this));
        a.m_winding_number_per_input.resize(n_inputs);
        for (int p = 0; p < n_inputs; ++p) a.m_winding_number_per_input[p] = W_per_input(i, p);
        // Left at its default when no tet is inside, as compute_winding_number leaves it.
        if (whole_inside) a.m_winding_number_input = W(i);
    }
    m_has_input_winding_number = whole_inside;
}

void TetWildMesh::filter_with_input_surface_winding_number()
{
    std::vector<size_t> rm_tids;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!wmtk::utils::winding_number_inside(tet_finalize(tid).m_winding_number_input)) {
            rm_tids.emplace_back(tid);
        }
    }

    remove_tets_by_ids(rm_tids);
}

void TetWildMesh::filter_with_tracked_surface_winding_number()
{
    std::vector<size_t> rm_tids;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!wmtk::utils::winding_number_inside(tet_finalize(tid).m_winding_number_tracked)) {
            rm_tids.emplace_back(tid);
        }
    }

    remove_tets_by_ids(rm_tids);
}

void TetWildMesh::filter_with_flood_fill()
{
    std::map<int, size_t> id_counter;

    // find ID that appears the most on the boundary
    for (const Tuple& t : get_faces()) {
        if (t.switch_tetrahedron(*this)) {
            // face is interior
            continue;
        }
        // face is boundary
        const int id = tet_finalize(t.tid(*this)).part_id;

        if (id_counter.count(id) == 0) {
            id_counter[id] = 1;
        } else {
            id_counter[id]++;
        }
    }

    if (id_counter.size() != 1) {
        logger().warn(
            "There were {} flood fill IDs found at the boundary. Using the one with most "
            "occurances.",
            id_counter.size());
    }

    int best_id = id_counter.begin()->first;
    size_t best_count = id_counter.begin()->second;
    for (const auto& [id, count] : id_counter) {
        if (count > best_count) {
            best_id = id;
            best_count = count;
        }
    }

    logger().info("Filter with flood fill ID {}", best_id);

    std::vector<size_t> rm_tids;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (tet_finalize(tid).part_id == best_id) {
            rm_tids.emplace_back(tid);
        }
    }

    remove_tets_by_ids(rm_tids);
}


MeshData TetWildMesh::tet_mesh_data()
{
    consolidate_mesh();
    const auto& vtx = get_vertices();
    const auto& tets = get_tets();
    MeshData m;
    m.V.resize(Eigen::Index(vtx.size()), 3);
    for (size_t k = 0; k < vtx.size(); ++k) {
        m.V.row(Eigen::Index(k)) = m_vertex_attribute[vtx[k].vid(*this)].m_posf;
    }
    auto& T = m.cells[CellType::Tetrahedron].connectivity;
    T.resize(Eigen::Index(tets.size()), 4);
    for (size_t k = 0; k < tets.size(); ++k) {
        const auto vs = oriented_tet_vertices(tets[k]);
        for (int j = 0; j < 4; ++j) T(Eigen::Index(k), j) = int64_t(vs[j].vid(*this));
    }
    return m;
}


void TetWildMesh::init_vertex_order()
{
    // Per-vertex, independent: compute_vertex_order is const (reads connectivity
    // only) and each vid writes only its own m_order slot.
    const std::vector<Tuple> vs = get_vertices();
    threading::parallel_for(
        threading::range(0, vs.size()),
        [&](const threading::range& range) {
            for (size_t k = range.begin(); k < range.end(); ++k) {
                const size_t vid = vs[k].vid(*this);
                m_vertex_attribute[vid].m_order = compute_vertex_order(vid);
            }
        },
        NUM_THREADS);
}

int TetWildMesh::flood_fill(const std::optional<LabelIds>& bounding)
{
    // A face the fill crosses: not tracked, or, with filter_inputs, tracked for other inputs only.
    const bool all_inputs = !bounding;
    const auto crossed = [&](const Tuple& f) {
        const auto& attr = m_face_attribute[f.fid(*this)];
        return !attr.m_is_surface_fs || (!all_inputs && !attr.labels().intersects(*bounding));
    };
    int current_id = 0;
    auto tets = get_tets();
    std::vector<char> visited(tet_capacity(), 0);

    for (const Tuple& t : tets) {
        size_t tid = t.tid(*this);
        if (visited[tid]) continue;

        // std::cout << "for loop current id: " << current_id << std::endl;

        visited[tid] = 1;

        tet_finalize(tid).part_id = current_id;

        auto f1 = t;
        auto f2 = t.switch_face(*this);
        auto f3 = t.switch_edge(*this).switch_face(*this);
        auto f4 = t.switch_vertex(*this).switch_edge(*this).switch_face(*this);

        std::queue<Tuple> bfs_queue;

        if (crossed(f1)) {
            // std::cout << "in 1" << std::endl;
            auto oppo_t = f1.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }
        if (crossed(f2)) {
            // std::cout << "in 2" << std::endl;
            auto oppo_t = f2.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }
        if (crossed(f3)) {
            // std::cout << "in 3" << std::endl;
            auto oppo_t = f3.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }
        if (crossed(f4)) {
            // std::cout << "in 4" << std::endl;
            auto oppo_t = f4.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }

        // std::cout << "while loop current id: ";

        while (!bfs_queue.empty()) {
            auto tmp = bfs_queue.front();
            bfs_queue.pop();
            size_t tmp_id = tmp.tid(*this);
            if (visited[tmp_id]) continue;

            visited[tmp_id] = 1;
            // std::cout << tmp_id << " ";

            tet_finalize(tmp_id).part_id = current_id;

            auto f_tmp1 = tmp;
            auto f_tmp2 = tmp.switch_face(*this);
            auto f_tmp3 = tmp.switch_edge(*this).switch_face(*this);
            auto f_tmp4 = tmp.switch_vertex(*this).switch_edge(*this).switch_face(*this);

            if (crossed(f_tmp1)) {
                auto oppo_t = f_tmp1.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
            if (crossed(f_tmp2)) {
                auto oppo_t = f_tmp2.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
            if (crossed(f_tmp3)) {
                auto oppo_t = f_tmp3.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
            if (crossed(f_tmp4)) {
                auto oppo_t = f_tmp4.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
        }

        // std::cout << std::endl;

        current_id++;
    }
    m_has_parts = true;
    return current_id;
}

void TetWildMesh::save_paraview(const std::string& path, const bool use_hdf5, MeshMap* output)
{
    if (!m_params.output_enabled && !output) return;
    // consolidate_mesh();

    // flood fill
    // int num_parts = flood_fill();
    // std::cout << "flood fill parts: " << num_parts << std::endl;
    const auto vs = get_vertices();
    const auto tets = get_tets();
    const auto faces = get_faces_by_condition([](auto& f) { return f.m_is_surface_fs; });

    MatrixXd V(vert_capacity(), 3);
    MatrixXi T(tet_capacity(), 4);
    MatrixXi F(faces.size(), 3);

    V.setZero();
    T.setZero();
    F.setZero();

    MatrixXd parts(tet_capacity(), 1);
    parts.setZero();
    MatrixXd wn_input(tet_capacity(), 1);
    wn_input.setZero();
    MatrixXd wn_tracked(tet_capacity(), 1);
    wn_tracked.setZero();
    MatrixXd t_energy(tet_capacity(), 1);
    t_energy.setZero();
    std::vector<VectorXd> wn_per_input;
    if (!tets.empty()) {
        wn_per_input.resize(tet_finalize(tets[0].tid(*this)).m_winding_number_per_input.size());
        for (VectorXd& wn : wn_per_input) {
            wn.setZero(tet_capacity());
        }
    }

    VectorXd v_sizing_field(vert_capacity());
    v_sizing_field.setZero();
    VectorXd v_is_rounded(vert_capacity());
    v_is_rounded.setZero();
    VectorXd v_is_on_surface(vert_capacity());
    v_is_on_surface.setZero();
    VectorXd v_is_on_open_boundary(vert_capacity());
    v_is_on_open_boundary.setZero();
    VectorXd v_order(vert_capacity());
    v_order.setZero();

    int index = 0;
    for (const Tuple& t : tets) {
        size_t tid = t.tid(*this);
        parts(index, 0) = tet_finalize(tid).part_id;
        wn_input(index, 0) = tet_finalize(tid).m_winding_number_input;
        wn_tracked(index, 0) = tet_finalize(tid).m_winding_number_tracked;
        t_energy(index, 0) = std::cbrt(m_tet_attribute[tid].m_quality);

        for (size_t i = 0; i < wn_per_input.size(); ++i) {
            wn_per_input[i][index] = tet_finalize(tid).m_winding_number_per_input[i];
        }

        const auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            T(index, j) = (int)vs[j].vid(*this);
        }
        ++index;
    }

    for (size_t i = 0; i < faces.size(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            F(i, j) = (int)faces[i][j];
        }
    }

    for (const auto& v : vs) {
        const auto vid = v.vid(*this);
        V.row(vid) = m_vertex_attribute[vid].m_posf;
        v_sizing_field[vid] = m_vertex_attribute[vid].m_sizing_scalar;
        v_is_rounded[vid] = m_vertex_attribute[vid].m_is_rounded ? 1 : 0;
        v_is_on_surface[vid] = m_vertex_attribute[vid].m_is_on_surface ? 1 : 0;
        v_is_on_open_boundary[vid] =
            vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::order2) ? 1 : 0;
        v_order[vid] = m_vertex_attribute[vid].m_order;
    }

    if (output) T.conservativeResize(tets.size(), 4);
    std::shared_ptr<io::DataWriter> writer;
    if (use_hdf5) {
        log_and_throw_error("Cannot write HDF5");
        // writer = std::make_shared<paraviewo::HDF5VTUWriter>();
    } else {
        writer = std::make_shared<io::DataWriter>(output);
    }

    const auto out_path = path + (use_hdf5 ? ".hdf" : ".vtu");

    // Only the fields the finalization computed: the others would be their defaults.
    if (m_has_parts) writer->add_cell_field("part", parts);
    if (m_has_input_winding_number) writer->add_cell_field("winding_number_input", wn_input);
    if (m_has_tracked_winding_number) writer->add_cell_field("winding_number_tracked", wn_tracked);
    writer->add_cell_field("t_energy", t_energy);
    // The carried fields (carry_tet_fields()), in their type and with their labels.
    size_t carried_col = 0;
    for (const auto& [name, type] : m_carried_fields) {
        MeshAttribute field = type;
        std::visit(
            [&](auto& m) {
                using Scalar = typename std::decay_t<decltype(m)>::Scalar;
                m.setZero(tet_capacity(), m.cols());
                for (size_t i = 0; i < tets.size(); ++i) {
                    const auto& values = m_carried.at(tets[i].tid(*this));
                    for (Eigen::Index j = 0; j < m.cols(); ++j)
                        m(Eigen::Index(i), j) = Scalar(values[carried_col + size_t(j)]);
                }
                carried_col += size_t(m.cols());
            },
            field.values);
        writer->add_cell_field(name, field);
    }
    for (size_t i = 0; i < wn_per_input.size(); ++i) {
        // Named after the input when the caller supplied input_names, as in triwild's MSH
        // groups; otherwise numbered.
        const std::string wn_name = i < m_input_names.size()
                                        ? fmt::format("wn_{}", m_input_names[i])
                                        : fmt::format("wn_{}", i);
        writer->add_cell_field(wn_name, wn_per_input[i]);
    }
    writer->add_field("sizing_field", v_sizing_field);
    writer->add_field("is_rounded", v_is_rounded);
    writer->add_field("on_surface", v_is_on_surface);
    writer->add_field("on_open_boundary", v_is_on_open_boundary);
    writer->add_field("order", v_order);
    if (m_freezing) {
        // freeze(): each vertex's row in the input, -1 for one a split added.
        DataMatrix<int64_t> input_vertex = DataMatrix<int64_t>::Constant(vert_capacity(), 1, -1);
        for (const auto& v : vs) input_vertex(v.vid(*this), 0) = m_input_vertex.at(v.vid(*this));
        writer->add_integer_field("input_vertex", input_vertex);
    }


    writer->write_mesh_and_log(out_path, V, T, paraviewo::CellType::Tetrahedron);

    // surface
    {
        const auto surf_out_path = path + "_surf.vtu";
        std::shared_ptr<io::DataWriter> surf_writer;
        surf_writer = std::make_shared<io::DataWriter>(output);
        surf_writer->add_field("sizing_field", v_sizing_field);
        surf_writer->add_field("is_rounded", v_is_rounded);
        surf_writer->add_field("on_surface", v_is_on_surface);
        surf_writer->add_field("on_open_boundary", v_is_on_open_boundary);
        surf_writer->add_field("order", v_order);

        surf_writer->write_mesh_and_log(surf_out_path, V, F, paraviewo::CellType::Triangle);
    }
}


TetWildMesh::ExportStruct TetWildMesh::export_mesh_data() const
{
    ExportStruct e;

    const auto vs = get_vertices();
    const auto tets = get_tets();
    const auto faces = get_faces_by_condition([](auto& f) { return f.m_is_surface_fs; });

    e.V.resize(vert_capacity(), 3);
    e.T.resize(tet_capacity(), 4);
    e.F.resize(faces.size(), 3);

    e.V.setZero();
    e.T.setZero();
    e.F.setZero();

    e.t_part.resize(tet_capacity(), 1);
    e.t_part.setZero();
    e.t_winding_number_input.resize(tet_capacity(), 1);
    e.t_winding_number_input.setZero();
    e.t_winding_number_tracked.resize(tet_capacity(), 1);
    e.t_winding_number_tracked.setZero();
    e.t_amips.resize(tet_capacity(), 1);
    e.t_amips.setZero();
    if (!tets.empty()) {
        e.t_winding_number_per_input.setZero(
            tet_capacity(),
            tet_finalize(tets[0].tid(*this)).m_winding_number_per_input.size());
    }

    int index = 0;
    for (const Tuple& t : tets) {
        size_t tid = t.tid(*this);
        e.t_part(index, 0) = tet_finalize(tid).part_id;
        e.t_winding_number_input(index, 0) = tet_finalize(tid).m_winding_number_input;
        e.t_winding_number_tracked(index, 0) = tet_finalize(tid).m_winding_number_tracked;
        e.t_amips(index, 0) = std::cbrt(m_tet_attribute[tid].m_quality);

        for (size_t i = 0; i < (size_t)e.t_winding_number_per_input.cols(); ++i) {
            e.t_winding_number_per_input(index, i) =
                tet_finalize(tid).m_winding_number_per_input[i];
        }

        const auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            e.T(index, j) = vs[j].vid(*this);
        }
        ++index;
    }

    for (size_t i = 0; i < faces.size(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            e.F(i, j) = (int)faces[i][j];
        }
    }

    for (const auto& v : vs) {
        const auto vid = v.vid(*this);
        e.V.row(vid) = m_vertex_attribute[vid].m_posf;
    }

    return e;
}

} // namespace wmtk::components::tetwild
