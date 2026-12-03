#include "LabelChangeBall.hpp"
#include "LabelChangeMeshes.hpp"
#include "LabelChangeSlides.hpp"
#include "LabelChangeTest.hpp"
#include "TopoOffsetTetMesh.h"

#include <wmtk/optimization/AMIPSEnergy.hpp>
#include <wmtk/optimization/SmoothVertex.hpp>
#include <wmtk/optimization/solver.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/RunPass.hpp>
#include <wmtk/utils/SizingField.hpp>
#include <wmtk/utils/TetraQualityUtils.hpp>
#include <wmtk/utils/predicates.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace wmtk {
/// Defined in src/wmtk/TetOptimizerMeshSwaps.cpp and declared in no engine header. The face swap's
/// before-hook ends with it; TopoOffsetTetMesh::swap_face_before() duplicates that hook.
void face_attribute_tracker(
    const TetMesh& m,
    const std::vector<size_t>& incident_tets,
    const TetOptimizerMesh::FaceAttCol& m_face_attribute,
    std::map<std::array<size_t, 3>, TetOptimizerMesh::FaceAttributes>& changed_faces);
} // namespace wmtk

namespace wmtk::components::topological_offset {

/**
 * The 3D optimization phase, the twin of Optimize2d.cpp. The operations themselves -- split,
 * collapse, the swaps, and the driver that sequences them -- are wmtk::TetOptimizerMesh's. What is
 * here is only what the offset knows: where its two tracked surfaces are, how a vertex on the
 * offset surface is allowed to move, and the loop that places the front.
 */

namespace {

/// The crossing step's chart (smooth_after(); Uday 2026-11-25: parametrize the part of the held
/// surface B around the vertex, and take the chain rule into the existing solve). B's input faces
/// near a vertex: each face mapped affinely onto its image in a 2D
/// domain (the caller's Tutte map onto the unit disk, one-to-one), so u names the point x(u) of
/// the face whose image holds u. x is affine on each face (x(u) = x_f + J_f (u - p_f)), so the
/// vertex's energy over u has gradient J^T g and Hessian J^T H J, with no further term.
class ChartProblem : public polysolve::nonlinear::Problem
{
public:
    struct Face
    {
        std::array<Eigen::Vector2d, 3> p; // the image in the plane
        Eigen::Vector3d x0; // x at p[0]
        Eigen::Matrix<double, 3, 2> J; // dx/du
    };
    ChartProblem(std::shared_ptr<polysolve::nonlinear::Problem> inner, std::vector<Face> faces)
        : m_inner(std::move(inner))
        , m_faces(std::move(faces))
    {}
    /// The face whose image holds u, -1 for none.
    int locate(const TVector& u) const
    {
        const Eigen::Vector2d q(u[0], u[1]);
        const auto cr = [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
            return a[0] * b[1] - a[1] * b[0];
        };
        for (size_t i = 0; i < m_faces.size(); ++i) {
            const auto& p = m_faces[i].p;
            const double A = cr(p[1] - p[0], p[2] - p[0]);
            const double l1 = cr(q - p[0], p[2] - p[0]) / A, l2 = cr(p[1] - p[0], q - p[0]) / A;
            if (l1 >= -1e-12 && l2 >= -1e-12 && l1 + l2 <= 1. + 1e-12) return int(i);
        }
        return -1;
    }
    bool map(const TVector& u, TVector& x, int* face = nullptr) const
    {
        const int f = locate(u);
        if (f < 0) return false;
        const Face& F = m_faces[size_t(f)];
        x = F.x0 + F.J * (Eigen::Vector2d(u[0], u[1]) - F.p[0]);
        if (face) *face = f;
        return true;
    }
    double value(const TVector& u) override
    {
        TVector x;
        if (!map(u, x)) return std::numeric_limits<double>::infinity();
        return m_inner->value(x);
    }
    void gradient(const TVector& u, TVector& g) override
    {
        TVector x, gx;
        int f = 0;
        if (!map(u, x, &f)) {
            g = TVector::Zero(2);
            return;
        }
        m_inner->gradient(x, gx);
        g = m_faces[size_t(f)].J.transpose() * gx;
    }
    void hessian(const TVector& u, TMatrix& h) override
    {
        TVector x;
        int f = 0;
        if (!map(u, x, &f)) {
            h = TMatrix::Identity(2, 2);
            return;
        }
        TMatrix hx;
        m_inner->hessian(x, hx);
        const auto& J = m_faces[size_t(f)].J;
        h = J.transpose() * hx * J;
    }
    void hessian(const TVector& u, THessian& h) override
    {
        TMatrix d;
        hessian(u, d);
        h = d.sparseView();
    }
    void solution_changed(const TVector& u) override
    {
        TVector x;
        if (map(u, x)) m_inner->solution_changed(x);
    }
    bool is_step_valid(const TVector& u0, const TVector& u1) override
    {
        TVector x0, x1;
        if (!map(u0, x0) || !map(u1, x1)) return false;
        return m_inner->is_step_valid(x0, x1);
    }

private:
    std::shared_ptr<polysolve::nonlinear::Problem> m_inner;
    std::vector<Face> m_faces;
};

/// The three corners of face `fid` in `tid` as (vid, other, other) for a given vid.
inline std::array<size_t, 3> face_corners_from(
    const std::array<size_t, 4>& tet_vids,
    const int skip)
{
    std::array<size_t, 3> f{};
    int k = 0;
    for (int j = 0; j < 4; ++j) {
        if (j != skip) f[size_t(k++)] = tet_vids[size_t(j)];
    }
    return f;
}
} // namespace

bool TopoOffsetTetMesh::is_edge_on_region(const Tuple& loc)
{
    size_t v1_id = loc.vid(*this);
    auto loc1 = loc.switch_vertex(*this);
    size_t v2_id = loc1.vid(*this);
    if (!m_vertex_extra[v1_id].m_is_on_region || !m_vertex_extra[v2_id].m_is_on_region)
        return false;

    auto tets = get_incident_tets_for_edge(loc);
    std::vector<size_t> n_vids;
    for (auto& t : tets) {
        auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            if (vs[j].vid(*this) != v1_id && vs[j].vid(*this) != v2_id)
                n_vids.push_back(vs[j].vid(*this));
        }
    }
    wmtk::vector_unique(n_vids);

    for (size_t vid : n_vids) {
        auto [_, fid] = tuple_from_face({{v1_id, v2_id, vid}});
        if (face_is_region(fid)) return true;
    }

    return false;
}

bool TopoOffsetTetMesh::is_edge_on_offset(const Tuple& loc)
{
    size_t v1_id = loc.vid(*this);
    auto loc1 = loc.switch_vertex(*this);
    size_t v2_id = loc1.vid(*this);
    if (!m_vertex_extra[v1_id].m_is_on_offset || !m_vertex_extra[v2_id].m_is_on_offset)
        return false;

    auto tets = get_incident_tets_for_edge(loc);
    std::vector<size_t> n_vids;
    for (auto& t : tets) {
        auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            if (vs[j].vid(*this) != v1_id && vs[j].vid(*this) != v2_id)
                n_vids.push_back(vs[j].vid(*this));
        }
    }
    wmtk::vector_unique(n_vids);

    // By its class, or, for a region face the front lies along (both held and front, which keeps
    // its region class), by the labels. As 2D's split_adjust_position().
    for (size_t vid : n_vids) {
        auto [ft, fid] = tuple_from_face({{v1_id, v2_id, vid}});
        if (face_is_offset(fid) ||
            (m_offset_params.label_growth && face_is_offset_surface_live(ft)))
            return true;
    }

    return false;
}

bool TopoOffsetTetMesh::vertex_is_on_surface(const size_t vid) const
{
    // On a tracked face: a region boundary or the offset surface. Not the domain wall, which is
    // no tracked face (the box rule holds it): the substructure queries walk the tracked faces
    // this admits a vertex to (TetMesh::compute_vertex_order() throws for a vertex it admits that
    // has none). Until 2026-11-05 the wall was tracked and counted here, through
    // vertex_is_on_region().
    return m_vertex_extra.at(vid).m_is_on_region || m_vertex_extra.at(vid).m_is_on_offset;
}

bool TopoOffsetTetMesh::face_is_on_surface(const size_t fid) const
{
    return m_face_attribute.at(fid).m_is_surface_fs;
}

void TopoOffsetTetMesh::label_offset_boundary()
{
    // Runs once at the top of the optimization, never again -- as in 2D. It only upgrades the
    // offset surface to its own class: region and input faces keep class 0 and are
    // envelope-checked by the shared operations exactly as in tetwild and simwild.

    // Cell quality, which the shared operations read and keep up to date from here on.
    for (const Tuple& t : get_tets()) {
        m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
    }

    size_t n_off = 0, n_wall_band = 0, n_both = 0;
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (m_face_extra[fid].label != 2) {
            continue; // face not on the offset, skip
        }
        const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
        if (!opp) {
            // The band ran into the domain wall. With no second tet this cannot be classified
            // as offset surface -- and must not be: the wall is no tracked face, and the box rule
            // keeps the box a box.
            ++n_wall_band;
            continue;
        }
        if (m_tet_attribute[f.tid(*this)].label == m_tet_attribute[opp->tid(*this)].label) {
            continue; // face not between different labels, skip
        }

        // BOTH HELD AND FRONT: a region face the front lies along keeps its region class, and so
        // its tube; it is front by the labels (face_is_offset_surface_live()). As 2D's
        // label_offset_boundary() since 2026-11-17; until 2026-11-20 it took the offset class
        // here and with it lost its hold, and the held objects' test could not see it.
        // Under label_growth only (2026-11-20; the loop alone keeps main's rule until agreed).
        if (m_offset_params.label_growth && face_is_region(fid)) {
            ++n_both;
        } else {
            m_face_attribute[fid].m_is_surface_fs = true;
            m_face_attribute[fid].m_surface_class = OFFSET_SURFACE_CLASS;
        }
        ++n_off;

        for (const size_t vid : get_face_vids(f)) {
            m_vertex_extra[vid].m_is_on_offset = true;
            // The base's union flag, and the one the shared operations actually read.
            m_vertex_attribute[vid].m_is_on_surface = true;
        }
    }

    size_t n_reg = 0, n_box = 0;
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        n_reg += face_is_region(fid);
        n_box += (m_face_attribute[fid].m_is_bbox_fs >= 0);
    }
    logger().info(
        "\ttracked faces: {} offset surface ({} of them region faces, both held and front), {} "
        "region boundary (input complex included), {} bbox | {} band faces lying ON the wall",
        n_off,
        n_both,
        n_reg,
        n_box,
        n_wall_band);
}

double TopoOffsetTetMesh::face_offset_term(
    const OffsetPotential3D& pot,
    const Vector3d& pa,
    const Vector3d& pb,
    const Vector3d& pc,
    const int piece) const
{
    // THE face measure, and since 2026-09-24 the only one: the MEAN over the face's stencil of
    // the squared relative error, in units of the tolerance. At every stencil point q of
    // for_each_face_sample():
    //
    //     r(q) = pot.relative_residual(q) / front_conv_frac()
    //          = (signed distance from q to the level set, along the field) / front_conv
    //
    // and the face's term is mean of r^2, so 1 exactly at the bar; its root is the "Nx the bar"
    // figure the logs print. One arithmetic for every reader: the exit and refinement
    // (energy_criterion()) and the debug frames. Not part of the energy (tet_energy()).
    //
    // WHY THE RELATIVE ERROR AND NOT A SAG. The stencil contains the face's CORNERS (order 0 is
    // the corners alone), where an interpolation error is identically zero but a distance to the
    // level set is not. Measuring the distance makes the corners informative, and that is what
    // lets this one number replace both the old per-vertex placement test and the old per-face
    // sag: a face is resolved when its root is within the bar over the whole stencil.
    //
    // WHY THE FIELD IS ASKED, not (Phi(q) - c)/c formed here. That relative FIELD error is the
    // relative distance error only for a field linear in the distance, as the euclidean one is.
    // For the smooth field it is the distance error times delta |dPhi/dd| / c = 3.44 at the
    // default offset_dhat_factor 2, so every face and vertex read 3.44x its real error: on the
    // cube at target_distance_rel 1e-2 / front_conv_rel 1e-4 that bought an extra halving -- 9
    // turns, 80054 front faces and 477 s against the euclidean field's 7 turns, 25006 faces and
    // 75 s on the same offset surface. relative_residual() is the distance to the level set
    // along the field over target_distance for both fields, and for the euclidean one it is
    // still (value - c)/c, so that path is unchanged bit for bit.
    const double level = pot.target_level();
    if (!(level > 0.)) return -1.;
    double sum = 0.;
    size_t n = 0;
    bool unmeasurable = false;
    // EXPERIMENTAL_stencil_type "fem": the mean weighted by the points' lumped area weights
    // (face_stencil_weights(), in for_each_face_sample()'s order); "interior": the plain mean.
    const std::vector<double>* mu = face_stencil_weights();
    double wsum = 0.;
    for_each_face_sample(pa, pb, pc, [&](const Vector3d& q, double, double, double) {
        if (unmeasurable) return;
        const double r = pot.relative_residual(q);
        if (!std::isfinite(r)) {
            unmeasurable = true;
            return;
        }
        if (mu) wsum += (*mu)[n] * (r * r);
        sum += r * r;
        ++n;
    });
    // n == 0 only when stencil_order < 0, which the spec's min refuses; an unmeasurable sample
    // reads the whole face unmeasurable.
    if (unmeasurable || n == 0) return -1.;
    if (!(front_conv_frac_of(piece) > 0.)) return std::numeric_limits<double>::infinity();
    const double dn = double(n);
    return offset_term_weight(piece) * (mu ? wsum : sum / dn);
}

double TopoOffsetTetMesh::face_offset_term(const size_t a, const size_t b, const size_t c) const
{
    // Several entries of offsets: the face's piece's bar (one entry: the run's).
    const std::array<size_t, 3> f{{a, b, c}};
    const int piece = m_offset_params.offsets.size() > 1 ? place_piece(f.data(), 3) : -1;
    return face_offset_term(
        potential_for_edge(a, b),
        m_vertex_attribute[a].m_posf,
        m_vertex_attribute[b].m_posf,
        m_vertex_attribute[c].m_posf,
        piece);
}

double TopoOffsetTetMesh::tet_energy(const size_t tid, const bool band_term) const
{
    // See the declaration. get_quality() is the base's: AMIPS^3 or MAX_ENERGY.
    const double a3 = get_quality(tuple_from_tet(tid));
    const std::array<size_t, 4> vids = oriented_tet_vids(tid);
    Eigen::Matrix3d R;
    if (a3 < MAX_ENERGY && plastic_rest(tid, R)) {
        // use_rest_pose: a plastic cell's AMIPS term is vol A^3 against its stamped rest, the
        // number the smoother's VolAMIPSEnergy3D minimises. Never a band cell (cell_is_plastic()).
        std::array<Vector3d, 4> p;
        for (int k = 0; k < 4; ++k) p[size_t(k)] = m_vertex_attribute[vids[size_t(k)]].m_posf;
        const double v = VolAMIPSEnergy3D::value_of(p, R);
        if (!std::isfinite(v)) return MAX_ENERGY;
        double e = band_amips_weight() * v;
        if (m_repulsion_potential) e += repulsion_cell_term(vids);
        return e;
    }
    // In a TetWild pass a cell's energy is its AMIPS term alone (m_tetwild_pass); there only the
    // logs and frames read it, the rules being TetWild's own (m_op_rules).
    return cell_energy(vids, a3, band_term && !m_tetwild_pass && cell_is_offset_band(tid));
}

bool TopoOffsetTetMesh::plastic_rest(const size_t tid, Eigen::Matrix3d& R) const
{
    // See the declaration. The rest's corners are in the oriented order, as the cell's are.
    if (!cell_is_plastic(tid)) return false;
    const TetAttributes& ta = m_tet_attribute[tid];
    if (!ta.rest_valid) return false;
    for (int k = 1; k < 4; ++k) R.col(k - 1) = ta.rest_pos[size_t(k)] - ta.rest_pos[0];
    return R.determinant() > 0.;
}

void TopoOffsetTetMesh::stamp_rest_cell(const size_t tid)
{
    // See the declaration.
    if (!cell_is_plastic(tid)) return;
    TetAttributes& x = m_tet_attribute[tid];
    const auto vs = oriented_tet_vids(tid);
    for (int i = 0; i < 4; ++i) x.rest_pos[size_t(i)] = m_vertex_attribute[vs[size_t(i)]].m_posf;
    x.rest_valid = true;
}

void TopoOffsetTetMesh::stamp_plastic_rests()
{
    // See the declaration.
    if (!m_plastic_active) return;
    for (const Tuple& t : get_tets()) stamp_rest_cell(t.tid(*this));
}

bool TopoOffsetTetMesh::all_plastic(const std::vector<size_t>& tids) const
{
    // See the declaration.
    if (tids.empty()) return false;
    for (const size_t tid : tids) {
        if (!cell_is_plastic(tid)) return false;
    }
    return true;
}

bool TopoOffsetTetMesh::plastic_tie(
    const std::vector<size_t>& before,
    const std::vector<int>& after_labels) const
{
    // See the declaration.
    if (!m_plastic_active || after_labels.empty()) return false;
    for (const int l : after_labels) {
        if (l == 1 || l == 2) return false; // an elastic cell: the band or the input complex
    }
    return all_plastic(before);
}

double TopoOffsetTetMesh::global_energy() const
{
    // E = int_B (d - delta) / delta dV (as the band term's upper bound) + (w / s^3) sum vol
    // AMIPS^3: every live tet's tet_energy() once.
    double s = 0.;
    for (const Tuple& t : get_tets()) s += tet_energy(t.tid(*this));
    // EXPERIMENTAL_band_volume_rule "surface": the offset term on the front's faces.
    if (surface_energy() && m_offset_potential && !m_tetwild_pass) s += surface_term_total();
    return s;
}

double TopoOffsetTetMesh::offset_energy() const
{
    // int_B (d - delta) / delta dV as band_cell_term() reads it, the band cells only. The settle
    // test reads this, not E: E's AMIPS term changes wherever the mesh is improved, the front
    // moving or not. Measured 2026-10-14 (serial, Geneva settings): splits raised E through the
    // AMIPS term by 0.7-3.6 bar energies per turn on the cube outward.
    // EXPERIMENTAL_band_volume_rule "surface": the face term instead.
    if (surface_energy()) return m_offset_potential ? surface_term_total() : 0.;
    double s = 0.;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (cell_is_offset_band(tid)) s += band_cell_term(oriented_tet_vids(tid));
    }
    return s;
}

std::pair<double, double> TopoOffsetTetMesh::energy_parts() const
{
    // See the declaration. A band cell is never plastic (cell_is_plastic()), so its tet_energy()
    // is cell_energy(vids, A^3, true): the AMIPS part (plus the repulsion term, 0 in the loop)
    // and band_cell_term(), evaluated here apart rather than calling both tet_energy() and
    // band_cell_term(), which would evaluate the band term twice. Per cell k (get_tets() order):
    // its AMIPS part, and its band term where it has one (has_band[k]).
    const std::vector<Tuple> tets = get_tets();
    std::vector<double> amips_k(tets.size(), 0.), band_k(tets.size(), 0.);
    std::vector<char> has_band(tets.size(), 0);
    // EXPERIMENTAL_band_volume_rule "surface": every cell's tet_energy() is its AMIPS part (no
    // cell carries an offset term), and the second part is the face term.
    const bool surface = surface_energy();
    diagnostic_parallel_for(tets.size(), kDiagnosticChunk, [&](const size_t b, const size_t e) {
        for (size_t k = b; k < e; ++k) {
            const size_t tid = tets[k].tid(*this);
            if (surface || !cell_is_offset_band(tid)) {
                amips_k[k] = tet_energy(tid);
                continue;
            }
            const std::array<size_t, 4> vids = oriented_tet_vids(tid);
            const double a3 = get_quality(tets[k]);
            if (a3 >= MAX_ENERGY) {
                amips_k[k] = MAX_ENERGY;
                continue;
            }
            amips_k[k] = cell_energy(vids, a3, false);
            band_k[k] = band_cell_term(vids);
            has_band[k] = 1;
        }
    });
    // Summed serially in cell order, as the loop that evaluated them in place did.
    double amips = 0., band = 0.;
    for (size_t k = 0; k < tets.size(); ++k) {
        amips += amips_k[k];
        if (has_band[k]) band += band_k[k];
    }
    if (surface && m_offset_potential && !m_tetwild_pass) band = surface_term_total();
    return {amips, band};
}

void TopoOffsetTetMesh::log_energy_step(const char* step) const
{
    const auto [amips, band] = energy_parts();
    logger().info(
        "\t[energy step] turn {} {}: E {:.12g} | AMIPS term {:.12g} | band term {:.12g}",
        m_energy_step_turn,
        step,
        amips + band,
        amips,
        band);
}

double TopoOffsetTetMesh::tet_energy_sum(const std::vector<size_t>& tids, const bool band_term)
    const
{
    double s = 0.;
    for (const size_t tid : tids) s += tet_energy(tid, band_term);
    return s;
}

double TopoOffsetTetMesh::band_swept_change(
    const size_t vid,
    const Vector3d& x0,
    const Vector3d& x1,
    ExactBandIntegral::Stats* st) const
{
    // See EXACT SWEPT CHANGE.
    if (x0 == x1) return 0.;
    std::vector<SweptFacesOfPiece> pieces;
    band_swept_faces(vid, x0, pieces);
    return band_swept_sum(x0, x1, pieces, st);
}

void TopoOffsetTetMesh::band_swept_faces(
    const size_t vid,
    const Vector3d& x0,
    std::vector<SweptFacesOfPiece>& pieces) const
{
    // Each boundary face of B_r through vid belongs to one cell of B_r, the cell across it not
    // one (EXACT SWEPT CHANGE, several entries).
    using wmtk::utils::predicates::orient3d;
    using wmtk::utils::predicates::Orientation;
    pieces.clear();
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        if (!cell_is_offset_band(tid)) continue;
        const std::array<size_t, 4> vids = oriented_tet_vids(tid);
        const int r = place_piece(vids.data(), 4);
        for (int i = 0; i < 4; ++i) {
            const size_t p = vids[size_t(i)];
            if (p == vid) continue; // the face opposite vid does not hold it
            const std::array<size_t, 3> f = {
                {vids[size_t((i + 1) % 4)], vids[size_t((i + 2) % 4)], vids[size_t((i + 3) % 4)]}};
            const auto [ft, fid] = tuple_from_face(f);
            (void)fid;
            int64_t o = -1;
            if (ft.tid(*this) != tid) {
                o = int64_t(ft.tid(*this));
            } else if (const std::optional<Tuple> sw = ft.switch_tetrahedron(*this)) {
                o = int64_t(sw->tid(*this));
            }
            if (o >= 0 && cell_is_offset_band(size_t(o)) &&
                place_piece(oriented_tet_vids(size_t(o)).data(), 4) == r) {
                continue; // inside B_r
            }
            std::array<size_t, 2> ab;
            int k = 0;
            for (const size_t u : f) {
                if (u != vid) ab[size_t(k++)] = u;
            }
            Vector3d A = m_vertex_attribute[ab[0]].m_posf, B = m_vertex_attribute[ab[1]].m_posf;
            // (A - x0) x (B - x0) out of B_r, away from the fourth corner: orient3d positive
            // (Shewchuk's sign)
            const Orientation out = orient3d(x0, A, B, m_vertex_attribute[p].m_posf);
            if (out == Orientation::COPLANAR) continue; // a flat cell at x0 bounds nothing
            if (out != Orientation::POSITIVE) std::swap(A, B);
            auto it = std::find_if(pieces.begin(), pieces.end(), [&](const SweptFacesOfPiece& q) {
                return q.piece == r;
            });
            if (it == pieces.end()) it = pieces.insert(pieces.end(), SweptFacesOfPiece{r, {}});
            it->faces.push_back({{A, B}});
        }
    }
}

double TopoOffsetTetMesh::band_swept_sum(
    const Vector3d& x0,
    const Vector3d& x1,
    const std::vector<SweptFacesOfPiece>& pieces,
    ExactBandIntegral::Stats* st) const
{
    // the function the smoother's search model evaluates too (BandVolumeEnergy3D::set_swept()),
    // per piece
    double s = 0.;
    for (const SweptFacesOfPiece& q : pieces) {
        s += BandVolumeEnergy3D::swept_change(
            *band_exact_for(q.piece),
            region_delta(q.piece),
            x0,
            x1,
            q.faces,
            st);
    }
    return s;
}

std::vector<std::pair<size_t, int>> TopoOffsetTetMesh::band_cell_pieces(
    const std::vector<size_t>& tids) const
{
    std::vector<std::pair<size_t, int>> out;
    for (const size_t tid : tids) {
        if (cell_is_offset_band(tid))
            out.push_back({tid, place_piece(oriented_tet_vids(tid).data(), 4)});
    }
    std::sort(out.begin(), out.end());
    return out;
}

double TopoOffsetTetMesh::band_relabel_change(
    const std::vector<size_t>& tids,
    const std::vector<std::pair<size_t, int>>& before) const
{
    // See the declaration and EXACT SWEPT CHANGE, several entries.
    if (m_offset_params.offsets.size() <= 1) return 0.;
    double s = 0.;
    for (const size_t tid : tids) {
        if (!cell_is_offset_band(tid)) continue;
        const auto it = std::lower_bound(
            before.begin(),
            before.end(),
            std::pair<size_t, int>{tid, std::numeric_limits<int>::min()});
        if (it == before.end() || it->first != tid) continue;
        const std::array<size_t, 4> vs = oriented_tet_vids(tid);
        const int r = place_piece(vs.data(), 4);
        if (r != it->second) s += band_cell_term(vs, r) - band_cell_term(vs, it->second);
    }
    return s;
}

double TopoOffsetTetMesh::band_chain_change(
    const std::vector<std::array<size_t, 4>>& old_band,
    const std::vector<std::array<size_t, 4>>& new_band,
    ExactBandIntegral::Stats* st,
    const int piece) const
{
    // See EXACT SWEPT CHANGE: dD = sum of the new band cells' outward faces less the old ones',
    // each face as its sorted vertex triple with the multiplicity of that orientation.
    using wmtk::utils::predicates::orient3d;
    using wmtk::utils::predicates::Orientation;
    const auto P = [&](const size_t v) -> const Vector3d& { return m_vertex_attribute[v].m_posf; };
    std::map<std::array<size_t, 3>, int> dD;
    const auto add = [&](const std::array<size_t, 4>& t, const int sgn) {
        if (orient3d(P(t[0]), P(t[1]), P(t[2]), P(t[3])) == Orientation::COPLANAR) return;
        for (int i = 0; i < 4; ++i) {
            std::array<size_t, 3> f = {
                {t[size_t((i + 1) % 4)], t[size_t((i + 2) % 4)], t[size_t((i + 3) % 4)]}};
            std::sort(f.begin(), f.end());
            // the sorted triple's normal is outward iff orient3d(f, opposite) is positive
            const bool out =
                orient3d(P(f[0]), P(f[1]), P(f[2]), P(t[size_t(i)])) == Orientation::POSITIVE;
            dD[f] += sgn * (out ? 1 : -1);
        }
    };
    for (const auto& t : new_band) add(t, 1);
    for (const auto& t : old_band) add(t, -1);
    std::map<size_t, int> on;
    for (const auto& [f, m] : dD) {
        if (m == 0) continue;
        for (const size_t v : f) ++on[v];
    }
    if (on.empty()) return 0.;
    size_t apex = on.begin()->first;
    for (const auto& [v, n] : on) {
        if (n > on[apex]) apex = v;
    }
    // value() through the value table unless `st` is given (BandVolumeEnergy3D::swept_change()),
    // at the cells' piece's target distance and integral
    const double delta = region_delta(piece);
    const ExactBandIntegral& band_exact = *band_exact_for(piece);
    double s = 0.;
    for (const auto& [f, m] : dD) {
        if (m == 0 || std::find(f.begin(), f.end(), apex) != f.end()) continue; // a flat cone
        const Orientation o = orient3d(P(f[0]), P(f[1]), P(f[2]), P(apex)); // det[f - apex]
        if (o == Orientation::COPLANAR) continue;
        const double sign = o == Orientation::POSITIVE ? 1. : -1.;
        s += double(m) * sign * band_exact.value({{P(apex), P(f[0]), P(f[1]), P(f[2])}}, delta, st);
    }
    return s / delta;
}

double TopoOffsetTetMesh::swap_swept_change(
    const std::vector<std::array<size_t, 4>>& new_band,
    const bool flip)
{
    // See the declaration: an interior swap gives every new cell the ring's one label, so where
    // every band cell is of one piece B_r keeps its region and its boundary
    const SwapRecord& rec = m_swap_record.local();
    std::vector<int> new_piece;
    for (const auto& t : new_band) { // candidates or the cells made: the tags they carry
        const CellTag tag = candidate_tag(t);
        new_piece.push_back(place_piece(t.data(), 4, &tag));
    }
    const int r = !rec.old_piece.empty() ? rec.old_piece.front()
                  : new_piece.empty()    ? -1
                                         : new_piece.front();
    bool one = true;
    for (const int q : rec.old_piece) one = one && q == r;
    for (const int q : new_piece) one = one && q == r;
    if (one) return flip ? band_chain_change(rec.old_band, new_band, nullptr, r) : 0.;
    // Cells of several pieces: each piece's own region change, as one piece's above. Until
    // 2026-11-26 the sum of the new cells' band_cell_term() less the old's, which differs from
    // the region change where value() takes rule (a)'s bound: the swaps' changes were then two
    // bookkeepings of one energy, and a pass could descend forever. MEASURED before (Geneva's
    // one-shot, three touching In bodies, turn 11): a flip of the base|cross wall booked
    // -1.2e-8 as its cells' sum, an interior swap 3 -> 2 of one body booked 0 while its cells'
    // sum rose by +1.2e-8, and the three swaps of the loop repeated without end.
    std::map<int, std::pair<std::vector<std::array<size_t, 4>>, std::vector<std::array<size_t, 4>>>>
        by_piece;
    for (size_t i = 0; i < rec.old_band.size(); ++i)
        by_piece[rec.old_piece[i]].first.push_back(rec.old_band[i]);
    for (size_t i = 0; i < new_band.size(); ++i)
        by_piece[new_piece[i]].second.push_back(new_band[i]);
    double s = 0.;
    for (const auto& [q, cells] : by_piece)
        s += band_chain_change(cells.first, cells.second, nullptr, q);
    return s;
}

bool TopoOffsetTetMesh::swept_accept(
    const size_t vid,
    const std::vector<size_t>& ring,
    const Vector3d& x0,
    const double amips_before,
    SweptCounters& c)
{
    // See the declaration.
    ++c.solves;
    const Vector3d x1 = m_vertex_attribute[vid].m_posf;
    // band_swept_change()'s faces, the same at every halving (band_swept_faces() reads vid's
    // position only for the pieces), and the ring's pieces, read with vid at x0, where the move
    // starts (place_piece() reads a cell's first corner's position where no corner has a piece)
    std::vector<SweptFacesOfPiece> pieces;
    m_vertex_attribute[vid].m_posf = x0;
    band_swept_faces(vid, x0, pieces);
    const std::vector<std::pair<size_t, int>> ring_pieces = band_cell_pieces(ring);
    m_vertex_attribute[vid].m_posf = x1;
    const std::vector<std::shared_ptr<const BandVolumeEnergy3D>>& models = m_swept_model.local();
    for (int k = 0; k <= kSweptHalvings; ++k) {
        if (k > 0) {
            m_vertex_attribute[vid].m_posf = x0 + std::ldexp(1., -k) * (x1 - x0);
            m_vertex_attribute[vid].set_pos_to_posf();
            bool inverted = false;
            for (const size_t t : ring) inverted = inverted || is_inverted(tuple_from_tet(t));
            if (inverted) continue;
            for (const size_t t : ring) set_cell_quality(t, get_quality(tuple_from_tet(t)));
        }
        const double dA = tet_energy_sum(ring, false) - amips_before;
        const Vector3d& x = m_vertex_attribute[vid].m_posf;
        double dB = band_relabel_change(ring, ring_pieces);
        for (size_t i = 0; i < pieces.size(); ++i) {
            const SweptFacesOfPiece& q = pieces[i];
            const ExactBandIntegral& eb = *band_exact_for(q.piece);
            const double delta = region_delta(q.piece);
            double d;
            if (!(i < models.size() && models[i] &&
                  models[i]->swept_value_at(eb, delta, x0, x, q.faces, d))) {
                d = BandVolumeEnergy3D::swept_change(eb, delta, x0, x, q.faces);
            }
            dB += d;
        }
        if (dA + dB <= 0.) { // a NaN refuses; a tie passes
            ++c.accepted[size_t(k)];
            return true;
        }
    }
    ++c.refused;
    return false;
}

int TopoOffsetTetMesh::candidate_label(const std::array<size_t, 4>& vids)
{
    // The candidate's label as swap_after_cells() will write it: the ring's single label for an
    // interior swap, the side of a ring vertex it contains for a surface flip.
    const SwapRecord& rec = m_swap_record.local();
    int label = -1;
    if (!rec.flip) {
        label = m_swap_label.local();
    } else {
        const SwapSurfaceSides& sides = m_swap_sides.local();
        for (const size_t v : vids) {
            const auto it = sides.by_vertex.find(v);
            if (it != sides.by_vertex.end()) {
                label = it->second.second;
                break;
            }
        }
    }
    return label;
}

CellTag TopoOffsetTetMesh::candidate_tag(const std::array<size_t, 4>& vids)
{
    // As candidate_label(): the ring's single tag set, or the side of a ring vertex it contains.
    if (!m_swap_record.local().flip) return m_swap_tag.local();
    const SwapSurfaceSides& sides = m_swap_sides.local();
    for (const size_t v : vids) {
        const auto it = sides.by_vertex.find(v);
        if (it != sides.by_vertex.end()) return it->second.first;
    }
    return CellTag();
}

double TopoOffsetTetMesh::candidate_energy(const std::array<size_t, 4>& vids)
{
    const SwapRecord& rec = m_swap_record.local();
    const int label = candidate_label(vids);
    const double a3 = get_quality(vids);
    // use_rest_pose: a plastic cell the swap creates is stamped at creation (swap_after_cells()),
    // so it reads A = 3 against its own shape -- scored with tet_energy()'s arithmetic for such a
    // cell, value_of() with the rest equal to the cell itself.
    if (m_plastic_active && label != 1 && label != 2 && a3 < MAX_ENERGY) {
        std::array<Vector3d, 4> p;
        for (int k = 0; k < 4; ++k) p[size_t(k)] = m_vertex_attribute[vids[size_t(k)]].m_posf;
        Eigen::Matrix3d R;
        for (int k = 1; k < 4; ++k) R.col(k - 1) = p[size_t(k)] - p[0];
        const double v = VolAMIPSEnergy3D::value_of(p, R);
        if (!std::isfinite(v)) return MAX_ENERGY;
        double e = band_amips_weight() * v;
        if (m_repulsion_potential) e += repulsion_cell_term(vids);
        return e;
    }
    // A swap whose band term cancels leaves it out (tet_energy(), BAND TERM THAT CANCELS), as a
    // TetWild pass leaves it out of every cell.
    const CellTag tag = candidate_tag(vids);
    return cell_energy(vids, a3, label == 2 && !rec.band_cancels && !m_tetwild_pass, &tag);
}

void TopoOffsetTetMesh::swap_record_fill(const bool flip)
{
    // See SwapRecord: what the candidates' labels are read from.
    SwapRecord& rec = m_swap_record.local();
    rec.clear();
    rec.flip = flip;
}

bool TopoOffsetTetMesh::swap_capture_surface_sides(
    const std::vector<size_t>& tids,
    const size_t a,
    const size_t b,
    const size_t c,
    const size_t d)
{
    // See the declaration. The ring of a surface flip is two-sided BY CONSTRUCTION -- that is
    // what makes its faces offset surface -- so demanding one tag and one label for the whole
    // ring, as the interior rule does, can never be satisfied here. Map each ring vertex that is
    // not one of a, b, c, d to the side it belongs to instead.
    auto& sides = m_swap_sides.local();
    sides.by_vertex.clear();
    // Carried to swap_after_cells(), which refreshes exactly these four; see SwapSurfaceSides.
    sides.abcd = {{a, b, c, d}};
    for (const size_t tid : tids) {
        const std::pair<CellTag, int> side{m_tet_attribute[tid].tag, m_tet_attribute[tid].label};
        for (const size_t v : oriented_tet_vids(tid)) {
            if (v == a || v == b || v == c || v == d) continue;
            const auto [it, inserted] = sides.by_vertex.try_emplace(v, side);
            if (!inserted && it->second != side) return false;
        }
    }
    return true;
}

bool TopoOffsetTetMesh::swap_capture_tag(const std::vector<size_t>& tids)
{
    std::map<CellTag, size_t> tag_count;
    std::set<int> labels;
    for (const size_t t : tids) {
        tag_count[m_tet_attribute[t].tag]++;
        labels.insert(m_tet_attribute[t].label);
    }
    // Region membership is read from the construction label, and a swap reuses recycled tet slots
    // carrying whatever label was there before, so the label must be carried across explicitly. A
    // ring spanning two labels has a region boundary running through it, and is refused.
    if (labels.size() > 1) {
        return swap_reject(SwapReject::app_capture_label);
    }
    m_swap_label.local() = *labels.begin();
    // A face between differently tagged tets is the offset surface, so a ring spanning two tags
    // has that surface running through it: refused, because one tag for the whole ring moves it.
    // Do not re-add "majority tag wins"; measured worse -- see git history of this file.
    if (tag_count.size() > 1) {
        return swap_reject(SwapReject::app_capture_tag);
    }

    size_t max_count = 0;
    CellTag max_tag;
    for (const auto& [tag, count] : tag_count) {
        if (count > max_count) {
            max_count = count;
            max_tag = tag;
        }
    }
    m_swap_tag.local() = max_tag;
    return true;
}

bool TopoOffsetTetMesh::swap_before_interior(const std::vector<size_t>& tids)
{
    // m_face_extra and the edge label, as the base's face_attribute_tracker(); swap_after_cells()
    // assigns them.
    face_extra_capture(tids, m_face_extra_swap.local());
    edge_label_capture(tids, m_edge_label_swap.local());
    // Clear whatever the last surface flip on this thread left behind: the flags outlive one
    // operation, and an interior swap is no flip of the offset surface.
    {
        SwapSurfaceSides& sides = m_swap_sides.local();
        sides.worthwhile = false;
        sides.saw_case = false;
        sides.on_complex = false;
        sides.on_sheet = false;
    }
    m_swap_record.local().clear(); // see SwapRecord
    m_swap_turned_before.local() = -1; // an interior swap changes no offset face
    if (!swap_capture_tag(tids)) return false;
    // The energy rule's before-half (see swap_after_cells()): the sum over the ring. A cell's
    // energy is its own corners' and label's, so no cell outside the ring changes energy.
    // use_rest_pose: every new cell takes the ring's one label; an all-plastic swap is an exact
    // tie (plastic_tie()), which the strict rule refuses -- outright, before any case is scored.
    if (plastic_tie(tids, {m_swap_label.local()})) {
        ++m_plastic_tie_swap;
        return false;
    }
    // Without the band term when it cancels (tet_energy(), BAND TERM THAT CANCELS): a ring of
    // band cells has label 2, the label every new cell takes.
    // TetWild's rules (m_op_rules): no sum rule, so no before-half and no record.
    if (tetwild_rules()) return true;
    const bool band_cancels = band_term_cancels(tids);
    m_swap_energy_before.local() = tet_energy_sum(tids, !band_cancels);
    // What the 4-4 / 5-6 case search and the face swap's gate read candidate cells' labels from;
    // see SwapRecord. After the capture, whose single label every new cell takes.
    // A 3-2 has no case search and no gate on cells that do not exist yet: the rule judges it
    // on the real cells in swap_after_cells(), so it needs no record beyond band_cancels.
    if (current_op_kind() != OpKind::swap_32) swap_record_fill(false);
    m_swap_record.local().band_cancels = band_cancels; // after the fill, which clears it
    // "exact_swept": the band cells the swap replaces and their pieces (swap_swept_change())
    if (swept_rule()) {
        SwapRecord& rec = m_swap_record.local();
        for (const size_t t : tids) {
            if (!cell_is_offset_band(t)) continue;
            rec.old_band.push_back(oriented_tet_vids(t));
            rec.old_piece.push_back(place_piece(rec.old_band.back().data(), 4));
        }
    }
    return true;
}

bool TopoOffsetTetMesh::swap_before_surface(
    const std::vector<size_t>& tids,
    const size_t a,
    const size_t b,
    const size_t c,
    const size_t d)
{
    // m_face_extra and the edge label, as the base's face_attribute_tracker(); swap_after_cells()
    // assigns them.
    face_extra_capture(tids, m_face_extra_swap.local());
    edge_label_capture(tids, m_edge_label_swap.local());
    // Re-decided below, for this flip alone. Cleared first, so a refusal on any path below
    // leaves nothing behind for the funnel. swap_before_interior() clears them too.
    {
        SwapSurfaceSides& sides = m_swap_sides.local();
        sides.worthwhile = false;
        sides.saw_case = false;
        sides.on_complex = false;
        sides.on_sheet = false;
    }
    m_swap_record.local().clear(); // see SwapRecord
    m_swap_turned_before.local() = -1; // set below for a flip of the offset surface

    // NOT swap_capture_tag(): that is the interior rule, and on this path it can never pass --
    // the ring of a surface flip always spans band and background, which is what makes its faces
    // offset surface in the first place. Calling it here made every offset-surface flip
    // impossible; the instrumentation counted 5642 of 5642 application refusals on its label
    // test alone. See swap_capture_surface_sides().
    if (!swap_capture_surface_sides(tids, a, b, c, d)) {
        return swap_reject(SwapReject::app_capture_label);
    }

    // The flip replaces surface faces (a,b,c) and (a,b,d) with (a,c,d),(b,c,d). Both must belong
    // to the same tracked surface: a mixed flip would hand a triangle of the input complex to the
    // offset surface, or the reverse, moving the line where one meets the other.
    const auto [ftup_abc, fid_abc] = tuple_from_face(std::array<size_t, 3>{{a, b, c}});
    const auto [ftup_abd, fid_abd] = tuple_from_face(std::array<size_t, 3>{{a, b, d}});
    if (fid_abc == static_cast<size_t>(-1) || fid_abd == static_cast<size_t>(-1)) {
        return swap_reject(SwapReject::app_fid_missing);
    }
    if (m_face_attribute[fid_abc].m_surface_class != m_face_attribute[fid_abd].m_surface_class) {
        return swap_reject(SwapReject::app_class_mismatch);
    }
    // A flip across a junction would detach the new diagonal from one of the boundaries the old
    // faces lay on: a region-class flip is refused unless both faces separate the same two tag
    // sets (the wall counting as its own side), read live off the incident cells. The engine's
    // reason code for it is app_mask_mismatch. An offset-surface flip is
    // swap_capture_surface_sides()'s to judge.
    if (m_face_attribute[fid_abc].m_surface_class != OFFSET_SURFACE_CLASS) {
        const auto sides = [&](const Tuple& ft) {
            const std::optional<Tuple> o = ft.switch_tetrahedron(*this);
            std::pair<CellTag, CellTag> p{
                m_tet_attribute[ft.tid(*this)].tag,
                o ? m_tet_attribute[o->tid(*this)].tag : CellTag{}};
            if (o && p.second < p.first) std::swap(p.first, p.second);
            return std::make_pair(bool(o), p);
        };
        if (sides(ftup_abc) != sides(ftup_abd)) {
            return swap_reject(SwapReject::app_mask_mismatch);
        }
    }
    // The input complex's label goes with the flip (swap_after_cells()): a face of the complex
    // carries its 1 itself, and where no cell beside it is labelled 1 -- an In entry's selection
    // boundary, the wall two In entries share, a sheet, a 'both' entry's boundary -- the closure
    // from the cells (close_labels()) cannot give it back, and the new faces would read as the
    // band. The engine carries the surface's own attributes across a flip the same way
    // (sf_face_attr). A flip replacing a face of the complex and a face off it would move the
    // complex's border, so it is refused as a mixed flip: two face tags side by side, one of them
    // the selection, pass every test above.
    {
        const FaceExtra& x = m_face_extra[fid_abc];
        const FaceExtra& y = m_face_extra[fid_abd];
        if ((x.label == 1) != (y.label == 1)) {
            return swap_reject(SwapReject::app_class_mismatch);
        }
        SwapSurfaceSides& sides = m_swap_sides.local();
        sides.on_complex = x.label == 1;
        sides.on_sheet = x.on_sheet || y.on_sheet; // as FaceExtra::merge()
    }
    // A flip OF THE OFFSET SURFACE -- both faces it replaces on the front, band on one side and
    // background on the other, asked live of the labels rather than read from the cached
    // m_surface_class, since these operations run between one labelling pass and the next -- is
    // followed through the rest of the swap by [flip funnel]. It is judged by the energy rule like
    // every other swap (swap_after_cells()); no rule of its own.
    if (face_is_offset_surface_live(ftup_abc) && face_is_offset_surface_live(ftup_abd)) {
        // growth_mode "individual_op_reject": the turned faces among the two the flip replaces
        // (their band cells are in the ring), for swap_after_cells().
        if (turned_reject_active()) {
            m_swap_turned_before.local() =
                int(face_turned_in(a, b, c, tids)) + int(face_turned_in(a, b, d, tids));
        }
        SwapSurfaceSides& sides = m_swap_sides.local();
        sides.worthwhile = true;
        sides.kind = static_cast<int>(tids.size());
        // The funnel follows real attempts: a screened pass's dry run (see TetMesh::dry_run())
        // is followed by the real attempt, which counts the flip itself.
        if (!dry_run()) {
            ++funnel_offered;
            if (sides.kind >= 3 && sides.kind <= 5) ++funnel_kind[size_t(sides.kind - 3)];
        }
    }

    // The energy rule's before-half (see swap_after_cells()): the sum over the cells the flip
    // replaces. A cell's energy is its own corners' and label's, so the cells beyond the ring --
    // a 3-2's cells beyond (a,c,d) and (b,c,d) among them, whose faces it hands to the other
    // side -- keep theirs.
    // use_rest_pose: each new cell takes a side captured from the ring's vertices; an all-plastic
    // flip is an exact tie (plastic_tie()), which the strict rule refuses -- outright.
    {
        std::vector<int> after_labels;
        for (const auto& [v, side] : m_swap_sides.local().by_vertex) {
            after_labels.push_back(side.second);
        }
        if (plastic_tie(tids, after_labels)) {
            ++m_plastic_tie_swap;
            return swap_reject(SwapReject::app_sag_raised);
        }
    }
    // Without the band term when it cancels (tet_energy(), BAND TERM THAT CANCELS): a ring of
    // band cells has only band sides, and every new cell takes one or the flip is refused.
    // TetWild's rules (m_op_rules): no sum rule, so no before-half and no record.
    if (tetwild_rules()) return true;
    const bool band_cancels = band_term_cancels(tids);
    m_swap_energy_before.local() = tet_energy_sum(tids, !band_cancels);
    // EXPERIMENTAL_band_volume_rule "surface": a flip of the offset surface also trades its two
    // faces (a,b,c), (a,b,d) for (a,c,d), (b,c,d), the same four whichever cells the 4-4 / 5-6
    // case search picks, at positions the swap does not move. Their change is folded into the
    // before-half, so every reader of it -- the case search's gates and swap_after_cells()'s
    // rule -- compares the cells' sum against (cells before) - (faces after - faces before).
    if (surface_energy() && m_swap_sides.local().worthwhile) {
        m_swap_energy_before.local() -= (surface_face_term(a, c, d) + surface_face_term(b, c, d)) -
                                        (surface_face_term(a, b, c) + surface_face_term(a, b, d));
    }
    // What the 4-4 / 5-6 case search reads candidate cells' labels from; see SwapRecord. After
    // swap_capture_surface_sides(), whose sides the new cells take.
    if (current_op_kind() != OpKind::swap_32)
        swap_record_fill(true); // as in swap_before_interior()
    m_swap_record.local().band_cancels = band_cancels; // after the fill, which clears it
    // "exact_swept": the band cells the flip replaces and their pieces (swap_swept_change())
    if (swept_rule()) {
        SwapRecord& rec = m_swap_record.local();
        for (const size_t t : tids) {
            if (!cell_is_offset_band(t)) continue;
            rec.old_band.push_back(oriented_tet_vids(t));
            rec.old_piece.push_back(place_piece(rec.old_band.back().data(), 4));
        }
    }

    // Non-offset surface flips are not refused categorically: the shared swap checks both new
    // triangles with surface_triangle_is_outside(), which holds a held face to m_envelope, and
    // that envelope is the geometric constraint. The class-match and same-boundary refusals above
    // are the topology half. Placement accuracy is the
    // smoothing passes' job and the energy rule's.
    return true;
}

void TopoOffsetTetMesh::warn_if_offset_reaches_domain_boundary() const
{
    // A band face with no opposite tet lies ON the domain boundary: the band ran out of room
    // before reaching target_distance. Counted in vertices as well as faces because the vertices
    // are what is pinned.
    size_t n_faces = 0, n_verts = 0;
    std::vector<bool> counted(vert_capacity(), false);
    for (const Tuple& f : get_faces()) {
        if (f.switch_tetrahedron(*this)) continue; // interior face; the band has room here
        if (!cell_is_offset_band(f.tid(*this))) continue;
        ++n_faces;
        for (const size_t v : get_face_vids(f)) {
            if (!counted[v]) {
                counted[v] = true;
                ++n_verts;
            }
        }
    }
    if (n_faces == 0) return;

    logger().warn(
        "Offset band reaches the domain boundary: {} band faces ({} vertices) lie ON the "
        "bounding box. target_distance ({}) exceeds the clearance between the input complex and "
        "the box, so the offset is CLIPPED there and cannot reach the target distance -- those "
        "vertices are on the frozen bounding box and no operation may move them. They ARE "
        "included in max_dist_err / avg_dist_err (see compute_distance_deviation), so expect the "
        "reported error to be dominated by them and to stay flat across iterations. Reduce "
        "target_distance, or pad the background mesh.",
        n_faces,
        n_verts,
        m_offset_params.target_distance);
}

std::shared_ptr<polysolve::nonlinear::Problem> TopoOffsetTetMesh::amips3_energy(
    const size_t vid) const
{
    // See the declaration. The cells exactly as the shared smoother assembles them for its own
    // AMIPS term (smooth_vertex_3d()): the moving vertex first, orientation preserved.
    std::vector<std::array<double, 12>> cells;
    // use_rest_pose: a plastic cell with a valid rest goes to VolAMIPSEnergy3D against that rest,
    // exactly as tet_energy() reads it; every other cell to CubedAMIPSEnergy3D.
    std::vector<VolAMIPSEnergy3D::Cell> plastic;
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        const std::array<size_t, 4> orig = oriented_tet_vids(tid);
        const auto vs = wmtk::orient_preserve_tet_reorder(orig, vid);
        Eigen::Matrix3d R_orig;
        if (plastic_rest(tid, R_orig)) {
            // The rest's corners re-ordered as vs is: rest_pos is in orig's order.
            const TetAttributes& ta = m_tet_attribute[tid];
            std::array<int, 4> from{};
            for (int k = 0; k < 4; ++k) {
                for (int j = 0; j < 4; ++j) {
                    if (orig[size_t(j)] == vs[size_t(k)]) from[size_t(k)] = j;
                }
            }
            Eigen::Matrix3d R;
            for (int k = 1; k < 4; ++k) {
                R.col(k - 1) = ta.rest_pos[size_t(from[size_t(k)])] - ta.rest_pos[size_t(from[0])];
            }
            std::array<Vector3d, 3> q;
            for (int k = 1; k < 4; ++k) q[size_t(k - 1)] = m_vertex_attribute[vs[k]].m_posf;
            VolAMIPSEnergy3D::Cell c;
            if (VolAMIPSEnergy3D::cell(q, R, c)) {
                plastic.push_back(c);
                continue;
            }
        }
        std::array<double, 12> c;
        for (int k = 0; k < 4; ++k) {
            for (int j = 0; j < 3; ++j) c[size_t(k * 3 + j)] = m_vertex_attribute[vs[k]].m_posf[j];
        }
        cells.push_back(c);
    }
    // (w / s^3) sum vol AMIPS^3, the energy's AMIPS term -- a volume, as the band term is.
    auto elastic = std::make_shared<CubedAMIPSEnergy3D>(std::move(cells), band_amips_weight());
    if (plastic.empty()) return elastic;
    auto sum = std::make_shared<optimization::EnergySum>();
    sum->add_energy(elastic);
    sum->add_energy(std::make_shared<VolAMIPSEnergy3D>(std::move(plastic), band_amips_weight()));
    return sum;
}

bool TopoOffsetTetMesh::smooth_vertex_under_energy(const Tuple& t, const bool front)
{
    // See the declaration. TetOptimizerMesh::smooth_after()'s options, two changes: the objective
    // comes from smoothing_extra_energy() (w_amips 0: the smoother adds no AMIPS term of its own),
    // and the engine's AMIPS^3 veto is replaced by the energy's, on the engine's scope, which
    // includes vertices on a surface. A front vertex (front) takes the same options, solve and
    // rule; where it differs, the line says FRONT. Until 2026-11-17 the front had its own copy of
    // this function (smooth_front_vertex()), which had stopped reading smoothing_mode,
    // project_line_search_steps and project_line_search_nested_steps.
    const size_t vid = t.vid(*this);
    optimization::SmoothVertexOptions opts;
    opts.w_amips = 0.;
    opts.w_envelope = m_params.w_envelope;
    opts.s_amips = m_s_amips;
    opts.s_envelope = m_s_envelope;
    opts.two_stage = false;
    opts.smoothing_mode = m_params.smoothing_mode == "penalty"
                              ? optimization::SmoothVertexOptions::SmoothingMode::Penalty
                              : optimization::SmoothVertexOptions::SmoothingMode::Projected;
    opts.project_line_search_steps = m_params.project_line_search_steps;
    opts.project_line_search_nested_steps = m_params.project_line_search_nested_steps;
    // The engine's veto compares AMIPS^3 alone (smoothing_cell_energy()), and a front vertex must
    // be free to worsen its ring's shape on the way to the level set: off; the energy's veto below.
    opts.quality_veto = false;
    opts.max_step = damping_step(vid); // EXPERIMENTAL_damping; infinity when off
    const Vector3d x0 = std::as_const(m_vertex_attribute)[vid].m_posf;
    // The rule is E itself: the sum of tet_energy() over the ring may not rise (a tie passes, a
    // NaN refuses). Read before the solve and after it, on the mesh: a smoothing move changes no
    // label and moves one vertex, so the one-ring holds every cell whose energy it can change.
    // Refused, TetMesh::smooth_vertex() rolls back the position and the ring's stored qualities;
    // smooth_vertex_3d() has counted the move accepted by then, so it is recounted as a quality
    // refusal and the counters still partition the attempts. A vertex held on a surface takes the
    // engine's projected step, whose acceptance is that rule already (smoothing_ring_energy():
    // strictly below), so it needs no veto here -- FRONT: the veto runs after the projected step
    // too. Every other vertex is vetoed after its solve: the solve descends the vertex's part of
    // E, but a vertex held on the input descends only the AMIPS part (see
    // smoothing_extra_energy()).
    const bool projected =
        !front &&
        opts.smoothing_mode == optimization::SmoothVertexOptions::SmoothingMode::Projected &&
        m_vertex_attribute[vid].m_is_on_surface && smoothing_energy_envelope(vid) != nullptr;
    const std::vector<size_t> ring = get_one_ring_tids_for_vertex(vid);
    // EXPERIMENTAL_band_volume_rule "surface": a front vertex moves its offset faces too; their
    // term joins both sides of the rule, and the projected step reads it through
    // smoothing_ring_energy(), which needs the vertex's name -- FRONT: not named, so its projected
    // step compares the ring without the term, and the veto adds it on both sides.
    const bool surface = surface_energy() && m_vertex_extra[vid].m_is_on_offset;
    if (!front) m_smoothing_vid.local() = vid;
    struct ClearVid
    {
        size_t& v;
        ~ClearVid() { v = size_t(-1); }
    } clear_vid{m_smoothing_vid.local()};
    // "exact_swept": the projected step compares smoothing_ring_energy(), which takes the band
    // term's change from the position at its first call on this vertex; every other move is
    // accepted by swept_accept() (EXACT SWEPT CHANGE), from the ring's AMIPS part before. The
    // vertex is recorded for smoothing_ring_energy() either way: a front vertex held on a region
    // boundary (every one is held since 2026-11-04) takes the projected step, and before it was
    // recorded it read the last non-front vertex's and threw (double_sphere, one round).
    const bool swept = swept_rule();
    if (swept) m_swept_stored.local().vid = vid;
    const double amips_before = swept && !projected ? tet_energy_sum(ring, false) : 0.;
    const double before =
        projected || swept ? 0. : tet_energy_sum(ring) + (surface ? surface_term_at(vid) : 0.);
    // BAND TERM THAT CANCELS (tet_energy()) for the move: the ring's cells tile the star of vid,
    // whose link does not move, and smooth_vertex_3d() refuses a move that inverts one, so a
    // ring of band cells clear of the input's bisectors at the old position and at the new one
    // keeps B, and the veto compares the sums without the band term. The full before-sum is
    // kept for a move that leaves the clear region. MEASURED (cube 1e-2 / 1e-4, front_flux, 15
    // rounds, serial): 412,850 of 1,962,638 non-front vetoes had such a ring, |dB| <= 1.6e-12
    // delta V over it (rounding; 16% exactly 0), and reading dB as 0 flipped 0 of them. Front
    // vertices (a background cell in every ring) and held vertices (an input cell) never have
    // one, so the front does not ask.
    const bool cancels_before = !front && !projected && !swept && band_term_cancels(ring);
    const double before_no_band = cancels_before ? tet_energy_sum(ring, false) : 0.;
    // growth_mode "individual_op_reject": a front vertex moves its offset faces; the move may not
    // raise the turned ones among them (every face it changes goes through vid).
    int turned_before = -1;
    if (turned_reject_active() && m_vertex_extra[vid].m_is_on_offset) {
        std::set<std::array<size_t, 3>> f;
        turned_front_faces_at(vid, f);
        turned_before = int(f.size());
    }
    // FRONT: the change this solve makes to the vertex's own error, 0 when the move is refused
    // and rolled back (see VertexExtra::m_front_change).
    const double r_before = front ? front_vertex_relative_residual(vid) : 0.;
    const auto record_change = [&](const bool moved) {
        if (!front) return;
        VertexExtra& ve = m_vertex_extra[vid];
        ve.m_front_change_group = m_smooth_group;
        const double r_after = moved ? front_vertex_relative_residual(vid) : r_before;
        // in the vertex's piece's bar (one entry: the run's)
        const int piece = m_offset_params.offsets.size() > 1 ? place_piece(&vid, 1) : -1;
        ve.m_front_change = moved ? std::abs(r_after - r_before) / front_conv_frac_of(piece) : 0.;
    };
    // FRONT, DEBUG_crossings (log-only): the ring measures this move can change -- of vid and of
    // every vertex that shares a front face with it -- before the solve.
    std::vector<size_t> nb;
    std::vector<double> nb_before;
    if (front && m_offset_params.debug_crossings) {
        nb.push_back(vid);
        for (const Tuple& ft : offset_surface_faces_live_at(vid)) {
            for (const size_t u : get_face_vids(ft)) nb.push_back(u);
        }
        wmtk::vector_unique(nb);
        for (const size_t u : nb) nb_before.push_back(ring_measure_at(u));
    }
    // FRONT: the solve's own counter, so DEBUG_output can pin its outcome to vid
    // (m_front_solve_log), folded into the pass's m_newton_front, which therefore counts exactly
    // what passing it in counted. At most one solve (two_stage is off), none when
    // smooth_vertex_3d() refuses an already-inverted ring before solving; nothing after the solve
    // touches the solver, so it still holds that solve's state here.
    optimization::NewtonCounters one;
    // FRONT, EXPERIMENTAL_band_volume_rule "front_flux": the band term's exceptions (a curved
    // bisector crossing a piece, a partition that does not tile) are errors, not failed line
    // searches; the shared smoother takes any exception out of a solve for the latter, so the
    // term keeps its message (BandVolumeEnergy3D::front_flux_error()) and it is rethrown here.
    std::string& ff_error = BandVolumeEnergy3D::front_flux_error();
    if (front) ff_error.clear();
    auto& solver = m_solver.local(); // criteria set by smoothing_solver() in smooth_after()
    const bool ok = optimization::smooth_vertex_3d(
        *this,
        t,
        opts,
        solver,
        &m_smooth_rejects,
        front ? &one : &m_newton);
    if (front) {
        if (!ff_error.empty()) {
            const std::string msg = std::move(ff_error);
            ff_error.clear();
            log_and_throw_error("front smoother, vertex {}: {}", vid, msg);
        }
        if (one.solves() > 0) {
            m_newton_front.record(*solver, one.threw.load() > 0);
            if (m_offset_params.debug_output) {
                std::lock_guard<std::mutex> lock(m_front_solve_log_mutex);
                m_front_solve_log.push_back(
                    {vid, int(solver->current_criteria().iterations), int(solver->status()) + 1});
            }
        }
    }
    if (!ok) {
        record_change(false);
        return false;
    }
    if (front) {
        // Diagnostic: the solve's final gradient norm and its ratio to the first one.
        const auto& cr = solver->current_criteria();
        const auto bin = [](double v, int lo) {
            if (!(v > 0.)) return 0;
            return std::clamp(int(std::floor(std::log10(v))) - lo + 1, 0, kGradBins - 1);
        };
        ++m_front_grad_abs[size_t(bin(cr.gradNorm, -14))];
        ++m_front_grad_rel[size_t(bin(cr.relGradNorm, -14))];
        ++m_front_veto_asked;
    }
    const auto refuse = [&]() {
        --m_smooth_rejects.accepted;
        ++m_smooth_rejects.quality;
        record_change(false);
        return false;
    };
    if (swept && !projected) {
        // the exact change, with halvings
        if (!swept_accept(vid, ring, x0, amips_before, front ? m_swept_front : m_swept_nonfront)) {
            if (front) ++m_front_veto_fired;
            return refuse();
        }
    } else if (!projected) {
        const bool cancels = cancels_before && band_term_cancels(ring);
        const double after = tet_energy_sum(ring, !cancels) + (surface ? surface_term_at(vid) : 0.);
        if (!(after <= (cancels ? before_no_band : before))) { // a NaN refuses; a tie passes
            if (front) ++m_front_veto_fired;
            return refuse();
        }
    }
    // the turned-face test at the position kept
    if (turned_before >= 0) {
        std::set<std::array<size_t, 3>> f;
        turned_front_faces_at(vid, f);
        if (int(f.size()) > turned_before) {
            ++m_turned_reject_smooth;
            return refuse();
        }
    }
    record_change(true);
    count_damped_move(vid, x0, opts.max_step);
    if (front && m_offset_params.debug_crossings) {
        for (size_t k = 0; k < nb.size(); ++k) {
            const double after = ring_measure_at(nb[k]);
            if (!(nb_before[k] <= 1.) || !(after > 1.)) continue;
            if (nb[k] == vid) {
                ++m_cross_own;
            } else {
                ++m_cross_neighbour;
            }
        }
    }
    return true;
}

double TopoOffsetTetMesh::damping_step(const size_t vid) const
{
    // See the declaration. Every edge at vid lies in a cell of its one-ring, so the ring's corners
    // other than vid are exactly its neighbours.
    if (!damping_active()) return std::numeric_limits<double>::infinity();
    const Vector3d& x = m_vertex_attribute[vid].m_posf;
    double shortest = std::numeric_limits<double>::infinity();
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        for (const size_t u : oriented_tet_vids(tid)) {
            if (u != vid) shortest = std::min(shortest, (m_vertex_attribute[u].m_posf - x).norm());
        }
    }
    return m_offset_params.damping_factor * shortest;
}

void TopoOffsetTetMesh::count_damped_move(
    const size_t vid,
    const Vector3d& x0,
    const double max_step)
{
    if (!damping_active()) return;
    ++m_damping_moves;
    const double moved = (std::as_const(m_vertex_attribute)[vid].m_posf - x0).norm();
    if (moved >= max_step * (1. - 1e-9)) ++m_damping_bounded;
}

double TopoOffsetTetMesh::swap_edge_44_energy(
    const std::vector<std::array<size_t, 4>>& tets,
    const int op_case)
{
    // See the declaration. The sum of the energy over the cells, double::max() for an inverted
    // one as the base does: the current cells are real and read from the mesh, a candidate's do
    // not exist yet and are scored by candidate_energy(). TetWild's rules (m_op_rules): the
    // base's score, the max of AMIPS^3 over the cells.
    if (tetwild_rules()) return TetOptimizerMesh::swap_edge_44_energy(tets, op_case);
    double e = -1.;
    if (op_case == 0) {
        // The old cells are the ring the before-half already measured (swap_before_interior() /
        // swap_before_surface() -> tet_energy_sum(tids), the same cells the engine passes here as
        // old_tets_conn), so the score is read, not recomputed: one evaluation per operation.
        e = m_swap_energy_before.local();
    } else {
        // Every candidate cell's inversion test before any candidate's energy: a case with an
        // inverted cell scores double::max(), as the base scores it.
        bool inverted = false;
        for (const std::array<size_t, 4>& vids : tets) {
            if (is_inverted(vids)) {
                inverted = true;
                break;
            }
        }
        if (inverted) {
            e = std::numeric_limits<double>::max();
        } else {
            e = 0.; // the candidates' sum
            for (const std::array<size_t, 4>& vids : tets) e += candidate_energy(vids);
            if (swept_rule()) { // the AMIPS terms above, plus the band term's change
                std::vector<std::array<size_t, 4>> nb;
                for (const auto& t : tets) {
                    if (candidate_label(t) == 2) nb.push_back(t);
                }
                e += swap_swept_change(nb, m_swap_record.local().flip);
            }
        }
    }
    if (op_case >= 1) {
        // The engine takes the strictly lowest candidate and does not say which: the lowest is
        // what it commits, if it commits (see SwapRecord::scored_energy).
        SwapRecord& rec = m_swap_record.local();
        rec.scored = true;
        rec.scored_energy = std::min(rec.scored_energy, e);
    }
    SwapSurfaceSides& sides = m_swap_sides.local();
    if (!sides.worthwhile || dry_run()) return e; // the funnel follows real attempts
    if (op_case == 0) {
        sides.case0_energy = e; // the current cells: the score every case has to beat
        return e;
    }
    // a case that survived swap_edge_44_accept_case(), i.e. one that really does make the (c,d)
    // diagonal. The flip is counted once, for the funnel; its cases one by one.
    if (!sides.saw_case) {
        sides.saw_case = true;
        ++funnel_cases;
    }
    if (e == std::numeric_limits<double>::max())
        ++funnel_case_inverted;
    else if (!(e < sides.case0_energy))
        ++funnel_case_not_better;
    else
        ++funnel_case_better;
    return e;
}

double TopoOffsetTetMesh::swap_edge_56_energy(
    const std::vector<std::array<size_t, 4>>& tets,
    const int op_case)
{
    // The same score and the same counting: the engine keeps one hook per swap kind, and the
    // base's two are identical too.
    return swap_edge_44_energy(tets, op_case);
}

bool TopoOffsetTetMesh::swap_face_before(const Tuple& t)
{
    // DUPLICATED from TetOptimizerMesh::swap_face_before() (src/wmtk/TetOptimizerMeshSwaps.cpp),
    // step for step and reject kind for reject kind, because the engine has no energy hook for
    // the face swap's gate (one is a planned follow-up; this override goes with it). Three
    // changes, marked CHANGED: swap_before_interior() runs before the gate instead of after it,
    // since it takes the two cells' sum and fills the record candidate_energy() reads; the gate
    // is on the energy's sum; and every new cell is tested for inversion before any is scored.
    // See the declaration.
    //
    // Every refusal below is counted in the per-kind table alone (swap_reject_kind_only()), so
    // the edge-swap line swap_reject_report() prints is untouched by face swaps.
    // TetWild's rules (m_op_rules): the base itself, its gate on the max of AMIPS^3.
    if (tetwild_rules()) return TetOptimizerMesh::swap_face_before(t);
    if (!TetMesh::swap_face_before(t)) {
        return swap_reject_kind_only(SwapReject::base_before);
    }

    auto& cache = swap_cache.local();
    cache.is_surface_flip = false;

    const SmartTuple tt(*this, t);

    const size_t fid = tt.fid();
    if (m_face_attribute[fid].m_is_surface_fs || m_face_attribute[fid].m_is_bbox_fs >= 0) {
        return swap_reject_kind_only(
            m_face_attribute[fid].m_is_surface_fs ? SwapReject::face_tracked_surface
                                                  : SwapReject::face_tracked_bbox);
    }
    const auto oppo_tet = tt.switch_tetrahedron();
    assert(oppo_tet.has_value() && "Should not swap boundary.");

    const size_t t0 = tt.tid();
    const size_t t1 = oppo_tet.value().tid();
    const std::vector<size_t> twotets{t0, t1};

    // CHANGED: before the gate (the base calls it after), with the same reject kind.
    if (!swap_before_interior(twotets)) {
        return swap_reject_kind_only(SwapReject::interior_hook);
    }

    // CHANGED: the sum of the energy over the two cells, and over the three new cells
    // (candidate_energy()), in place of the stored AMIPS^3 and get_quality(). The two cells' sum
    // was taken by swap_before_interior() just above; it is read, not evaluated a second time.
    double scored = -1.;
    {
        const auto t1_vids = oriented_tet_vids(t1);

        const size_t v0 = tt.vid();
        const size_t v1 = tt.switch_vertex().vid();
        const size_t v2 = tt.switch_edge().switch_vertex().vid();
        const size_t v3 = tt.switch_face().switch_edge().switch_vertex().vid();

        const std::array<size_t, 3> tri{{v0, v1, v2}};

        std::vector<std::array<size_t, 4>> new_tets(3);
        for (size_t i = 0; i < 3; i++) {
            new_tets[i] = t1_vids;
            wmtk::array_replace_inline(new_tets[i], tri[i], v3);
        }
        // CHANGED: every new cell's inversion test before any new cell's energy (the base tests
        // and scores cell by cell), as in swap_edge_44_energy(); an inverted cell now reports
        // face_inverted even when an earlier cell would have reported face_not_better.
        for (const std::array<size_t, 4>& new_tet : new_tets) {
            if (is_inverted(new_tet)) {
                return swap_reject_kind_only(SwapReject::face_inverted);
            }
        }
        // The three cells' sum must fall strictly below the two cells' (a NaN refuses).
        scored = 0.;
        for (const std::array<size_t, 4>& new_tet : new_tets) scored += candidate_energy(new_tet);
        if (!(scored < m_swap_energy_before.local())) {
            return swap_reject_kind_only(SwapReject::face_not_better);
        }
    }
    // perform_sanity_checks: the sum over the three cells is what swap_after_cells() must read.
    SwapRecord& rec = m_swap_record.local();
    rec.scored = true;
    rec.scored_energy = scored;

    face_attribute_tracker(*this, twotets, m_face_attribute, cache.changed_faces);
    // The two cells' edge tags, as the base caches them: swap_face_after(), the base's (the
    // offset has none of its own), restores the three new cells' edges from this cache, so
    // without it they took whatever the thread's previous operation had left there, or nothing.
    // MEASURED on the rod branch (33548e2f26, the same copy): 2 tagged edges when the loop
    // started, at its end 8 rod edges of which 1 still tagged; test swap-face-keeps-edge-tags.
    if (m_track_feature_edges) {
        feature_edges_cache(twotets, cache.changed_edges);
    }
    return true;
}

std::string TopoOffsetTetMesh::flip_funnel_report() const
{
    // See the declaration for how to read it.
    return fmt::format(
        "offset-surface flips {} (3-2 {}, 4-4 {}, 5-6 {}) -> a case was scored for {} -> "
        "reached swap_after_cells {} -> sides captured, energy rule asked {} -> passed it, "
        "committed {} | cases (energy): inverted {}, not better than the current cells {}, "
        "better {}",
        funnel_offered.load(),
        funnel_kind[0].load(),
        funnel_kind[1].load(),
        funnel_kind[2].load(),
        funnel_cases.load(),
        funnel_after_cells.load(),
        funnel_energy.load(),
        funnel_committed.load(),
        funnel_case_inverted.load(),
        funnel_case_not_better.load(),
        funnel_case_better.load());
}

void TopoOffsetTetMesh::flip_funnel_reset()
{
    funnel_offered = 0;
    for (auto& k : funnel_kind) k = 0;
    funnel_cases = 0;
    funnel_case_inverted = 0;
    funnel_case_not_better = 0;
    funnel_case_better = 0;
    funnel_after_cells = 0;
    funnel_energy = 0;
    funnel_committed = 0;
}

void TopoOffsetTetMesh::swap_scoring_check(const std::vector<size_t>& tids, const double after)
{
    // See SwapRecord::scored_energy. The case search and the face gate decided on the record's
    // prediction; the rule below reads the real cells. A difference is a cell scored on a number
    // it does not have -- a record that predicted a face wrong, or a field read differently.
    const SwapRecord& rec = m_swap_record.local();
    if (!rec.scored) return; // a 3-2: nothing was scored before it existed
    ++m_swap_scoring_checked;
    const double scale = std::max(std::abs(after), std::abs(rec.scored_energy));
    if (std::abs(after - rec.scored_energy) <= 1e-9 * scale) return; // a NaN is a mismatch
    const long long n = m_swap_scoring_mismatch++;
    if (n >= 8) return;
    logger().warn(
        "\t[swap scoring] {}: the {} new cells it picked (first tet {}) scored energy "
        "{:.17g} before they existed and read {:.17g} on the mesh (rel {:.3g})",
        op_kind_name(current_op_kind()),
        tids.size(),
        tids.empty() ? size_t(0) : tids.front(),
        rec.scored_energy,
        after,
        std::abs(after - rec.scored_energy) / scale);
}

bool TopoOffsetTetMesh::swap_after_cells(const std::vector<size_t>& tids, bool is_surface_flip)
{
    // m_face_extra, as the base's tracker_assign_after() does m_face_attribute after this hook:
    // a new cell's face that was a face of the old cells keeps its value, every other is reset.
    // A refusal below rolls it back with the rest. The edge label likewise; both are closed once
    // the new cells' labels are written below (close_labels()).
    face_extra_assign(tids, m_face_extra_swap.local());
    edge_label_assign(tids, m_edge_label_swap.local());
    // THE ENERGY RULE for every swap -- interior edge swaps, flips of a tracked surface, face
    // swaps (see tet_energy()): the sum of tet_energy() over the cells the swap made, their labels
    // written below, must be STRICTLY below the sum over the cells it replaced, as
    // swap_before_interior() / swap_before_surface() took it (a NaN refuses). The cells beyond the
    // ring keep their corners and labels and so their energy: this is the swap's whole change of
    // E. Applied HERE on the real cells, and this is THE rule. The 4-4 / 5-6 case search and the
    // face swap's gate apply it earlier, to cells that do not exist yet (candidate_energy(); see
    // tet_energy(), CANDIDATE CELLS), and under perform_sanity_checks the two are compared here. A
    // swap moves no vertex, so both sums are read at the same positions.
    //
    // It is TetWild's swap rule, strictness included, on the energy instead of AMIPS; the
    // engine's AMIPS form of it, swap_quality_allowed(), admits everything. Strict because a
    // swap pass has to terminate: every accepted swap strictly lowers E. Measured without it, when
    // flips of the offset surface were judged on an ABSOLUTE bar (new cells under stop_energy,
    // until 2026-09-25) and a sag rule that let a tie pass: ties on the cube's flat sides (42.8%
    // of the offset faces sag <= 1e-12 at the 5e-2 cube) flipped back and forth -- a 5e-2 run sat
    // in one pass for 25 minutes, and a 1e-3 pass accepted 3020000 flips, 99.997% of them winning
    // under 1e-12 of the bar. The absolute bar existed because strict improvement of AMIPS alone
    // blocked the flips that cut the front's error: whole runs on the deliverable cube accepted no
    // surface flip at all (one pass: 0 of 7636), and at the cube 1e-3, 93.5% of the valence-4
    // surface edges whose flip would cut the sag raised max AMIPS. The energy charges that error
    // too, so such a flip can pass while AMIPS rises.
    //
    // A refusal is rolled back by the engine. It is counted as app_sag_raised, the engine's name
    // for this after-hook refusal (SwapReject lives in the engine, which this does not change);
    // a face swap counts in the per-kind table alone, as the engine counts its own refusals.
    const auto energy_lowered = [&]() {
        // TetWild's rules (m_op_rules): the engine's max rule decided before this hook (3-2 and
        // 4-4: swap_quality_allowed(); 5-6: the case scores; face swap: the gate); no sum rule.
        if (tetwild_rules()) return true;
        // without the band term when the before-sum left it out (BAND TERM THAT CANCELS)
        double after_sum = tet_energy_sum(tids, !m_swap_record.local().band_cancels);
        if (swept_rule()) { // "exact_swept": plus the band term's change (EXACT SWEPT CHANGE)
            std::vector<std::array<size_t, 4>> nb;
            for (const size_t t : tids) {
                if (cell_is_offset_band(t)) nb.push_back(oriented_tet_vids(t));
            }
            after_sum += swap_swept_change(nb, is_surface_flip);
        }
        if (m_params.perform_sanity_checks) swap_scoring_check(tids, after_sum);
        if (after_sum < m_swap_energy_before.local()) return true;
        ++m_volume_reject_swap;
        if (current_op_kind() == OpKind::swap_face) {
            return swap_reject_kind_only(SwapReject::app_sag_raised);
        }
        return swap_reject(SwapReject::app_sag_raised);
    };

    if (!is_surface_flip) {
        // Interior: one tag and one label for the whole ring, captured by swap_capture_tag().
        const CellTag& tag = m_swap_tag.local();
        const int label = m_swap_label.local();
        for (const size_t t : tids) {
            m_tet_attribute[t].tag = tag;
            m_tet_attribute[t].label = label;
            // use_rest_pose: a cell the swap creates is stamped at creation, before the energy
            // rule reads it (candidate_energy() scores it the same way).
            stamp_rest_cell(t);
        }
        close_labels(tids);
        if (m_repulsion_potential && !repulsion_embedding_kept(tids)) {
            ++m_repulsion_embed_refused;
            return false;
        }
        if (!energy_lowered()) return false;
        ++iter_cnt_swap;
        return true;
    }

    SwapSurfaceSides& sides = m_swap_sides.local();
    if (sides.worthwhile) ++funnel_after_cells;

    // Surface flip: the ring is two-sided and the flip keeps both sides, so each new cell takes
    // the side of a ring vertex it contains (swap_capture_surface_sides()). A cell containing no
    // ring vertex cannot be placed on a side and the flip is refused rather than guessed -- the
    // base turns that into a rollback. Two ring vertices disagreeing inside one new cell means
    // the flip would straddle the interface, which is the case this must not let through.
    for (const size_t t : tids) {
        const std::pair<CellTag, int>* side = nullptr;
        for (const size_t v : oriented_tet_vids(t)) {
            const auto it = sides.by_vertex.find(v);
            if (it == sides.by_vertex.end()) continue;
            if (side != nullptr && *side != it->second) {
                return swap_reject(SwapReject::app_after_side_conflict);
            }
            side = &it->second;
        }
        if (side == nullptr) return swap_reject(SwapReject::app_after_no_side);
        m_tet_attribute[t].tag = side->first;
        m_tet_attribute[t].label = side->second;
        stamp_rest_cell(t); // created by the swap: stamped at creation, as above
    }
    // The two new surface faces take what the two old ones carried (swap_before_surface()).
    for (const auto& f :
         {std::array<size_t, 3>{{sides.abcd[0], sides.abcd[2], sides.abcd[3]}},
          std::array<size_t, 3>{{sides.abcd[1], sides.abcd[2], sides.abcd[3]}}}) {
        FaceExtra& x = m_face_extra[std::get<1>(tuple_from_face(f))];
        if (sides.on_complex) x.label = 1;
        x.on_sheet = sides.on_sheet;
    }
    close_labels(tids);
    // growth_mode "individual_op_reject": the flip may not raise the turned faces among the two it
    // changes -- (a,b,c), (a,b,d) out, (a,c,d), (b,c,d) in, whose band cells are new cells now.
    // Counted as app_sag_raised, the engine's name for a flip that makes the surface worse.
    if (const int before = m_swap_turned_before.local(); before >= 0) {
        const auto& q = sides.abcd;
        const int after = int(face_turned_in(q[0], q[2], q[3], tids)) +
                          int(face_turned_in(q[1], q[2], q[3], tids));
        if (after > before) {
            ++m_turned_reject_swap;
            return swap_reject(SwapReject::app_sag_raised);
        }
    }
    if (sides.worthwhile) ++funnel_energy;
    if (m_repulsion_potential && !repulsion_embedding_kept(tids)) {
        ++m_repulsion_embed_refused;
        return false;
    }
    if (!energy_lowered()) return false;
    // Only now, with every new cell's label written: the refresh reads labels, so it has to run
    // after the loop that sets them. The flip's net surface change is -(a,b,c) -(a,b,d) +(a,c,d)
    // +(b,c,d), so a and b can lose their last offset face and c and d can gain their first; no
    // other vertex's answer moves. This runs before the base's Hausdorff check on the two new
    // surface faces, so a flip refused there is rolled back -- m_vertex_extra is registered in
    // m_vertex_attr_group, so these writes roll back with it.
    for (const size_t v : sides.abcd) refresh_offset_membership(v);
    if (sides.worthwhile) ++funnel_committed;
    if (sides.on_complex) ++m_complex_flips;
    ++iter_cnt_swap;
    return true;
}

bool TopoOffsetTetMesh::collapse_edge_after(const Tuple& t)
{
    if (!TetOptimizerMesh::collapse_edge_after(t)) {
        return false;
    }
    const size_t v2_id = collapse_cache.local().v2_id;
    // repulsion_rounds: the complex must stay simplicially embedded (repulsion_embedding_kept());
    // every cell the collapse made is in the survivor's ring.
    if (m_repulsion_potential && !repulsion_embedding_kept(get_one_ring_tids_for_vertex(v2_id))) {
        ++m_repulsion_embed_refused;
        return false;
    }
    // The region sides (region_excess()): the survivor takes the removed vertex's cells, and may
    // not take them, or its own, further past their regions than either end was.
    if (!m_region_sides.empty() && region_excess(v2_id, m_vertex_attribute[v2_id].m_posf) >
                                       std::max(0., m_collapse_region_pre.local())) {
        ++m_region_side_refused;
        return false;
    }
    // The energy rule has run by now, inside the base's call above (collapse_after_connectivity(),
    // which says why there); a collapse that reaches this line has passed it.
    if (m_offset_params.sizing_collapse_min) { // see collapse_edge_before()
        m_vertex_attribute[v2_id].m_sizing_scalar = m_collapse_survivor_sizing.local();
    }
    return true;
}

bool TopoOffsetTetMesh::collapse_edge_before(const Tuple& t)
{
    // The collapse length gate lives in the shared pass, which filters the candidate list against
    // collapsing_l2 scaled by the endpoints' sizing scalars.
    if (!TetOptimizerMesh::collapse_edge_before(t)) {
        return false;
    }
    // The survivor's sizing scalar for sizing_collapse_min = true, the smaller of the two: the
    // base collapse keeps the survivor's own, and collapse_edge_after() writes this one.
    // collapse_cache is the base's, filled by the call above; v2 survives.
    if (m_offset_params.sizing_collapse_min) {
        const auto& cc = collapse_cache.local();
        m_collapse_survivor_sizing.local() = std::min(
            m_vertex_attribute[cc.v1_id].m_sizing_scalar,
            m_vertex_attribute[cc.v2_id].m_sizing_scalar);
    }
    // the region sides' excess at the two ends before (collapse_edge_after())
    {
        const auto& cc = collapse_cache.local();
        m_collapse_region_pre.local() = std::max(
            region_excess(cc.v1_id, m_vertex_attribute[cc.v1_id].m_posf),
            region_excess(cc.v2_id, m_vertex_attribute[cc.v2_id].m_posf));
    }
    // Applied unconditionally, where the base asks only when both endpoints already sit on a
    // tracked simplex: the offset region is a thin shell, so a collapse with one endpoint in the
    // interior can still pinch its two sides together while every tracked surface survives.
    if (!substructure_link_condition(t)) {
        return collapse_reject(CollapseReject::app_substructure_link);
    }
    // growth_mode "individual_op_reject": the turned faces through the two ends, for
    // collapse_after_connectivity(); -1 (no rule) when neither end is on the front.
    {
        const auto& cc = collapse_cache.local();
        int& turned = m_collapse_turned_before.local();
        turned = -1;
        if (turned_reject_active() &&
            (m_vertex_extra[cc.v1_id].m_is_on_offset || m_vertex_extra[cc.v2_id].m_is_on_offset)) {
            std::set<std::array<size_t, 3>> f;
            turned_front_faces_at(cc.v1_id, f);
            turned_front_faces_at(cc.v2_id, f);
            turned = int(f.size());
        }
    }
    // The energy rule's before-half is taken in collapse_before_vertex().
    return true;
}

bool TopoOffsetTetMesh::collapse_before_vertex(
    const size_t v1_id,
    const size_t v2_id,
    const double edge_length)
{
    // m_face_extra, as the base's collapse_edge_before() caches m_face_attribute: around the edge
    // each cell (v1, v2, l1, l2) has faces (v1, l1, l2) and (v2, l1, l2), which become the one
    // face (v2, l1, l2), merged; collapse_after_vertex() writes it.
    {
        auto& faces = m_face_extra_collapse.local();
        faces.clear();
        for (const Tuple& t : get_incident_tets_for_edge(v1_id, v2_id)) {
            std::array<size_t, 2> l{{0, 0}};
            int n = 0;
            for (const size_t u : oriented_tet_vids(t.tid(*this))) {
                if (u != v1_id && u != v2_id) l[size_t(n++)] = u;
            }
            FaceExtra fe = m_face_extra.at(std::get<1>(tuple_from_face({{v1_id, l[0], l[1]}})));
            fe.merge(m_face_extra.at(std::get<1>(tuple_from_face({{v2_id, l[0], l[1]}}))));
            faces.push_back({fe, l});
        }
    }
    // The edge label: every edge of the two rings, v1 renamed v2, so (v1, l) and (v2, l) merge
    // (closed_label()); collapse_after_vertex() writes them onto v2's ring.
    {
        std::vector<size_t> tids = get_one_ring_tids_for_vertex(v1_id);
        for (const size_t t : get_one_ring_tids_for_vertex(v2_id)) tids.push_back(t);
        std::sort(tids.begin(), tids.end());
        tids.erase(std::unique(tids.begin(), tids.end()), tids.end());
        edge_label_capture(tids, m_edge_label_collapse.local(), v1_id, v2_id);
    }
    // The energy rule's before-half (see CollapseVolume): the sum of tet_energy() over v1's ring,
    // the cells the collapse changes, and v2's other cells, which it does not. Not in coarsening,
    // where the engine skips its own collapse rule as well, and not under TetWild's rules
    // (m_op_rules), where the engine's collapse_quality_allowed() decides.
    if (!m_coarsen_mode && !tetwild_rules()) {
        std::vector<size_t> ring1 = get_one_ring_tids_for_vertex(v1_id);
        CollapseVolume& cv = m_collapse_volume.local();
        // Without the band term when it cancels (tet_energy(), BAND TERM THAT CANCELS): the new
        // cells are ring1's cells without v2, in their own slots with their own labels.
        cv.band_cancels = band_term_cancels(ring1);
        cv.before = tet_energy_sum(ring1, !cv.band_cancels);
        // EXPERIMENTAL_band_volume_rule "surface": every offset face through v1 or v2, each once.
        // A face through v2 alone that the collapse leaves unchanged is in the survivor's sum
        // after too; one through v1 is moved onto v2 or dies; one whose cell across dies may
        // join or leave the front -- all read again at the survivor.
        cv.surface_before = 0.;
        if (surface_energy()) {
            std::vector<std::array<size_t, 3>> f1, f2;
            live_offset_faces_at(v1_id, f1);
            live_offset_faces_at(v2_id, f2);
            for (const auto& f : f2) f1.push_back(f);
            wmtk::vector_unique(f1);
            for (const auto& f : f1) cv.surface_before += surface_face_term(f[0], f[1], f[2]);
        }
        // "exact_swept": v1's boundary faces of each B_r, for the band term's change, v1 moving
        // onto v2 in all its cells (EXACT SWEPT CHANGE; the cells through v2 go flat), and the
        // pieces of v1's band cells. The collapse changes no cell's label: v1's other cells keep
        // theirs in their own slots; their pieces can change, v2 replacing v1 among their corners
        // (band_relabel_change()).
        cv.swept_faces.clear();
        cv.swept_pieces.clear();
        if (swept_rule()) {
            cv.swept_x1 = m_vertex_attribute[v1_id].m_posf;
            cv.swept_x2 = m_vertex_attribute[v2_id].m_posf;
            band_swept_faces(v1_id, cv.swept_x1, cv.swept_faces);
            cv.swept_pieces = band_cell_pieces(ring1);
        }
        // use_rest_pose: the cells the collapse changes are v1's cells without v2, each keeping
        // its label; when they and the whole ring are plastic, the collapse is an exact tie
        // (plastic_tie()).
        std::vector<int> after_labels;
        for (const size_t tid : ring1) {
            const auto vs = oriented_tet_vids(tid);
            if (std::find(vs.begin(), vs.end(), v2_id) == vs.end()) {
                after_labels.push_back(m_tet_attribute[tid].label);
            }
        }
        cv.tie = plastic_tie(ring1, after_labels);
        std::sort(ring1.begin(), ring1.end());
        cv.v2_only.clear();
        for (const size_t tid : get_one_ring_tids_for_vertex(v2_id)) {
            if (!std::binary_search(ring1.begin(), ring1.end(), tid)) cv.v2_only.push_back(tid);
        }
        std::sort(cv.v2_only.begin(), cv.v2_only.end());
    }
    // THE COARSENING GUARD's before-half (CoarsenCollapse; the rule in
    // collapse_after_connectivity()): the max AMIPS over v1's ring and the offset faces through
    // v1 or v2, as they are now.
    if (m_coarsen_mode && coarsen_no_rise()) {
        CoarsenCollapse& cc = m_coarsen_collapse.local();
        std::vector<size_t> ring1 = get_one_ring_tids_for_vertex(v1_id);
        cc.amips3_before = 0.;
        for (const size_t tid : ring1) {
            cc.amips3_before = std::max(cc.amips3_before, get_quality(tuple_from_tet(tid)));
        }
        std::sort(ring1.begin(), ring1.end());
        cc.v2_only.clear();
        for (const size_t tid : get_one_ring_tids_for_vertex(v2_id)) {
            if (!std::binary_search(ring1.begin(), ring1.end(), tid)) cc.v2_only.push_back(tid);
        }
        std::sort(cc.v2_only.begin(), cc.v2_only.end());
        cc.faces_before.clear();
        if (m_offset_potential) {
            std::vector<std::array<size_t, 3>> f2;
            live_offset_faces_at(v1_id, cc.faces_before);
            live_offset_faces_at(v2_id, f2);
            cc.faces_before.insert(cc.faces_before.end(), f2.begin(), f2.end());
            wmtk::vector_unique(cc.faces_before);
        }
    }
    // Diagnostic: the flattest cell this collapse is about to reshape, read back by
    // record_flatness() in collapse_after_vertex().
    {
        double f = 1.;
        for (const size_t tid : get_one_ring_tids_for_vertex(v1_id)) {
            f = std::min(f, tet_flatness(tid));
        }
        m_collapse_parent_flatness.local() = f;
    }

    // The link of the edge about to be collapsed: the only vertices besides v2 whose offset
    // membership this collapse can change. Captured here because the edge no longer exists in
    // collapse_after_vertex(), which is where the refresh runs. See m_collapse_edge_link.
    {
        std::vector<size_t>& link = m_collapse_edge_link.local();
        link.clear();
        for (const size_t tid : get_incident_tids_for_edge(v1_id, v2_id)) {
            for (const size_t w : oriented_tet_vids(tid)) {
                if (w != v1_id && w != v2_id) link.push_back(w);
            }
        }
        wmtk::vector_unique(link);
    }

    const auto& VE = m_vertex_extra;

    // v1 is the vertex the collapse removes; it merges into v2, which keeps its position. A
    // vertex on any tracked boundary may be removed provided it merges onto a vertex of the same
    // class, the result stays inside its tags' envelopes, and the substructure link condition
    // survives. That is TetWild's rule for its input surface, applied uniformly.

    // Never both surfaces on one vertex: such a vertex sits at distance 0 from the input complex
    // and is asked to sit at target_distance from it at once. Refused here, and asserted
    // independently by check_no_vertex_on_both_surfaces().
    {
        const bool input = VE[v1_id].m_is_on_input || VE[v2_id].m_is_on_input;
        const bool offset = VE[v1_id].m_is_on_offset || VE[v2_id].m_is_on_offset;
        if (input && offset) {
            return collapse_reject(CollapseReject::app_both_surfaces);
        }
    }

    // The front is always length-limited, whatever the pass says: it deliberately has no
    // envelope while it moves, so its sizing field is the only thing bounding its resolution.
    // Except in coarsening under EXPERIMENTAL_coarsen_guard "no_rise" (the final TetWild pass,
    // since 2026-10-28): the front is held in its envelope there, and
    // collapse_after_connectivity() holds the faces a collapse changes to the offset error (its
    // face term, or its stencil points under EXPERIMENTAL_settle_mark "stencil"). The bare
    // coarsening sweeps (no length gate, no such guard) still leave the front alone.
    if (!m_collapse_limit_length && !(m_coarsen_mode && coarsen_no_rise()) &&
        VE[v1_id].m_is_on_offset) {
        return collapse_reject(CollapseReject::app_front_unlimited);
    }

    // The base only knows that both endpoints are on SOME tracked surface. A vertex may not leave
    // the particular surface it belongs to, and each class is checked separately.
    if (VE[v1_id].m_is_on_input && !VE[v2_id].m_is_on_input) {
        return collapse_reject(CollapseReject::app_leaves_input);
    }
    if (VE[v1_id].m_is_on_offset && !VE[v2_id].m_is_on_offset) {
        return collapse_reject(CollapseReject::app_leaves_offset);
    }
    if (VE[v1_id].m_is_on_region && !VE[v2_id].m_is_on_region) {
        return collapse_reject(CollapseReject::app_leaves_region);
    }

    // open boundary: an order-2 vertex may not merge into a lower-order one.
    if (edge_length > 0 && m_vertex_attribute[v1_id].m_order == 2 &&
        m_vertex_attribute[v2_id].m_order < 2) {
        return collapse_reject(CollapseReject::app_order2);
    }

    return true;
}

bool TopoOffsetTetMesh::collapse_after_connectivity(
    const size_t,
    const size_t v2_id,
    const std::vector<std::array<size_t, 2>>&)
{
    // growth_mode "individual_op_reject": the faces through the survivor are every offset face
    // the collapse changed (it moves no vertex); refused, the base counts after_connectivity and
    // rolls back, as for the energy rule below.
    if (const int before = m_collapse_turned_before.local(); before >= 0) {
        std::set<std::array<size_t, 3>> f;
        turned_front_faces_at(v2_id, f);
        if (int(f.size()) > before) {
            ++m_turned_reject_collapse;
            return false;
        }
    }
    // THE ENERGY RULE for a collapse (see tet_energy()): the sum of tet_energy() over the cells
    // the collapse changed -- the survivor's ring less v2's old cells outside v1's ring, which
    // keep their slots, corners and labels -- may not exceed the sum over v1's old ring
    // (collapse_before_vertex()). A tie passes, as in TetWild's collapse rule, which
    // collapse_quality_allowed() switches off; a NaN refuses.
    //
    // HERE: the connectivity is final, the cells the collapse keeps keep their slots and labels,
    // and a collapse moves no vertex, so the energy is read from the mesh as it now is. Not in
    // collapse_edge_after(), after the base returned: a refusal there has no after-hook reason
    // to be counted under -- CollapseReject lives in the engine, which this does not change, and
    // its app_ops_guard is a before-hook reason, so the [ops accounting] line would report the
    // refusals unattributed. Refused here, the base counts after_connectivity and rolls back.
    //
    // Not in coarsening, where the engine skips its own collapse rule as well and judges the
    // region after re-smoothing.
    //
    // use_rest_pose: every cell the collapse changed is stamped first, at the change and before
    // the rule reads it, as split and swap stamp the cells they make. An exact tie
    // (plastic_tie(), decided in collapse_before_vertex()) is not gated by the energy; it is
    // still refused for a cell the engine cannot score. Coarsening runs in the final pass, where
    // the plastic medium is off.
    if (!m_coarsen_mode && !tetwild_rules()) {
        const CollapseVolume& cv = m_collapse_volume.local();
        double after = 0.;
        bool scoreable = true;
        for (const size_t tid : get_one_ring_tids_for_vertex(v2_id)) {
            if (std::binary_search(cv.v2_only.begin(), cv.v2_only.end(), tid)) continue;
            stamp_rest_cell(tid);
            if (cv.tie) {
                scoreable = scoreable && get_quality(tuple_from_tet(tid)) < MAX_ENERGY;
            } else {
                after += tet_energy(tid, !cv.band_cancels);
            }
        }
        // EXPERIMENTAL_band_volume_rule "surface": the survivor's offset faces, the collapse's
        // whole change of the face term (see collapse_before_vertex()).
        if (!cv.tie && surface_energy()) after += surface_term_at(v2_id);
        if (!cv.tie && swept_rule()) { // "exact_swept": the band term's change
            // v1's cells that v2 joins keep their slots: the change of their pieces
            // (band_relabel_change()) reads them in v2's ring, where v2's other cells have none
            after += band_swept_sum(cv.swept_x1, cv.swept_x2, cv.swept_faces) +
                     band_relabel_change(get_one_ring_tids_for_vertex(v2_id), cv.swept_pieces);
        }
        if (cv.tie ? !scoreable : !(after <= cv.before + cv.surface_before)) { // a NaN refuses
            ++m_volume_reject_collapse;
            return false;
        }
        if (cv.tie) ++m_plastic_tie_collapse;
    }
    // EXPERIMENTAL_coarsen_guard "bar" (the default): coarsening keeps an absolute bar besides,
    // because it runs after the loop and trades elements for nothing but the promise that the
    // result is still good. As in 2D.
    if (m_coarsen_mode && !coarsen_no_rise() && m_offset_potential) {
        double after = 0.;
        for (const Tuple& f : offset_surface_faces_live_at(v2_id)) {
            after = std::max(after, face_criterion_rel(f));
        }
        if (after > 1.0) {
            ++iter_cnt_collapse_offset_reject;
            return false;
        }
    }
    // EXPERIMENTAL_coarsen_guard "no_rise": THE COARSENING GUARD (coarsen_mesh()'s collapses;
    // Spencer, 2026-10-28: "refuses any
    // collapse that increases max amips in the before / after sets, or increases the offset error
    // integral across the before / after faces on the front ... amips should reject if the max
    // increases, offset error should reject if its sum increases"). A collapse moves no vertex,
    // and coarsen_local_smoothing_passes is 0 by default, so what it changed is exact:
    //   AMIPS: the max of get_quality() (AMIPS^3, the same order as AMIPS) over the cells it
    //     reshaped -- the survivor's ring less v2's untouched cells -- may not exceed the max over
    //     v1's old ring (the cells it reshaped or removed). A tie passes.
    //   offset, over the offset faces through the survivor that were not there before (after)
    //     and the faces through v1 or v2 before that are gone now (before); a face in both lists
    //     has the same corners at the same places and drops out of both sides; an unmeasurable
    //     face after (+inf) refuses:
    //     - EXPERIMENTAL_settle_mark "stencil" (Spencer, 2026-10-28: "the max squared error across
    //       stencil points does not increase to above front_conv^2 ... so long as all stencil
    //       points are still under the tol, the collapse is fine"): the max over the after faces'
    //       stencil points of (d - delta)^2 (face_stencil_max_sq()) is under front_conv^2, or no
    //       larger than that max over the before faces. The exit tolerance of that mode, kept.
    //     - otherwise: the face term (surface_face_term(), W A_f sum_k mu_k r_k^2, the stencil's
    //       integral of (d - delta)^2 up to the constant W) summed over the after faces may not
    //       exceed the sum over the before faces. A tie passes.
    // No AMIPS threshold: a collapse may leave a cell over stop_energy provided the max over the
    // cells it changed does not rise.
    if (m_coarsen_mode && coarsen_no_rise()) {
        const CoarsenCollapse& cc = m_coarsen_collapse.local();
        double amips3_after = 0.;
        for (const size_t tid : get_one_ring_tids_for_vertex(v2_id)) {
            if (std::binary_search(cc.v2_only.begin(), cc.v2_only.end(), tid)) continue;
            amips3_after = std::max(amips3_after, get_quality(tuple_from_tet(tid)));
        }
        if (!(amips3_after <= cc.amips3_before)) {
            ++m_coarsen_reject_amips;
            return false;
        }
        if (m_offset_potential) {
            std::vector<std::array<size_t, 3>> after;
            live_offset_faces_at(v2_id, after);
            wmtk::vector_unique(after);
            const auto& before = cc.faces_before;
            const bool stencil_max = m_offset_params.settle_mark == "stencil";
            // A sum of face terms, or under "stencil" a max of face_stencil_max_sq().
            const auto face_value = [&](const std::array<size_t, 3>& f) {
                return stencil_max ? face_stencil_max_sq(f) : surface_face_term(f[0], f[1], f[2]);
            };
            const auto fold = [stencil_max](double& acc, const double x) {
                acc = stencil_max ? std::max(acc, x) : acc + x;
            };
            double s_before = 0., s_after = 0.;
            size_t i = 0, j = 0;
            while (i < before.size() || j < after.size()) {
                if (j == after.size() || (i < before.size() && before[i] < after[j])) {
                    fold(s_before, face_value(before[i]));
                    ++i;
                } else if (i == before.size() || after[j] < before[i]) {
                    fold(s_after, face_value(after[j]));
                    ++j;
                } else {
                    ++i;
                    ++j;
                }
            }
            const double fc2 = m_offset_params.front_conv * m_offset_params.front_conv;
            const bool offset_ok =
                stencil_max ? s_after < fc2 || s_after <= s_before : s_after <= s_before;
            if (!std::isfinite(s_after) || !offset_ok) {
                ++iter_cnt_collapse_offset_reject;
                ++m_coarsen_reject_offset;
                return false;
            }
        }
    }
    return true;
}

void TopoOffsetTetMesh::collapse_after_vertex(const size_t v1_id, const size_t v2_id)
{
    // Diagnostic. Runs after the collapse is committed, so what it sees is real; the survivor's
    // ring is every cell the collapse reshaped.
    for (const size_t tid : get_one_ring_tids_for_vertex(v2_id)) {
        if (tet_amips(tid) >= kNeedleQuality) report_needle("COLLAPSE", tid, -1.);
        record_flatness("COLLAPSE", m_collapse_parent_flatness.local(), tid);
    }

    if (m_vertex_extra.at(v1_id).m_is_on_offset) ++iter_cnt_collapse_offset_removed;

    // The base ORs its own m_is_on_surface, which is the union of the two; these say which.
    // m_is_on_input is written by close_labels() below, from the label.
    // The offset half is NOT an OR: it is re-derived from the labels, for v2 and for the link of
    // the edge that just died. An OR can only ever add the flag, so a collapse that takes a
    // vertex off the offset surface used to leave it flagged for the rest of the run -- counted
    // by energy_criterion(), smoothed as a front vertex, and unable to satisfy a criterion that
    // measures its distance to a level set it is no longer on. That is what stalled the cube at
    // target_distance_rel 1e-3 with the front already placed. See refresh_offset_membership().
    refresh_offset_membership(v2_id);
    for (const size_t w : m_collapse_edge_link.local()) {
        if (w == v1_id || w == v2_id) continue;
        refresh_offset_membership(w);
    }
    m_vertex_extra[v2_id].m_is_on_region =
        m_vertex_extra.at(v1_id).m_is_on_region || m_vertex_extra.at(v2_id).m_is_on_region;

    // m_face_extra: the merged faces around the edge (collapse_before_vertex()), as the base writes
    // m_face_attribute just after this returns. A face it cannot find makes the base refuse.
    for (const auto& [fe, l] : m_face_extra_collapse.local()) {
        if (const auto found = try_tuple_from_face({{v2_id, l[0], l[1]}}); found.has_value()) {
            m_face_extra[std::get<1>(found.value())] = fe;
        }
    }
    // The edge label (collapse_before_vertex()), then the closure over v2's ring -- which is
    // where v2 gets v1's label when v1 carried more.
    const std::vector<size_t> ring2 = get_one_ring_tids_for_vertex(v2_id);
    edge_label_assign(ring2, m_edge_label_collapse.local());
    close_labels(ring2);

    // The base calls this only once a collapse has actually gone through.
    ++iter_cnt_collapse;
}

void TopoOffsetTetMesh::split_after_vertex(const size_t v_id, const bool is_edge_open_boundary)
{
    const auto& cache = m_opt_split_cache.local();
    // The base has already set m_is_on_surface, which is the union; this says which. The offset
    // half is never rewritten here -- split_after_cells() took it from the same cached edge
    // property this line uses, and that is the authority.
    m_vertex_extra[v_id].m_is_on_region = cache.is_edge_on_region;
    if (is_edge_open_boundary) {
        m_vertex_attribute[v_id].m_order = 2;
    }

    // Diagnostic, see the header. Every cell incident to the midpoint was created by this split,
    // so a MAX_ENERGY cell here is one this split manufactured; a split is never refused on
    // quality, so nothing upstream would have stopped it.
    const double parent_q = cache.parent_q_max;
    for (const size_t tid : get_one_ring_tids_for_vertex(v_id)) {
        const double q = tet_amips(tid);
        if (cell_quality(tid) >= MAX_ENERGY) ++m_deg_split_created;
        if (q >= kNeedleQuality) report_needle("SPLIT", tid, parent_q);
        record_flatness("SPLIT", cache.parent_flatness, tid);
    }

    // use_rest_pose: every cell at the midpoint was created by this split and the snapshot copy
    // gave each the parent's rest -- re-stamp, or a child measures itself against a tet twice its
    // size. Before split_edge_after()'s EXPERIMENTAL_split_energy_gate reads the children.
    for (const size_t tid : get_one_ring_tids_for_vertex(v_id)) {
        stamp_rest_cell(tid);
    }
}

bool TopoOffsetTetMesh::split_adjust_position(const size_t v_id, const std::vector<Tuple>& children)
{
    // Label growth's split (growth_splits()): the new vertex at the bisection's fraction s of the
    // edge from u, exactly. On the edge, no child inverts: a child's signed volume is s or 1 - s
    // times its parent's. Rounded where the rounding inverts no child, else kept exact, as the
    // base keeps its exact midpoint. m_posf is the rounding of this exact point, the point the
    // bisection read d at. As 2D.
    if (m_growth_split.active) {
        m_growth_split.new_vertex = v_id;
        const auto& sc = split_cache.local();
        const size_t u = m_growth_split.u;
        if (u != sc.v1_id && u != sc.v2_id) {
            log_and_throw_error(
                "[label growth] the pending split's vertex {} is not an end of the split edge "
                "({}, {})",
                u,
                sc.v1_id,
                sc.v2_id);
        }
        const Vector3r x = growth_point(u, u == sc.v1_id ? sc.v2_id : sc.v1_id, m_growth_split.s);
        auto& va = m_vertex_attribute[v_id];
        va.m_posf = to_double(x);
        va.set_pos_to_posf();
        va.m_is_rounded = true;
        for (const Tuple& t : children) {
            if (is_inverted(t)) {
                va.m_is_rounded = false;
                break;
            }
        }
        if (!va.m_is_rounded) {
            va.set_pos(x);
            m_all_rounded.store(false, std::memory_order_relaxed);
        }
    }
    // The new vertex's tracked-surface membership must be written before the shared split's own
    // containment check, which reads m_is_on_region for all three vertices of each new triangle;
    // an unrecognised triangle yields a null envelope and the check is silently skipped rather
    // than failed. split_adjust_position() is the last hook the base offers before that check,
    // which is the only reason this bookkeeping lives in a positioning hook. Safe against a
    // refused split: m_vertex_extra is in the base's vertex attribute group, so a rollback undoes
    // it, and the write is idempotent with split_after_vertex()'s own below.
    const auto& cache = m_opt_split_cache.local();
    m_vertex_extra[v_id].m_is_on_region = cache.is_edge_on_region;
    return true; // the position itself is the base's business, and it is happy with it
}

bool TopoOffsetTetMesh::smooth_before(const Tuple& t)
{
    ++m_smooth_trace.attempted;
    const size_t vid = t.vid(*this);

    // Diagnostic, recorded for every visit; only visits whose ring already holds a needle are
    // counted, and smooth_after() reads this back.
    auto& pre = m_needle_pre.local();
    pre = {ring_max_quality(vid), m_vertex_attribute[vid].m_posf};
    // the region sides' excess where the move starts (smoothing_position_is_allowed())
    m_region_excess_pre.local() = region_excess(vid, m_vertex_attribute[vid].m_posf);
    if (pre.first >= kNeedleQuality) ++m_needle_smooth_offered;

    // The base's smooth_before, counted: rounding has to happen, and its failure refuses the
    // move; a vertex on the domain wall is not smoothed, the box rule holding the wall as in
    // tetwild and simwild. Until 2026-11 the wall was held in an envelope and its vertices
    // smoothed inside it: with the wall frozen and its edges unsplittable, a tet resting on the box
    // had bisected onto the plane, max AMIPS 6.9e21 against 364 held so (2026-08). Wall edges
    // split now (the base's split_edge_after() keeps the new vertex on the walls both ends share).
    const bool rounded_now = round(t);
    if (!m_vertex_attribute[vid].m_is_rounded && !rounded_now) {
        ++m_smooth_trace.before_unrounded;
        return false;
    }
    if (!m_vertex_attribute[vid].on_bbox_faces.empty()) {
        ++m_smooth_trace.before_bbox;
        return false;
    }

    return true;
}

polysolve::nonlinear::Solver& TopoOffsetTetMesh::smoothing_solver()
{
    // See the declaration. Created here with the engine's own parameters when the thread has
    // none yet -- exactly what the engine's smoother would create -- and the one criterion this
    // component adds is set on every visit, so it holds whichever path created the solver.
    auto& solver = m_solver.local();
    if (!solver) {
        solver = polysolve::nonlinear::Solver::create(
            optimization::basic_nonlinear_solver_params,
            optimization::basic_linear_solver_params,
            1,
            opt_logger());
    }
    // TetWild's rules (m_op_rules): the engine's own criterion, basic_nonlinear_solver_params'
    // rel_grad_norm_tol 0.
    solver->stop_criteria().relGradNorm = tetwild_rules() ? 0. : kSmoothRelGradNormTol;
    return *solver;
}

bool TopoOffsetTetMesh::smooth_after(const Tuple& t)
{
    smoothing_solver(); // the thread's solver carries this component's stopping rule, every path
    const size_t vid = t.vid(*this);
    const auto& ve = m_vertex_extra[vid];

    // Diagnostic, the other half of smooth_before()'s record.
    {
        const auto& pre = m_needle_pre.local();
        if (pre.first >= kNeedleQuality) {
            ++m_needle_smooth_reached;
            const double after = ring_max_quality(vid);
            const double moved = (m_vertex_attribute[vid].m_posf - pre.second).norm();
            if (after < kNeedleQuality) ++m_needle_smooth_fixed;
            if (moved < 1e-12) ++m_needle_smooth_stationary;
            if (m_needle_smooth_reports.fetch_add(1) < 8) {
                logger().info(
                    "[needle-smooth #{}] vid {} ring max {:.6g} -> {:.6g} ({:.3g}x) | moved "
                    "{:.6g} | input {} offset {} region {} held {} | pos ({:.17g}, {:.17g}, "
                    "{:.17g})",
                    m_needle_smooth_reports.load(),
                    vid,
                    pre.first,
                    after,
                    after / std::max(pre.first, 1e-300),
                    moved,
                    ve.m_is_on_input,
                    ve.m_is_on_offset,
                    ve.m_is_on_region,
                    vertex_is_held(vid),
                    m_vertex_attribute[vid].m_posf[0],
                    m_vertex_attribute[vid].m_posf[1],
                    m_vertex_attribute[vid].m_posf[2]);
            }
        }
    }
    if (ve.m_is_on_region) {
        ++m_smooth_trace.region_attempted;
    }
    if (ve.m_is_on_offset) {
        ++m_smooth_trace.offset_attempted;
    } else {
        ++m_smooth_trace.interior_attempted;
    }

    // The repulsion passes before the march (repulsion_smoothing()); false at every other time.
    if (is_repulsion_vertex(vid)) return smooth_repulsion_vertex(t);

    // TetWild's rules (m_op_rules): TetWild's own smoother, every vertex -- the raw sum of AMIPS
    // over the ring (smoothing_extra_energy() gives none), its quality veto on the ring's max, a
    // held vertex's projected step on the max (smoothing_ring_energy()); the front held in its
    // envelope by smoothing_energy_envelope() like any held vertex.
    if (tetwild_rules()) return TetOptimizerMesh::smooth_after(t);

    // Every vertex, front or not, goes through the shared smoother -- same solver, line search and
    // accept tests -- with the offset's options: its objective is its part of the energy
    // (smoothing_extra_energy), and the veto is on the ring's sum of tet_energy() instead of
    // AMIPS, since a front vertex must be able to worsen its ring's shape on the way to the level
    // set but not the energy, which charges both (see smooth_vertex_under_energy()). A TetWild
    // pass returned above.
    const bool front = ve.m_is_on_offset && !m_tetwild_pass;
    // THE CROSSING STEP: a vertex on the front and held -- on the curve where the front crosses a
    // held surface B -- belongs where B meets the level set, and E is lowest on B there. The step
    // minimises E over B itself: the solver's unknowns are two coordinates of a chart of B's input
    // around the vertex (ChartProblem; Uday 2026-11-25), E's gradient and Hessian taken through the
    // chart, which is affine on each face (the chain rule). Then the engine's tries, from the
    // solved point back toward the start (t = 1, 1/2, ..., project_line_search_steps of them),
    // each the chart's point, so on B: the first that inverts no cell, lowers E (the ring's AMIPS
    // terms plus the exact swept band change, the rule every move answers to) and keeps the
    // vertex's surface faces and tagged edges in their envelopes is taken; none, no move. The
    // level set enters only through E. Containment is asked of every try, as non-inversion is, the
    // step going on to shorter ones, as 2D. Until 2026-11-27 it was asked of the chosen try alone
    // (the engine's order), and a refused try refused the whole move. MEASURED (double_sphere in
    // 0.15, tag_1 held, unprotected): a crossing vertex 1.9 front_conv inside the level set, the
    // chart's point on it 0.0053 away along B; turns 3 to 15 every chosen try was refused because
    // one held face (0.017 long, its edges at the sizing floor) left B's envelope (eps 5e-4)
    // though its corners, edge midpoints and centroid lay within 3e-4 of B; the run did not
    // converge in 15 turns. Asked of every try: in 0.15 converged at turn 6, in 0.1 at turn 7, no
    // fold.
    // A vertex with no chart takes the engine's projected step. That step solves as if the vertex
    // were free and projects the result onto B, which is the wrong problem here: the free solve
    // heads off B toward the level set, and its nearest point on B keeps only part of the move
    // toward the curve. MEASURED (2026-11-25, the 11 double_sphere cases of the star retreat:
    // tag_0 offset in and out, tag_1 held, protected and unprotected, data-model and simwild
    // meshes, the thin-envelope setup): the engine's step alone, 4 did not converge in 15 turns
    // (inward 0.1 and 0.15, protected inward and outward 0.1) and 2 were stopped unfinished; the
    // free solve's point projected onto B as the target with this step's E test, 6 did not
    // converge; the chart, all 11 converged with no fold in 7 to 13 turns, every move on a chart
    // (the free solve's point projected onto the curve, alternating projections onto B and along
    // grad d onto the level set, the step until then: 7 to 12). Splits stay the base's: a new
    // crossing vertex at the midpoint is placed by the next smoothing pass. Under every band rule:
    // E's change as that rule reads it. 2D's twin (a vertex on the front and a held curve)
    // minimises over arc length on the held curve's input (ChartProblem1D).
    const auto crossing_step = [&]() -> bool {
        const int piece = place_piece(&vid, 1);
        const std::shared_ptr<const ExactBandIntegral>& be = band_exact_for(piece);
        const std::shared_ptr<Envelope> pull = smoothing_energy_envelope(vid);
        if (!pull) return smooth_vertex_under_energy(t, front);
        auto& va = m_vertex_attribute[vid];
        const Vector3d x0 = va.m_posf;
        // a ring already inverted in floats has nothing to optimize from
        for (const size_t tid : get_one_ring_tids_for_vertex(vid))
            if (is_inverted_f(tuple_from_tet(tid))) return false;
        const double max_step = damping_step(vid);
        // The chart. B: the region side (build_region_sides(): B's input, as the boundary of the
        // regions it bounds) nearest the vertex, within the pull envelope's width of it. The patch:
        // its faces meeting the one-ring's box and edge-connected to the face under the vertex (the
        // one holding the vertex's nearest point on B) -- every point of B inside the one-ring is
        // on a face meeting the box, and no position outside the one-ring keeps every ring cell
        // positive (a cell is positive exactly when the vertex is on the inner side of its opposite
        // face, and those faces close up around the vertex). A disk (every edge on at most two
        // faces, one boundary loop, V - E + F = 1) is mapped onto the unit disk: the loop onto the
        // circle by arc length, every other vertex the average of its neighbours, one-to-one by
        // Tutte's theorem, however B bends. No region side within reach, no face under the vertex,
        // or a patch that is not a disk: no chart (counted by reason, m_crossing_chart_why).
        std::shared_ptr<ChartProblem> chart;
        Eigen::VectorXd uv = Eigen::VectorXd::Zero(2), uv0 = Eigen::VectorXd::Zero(2);
        [&]() {
            const RegionSide* side = nullptr;
            double best = std::numeric_limits<double>::infinity();
            Vector3d foot = x0;
            for (const RegionSide& S : m_region_sides) {
                Vector3d f;
                const double d2 = S.env->nearest_point(x0, f);
                if (d2 < best) {
                    best = d2;
                    side = &S;
                    foot = f;
                }
            }
            if (!side || !(std::sqrt(best) <= pull->eps() * (1. + 1e-9))) {
                ++m_crossing_chart_why[0];
                return;
            }
            Vector3d lo = x0, hi = x0;
            for (const size_t tid : get_one_ring_tids_for_vertex(vid))
                for (const size_t u : oriented_tet_vids(tid)) {
                    lo = lo.cwiseMin(m_vertex_attribute[u].m_posf);
                    hi = hi.cwiseMax(m_vertex_attribute[u].m_posf);
                }
            const auto corner = [&](const size_t f, const int k) -> const Vector3d& {
                return side->V[size_t(side->F[f][k])];
            };
            const auto key = [&](const size_t f, const int k) {
                const int x = side->F[f][k], y = side->F[f][(k + 1) % 3];
                return std::array<int, 2>{{std::min(x, y), std::max(x, y)}};
            };
            // the faces meeting the one-ring's box, and among them the one holding the foot
            std::vector<size_t> near_faces; // not `near`: <windows.h> defines it empty
            size_t under = 0;
            double under_d = std::numeric_limits<double>::infinity();
            Eigen::Vector3d under_bary = Eigen::Vector3d::Zero();
            for (size_t i = 0; i < side->F.size(); ++i) {
                const Vector3d &fa = corner(i, 0), &fb = corner(i, 1), &fc = corner(i, 2);
                const Vector3d flo = fa.cwiseMin(fb).cwiseMin(fc),
                               fhi = fa.cwiseMax(fb).cwiseMax(fc);
                if (!((flo.array() <= hi.array()).all() && (fhi.array() >= lo.array()).all()))
                    continue;
                near_faces.push_back(i);
                const Vector3d ng = (fb - fa).cross(fc - fa); // the face's own winding
                const double A2 = ng.squaredNorm();
                if (!(A2 > 0.)) continue;
                const Vector3d q = foot - ng * (ng.dot(foot - fa) / A2);
                const double la = (fc - fb).cross(q - fb).dot(ng) / A2;
                const double lb = (fa - fc).cross(q - fc).dot(ng) / A2;
                const double lc = 1. - la - lb;
                const double dpl = std::abs(ng.dot(foot - fa)) / std::sqrt(A2);
                if (std::min({la, lb, lc}) >= -1e-9 && dpl < under_d) {
                    under_d = dpl;
                    under = i;
                    under_bary = Eigen::Vector3d(la, lb, lc).cwiseMax(0.);
                    under_bary /= under_bary.sum();
                }
            }
            if (!std::isfinite(under_d)) {
                ++m_crossing_chart_why[1];
                return;
            }
            // the patch: the faces of `near_faces` edge-connected to the face under the vertex
            std::map<std::array<int, 2>, std::vector<size_t>> edge_faces;
            for (const size_t f : near_faces)
                for (int k = 0; k < 3; ++k) edge_faces[key(f, k)].push_back(f);
            std::vector<size_t> patch{under};
            std::set<size_t> in_patch{under};
            for (size_t h = 0; h < patch.size(); ++h)
                for (int k = 0; k < 3; ++k)
                    for (const size_t g : edge_faces[key(patch[h], k)])
                        if (in_patch.insert(g).second) patch.push_back(g);
            // a disk: every edge on at most two faces, one boundary loop, V - E + F = 1
            std::map<std::array<int, 2>, int> use;
            std::set<int> verts;
            for (const size_t f : patch)
                for (int k = 0; k < 3; ++k) {
                    ++use[key(f, k)];
                    verts.insert(side->F[f][k]);
                }
            std::map<int, std::vector<int>> bnb;
            for (const auto& [e, c] : use) {
                if (c > 2) {
                    ++m_crossing_chart_why[2];
                    return;
                }
                if (c == 1) {
                    bnb[e[0]].push_back(e[1]);
                    bnb[e[1]].push_back(e[0]);
                }
            }
            if (long(verts.size()) - long(use.size()) + long(patch.size()) != 1 || bnb.empty()) {
                ++m_crossing_chart_why[2];
                return;
            }
            for (const auto& [v, nb] : bnb)
                if (nb.size() != 2) {
                    ++m_crossing_chart_why[2];
                    return;
                }
            std::vector<int> loop{bnb.begin()->first};
            for (int prev = -1;;) {
                const int cur = loop.back();
                const int nxt = bnb[cur][0] == prev ? bnb[cur][1] : bnb[cur][0];
                if (nxt == loop[0]) break;
                prev = cur;
                loop.push_back(nxt);
                if (loop.size() > bnb.size()) break;
            }
            if (loop.size() != bnb.size()) { // more than one boundary loop
                ++m_crossing_chart_why[2];
                return;
            }
            // Tutte's map: the loop onto the unit circle by arc length, every other vertex the
            // average of its neighbours -- one-to-one onto the disk for any disk (Tutte, Floater)
            std::map<int, Eigen::Vector2d> P;
            std::vector<double> cum{0.};
            for (size_t i = 0; i < loop.size(); ++i)
                cum.push_back(
                    cum.back() +
                    (side->V[size_t(loop[(i + 1) % loop.size()])] - side->V[size_t(loop[i])])
                        .norm());
            for (size_t i = 0; i < loop.size(); ++i) {
                const double th = 2. * M_PI * cum[i] / cum.back();
                P[loop[i]] = Eigen::Vector2d(std::cos(th), std::sin(th));
            }
            std::map<int, int> idx;
            for (const int v : verts)
                if (!bnb.count(v)) idx.emplace(v, int(idx.size()));
            if (!idx.empty()) {
                const int n_in = int(idx.size());
                Eigen::MatrixXd L = Eigen::MatrixXd::Zero(n_in, n_in);
                Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(n_in, 2);
                for (const auto& [e, c] : use)
                    for (int s2 = 0; s2 < 2; ++s2) {
                        const int x = e[size_t(s2)], y = e[size_t(1 - s2)];
                        const auto ix = idx.find(x);
                        if (ix == idx.end()) continue;
                        L(ix->second, ix->second) += 1.;
                        const auto iy = idx.find(y);
                        if (iy != idx.end())
                            L(ix->second, iy->second) -= 1.;
                        else
                            rhs.row(ix->second) += P[y].transpose();
                    }
                const Eigen::MatrixXd sol = L.ldlt().solve(rhs);
                for (const auto& [v, i] : idx) P[v] = sol.row(i).transpose();
            }
            std::vector<ChartProblem::Face> cf;
            for (const size_t f : patch) {
                ChartProblem::Face F;
                for (int k = 0; k < 3; ++k) F.p[size_t(k)] = P[side->F[f][k]];
                Eigen::Matrix2d M;
                M.col(0) = F.p[1] - F.p[0];
                M.col(1) = F.p[2] - F.p[0];
                if (!(std::abs(M.determinant()) > 0.)) {
                    ++m_crossing_chart_why[3];
                    return;
                }
                Eigen::Matrix<double, 3, 2> D;
                D.col(0) = corner(f, 1) - corner(f, 0);
                D.col(1) = corner(f, 2) - corner(f, 0);
                F.x0 = corner(f, 0);
                F.J = D * M.inverse();
                cf.push_back(F);
            }
            uv0 = under_bary[0] * P[side->F[under][0]] + under_bary[1] * P[side->F[under][1]] +
                  under_bary[2] * P[side->F[under][2]];
            auto cp = std::make_shared<ChartProblem>(smoothing_extra_energy(vid), std::move(cf));
            Eigen::VectorXd x00;
            if (!cp->map(uv0, x00)) {
                ++m_crossing_chart_why[4];
                return;
            }
            uv = uv0;
            chart = cp;
        }();
        if (!chart) {
            ++m_crossing_engine_step;
            return smooth_vertex_under_energy(t, front);
        }
        ++m_crossing_chart_solved;
        try {
            smoothing_solver().minimize(*chart, uv);
        } catch (const std::exception&) {
            // a failed line search: the position reached is still the best found
        }
        // the engine's max_step, on the solved point's distance from the start
        {
            Eigen::VectorXd xs;
            if (chart->map(uv, xs) && (Vector3d(xs) - x0).norm() > max_step)
                uv = uv0 + (uv - uv0) * (max_step / (Vector3d(xs) - x0).norm());
        }
        va.m_posf = x0;
        va.set_pos_to_posf();
        // try k: the chart's point at 2^-k of the solved step from the start
        const auto try_at = [&](const int k, Vector3d& y) {
            Eigen::VectorXd xs;
            if (!chart->map(uv0 + std::ldexp(1., -k) * (uv - uv0), xs)) return false;
            y = xs;
            return true;
        };
        const std::vector<size_t> ring = get_one_ring_tids_for_vertex(vid);
        // E's change, as the band rule reads it: "exact_swept" the ring's AMIPS terms plus the
        // exact swept band change (swept_accept()'s), every other rule the ring's sum of
        // tet_energy() (smooth_vertex_under_energy()'s veto), with the face term under "surface".
        const bool swept = swept_rule() && be;
        const double amips_before = tet_energy_sum(ring, false);
        const double e_before =
            swept ? 0. : tet_energy_sum(ring) + (surface_energy() ? surface_term_at(vid) : 0.);
        std::vector<SweptFacesOfPiece> pieces;
        if (swept) band_swept_faces(vid, x0, pieces);
        const std::vector<std::pair<size_t, int>> ring_pieces =
            swept ? band_cell_pieces(ring) : std::vector<std::pair<size_t, int>>{};
        const auto contained = [&]() {
            if (!smoothing_position_is_allowed(vid, va.m_posf)) return false;
            if (m_track_feature_edges && vertex_has_tagged_edge(vid) &&
                !feature_edges_at_vertex_inside(vid))
                return false;
            if (!va.m_is_on_surface) return true;
            const auto& FA = std::as_const(m_face_attribute);
            const auto& VAr = std::as_const(m_vertex_attribute);
            std::vector<Envelope::TriangleQuery> queries;
            std::vector<std::shared_ptr<Envelope>> envs;
            const simplex::SimplexCollection surf = get_surface_faces_for_vertex(vid);
            for (const simplex::Face& f : surf.faces()) {
                const auto& fv = f.vertices();
                const size_t fid = std::get<1>(tuple_from_face(fv));
                std::shared_ptr<Envelope> env = smoothing_containment_envelope(vid, fv, FA[fid]);
                if (!env) continue;
                queries.emplace_back(
                    env.get(),
                    std::array<Eigen::Vector3d, 3>{
                        {VAr[fv[0]].m_posf, VAr[fv[1]].m_posf, VAr[fv[2]].m_posf}});
                envs.push_back(std::move(env));
            }
            return !Envelope::any_outside(queries);
        };
        // THE HELD-FACE SPLIT. A held face is flat and B is not, so where the vertex slides along
        // B's input to its chart point the faces at it tilt about their far edges and leave B's
        // envelope -- its corners on B, its middle off it -- and the step is refused there every
        // turn. Halving the face's two edges at the vertex makes the faces that move with it a
        // quarter the size, and the deviation of a flat face from B shrinks with its size, so the
        // splits make the chart's point reachable: the vertex and its first try refused for a
        // held face outside its envelope are listed, and front_pocket_split() splits the edges
        // at the vertex of the faces outside there right before the next smoothing pass (split at
        // the turn's end instead, the next collapse pass would undo them first, as measured for the
        // settle splits). The edges are halved, so a vertex blocked every turn gets at most one
        // split of each edge per turn. MEASURED
        // before it (the 16 double_sphere / screw / simwild cases, eps 5e-4): the three cases not
        // resolved each had one crossing vertex refused so every turn, a face 0.017 long at the
        // sizing floor outside B's envelope with its corners, midpoints and centroid within 3e-4
        // of B (in 0.15); asking containment of every try only moved the vertex to the
        // envelope's wall and left it there (protected in 0.1, out 0.10). The 3D twin of 2D's
        // held-segment split (2026-11-17 to 11-24, retired when 2D's chart step made its tries
        // contained), which halved a segment bowing L^2 / 8R out of its tube.
        bool blocked = false; // a held face left its envelope at a refused try
        Vector3d y_blocked = x0; // the first such try
        const auto list_blocked = [&]() {
            if (!blocked) return;
            const Vector3d& p = va.m_posf;
            std::lock_guard<std::mutex> lock(m_held_split_mutex);
            m_held_split_moves.push_back(
                {{{{p[0], p[1], p[2]}}, {{y_blocked[0], y_blocked[1], y_blocked[2]}}}});
        };
        for (int k = 0; k < std::max(1, m_params.project_line_search_steps); ++k) {
            Vector3d y;
            if (!try_at(k, y)) continue;
            va.m_posf = y;
            if (!((va.m_posf - x0).norm() > 0.)) continue;
            // a try farther than max_step is not a candidate (the engine's)
            if ((va.m_posf - x0).norm() > max_step) continue;
            va.set_pos_to_posf();
            bool inverted = false;
            for (const size_t tid : ring) inverted = inverted || is_inverted(tuple_from_tet(tid));
            // containment below, after E: the costlier query last
            if (inverted) continue;
            double dE = 0.;
            if (swept) {
                const double dA = tet_energy_sum(ring, false) - amips_before;
                double dB = band_relabel_change(ring, ring_pieces);
                for (const SweptFacesOfPiece& q : pieces) {
                    dB += BandVolumeEnergy3D::swept_change(
                        *band_exact_for(q.piece),
                        region_delta(q.piece),
                        x0,
                        va.m_posf,
                        q.faces);
                }
                dE = dA + dB;
            } else {
                dE = tet_energy_sum(ring) + (surface_energy() ? surface_term_at(vid) : 0.) -
                     e_before;
            }
            if (dE < 0.) {
                if (!contained()) {
                    if (!blocked && !held_faces_outside_at(vid, va.m_posf).empty()) {
                        blocked = true;
                        y_blocked = va.m_posf;
                    }
                    continue; // a shorter try may be contained
                }
                for (const size_t tid : ring)
                    set_cell_quality(tid, get_quality(tuple_from_tet(tid)));
                list_blocked();
                return true;
            }
        }
        va.m_posf = x0;
        va.set_pos_to_posf();
        list_blocked();
        return false;
    };
    // smoothing_mode "penalty": no projection, as for every other vertex on a surface -- the
    // vertex's energy already holds both pulls, the band term toward the level set and the
    // penalty toward its held surface, so its minimum is near where the two meet (Uday
    // 2026-11-25: the crossing step follows the smoothing's mode).
    const bool ok = front && vertex_is_held(vid) && m_params.smoothing_mode != "penalty"
                        ? crossing_step()
                        : smooth_vertex_under_energy(t, front);
    if (front && ok) ++m_smooth_trace.offset_accepted;
    return ok;
}

double TopoOffsetTetMesh::front_vertex_normal_gradient(const size_t vid) const
{
    // ||grad F|| at the vertex's current position, F the objective smooth_vertex_under_energy()
    // minimises, taken along the move direction where there is one.
    const Vector3d x = m_vertex_attribute[vid].m_posf;
    Eigen::VectorXd xv = x, g(3);
    front_objective(vid)->gradient(xv, g);
    if (!g.allFinite()) return std::numeric_limits<double>::infinity();
    const Vector3d n = front_vertex_move_direction(vid);
    if (n.squaredNorm() > 0.) return std::abs(n.dot(Vector3d(g)));
    return g.norm();
}

void TopoOffsetTetMesh::audit_surface_containment(const std::string& when) const
{
    // Every tracked face against the envelope surface_envelope_for_face() holds it to -- the
    // dispatch the operations and the sanity check use, so this cannot disagree with them --
    // and, for the faces inside, how much room is left as a fraction of eps: `is_outside` is a
    // yes/no, and a face resting on the skin of its envelope is the one the next operation pushes
    // out. A face on two or more labels is held to the intersection of their envelopes
    // (InputEnvelopes::containment()), a composite whose BVH is null and which must never be
    // asked squared_distance() (CompositeEnvelopes.hpp): its members are asked instead, as the 2D
    // audit asks its tag tubes, and the face's distance is the largest, since inside the
    // intersection is inside each.
    struct Face
    {
        std::array<size_t, 3> v{{0, 0, 0}};
        bool offset = false;
        double d = 0.; ///< outside: the worst sample distance; inside: that over eps
    };
    std::vector<Face> bad, snug;
    size_t n_tracked = 0, n_held = 0;
    double worst_frac = 0.;
    std::array<size_t, 5> band{{0, 0, 0, 0, 0}}; // <0.5, <0.9, <0.99, <1, >=1 of eps
    // The farthest a lattice of (k+1)(k+2)/2 points on the triangle is from the envelope.
    const auto farthest = [](const Envelope& env, const std::array<Vector3d, 3>& p, int k) {
        double d = 0.;
        for (int i = 0; i <= k; ++i) {
            for (int j = 0; j <= k - i; ++j) {
                const Vector3d q =
                    p[0] + double(i) / k * (p[1] - p[0]) + double(j) / k * (p[2] - p[0]);
                d = std::max(d, std::sqrt(std::max(env.squared_distance(q), 0.)));
            }
        }
        return d;
    };
    // The real envelopes behind a face's: an intersection's members, else the envelope itself.
    const auto real_parts = [](const Envelope& env) {
        std::vector<const Envelope*> out;
        if (const auto* both = dynamic_cast<const IntersectionEnvelope*>(&env)) {
            for (const auto& m : both->members()) out.push_back(m.get());
        } else {
            out.push_back(&env);
        }
        return out;
    };
    for (const Tuple& f : get_faces()) {
        if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) continue;
        ++n_tracked;
        const std::array<size_t, 3> vids = get_face_vids(f);
        const std::shared_ptr<Envelope> env =
            surface_envelope_for_face(vids, m_face_attribute[f.fid(*this)]);
        if (!env) continue;
        ++n_held;
        const std::array<Vector3d, 3> p{
            {m_vertex_attribute[vids[0]].m_posf,
             m_vertex_attribute[vids[1]].m_posf,
             m_vertex_attribute[vids[2]].m_posf}};
        const bool offset = env == m_offset_envelope;
        const std::vector<const Envelope*> parts = real_parts(*env);
        if (env->is_outside(p)) {
            double d = 0.;
            for (const Envelope* e : parts) d = std::max(d, farthest(*e, p, 6));
            bad.push_back({vids, offset, d});
            continue;
        }
        // In units of each envelope's own eps (Envelope::eps()). Until 2026-11 of sqrt(eps2), the
        // sampled path's shrunk radius, 0.42 eps, so the margins read 2.37x too high.
        double frac = -1.;
        for (const Envelope* e : parts) {
            if (e->eps() > 0.) frac = std::max(frac, farthest(*e, p, 2) / e->eps());
        }
        if (frac < 0.) continue;
        worst_frac = std::max(worst_frac, frac);
        ++band[frac < 0.5 ? 0 : frac < 0.9 ? 1 : frac < 0.99 ? 2 : frac < 1. ? 3 : 4];
        if (frac >= 0.9) snug.push_back({vids, offset, frac});
    }
    const auto by_d = [](const Face& x, const Face& y) { return x.d > y.d; };
    const auto show = [&](std::vector<Face>& faces, const char* what, const char* unit) {
        std::sort(faces.begin(), faces.end(), by_d);
        for (size_t i = 0; i < std::min<size_t>(faces.size(), 4); ++i) {
            const Face& r = faces[i];
            const Vector3d& pa = m_vertex_attribute[r.v[0]].m_posf;
            logger().info(
                "\t  [{} {}] face [{}, {}, {}] at ({:.6g}, {:.6g}, {:.6g}): {:.6g}{}",
                r.offset ? "offset" : "held",
                what,
                r.v[0],
                r.v[1],
                r.v[2],
                pa.x(),
                pa.y(),
                pa.z(),
                r.d,
                unit);
        }
    };
    const size_t n_inside = n_held - bad.size();
    if (n_inside > 0) {
        const auto pct = [&](size_t n) { return 100. * double(n) / double(n_inside); };
        logger().info(
            "\t[containment {} margin] {} inside faces against their envelope eps: {} under 0.5 "
            "({:.1f}%), {} in 0.5-0.9 ({:.1f}%), {} in 0.9-0.99 ({:.1f}%), {} in 0.99-1.0 "
            "({:.1f}%), {} at or over 1.0 ({:.1f}%) | worst {:.4f} of eps",
            when,
            n_inside,
            band[0],
            pct(band[0]),
            band[1],
            pct(band[1]),
            band[2],
            pct(band[2]),
            band[3],
            pct(band[3]),
            band[4],
            pct(band[4]),
            worst_frac);
        show(snug, "snug", " of eps");
    }
    logger().log(
        bad.empty() ? spdlog::level::info : spdlog::level::warn,
        "\t[containment {}] {} of {} held faces OUTSIDE their envelope ({} tracked faces, the "
        "rest held by nothing)",
        when,
        bad.size(),
        n_held,
        n_tracked);
    show(bad, "OUT BY", "");
}

std::vector<double> TopoOffsetTetMesh::front_ring_measures() const
{
    // energy_criterion()'s ring measure, face for face: one face_offset_term() per offset face
    // with three front corners, added to each corner; an unmeasurable face leaves its corners
    // without a ring measure.
    const auto front = [&](const size_t vid) {
        return m_vertex_extra[vid].m_is_on_offset && m_vertex_attribute[vid].m_is_rounded;
    };
    std::vector<double> sum(vert_capacity(), 0.);
    std::vector<size_t> n(vert_capacity(), 0);
    std::vector<char> bad(vert_capacity(), 0);
    for (const auto& f : offset_surface_faces()) {
        if (!front(f[0]) || !front(f[1]) || !front(f[2])) continue;
        const double term = face_offset_term(f[0], f[1], f[2]);
        for (const size_t u : f) {
            if (term < 0.) {
                bad[u] = 1;
            } else {
                sum[u] += term;
                ++n[u];
            }
        }
    }
    std::vector<double> r(vert_capacity(), std::numeric_limits<double>::quiet_NaN());
    for (size_t v = 0; v < vert_capacity(); ++v) {
        if (!bad[v] && n[v] > 0) r[v] = std::sqrt(sum[v] / double(n[v]));
    }
    return r;
}

double TopoOffsetTetMesh::ring_measure_at(const size_t vid) const
{
    const auto front = [&](const size_t u) {
        return m_vertex_extra[u].m_is_on_offset && m_vertex_attribute[u].m_is_rounded;
    };
    double sum = 0.;
    size_t n = 0;
    for (const Tuple& ft : offset_surface_faces_live_at(vid)) {
        const auto f = get_face_vids(ft);
        if (!front(f[0]) || !front(f[1]) || !front(f[2])) continue;
        const double term = face_offset_term(f[0], f[1], f[2]);
        if (term < 0.) return std::numeric_limits<double>::quiet_NaN();
        sum += term;
        ++n;
    }
    return n > 0 ? std::sqrt(sum / double(n)) : std::numeric_limits<double>::quiet_NaN();
}

void TopoOffsetTetMesh::crossing_snapshot(
    const std::string& pass,
    const bool compare,
    const bool match_positions)
{
    std::vector<double> r = front_ring_measures();
    std::vector<Vector3d> pos(vert_capacity());
    for (size_t v = 0; v < vert_capacity(); ++v) pos[v] = m_vertex_attribute[v].m_posf;
    if (compare && m_cross_valid) {
        size_t up = 0, down = 0, new_over = 0, gone_over = 0, over = 0, n = 0;
        const size_t n_old = m_cross_ring.size();
        for (size_t v = 0; v < std::max(n_old, r.size()); ++v) {
            const double now_r = v < r.size() ? r[v] : std::numeric_limits<double>::quiet_NaN();
            const double old_r =
                v < n_old ? m_cross_ring[v] : std::numeric_limits<double>::quiet_NaN();
            const bool now = std::isfinite(now_r);
            bool had = std::isfinite(old_r);
            const bool same =
                !(had && now && match_positions && v < m_cross_pos.size() && v < pos.size() &&
                  pos[v] != m_cross_pos[v]);
            if (now) {
                ++n;
                if (now_r > 1.) ++over;
            }
            if (had && now && same) {
                if (old_r <= 1. && now_r > 1.) ++up;
                if (old_r > 1. && now_r <= 1.) ++down;
                continue;
            }
            if (now && now_r > 1.) ++new_over;
            if (had && old_r > 1.) ++gone_over;
        }
        std::string extra;
        if (pass == "smooth") {
            extra = fmt::format(
                " | smoothing moves that crossed: own {}, neighbour {}",
                m_cross_own.exchange(0),
                m_cross_neighbour.exchange(0));
        }
        logger().info(
            "\t[crossings] turn {} {}: up {} (<= 1 -> > 1), down {}, new over {}, gone over {} | "
            "over now {} of {}{}",
            m_round,
            pass,
            up,
            down,
            new_over,
            gone_over,
            over,
            n,
            extra);
    }
    m_cross_ring = std::move(r);
    m_cross_pos = std::move(pos);
    m_cross_valid = true;
}

void TopoOffsetTetMesh::update_attributes()
{
    TetOptimizerMesh::update_attributes();
    // DEBUG_held_topology: after every pass of the base (split, collapse, swap, smoothing), once
    // the baseline is taken.
    if (m_held_topology) held_topology_check(m_debug_pass_name);
    if (!m_offset_params.debug_crossings || m_round <= 0) return;
    const std::string& p = m_debug_pass_name;
    if (p == "split" || p == "collapse" || p == "swap") {
        crossing_snapshot(p, true, true);
    } else if (!m_cross_valid) {
        crossing_snapshot("start", false, false);
    }
}

void TopoOffsetTetMesh::log_smoothing_pass_accounting()
{
    // Per pass, after the base's own "newton, smooth_after" line (the background).
    logger().info("\tnewton, front: {}", m_newton_front.to_string());
    logger().info(
        "\tfront veto: fired {} of {} front moves that reached it (ring sum of tet_energy rose)",
        m_front_veto_fired.exchange(0),
        m_front_veto_asked.exchange(0));
    if (swept_rule()) {
        // "exact_swept": swept_accept()'s outcomes, front and other moves apart
        for (auto* c : {&m_swept_front, &m_swept_nonfront}) {
            logger().info(
                "\t[exact_swept] {} moves: {} solves, accepted at full step {}, after 1 / 2 / 3 / "
                "4 halvings {} / {} / {} / {}, refused {}",
                c == &m_swept_front ? "front" : "other",
                c->solves.exchange(0),
                c->accepted[0].exchange(0),
                c->accepted[1].exchange(0),
                c->accepted[2].exchange(0),
                c->accepted[3].exchange(0),
                c->accepted[4].exchange(0),
                c->refused.exchange(0));
        }
        logger().info(
            "\t[exact_swept] search model derivatives: {} evaluations, {} with a face part "
            "labelled by rule (a) (a curved bisector), {} from the swept tets, {} at x0 with "
            "their Hessian, {} from the ring's band cells (front_face_derivs() threw)",
            m_swept_derivs.evals.exchange(0),
            m_swept_derivs.rule_a.exchange(0),
            m_swept_derivs.swept_tets.exchange(0),
            m_swept_derivs.swept_x0.exchange(0),
            m_swept_derivs.ring_cells.exchange(0));
    }
    if (damping_active()) {
        const size_t bounded = m_damping_bounded.exchange(0);
        const size_t moves = m_damping_moves.exchange(0);
        logger().info(
            "\t[damping] {} of {} accepted smoothing moves ended on the bound ({} x the shortest "
            "edge at the vertex)",
            bounded,
            moves,
            m_offset_params.damping_factor);
    }
    {
        // Diagnostic: where the front solves stop (see m_front_grad_abs). Bins are log10 of the
        // value; the first bin is "<= 0 or below the range".
        const auto line =
            [&](const char* what, std::array<std::atomic<size_t>, kGradBins>& bins, int lo) {
                std::string out;
                size_t n = 0;
                for (int i = 0; i < kGradBins; ++i) {
                    const size_t k = bins[size_t(i)].exchange(0);
                    n += k;
                    if (k == 0) continue;
                    if (i == 0)
                        out += fmt::format(" <1e{}:{}", lo, k);
                    else
                        out += fmt::format(" 1e{}:{}", lo + i - 1, k);
                }
                if (n > 0) logger().info("\tfront solve final {} (log10 bins:count):{}", what, out);
            };
        line("|grad|", m_front_grad_abs, -14);
        line("|grad|/|grad_0|", m_front_grad_rel, -14);
    }
    m_newton_front.reset();
    if (m_offset_params.debug_crossings && m_round > 0) crossing_snapshot("smooth", true, false);
}

void TopoOffsetTetMesh::log_smooth_trace() const
{
    const auto& s = m_smooth_trace;
    logger().info(
        "\tsmooth trace: attempted {} | before: bbox {}, unrounded {} | reached the smoother: {} "
        "on the offset surface, {} elsewhere ({} of them on another region boundary) | ({})",
        s.attempted.load(),
        s.before_bbox.load(),
        s.before_unrounded.load(),
        s.offset_attempted.load(),
        s.interior_attempted.load(),
        s.region_attempted.load(),
        m_smooth_rejects.to_string());
    logger().info(
        "\toffset term: {} attempted -> {} accepted",
        s.offset_attempted.load(),
        s.offset_accepted.load());
}

void TopoOffsetTetMesh::log_refine_block_census(const std::string& when, const double filter_energy)
    const
{
    enum Verdict { kShort = 0, kValence, kContain, kFree, kNVerdict };
    static const char* kName[kNVerdict] = {"short", "valence", "contain", "free"};

    const double l = std::max(m_params.l, 1e-16);
    const size_t val_thresh = m_params.split_high_valence_threshold > 0
                                  ? size_t(m_params.split_high_valence_threshold)
                                  : std::numeric_limits<size_t>::max();
    static constexpr int E[6][2] = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};

    std::array<size_t, kNVerdict> edge_hist{};
    std::array<size_t, kNVerdict> cell_first{};
    size_t n_bad = 0, n_inverted = 0, n_any_free = 0;
    size_t n_contain_offset = 0, n_contain_region = 0;

    struct Ex
    {
        double q = -1.;
        size_t tid = 0;
        Vector3d c = Vector3d::Zero();
        double dist = -1., phi_over_c = -1., sizing = 0.;
        std::array<double, 6> len{}, gate{};
        std::array<int, 6> verd{{-1, -1, -1, -1, -1, -1}};
        bool inverted = false;
        int label = -1;
    };
    std::array<Ex, kNVerdict> ex;

    const double c_level = m_offset_potential ? m_offset_potential->target_level() : 0.;

    for (size_t tid = 0; tid < tet_capacity(); ++tid) {
        if (!tuple_from_tet(tid).is_valid(*this)) continue;
        const double q = tet_amips(tid);
        if (!(q >= filter_energy)) continue;
        ++n_bad;

        const auto vs = oriented_tet_vids(tid);
        const bool inv = is_inverted(tuple_from_tet(tid));
        if (inv) ++n_inverted;

        Ex cand;
        cand.q = q;
        cand.tid = tid;
        cand.inverted = inv;
        cand.label = m_tet_attribute[tid].label;
        cand.sizing = std::numeric_limits<double>::max();
        for (const size_t v : vs) {
            cand.c += m_vertex_attribute[v].m_posf / 4.;
            cand.sizing = std::min(cand.sizing, m_vertex_attribute[v].m_sizing_scalar);
        }
        // The line's "dist to complex": the distance to the input complex itself, 0 inside its
        // solid (input_complex_distance()).
        if (m_input_complex_envelope) cand.dist = input_complex_distance(cand.c);
        if (m_offset_potential && c_level > 0.) {
            const OffsetPotential3D& pot = m_offset_params.offsets.size() > 1
                                               ? potential_for_region(place_piece(vs.data(), 4))
                                               : *m_offset_potential;
            cand.phi_over_c = pot.value(cand.c) / pot.target_level();
        }

        int best = kShort;
        for (int k = 0; k < 6; ++k) {
            const size_t a = vs[size_t(E[k][0])], b = vs[size_t(E[k][1])];
            const Vector3d& pa = m_vertex_attribute[a].m_posf;
            const Vector3d& pb = m_vertex_attribute[b].m_posf;
            const double len2 = (pb - pa).squaredNorm();
            const double sr = 0.5 * (m_vertex_attribute[a].m_sizing_scalar +
                                     m_vertex_attribute[b].m_sizing_scalar);
            const double gate2 = m_params.splitting_l2 * sr * sr;
            cand.len[size_t(k)] = std::sqrt(len2);
            cand.gate[size_t(k)] = std::sqrt(std::max(gate2, 0.));

            Verdict v;
            if (len2 < gate2) {
                v = kShort;
            } else {
                // The link of the edge: the two other vertices of this tet stand in for it.
                bool valence_blocked = false;
                for (const size_t w : vs) {
                    if (w != a && w != b && vertex_valence(w) > val_thresh) valence_blocked = true;
                }
                if (valence_blocked) {
                    v = kValence;
                } else {
                    v = kFree;
                    // The child triangles' envelope is the parent's, so one dispatch serves both
                    // halves.
                    for (const size_t w : vs) {
                        if (w == a || w == b) continue;
                        const auto found = try_tuple_from_face({{a, b, w}});
                        if (!found) continue;
                        const size_t fid = std::get<1>(*found);
                        if (!m_face_attribute[fid].m_is_surface_fs) continue;
                        const std::shared_ptr<Envelope> env =
                            surface_envelope_for_face({{a, b, w}}, m_face_attribute[fid]);
                        if (!env) continue;
                        const Vector3d mid = 0.5 * (pa + pb);
                        const Vector3d& pw = m_vertex_attribute[w].m_posf;
                        if (env->is_outside(std::array<Vector3d, 3>{{pa, mid, pw}}) ||
                            env->is_outside(std::array<Vector3d, 3>{{mid, pb, pw}})) {
                            v = kContain;
                            if (face_is_offset(fid))
                                ++n_contain_offset;
                            else
                                ++n_contain_region;
                            break;
                        }
                    }
                }
            }
            cand.verd[size_t(k)] = int(v);
            if (v == kFree)
                best = kFree;
            else if (best != kFree && v > best)
                best = v;
            ++edge_hist[size_t(v)];
        }
        ++cell_first[size_t(best)];
        if (best == kFree) ++n_any_free;
        if (cand.q > ex[size_t(best)].q) ex[size_t(best)] = cand;
    }

    if (n_bad == 0) {
        logger().info("\t[refine-block {}] no element at or above {:.4g}", when, filter_energy);
        return;
    }

    std::string cells, edges;
    for (int v = 0; v < kNVerdict; ++v) {
        if (cell_first[size_t(v)])
            cells +=
                fmt::format("{}{} {}", cells.empty() ? "" : ", ", cell_first[size_t(v)], kName[v]);
        if (edge_hist[size_t(v)])
            edges +=
                fmt::format("{}{} {}", edges.empty() ? "" : ", ", edge_hist[size_t(v)], kName[v]);
    }
    logger().info(
        "\t[refine-block {}] {} elements >= {:.4g} ({} exactly inverted) | best edge per element: "
        "{} | all {} edges: {} | containment refusals by class: {} offset, {} region | "
        "target l {:.6g}, split needs length >= {:.4g} x mean sizing",
        when,
        n_bad,
        filter_energy,
        n_inverted,
        cells,
        6 * n_bad,
        edges,
        n_contain_offset,
        n_contain_region,
        l,
        std::sqrt(std::max(m_params.splitting_l2, 0.)));

    logger().info(
        "\t[refine-block {}] {} of {} bad elements have at least one splittable edge -- for those "
        "the gates are NOT the obstacle",
        when,
        n_any_free,
        n_bad);

    for (int v = 0; v < kNVerdict; ++v) {
        const Ex& e = ex[size_t(v)];
        if (e.q < 0.) continue;
        std::string per_edge;
        for (int k = 0; k < 6; ++k) {
            per_edge += fmt::format(
                "{}{:.4g}/{:.4g} [{}]",
                k ? ", " : "",
                e.len[size_t(k)],
                e.gate[size_t(k)],
                kName[e.verd[size_t(k)]]);
        }
        logger().info(
            "\t  worst [{}]: t{} q {:.4g}{} label {} at ({:.6g}, {:.6g}, {:.6g}) | dist to complex "
            "{:.6g} = {:.4g}x delta | Phi/c {:.6g} | min sizing {:.6g} = {:.4g}x l | edges "
            "len/gate {}",
            kName[v],
            e.tid,
            e.q,
            e.inverted ? " INVERTED" : "",
            e.label,
            e.c.x(),
            e.c.y(),
            e.c.z(),
            e.dist,
            e.dist / std::max(m_offset_params.target_distance, 1e-16),
            e.phi_over_c,
            e.sizing,
            e.sizing / l,
            per_edge);
    }
}

void TopoOffsetTetMesh::log_stuck_refine_census(const double max_metric, const double filter_energy)
{
    ++m_stuck_calls;

    const double l = std::max(m_params.l, 1e-16);
    const double cell = l / 10.;

    size_t n_cells = 0, n_over_filter = 0, n_max = 0;
    size_t n_exact_inverted = 0, n_float_only = 0, n_unrounded = 0;
    std::array<size_t, 3> by_class{{0, 0, 0}}; // ambient / input complex / band
    size_t n_below_gate = 0, n_at_floor = 0;
    std::vector<double> volumes, shortest, aspects;
    std::vector<size_t> max_tids;
    std::set<std::tuple<long, long, long>> cells;
    static constexpr int E[6][2] = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};

    for (size_t tid = 0; tid < tet_capacity(); ++tid) {
        const Tuple tt = tuple_from_tet(tid);
        if (!tt.is_valid(*this)) continue;
        ++n_cells;
        const double q = tet_amips(tid);
        if (q >= filter_energy) ++n_over_filter;
        if (cell_quality(tid) < MAX_ENERGY) continue;
        ++n_max;
        max_tids.push_back(tid);

        const auto vs = oriented_tet_vids(tid);
        const bool exact_bad = is_inverted(tt);
        const bool float_bad = is_inverted_f(tt);
        if (exact_bad)
            ++n_exact_inverted;
        else if (float_bad)
            ++n_float_only;
        bool any_unrounded = false;
        for (const size_t v : vs) any_unrounded |= !m_vertex_attribute[v].m_is_rounded;
        if (any_unrounded) ++n_unrounded;

        const int lab = m_tet_attribute[tid].label;
        by_class[lab >= 0 && lab <= 2 ? size_t(lab) : size_t(0)]++;

        std::array<Vector3d, 4> p;
        for (int i = 0; i < 4; ++i) p[size_t(i)] = m_vertex_attribute[vs[size_t(i)]].m_posf;
        volumes.push_back(std::abs((p[1] - p[0]).cross(p[2] - p[0]).dot(p[3] - p[0]) / 6.));
        double lo = std::numeric_limits<double>::max(), hi = 0.;
        for (const auto& e : E) {
            const double len = (p[size_t(e[0])] - p[size_t(e[1])]).norm();
            lo = std::min(lo, len);
            hi = std::max(hi, len);
        }
        shortest.push_back(lo);
        aspects.push_back(lo > 0. ? hi / lo : std::numeric_limits<double>::infinity());

        double sbar_hi = 0.;
        for (const size_t v : vs) sbar_hi += m_vertex_attribute[v].m_sizing_scalar;
        sbar_hi /= 4.;
        if (hi <= l * sbar_hi * 4. / 3.) ++n_below_gate;
        bool at_floor = true;
        for (const size_t v : vs)
            at_floor &= m_vertex_attribute[v].m_sizing_scalar <=
                        m_params.stuck_refine_min_scalar * (1. + 1e-9);
        if (at_floor) ++n_at_floor;

        const Vector3d ctr = (p[0] + p[1] + p[2] + p[3]) / 4.;
        cells.insert(
            {long(std::floor(ctr[0] / cell)),
             long(std::floor(ctr[1] / cell)),
             long(std::floor(ctr[2] / cell))});
    }

    if (n_max == 0) {
        logger().info(
            "[stuck-census #{}] {} tets, {} at or over filter {:.4}, NONE at MAX_ENERGY -- the "
            "stall is merely-bad elements, not degenerate ones (max metric {:.4})",
            m_stuck_calls,
            n_cells,
            n_over_filter,
            filter_energy,
            max_metric);
        m_stuck_prev_cells.clear();
        return;
    }

    auto pct = [&](size_t k) { return 100. * double(k) / double(n_max); };
    auto med = [](std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };

    // Connected clusters among the MAX_ENERGY tets, by shared face.
    std::unordered_map<size_t, size_t> idx_of;
    for (size_t i = 0; i < max_tids.size(); ++i) idx_of[max_tids[i]] = i;
    std::vector<size_t> parent(max_tids.size());
    std::iota(parent.begin(), parent.end(), size_t(0));
    std::function<size_t(size_t)> find = [&](size_t x) {
        while (parent[x] != x) x = parent[x] = parent[parent[x]];
        return x;
    };
    std::map<std::array<size_t, 3>, size_t> face_owner;
    for (size_t i = 0; i < max_tids.size(); ++i) {
        const auto vs = oriented_tet_vids(max_tids[i]);
        for (int skip = 0; skip < 4; ++skip) {
            std::array<size_t, 3> f = face_corners_from(vs, skip);
            std::sort(f.begin(), f.end());
            auto it = face_owner.find(f);
            if (it == face_owner.end()) {
                face_owner[f] = i;
            } else {
                const size_t ra = find(it->second), rb = find(i);
                if (ra != rb) parent[ra] = rb;
            }
        }
    }
    std::unordered_map<size_t, size_t> comp_size;
    for (size_t i = 0; i < max_tids.size(); ++i) comp_size[find(i)]++;
    size_t largest = 0;
    for (const auto& [root, sz] : comp_size) largest = std::max(largest, sz);

    size_t overlap = 0;
    for (const auto& c : cells)
        if (m_stuck_prev_cells.count(c)) ++overlap;
    const double overlap_pct =
        m_stuck_prev_cells.empty() ? 0. : 100. * double(overlap) / double(cells.size());

    logger().info(
        "[stuck-census #{}] {} tets | {} at/over filter {:.4} | {} at MAX_ENERGY ({:.2f}%)",
        m_stuck_calls,
        n_cells,
        n_over_filter,
        filter_energy,
        n_max,
        100. * double(n_max) / double(std::max<size_t>(n_cells, 1)));
    logger().info(
        "[stuck-census #{}]   cause: exactly inverted {} ({:.1f}%), float-degenerate only {} "
        "({:.1f}%), neither {} | with an unrounded vertex {} ({:.1f}%)",
        m_stuck_calls,
        n_exact_inverted,
        pct(n_exact_inverted),
        n_float_only,
        pct(n_float_only),
        n_max - n_exact_inverted - n_float_only,
        n_unrounded,
        pct(n_unrounded));
    logger().info(
        "[stuck-census #{}]   class: ambient {}, input complex {}, band {} | clusters {}, "
        "largest {} tets | grid cells {} ({:.1f}% shared with the previous census)",
        m_stuck_calls,
        by_class[0],
        by_class[1],
        by_class[2],
        comp_size.size(),
        largest,
        cells.size(),
        overlap_pct);
    logger().info(
        "[stuck-census #{}]   geometry: volume med {:.6g} (min {:.6g}), shortest edge med {:.6g}, "
        "aspect med {:.6g} | target l {:.6g}",
        m_stuck_calls,
        med(volumes),
        volumes.front(),
        med(shortest),
        med(aspects),
        l);
    logger().info(
        "[stuck-census #{}]   refinement applicable? {} of {} are ALREADY below the split gate "
        "({:.1f}%), {} are at the sizing floor {:.6g} ({:.1f}%)",
        m_stuck_calls,
        n_below_gate,
        n_max,
        pct(n_below_gate),
        n_at_floor,
        m_params.stuck_refine_min_scalar,
        pct(n_at_floor));

    const size_t split_created = m_deg_split_created.load();
    logger().info(
        "[stuck-census #{}]   created since the last census: by SPLIT {} needle tets (a split "
        "is never refused on quality)",
        m_stuck_calls,
        split_created - m_deg_prev_split_created);
    m_deg_prev_split_created = split_created;

    m_stuck_prev_cells = std::move(cells);
}

void TopoOffsetTetMesh::report_needle(const char* op, const size_t tid, const double parent_q) const
{
    if (m_needle_reports.fetch_add(1) >= kNeedleReports) return;

    const auto vs = oriented_tet_vids(tid);
    std::array<Vector3d, 4> p;
    for (int i = 0; i < 4; ++i) p[size_t(i)] = m_vertex_attribute[vs[size_t(i)]].m_posf;
    const double vol = (p[1] - p[0]).cross(p[2] - p[0]).dot(p[3] - p[0]) / 6.;
    static constexpr int E[6][2] = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};
    std::string edges;
    for (const auto& e : E) {
        edges += fmt::format(
            "{}{:.6g}",
            edges.empty() ? "" : " ",
            (p[size_t(e[0])] - p[size_t(e[1])]).norm());
    }

    std::string per_vertex;
    for (int k = 0; k < 4; ++k) {
        const size_t v = vs[size_t(k)];
        const auto& x = m_vertex_extra[v];
        per_vertex += fmt::format(
            "\n\t    v{} id {} ({:.17g}, {:.17g}, {:.17g}) input {} offset {} region {} held {} "
            "epoch {} rounded {} sizing {:.6g}",
            k,
            v,
            p[size_t(k)][0],
            p[size_t(k)][1],
            p[size_t(k)][2],
            x.m_is_on_input,
            x.m_is_on_offset,
            x.m_is_on_region,
            vertex_is_held(v),
            x.m_born_epoch,
            m_vertex_attribute[v].m_is_rounded,
            m_vertex_attribute[v].m_sizing_scalar);
    }
    logger().info(
        "[needle #{}] created at {} | tid {} label {} | volume {:.6g} | edges {} "
        "| parent AMIPS {} | is_inverted {} is_inverted_f {} | epoch {}{}",
        m_needle_reports.load(),
        op,
        tid,
        m_tet_attribute[tid].label,
        vol,
        edges,
        parent_q < 0. ? std::string("n/a") : fmt::format("{:.6g}", parent_q),
        is_inverted(tuple_from_tet(tid)),
        is_inverted_f(tuple_from_tet(tid)),
        m_op_epoch,
        per_vertex);
}

void TopoOffsetTetMesh::needle_scan(const char* when) const
{
    size_t n = 0;
    double worst_vol = std::numeric_limits<double>::max();
    size_t worst_tid = 0;
    std::array<size_t, 3> by_class{{0, 0, 0}};
    for (size_t tid = 0; tid < tet_capacity(); ++tid) {
        if (!tuple_from_tet(tid).is_valid(*this)) continue;
        if (tet_amips(tid) < kNeedleQuality) continue;
        ++n;
        const int lab = m_tet_attribute[tid].label;
        by_class[lab >= 0 && lab <= 2 ? size_t(lab) : size_t(0)]++;
        const auto vs = oriented_tet_vids(tid);
        const Vector3d& a = m_vertex_attribute[vs[0]].m_posf;
        const Vector3d& b = m_vertex_attribute[vs[1]].m_posf;
        const Vector3d& c = m_vertex_attribute[vs[2]].m_posf;
        const Vector3d& d = m_vertex_attribute[vs[3]].m_posf;
        const double vol = std::abs((b - a).cross(c - a).dot(d - a)) / 6.;
        if (vol < worst_vol) {
            worst_vol = vol;
            worst_tid = tid;
        }
    }
    if (n == 0) {
        logger().info("[needle-scan] {}: NONE", when);
        return;
    }
    logger().warn(
        "[needle-scan] {}: {} tets over AMIPS {:g} (ambient {}, input complex {}, band {}), "
        "smallest volume {:.6g} at tid {}",
        when,
        n,
        kNeedleQuality,
        by_class[0],
        by_class[1],
        by_class[2],
        worst_vol,
        worst_tid);
    needle_forensics();
    logger().info(
        "[needle-smooth] cumulative: {} visits with a needle in the ring | {} produced a "
        "candidate | {} actually repaired it | {} did not move the vertex at all",
        m_needle_smooth_offered.load(),
        m_needle_smooth_reached.load(),
        m_needle_smooth_fixed.load(),
        m_needle_smooth_stationary.load());
    report_needle("scan", worst_tid, -1.);
}

double TopoOffsetTetMesh::ring_max_quality(const size_t vid) const
{
    double m = -1.;
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        m = std::max(m, tet_amips(tid));
    }
    return m;
}

double TopoOffsetTetMesh::tet_flatness(const size_t tid) const
{
    const auto vs = oriented_tet_vids(tid);
    const Vector3d& a = m_vertex_attribute[vs[0]].m_posf;
    const Vector3d& b = m_vertex_attribute[vs[1]].m_posf;
    const Vector3d& c = m_vertex_attribute[vs[2]].m_posf;
    const Vector3d& d = m_vertex_attribute[vs[3]].m_posf;
    const double six_vol = std::abs((b - a).cross(c - a).dot(d - a));
    const double lmax = std::max(
        {(b - a).norm(),
         (c - a).norm(),
         (d - a).norm(),
         (c - b).norm(),
         (d - b).norm(),
         (d - c).norm()});
    return lmax > 0. ? six_vol / (lmax * lmax * lmax) : 0.;
}

void TopoOffsetTetMesh::record_flatness(
    const char* op,
    const double parent_flat,
    const size_t child_tid) const
{
    const double child = tet_flatness(child_tid);
    if (child >= kFlatThreshold) return;
    const bool from_healthy = parent_flat >= kFlatThreshold;
    if (from_healthy) {
        if (op[0] == 'S')
            ++m_flat_created_split;
        else
            ++m_flat_created_collapse;
    } else {
        ++m_flat_worsened_split;
    }
    if (from_healthy && m_flat_genesis_reports.fetch_add(1) < 10) {
        const auto vs = oriented_tet_vids(child_tid);
        std::string vtx;
        for (int k = 0; k < 4; ++k) {
            const auto& x = m_vertex_extra[vs[size_t(k)]];
            const Vector3d& p = m_vertex_attribute[vs[size_t(k)]].m_posf;
            vtx += fmt::format(
                "\n\t    v{} id {} ({:.17g}, {:.17g}, {:.17g}) epoch {} input {} region {} held "
                "{}",
                k,
                vs[size_t(k)],
                p[0],
                p[1],
                p[2],
                x.m_born_epoch,
                x.m_is_on_input,
                x.m_is_on_region,
                vertex_is_held(vs[size_t(k)]));
        }
        logger().info(
            "[genesis #{}] {} turned a HEALTHY tet into a flat one: flatness {:.6g} -> {:.6g} "
            "(threshold {:g}) | tid {} label {} | AMIPS {:.6g}{}",
            m_flat_genesis_reports.load(),
            op,
            parent_flat,
            child,
            kFlatThreshold,
            child_tid,
            m_tet_attribute[child_tid].label,
            tet_amips(child_tid),
            vtx);
    }
}

void TopoOffsetTetMesh::needle_forensics() const
{
    const double l = std::max(m_params.l, 1e-16);
    const double coll_c = std::sqrt(std::max(m_params.collapsing_l2, 0.)); // = 4/5 l
    const double split_c = std::sqrt(std::max(m_params.splitting_l2, 0.)); // = 4/3 l
    static constexpr int E[6][2] = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};

    std::vector<std::pair<double, size_t>> flat;
    for (size_t tid = 0; tid < tet_capacity(); ++tid) {
        if (!tuple_from_tet(tid).is_valid(*this)) continue;
        const double f = tet_flatness(tid);
        if (f < kFlatThreshold) flat.emplace_back(f, tid);
    }
    std::sort(flat.begin(), flat.end());
    if (flat.empty()) {
        logger().info("[forensics] 0 tets flatter than {:g}", kFlatThreshold);
    }
    if (!flat.empty())
        logger().warn(
            "[forensics] {} tets flatter than {:g} | gates: collapse 4/5*l = {:.6g}, split 4/3*l "
            "= {:.6g}, both scaled by the edge's mean sizing scalar",
            flat.size(),
            kFlatThreshold,
            coll_c,
            split_c);

    const size_t show = std::min<size_t>(flat.size(), 4);
    for (size_t i = 0; i < show; ++i) {
        const size_t tid = flat[i].second;
        const auto vs = oriented_tet_vids(tid);
        logger().warn(
            "[forensics] tet {} flatness {:.4g} AMIPS {:.6g} label {}",
            tid,
            flat[i].first,
            tet_amips(tid),
            m_tet_attribute[tid].label);
        for (const auto& e : E) {
            const size_t u = vs[size_t(e[0])], w = vs[size_t(e[1])];
            const double len = (m_vertex_attribute[u].m_posf - m_vertex_attribute[w].m_posf).norm();
            const double sbar =
                (m_vertex_attribute[u].m_sizing_scalar + m_vertex_attribute[w].m_sizing_scalar) /
                2.;
            const Tuple et = tuple_from_edge({{u, w}});
            const bool surf = const_cast<TopoOffsetTetMesh*>(this)->is_edge_on_surface(et);
            logger().warn(
                "[forensics]   edge {}-{} len {:.6g} | collapse gate {:.6g} -> {} | split gate "
                "{:.6g} -> {} | force-split queued {} | on_surface {}",
                u,
                w,
                len,
                coll_c * sbar,
                len <= coll_c * sbar ? "offered" : "NEVER OFFERED (too long)",
                split_c * sbar,
                len > split_c * sbar ? "SPLIT CANDIDATE" : "too short",
                is_force_split_edge(u, w),
                surf);
        }
    }

    // ---- coincident vertices ----
    const double eps = 1e-9 * l;
    std::unordered_map<long long, std::vector<size_t>> cells;
    const auto key = [&](const Vector3d& p) {
        return (long long)(std::llround(p[0] / (eps * 10.))) * 1000003LL * 1000003LL +
               (long long)(std::llround(p[1] / (eps * 10.))) * 1000003LL +
               (long long)(std::llround(p[2] / (eps * 10.)));
    };
    std::vector<size_t> live;
    for (const Tuple& v : get_vertices()) live.push_back(v.vid(*this));
    for (const size_t v : live) cells[key(m_vertex_attribute[v].m_posf)].push_back(v);
    size_t n_pairs = 0, n_pairs_no_edge = 0;
    std::string first;
    for (const auto& [k, group] : cells) {
        for (size_t i = 0; i < group.size(); ++i) {
            for (size_t j = i + 1; j < group.size(); ++j) {
                const double d =
                    (m_vertex_attribute[group[i]].m_posf - m_vertex_attribute[group[j]].m_posf)
                        .norm();
                if (d > eps) continue;
                ++n_pairs;
                const auto nbs = get_one_ring_vids_for_vertex(group[i]);
                const bool shares = std::find(nbs.begin(), nbs.end(), group[j]) != nbs.end();
                if (!shares) ++n_pairs_no_edge;
                if (first.empty()) {
                    first = fmt::format(
                        "first: {} and {} are {:.3g} apart, share an edge: {}",
                        group[i],
                        group[j],
                        d,
                        shares);
                }
            }
        }
    }
    if (n_pairs == 0) {
        logger().info("[forensics] coincident vertices (closer than {:.3g}): none", eps);
    }
    if (n_pairs > 0)
        logger().warn(
            "[forensics] coincident vertices (closer than {:.3g}): {} pairs, {} of them NOT joined "
            "by an edge (no collapse can reach those). {}",
            eps,
            n_pairs,
            n_pairs_no_edge,
            first.empty() ? "none" : first);
    logger().info(
        "[forensics] genesis tally: flat tets made from a HEALTHY parent -- split {}, collapse "
        "{} | flat-from-flat (multiplication) {}",
        m_flat_created_split.load(),
        m_flat_created_collapse.load(),
        m_flat_worsened_split.load());
}

std::vector<bool> TopoOffsetTetMesh::band_vertex_mask() const
{
    std::vector<bool> on_band(vert_capacity(), false);
    for (const Tuple& f : get_faces()) {
        if (!face_is_offset_surface_live(f)) continue;
        for (const size_t vid : get_face_vids(f)) on_band[vid] = true;
    }
    return on_band;
}

double TopoOffsetTetMesh::band_vertex_distance_error(const size_t vid) const
{
    // At the vertex's piece's target distance, from its own piece (place_piece(); the run's and
    // the whole complex with one entry).
    const Vector3d p = m_vertex_attribute[vid].m_posf;
    if (m_offset_params.offsets.size() <= 1)
        return std::abs(input_complex_distance(p) - m_offset_params.target_distance);
    const int r = place_piece(&vid, 1);
    return std::abs(std::sqrt(envelope_for(r)->squared_distance(p)) - region_delta(r));
}

double TopoOffsetTetMesh::band_vertex_residual(const size_t vid) const
{
    return front_vertex_residual_length(vid);
}

TopoOffsetTetMesh::FaceSamples TopoOffsetTetMesh::offset_face_samples(const Tuple& f) const
{
    FaceSamples s;
    if (m_offset_params.stencil_order < 0) return s;
    for (const size_t v : get_face_vids(f)) {
        if (!band_vertex_is_reachable(v)) return s;
    }
    const OffsetPotential3D& pot = potential_for_face(f);
    for_each_offset_face_sample(f, [&](const Vector3d& q, double, double, double) {
        const double r = pot.residual_length(q);
        s.max = std::max(s.max, r);
        s.sum += r;
        ++s.n;
    });
    return s;
}

TopoOffsetTetMesh::DistanceSplit TopoOffsetTetMesh::residual_split() const
{
    // The band's Phi residual. Every offset-surface vertex and every face sample counts toward
    // the driving max, pinned ones included; the reachable/pinned split is attribution. Same as
    // 2D.
    const std::vector<bool> on_band = band_vertex_mask();

    DistanceSplit s;
    double sum_reachable = 0.;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (!on_band[vid]) continue;
        const Vector3d p = m_vertex_attribute[vid].m_posf;
        const double err = front_vertex_residual_length(vid);
        s.max_reachable = std::max(s.max_reachable, err);
        s.max_at_vertex = std::max(s.max_at_vertex, err);
        sum_reachable += err;
        ++s.n_reachable;
        if (band_vertex_is_reachable(vid)) {
            if (!potential_for(vid).within_support(p)) {
                ++s.n_outside_support;
                const double d = input_complex_distance(p);
                if (d > s.worst_outside_dist) {
                    s.worst_outside_dist = d;
                    s.worst_outside_vid = vid;
                }
            }
        } else {
            s.max_pinned = std::max(s.max_pinned, err);
            ++s.n_pinned;
        }
    }
    for (const Tuple& f : get_faces()) {
        if (!face_is_offset_surface_live(f)) continue;
        const FaceSamples fs = offset_face_samples(f);
        if (fs.n == 0) continue;
        s.max_reachable = std::max(s.max_reachable, fs.max);
        s.max_in_face = std::max(s.max_in_face, fs.max);
        sum_reachable += fs.sum;
        s.n_reachable += fs.n;
    }

    s.avg_reachable = (s.n_reachable > 0) ? sum_reachable / s.n_reachable : 0.;
    return s;
}

TopoOffsetTetMesh::GradientSplit TopoOffsetTetMesh::gradient_split(
    const bool include_face_samples) const
{
    // ||grad (Phi(x) - c)^2|| at every band vertex, on the field the vertex is placed on, plus
    // the face-interior half on the same lattice the residual is sampled on. Same as 2D.
    const std::vector<bool> on_band = band_vertex_mask();
    std::vector<std::unique_ptr<OffsetEnergy3D>> energies;
    for (const auto& rp : m_region_potentials)
        energies.push_back(std::make_unique<OffsetEnergy3D>(rp, 1.0, true, true));
    OffsetEnergy3D union_energy(m_offset_potential, 1.0, true, true);
    const auto energy_for = [&](const int region) -> OffsetEnergy3D& {
        return (region >= 0 && size_t(region) < energies.size()) ? *energies[size_t(region)]
                                                                 : union_energy;
    };

    GradientSplit s;
    double sum_reachable = 0.;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (!on_band[vid]) continue;
        if (!m_vertex_extra[vid].m_is_on_offset) continue;

        if (!m_vertex_attribute[vid].m_is_rounded) {
            ++s.n_skipped_unrounded;
            continue;
        }
        const std::vector<Tuple> locs = get_one_ring_tets_for_vertex(v);
        if (locs.empty()) continue;
        bool inverted = false;
        for (const Tuple& loc : locs) {
            if (is_inverted_f(loc)) {
                inverted = true;
                break;
            }
        }
        if (inverted) {
            ++s.n_skipped_inverted;
            continue;
        }

        Eigen::VectorXd g(3);
        const Eigen::VectorXd x = m_vertex_attribute[vid].m_posf;
        energy_for(vertex_region(vid)).gradient(x, g);
        const double gn = g.norm();

        if (!band_vertex_is_reachable(vid)) {
            s.max_pinned = std::max(s.max_pinned, gn);
            ++s.n_pinned;
            continue;
        }

        s.max_reachable = std::max(s.max_reachable, gn);
        s.max_at_vertex = std::max(s.max_at_vertex, gn);
        sum_reachable += gn;
        ++s.n_reachable;
    }

    if (include_face_samples) {
        for (const Tuple& f : get_faces()) {
            if (!face_is_offset_surface_live(f)) continue;
            const auto vs = get_face_vids(f);
            const bool gating = band_vertex_is_reachable(vs[0]) &&
                                band_vertex_is_reachable(vs[1]) && band_vertex_is_reachable(vs[2]);
            const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
            size_t band = f.tid(*this);
            if (!cell_is_offset_band(band) && opp) band = opp->tid(*this);
            const int region = band < m_cell_region.size() ? m_cell_region[band] : -1;
            for_each_offset_face_sample(f, [&](const Vector3d& q, double, double, double) {
                ++s.n_face_samples;
                if (!gating) return;
                Eigen::VectorXd g(3);
                energy_for(region).gradient(Eigen::VectorXd(q), g);
                s.max_in_face = std::max(s.max_in_face, g.norm());
            });
        }
    }

    s.avg_reachable = (s.n_reachable > 0) ? sum_reachable / s.n_reachable : 0.;
    return s;
}

TopoOffsetTetMesh::EnergyCriterion TopoOffsetTetMesh::energy_criterion()
{
    EnergyCriterion s;
    // THE bar, as a length: a face is resolved when its RMS relative error is within it, and a
    // vertex placed when its own relative error is. One key for both since 2026-09-24. The
    // offset surface's envelope (envelope_size) holds the front in a TetWild pass alone and is
    // not an accuracy.
    s.bar_length = m_offset_params.front_conv;
    const auto front = [&](const size_t vid) {
        return m_vertex_extra[vid].m_is_on_offset && m_vertex_attribute[vid].m_is_rounded;
    };
    std::vector<char> placed(vert_capacity(), 0);
    // front_measure "vertex_ring": the ring measure is accumulated per corner from the face
    // loop's own face_offset_term() calls below, so it judges exactly the face numbers the face
    // mode does, every face weighted equally. See EnergyCriterion::ring_exit.
    s.ring_exit = m_offset_params.front_measure == "vertex_ring";
    // ring_n: the faces summed at each vertex, the denominator of every ring mean.
    std::vector<double> ring_sum;
    std::vector<size_t> ring_n;
    std::vector<char> ring_bad;
    if (s.ring_exit) {
        ring_sum.assign(vert_capacity(), 0.);
        ring_n.assign(vert_capacity(), 0);
        ring_bad.assign(vert_capacity(), 0);
    }
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (!front(vid)) continue;
        // gn is the vertex's convergence measure over the one bar; rho the
        // length residual_length(), its actual distance to the level set. rho is
        // reported and gates measurability, NOT placement: front_placed_by_ratio() is the one
        // notion, and it reads gn. See the declaration for what qualifying the sag test's corners
        // by rho instead used to cost.
        const Vector3d p = m_vertex_attribute[vid].m_posf;
        const double rho = front_vertex_residual_length(vid);
        const double gn = front_vertex_conv_ratio(vid);
        if (!std::isfinite(rho) || !std::isfinite(gn)) {
            ++s.n_unmeasurable;
            continue;
        }
        if (front_placed_by_ratio(gn)) {
            placed[vid] = 1;
        } else {
            ++s.n_unplaced;
        }
        ++s.n_vertices;
        s.sum_vertex += gn;
        if (gn > s.max_vertex) {
            s.max_vertex = gn;
            s.worst_vid = vid;
        }
    }
    // The resolution test is per FACE, sampled over its interior lattice: on a surface the
    // interpolation error peaks inside the face, and a chord test on the edges alone misses it.
    for (const auto& f : offset_surface_faces()) {
        const size_t va = f[0], vb = f[1], vc = f[2];
        if (!front(va) || !front(vb) || !front(vc)) continue;
        // ONE call feeds both jobs: this number is the loop's exit test (max_face / faces_ok(),
        // see converged()) AND what decides which faces the refinement is handed. Under
        // front_measure "vertex_ring" it feeds both through the ring measure instead. gn is
        // the root of the face term, the figure the logs print.
        const double term = face_offset_term(va, vb, vc);
        const double gn = term < 0. ? -1. : std::sqrt(term); // the sag / bar_length
        if (gn < 0.) {
            ++s.n_unmeasurable;
            if (s.ring_exit) ring_bad[va] = ring_bad[vb] = ring_bad[vc] = 1;
            continue;
        }
        const Vector3d& pa = m_vertex_attribute[va].m_posf;
        const Vector3d& pb = m_vertex_attribute[vb].m_posf;
        const Vector3d& pc = m_vertex_attribute[vc].m_posf;
        const Vector3d centroid = (pa + pb + pc) / 3.;
        if (s.ring_exit) {
            for (const size_t u : {va, vb, vc}) {
                ring_sum[u] += term;
                ++ring_n[u];
            }
        }
        // The longest edge is the chord the target is derived from.
        const std::array<std::pair<size_t, size_t>, 3> es = {{{va, vb}, {vb, vc}, {vc, va}}};
        size_t la = va, lb = vb;
        double len = 0.;
        for (const auto& [u, w] : es) {
            const double d = (m_vertex_attribute[u].m_posf - m_vertex_attribute[w].m_posf).norm();
            if (d > len) {
                len = d;
                la = u;
                lb = w;
            }
        }
        ++s.n_faces;
        s.sum_face += gn;
        if (gn > s.max_face) {
            s.max_face = gn;
        }
        if (gn > s.bar) {
            ++s.n_faces_over;
            const bool corners_placed = placed[va] && placed[vb] && placed[vc];
            if (corners_placed) ++s.n_faces_over_placed;
            // Every face over the bar is refinable, placed or not. There is no placement gate:
            // under one unified measure the corners can be held off the level set BY the sag of
            // the very faces such a gate would refuse to refine, leaving the loop no lever.
            // `n_faces_over_placed` and `max_face_placed` are the PLACED subset, for reporting
            // only. Under the ring measure no face is handed to the refinement: the vertices
            // are, after this loop.
            if (!s.ring_exit) {
                // Refinable only if the rule can still lower a target; judged against the MAX of
                // the three scalars (the 2D twin uses the max of its chord's two).
                const double l = std::max(m_params.l, 1e-300);
                const double s_floor = std::max(
                    m_offset_params.min_sizing_scalar,
                    m_offset_params.min_edge_length / l);
                const size_t lc = (la != va && lb != va) ? va : ((la != vb && lb != vb) ? vb : vc);
                const double have = std::max(
                    {m_vertex_attribute[va].m_sizing_scalar,
                     m_vertex_attribute[vb].m_sizing_scalar,
                     m_vertex_attribute[vc].m_sizing_scalar});
                // How short this face's chord would have to become, as a sizing scalar: the
                // chord rule inverts the sagitta's power law to a length. Refinement itself is
                // the halving in refine_front_by_halving(), but the question asked here is the
                // same one either way -- is there any target left below what the corners
                // already carry, or are they at the floor.
                const double target =
                    front_chord_target(la, lb, len, gn * s.bar_length, s.bar_length);
                const double sn =
                    std::clamp(target / l, s_floor, m_offset_params.max_sizing_scalar);
                if (sn < have) {
                    s.refinable.push_back({la, lb, lc, gn * s.bar_length, len});
                } else {
                    // Not handed to the refinement, for one of two reasons. Either the corners
                    // are at the sizing floor (have <= s_floor): nothing can refine the face and
                    // it blocks the exit for good. Or the chord target, which is at most half
                    // the longest edge, is not below have x l: that edge is then at least twice
                    // the largest target length at the corners, long enough for the split
                    // pass's length gate, which shortens it with no lowering at all.
                    ++s.n_at_floor;
                    s.floor_scalar = s_floor;
                    s.floor_from_min_edge_length =
                        m_offset_params.min_edge_length / l > m_offset_params.min_sizing_scalar;
                    if (gn > s.max_face_at_floor) {
                        s.max_face_at_floor = gn;
                        s.worst_at_floor_centroid = centroid;
                        s.worst_at_floor_scalar = have;
                    }
                    if (have <= s_floor) {
                        ++s.n_corners_at_floor;
                        if (gn > s.max_face_corners_at_floor) {
                            s.max_face_corners_at_floor = gn;
                            s.worst_corners_at_floor_centroid = centroid;
                        }
                    }
                }
                if (corners_placed && gn > s.max_face_placed) {
                    s.max_face_placed = gn;
                    s.worst_placed_centroid = centroid;
                }
            }
        }
    }
    if (s.ring_exit) {
        // The ring measure and its refinement. A vertex over the bar is refinable while the
        // halving can still lower its own scalar -- the floor rule of refine_front_by_halving(),
        // nothing else: no chord target, no placement gate. One at the floor blocks the exit.
        const double l = std::max(m_params.l, 1e-300);
        const double s_floor =
            std::max(m_offset_params.min_sizing_scalar, m_offset_params.min_edge_length / l);
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (!front(vid)) continue;
            if (ring_bad[vid]) {
                ++s.n_rings_unmeasurable;
                continue;
            }
            if (ring_n[vid] == 0) continue; // no measured offset face: no ring to judge
            const double r = std::sqrt(ring_sum[vid] / double(ring_n[vid]));
            ++s.n_rings;
            s.sum_ring += r;
            if (r > s.max_ring) {
                s.max_ring = r;
                s.worst_ring_vid = vid;
            }
            if (!(r > s.bar)) continue;
            ++s.n_rings_over;
            const double have = m_vertex_attribute[vid].m_sizing_scalar;
            if (have > s_floor) {
                s.refinable_vertices.push_back(vid);
            } else {
                ++s.n_rings_at_floor;
                s.floor_scalar = s_floor;
                s.floor_from_min_edge_length =
                    m_offset_params.min_edge_length / l > m_offset_params.min_sizing_scalar;
                if (r > s.max_ring_at_floor) {
                    s.max_ring_at_floor = r;
                    s.worst_ring_at_floor_pos = m_vertex_attribute[vid].m_posf;
                }
            }
        }
    }
    return s;
}

std::string TopoOffsetTetMesh::EnergyCriterion::sizing_floor_fact() const
{
    if (ring_exit) {
        if (n_rings_at_floor == 0) return "";
        const char* origin =
            floor_from_min_edge_length ? "min_edge_length / l" : "min_sizing_scalar";
        return fmt::format(
            "{} front vertex(es) with the {} over the bar have their sizing scalar at the "
            "sizing floor {:.4g} (from {}), so they cannot be refined and the loop cannot "
            "converge on them: worst {:.4}x the bar at ({:.4}, {:.4}, {:.4})",
            n_rings_at_floor,
            ring_name(),
            floor_scalar,
            origin,
            max_ring_at_floor,
            worst_ring_at_floor_pos.x(),
            worst_ring_at_floor_pos.y(),
            worst_ring_at_floor_pos.z());
    }
    if (n_at_floor == 0) return "";
    const char* origin = floor_from_min_edge_length ? "min_edge_length / l" : "min_sizing_scalar";
    if (n_corners_at_floor > 0) {
        return fmt::format(
            "{} offset face(s) over the bar have every corner at the sizing floor {:.4g} (from "
            "{}), so they cannot be refined and the loop cannot converge on them: worst {:.4}x "
            "the bar at centroid ({:.4}, {:.4}, {:.4}). Of the {} face(s) over the bar with no "
            "chord target below the largest sizing scalar at their corners, the other {} have a "
            "longest edge at least twice that target length, which the split pass shortens",
            n_corners_at_floor,
            floor_scalar,
            origin,
            max_face_corners_at_floor,
            worst_corners_at_floor_centroid.x(),
            worst_corners_at_floor_centroid.y(),
            worst_corners_at_floor_centroid.z(),
            n_at_floor,
            n_at_floor - n_corners_at_floor);
    }
    return fmt::format(
        "{} offset face(s) over the bar have no chord target below the largest sizing scalar at "
        "their corners, and none has its corners at the sizing floor {:.4g} (from {}): each has "
        "a longest edge at least twice the largest target length at its corners, which the "
        "split pass shortens, so no refinement is needed; worst {:.4}x the bar at centroid "
        "({:.4}, {:.4}, {:.4}), corner scalar {:.4g}",
        n_at_floor,
        floor_scalar,
        origin,
        max_face_at_floor,
        worst_at_floor_centroid.x(),
        worst_at_floor_centroid.y(),
        worst_at_floor_centroid.z(),
        worst_at_floor_scalar);
}

double TopoOffsetTetMesh::front_gradient_linf()
{
    double worst = 0.;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (!m_vertex_extra[vid].m_is_on_offset || !m_vertex_attribute[vid].m_is_rounded) continue;
        // The objective's normal gradient, always: the vertex's convergence ratio is its relative
        // error, not a stationarity measure, so it would not be the "gradient reference" the log
        // calls this. As in 2D.
        worst = std::max(worst, front_vertex_normal_gradient(vid));
    }
    return worst;
}

double TopoOffsetTetMesh::front_vertex_conv_ratio(const size_t vid) const
{
    // THE measure at one point, against THE bar: the vertex's own relative error
    // |relative_residual(x)| over front_conv_frac(), i.e. its distance to the level set along the
    // field over front_conv (see face_offset_term()). This is the face term's order-0 stencil
    // evaluated at a single corner, which is what makes the vertex test and the face test one
    // test rather than two.
    const OffsetPotential3D& pot = potential_for(vid);
    const double level = pot.target_level();
    if (!(level > 0.)) return std::numeric_limits<double>::infinity();
    const double r = front_vertex_relative_residual(vid);
    if (!std::isfinite(r)) return std::numeric_limits<double>::infinity();
    const double bar = m_offset_params.offsets.size() > 1 ? front_conv_frac_of(place_piece(&vid, 1))
                                                          : m_offset_params.front_conv_frac();
    if (!(bar > 0.)) return std::numeric_limits<double>::infinity();
    return std::abs(r) / bar;
}

// ---------------------------------------------------------------------------------------------
// The front readings: a front face's band cell, and the field at a front vertex.
// ---------------------------------------------------------------------------------------------

int64_t TopoOffsetTetMesh::front_face_band_cell(const size_t a, const size_t b, const size_t c)
    const
{
    for (const size_t tid : get_one_ring_tids_for_vertex(a)) {
        if (!cell_is_offset_band(tid)) continue;
        const auto t = oriented_tet_vids(tid);
        if (std::find(t.begin(), t.end(), b) != t.end() &&
            std::find(t.begin(), t.end(), c) != t.end()) {
            return int64_t(tid);
        }
    }
    return -1;
}

double TopoOffsetTetMesh::front_vertex_relative_residual(const size_t vid) const
{
    return potential_for(vid).relative_residual(m_vertex_attribute[vid].m_posf);
}

double TopoOffsetTetMesh::front_vertex_residual_length(const size_t vid) const
{
    return potential_for(vid).residual_length(m_vertex_attribute[vid].m_posf);
}

Vector3d TopoOffsetTetMesh::front_vertex_field_gradient(const size_t vid) const
{
    return potential_for(vid).gradient(m_vertex_attribute[vid].m_posf);
}

int TopoOffsetTetMesh::nearest_piece(const Vector3d& p) const
{
    // See the declaration.
    int best = -1;
    double best_d = std::numeric_limits<double>::infinity();
    for (size_t r = 0; r < m_region_envelopes.size(); ++r) {
        const double d = m_region_envelopes[r]->squared_distance(p);
        if (d < best_d) {
            best_d = d;
            best = int(r);
        }
    }
    return best;
}

int TopoOffsetTetMesh::cell_piece(const size_t* vids, const CellTag* tag) const
{
    // See the declaration.
    Vector3d c = Vector3d::Zero();
    for (int i = 0; i < 4; ++i) c += m_vertex_attribute[vids[i]].m_posf;
    c /= 4.;
    // The entry the cell's tag set names, where exactly one entry writes it: `tag`, else the band
    // cell with these corners' own.
    if (!tag && !m_band_tags_entry.empty()) {
        for (const size_t t : get_one_ring_tids_for_vertex(vids[0])) {
            if (!cell_is_offset_band(t)) continue;
            const std::array<size_t, 4> tv = oriented_tet_vids(t);
            bool same = true;
            for (int i = 1; i < 4; ++i)
                same = same && std::find(tv.begin(), tv.end(), vids[i]) != tv.end();
            if (same) {
                tag = &m_tet_attribute[t].tag;
                break;
            }
        }
    }
    int own = -1;
    if (tag) {
        if (const auto it = m_band_tags_entry.find(without_overlays(*tag));
            it != m_band_tags_entry.end())
            own = int(it->second);
    }
    // Else the entry whose level set holds the centroid most deeply: (d_k - delta_k) / delta_k least,
    // d_k its one-sided distance (side_distance()), delta_k its target (its stage's, as
    // region_delta()). Only the entries whose side holds the centroid compete: an In entry's side
    // is its selection, +infinity outside, and the In selections are disjoint, so where no entry
    // of another kind competes the one In selection holding the centroid decides, no distance
    // read.
    using Direction = Parameters::Offset::Direction;
    bool all_in = true;
    for (size_t k = 0; k < m_offset_params.offsets.size(); ++k)
        all_in = all_in && m_offset_params.direction(k) == Direction::In;
    std::vector<size_t> competing;
    for (size_t k = 0; own < 0 && k < m_offset_params.offsets.size(); ++k) {
        if (m_offset_params.direction(k) == Direction::In && !inside_selection(k, c)) continue;
        competing.push_back(k);
        if (all_in) break; // the In selections are disjoint
    }
    if (competing.size() == 1) own = int(competing.front());
    if (competing.size() > 1) {
        double own_s = std::numeric_limits<double>::infinity();
        for (const size_t k : competing) {
            const double d = side_distance(k, c);
            if (!(d < std::numeric_limits<double>::infinity())) continue;
            const double delta = m_offset_levels.empty()
                                     ? m_offset_params.offsets[k].target_distance
                                     : m_offset_levels[k];
            const double s = (d - delta) / delta;
            if (s < own_s) {
                own_s = s;
                own = int(k);
            }
        }
    }
    // its nearest piece; an entry of one piece reads no distance
    if (std::count(m_region_offset.begin(), m_region_offset.end(), own) == 1)
        return int(
            std::find(m_region_offset.begin(), m_region_offset.end(), own) -
            m_region_offset.begin());
    int best = -1;
    double best_d = std::numeric_limits<double>::infinity();
    for (size_t r = 0; r < m_region_envelopes.size() && r < m_region_offset.size(); ++r) {
        if (m_region_offset[r] != own) continue;
        const double d = m_region_envelopes[r]->squared_distance(c);
        if (d < best_d) {
            best_d = d;
            best = int(r);
        }
    }
    return best >= 0 ? best : nearest_piece(c);
}

int TopoOffsetTetMesh::place_piece(const size_t* vids, const size_t n, const CellTag* tag) const
{
    // See the declaration.
    if (m_offset_params.offsets.size() <= 1 || m_region_potentials.empty()) return -1;
    if (m_region_potentials.size() == 1) return 0;
    if (n == 4) return cell_piece(vids, tag);
    int best = -1;
    double best_delta = std::numeric_limits<double>::infinity();
    const auto consider = [&](const int r) {
        if (r >= 0 && region_delta(r) < best_delta) {
            best_delta = region_delta(r);
            best = r;
        }
    };
    // The place's vertices of one piece decide; only if it has none, a vertex on cells of two
    // pieces offers theirs: at a vertex two In entries share, a place of one entry's band is
    // that entry's, not the other's of smaller distance.
    for (size_t i = 0; i < n; ++i) consider(vertex_region(vids[i]));
    if (best >= 0) return best;
    for (size_t i = 0; i < n; ++i) {
        if (vertex_region(vids[i]) != -2) continue;
        for (const size_t t : get_one_ring_tids_for_vertex(vids[i]))
            consider(t < m_cell_region.size() ? m_cell_region[t] : -1);
    }
    if (best >= 0) return best;
    return nearest_piece(m_vertex_attribute[vids[0]].m_posf);
}

void TopoOffsetTetMesh::assign_band_regions(const bool log)
{
    // See m_region_potentials. A flood fill over the band cells, seeded from every band cell
    // with an input-complex vertex, whose piece is read off the per-piece envelopes (the nearest
    // piece to a vertex ON the complex is its own, at distance 0) -- among the pieces of the
    // cell's entry (band_cell_entry()): at a vertex two In entries share, both entries' pieces
    // are at distance 0. The fill does not cross a face on the complex (three complex vertices):
    // the bands of two In entries that touch meet there, and a band on both sides of one
    // complex is seeded on both. As in 2D, a cell reached from two regions and a vertex on cells
    // of two regions read -2 and fall back to the union field.
    m_cell_region.assign(tet_capacity(), -1);
    m_vertex_region.assign(vert_capacity(), -1);
    if (m_n_regions <= 1 || m_region_potentials.empty() || m_region_envelopes.empty()) return;
    // The piece of entry k nearest to p; any piece's with one entry or no entry per piece.
    const auto region_at = [&](const Vector3d& p, const size_t k) {
        if (m_region_offset.size() != m_region_envelopes.size()) return nearest_piece(p);
        int best = -1;
        double best_d = std::numeric_limits<double>::infinity();
        for (size_t r = 0; r < m_region_envelopes.size(); ++r) {
            if (size_t(m_region_offset[r]) != k) continue;
            const double d = m_region_envelopes[r]->squared_distance(p);
            if (d < best_d) {
                best_d = d;
                best = int(r);
            }
        }
        return best >= 0 ? best : nearest_piece(p);
    };
    std::vector<size_t> queue;
    std::map<std::pair<size_t, size_t>, int> piece_of_vertex; // (vertex, entry) -> piece
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!cell_is_offset_band(tid)) continue;
        const size_t k = band_cell_entry(tid);
        for (const size_t v : oriented_tet_vids(tid)) {
            if (m_vertex_extra[v].label != 1) continue;
            const auto [it, added] = piece_of_vertex.try_emplace({v, k}, -1);
            if (added) it->second = region_at(m_vertex_attribute[v].m_posf, k);
            const int r = it->second;
            if (r < 0) continue;
            if (m_cell_region[tid] == -1) {
                m_cell_region[tid] = r;
                queue.push_back(tid);
            } else if (m_cell_region[tid] >= 0 && m_cell_region[tid] != r) {
                m_cell_region[tid] = -2;
            }
        }
    }
    while (!queue.empty()) {
        const size_t t = queue.back();
        queue.pop_back();
        const int r = m_cell_region[t];
        if (r < 0) continue;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
            if (!opp) continue;
            const size_t g = opp->tid(*this);
            if (!cell_is_offset_band(g)) continue;
            bool on_complex = true;
            for (const size_t v : get_face_vids(f)) on_complex &= m_vertex_extra[v].label == 1;
            if (on_complex) continue;
            if (m_cell_region[g] == -1) {
                m_cell_region[g] = r;
                queue.push_back(g);
            } else if (m_cell_region[g] >= 0 && m_cell_region[g] != r) {
                m_cell_region[g] = -2;
            }
        }
    }
    std::vector<size_t> n_cells(size_t(m_n_regions), 0);
    size_t n_mixed_cells = 0, n_unreached = 0, n_mixed_verts = 0;
    for (size_t t = 0; t < m_cell_region.size(); ++t) {
        if (!tuple_from_tet(t).is_valid(*this) || !cell_is_offset_band(t)) continue;
        const int r = m_cell_region[t];
        if (r == -2) {
            ++n_mixed_cells;
            continue;
        }
        if (r < 0) {
            ++n_unreached;
            continue;
        }
        ++n_cells[size_t(r)];
        for (const size_t v : oriented_tet_vids(t)) {
            if (m_vertex_region[v] == -1) {
                m_vertex_region[v] = r;
            } else if (m_vertex_region[v] >= 0 && m_vertex_region[v] != r) {
                m_vertex_region[v] = -2;
                ++n_mixed_verts;
            }
        }
    }
    if (!log) return;
    std::string per;
    for (size_t r = 0; r < n_cells.size(); ++r)
        per += fmt::format("{}{}", r ? " / " : "", n_cells[r]);
    if (n_mixed_cells > 0 || n_unreached > 0 || n_mixed_verts > 0) {
        logger().warn(
            "\t[regions] band cells per region {} | {} cells reached from TWO regions, {} reached "
            "from none, {} vertices on cells of two regions -- all fall back to the union field",
            per,
            n_mixed_cells,
            n_unreached,
            n_mixed_verts);
    } else {
        logger().info("\t[regions] band cells per region {}", per);
    }
}

void TopoOffsetTetMesh::log_front_profile(const size_t vid)
{
    if (vid == static_cast<size_t>(-1) || vid >= m_vertex_attribute.size() || !m_offset_potential)
        return;
    const int region = vertex_region(vid);
    const std::shared_ptr<const OffsetPotential3D> pot = potential_ptr_for(vid);
    const Vector3d x0 = m_vertex_attribute[vid].m_posf;
    Vector3d g = pot->gradient(x0);
    if (!(g.norm() > 0.) || !g.allFinite()) return;
    const Vector3d n = g / g.norm();
    auto band = front_energy(vid);
    const double delta = vertex_delta(vid);
    logger().info(
        "[front profile] worst vertex {} at ({:.5}, {:.5}, {:.5}), region {}, along the field "
        "direction n = ({:.4}, {:.4}, {:.4}); columns: s/delta | band term of the vertex's band "
        "cells (front_energy(), no AMIPS)",
        vid,
        x0.x(),
        x0.y(),
        x0.z(),
        region,
        n.x(),
        n.y(),
        n.z());
    for (int k = -10; k <= 10; ++k) {
        const double sd = 0.05 * k;
        const Vector3d x = x0 + sd * delta * n;
        Eigen::VectorXd xv(3);
        xv << x.x(), x.y(), x.z();
        logger().info("[front profile] {:+.2f} | {:.6g}", sd, band->value(xv));
    }
}

double TopoOffsetTetMesh::front_chord_target(
    const size_t va,
    const size_t vb,
    const double len,
    const double sag,
    const double bar) const
{
    // 3/4 L (bar / sag)^(1/p), capped at L/2, with the exponent p measured from how the level
    // set turns across the chord: 2 on a smooth level set, 1 where the chord straddles a kink.
    // See the 2D twin for the derivation. The sag fraction a halving leaves is ratio = 2^-p, so
    // p = -log2(ratio): 1/4 -> 2, 1/2 -> 1. (The 2D twin writes -1 / log2(ratio), which maps
    // 1/4 to 0.5 and 1/2 to 1 and so over-refines every smooth chord by (sag / bar)^(1..2)
    // instead of the square root -- affordable on a curve, cubic on a surface. Not mirrored.)
    double p = 2.;
    const OffsetPotential3D& pot = potential_for_edge(va, vb);
    const Vector3d pa = m_vertex_attribute[va].m_posf, pb = m_vertex_attribute[vb].m_posf;
    const Vector3d ga = pot.gradient(pa), gb = pot.gradient(pb), gm = pot.gradient(0.5 * (pa + pb));
    const double na = ga.norm(), nb = gb.norm(), nm = gm.norm();
    if (std::isfinite(na) && na > 0. && std::isfinite(nb) && nb > 0. && std::isfinite(nm) &&
        nm > 0.) {
        const Vector3d ua = ga / na, ub = gb / nb, um = gm / nm;
        const auto turn = [](const Vector3d& u, const Vector3d& v) {
            return std::atan2(u.cross(v).norm(), u.dot(v));
        };
        const double phi = turn(ua, ub);
        if (phi > 0.) {
            const double ratio =
                std::clamp(0.5 * std::max(turn(ua, um), turn(um, ub)) / phi, 0.25, 0.5);
            p = -std::log2(ratio);
        }
    }
    return std::min(0.75 * len * std::pow(bar / sag, 1. / p), 0.5 * len);
}

size_t TopoOffsetTetMesh::refine_front_by_halving(
    const std::vector<EnergyCriterion::Refinable>& faces)
{
    // The corners, face by face in the order given; the vertex form halves each once.
    std::vector<size_t> corners;
    corners.reserve(3 * faces.size());
    for (const EnergyCriterion::Refinable& r : faces) {
        for (const size_t v : {r.a, r.b, r.c}) corners.push_back(v);
    }
    return refine_front_by_halving(corners);
}

size_t TopoOffsetTetMesh::refine_front_by_halving(const std::vector<size_t>& vertices)
{
    const double l = std::max(m_params.l, 1e-300);
    const double s_floor =
        std::max(m_offset_params.min_sizing_scalar, m_offset_params.min_edge_length / l);
    // Each vertex is halved once per call: the first entry that names it does the halving and
    // marks it, so a vertex shared by several refinable faces is not halved several times.
    std::vector<size_t> changed;
    std::vector<char> done(vert_capacity(), 0);
    for (const size_t v : vertices) {
        if (done[v]) continue;
        done[v] = 1;
        double& sc = m_vertex_attribute[v].m_sizing_scalar;
        const double sn = std::max(0.5 * sc, s_floor);
        if (sn < sc) {
            sc = sn;
            changed.push_back(v);
        }
    }
    grade_sizing(m_offset_params.sizing_gradation, changed);
    return changed.size();
}

bool TopoOffsetTetMesh::settle_refinement_turn(
    const int turn,
    double& e_prev,
    const bool refine_now)
{
    const double delta = m_offset_params.target_distance;
    const double eps = m_offset_params.front_conv;
    // no AMIPS: see offset_energy(). EXPERIMENTAL_band_volume_rule "surface": O*, the max over
    // every front face's stencil points of (d - delta)^2 (HackMD "settlement option 2").
    const double e_now = settle_metric();
    // e_prev NaN: no turn behind the test, the exit test at the loop's entry -- a turn of length
    // zero, dE = 0, settled under every settle test below (dE < b; O* < front_conv^2, or
    // 0 <= settle_stall_eps (O* - front_conv^2); 0 < front_conv^2 A).
    const double de = std::isnan(e_prev) ? 0. : e_prev - e_now;
    e_prev = e_now;
    const std::vector<std::array<size_t, 3>> faces = offset_surface_faces();
    double area = 0.;
    for (const auto& f : faces) {
        const Vector3d& pa = m_vertex_attribute[f[0]].m_posf;
        area += 0.5 * (m_vertex_attribute[f[1]].m_posf - pa)
                          .cross(m_vertex_attribute[f[2]].m_posf - pa)
                          .norm();
    }
    // The bar energy: the offset term's excess for a front of area A lying eps beyond the level
    // set, per unit area int_0^eps s / delta ds = eps^2 / (2 delta). A turn whose E fell by less
    // has settled: the front no longer moves by a bar.
    const double bar_energy = eps * eps * area / (2. * delta);
    // EXPERIMENTAL_band_volume_rule "surface" (Spencer 2026-10-27, HackMD "settlement option 2":
    // "exactly the same as tetwild, except ... max offset error across points instead of max
    // amips across tets"): TetWild's stall test, TetOptimizerMesh::optimization_stalled()
    // (prev - cur) <= stall_eps (cur - target), on O* = the max over the stencil points of
    // (d - delta)^2 with target front_conv^2. And O* < front_conv^2 -- every stencil point within
    // the tolerance -- settles outright (his answer): there the stall test would settle only a
    // rise, and a front that keeps improving inside the tolerance could never exit. A rise settles.
    const double o_bound = eps * eps;
    // EXPERIMENTAL_settle_test "bar" (Spencer 2026-10-27: the volume rules' test "but with our
    // surface integral"): the same bar, on O_g = int (d - delta)^2 dS -- a front lying eps off
    // everywhere has O_g = eps^2 A, so a turn whose O_g fell by less has settled.
    const bool surface_bar = surface_energy() && m_offset_params.settle_test == "bar";
    const double surface_bar_energy = o_bound * area;
    const bool settled =
        surface_bar ? de < surface_bar_energy
        : surface_energy()
            ? (e_now < o_bound || de <= m_offset_params.settle_stall_eps * (e_now - o_bound))
            : de < bar_energy;
    m_turn_settled = settled; // check_level_set_reachable()
    // The floor of refine_front_by_halving().
    const double l = std::max(m_params.l, 1e-300);
    const double s_floor =
        std::max(m_offset_params.min_sizing_scalar, m_offset_params.min_edge_length / l);
    size_t n_marked = 0, n_floor = 0, n_halved = 0, n_over_max = 0, n_over_rms = 0;
    size_t n_over_vertex = 0, n_front_vertices = 0, n_gap_cells = 0, n_gap_over = 0;
    double max_inside = -std::numeric_limits<double>::infinity(), max_outside = max_inside;
    double max_rms = 0., max_vertex = 0., max_gap = 0.;
    const bool rms_mode = m_offset_params.settle_mark == "rms";
    const bool edge_mode = m_offset_params.settle_mark == "vertex_edge";
    const bool split_mode = m_offset_params.settle_mark == "vertex_split";
    const bool vertex_mode = m_offset_params.settle_mark == "vertex" || edge_mode || split_mode;
    const bool stencil_mode = m_offset_params.settle_mark == "stencil";
    size_t n_over_stencil = 0;
    double max_stencil = 0.;
    size_t n_front_edges = 0, n_edge_over = 0, n_edge_floor = 0;
    size_t n_off_faces = 0, n_off_centroid = 0;
    double max_edge = 0., max_face = 0.;
    size_t n_turned = 0, n_turned_floor = 0;
    std::vector<std::array<size_t, 2>> to_split;
    if (settled) {
        // Per front face f, how far a point of f lies from the level set: inside_f = delta - min
        // over f of d, exact (min over P of the triangle-triangle distance); outside_f = max over f
        // of d, minus delta, exact up to rounding (ExactBandIntegral::max_distance(): f cut by the
        // input's nearest-feature regions, the max at a piece's vertex; an upper bound only on
        // pieces with curved region boundaries, rule (a)). A face with either over eps has its
        // corners halved. The former outside_f, min over P of the max of d_P at f's corners (one
        // triangle's convex d_P), overshoots by about s^2 / (2 delta) where f straddles a coplanar
        // input edge by s: MEASURED, cube outward, turn 28, all 8 faces it marked were 1.06-1.26
        // bars over by it and -0.016..+0.020 bars by the exact max; they alone blocked the exit.
        // settle_mark "rms" and "vertex" only log outside_f and keep the former bound (the exact
        // structure exists for them only under band_volume_rule "exact").
        // Several entries of offsets: each test at its place's own target distance and bar
        // (place_delta(), front_conv_of()), its bars its own piece's; one entry: the run's.
        std::vector<size_t> corners;
        for (const auto& f : faces) {
            const int piece_f = place_piece(f.data(), 3);
            const double delta_f = region_delta(piece_f);
            const double eps_f = front_conv_of(piece_f);
            const Envelope& env_f = *envelope_for(piece_f);
            const std::array<Vector3d, 3> p = {
                {m_vertex_attribute[f[0]].m_posf,
                 m_vertex_attribute[f[1]].m_posf,
                 m_vertex_attribute[f[2]].m_posf}};
            const double inside =
                delta_f - min_triangle_distance(env_f, m_input_complex_pad, p[0], p[1], p[2]);
            const double outside =
                (m_band_exact && !rms_mode && !vertex_mode && !stencil_mode
                     ? band_exact_for(piece_f)->max_distance(p)
                     : min_max_corner_distance(env_f, m_input_complex_pad, p.data(), 3)) -
                delta_f;
            max_inside = std::max(max_inside, inside / eps_f);
            max_outside = std::max(max_outside, outside / eps_f);
            const bool over_max = std::max(inside, outside) > eps_f;
            // EXPERIMENTAL_settle_mark "rms": the mean over f of (d - delta)^2 cos(theta) by the
            // 3-edge-midpoint rule, theta between f's normal out of the band and grad d (signed),
            // against front_conv^2 -- X_f against the bar energy of area(f), the area cancelling.
            // The normal is oriented by the band cell carrying f (its fourth corner is in the
            // band).
            Vector3d n = (p[1] - p[0]).cross(p[2] - p[0]);
            const int64_t bc = front_face_band_cell(f[0], f[1], f[2]);
            if (bc >= 0) {
                for (const size_t v : oriented_tet_vids(size_t(bc))) {
                    if (v == f[0] || v == f[1] || v == f[2]) continue;
                    if (n.dot(p[0] - m_vertex_attribute[v].m_posf) < 0.) n = -n;
                }
            }
            const double q = face_mean_sq_cos(
                env_f,
                m_input_complex_pad,
                p[0],
                p[1],
                p[2],
                n.normalized(),
                delta_f);
            const bool over_rms = bc >= 0 && q > eps_f * eps_f;
            max_rms = std::max(max_rms, std::sqrt(std::max(q, 0.)) / eps_f);
            n_over_max += over_max;
            n_over_rms += over_rms;
            // EXPERIMENTAL_settle_mark "stencil": a point of f's stencil (face_stencil()) at or
            // beyond front_conv, (d - delta)^2 >= front_conv^2, or unmeasurable -- f's share of
            // O*, so no face is marked exactly when O* < front_conv^2.
            bool over_stencil = false;
            if (stencil_mode) {
                const double m = face_stencil_max_sq(f);
                max_stencil = std::max(max_stencil, std::sqrt(m) / eps);
                over_stencil = !(m < eps * eps);
                n_over_stencil += over_stencil;
            }
            if (vertex_mode || !(stencil_mode ? over_stencil : rms_mode ? over_rms : over_max)) {
                continue;
            }
            ++n_marked;
            bool at_floor = true;
            for (const size_t v : f) {
                corners.push_back(v);
                at_floor = at_floor && m_vertex_attribute[v].m_sizing_scalar <= s_floor;
            }
            if (at_floor) ++n_floor;
        }
        // EXPERIMENTAL_settle_mark "vertex": a front vertex whose own distance from the level set,
        // |d(v) - delta|, exceeds front_conv (d over all input triangles, exact at the vertex). It
        // says nothing about the points of a face between its corners.
        std::vector<size_t> front_vids;
        for (const auto& f : faces) front_vids.insert(front_vids.end(), f.begin(), f.end());
        wmtk::vector_unique(front_vids);
        n_front_vertices = front_vids.size();
        const auto level_set_error = [&](const Vector3d& x, const int piece) {
            const Envelope& env = *envelope_for(piece);
            return std::abs(
                env.primitive_distance(nearest_primitive(env, m_input_complex_pad, x), x) -
                region_delta(piece));
        };
        std::vector<char> vertex_over(edge_mode || split_mode ? vert_capacity() : 0, 0);
        for (const size_t v : front_vids) {
            const int piece_v = place_piece(&v, 1);
            const double eps_v = front_conv_of(piece_v);
            const double err = level_set_error(m_vertex_attribute[v].m_posf, piece_v);
            max_vertex = std::max(max_vertex, err / eps_v);
            if (!(err > eps_v)) continue;
            ++n_over_vertex;
            if (!vertex_mode) continue;
            ++n_marked;
            corners.push_back(v);
            if (edge_mode || split_mode) vertex_over[v] = 1;
            if (m_vertex_attribute[v].m_sizing_scalar <= s_floor) ++n_floor;
        }
        // EXPERIMENTAL_settle_mark "vertex_edge": "vertex", and also both ends of a front edge
        // whose two ends are within front_conv of the level set and whose midpoint is not. Such an
        // edge spans a stretch of the level set its corners do not see, which the vertex test
        // passes for good. These marks refine only: they do not count as marked and do not hold
        // the exit, which stays the vertex test. MEASURED (t100033 inward at 0.5 delta_1, 10%):
        // at 1 thread resolved at turn 8 where "vertex" was held by a real fold to the 30-turn cap;
        // at 8 threads resolved at turn 8 in 70 s with 1934 front vertices, against turn 19, 168 s
        // and 1425 front vertices under "vertex_split" (one run each).
        if (edge_mode) {
            std::vector<std::array<size_t, 2>> edges;
            edges.reserve(3 * faces.size());
            for (const auto& f : faces) {
                for (int j = 0; j < 3; ++j) {
                    const size_t a = f[size_t(j)], b = f[size_t((j + 1) % 3)];
                    edges.push_back({{std::min(a, b), std::max(a, b)}});
                }
            }
            wmtk::vector_unique(edges);
            n_front_edges = edges.size();
            for (const auto& e : edges) {
                if (vertex_over[e[0]] || vertex_over[e[1]]) continue;
                const int piece_e = place_piece(e.data(), 2);
                const double eps_e = front_conv_of(piece_e);
                const double err = level_set_error(
                    0.5 * (m_vertex_attribute[e[0]].m_posf + m_vertex_attribute[e[1]].m_posf),
                    piece_e);
                max_edge = std::max(max_edge, err / eps_e);
                if (!(err > eps_e)) continue;
                ++n_edge_over;
                bool at_floor = true;
                for (const size_t v : e) {
                    corners.push_back(v);
                    at_floor = at_floor && m_vertex_attribute[v].m_sizing_scalar <= s_floor;
                }
                if (at_floor) ++n_edge_floor;
            }
        }
        // EXPERIMENTAL_settle_mark "vertex_split": "vertex", and also a front face whose three
        // corners are within front_conv of the level set but one of its three edge midpoints or its
        // centroid is not has the edge with the midpoint farthest from the level set split (listed
        // here; front_pocket_split() splits them before the next turn's first smoothing pass, see
        // there). Such a face spans a stretch of the level set its corners do not see,
        // which the vertex test passes for good. The split is the remedy, not a sizing halving:
        // MEASURED (t100033 inward at 0.5 delta_1, 10%, 1 thread): halving the ends of such edges
        // resolved it at turn 8 where "vertex" was held by a real fold to the 30-turn cap, with
        // 1979 front vertices at turn 8 against 549, the halving spreading through the gradation.
        // Not gated by its energy gain: MEASURED offline on that run's final mesh, a split of any
        // of its 40 such edges, the new vertex placed anywhere that keeps the cells valid, lowers
        // the offset energy by at most 0.61 of the settle bar of the edge's two front faces, the
        // real fold's edge by 0.27 (its cells invert 0.9 front_conv out). In the 5% run that
        // resolved, the fold went at the collapse the turn after the split.
        if (split_mode) {
            std::map<std::array<size_t, 2>, double> mid_err;
            for (const auto& f : faces) {
                if (vertex_over[f[0]] || vertex_over[f[1]] || vertex_over[f[2]]) continue;
                const int piece_f = place_piece(f.data(), 3);
                const double eps_f = front_conv_of(piece_f);
                std::array<size_t, 2> worst{{0, 0}};
                double worst_err = -1.;
                for (int j = 0; j < 3; ++j) {
                    const size_t a = f[size_t(j)], b = f[size_t((j + 1) % 3)];
                    const std::array<size_t, 2> e{{std::min(a, b), std::max(a, b)}};
                    auto it = mid_err.find(e);
                    if (it == mid_err.end()) {
                        it = mid_err
                                 .emplace(
                                     e,
                                     level_set_error(
                                         0.5 * (m_vertex_attribute[a].m_posf +
                                                m_vertex_attribute[b].m_posf),
                                         piece_f))
                                 .first;
                    }
                    if (it->second > worst_err) {
                        worst_err = it->second;
                        worst = e;
                    }
                }
                const double c_err = level_set_error(
                    (m_vertex_attribute[f[0]].m_posf + m_vertex_attribute[f[1]].m_posf +
                     m_vertex_attribute[f[2]].m_posf) /
                        3.,
                    piece_f);
                const double face_err = std::max(worst_err, c_err);
                max_face = std::max(max_face, face_err / eps_f);
                if (!(face_err > eps_f)) continue;
                ++n_off_faces;
                if (!(worst_err > eps_f)) ++n_off_centroid;
                to_split.push_back(worst);
            }
            wmtk::vector_unique(to_split);
        }
        // EXPERIMENTAL_gap_refinement: a band cell with a front corner whose corner bound may lie
        // more than a bar above its true integral: md - d(centroid) > front_conv, md the corner
        // mean of the bounding triangle's distance. Where d is convex on the cell the true mean of
        // d is at least d(centroid) (Jensen), so Vol (md - d(c)) / delta bounds the gap. The gap
        // depends on the corners' positions, and the smoother descends it with the energy: on the
        // cylinder outward (2026-10-09) every fold formed by a move that lowered the bound while
        // the true integral plus AMIPS rose.
        if (m_offset_params.gap_refinement) {
            std::vector<size_t> cells;
            for (const size_t v : front_vids) {
                for (const size_t t : get_one_ring_tids_for_vertex(v)) {
                    if (cell_is_offset_band(t)) cells.push_back(t);
                }
            }
            wmtk::vector_unique(cells);
            n_gap_cells = cells.size();
            for (const size_t t : cells) {
                const auto vs = oriented_tet_vids(t);
                std::array<Vector3d, 4> p;
                for (int j = 0; j < 4; ++j) p[size_t(j)] = m_vertex_attribute[vs[size_t(j)]].m_posf;
                int64_t best = -1;
                const int piece_t = place_piece(vs.data(), 4);
                const Envelope& env = *envelope_for(piece_t);
                const double md = min_mean_distance(env, m_input_complex_pad, p.data(), 4, best);
                const Vector3d ctr = 0.25 * (p[0] + p[1] + p[2] + p[3]);
                const double dc =
                    env.primitive_distance(nearest_primitive(env, m_input_complex_pad, ctr), ctr);
                const double eps_t = front_conv_of(piece_t);
                max_gap = std::max(max_gap, (md - dc) / eps_t);
                if (!(md - dc > eps_t)) continue;
                ++n_gap_over;
                bool at_floor = true;
                for (const size_t v : vs) {
                    corners.push_back(v);
                    at_floor = at_floor && m_vertex_attribute[v].m_sizing_scalar <= s_floor;
                }
                if (at_floor) ++n_floor;
            }
        }
        // The turned mark (2026-12-02), on a turn whose exit test passes (settled, nothing marked,
        // no gap over): the corners of every offset face turned from the field, fold_test()'s
        // face half (fold_face_turned()), over the faces count_folds() reads (live, not on the
        // domain boundary). Such a turn goes on only when EXPERIMENTAL_exit_no_folds holds it for
        // a fold, and every fold has a turned face, so the loop acts on a fold instead of waiting
        // on it; the distance tests cannot see one whose points all lie within the bar (a face
        // narrower than about 2 front_conv / sin(foldover_angle) can turn freely inside it).
        // Refines only: it neither counts as marked nor holds the exit. MEASURED (p70565 piece13
        // inward at 0.5 delta_1, 10%, 8 threads, sizing_collapse_min off, 18772b8a57): without it
        // one fold held the exit from turn 8 to the 30-turn cap with 0 marked every turn; its
        // turned face was a sliver 2.5 front_conv wide across a crease of the level set, 57
        // degrees from the field. Why only then: on every settled turn (05d81924de, the same
        // case, 10 runs per build, none held by a fold) it refined 10-70 transient turned faces a
        // turn, for 8-15% more tets, and several-offsets-growth took 713 s against 153 s.
        if (n_marked == 0 && n_gap_over == 0) {
            for (const Tuple& t : get_faces()) {
                if (!face_is_offset_surface_live(t) || !t.switch_tetrahedron(*this)) continue;
                const std::array<size_t, 3> f = get_face_vids(t);
                if (!fold_face_turned(
                        front_face_field_angle(f[0], f[1], f[2]),
                        m_offset_params.foldover_angle)) {
                    continue;
                }
                ++n_turned;
                bool at_floor = true;
                for (const size_t v : f) {
                    corners.push_back(v);
                    at_floor = at_floor && m_vertex_attribute[v].m_sizing_scalar <= s_floor;
                }
                if (at_floor) ++n_turned_floor;
            }
        }
        if (refine_now && !corners.empty()) n_halved = refine_front_by_halving(corners);
        if (refine_now) m_settle_split_edges = to_split;
    }
    // A marked face with every corner at the floor is one nothing will refine: it blocks the exit
    // for good, hence the warning, every turn such faces exist.
    logger().log(
        n_floor > 0 ? spdlog::level::warn : spdlog::level::info,
        "\t[settle] turn {}: {} {:.10g}, its fall {:.4g}, {} (front "
        "area {:.6g}), "
        "settled {}{}",
        turn,
        surface_bar        ? "surface integral of (d - delta)^2 O_g"
        : surface_energy() ? "max stencil-point (d - delta)^2 O*"
                           : "offset energy",
        e_now,
        de,
        surface_bar ? fmt::format(
                          "bar front_conv^2 x front area {:.4g} (EXPERIMENTAL_settle_test \"bar\")",
                          surface_bar_energy)
        : surface_energy()
            ? fmt::format(
                  "{:.4g} bars at worst; bound front_conv^2 {:.4g}, stall bar {:.4g} "
                  "(settle_stall_eps {} x (O* - front_conv^2)){}",
                  std::sqrt(std::max(e_now, 0.)) / eps,
                  o_bound,
                  m_offset_params.settle_stall_eps * (e_now - o_bound),
                  m_offset_params.settle_stall_eps,
                  e_now < o_bound ? ", every stencil point within the tolerance" : "")
            : fmt::format("bar energy b {:.4g}", bar_energy),
        area,
        settled ? "yes" : "no",
        settled ? fmt::format(
                      " | marked {} {} of {} by the {} test (max test: {} faces over, max "
                      "inside {:.4} bars, max outside {:.4} bars; rms test: {} faces over, max "
                      "{:.4} bars; vertex test: {} vertices over, max {:.4} bars{}{}), {}, {} "
                      "marked {} at the sizing floor {:.4g}{}",
                      n_marked,
                      vertex_mode ? "vertices" : "faces",
                      vertex_mode ? fmt::format("{} front vertices", n_front_vertices)
                                  : fmt::format("{}", faces.size()),
                      m_offset_params.settle_mark,
                      n_over_max,
                      max_inside,
                      max_outside,
                      n_over_rms,
                      max_rms,
                      n_over_vertex,
                      max_vertex,
                      m_offset_params.gap_refinement
                          ? fmt::format(
                                "; gap test: {} of {} band cells at the front over, max {:.4} bars "
                                "(refined)",
                                n_gap_over,
                                n_gap_cells,
                                max_gap)
                          : std::string(),
                      stencil_mode ? fmt::format(
                                         "; stencil test: {} faces over, max {:.4} bars",
                                         n_over_stencil,
                                         max_stencil)
                                   : std::string(),
                      refine_now  ? fmt::format("halved {} vertices", n_halved)
                      : turn == 0 ? std::string("no halving (the exit test at entry)")
                                  : std::string("no halving (this loop does not refine)"),
                      n_floor,
                      vertex_mode ? "vertices" : "faces with every corner",
                      s_floor,
                      n_floor > 0 ? " (they cannot be refined and block the exit)" : "")
                : std::string(" -- no face test, no refinement, no exit: the front still moves"));
    if (edge_mode && settled) {
        logger().info(
            "\t[settle edge] turn {}: {} of {} front edges with both ends within front_conv and "
            "the midpoint over (max {:.4} bars), their ends refined, {} with both ends at the "
            "sizing floor; they do not hold the exit",
            turn,
            n_edge_over,
            n_front_edges,
            max_edge,
            n_edge_floor);
    }
    if (settled && n_marked == 0 && n_gap_over == 0) {
        logger().info(
            "\t[settle turned] turn {}: the exit test passes; {} offset faces turned from the field "
            "(more than foldover_angle {} degrees from it at the centroid, or not measurable), "
            "their corners refined, {} with every corner at the sizing floor; they do not hold the "
            "exit, and the refinement acts only if a fold holds it",
            turn,
            n_turned,
            m_offset_params.foldover_angle,
            n_turned_floor);
    }
    // The listed edges do not hold the exit, which stays the vertex test: they are split only if
    // the run goes on (the next turn), and a run that exits leaves them unsplit.
    if (split_mode && settled) {
        logger().info(
            "\t[settle split] turn {}: {} front faces with every corner within front_conv and an "
            "edge midpoint or the centroid over (max {:.4} bars), {} of them by the centroid "
            "alone | {} edges to split (the midpoint farthest from the level set per face) before "
            "the next turn's first smoothing pass; they do not hold the exit",
            turn,
            n_off_faces,
            max_face,
            n_off_centroid,
            to_split.size());
    }
    return settled && n_marked == 0 && n_gap_over == 0;
}

void TopoOffsetTetMesh::grade_sizing(double grade, const std::vector<size_t>& seeds)
{
    if (seeds.empty()) return;
    if (m_offset_params.sizing_gradation_mode == "distance") {
        grade_sizing_by_distance(seeds);
    } else {
        gradation_smooth_sizing(grade, seeds);
    }
}

size_t TopoOffsetTetMesh::grade_sizing_by_distance(const std::vector<size_t>& seeds)
{
    // Ported statement for statement from tetwild::TetWild::adjust_sizing_field (the attic/
    // directory, since deleted; read attic/app/tetwild/TetWild.cpp at 2371c13fe8): the same R,
    // the same ramp, the same breadth-first walk that stops at R, the same floor. Two parts of
    // that function are NOT ported on purpose:
    //   - the seeds are not multiplied. TetWild's seeds are the worst tets' vertices and the
    //     0.5 at dist 0 IS their refinement; here the caller has just set each seed's scalar to
    //     the value it wants, and halving it again would refine the seed twice.
    //   - the 1.5x recovery TetWild applies to every vertex outside the ball. That is TetWild's
    //     stall response coarsening the field back, not gradation; here it would undo the
    //     front's resolution on every call.
    // TetWild finds the nearest seed with geogram's nearest-neighbour search; a uniform grid of
    // cell size R does the same job exactly for the only question asked, "which seed within R
    // is nearest", without the dependency.
    if (seeds.empty()) return 0;
    const double l = std::max(m_params.l, 1e-16);
    const double R = 1.8 * l;
    const double refine_scalar = 0.5;
    const double s_floor =
        std::max(m_offset_params.min_sizing_scalar, m_offset_params.min_edge_length / l);

    std::vector<char> is_seed(vert_capacity(), 0);
    std::vector<Vector3d> pts;
    pts.reserve(seeds.size());
    for (const size_t v : seeds) {
        if (is_seed[v]) continue;
        is_seed[v] = 1;
        pts.push_back(m_vertex_attribute[v].m_posf);
    }
    // grid of cell size R: every seed within R of a query lies in the query's cell or one of
    // its 26 neighbours.
    Vector3d lo = pts[0];
    for (const Vector3d& p : pts) lo = lo.cwiseMin(p);
    auto cell_of = [&](const Vector3d& p) {
        return std::array<int64_t, 3>{
            static_cast<int64_t>(std::floor((p[0] - lo[0]) / R)),
            static_cast<int64_t>(std::floor((p[1] - lo[1]) / R)),
            static_cast<int64_t>(std::floor((p[2] - lo[2]) / R))};
    };
    std::map<std::array<int64_t, 3>, std::vector<size_t>> grid;
    for (size_t i = 0; i < pts.size(); ++i) grid[cell_of(pts[i])].push_back(i);
    auto nearest_seed_dist = [&](const Vector3d& p) {
        const auto c = cell_of(p);
        double best2 = std::numeric_limits<double>::infinity();
        for (int64_t dx = -1; dx <= 1; ++dx)
            for (int64_t dy = -1; dy <= 1; ++dy)
                for (int64_t dz = -1; dz <= 1; ++dz) {
                    const auto it = grid.find({c[0] + dx, c[1] + dy, c[2] + dz});
                    if (it == grid.end()) continue;
                    for (const size_t i : it->second)
                        best2 = std::min(best2, (p - pts[i]).squaredNorm());
                }
        return std::sqrt(std::max(best2, 0.));
    };

    std::vector<double> scale_multipliers(vert_capacity(), 1.0);
    std::vector<char> visited(vert_capacity(), 0);
    std::queue<size_t> v_queue;
    for (const size_t v : seeds) v_queue.push(v);
    std::vector<size_t> cache_one_ring;
    size_t n_reached = 0;
    while (!v_queue.empty()) {
        const size_t vid = v_queue.front();
        v_queue.pop();
        if (visited[vid]) continue;
        visited[vid] = 1;
        const double dist = nearest_seed_dist(m_vertex_attribute[vid].m_posf);
        if (dist > R) continue; // outside the R-ball: not graded, and the walk stops here
        ++n_reached;
        scale_multipliers[vid] = std::min(
            scale_multipliers[vid],
            dist / R * (1 - refine_scalar) + refine_scalar); // linear interpolate
        for (const size_t n_vid : get_one_ring_vids_for_vertex_adj(vid, cache_one_ring)) {
            if (visited[n_vid]) continue;
            v_queue.push(n_vid);
        }
    }

    size_t n_lowered = 0;
    size_t n_floored = 0;
    for (size_t vid = 0; vid < vert_capacity(); ++vid) {
        if (!visited[vid] || is_seed[vid] || scale_multipliers[vid] >= 1.) continue;
        double& sc = m_vertex_attribute[vid].m_sizing_scalar;
        double ns = sc * scale_multipliers[vid];
        if (ns < s_floor) {
            ns = s_floor;
            ++n_floored;
        }
        if (ns < sc) {
            sc = ns;
            ++n_lowered;
        }
    }
    logger().info(
        "\t[gradation] distance (TetWild): {} seeds, {} vertices within R = 1.8 l = {:.6g} of "
        "one, {} lowered by the 0.5 .. 1 ramp ({} at the floor {:.6g})",
        pts.size(),
        n_reached,
        R,
        n_lowered,
        n_floored,
        s_floor);
    return n_lowered;
}

void TopoOffsetTetMesh::check_offset_within_support(const char* when) const
{
    report_outside_support(when, residual_split());
}

void TopoOffsetTetMesh::report_outside_support(const char* when, const DistanceSplit& s) const
{
    if (s.n_outside_support == 0) return;

    log_and_throw_error(
        "{}: {} offset-surface vertices have left the smooth offset potential's support "
        "(dhat = {} = offset_dhat_factor x target_distance {}). The worst is vertex {} at "
        "Euclidean distance {} from the input complex, which is {:.2f}x target_distance. Out "
        "there Phi is identically zero WITH a zero gradient: the smoothing term gives those "
        "vertices no direction back, their residual saturates instead of growing, and the "
        "sizing field refines around vertices nothing can move. Raise offset_dhat_factor if "
        "the offset legitimately has to travel that far, or reduce target_distance.",
        when,
        s.n_outside_support,
        m_offset_potential->dhat(),
        m_offset_params.target_distance,
        s.worst_outside_vid,
        s.worst_outside_dist,
        s.worst_outside_dist / std::max(m_offset_params.target_distance, 1e-16));
}

std::pair<double, double> TopoOffsetTetMesh::compute_distance_deviation() const
{
    const std::vector<bool> on_band = band_vertex_mask();

    double max_dist = 0.0;
    double sum_dist = 0.0;
    int n_verts = 0;
    m_worst_dist_vid = static_cast<size_t>(-1);
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (!on_band[vid]) continue;
        ++n_verts;
        const double dist = band_vertex_distance_error(vid);
        if (dist > max_dist) {
            max_dist = dist;
            m_worst_dist_vid = vid;
        }
        sum_dist += dist;
    }
    const double avg_dist = (n_verts > 0) ? sum_dist / n_verts : 0.0;
    return std::make_pair(max_dist, avg_dist);
}

TopoOffsetTetMesh::DistanceSplit TopoOffsetTetMesh::distance_deviation_split() const
{
    const std::vector<bool> on_band = band_vertex_mask();

    DistanceSplit s;
    double sum_reachable = 0.;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (!on_band[vid]) continue;
        const double err = band_vertex_distance_error(vid);
        if (band_vertex_is_reachable(vid)) {
            s.max_reachable = std::max(s.max_reachable, err);
            sum_reachable += err;
            ++s.n_reachable;
        } else {
            s.max_pinned = std::max(s.max_pinned, err);
            ++s.n_pinned;
        }
    }
    s.avg_reachable = (s.n_reachable > 0) ? sum_reachable / s.n_reachable : 0.;
    return s;
}

double TopoOffsetTetMesh::cell_quality_rel(const size_t tid) const
{
    // cell_quality stores AMIPS^3 and stop_energy is a bar on AMIPS, so the cube root is not
    // optional.
    return std::cbrt(cell_quality(tid)) / std::max(m_params.stop_energy, 1e-16);
}

double TopoOffsetTetMesh::amips_rel_at_face(const Tuple& f) const
{
    double q = cell_quality_rel(f.tid(*this));
    if (const auto opp = f.switch_tetrahedron(*this)) {
        q = std::max(q, cell_quality_rel(opp->tid(*this)));
    }
    return q;
}

double TopoOffsetTetMesh::face_criterion_rel(const Tuple& f) const
{
    // The max of the face's AMIPS over stop_energy and, on a live offset face, the root of its
    // face_offset_term() -- the loop's own face measure, in units of the bar. Sorted corners, as
    // tet_energy() reads the term. An unmeasurable face fails.
    const double score = amips_rel_at_face(f);
    if (!face_is_offset_surface_live(f)) return score;
    std::array<size_t, 3> v = get_face_vids(f);
    std::sort(v.begin(), v.end());
    const double term = face_offset_term(v[0], v[1], v[2]);
    if (!(term >= 0.)) return std::numeric_limits<double>::infinity();
    return std::max(score, std::sqrt(term));
}

size_t TopoOffsetTetMesh::refine_sizing_around_worst(const double max_metric)
{
    // TetWildMesh::refine_sizing_around_worst verbatim -- ranked by element quality, clamped the
    // same way, seeding the same force-split edges. TetWild passes only, by construction:
    // mesh_improvement() is this function's one caller, and only tetwild_pass() runs that.
    const int n_rings = std::max(0, m_params.stuck_refine_rings);
    const double filter_energy = std::min(std::max(max_metric / 100., m_params.stop_energy), 100.);

    // cell_quality is AMIPS^3, so the energy "max energy" refers to is its cube root.
    const auto worst = wmtk::utils::select_worst_cells(
        tet_capacity(),
        [this](size_t tid) { return tuple_from_tet(tid).is_valid(*this); },
        [this](size_t tid) { return std::cbrt(cell_quality(tid)); },
        filter_energy,
        m_params.stuck_refine_num_worst);
    if (worst.empty()) {
        return 0;
    }

    log_stuck_refine_census(max_metric, filter_energy);
    log_refine_block_census(fmt::format("stuck call {}", m_stuck_calls), filter_energy);

    m_force_split_edges.clear();
    if (m_params.stuck_refine_force_split) {
        for (const auto& [unused_score, tid] : worst) {
            m_force_split_edges.insert(
                wmtk::utils::longest_edge(
                    oriented_tet_vids(tid),
                    [this](size_t vid) -> const Vector3d& {
                        return m_vertex_attribute[vid].m_posf;
                    }));
        }
    }

    std::vector<size_t> seeds;
    seeds.reserve(4 * worst.size());
    for (const auto& [unused_score, tid] : worst) {
        for (const size_t v : oriented_tet_vids(tid)) seeds.push_back(v);
    }
    const auto region = wmtk::utils::grow_vertex_region(seeds, n_rings, [this](size_t v) {
        return get_one_ring_vids_for_vertex_adj(v);
    });

    const auto refined = wmtk::utils::apply_sizing_refinement(
        region,
        m_params.stuck_refine_factor,
        m_params.stuck_refine_min_scalar,
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; });
    grade_sizing(m_params.stuck_refine_gradation, refined);

    logger().info(
        "[stuck-refine A] worst {} tets (max energy {:.4}, filter {:.4}), refined {} of {} "
        "region vertices",
        worst.size(),
        max_metric,
        filter_energy,
        refined.size(),
        region.size());
    return refined.size();
}

void TopoOffsetTetMesh::log_worst_dist_vertex() const
{
    {
        const DistanceSplit r = residual_split();
        const DistanceSplit d = distance_deviation_split();
        logger().info(
            "\tband split (phi residual): {} reachable (max {:.6}, avg {:.6}) | {} PINNED "
            "(max {:.6})",
            r.n_reachable,
            r.max_reachable,
            r.avg_reachable,
            r.n_pinned,
            r.max_pinned);
        logger().info(
            "\tband split (euclidean dist err): {} reachable (max {:.6}, avg {:.6}) | {} PINNED "
            "(max {:.6})",
            d.n_reachable,
            d.max_reachable,
            d.avg_reachable,
            d.n_pinned,
            d.max_pinned);
    }

    const size_t vid = m_worst_dist_vid;
    if (vid == static_cast<size_t>(-1)) return;

    // The distance band_vertex_distance_error() chose the vertex by, printed beside it.
    const Vector3d p = m_vertex_attribute[vid].m_posf;
    const double d = input_complex_distance(p);

    // Every face incident to vid, classified.
    const auto& ve = m_vertex_extra[vid];
    int n_offset_f = 0, n_region_f = 0, n_bbox_f = 0;
    std::set<size_t> seen_fids;
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        const auto tet_vids = oriented_tet_vids(tid);
        for (int skip = 0; skip < 4; ++skip) {
            if (tet_vids[size_t(skip)] == vid) continue;
            const auto [face_tuple, fid] = tuple_from_face(face_corners_from(tet_vids, skip));
            if (!seen_fids.insert(fid).second) continue;
            n_offset_f += face_is_offset_surface_live(face_tuple);
            n_region_f += face_is_region(fid);
            n_bbox_f += (m_face_attribute[fid].m_is_bbox_fs >= 0);
        }
    }
    logger().info(
        "\tworst-dist vertex {}: pos ({:.6}, {:.6}, {:.6}) dist {:.6} target {:.6} err {:.6}",
        vid,
        p[0],
        p[1],
        p[2],
        d,
        vertex_delta(vid),
        std::abs(d - vertex_delta(vid)));
    logger().info(
        "\t  flags: on_offset {} on_input {} on_region {} on_bbox {} rounded {} | held {} "
        "| incident faces: {} offset, {} region, {} bbox | phi {:.6} (level {:.6}), "
        "residual {:.6}, containment envelope {}",
        ve.m_is_on_offset,
        ve.m_is_on_input,
        ve.m_is_on_region,
        !m_vertex_attribute[vid].on_bbox_faces.empty(),
        m_vertex_attribute[vid].m_is_rounded,
        vertex_is_held(vid),
        n_offset_f,
        n_region_f,
        n_bbox_f,
        potential_for(vid).value(p),
        potential_for(vid).target_level(),
        potential_for(vid).residual_length(p),
        smoothing_containment_envelope(vid) ? "yes" : "none");
    const char* fate = "TetWild's smooth_after(): AMIPS, no offset term";
    if (!m_vertex_attribute[vid].m_is_rounded) {
        fate = "REFUSED by smooth_before: not rounded";
    } else if (m_tetwild_pass && ve.m_is_on_offset) {
        fate =
            "a TetWild pass: TetWild's smooth_after() (raw AMIPS sum), held in the offset envelope";
    } else if (ve.m_is_on_offset) {
        fate =
            "the front smoother: AMIPS plus the offset terms (smooth_vertex_under_energy, front)";
    }
    logger().info("\t  smoothing fate: {}", fate);

    const auto tags_to_string = [](const CellTag& tags) {
        std::string s = "{";
        for (const int64_t t : tags) {
            if (s.size() > 1) s += ",";
            s += std::to_string(t);
        }
        return s + "}";
    };
    seen_fids.clear();
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        const auto tet_vids = oriented_tet_vids(tid);
        for (int skip = 0; skip < 4; ++skip) {
            if (tet_vids[size_t(skip)] == vid) continue;
            const auto [ft, fid] = tuple_from_face(face_corners_from(tet_vids, skip));
            if (!seen_fids.insert(fid).second) continue;
            const char* cls = "untracked";
            if (m_face_attribute[fid].m_is_surface_fs) {
                cls = m_face_attribute[fid].m_surface_class == OFFSET_SURFACE_CLASS ? "OFFSET"
                                                                                    : "REGION";
            } else if (m_face_attribute[fid].m_is_bbox_fs >= 0) {
                cls = "bbox";
            }
            const auto fv = get_face_vids(ft);
            const std::optional<Tuple> opp = ft.switch_tetrahedron(*this);
            if (!opp) {
                logger().info(
                    "\t  face [{}, {}, {}]: class {} (domain boundary, one tet)",
                    fv[0],
                    fv[1],
                    fv[2],
                    cls);
                continue;
            }
            const size_t ta = ft.tid(*this), tb = opp->tid(*this);
            logger().info(
                "\t  face [{}, {}, {}]: class {} | tets {} tags {} label {} band {} | {} tags {} "
                "label {} band {}",
                fv[0],
                fv[1],
                fv[2],
                cls,
                ta,
                tags_to_string(m_tet_attribute[ta].tag),
                m_tet_attribute[ta].label,
                cell_is_offset_band(ta),
                tb,
                tags_to_string(m_tet_attribute[tb].tag),
                m_tet_attribute[tb].label,
                cell_is_offset_band(tb));
        }
    }
}

bool TopoOffsetTetMesh::face_is_offset_surface_live(const Tuple& f) const
{
    const size_t ta = f.tid(*this);
    // Defence in depth behind the two walks that feed this: a default-constructed Tuple carries
    // m_global_tid == size_t(-1), which is the same sentinel TetMesh::Tuple::is_valid() tests
    // first, and switch_tetrahedron() below would index m_tet_connectivity with it. Refusing it
    // here means a caller that forgets to check a lookup gets `false`, not a wild read.
    if (ta == std::numeric_limits<size_t>::max()) {
        ++m_offset_face_invalid_tuple;
        return false;
    }
    const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
    if (!opp) {
        // Domain boundary. A band cell here means the band was clipped by the bounding box, and
        // that face is offset surface -- its vertices can never reach the target distance, which
        // is precisely the thing that must be measured rather than hidden.
        // An In entry's selection may end on the domain boundary, which is then its complex.
        return cell_is_offset_band(ta) &&
               !band_face_on_in_complex(ta, size_t(-1), get_face_vids(f));
    }
    const size_t tb = opp->tid(*this);
    const bool a = cell_is_offset_band(ta), b = cell_is_offset_band(tb);
    if (a == b) return false; // both in the band, or neither: not the band's surface
    // The band's inner interface, against the input complex it wraps, sits at distance 0 by
    // construction and would drag the reported error to target_distance everywhere: a face of a
    // complex cell (Out), or a face of an In entry's complex, its selection's boundary, with no
    // cell beyond it (band_face_on_in_complex()).
    return !cell_is_input_complex(a ? tb : ta) &&
           !band_face_on_in_complex(a ? ta : tb, a ? tb : ta, get_face_vids(f));
}

bool TopoOffsetTetMesh::band_face_on_in_complex(
    const size_t band,
    const size_t other,
    const std::array<size_t, 3>& vids) const
{
    // See the declaration. The corners first: they decide almost every face, without the
    // winding number band_cell_entry() may read.
    if (!face_on_input_complex(vids)) return false;
    const size_t k = band_cell_entry(band);
    if (m_offset_params.direction(k) != Parameters::Offset::Direction::In) return false;
    return other == size_t(-1) || !cell_in_selection(k, other);
}

bool TopoOffsetTetMesh::offset_face_normal_out_of_band(const Tuple& f, Vector3d& n) const
{
    // See the declaration. Ported unchanged from the fold work (wmtk-pinned-split, 2026-10-24).
    const auto o = f.switch_tetrahedron(*this);
    if (!o) return false;
    const size_t t0 = f.tid(*this), t1 = o->tid(*this);
    const size_t tb = cell_is_offset_band(t0) ? t0 : cell_is_offset_band(t1) ? t1 : size_t(-1);
    if (tb == size_t(-1)) return false;
    const std::array<size_t, 3> fv = get_face_vids(f);
    size_t opp = 0;
    for (const size_t v : oriented_tet_vids(tb)) {
        if (v != fv[0] && v != fv[1] && v != fv[2]) opp = v;
    }
    const Vector3d& p0 = m_vertex_attribute[fv[0]].m_posf;
    n = (m_vertex_attribute[fv[1]].m_posf - p0).cross(m_vertex_attribute[fv[2]].m_posf - p0);
    if (!(n.norm() > 0)) return false;
    n.normalize();
    if (n.dot(p0 - m_vertex_attribute[opp].m_posf) < 0) n = -n;
    return true;
}

TopoOffsetTetMesh::FoldCount TopoOffsetTetMesh::count_folds(
    std::vector<std::array<size_t, 3>>* fold_faces) const
{
    // Each live offset face once, its normal out of the band; then the edges with exactly two,
    // sorted by fold_test(). The normals and the field angles are the ones the fold work's count
    // (2026-10-24) and the exit read before fold_test() (2026-11-02).
    std::map<std::array<size_t, 2>, std::vector<std::pair<std::array<size_t, 3>, Vector3d>>>
        by_edge;
    for (const Tuple& f : get_faces()) {
        if (!face_is_offset_surface_live(f)) continue;
        Vector3d n;
        if (!offset_face_normal_out_of_band(f, n)) continue;
        const std::array<size_t, 3> fv = get_face_vids(f);
        for (int i = 0; i < 3; ++i) {
            const size_t a = fv[i], b = fv[(i + 1) % 3];
            by_edge[{{std::min(a, b), std::max(a, b)}}].push_back({fv, n});
        }
    }
    FoldCount c;
    for (const auto& [e, fs] : by_edge) {
        if (fs.size() != 2) continue;
        double ang[2] = {0., 0.};
        const auto field_angle = [&](const int k) {
            const auto& fv = fs[size_t(k)].first;
            return ang[k] = front_face_field_angle(fv[0], fv[1], fv[2]);
        };
        const FoldTest t =
            fold_test(fs[0].second, fs[1].second, field_angle, m_offset_params.foldover_angle);
        if (t == FoldTest::none) continue;
        if (t == FoldTest::ridge_edge) {
            ++c.ridge_edges;
            c.ridge_max_angle = std::max({c.ridge_max_angle, ang[0], ang[1]});
            continue;
        }
        ++c.folds;
        if (!fold_faces) continue;
        for (const auto& [fv, n] : fs) {
            std::array<size_t, 3> s = fv;
            std::sort(s.begin(), s.end());
            fold_faces->push_back(s);
        }
    }
    return c;
}

bool TopoOffsetTetMesh::edge_is_offset_surface_live(const size_t a, const size_t b) const
{
    for (const size_t tid : get_incident_tids_for_edge(a, b)) {
        const auto vs = oriented_tet_vids(tid);
        for (const size_t c : vs) {
            if (c == a || c == b) continue;
            const auto found = try_tuple_from_face({{a, b, c}});
            if (found && face_is_offset_surface_live(std::get<0>(*found))) return true;
        }
    }
    return false;
}

std::vector<std::array<size_t, 3>> TopoOffsetTetMesh::offset_surface_faces() const
{
    std::set<std::array<size_t, 3>> faces;
    for (const Tuple& f : get_faces()) {
        if (!face_is_offset_surface_live(f)) continue;
        const auto vs = get_face_vids(f);
        std::array<size_t, 3> t{{vs[0], vs[1], vs[2]}};
        std::sort(t.begin(), t.end());
        faces.insert(t);
    }
    return std::vector<std::array<size_t, 3>>(faces.begin(), faces.end());
}

std::vector<TopoOffsetTetMesh::Tuple> TopoOffsetTetMesh::offset_surface_faces_live_at(
    const size_t vid) const
{
    std::vector<Tuple> result;
    std::set<size_t> seen;
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        const auto tv = oriented_tet_vids(tid);
        for (int skip = 0; skip < 4; ++skip) {
            if (tv[size_t(skip)] == vid) continue;
            // try_ rather than the asserting tuple_from_face: see the note in
            // vertex_has_live_offset_face() below and m_offset_face_lookup_misses.
            const auto found = try_tuple_from_face(face_corners_from(tv, skip));
            if (!found) {
                ++m_offset_face_lookup_misses;
                continue;
            }
            const auto& [ft, fid] = *found;
            if (!seen.insert(fid).second) continue;
            if (face_is_offset_surface_live(ft)) result.push_back(ft);
        }
    }
    return result;
}

template <typename F>
bool TopoOffsetTetMesh::for_each_live_offset_face_at(const size_t vid, F&& fn) const
{
    // Reads vid's own tet list and the tets in it, nothing else. Every face through vid is shared
    // by at most two tets, and both contain vid, so both are in vid's list: pairing the faces
    // within the list finds the tet across each one without looking up any other vertex's list.
    // A face with one tet in the list is on the domain boundary. The verdict per face is
    // face_is_offset_surface_live()'s: live when exactly one side is band and the other is not
    // the input complex, or when a band tet's face is on the domain boundary.
    //
    // Why not try_tuple_from_face(): it reads the tet lists of the face's other two corners,
    // which for a vertex of a collapsed edge's link lie two steps from the edge. The collapse
    // pass claims only about 2-ring(v1) u N(v2), by design (TetMesh.h, "Ring lockers -- NOT
    // balls"), so those lists could belong to another thread's collapse: ThreadSanitizer,
    // 2026-09-30, 26 of 36 races on the cube at AMIPS weight 1e-4 and 22 of 47 at w = 1, and a
    // segfault in about 1 run in 30 at 10 threads. vid's own list is always claimed.
    const std::vector<size_t>& ring = get_one_ring_tids_for_vertex(vid);
    struct Side
    {
        std::array<size_t, 3> face;
        size_t tid;
    };
    std::vector<Side> sides;
    sides.reserve(3 * ring.size());
    for (const size_t tid : ring) {
        const auto tv = oriented_tet_vids(tid);
        for (int skip = 0; skip < 4; ++skip) {
            if (tv[size_t(skip)] == vid) continue; // the face opposite vid does not contain it
            std::array<size_t, 3> f = face_corners_from(tv, skip);
            std::sort(f.begin(), f.end());
            sides.push_back({f, tid});
        }
    }
    std::sort(sides.begin(), sides.end(), [](const Side& a, const Side& b) {
        return a.face != b.face ? a.face < b.face : a.tid < b.tid;
    });
    for (size_t i = 0; i < sides.size();) {
        size_t j = i + 1;
        while (j < sides.size() && sides[j].face == sides[i].face) ++j;
        const size_t ta = sides[i].tid;
        if (j - i == 1) {
            // a band face on the domain boundary
            if (cell_is_offset_band(ta) &&
                !band_face_on_in_complex(ta, size_t(-1), sides[i].face) && fn(sides[i].face, ta))
                return true;
        } else {
            const size_t tb = sides[i + 1].tid;
            const bool a = cell_is_offset_band(ta), b = cell_is_offset_band(tb);
            if (a != b && !cell_is_input_complex(a ? tb : ta) &&
                !band_face_on_in_complex(a ? ta : tb, a ? tb : ta, sides[i].face) &&
                fn(sides[i].face, a ? ta : tb)) {
                return true;
            }
        }
        i = j;
    }
    return false;
}

bool TopoOffsetTetMesh::vertex_has_live_offset_face(const size_t vid) const
{
    // See for_each_live_offset_face_at(): any face at all.
    return for_each_live_offset_face_at(vid, [](const std::array<size_t, 3>&, size_t) {
        return true;
    });
}

void TopoOffsetTetMesh::turned_front_faces_at(
    const size_t vid,
    std::set<std::array<size_t, 3>>& out) const
{
    // See the declaration.
    for_each_live_offset_face_at(vid, [&](const std::array<size_t, 3>& f, const size_t band) {
        if (front_face_field_angle_in(f[0], f[1], f[2], band) > m_offset_params.foldover_angle) {
            out.insert(f);
        }
        return false;
    });
}

// ---------------------------------------------------------------------------------------------
// EXPERIMENTAL_band_volume_rule "surface": the face term (see the declarations)
// ---------------------------------------------------------------------------------------------

double TopoOffsetTetMesh::surface_term_weight(const int piece) const
{
    // L / front_conv_frac()^2, L the bounding box diagonal: L int (d - delta)^2 / front_conv^2 dS,
    // a volume like the AMIPS term, both integrands 1 at convergence. Unweighted since 2026-10-28
    // (Spencer: "the amips term has weight w_a, and the offset term has no weight. This way w_a is
    // the ratio between the two"); it was (1 - w) L / front_conv_frac()^2.
    const double f = front_conv_frac_of(piece);
    return m_offset_params.diag_l / (f * f);
}

double TopoOffsetTetMesh::surface_face_term(const size_t a, const size_t b, const size_t c) const
{
    if (!m_offset_potential) return 0.;
    std::array<size_t, 3> v{{a, b, c}};
    std::sort(v.begin(), v.end());
    const auto& VA = std::as_const(m_vertex_attribute);
    const int piece = m_offset_params.offsets.size() > 1 ? place_piece(v.data(), 3) : -1;
    return SurfaceOffsetError3D::face_value(
        potential_for_face_vids(v[0], v[1], v[2]),
        face_stencil(),
        face_stencil_weights(),
        surface_term_weight(piece),
        VA[v[0]].m_posf,
        VA[v[1]].m_posf,
        VA[v[2]].m_posf);
}

double TopoOffsetTetMesh::surface_term_at(const size_t vid) const
{
    double s = 0.;
    for_each_live_offset_face_at(vid, [&](const std::array<size_t, 3>& f, size_t) {
        s += surface_face_term(f[0], f[1], f[2]);
        return false;
    });
    return s;
}

double TopoOffsetTetMesh::surface_term_total() const
{
    // offset_surface_faces() order, summed serially; each face evaluated on the mesh's threads.
    const std::vector<std::array<size_t, 3>> faces = offset_surface_faces();
    std::vector<double> e(faces.size(), 0.);
    diagnostic_parallel_for(faces.size(), kDiagnosticChunk, [&](const size_t b, const size_t en) {
        for (size_t k = b; k < en; ++k) {
            e[k] = surface_face_term(faces[k][0], faces[k][1], faces[k][2]);
        }
    });
    double s = 0.;
    for (const double x : e) s += x;
    return s;
}

double TopoOffsetTetMesh::surface_integral_raw() const
{
    // See the declaration: SurfaceOffsetError3D::face_value() with weight delta^2, so W A_f mean
    // r^2 = A_f mean (d - delta)^2, r = (d - delta) / delta; delta the running loop's
    // target_distance. Per face on the mesh's threads, summed serially in face order. Several
    // entries of offsets: r on the face's own piece's field, relative to that piece's distance,
    // and delta the run's, so the sum is in the run's units and front_conv^2 = (front_conv_rel
    // delta)^2 bounds each face by its own piece's front_conv_rel.
    if (!m_offset_potential) return 0.;
    const auto& stencil = face_stencil();
    const std::vector<double>* point_weights = face_stencil_weights();
    const double delta = m_offset_params.target_distance;
    const std::vector<std::array<size_t, 3>> faces = offset_surface_faces();
    std::vector<double> e(faces.size(), 0.);
    const auto& VA = std::as_const(m_vertex_attribute);
    diagnostic_parallel_for(faces.size(), kDiagnosticChunk, [&](const size_t b, const size_t en) {
        for (size_t k = b; k < en; ++k) {
            e[k] = SurfaceOffsetError3D::face_value(
                potential_for_face_vids(faces[k][0], faces[k][1], faces[k][2]),
                stencil,
                point_weights,
                run_units_scale(faces[k], delta) * run_units_scale(faces[k], delta),
                VA[faces[k][0]].m_posf,
                VA[faces[k][1]].m_posf,
                VA[faces[k][2]].m_posf);
        }
    });
    double s = 0.;
    for (const double x : e) s += x;
    return s;
}

double TopoOffsetTetMesh::stencil_max_sq_error() const
{
    // See the declaration. (d - delta)^2 = (delta r)^2, r the potential's relative_residual() =
    // (d - delta) / delta, delta the running loop's target_distance (the field's own level,
    // target_level(), is 1: the euclidean field's value is d / delta). Per face on the mesh's
    // threads, the max taken over the faces afterwards (a max does not depend on the order).
    if (!m_offset_potential) return 0.;
    const std::vector<std::array<size_t, 3>> faces = offset_surface_faces();
    std::vector<double> e(faces.size(), 0.);
    diagnostic_parallel_for(faces.size(), kDiagnosticChunk, [&](const size_t b, const size_t en) {
        for (size_t k = b; k < en; ++k) e[k] = face_stencil_max_sq(faces[k]);
    });
    double o = 0.;
    for (const double x : e) o = std::max(o, x);
    return o;
}

double TopoOffsetTetMesh::face_stencil_max_sq(const std::array<size_t, 3>& f) const
{
    if (!m_offset_potential) return 0.;
    const double delta = m_offset_params.target_distance;
    const auto& VA = std::as_const(m_vertex_attribute);
    const Vector3d& p0 = VA[f[0]].m_posf;
    const Vector3d& p1 = VA[f[1]].m_posf;
    const Vector3d& p2 = VA[f[2]].m_posf;
    // Several entries of offsets: r on the face's piece's field, in the run's units, as in
    // surface_integral_raw() (run_units_scale()).
    const OffsetPotential3D& pot = potential_for_face_vids(f[0], f[1], f[2]);
    const double scale = run_units_scale(f, delta);
    double m = 0.;
    for (const auto& w : face_stencil()) {
        const double r = pot.relative_residual(w[0] * p0 + w[1] * p1 + w[2] * p2);
        if (!std::isfinite(r)) return std::numeric_limits<double>::infinity();
        m = std::max(m, (scale * r) * (scale * r));
    }
    return m;
}

void TopoOffsetTetMesh::live_offset_faces_at(
    const size_t vid,
    std::vector<std::array<size_t, 3>>& out) const
{
    out.clear();
    for_each_live_offset_face_at(vid, [&](const std::array<size_t, 3>& f, size_t) {
        out.push_back(f);
        return false;
    });
}

bool TopoOffsetTetMesh::face_turned_in(
    const size_t a,
    const size_t b,
    const size_t c,
    const std::vector<size_t>& cells) const
{
    // See the declaration.
    for (const size_t t : cells) {
        if (!cell_is_offset_band(t)) continue;
        const auto tv = oriented_tet_vids(t);
        const auto has = [&](const size_t v) {
            return std::find(tv.begin(), tv.end(), v) != tv.end();
        };
        if (!has(a) || !has(b) || !has(c)) continue;
        return front_face_field_angle_in(a, b, c, t) > m_offset_params.foldover_angle;
    }
    return false;
}

void TopoOffsetTetMesh::refresh_offset_membership(const size_t vid)
{
    m_vertex_extra[vid].m_is_on_offset = vertex_has_live_offset_face(vid);
}

bool TopoOffsetTetMesh::vertex_has_tracked_face(const size_t vid) const
{
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) continue;
            const auto vs = get_face_vids(f);
            if (vs[0] == vid || vs[1] == vid || vs[2] == vid) return true;
        }
    }
    return false;
}

std::pair<size_t, size_t> TopoOffsetTetMesh::offset_membership_mismatches() const
{
    size_t flagged_not_live = 0, live_not_flagged = 0;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        const bool live = vertex_has_live_offset_face(vid);
        const bool flag = m_vertex_extra[vid].m_is_on_offset;
        if (flag && !live) ++flagged_not_live;
        if (live && !flag) ++live_not_flagged;
    }
    return {flagged_not_live, live_not_flagged};
}

void TopoOffsetTetMesh::check_offset_membership(const char* when) const
{
    if (!m_params.perform_sanity_checks) return;
    const auto [flagged_not_live, live_not_flagged] = offset_membership_mismatches();
    logger().info(
        "\t[sanity] offset membership @ {}: flagged but not on the surface {}, on the surface but "
        "not flagged {}",
        when,
        flagged_not_live,
        live_not_flagged);
    // The base's m_is_on_surface, exactly vertex_has_tracked_face(): the engine decides from it
    // (its collapse keeps a flagged vertex on the surface).
    size_t flag_no_tracked = 0, tracked_no_flag = 0;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        const bool tracked = vertex_has_tracked_face(vid);
        const bool flag = m_vertex_attribute[vid].m_is_on_surface;
        if (flag && !tracked) ++flag_no_tracked;
        if (tracked && !flag) ++tracked_no_flag;
    }
    logger().info(
        "\t[sanity] m_is_on_surface @ {}: flagged without a tracked face {}, a tracked face "
        "without the flag {}",
        when,
        flag_no_tracked,
        tracked_no_flag);
    if (flag_no_tracked != 0 || tracked_no_flag != 0) {
        log_and_throw_error(
            "m_is_on_surface is out of step @ {}: {} vertices carry it with no tracked face, {} "
            "have a tracked face without it. An operation changed a tracked face without "
            "re-deriving its corners' flag.",
            when,
            flag_no_tracked,
            tracked_no_flag);
    }
    if (flagged_not_live != 0 || live_not_flagged != 0) {
        log_and_throw_error(
            "offset membership is out of step @ {}: {} vertices carry m_is_on_offset with no live "
            "offset-surface face, {} have one without the flag. The propagation in "
            "split_after_cells / collapse_after_vertex / swap_after_cells missed a case.",
            when,
            flagged_not_live,
            live_not_flagged);
    }
}

void TopoOffsetTetMesh::report_offset_face_lookup_misses(const char* when) const
{
    const long long misses = m_offset_face_lookup_misses.load();
    const long long invalid = m_offset_face_invalid_tuple.load();
    if (misses == 0 && invalid == 0) return;
    logger().warn(
        "\t[offset face lookup] {}: {} face(s) asked for by offset_surface_faces_live_at() were "
        "not in the connectivity, {} invalid tuple(s) refused by face_is_offset_surface_live (run "
        "totals). That walk reads past what the pass locks, so at num_threads > 0 this is a stale "
        "read. See m_offset_face_lookup_misses.",
        when,
        misses,
        invalid);
}

bool TopoOffsetTetMesh::front_face_out_normal(
    const size_t a,
    const size_t b,
    const size_t c,
    Vector3d& n) const
{
    // See the declaration.
    const int64_t bc = front_face_band_cell(a, b, c);
    return bc >= 0 && front_face_out_normal_in(a, b, c, size_t(bc), n);
}

bool TopoOffsetTetMesh::front_face_out_normal_in(
    const size_t a,
    const size_t b,
    const size_t c,
    const size_t band_tid,
    Vector3d& n) const
{
    // See the declaration.
    const Vector3d& pa = m_vertex_attribute[a].m_posf;
    const Vector3d& pb = m_vertex_attribute[b].m_posf;
    const Vector3d& pc = m_vertex_attribute[c].m_posf;
    n = (pb - pa).cross(pc - pa);
    if (!(n.norm() > 0.)) return false;
    for (const size_t v : oriented_tet_vids(band_tid)) {
        if (v == a || v == b || v == c) continue;
        if (n.dot(pa - m_vertex_attribute[v].m_posf) < 0.) n = -n;
    }
    return true;
}

double TopoOffsetTetMesh::front_face_field_angle(const size_t a, const size_t b, const size_t c)
    const
{
    // See the declaration.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    if (!m_input_complex_envelope) return nan;
    Vector3d n;
    if (!front_face_out_normal(a, b, c, n)) return nan;
    return front_face_angle_to_field(a, b, c, n);
}

double TopoOffsetTetMesh::front_face_field_angle_in(
    const size_t a,
    const size_t b,
    const size_t c,
    const size_t band_tid) const
{
    // See the declaration.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    if (!m_input_complex_envelope) return nan;
    Vector3d n;
    if (!front_face_out_normal_in(a, b, c, band_tid, n)) return nan;
    return front_face_angle_to_field(a, b, c, n);
}

double TopoOffsetTetMesh::front_face_angle_to_field(
    const size_t a,
    const size_t b,
    const size_t c,
    const Vector3d& n) const
{
    // See the declaration.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    if (!m_input_complex_envelope) return nan;
    const Vector3d& pa = m_vertex_attribute[a].m_posf;
    const Vector3d& pb = m_vertex_attribute[b].m_posf;
    const Vector3d& pc = m_vertex_attribute[c].m_posf;
    const Vector3d x = (pa + pb + pc) / 3.;
    // The face's piece's engine (place_piece(); the whole complex's with one entry).
    const std::array<size_t, 3> f{{a, b, c}};
    const Envelope& env = *envelope_for(place_piece(f.data(), 3));
    const int64_t prim = nearest_primitive(env, m_input_complex_pad, x);
    if (prim < 0) return nan;
    Vector3d g;
    env.primitive_distance(prim, x, &g);
    if (!(g.norm() > 0.)) return nan;
    // atan2 of the cross and dot products: accurate at every angle, unlike acos near 0 and 180.
    return std::atan2(n.cross(g).norm(), n.dot(g)) * 180. / M_PI;
}

TopoOffsetTetMesh::TurnedFaceCensus TopoOffsetTetMesh::turned_face_census() const
{
    // See the declaration.
    TurnedFaceCensus c;
    for (const auto& f : offset_surface_faces()) {
        ++c.n_faces;
        const double ang = front_face_field_angle(f[0], f[1], f[2]);
        if (!std::isfinite(ang)) {
            ++c.n_unmeasured;
            continue;
        }
        if (!(ang > m_offset_params.foldover_angle)) continue;
        ++c.n_turned;
        if (ang > c.worst) {
            c.worst = ang;
            c.worst_at = (m_vertex_attribute[f[0]].m_posf + m_vertex_attribute[f[1]].m_posf +
                          m_vertex_attribute[f[2]].m_posf) /
                         3.;
        }
    }
    return c;
}

const OffsetPotential3D& TopoOffsetTetMesh::potential_for_face(const Tuple& f) const
{
    const size_t ta = f.tid(*this);
    const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
    size_t band = ta;
    if (!cell_is_offset_band(ta) && opp && cell_is_offset_band(opp->tid(*this)))
        band = opp->tid(*this);
    if (m_offset_params.offsets.size() > 1) {
        const auto vs = get_face_vids(f);
        return potential_for_region(place_piece(vs.data(), 3));
    }
    return potential_for_region(band < m_cell_region.size() ? m_cell_region[band] : -1);
}

void TopoOffsetTetMesh::check_no_vertex_on_both_surfaces(const char* when) const
{
    // A vertex on both surfaces is unsatisfiable: at distance 0 from the input complex and
    // required to sit at target_distance from it. The geometry decides, not the flags, which are
    // over-broad. As in 2D.
    std::vector<size_t> both;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (!m_vertex_extra[vid].m_is_on_offset || !m_vertex_extra[vid].m_is_on_input) {
            continue;
        }
        if (input_complex_distance(m_vertex_attribute[vid].m_posf) >
            m_offset_params.envelope_size) {
            continue;
        }
        both.push_back(vid);
    }
    if (both.empty()) {
        return;
    }

    const size_t n_show = std::min<size_t>(both.size(), 8);
    std::string detail;
    for (size_t i = 0; i < n_show; ++i) {
        const size_t vid = both[i];
        const double d = input_complex_distance(m_vertex_attribute[vid].m_posf);
        detail += fmt::format("{}{} (dist to input {:.6g})", i ? ", " : "", vid, d);
    }
    log_and_throw_error(
        "[{}] {} vertices are on BOTH the input complex and the offset surface. Such a vertex is "
        "at distance 0 from the input and is asked to be at target_distance {} from it at the "
        "same time, so the optimization cannot place it and the offset surface through it cannot "
        "converge. This is a construction defect, not an optimization failure. Offending "
        "vertices: {}{}",
        when,
        both.size(),
        m_offset_params.target_distance,
        detail,
        both.size() > n_show ? ", ..." : "");
}

void TopoOffsetTetMesh::build_offset_envelope()
{
    // See m_offset_envelope: the front as the loop left it, a closed manifold surface by now,
    // so it is one triangle set and no face of it is shared with anything else.
    std::vector<Eigen::Vector3i> tris;
    for (const Tuple& f : get_faces()) {
        if (!face_is_offset_surface_live(f)) continue;
        const auto vs = get_face_vids(f);
        tris.emplace_back(int(vs[0]), int(vs[1]), int(vs[2]));
    }
    if (tris.empty()) {
        m_offset_envelope = nullptr;
        logger().warn("\t[offset envelope] no offset-surface faces; the envelope is empty");
        return;
    }

    std::vector<Eigen::Vector3d> verts(vert_capacity());
    for (size_t i = 0; i < vert_capacity(); ++i) {
        verts[i] = m_vertex_attribute[i].m_posf;
    }

    // envelope_size, as init() resolved it: the eps of every held surface's envelope, the offset
    // surface's too (its own key, offset_envelope, went on 2026-10-20).
    // optimize_construction's pass alone holds the front in its own envelope
    // (m_construction_envelope_eps, 0 at every other time): EXPERIMENTAL_post_growth_front_envelope
    // after label growth, half the traced distance before it or without it.
    const bool construction_envelope = m_construction_envelope_eps > 0.;
    const double eps = construction_envelope ? m_construction_envelope_eps
                                             : std::max(m_offset_params.envelope_size, 1e-12);

    m_offset_envelope = std::make_shared<Envelope>(/*exact=*/true);
    m_offset_envelope->init(verts, tris, eps);
    logger().info(
        "\t[offset envelope] built: {} faces, {} (eps {:.6g} = {})",
        tris.size(),
        m_offset_envelope->use_exact ? "EXACT" : "sampled",
        eps,
        construction_envelope
            ? fmt::format("{}, optimize_construction's pass only", m_construction_envelope_name)
            : fmt::format(
                  "envelope_size, {:.4} x the bbox diagonal",
                  m_offset_params.envelope_size_rel));
}

namespace {
/// Cheap existence test for a companion frame; <filesystem> is not used in this component.
bool debug_frame_file_exists(const std::string& p)
{
    std::ifstream f(p);
    return f.good();
}

/// DEBUG_output only. Splice a VTK FieldData string array carrying this frame's pass label into
/// a .vtu paraviewo has just closed, so ParaView can display it per timestep: add an Annotate
/// Attribute Data filter, association Field Data, array frame_label.
///
/// Why splice rather than write it properly: paraviewo's VTUWriter exposes only numeric point
/// and cell fields (Eigen::MatrixXd), with no FieldData and no string support, and it is a
/// third-party dependency outside this component. The .vtu is XML, so the block goes in here.
/// format="ascii" keeps it out of the appended-data section, so the binary offsets paraviewo
/// already wrote stay valid. VTK encodes a string as its character codes, space separated and
/// null terminated, which also makes the label XML-safe whatever it contains.
///
/// The <UnstructuredGrid> anchor sits in the first few hundred bytes, so only the head is held
/// in memory and the body -- tens of megabytes on a large frame -- is streamed through.
bool inject_frame_label(const std::string& path, const std::string& label)
{
    static const std::string anchor = "<UnstructuredGrid>";
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    std::string head(4096, '\0');
    in.read(&head[0], static_cast<std::streamsize>(head.size()));
    head.resize(static_cast<size_t>(in.gcount()));
    const size_t at = head.find(anchor);
    if (at == std::string::npos) return false;
    const size_t cut = at + anchor.size();

    std::string codes;
    for (const char c : label) {
        codes += std::to_string(static_cast<unsigned>(static_cast<unsigned char>(c))) + " ";
    }
    codes += "0";

    const std::string tmp = path + ".lbl";
    {
        std::ofstream out(tmp, std::ios::binary);
        if (!out) return false;
        out.write(head.data(), static_cast<std::streamsize>(cut));
        out << "\n  <FieldData>\n    <Array type=\"String\" Name=\"frame_label\" "
               "NumberOfTuples=\"1\" format=\"ascii\">\n      "
            << codes << "\n    </Array>\n  </FieldData>";
        out.write(head.data() + cut, static_cast<std::streamsize>(head.size() - cut));
        std::vector<char> buf(size_t(1) << 16);
        while (in.read(buf.data(), static_cast<std::streamsize>(buf.size())) || in.gcount() > 0) {
            out.write(buf.data(), in.gcount());
        }
        if (!out) return false;
    }
    in.close();
    if (std::rename(tmp.c_str(), path.c_str()) == 0) return true;
    std::remove(tmp.c_str()); // leave the frame paraviewo wrote rather than a half-named file
    return false;
}
} // namespace

void TopoOffsetTetMesh::append_frame_label(const size_t idx, const std::string& label) const
{
    std::ofstream f(
        m_offset_params.output_path + "_frames.txt",
        idx == 0 ? std::ios::trunc : std::ios::app);
    if (f) f << fmt::format("{:05d}\t{}\n", idx, label);
}

void TopoOffsetTetMesh::write_debug_frame(const std::string& label)
{
    if (!m_params.output_enabled) return;
    const size_t idx = m_debug_seq++;
    append_frame_label(idx, label);
    // The run's first frame empties <output>_energy.txt, as append_frame_label() empties
    // _frames.txt, whether or not that frame writes a line: the frames before the offset potential
    // exists write none. MEASURED 2026-11-29, sphere_convex_out_0.01D: the first line is frame 4,
    // and emptying the file only with frame 0's line left a second run into the same output
    // appending its lines to the first run's (42 lines, frames 4.. twice).
    if (idx == 0) std::ofstream(m_offset_params.output_path + "_energy.txt", std::ios::trunc);
    if (m_offset_potential) {
        // E's two parts at this frame (see global_energy()), one line per frame. Each cell is
        // evaluated on the mesh's threads (diagnostic_parallel_for()) and the sums are taken in
        // get_tets() order on this thread, as energy_parts() does: the same additions in the same
        // order whatever the thread count. MEASURED 2026-11-29, p70565 piece04 offset out by
        // 0.25 dmax with held spheres overlaid, 8 threads: evaluated serially, this loop took
        // 129 s per frame after construction and 968 s after the TetWild pass coarsened the band
        // (30253 band cells, the slowest one 18 s), most of a 17-minute gap between frames; on
        // the threads 16 s and 114 s, both sums bit-identical to the serial loop's in 6 frames.
        const std::vector<Tuple> tets = get_tets();
        std::vector<double> amips_k(tets.size(), 0.), vol_k(tets.size(), 0.);
        std::vector<char> has_band(tets.size(), 0);
        const bool surface = surface_energy();
        diagnostic_parallel_for(tets.size(), kDiagnosticChunk, [&](const size_t b, const size_t e) {
            for (size_t k = b; k < e; ++k) {
                const size_t tid = tets[k].tid(*this);
                const auto vids = oriented_tet_vids(tid);
                const double amips3 = get_quality(tets[k]);
                amips_k[k] = amips3 >= MAX_ENERGY ? MAX_ENERGY
                                                  : band_amips_weight() * vol_amips3(vids, amips3);
                if (surface || !cell_is_offset_band(tid)) continue;
                vol_k[k] = band_cell_term(vids);
                has_band[k] = 1;
            }
        });
        double vol = 0., amips = 0.;
        for (size_t k = 0; k < tets.size(); ++k) {
            amips += amips_k[k];
            if (has_band[k]) vol += vol_k[k];
        }
        // EXPERIMENTAL_band_volume_rule "surface": the offset column is the face term.
        if (surface_energy()) vol = surface_term_total();
        std::ofstream f(m_offset_params.output_path + "_energy.txt", std::ios::app);
        if (f) f << fmt::format("{:05d}\t{}\t{:.17g}\t{:.17g}\n", idx, label, vol, amips);
    }
    const std::string base = m_offset_params.output_path + fmt::format("_{:05d}", idx);
    // The mesh is read here, on the loop's thread; the four files are encoded and written on a
    // background thread from the gathered arrays alone, while the loop goes on. The loop waits
    // only when the previous frame's files are still being written. MEASURED 2026-10-09, cube,
    // 3 turns: writing frames serially was 27% of the wall time at 10 threads (3.2 of 12.0 s) and
    // 10% serial, the writing being serial while the passes are parallel.
    VtuFrame frame = gather_vtu_frame(base);
    m_front_solve_log.clear(); // gathered; the next frame shows the solves after this one
    wait_debug_frame_write();
    if (m_debug_timeline.labels.size() <= idx) m_debug_timeline.labels.resize(idx + 1);
    m_debug_timeline.labels[idx] = label;
    m_debug_frame_write = std::async(
        std::launch::async,
        [frame = std::move(frame),
         timeline = std::move(m_debug_timeline),
         out = m_offset_params.output_path,
         base,
         label,
         idx]() mutable {
            write_vtu_frame(frame);
            // Record what this frame actually wrote, then refresh the ParaView collections.
            // Which companions exist is dimension-specific and some are conditional, so they are
            // discovered from disk rather than hard-coded here.
            for (const char* sfx : {"", "_surf", "_off", "_edge", "_front", "_stencil"}) {
                const std::string p = base + sfx + ".vtu";
                if (!debug_frame_file_exists(p)) continue;
                // The label goes INTO the frame as FieldData, not only into the .pvd: a .pvd
                // DataSet's name= attribute does reach the reader, but as a vtkCharArray, which
                // ParaView's annotation renders as the first character's numeric code rather than
                // the text, and an XML comment is discarded outright. See inject_frame_label().
                inject_frame_label(p, label);
                timeline.pvd_series[sfx].push_back(idx);
            }
            write_debug_pvd(out, timeline);
            return std::move(timeline);
        });
}

void TopoOffsetTetMesh::wait_debug_frame_write()
{
    if (m_debug_frame_write.valid()) m_debug_timeline = m_debug_frame_write.get();
}

void TopoOffsetTetMesh::write_debug_pvd(const std::string& out, const DebugTimeline& timeline)
{
    // DEBUG_output only. ParaView detects a file series only when the frame index sits
    // IMMEDIATELY before the extension. The main frames are <output>_NNNNN.vtu and group fine,
    // but every companion is <output>_NNNNN_off.vtu -- index in the middle, suffix after it --
    // so ParaView opens each companion as its own dataset instead of one time series. A .pvd
    // collection names the files explicitly, which sidesteps the naming rule entirely.
    // Rewritten after EVERY frame, not once at the end: these runs are killed often, and a
    // killed run should still leave a series that opens.
    // file= is resolved relative to the .pvd, so it carries the bare name, not output_path.
    const std::string stem = out.substr(out.find_last_of("/\\") + 1);
    for (const auto& [sfx, idxs] : timeline.pvd_series) {
        if (idxs.size() < 2) continue; // a single frame is not a series
        std::ofstream f(out + (sfx.empty() ? std::string("_main") : sfx) + ".pvd", std::ios::trunc);
        if (!f) continue;
        f << "<?xml version=\"1.0\"?>\n"
             "<VTKFile type=\"Collection\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
             "  <Collection>\n";
        for (const size_t i : idxs) {
            f << fmt::format(
                "    <DataSet timestep=\"{}\" group=\"\" part=\"0\" file=\"{}_{:05d}{}.vtu\"/>",
                i,
                stem,
                i,
                sfx);
            // The frame's label, so the .pvd also says which pass produced each timestep. A
            // label containing "--" would close the XML comment early, so it is left out.
            const std::string lab = i < timeline.labels.size() ? timeline.labels[i] : "";
            if (!lab.empty() && lab.find("--") == std::string::npos) {
                f << fmt::format("  <!-- {} -->", lab);
            }
            f << "\n";
        }
        f << "  </Collection>\n</VTKFile>\n";
    }
}

void TopoOffsetTetMesh::loop_group(const std::array<int, 4>& ops, const std::string& where)
{
    if (!m_offset_params.front_pocket_split) {
        local_operations(ops);
        return;
    }
    // EXPERIMENTAL_front_pocket_split: the same passes, one call for the operation passes and one
    // per smoothing pass, as repulsion_rounds runs its groups. Besides the splits this moves the
    // rounding sweep from after the k-th smoothing pass to after each, and adds each call's energy
    // and time lines.
    if (ops[0] > 0 || ops[1] > 0 || ops[2] > 0) local_operations({{ops[0], ops[1], ops[2], 0}});
    // EXPERIMENTAL_label_cleanup: after the operation passes (none in pre_smooth), before the
    // condition-1 splits of the first smoothing pass. A flip with f = 1 or 2 faces on the other
    // label leaves the cell with all four corners on the front -- a pinned cell, which those
    // splits handle -- and one with f = 3 removes a pinned cell (the flipped cell had all four
    // corners on the front; afterwards three); the smoothing pass then moves the new front in the
    // same turn. Under interleaved_smoothing this is once per group, else once per turn.
    if (m_offset_params.label_cleanup != "off" && (ops[0] > 0 || ops[1] > 0 || ops[2] > 0)) {
        label_cleanup(where);
        // EXPERIMENTAL_star_retreat: after the clean-up, rounds of the retreat splits at held
        // front vertices beyond the level set, the surface cut's splits at the stars the last
        // round listed, and the whole-star retreat (see label_cleanup()), until a round
        // splits, retreats and lists nothing.
        if (m_offset_params.star_retreat && m_offset_params.label_growth) {
            for (int round = 0; round < 8; ++round) {
                const std::string w = fmt::format("{}, star round {}", where, round);
                const std::array<size_t, 3> sp = growth_splits(w, true);
                const std::array<size_t, 3> sc = surface_cut_splits(w);
                if (sp[0] + sp[1] + sp[2] > 0) {
                    logger().info(
                        "\t[retreat splits] {}: {} split at the level set, {} refused, {} at "
                        "an end",
                        w,
                        sp[0],
                        sp[1],
                        sp[2]);
                }
                const size_t f = label_cleanup(w, FlipSide::Star);
                if (sp[0] == 0 && sc[0] == 0 && f == 0 && m_surface_cuts.empty() &&
                    m_retreat_splits.empty())
                    break;
            }
            m_surface_cuts.clear(); // listed in the last round, not split
            m_retreat_splits.clear();
        }
        held_topology_check("label_cleanup");
        // DEBUG_output: the clean-up's own frame, so its flips are seen apart from the condition-1
        // splits and the smoothing pass that follow it.
        if (m_offset_params.debug_output) {
            const std::string name = m_debug_pass_name;
            m_debug_pass_name = "label_cleanup";
            write_optimization_debug_output("debug_label_cleanup");
            m_debug_pass_name = name;
        }
    }
    for (int p = 0; p < ops[3]; ++p) {
        front_pocket_split(fmt::format("{}, before smoothing pass {}", where, p + 1));
        held_topology_check("pocket_split");
        local_operations({{0, 0, 0, 1}});
    }
}

std::vector<std::array<size_t, 3>> TopoOffsetTetMesh::held_faces_outside_at(
    const size_t vid,
    const Vector3d& y) const
{
    // See the declaration.
    std::vector<std::array<size_t, 3>> out;
    const simplex::SimplexCollection surf = get_surface_faces_for_vertex(vid);
    for (const simplex::Face& f : surf.faces()) {
        const auto& fv = f.vertices();
        const size_t fid = std::get<1>(tuple_from_face(fv));
        const std::shared_ptr<Envelope> env =
            smoothing_containment_envelope(vid, fv, m_face_attribute[fid]);
        if (!env) continue;
        std::array<Eigen::Vector3d, 3> tri;
        for (size_t i = 0; i < 3; ++i) tri[i] = fv[i] == vid ? y : m_vertex_attribute[fv[i]].m_posf;
        std::vector<Envelope::TriangleQuery> q{Envelope::TriangleQuery(env.get(), tri)};
        if (Envelope::any_outside(q)) out.push_back({{fv[0], fv[1], fv[2]}});
    }
    return out;
}

void TopoOffsetTetMesh::front_pocket_split(const std::string& where)
{
    // loop_group() calls this only with the key on; the key is tested here too so that the slot
    // alone is a no-op with it off (the unit test drives the slot directly).
    if (!m_offset_params.front_pocket_split || m_tetwild_pass) {
        m_held_split_moves.clear(); // the held-face split has no slot then
        return;
    }
    const auto len2 = [this](const std::array<size_t, 2>& e) {
        return (m_vertex_attribute[e[0]].m_posf - m_vertex_attribute[e[1]].m_posf).squaredNorm();
    };
    // A pinned cell: its corners sorted (it names the cell across the round's splits), the edges
    // to split it on, longest first (ties by vertex ids), and whether all six of its edges, and
    // all four of its faces, are on the offset surface.
    struct Pinned
    {
        std::array<size_t, 4> vids;
        std::vector<std::array<size_t, 2>> edges;
        bool six = false;
        bool four = false;
    };
    // One scan of the live cells. `four_face`: pinned cells with all four faces on the offset
    // surface; `six` and `band`, when given: pinned cells with all six edges on it, and band
    // cells with all four corners on the front.
    const auto scan = [&](size_t& four_face, size_t* six, size_t* band) {
        std::vector<Pinned> out;
        four_face = 0;
        for (const Tuple& t : get_tets()) {
            const size_t tid = t.tid(*this);
            const std::array<size_t, 4> vs = oriented_tet_vids(tid);
            if (!std::all_of(vs.begin(), vs.end(), [this](const size_t v) {
                    return m_vertex_extra[v].m_is_on_offset;
                })) {
                continue;
            }
            if (cell_is_input_complex(tid)) continue;
            // A band cell with all four corners on the front is the mirror case: at the band
            // term's optimum its corners lie on the level set too, so it is the hull of four
            // points on it -- a sliver, flattened outright where the curvature puts that hull on
            // the background's side. Split the same way (an edge on no offset face is inside the
            // band, so its midpoint is off the front); counted apart in the log.
            if (cell_is_offset_band(tid) && band) ++*band;
            Pinned p;
            p.vids = vs;
            std::sort(p.vids.begin(), p.vids.end());
            for (int i = 0; i < 4; ++i) {
                for (int j = i + 1; j < 4; ++j) {
                    const std::array<size_t, 2> e{{p.vids[i], p.vids[j]}};
                    if (!edge_is_offset_surface_live(e[0], e[1])) p.edges.push_back(e);
                }
            }
            if (p.edges.empty()) {
                // All six edges on the offset surface, so every edge midpoint would be on the
                // front. Then split the edges of the cell's faces that are not offset faces,
                // longest first: such a face has its three edges on the offset surface, and
                // splitting one, (a, b) of face (a, b, c), at m makes the edge (m, c), whose
                // faces are the two halves of (a, b, c), between the same two labels as it, and
                // one new face inside each cell that shared it, so it is off the offset surface.
                // Both children of this cell have it, and the next round splits it as above: a
                // vertex off the front at (a + b + 2c) / 4 on that face, a corner of all four of
                // the cell's descendants. That is simplicial_embedding()'s face split, made of
                // the loop's own edge splits; the component's face split hooks are the
                // construction's (they write no m_is_on_offset, no rest, no exact fallback).
                // MEASURED before this (cube_in, target 0.3, 7 turns): 176 such cells over the
                // passes (31 distinct; 102 band, 74 not), every one with exactly three faces on
                // the offset surface, their shared corner on exactly three offset faces and in no
                // other cell of the cell's label -- a cell alone under a front vertex of valence
                // 3 -- and all 176 left unsplit.
                p.six = true;
                if (six) ++*six;
                for (int j = 0; j < 4; ++j) {
                    const Tuple f = tuple_from_face(tid, j);
                    if (face_is_offset_surface_live(f)) continue;
                    const std::array<size_t, 3> fv = get_face_vids(f);
                    for (int i = 0; i < 3; ++i) {
                        const size_t u = fv[i], w = fv[(i + 1) % 3];
                        const std::array<size_t, 2> e{{std::min(u, w), std::max(u, w)}};
                        if (std::find(p.edges.begin(), p.edges.end(), e) == p.edges.end()) {
                            p.edges.push_back(e);
                        }
                    }
                }
                if (p.edges.empty()) {
                    // All four faces on the offset surface: a one-cell component of its label,
                    // with no face to split on. It is split on its longest edge instead (on the
                    // offset surface, so the midpoint m is on the front): the face (m, c, d)
                    // between its two children, c and d its other corners, is not an offset face
                    // and has its three edges on the offset surface, so both children are cells
                    // with all six edges on it, which the next rounds split as above -- a vertex
                    // off the front inside the cell. Before, it was counted and left. MEASURED
                    // then on the 2D twin (TopoOffsetTriMesh::front_pocket_split(); 2026-11-12):
                    // a hole of the band left as one such triangle was flattened by the smoothing
                    // pass after it and stayed flat for the run.
                    p.four = true;
                    ++four_face;
                    for (int i = 0; i < 4; ++i) {
                        for (int j = i + 1; j < 4; ++j) p.edges.push_back({{p.vids[i], p.vids[j]}});
                    }
                }
            }
            std::sort(p.edges.begin(), p.edges.end(), [&](const auto& a, const auto& b) {
                const double la = len2(a), lb = len2(b);
                return la != lb ? la > lb : a < b;
            });
            out.push_back(std::move(p));
        }
        return out;
    };
    // Whether the cell on these sorted corners is still live: an earlier split of the round may
    // have split one of its edges, and so the cell, already.
    const auto alive = [this](const std::array<size_t, 4>& s) {
        for (const size_t tid : get_incident_tids_for_edge(s[0], s[1])) {
            std::array<size_t, 4> vs = oriented_tet_vids(tid);
            std::sort(vs.begin(), vs.end());
            if (vs == s) return true;
        }
        return false;
    };

    // EXPERIMENTAL_front_spanned_split: the spanned edges and faces (see the spec), split each
    // round before the pinned cells, lowest dimension first. A face is listed only when its three
    // edges are on the offset surface; one with an edge off it is split by that edge's split.
    const auto on_front = [this](const size_t v) { return m_vertex_extra[v].m_is_on_offset; };
    const auto off_input = [this](const std::vector<size_t>& tids) {
        return !tids.empty() && std::none_of(tids.begin(), tids.end(), [this](const size_t t) {
            return cell_is_input_complex(t);
        });
    };
    struct SpannedFace
    {
        std::array<size_t, 3> vids; // sorted
        std::vector<std::array<size_t, 2>> edges; // longest first
    };
    const auto scan_spanned = [&](std::vector<std::array<size_t, 2>>& edges,
                                  std::vector<SpannedFace>& faces) {
        edges.clear();
        faces.clear();
        if (!m_offset_params.front_spanned_split) return;
        for (const Tuple& e : get_edges()) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            if (!on_front(a) || !on_front(b) || edge_is_offset_surface_live(a, b)) continue;
            if (!off_input(get_incident_tids_for_edge(a, b))) continue;
            edges.push_back({{std::min(a, b), std::max(a, b)}});
        }
        for (const Tuple& f : get_faces()) {
            std::array<size_t, 3> fv = get_face_vids(f);
            if (!std::all_of(fv.begin(), fv.end(), on_front) || face_is_offset_surface_live(f)) {
                continue;
            }
            if (!edge_is_offset_surface_live(fv[0], fv[1]) ||
                !edge_is_offset_surface_live(fv[1], fv[2]) ||
                !edge_is_offset_surface_live(fv[0], fv[2])) {
                continue;
            }
            std::vector<size_t> tids{f.tid(*this)};
            if (const auto o = f.switch_tetrahedron(*this)) tids.push_back(o->tid(*this));
            if (!off_input(tids)) continue;
            SpannedFace s;
            std::sort(fv.begin(), fv.end());
            s.vids = fv;
            s.edges = {{{fv[0], fv[1]}}, {{fv[1], fv[2]}}, {{fv[0], fv[2]}}};
            std::sort(s.edges.begin(), s.edges.end(), [&](const auto& x, const auto& y) {
                const double lx = len2(x), ly = len2(y);
                return lx != ly ? lx > ly : x < y;
            });
            faces.push_back(std::move(s));
        }
    };
    const auto face_alive = [this](const std::array<size_t, 3>& s) {
        for (const size_t tid : get_incident_tids_for_edge(s[0], s[1])) {
            const std::array<size_t, 4> vs = oriented_tet_vids(tid);
            if (std::find(vs.begin(), vs.end(), s[2]) != vs.end()) return true;
        }
        return false;
    };
    const auto split_one = [this](const std::array<size_t, 2>& e) {
        const Tuple t = tuple_from_edge(e);
        reserve_free_slots(cell_slot_bound(t), 1); // serial: grow rather than refuse
        std::vector<Tuple> new_edges;
        m_pocket_splitting = true; // no longest-edge wait (split_edge_before())
        const bool ok = split_edge(t, new_edges);
        m_pocket_splitting = false;
        return ok;
    };

    // EXPERIMENTAL_settle_mark "vertex_split": the edges the last settled turn listed
    // (settle_refinement_turn()), split here, before the pinned cells, so that the smoothing pass
    // that follows moves the new front vertices in the same turn. Split at the end of the settled
    // turn instead, the next turn's collapse pass undid them before any smoothing had moved them,
    // restoring the geometry at no energy cost: MEASURED (t100033 inward at 0.5 delta_1, 10%, 1
    // thread), 12 of turn 2's 64 split vertices and 1 of turn 3's 44 were where the split put them
    // after the next collapse pass, and the real folds went 0 at turn 5 to 12 at turn 9. An edge
    // this turn's operation passes removed (split, or collapsed with an end, whose tet list the
    // collapse clears) is skipped; the next settled turn tests its faces again. The ids hold: the
    // mesh is consolidated before the settle test, and no vertex is made between it and here.
    if (!m_settle_split_edges.empty()) {
        size_t n_listed = m_settle_split_edges.size(), n_done = 0, n_gone = 0, n_no = 0;
        for (const std::array<size_t, 2>& e : m_settle_split_edges) {
            if (get_incident_tids_for_edge(e[0], e[1]).empty()) {
                ++n_gone;
                continue;
            }
            split_one(e) ? ++n_done : ++n_no;
        }
        m_settle_split_edges.clear();
        logger().info(
            "\t[settle split] {}: of the {} edges the last settled turn listed, split {}, gone "
            "(removed by this turn's operation passes) {}, refused {}",
            where,
            n_listed,
            n_done,
            n_gone,
            n_no);
    }
    // THE HELD-FACE SPLIT (m_held_split_moves, listed by the crossing step): each refused vertex
    // found again by its position, the held faces at it that leave their envelope with it at its
    // refused try asked again now, and their edges at it split here, so that the smoothing pass
    // that follows can make the move. See smooth_after()'s crossing_step().
    if (!m_held_split_moves.empty()) {
        std::set<std::array<std::array<double, 3>, 2>> listed(
            m_held_split_moves.begin(),
            m_held_split_moves.end());
        m_held_split_moves.clear();
        std::map<std::array<double, 3>, size_t> at;
        for (const Tuple& v : get_vertices()) {
            const Vector3d& x = m_vertex_attribute[v.vid(*this)].m_posf;
            at.emplace(std::array<double, 3>{{x[0], x[1], x[2]}}, v.vid(*this));
        }
        std::set<std::array<size_t, 2>> edges;
        size_t n_gone = 0, n_now_inside = 0;
        for (const auto& pm : listed) {
            const auto a = at.find(pm[0]);
            if (a == at.end()) {
                ++n_gone;
                continue;
            }
            const size_t v = a->second;
            const std::vector<std::array<size_t, 3>> fs =
                held_faces_outside_at(v, Vector3d(pm[1][0], pm[1][1], pm[1][2]));
            if (fs.empty()) ++n_now_inside;
            for (const std::array<size_t, 3>& f : fs)
                for (const size_t u : f)
                    if (u != v) edges.insert({{std::min(u, v), std::max(u, v)}});
        }
        size_t n_done = 0, n_no = 0, n_edge_gone = 0;
        for (const std::array<size_t, 2>& e : edges) {
            if (get_incident_tids_for_edge(e[0], e[1]).empty()) {
                ++n_edge_gone; // split already by an earlier split of this pass
                continue;
            }
            split_one(e) ? ++n_done : ++n_no;
        }
        logger().info(
            "\t[held-face split] {}: {} crossing vertices refused for a held face outside its "
            "envelope ({} gone since, {} whose faces fit there now); {} edges at them split, {} "
            "refused by the split, {} split already in this pass",
            where,
            listed.size(),
            n_gone,
            n_now_inside,
            n_done,
            n_no,
            n_edge_gone);
    }
    size_t n_band = 0, n_six = 0, four_face = 0;
    std::vector<Pinned> pinned = scan(four_face, &n_six, &n_band);
    std::vector<std::array<size_t, 2>> sp_edges;
    std::vector<SpannedFace> sp_faces;
    scan_spanned(sp_edges, sp_faces);
    const size_t found = pinned.size(), found_four_face = four_face;
    const size_t found_edges = sp_edges.size(), found_faces = sp_faces.size();
    size_t n_split = 0, n_refused = 0, n_split_edges = 0, n_split_faces = 0;
    const long waits0 = m_split_order_waits.load();
    int rounds = 0;
    bool cap = false;
    while (!pinned.empty() || !sp_edges.empty() || !sp_faces.empty()) {
        if (rounds == kPocketMaxRounds) {
            cap = true;
            break;
        }
        ++rounds;
        size_t split_now = 0;
        for (const std::array<size_t, 2>& e : sp_edges) {
            if (get_incident_tids_for_edge(e[0], e[1]).empty()) continue; // split already
            if (split_one(e)) {
                ++split_now;
                ++n_split_edges;
            } else {
                ++n_refused;
            }
        }
        for (const SpannedFace& s : sp_faces) {
            if (!face_alive(s.vids)) continue;
            for (const std::array<size_t, 2>& e : s.edges) {
                if (split_one(e)) {
                    ++split_now;
                    ++n_split_faces;
                    break;
                }
                ++n_refused;
            }
        }
        for (const Pinned& p : pinned) {
            if (!alive(p.vids)) continue;
            for (const std::array<size_t, 2>& e : p.edges) {
                if (split_one(e)) {
                    ++split_now;
                    break;
                }
                ++n_refused;
            }
        }
        n_split += split_now;
        // Every cell a split of an edge off the offset surface makes has the off-front midpoint
        // as a corner; a split of an edge on it leaves two children with one edge off it (a cell
        // with all six edges there) or with all six edges there and one face off it (a cell with
        // all four faces there). So a rescan finds those children and the cells whose splits
        // were all refused; with none committed it finds the same ones.
        if (split_now == 0) break;
        pinned = scan(four_face, nullptr, nullptr);
        scan_spanned(sp_edges, sp_faces);
    }
    if (cap) {
        logger().warn(
            "\t[pocket split] {}: the cap of {} rounds stopped the rescans with {} pinned cells "
            "left that have an edge to split",
            where,
            kPocketMaxRounds,
            pinned.size());
    }
    const size_t left_six =
        size_t(std::count_if(pinned.begin(), pinned.end(), [](const Pinned& p) { return p.six; }));
    const size_t left_four =
        size_t(std::count_if(pinned.begin(), pinned.end(), [](const Pinned& p) { return p.four; }));
    logger().info(
        "\t[pocket split] {}: pinned cells (outside the input complex, all four corners on the "
        "front) {}, of which {} with all six edges on the offset surface ({} with all four faces "
        "on it) | edges split {} in {} round(s), split attempts refused {} ({} by the "
        "longest-edge order) | left (every split refused, or the cap): {} with all six edges on "
        "the offset surface ({} with all four faces on it), {} with an edge off it | of the "
        "pinned cells found, band cells {}{}",
        where,
        found,
        n_six,
        found_four_face,
        n_split,
        rounds,
        n_refused,
        m_split_order_waits.load() - waits0,
        left_six,
        left_four,
        pinned.size() - left_six,
        n_band,
        m_offset_params.front_spanned_split
            ? fmt::format(
                  " | spanned edges found {}, split {}; spanned faces (three edges on the offset "
                  "surface) found {}, edges split for them {}; left {} edges, {} faces",
                  found_edges,
                  n_split_edges,
                  found_faces,
                  n_split_faces,
                  sp_edges.size(),
                  sp_faces.size())
            : std::string());
}

double TopoOffsetTetMesh::label_flip_surface_change(const size_t tid) const
{
    // See the declaration.
    const int own = m_tet_attribute[tid].label;
    double now = 0., flipped = 0.;
    for (int j = 0; j < 4; ++j) {
        const Tuple ft = tuple_from_face(tid, j);
        const std::optional<Tuple> o = ft.switch_tetrahedron(*this);
        if (!o) continue;
        const int lo = m_tet_attribute[o->tid(*this)].label;
        if (lo == 1) continue;
        const auto fv = get_face_vids(ft);
        const double s = surface_face_term(fv[0], fv[1], fv[2]);
        (lo == own ? flipped : now) += s;
    }
    return flipped - now;
}

bool TopoOffsetTetMesh::held_object_face(const Tuple& f) const
{
    // See the declaration.
    if (!f.switch_tetrahedron(*this)) return true; // the mesh boundary
    const size_t fid = f.fid(*this);
    return m_face_extra[fid].label == 1 || face_is_region(fid);
}

bool TopoOffsetTetMesh::held_object_edge(const size_t a, const size_t b) const
{
    // See the declaration.
    const size_t eid = tuple_from_edge({{a, b}}).eid(*this);
    if (m_edge_attribute[eid].label == 1) return true;
    if (m_track_feature_edges && m_feature_edge_attribute[eid].is_tagged()) return true;
    for (const size_t s : get_incident_tids_for_edge(a, b)) {
        for (int k = 0; k < 4; ++k) {
            const Tuple f = tuple_from_face(s, k);
            const std::array<size_t, 3> fv = get_face_vids(f);
            const bool has_a = fv[0] == a || fv[1] == a || fv[2] == a;
            const bool has_b = fv[0] == b || fv[1] == b || fv[2] == b;
            if (has_a && has_b && held_object_face(f)) return true;
        }
    }
    return false;
}

bool TopoOffsetTetMesh::held_object_vertex(const size_t v) const
{
    // See the declaration.
    if (m_vertex_extra[v].label == 1) return true;
    if (m_track_feature_points &&
        m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT) {
        return true;
    }
    std::vector<size_t> seen; // the other ends of the edges at v already asked
    for (const size_t s : get_one_ring_tids_for_vertex(v)) {
        for (const size_t w : oriented_tet_vids(s)) {
            if (w == v || std::find(seen.begin(), seen.end(), w) != seen.end()) continue;
            seen.push_back(w);
            if (held_object_edge(v, w)) return true;
        }
    }
    return false;
}

std::array<int64_t, 4> TopoOffsetTetMesh::held_topology_signature(
    std::map<std::array<double, 3>, std::array<bool, 2>>* vertex_touch,
    std::array<std::array<int64_t, 4>, 4>* by_kind) const
{
    // See the declaration. The held simplices by sorted corners: the held faces with their edges
    // and corners, the tagged and input-complex edges with their corners, the anchored and
    // input-complex vertices.
    std::map<std::vector<size_t>, size_t> index;
    std::vector<std::vector<size_t>> simplices;
    // the kinds a simplex belongs to: 1 the input complex, 2 the held curves and points, 4 the
    // region boundaries, 8 the box -- a face of a held simplex takes its kind
    std::vector<uint8_t> kinds;
    const auto add = [&](std::vector<size_t> sigma, const uint8_t kind) {
        std::sort(sigma.begin(), sigma.end());
        const auto [it, fresh] = index.emplace(sigma, simplices.size());
        if (fresh) {
            simplices.push_back(sigma);
            kinds.push_back(0);
        }
        kinds[it->second] |= kind;
    };
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        for (int k = 0; k < 4; ++k) {
            const Tuple f = tuple_from_face(tid, k);
            // keep_protected_crossings false: a face whose sides differ only in protected
            // tags is no held object here, as in the label-change types
            if (!held_object_face(f) || protected_only_boundary(f)) continue;
            const std::array<size_t, 3> fv = get_face_vids(f);
            const uint8_t kind = !f.switch_tetrahedron(*this)            ? 8
                                 : m_face_extra[f.fid(*this)].label == 1 ? 1
                                                                         : 4;
            add({fv[0], fv[1], fv[2]}, kind);
            for (int i = 0; i < 3; ++i) {
                add({fv[size_t(i)], fv[size_t((i + 1) % 3)]}, kind);
                add({fv[size_t(i)]}, kind);
            }
        }
        const std::array<size_t, 4> vs = oriented_tet_vids(tid);
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) {
                const size_t eid = tuple_from_edge({{vs[size_t(i)], vs[size_t(j)]}}).eid(*this);
                const uint8_t kind =
                    (m_edge_attribute[eid].label == 1 ? 1 : 0) |
                    (m_track_feature_edges && m_feature_edge_attribute[eid].is_tagged() ? 2 : 0);
                if (kind) {
                    add({vs[size_t(i)], vs[size_t(j)]}, kind);
                    add({vs[size_t(i)]}, kind);
                    add({vs[size_t(j)]}, kind);
                }
            }
        }
        for (const size_t v : vs) {
            const uint8_t kind =
                (m_vertex_extra[v].label == 1 ? 1 : 0) |
                (m_track_feature_points &&
                         m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT
                     ? 2
                     : 0);
            if (kind) add({v}, kind);
        }
    }
    // Each simplex's chambers: its cells, joined across the faces through it that are not held.
    std::vector<std::map<size_t, int>> chamber_of(simplices.size());
    std::vector<std::vector<std::array<bool, 2>>> touched(simplices.size()); // band, non-band
    std::vector<size_t> first(simplices.size() + 1, 0); // element ids: first[i] + chamber
    for (size_t i = 0; i < simplices.size(); ++i) {
        const std::vector<size_t>& sigma = simplices[i];
        std::vector<size_t> star;
        if (sigma.size() == 1) {
            star = get_one_ring_tids_for_vertex(sigma[0]);
        } else {
            for (const size_t c : get_incident_tids_for_edge(sigma[0], sigma[1])) {
                const std::array<size_t, 4> cv = oriented_tet_vids(c);
                if (sigma.size() == 2 || std::find(cv.begin(), cv.end(), sigma[2]) != cv.end()) {
                    star.push_back(c);
                }
            }
        }
        for (const size_t c0 : star) {
            if (chamber_of[i].count(c0)) continue;
            const int k = int(touched[i].size());
            touched[i].push_back({{false, false}});
            std::vector<size_t> stack{c0};
            chamber_of[i][c0] = k;
            while (!stack.empty()) {
                const size_t c = stack.back();
                stack.pop_back();
                const int l = m_tet_attribute[c].label;
                touched[i][size_t(k)][0] = touched[i][size_t(k)][0] || l == 2;
                touched[i][size_t(k)][1] = touched[i][size_t(k)][1] || l == 0;
                for (int j = 0; j < 4; ++j) {
                    const Tuple f = tuple_from_face(c, j);
                    const std::array<size_t, 3> fv = get_face_vids(f);
                    const bool through = std::all_of(sigma.begin(), sigma.end(), [&](size_t x) {
                        return fv[0] == x || fv[1] == x || fv[2] == x;
                    });
                    if (!through || (held_object_face(f) && !protected_only_boundary(f))) continue;
                    const size_t n = f.switch_tetrahedron(*this)->tid(*this);
                    if (chamber_of[i].emplace(n, k).second) stack.push_back(n);
                }
            }
        }
        first[i + 1] = first[i] + touched[i].size();
        if (vertex_touch && sigma.size() == 1) {
            const Vector3d& x = m_vertex_attribute[sigma[0]].m_posf;
            std::array<bool, 2>& t = (*vertex_touch)[{{x[0], x[1], x[2]}}];
            for (const auto& k : touched[i]) {
                t[0] = t[0] || k[0];
                t[1] = t[1] || k[1];
            }
        }
    }
    // Per label: union-find over the touched elements, each joined to its faces' elements (the
    // face's chamber holding the element's cells); components and the Euler characteristic.
    const auto compute = [&](const uint8_t mask) {
        std::array<int64_t, 4> out{};
        for (int label = 0; label < 2; ++label) {
            std::vector<size_t> root(first.back());
            std::iota(root.begin(), root.end(), size_t(0));
            const auto find = [&root](size_t x) {
                while (root[x] != x) x = root[x] = root[root[x]];
                return x;
            };
            int64_t chi = 0;
            for (size_t i = 0; i < simplices.size(); ++i) {
                const std::vector<size_t>& sigma = simplices[i];
                if (!(kinds[i] & mask)) continue;
                for (size_t k = 0; k < touched[i].size(); ++k) {
                    if (!touched[i][k][size_t(label)]) continue;
                    chi += sigma.size() == 2 ? -1 : 1;
                    if (sigma.size() == 1) continue;
                    const size_t c = chamber_of[i].begin()->first; // any cell, then its chamber's
                    size_t cell = c;
                    for (const auto& [tid, kk] : chamber_of[i]) {
                        if (size_t(kk) == k) {
                            cell = tid;
                            break;
                        }
                    }
                    std::vector<std::vector<size_t>> faces;
                    for (size_t a = 0; a < sigma.size(); ++a) {
                        faces.push_back({sigma[a]});
                        for (size_t b = a + 1; b < sigma.size(); ++b) {
                            if (sigma.size() == 3) faces.push_back({sigma[a], sigma[b]});
                        }
                    }
                    for (const std::vector<size_t>& rho : faces) {
                        const auto it = index.find(rho);
                        if (it == index.end()) continue;
                        const size_t r = it->second;
                        if (!(kinds[r] & mask)) continue;
                        const int kr = chamber_of[r].at(cell);
                        if (!touched[r][size_t(kr)][size_t(label)]) continue;
                        root[find(first[i] + k)] = find(first[r] + size_t(kr));
                    }
                }
            }
            int64_t b0 = 0;
            for (size_t i = 0; i < simplices.size(); ++i) {
                if (!(kinds[i] & mask)) continue;
                for (size_t k = 0; k < touched[i].size(); ++k) {
                    if (touched[i][k][size_t(label)] && find(first[i] + k) == first[i] + k) ++b0;
                }
            }
            out[size_t(2 * label)] = b0;
            out[size_t(2 * label + 1)] = chi;
            // DEBUG_held_topology, held curves and points, the band: each component's vertex count
            // and centroid, logged where the topology changed.
            if (mask == 2 && label == 0 && m_offset_params.debug_held_topology) {
                std::map<size_t, std::pair<size_t, Vector3d>> comp;
                for (size_t i = 0; i < simplices.size(); ++i) {
                    if (!(kinds[i] & mask) || simplices[i].size() != 1) continue;
                    for (size_t k = 0; k < touched[i].size(); ++k) {
                        if (!touched[i][k][0]) continue;
                        auto& [n, c] =
                            comp.try_emplace(find(first[i] + k), 0, Vector3d::Zero()).first->second;
                        ++n;
                        c += m_vertex_attribute[simplices[i][0]].m_posf;
                    }
                }
                m_held_curve_counts = {{0, 0}};
                for (size_t i = 0; i < simplices.size(); ++i) {
                    if (kinds[i] & 2) ++m_held_curve_counts[simplices[i].size() == 1 ? 0 : 1];
                }
                m_held_curve_band_components.clear();
                for (const auto& [r, nc] : comp) {
                    m_held_curve_band_components.emplace_back(
                        nc.first,
                        nc.second / double(nc.first));
                }
            }
        }
        return out;
    };
    if (by_kind) {
        for (int k = 0; k < 4; ++k) (*by_kind)[size_t(k)] = compute(uint8_t(1 << k));
    }
    return compute(0xFF);
}

void TopoOffsetTetMesh::held_topology_check(const std::string& pass)
{
    // See the declaration.
    if (!m_offset_params.debug_held_topology) return;
    std::map<std::array<double, 3>, std::array<bool, 2>> touch;
    std::array<std::array<int64_t, 4>, 4> by_kind{};
    const std::array<int64_t, 4> s = held_topology_signature(&touch, &by_kind);
    // Stale order-2 tags: edges still tagged order-2 whose tracked faces no longer make them one
    // (drop_stale_order2_tags() removes such a tag at the next collapse next to it).
    size_t n_stale = 0;
    if (m_track_feature_edges) {
        for (const Tuple& e : get_edges()) {
            const FeatureEdgeAttributes& attr = m_feature_edge_attribute[e.eid(*this)];
            if (!attr.has(FeatureEdgeAttributes::order2)) continue;
            const std::array<size_t, 2> p{{e.vid(*this), e.switch_vertex(*this).vid(*this)}};
            if (!holds_order2_edge(get_num_surface_faces_for_edge(p))) ++n_stale;
        }
    }
    if (!m_held_topology) {
        logger().info(
            "\t[held topology] {}: baseline -- the band touches the held objects in {} "
            "component(s), Euler characteristic {}; the non-band in {}, {} | stale order-2 tags {}",
            pass,
            s[0],
            s[1],
            s[2],
            s[3],
            n_stale);
    } else if (s != *m_held_topology) {
        ++m_held_topology_changes;
        const std::array<int64_t, 4>& o = *m_held_topology;
        logger().warn(
            "\t[held topology] {} (turn {}): the held objects' contact topology changed -- band "
            "{} -> {} component(s), Euler characteristic {} -> {}; non-band {} -> {}, {} -> {} "
            "({} change(s) so far) | stale order-2 tags {} -> {}",
            pass,
            m_round,
            o[0],
            s[0],
            o[1],
            s[1],
            o[2],
            s[2],
            o[3],
            s[3],
            m_held_topology_changes,
            m_held_stale_order2,
            n_stale);
        // Where: the held vertices whose touch changed, matched by position (a collapse moves
        // one vertex onto another, so the survivor keeps a position the map had), and those
        // gone or new.
        size_t n_changed = 0, n_gone = 0, n_new = 0;
        std::string at;
        for (const auto& [x, t] : touch) {
            const auto it = m_held_vertex_touch.find(x);
            if (it == m_held_vertex_touch.end()) {
                ++n_new;
                continue;
            }
            if (it->second == t) continue;
            if (++n_changed <= 6) {
                at += fmt::format(
                    " ({:.4g}, {:.4g}, {:.4g}) band {}->{} non-band {}->{};",
                    x[0],
                    x[1],
                    x[2],
                    int(it->second[0]),
                    int(t[0]),
                    int(it->second[1]),
                    int(t[1]));
            }
        }
        for (const auto& [x, t] : m_held_vertex_touch) n_gone += touch.count(x) ? 0 : 1;
        logger().warn(
            "\t[held topology] {}: {} held vertices changed touch,{} {} gone, {} new",
            pass,
            n_changed,
            at,
            n_gone,
            n_new);
        const char* kind_names[4] = {
            "input complex",
            "curves and points",
            "region boundaries",
            "box"};
        for (int k = 0; k < 4; ++k) {
            const auto& a = m_held_topology_by_kind[size_t(k)];
            const auto& b = by_kind[size_t(k)];
            if (a == b) continue;
            if (k == 1) {
                std::string where;
                for (const auto& [n, c] : m_held_curve_band_components) {
                    where += fmt::format(" {} at ({:.3g}, {:.3g}, {:.3g});", n, c[0], c[1], c[2]);
                }
                logger().warn(
                    "\t[held topology] {}: the band's components on held curves and points, "
                    "vertices and centroid:{} | held curve vertices {} -> {}, edges {} -> {}",
                    pass,
                    where,
                    m_held_curve_counts_before[0],
                    m_held_curve_counts[0],
                    m_held_curve_counts_before[1],
                    m_held_curve_counts[1]);
            }
            logger().warn(
                "\t[held topology] {}: {} -- band {} -> {} component(s), Euler characteristic {} "
                "-> {}; non-band {} -> {}, {} -> {}",
                pass,
                kind_names[k],
                a[0],
                b[0],
                a[1],
                b[1],
                a[2],
                b[2],
                a[3],
                b[3]);
        }
    }
    m_held_topology = s;
    m_held_topology_by_kind = by_kind;
    m_held_curve_counts_before = m_held_curve_counts;
    m_held_stale_order2 = n_stale;
    m_held_vertex_touch = std::move(touch);
}

std::string TopoOffsetTetMesh::held_object_inside_level_set() const
{
    // See the declaration.
    std::vector<char> band_corner(m_vertex_attribute.size(), 0);
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!cell_is_offset_band(tid)) continue;
        for (const size_t v : oriented_tet_vids(tid)) band_corner[v] = 1;
    }
    // The held simplices off the input complex, each under its object's key: the box; the
    // boundary between two tag sets, one per pair; the sheet and the face tags (a held face with
    // one tag set on both sides); the held curves with their anchors.
    struct Simplex
    {
        int key;
        const char* kind;
        std::array<size_t, 3> v; // a curve's edge (a, b, b), an anchor (v, v, v)
        int n;
        std::array<long, 2> cells{{-1, -1}}; // a face's
    };
    std::vector<Simplex> simplices;
    std::map<std::string, int> keys;
    const auto key_of = [&](const std::string& k) {
        return keys.emplace(k, int(keys.size())).first->second;
    };
    const auto tag_string = [](const CellTag& g) {
        std::string r;
        for (const int64_t x : g) r += std::to_string(x) + ",";
        return r;
    };
    for (const Tuple& f : get_faces()) {
        if (!held_object_face(f)) continue;
        const size_t fid = f.fid(*this);
        if (m_face_extra[fid].label == 1 || protected_only_boundary(f)) continue;
        const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
        const auto fv = get_face_vids(f);
        if (!opp) {
            simplices.push_back(
                {key_of("box"), "the box", {{fv[0], fv[1], fv[2]}}, 3, {{long(f.tid(*this)), -1}}});
            continue;
        }
        std::string a = tag_string(m_tet_attribute[f.tid(*this)].tag);
        std::string b = tag_string(m_tet_attribute[opp->tid(*this)].tag);
        const std::array<long, 2> cells{{long(f.tid(*this)), long(opp->tid(*this))}};
        if (a == b) {
            simplices.push_back(
                {key_of("sheet"),
                 "a sheet or face-tag surface",
                 {{fv[0], fv[1], fv[2]}},
                 3,
                 cells});
            continue;
        }
        if (b < a) std::swap(a, b);
        simplices.push_back(
            {key_of("region " + a + "|" + b),
             "a region boundary",
             {{fv[0], fv[1], fv[2]}},
             3,
             cells});
    }
    if (m_track_feature_edges) {
        for (const Tuple& e : get_edges()) {
            const size_t eid = e.eid(*this);
            if (m_edge_attribute[eid].label == 1 ||
                !m_feature_edge_attribute[eid].has(FeatureEdgeAttributes::feature)) {
                continue;
            }
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            simplices.push_back({key_of("curve"), "a held curve", {{a, b, b}}, 2});
        }
    }
    if (m_track_feature_points) {
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (m_vertex_extra[v].label == 1 ||
                m_feature_point_attribute[v].m_feature_point_id == NO_FEATURE_POINT) {
                continue;
            }
            simplices.push_back(
                {key_of("curve"),
                 "an anchored point (an input point, a curve end or a junction)",
                 {{v, v, v}},
                 1});
        }
    }
    // Each object's connected parts, by their shared corners (union-find per key).
    std::map<std::pair<int, size_t>, size_t> node;
    std::vector<size_t> parent;
    const auto id = [&](const int key, const size_t v) {
        const auto [it, fresh] = node.emplace(std::make_pair(key, v), parent.size());
        if (fresh) parent.push_back(parent.size());
        return it->second;
    };
    const auto root = [&](size_t x) {
        while (parent[x] != x) x = parent[x] = parent[parent[x]];
        return x;
    };
    for (const Simplex& sx : simplices) {
        const size_t r0 = id(sx.key, sx.v[0]);
        for (int k = 1; k < sx.n; ++k) {
            const size_t r = root(id(sx.key, sx.v[size_t(k)])), q = root(r0);
            if (r != q) parent[r] = q;
        }
    }
    std::vector<char> touched(parent.size(), 0);
    for (const auto& [kv, x] : node) {
        if (band_corner[kv.second]) touched[root(x)] = 1;
    }
    // Per piece, the deepest point of an untouched part inside its level set, against front_conv:
    // d is 1-Lipschitz, so a simplex whose largest corner distance less its longest edge is at
    // least delta - front_conv is not deeper, and only the others are asked the exact minimum.
    const bool several = m_offset_params.offsets.size() > 1;
    const size_t n_pieces = several ? m_region_offset.size() : 1;
    double worst = 0.;
    std::string where;
    for (const Simplex& sx : simplices) {
        if (touched[root(node.at({sx.key, sx.v[0]}))]) continue;
        std::array<Vector3d, 3> p;
        double L = 0.;
        for (int k = 0; k < 3; ++k) p[size_t(k)] = m_vertex_attribute[sx.v[size_t(k)]].m_posf;
        for (int k = 0; k < 3; ++k) L = std::max(L, (p[size_t(k)] - p[size_t((k + 1) % 3)]).norm());
        for (size_t i = 0; i < n_pieces; ++i) {
            const int piece = several ? int(i) : -1;
            const double delta = region_delta(piece), fc = front_conv_of(piece);
            const Envelope& env = *envelope_for(piece);
            double dmax = 0.;
            for (const Vector3d& q : p) {
                dmax = std::max(
                    dmax,
                    env.primitive_distance(nearest_primitive(env, m_input_complex_pad, q), q));
            }
            if (!(dmax - L < delta - fc)) continue;
            const double depth =
                delta - min_triangle_distance(env, m_input_complex_pad, p[0], p[1], p[2]);
            if (!(depth > fc) || !(depth / fc > worst)) continue;
            // On the side its piece's entry grows on: a cell at it off the band and not off that
            // side (cell_off_offset_side(); an In entry's band stays inside its selection).
            std::vector<size_t> cells;
            if (sx.n == 3) {
                for (const long c : sx.cells)
                    if (c >= 0) cells.push_back(size_t(c));
            } else if (sx.n == 2) {
                cells = get_incident_tids_for_edge(sx.v[0], sx.v[1]);
            } else {
                cells = get_one_ring_tids_for_vertex(sx.v[0]);
            }
            if (std::all_of(cells.begin(), cells.end(), [&](const size_t c) {
                    return cell_off_offset_side(c, piece);
                })) {
                continue;
            }
            worst = depth / fc;
            const Vector3d c = (p[0] + p[1] + p[2]) / 3.;
            where = fmt::format(
                "{} at ({:.4g}, {:.4g}, {:.4g}), which the band does not touch, lies {:.4g} inside "
                "the level set{}, more than front_conv {:.4g}",
                sx.kind,
                c[0],
                c[1],
                c[2],
                depth,
                several ? fmt::format(" of offsets[{}]", m_region_offset[i]) : std::string(),
                fc);
        }
    }
    return where;
}

void TopoOffsetTetMesh::check_level_set_reachable(const std::string& when)
{
    // See the declaration.
    std::string why;
    if (m_unreachable_cells > 0) {
        why = fmt::format(
            "the label clean-up keeps {} non-band cell(s) wholly inside the level set out of the "
            "band, the first at {}",
            m_unreachable_cells,
            m_unreachable_where);
    } else {
        why = held_object_inside_level_set();
    }
    if (why.empty()) return;
    const std::string msg = fmt::format(
        "[held objects] {}: the level set is out of reach without the band touching a held object "
        "it did not touch as constructed -- {} (throw_on_unreachable_level_set false warns and "
        "goes on)",
        when,
        why);
    if (m_offset_params.throw_on_unreachable_level_set) log_and_throw_error("{}", msg);
    logger().warn("\t{}", msg);
}

bool TopoOffsetTetMesh::protected_only_boundary(const Tuple& f) const
{
    // See the declaration.
    if (m_offset_params.keep_protected_crossings) return false;
    const std::optional<Tuple> o = f.switch_tetrahedron(*this);
    if (!o) return false;
    const CellTag& a = m_tet_attribute[f.tid(*this)].tag;
    const CellTag& b = m_tet_attribute[o->tid(*this)].tag;
    return a != b && m_offset_params.topology_tags(a) == m_offset_params.topology_tags(b);
}

std::string TopoOffsetTetMesh::held_face_key(const Tuple& f) const
{
    // See the declaration.
    const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
    if (!opp) return "box";
    const auto tag_string = [](const CellTag& g) {
        std::string r;
        for (const int64_t x : g) r += std::to_string(x) + ",";
        return r;
    };
    std::string a = tag_string(m_tet_attribute[f.tid(*this)].tag);
    std::string b = tag_string(m_tet_attribute[opp->tid(*this)].tag);
    if (a == b) return "sheet";
    if (b < a) std::swap(a, b);
    return "region " + a + "|" + b;
}

std::vector<size_t> TopoOffsetTetMesh::held_face_parts(
    const std::vector<Tuple>& faces,
    const std::vector<int>& keys) const
{
    // See the declaration.
    std::map<std::array<size_t, 2>, std::vector<size_t>> at_edge;
    for (size_t i = 0; i < faces.size(); ++i) {
        const auto fv = get_face_vids(faces[i]);
        for (int k = 0; k < 3; ++k) {
            std::array<size_t, 2> e{{fv[size_t(k)], fv[size_t((k + 1) % 3)]}};
            if (e[1] < e[0]) std::swap(e[0], e[1]);
            at_edge[e].push_back(i);
        }
    }
    std::vector<size_t> parent(faces.size());
    std::iota(parent.begin(), parent.end(), size_t(0));
    const auto root = [&](size_t x) {
        while (parent[x] != x) x = parent[x] = parent[parent[x]];
        return x;
    };
    for (const auto& [e, fs] : at_edge) {
        if (fs.size() != 2 || keys[fs[0]] < 0 || keys[fs[0]] != keys[fs[1]]) continue;
        if (m_edge_attribute[tuple_from_edge(e).eid(*this)].label == 1) continue;
        const size_t a = root(fs[0]), b = root(fs[1]);
        if (a != b) parent[a] = b;
    }
    std::vector<size_t> part(faces.size());
    std::map<size_t, size_t> number;
    for (size_t i = 0; i < faces.size(); ++i) {
        part[i] = number.emplace(root(i), number.size()).first->second;
    }
    return part;
}

void TopoOffsetTetMesh::record_held_patches()
{
    // See the declaration.
    std::vector<Tuple> faces;
    std::vector<std::string> keys;
    std::vector<int> key_ids;
    std::map<std::string, int> ids;
    for (const Tuple& f : get_faces()) {
        if (!held_object_face(f) || m_face_extra[f.fid(*this)].label == 1 ||
            protected_only_boundary(f))
            continue;
        faces.push_back(f);
        keys.push_back(held_face_key(f));
        key_ids.push_back(ids.emplace(keys.back(), int(ids.size())).first->second);
    }
    const std::vector<size_t> part = held_face_parts(faces, key_ids);
    m_held_patches.clear();
    for (size_t i = 0; i < faces.size(); ++i) {
        if (part[i] >= m_held_patches.size()) m_held_patches.resize(part[i] + 1);
        HeldPatch& P = m_held_patches[part[i]];
        P.key = keys[i];
        const auto fv = get_face_vids(faces[i]);
        P.tris.push_back(
            {{m_vertex_attribute[fv[0]].m_posf,
              m_vertex_attribute[fv[1]].m_posf,
              m_vertex_attribute[fv[2]].m_posf}});
    }
    logger().info(
        "\t[held patches] {} held faces off the input complex in {} patch(es), the parts between "
        "the curves where a held surface meets another or the input",
        faces.size(),
        m_held_patches.size());
}

std::string TopoOffsetTetMesh::held_patch_out_of_reach() const
{
    // See check_held_patches_reachable().
    if (m_held_patches.empty()) return {};
    constexpr double inf = std::numeric_limits<double>::infinity();
    const auto pos = [&](const size_t v) -> const Vector3d& {
        return m_vertex_attribute[v].m_posf;
    };
    const auto kind_of = [](const std::string& key) {
        return key == "box"     ? "the box"
               : key == "sheet" ? "a sheet or face-tag surface"
                                : "a region boundary";
    };
    // The held faces off the input complex now: an uncovered one (no band cell on either side)
    // under its key, a covered one under none, so that an uncovered piece also ends where a
    // covered face meets it.
    std::vector<Tuple> faces;
    std::vector<std::string> keys;
    std::vector<int> key_ids;
    std::map<std::string, int> ids;
    for (const Tuple& f : get_faces()) {
        if (!held_object_face(f) || m_face_extra[f.fid(*this)].label == 1 ||
            protected_only_boundary(f))
            continue;
        const std::optional<Tuple> o = f.switch_tetrahedron(*this);
        const bool covered =
            cell_is_offset_band(f.tid(*this)) || (o && cell_is_offset_band(o->tid(*this)));
        faces.push_back(f);
        keys.push_back(covered ? std::string() : held_face_key(f));
        key_ids.push_back(covered ? -1 : ids.emplace(keys.back(), int(ids.size())).first->second);
    }
    const std::vector<size_t> part = held_face_parts(faces, key_ids);
    std::vector<std::vector<size_t>> uncovered;
    for (size_t i = 0; i < faces.size(); ++i) {
        if (key_ids[i] < 0) continue;
        if (part[i] >= uncovered.size()) uncovered.resize(part[i] + 1);
        uncovered[part[i]].push_back(i);
    }
    const auto centroid = [&](const std::array<size_t, 3>& fv) {
        return Vector3d((pos(fv[0]) + pos(fv[1]) + pos(fv[2])) / 3.);
    };
    // Every patch's triangles in one query engine (eps 0: the BVH and the per-primitive queries
    // alone), each triangle's patch beside it; `pad` is input_pad()'s rounding allowance of them.
    std::vector<Eigen::Vector3d> V;
    std::vector<Eigen::Vector3i> F;
    std::vector<size_t> tri_patch;
    Vector3d lo = Vector3d::Constant(inf), hi = Vector3d::Constant(-inf);
    for (size_t p = 0; p < m_held_patches.size(); ++p) {
        for (const auto& t : m_held_patches[p].tris) {
            const int n = int(V.size());
            for (const Vector3d& q : t) {
                V.push_back(q);
                lo = lo.cwiseMin(q);
                hi = hi.cwiseMax(q);
            }
            F.emplace_back(n, n + 1, n + 2);
            tri_patch.push_back(p);
        }
    }
    Envelope patches;
    patches.use_exact = true;
    patches.init(V, F, 0.);
    const double pad = 1e-9 * std::max((hi - lo).norm(), 1e-300);
    const double eps = m_envelope_eps;
    // Per patch within 2 eps of c, its distance from c: a triangle that near meets c's box grown
    // by 2 eps, padded for rounding, so every such patch is listed.
    const auto patches_near = [&](const Vector3d& c) {
        std::map<size_t, double> near_patches; // not `near`: <windows.h> defines it empty
        std::vector<int64_t> listed;
        const Vector3d r = Vector3d::Constant(2. * eps + pad);
        const Vector3d box_lo = c - r, box_hi = c + r;
        patches.primitives_in_box(box_lo, box_hi, listed);
        for (const int64_t t : listed) {
            const double d = patches.primitive_distance(t, c);
            const auto [it, fresh] = near_patches.emplace(tri_patch[size_t(t)], d);
            if (!fresh) it->second = std::min(it->second, d);
        }
        return near_patches;
    };
    // THE GUARD: point c (a face's centroid) is on patch p iff p is the nearest patch of `key`
    // (of any key: null), within the envelope size eps of c, and every other patch of that key
    // is more than 2 eps from c; otherwise c is on no patch. A face of a held surface lies in its
    // envelope, eps around the input's held faces, so eps admits it; a second patch within 2 eps
    // means c is near the curve where two patches meet, or the two run that close, and which one
    // c is on is not decided by geometry: such a face, and its whole piece, is skipped (no fire).
    const auto patch_at = [&](const Vector3d& c, const std::string* key) -> long {
        const std::map<size_t, double> near_patches = patches_near(c);
        long best = -1;
        double best_d = inf;
        for (const auto& [p, d] : near_patches) {
            if (key && m_held_patches[p].key != *key) continue;
            if (d < best_d) {
                best = long(p);
                best_d = d;
            }
        }
        if (best < 0 || !(best_d <= eps)) return -1;
        for (const auto& [p, d] : near_patches) {
            if (long(p) == best || (key && m_held_patches[p].key != *key)) continue;
            if (!(d > 2. * eps)) return -1;
        }
        return best;
    };
    const bool several = m_offset_params.offsets.size() > 1;
    const size_t n_pieces = several ? m_region_offset.size() : 1;
    const double ipad = m_input_complex_pad;
    // Per patch and piece, an upper bound of d over the patch while it is below delta -
    // front_conv, else infinity: per triangle the smaller of two upper bounds of d on it, widened
    // by the rounding allowance -- the least corner distance plus the longest edge (d is
    // 1-Lipschitz), and min_max_corner_distance() (min over the input's primitives P of the max of
    // d_P at the corners: d <= d_P, and d_P is convex). The second is exact where one primitive is
    // nearest over the whole triangle: MEASURED (held-patch-out-of-reach-3d, s one cube against
    // a), the first alone bounded s's patch by 0.6036 where d's max is 0.25, so the check was
    // silent for targets 0.28-0.67 that are out of reach. A triangle at or above the bar ends the
    // scan, so a large patch is rejected at its first triangle that far out.
    std::map<std::pair<size_t, size_t>, double> upper;
    const auto patch_upper = [&](const size_t p, const size_t i) {
        const auto found = upper.find({p, i});
        if (found != upper.end()) return found->second;
        const int piece = several ? int(i) : -1;
        const double bar = region_delta(piece) - front_conv_of(piece);
        const Envelope& env = *envelope_for(piece);
        double u = 0.;
        for (const auto& t : m_held_patches[p].tris) {
            double least = inf, L = 0.;
            for (int k = 0; k < 3; ++k) {
                const Vector3d& q = t[size_t(k)];
                least = std::min(least, env.primitive_distance(nearest_primitive(env, ipad, q), q));
                L = std::max(L, (q - t[size_t((k + 1) % 3)]).norm());
            }
            const double corners = min_max_corner_distance(env, ipad, t.data(), 3);
            u = std::max(u, std::min(least + L, corners) + ipad);
            if (!(u < bar)) {
                u = inf;
                break;
            }
        }
        upper.emplace(std::make_pair(p, i), u);
        return u;
    };
    // An uncovered piece on a patch wholly inside a piece's level set by more than front_conv, on
    // the side its entry grows on (a cell at the piece's first face not off that side, as
    // held_object_inside_level_set() asks). Every face of the piece must be on the patch: a
    // piece reaching past the patch's curves could retreat across them.
    double worst = 0.;
    std::string where;
    size_t n_on_patch = 0;
    for (const std::vector<size_t>& U : uncovered) {
        if (U.empty()) continue;
        const std::string& key = keys[U[0]];
        const Tuple& f0 = faces[U[0]];
        const Vector3d c0 = centroid(get_face_vids(f0));
        const long p = patch_at(c0, &key);
        if (p < 0) continue;
        ++n_on_patch;
        const std::optional<Tuple> o0 = f0.switch_tetrahedron(*this);
        double depth = 0., depth_fc = 0., bound = 0., delta_at = 0., fc_at = 0.;
        size_t at = 0;
        for (size_t i = 0; i < n_pieces; ++i) {
            const int piece = several ? int(i) : -1;
            const double u = patch_upper(size_t(p), i);
            if (!(u < inf)) continue;
            if (cell_off_offset_side(f0.tid(*this), piece) &&
                (!o0 || cell_off_offset_side(o0->tid(*this), piece))) {
                continue;
            }
            const double delta = region_delta(piece), fc = front_conv_of(piece);
            if (!((delta - u) / fc > depth_fc)) continue;
            depth = delta - u;
            depth_fc = depth / fc;
            bound = u;
            delta_at = delta;
            fc_at = fc;
            at = i;
        }
        if (!(depth_fc > worst)) continue;
        if (!std::all_of(U.begin(), U.end(), [&](const size_t j) {
                return patch_at(centroid(get_face_vids(faces[j])), &key) == p;
            })) {
            continue;
        }
        worst = depth_fc;
        where = fmt::format(
            "{} at ({:.4g}, {:.4g}, {:.4g}) has a piece the band does not cover ({} face(s) "
            "between two non-band cells) on a patch of it -- a part between the curves where it "
            "meets another held surface or the input -- that lies wholly more than front_conv "
            "{:.4g} inside the level set{} (d at most {:.4g} on it, target {:.4g}): the band must "
            "cover the patch, and the piece cannot vanish",
            kind_of(key),
            c0[0],
            c0[1],
            c0[2],
            U.size(),
            fc_at,
            several ? fmt::format(" of offsets[{}]", m_region_offset[at]) : std::string(),
            bound,
            delta_at);
    }
    if (!where.empty()) return where;
    // The mirror: a patch the band covers that lies wholly more than front_conv beyond every
    // piece's level set. Covered, every input vertex of the patch is a corner of a covered face,
    // so a band vertex (the construction and growth only split; a vertex the repulsion moved is
    // not found, and its patch is skipped): the cheap test first.
    std::set<std::array<double, 3>> band_vertex;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!cell_is_offset_band(tid)) continue;
        for (const size_t v : oriented_tet_vids(tid)) {
            band_vertex.insert({{pos(v)[0], pos(v)[1], pos(v)[2]}});
        }
    }
    size_t n_beyond = 0;
    for (size_t p = 0; p < m_held_patches.size(); ++p) {
        const HeldPatch& P = m_held_patches[p];
        bool all_band = true;
        for (const auto& t : P.tris) {
            for (const Vector3d& q : t)
                all_band = all_band && band_vertex.count({{q[0], q[1], q[2]}});
        }
        if (!all_band) continue;
        // Beyond: the exact min of d over each triangle (min_triangle_distance()), less the
        // rounding allowance, more than front_conv beyond each piece's target.
        bool beyond = true;
        double margin = inf, dmin = 0., delta_at = 0., fc_at = 0.;
        for (size_t i = 0; i < n_pieces && beyond; ++i) {
            const int piece = several ? int(i) : -1;
            const double delta = region_delta(piece), fc = front_conv_of(piece);
            const Envelope& env = *envelope_for(piece);
            double lo_d = inf;
            for (const auto& t : P.tris) {
                lo_d = std::min(lo_d, min_triangle_distance(env, ipad, t[0], t[1], t[2]) - ipad);
                if (!(lo_d - delta > fc)) break;
            }
            beyond = lo_d - delta > fc;
            if (beyond && (lo_d - delta) / fc < margin) {
                margin = (lo_d - delta) / fc;
                dmin = lo_d;
                delta_at = delta;
                fc_at = fc;
            }
        }
        if (!beyond) continue;
        ++n_beyond;
        Vector3d plo = Vector3d::Constant(inf), phi = Vector3d::Constant(-inf);
        for (const auto& t : P.tris) {
            for (const Vector3d& q : t) {
                plo = plo.cwiseMin(q);
                phi = phi.cwiseMax(q);
            }
        }
        const Vector3d grow = Vector3d::Constant(2. * eps + pad);
        plo -= grow;
        phi += grow;
        const auto in_box = [&](const Vector3d& c) {
            return (c.array() >= plo.array()).all() && (c.array() <= phi.array()).all();
        };
        const auto within = [&](const Vector3d& c, const double r) {
            const std::map<size_t, double> near_patches = patches_near(c);
            const auto it = near_patches.find(p);
            return it != near_patches.end() && !(it->second > r);
        };
        // Covered: no face with no band cell on either side within 2 eps of the patch, held or
        // not (a face the band left after covering it may have been untracked), and some face
        // between a band cell and another with a different tag set (or the box) on it, every
        // corner within eps and its centroid on the patch: there the patch is still a held
        // surface the band covers, else the band covers it from both sides and nothing holds it.
        bool open = false, held = false;
        for (const Tuple& f : get_faces()) {
            const auto fv = get_face_vids(f);
            const Vector3d c = centroid(fv);
            if (!in_box(c)) continue;
            const std::optional<Tuple> o = f.switch_tetrahedron(*this);
            const bool a = cell_is_offset_band(f.tid(*this));
            const bool b = o && cell_is_offset_band(o->tid(*this));
            if (!a && !b) {
                if (within(c, 2. * eps)) {
                    open = true;
                    break;
                }
                continue;
            }
            if (held || a == b) continue;
            if (o && m_tet_attribute[f.tid(*this)].tag == m_tet_attribute[o->tid(*this)].tag) {
                continue;
            }
            held = within(pos(fv[0]), eps) && within(pos(fv[1]), eps) && within(pos(fv[2]), eps) &&
                   patch_at(c, nullptr) == long(p);
        }
        if (open || !held) continue;
        const Vector3d c = (P.tris[0][0] + P.tris[0][1] + P.tris[0][2]) / 3.;
        return fmt::format(
            "{} at ({:.4g}, {:.4g}, {:.4g}) has a patch -- a part between the curves where it "
            "meets another held surface or the input -- that the band covers and that lies wholly "
            "more than front_conv {:.4g} beyond the level set{} (d at least {:.4g} on it, target "
            "{:.4g}): the band cannot leave it without opening a hole",
            kind_of(P.key),
            c[0],
            c[1],
            c[2],
            fc_at,
            several ? " of every entry" : "",
            dmin,
            delta_at);
    }
    logger().info(
        "\t[held patches] after construction: {} uncovered piece(s) of held surfaces, {} of them "
        "on a patch, none on one wholly inside the level set; {} patch(es) wholly beyond it with "
        "every vertex on the band, none covered",
        std::count_if(
            uncovered.begin(),
            uncovered.end(),
            [](const std::vector<size_t>& U) { return !U.empty(); }),
        n_on_patch,
        n_beyond);
    return {};
}

void TopoOffsetTetMesh::check_held_patches_reachable()
{
    // See the declaration. The message family of check_level_set_reachable().
    const std::string why = held_patch_out_of_reach();
    if (why.empty()) return;
    const std::string msg = fmt::format(
        "[held objects] after construction: the level set is out of reach without changing the "
        "band's topology on a held surface -- {} (throw_on_unreachable_level_set false warns and "
        "goes on)",
        why);
    if (m_offset_params.throw_on_unreachable_level_set) log_and_throw_error("{}", msg);
    logger().warn("\t{}", msg);
}

size_t TopoOffsetTetMesh::label_cleanup(const std::string& where, const FlipSide side)
{
    // EXPERIMENTAL_label_cleanup (see the spec and the declaration). MEASURED before it (cube_in,
    // target 0.45, 5% tolerance, 30-run batches): some runs end with thin non-band cells left
    // beyond the level set -- one with 117 such cells reaching 5.6 tolerances out -- where E is
    // 1.2e-7 above its optimum against a settle bar of 3.5e-5, so nothing removes them.
    // Label growth (FlipSide::Corners, label_growth()) runs whatever the key says, under its own
    // side rule; the key picks the clean-up's. As 2D.
    // EXPERIMENTAL_star_retreat (FlipSide::Star): no single-cell flips; the whole-star retreat
    // alone.
    const bool star_side = side == FlipSide::Star;
    const bool growth_rule = side == FlipSide::Corners;
    const std::string mode = side == FlipSide::Corners ? "label_growth"
                             : star_side               ? "star retreat"
                                                       : m_offset_params.label_cleanup;
    if (!growth_rule && (mode == "off" || m_tetwild_pass)) return 0;
    if (star_side && m_tetwild_pass) return 0;
    const bool tips = !growth_rule && mode == "one_sided_tips";
    const bool at_target = !growth_rule && mode == "one_sided_at_target";
    // "energy_decrease" (2026-10-28, Spencer: "if adding/removing the tet from/into the band is
    // topologically allowed, and doing so decreases the global offset surface energy ... do so.
    // Do not require the corners to be at target already"): under EXPERIMENTAL_band_volume_rule
    // "surface" only (Parameters refuses it otherwise). No side test, no corner gate: every cell
    // with a front face whose flip strictly lowers the face term of its four faces (see
    // wants_flip()), eligible and topologically allowed, flips; a cell may flip again in a later
    // pass, every flip strictly lowering E.
    const bool energy_decrease = !growth_rule && mode == "energy_decrease";
    // one_sided reads d through the exact integral's searches (init_offset_potential() builds it).
    if (!m_band_exact && !energy_decrease) {
        log_and_throw_error(
            "EXPERIMENTAL_label_cleanup \"one_sided\" reads the distance to the input through the "
            "exact band integral, which this run did not build: it needs "
            "EXPERIMENTAL_band_volume_rule \"exact\", \"front_flux\" or \"surface\", "
            "EXPERIMENTAL_settle_mark \"max\", or DEBUG_output");
    }
    const auto label_of = [this](const size_t tid) { return m_tet_attribute[tid].label; };

    // A cell with a front face: one shared with a cell of the other of the two labels, band (2)
    // and non-band (0), neither of them the input complex (1).
    const auto has_front_face = [&](const size_t tid) {
        const int l = label_of(tid);
        if (l == 1) return false;
        for (int j = 0; j < 4; ++j) {
            const std::optional<Tuple> o = tuple_from_face(tid, j).switch_tetrahedron(*this);
            if (o && label_of(o->tid(*this)) != 1 && label_of(o->tid(*this)) != l) return true;
        }
        return false;
    };

    // THE SIDE TEST: whether t's own corners put it on the other label's side. It reads nothing
    // the clean-up changes (no vertex moves), so a cell's answer is the same in every pass and a
    // flipped cell is never asked to flip back: a cell flips at most once, and the passes end.
    //   one_sided: non-band -> band iff U(t) < delta, U = ExactBandIntegral::distance_bound(), the
    //     min over input triangles P of the max of d_P over t's corners, an upper bound of d on t
    //     (d <= d_P, d_P convex), so d < delta on all of t. band -> non-band iff L(t) > delta,
    //     L = d(c) - max_k |v_k - c|, c the centroid: a lower bound of d on t (d is 1-Lipschitz,
    //     and the point of t farthest from c is a corner). L <= d <= U: the two exclude each other.
    //   one_sided_tips: one_sided, and also a TIP -- a cell with three faces on the other label
    //     whose four corners are all within front_conv of the level set -- flips iff that strictly
    //     lowers E. A cell that is not plastic (no eligible cell is, see below) has tet_energy() =
    //     cell_energy(): the AMIPS term (w / s^3) vol A^3, from its corners and quality alone, plus
    //     band_cell_term() when it is band (the repulsion term is 0 in the loop: no
    //     m_repulsion_potential). Every other cell's energy reads its own corners and label. So the
    //     flip changes E by exactly +b(t) (to band) or -b(t) (to non-band): non-band -> band iff
    //     b(t) < 0, band -> non-band iff b(t) > 0. A cell at MAX_ENERGY is MAX_ENERGY under either
    //     label, and no flip lowers E there. MEASURED (cube_in 0.45, 5%, 30 runs, 8 threads,
    //     damping off): one_sided left 9 runs exiting with a real fold, each a blade of flat
    //     non-band cells reaching up to 0.07 front_conv INTO the target, so not wholly outside; and
    //     the stuck blade of t8_cap60_r18 (damping 1.0) is, when the operation passes end, one
    //     non-band cell with three front faces, corners at -0.06, -0.01, -0.84, -0.001 front_conv,
    //     b(t) = -0.22 front_conv x its volume. A cell with a corner beyond front_conv -- every
    //     coarse cell while the front travels -- is never a tip, so this cannot empty a region the
    //     way flipping every candidate by the sign of b(t) did ("energy", removed 2026-10-26: 7 of
    //     30 runs left with one flat non-band cell). It reads the neighbours' labels, so the passes
    //     still end: a tip flip agrees with the sign of b(t), and so does every one_sided flip (d <
    //     delta on all of t gives b < 0; d > delta gives b > 0), so no flip of either kind can undo
    //     one.
    //   one_sided_at_target: one_sided, and also any cell with a front face (1, 2 or 3 faces on
    //     the other label) whose four corners are all within front_conv of the level set, by the
    //     tip rule's sign of b(t): the tip rule without its three-face condition. MEASURED
    //     (t126196 inward at 0.5 delta_1, 10%, 8 threads, one_sided_tips): the run hit the
    //     30-turn cap held by 3 real folds; from turn 4 on, the band cells carrying the folds'
    //     faces after the clean-up had all four corners within front_conv and b(t) > 0, all with
    //     two faces on the other label (one with one, at turn 25). At turn 30 the one-sided test
    //     read L 14 to 16 front_conv short of delta, the topology test allowed both cells, and the
    //     tip rule refused them for having two faces, not three.
    //   label growth (FlipSide::Corners): non-band -> band iff every corner is inside or on the
    //     level set, d <= delta + tol, tol the march's trace's (sphere_trace_tol(), the band
    //     the closed set, the level set its boundary, where front vertices belong, and a point
    //     within the trace's tolerance of it on it, as the march and growth's splits take it);
    //     band -> non-band iff every corner is beyond, d > delta + tol. MEASURED (2026-11-25, the
    //     label-growth tests' grids, the trace for growth's splits): with d < delta the trace's
    //     points on d = delta itself (an edge along grad d) and the grid vertices on it counted
    //     as beyond, and the front stayed a grid step short. Until the same day a growth split
    //     point counted as inside whatever its distance, which is a band's own: with two offsets
    //     (label-growth-two-bands-3d) band b took cells whose corners were band a's split points,
    //     0.42 and 0.64 from b at delta 0.3 and 0.4. The two exclude each other.
    //     Read at the corners alone, it does not say the whole cell is on that side: d is not
    //     linear on t. The optimization removes that. As 2D.
    // The face term's change if t flips (EXPERIMENTAL_band_volume_rule "surface"): a face of t
    // shared with a cell of t's own label becomes a front face, one shared with a cell of the
    // other label stops being one; an input-complex neighbour or none makes no front face either
    // way. An eligible cell is not plastic, so its AMIPS term does not read the label: this is the
    // flip's whole change of E. True iff the faces' term strictly falls.
    const auto surface_flip_lowers = [&](const size_t tid) {
        return label_flip_surface_change(tid) < 0.;
    };

    // The tag the flipped cell takes, of the label it joins. The band: the one tag of the band
    // cells at t's corners (two pieces' bands, of two tags, refuse). The non-band: that of t's
    // non-band face neighbours across faces that are not held (a held face's far side is another
    // region); they must agree, and there must be one. Until 2026-11-10 both labels' tags were
    // read over every cell at t's corners, which next to a region boundary sees both regions.
    // A protected tag stays with the cell (protected_tags, Uday 2026-11-20): joining the band, t
    // takes the band's tags -- its cells' tags without their protected ones, which must agree --
    // beside its own protected tags; leaving it, its non-band neighbours' tags (across faces that
    // are not held) without their protected ones beside its own protected tags, which must then
    // be each such neighbour's tags exactly, so that no face between two non-band cells of
    // different tag sets is left unheld. Without protected tags, the neighbours' one tag set, as
    // before. Until 2026-11-23 a cell with protected tags left with those alone: MEASURED
    // (double_sphere, tag_0 offset in to 0.1, tag_1 protected, EXPERIMENTAL_label_cleanup
    // "growth_rules", a clean-up mode removed the same day), at turn 7 two band cells with tag_1 at
    // an edge on the input complex left as tag_1 alone beside cells of tag_0 alone, outside tag_0's
    // selection by their tags; the pocket split then made a front face there with its corners on
    // the input complex, read as the band's inner interface (band_face_on_in_complex()), held with
    // no labels, and its containment check threw.
    const auto without_protected = [&](const CellTag& g) {
        const CellTag kept = m_offset_params.protected_kept(g);
        CellTag base;
        for (const int64_t x : g)
            if (!kept.count(x)) base.insert(x);
        return base;
    };
    const auto joined_tag = [&](const size_t tid, CellTag& tag) {
        const int o = label_of(tid) == 2 ? 0 : 2;
        const CellTag own_kept = m_offset_params.protected_kept(m_tet_attribute[tid].tag);
        if (o == 2) {
            std::optional<CellTag> base;
            for (const size_t v : oriented_tet_vids(tid)) {
                for (const size_t s : get_one_ring_tids_for_vertex(v)) {
                    if (label_of(s) != 2) continue;
                    const CellTag b = without_protected(m_tet_attribute[s].tag);
                    if (base && *base != b) return false;
                    base = b;
                }
            }
            if (!base) return false;
            tag = *base;
            tag.insert(own_kept.begin(), own_kept.end());
            return true;
        }
        std::optional<CellTag> joined;
        for (int k = 0; k < 4; ++k) {
            const Tuple f = tuple_from_face(tid, k);
            if (held_object_face(f)) continue;
            const size_t n = f.switch_tetrahedron(*this)->tid(*this);
            if (label_of(n) != o) continue;
            const CellTag& tg = m_tet_attribute[n].tag;
            if (!joined) {
                joined = without_protected(tg);
                joined->insert(own_kept.begin(), own_kept.end());
            }
            if (*joined != tg) return false;
        }
        if (!joined) return false;
        tag = *joined;
        return true;
    };

    const auto wants_flip = [&](const size_t tid) {
        if (star_side) return false;
        const std::array<size_t, 4> vs = oriented_tet_vids(tid);
        const bool band = cell_is_offset_band(tid);
        // A non-band cell is read as a cell of the band it would join: its piece is that of the
        // tag joined_tag() gives it (cell_piece()); with none (joined_tag() refuses the flip
        // below), its own reading.
        CellTag joins;
        const CellTag* as = !band && joined_tag(tid, joins) ? &joins : nullptr;
        // Never across an In entry's complex: a non-band cell outside its selection is off the
        // side the band grows on (cell_off_offset_side()).
        if (!band && cell_off_offset_side(tid, place_piece(vs.data(), 4, as))) return false;
        if (energy_decrease) {
            if (get_quality(tuple_from_tet(tid)) >= MAX_ENERGY) return false;
            return surface_flip_lowers(tid);
        }
        // The cell's piece's target distance, its front_conv (front_conv_rel of it) and its
        // integral (one entry: the run's and the whole complex's).
        const int piece = place_piece(vs.data(), 4, as);
        const double delta = region_delta(piece);
        const double front_conv = front_conv_of(piece);
        const ExactBandIntegral& band_exact = *band_exact_for(piece);
        std::array<Vector3d, 4> p;
        for (int k = 0; k < 4; ++k) p[size_t(k)] = m_vertex_attribute[vs[size_t(k)]].m_posf;
        if (side == FlipSide::Corners) {
            bool all_inside = true, all_beyond = true;
            const double on = delta + sphere_trace_tol(delta);
            for (int k = 0; k < 4; ++k) {
                const bool inside = band_exact.distance(p[size_t(k)]) <= on;
                all_inside = all_inside && inside;
                all_beyond = all_beyond && !inside;
            }
            return band ? all_beyond : all_inside;
        }
        if (!band && band_exact.distance_bound(p) < delta) return true;
        if (band) {
            const Vector3d c = (p[0] + p[1] + p[2] + p[3]) / 4.;
            double r = 0.;
            for (const Vector3d& q : p) r = std::max(r, (q - c).norm());
            if (band_exact.distance(c) - r > delta) return true;
        }
        if (!tips && !at_target) return false;
        const int other = band ? 0 : 2;
        int faces = 0;
        for (int j = 0; j < 4; ++j) {
            const std::optional<Tuple> o = tuple_from_face(tid, j).switch_tetrahedron(*this);
            if (o && label_of(o->tid(*this)) == other) ++faces;
        }
        if (tips ? faces != 3 : (faces < 1 || faces > 3)) return false;
        for (const Vector3d& q : p) {
            if (!(std::abs(band_exact.distance(q) - delta) <= front_conv)) return false;
        }
        if (get_quality(tuple_from_tet(tid)) >= MAX_ENERGY) return false;
        // EXPERIMENTAL_band_volume_rule "surface": no cell carries an offset term, and the flip
        // changes which of t's faces are front faces -- before, those shared with a cell of the
        // other label; after, those shared with a cell of t's own (an input-complex neighbour
        // never makes one). An eligible cell is not plastic, so its AMIPS term does not read the
        // label: the flip changes E by the faces' term alone, and is taken iff that strictly
        // falls. Every flip lowers E, so the passes still end.
        if (surface_energy()) return surface_flip_lowers(tid);
        const double b = band_cell_term(vs, as);
        return band ? b > 0. : b < 0.;
    };

    // ELIGIBILITY: two labels only, so that the topology test sees everything t touches. Every
    // cell sharing a vertex with t is band or non-band (no input-complex cell) and not plastic (its
    // AMIPS term would read the label). And no corner of t is where a held surface -- a tag
    // boundary or the box (vertex_is_on_region()) -- and the front already meet (m_is_on_offset).
    // Only the construction makes such contact (the held objects' test below never lets the loop
    // make it): where the input complex meets another region or the box. There its faces between
    // band and non-band are both held and front, the construction gives them the offset surface's
    // class, and the held objects' test cannot see the held surface they lie on -- until such a
    // face has a class of its own (double_sphere's junction). Every other corner, on the input
    // complex, a held curve or point, a held surface or the box, the held objects' test decides
    // (2026-11-10). Until then every corner on the input complex, a tracked surface, the box or
    // the mesh boundary was refused, because the topology test reads cells only and a flip it
    // allows can still join the front to the wall at one vertex -- which the held objects' test
    // reads.
    const auto eligible = [&](const size_t tid) {
        for (const size_t v : oriented_tet_vids(tid)) {
            if (!growth_rule && vertex_is_on_region(v) && m_vertex_extra[v].m_is_on_offset) {
                return false;
            }
            // Label growth decides region contact by THE REGION TEST below, which sees regions
            // only, and contact with a held curve or point by the held objects' test (LABEL
            // GROWTH'S HELD OBJECTS); a cell with an anchor for a corner or a held curve's edge is
            // left besides.
            if (growth_rule && m_track_feature_points &&
                m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT) {
                return false;
            }
            for (const size_t s : get_one_ring_tids_for_vertex(v)) {
                const int l = label_of(s);
                // Label growth: the region test sees the input complex's cells as a region too,
                // so they need not be kept away from t.
                if ((!growth_rule && l != 0 && l != 2) || cell_is_plastic(s)) return false;
            }
        }
        if (growth_rule && m_track_feature_edges) {
            for (int j = 0; j < 6; ++j) {
                if (m_feature_edge_attribute[tuple_from_edge(tid, j).eid(*this)].has(
                        FeatureEdgeAttributes::feature)) {
                    return false;
                }
            }
        }
        return true;
    };

    // The held faces: the input complex's (label 1), the region boundaries (face_is_region())
    // and the mesh boundary, the box (held_object_face()).
    const auto held_face = [&](const Tuple& f) { return held_object_face(f); };
    // THE LABEL-CHANGE TEST (LabelChangeTest.hpp, 2026-11-26), for growth, the loop and the
    // whole-star retreat alike. A cell's type is its label and tag set, the box's outside a type of
    // its own. The test is proven to keep every stratum of types -- the band, every tag set's
    // cells, every surface, curve and point where they meet -- by a homeomorphism of the domain
    // that is the identity on the held objects it is given (rule M: no held simplex on a simplex
    // the change moves). It replaces the topology test (band / non-band only), growth's region
    // test (each tag, not each tag set: growth cut t126196's body-only cells from 5 pieces into 9,
    // MEASURED 2026-11-26) and the held objects' test (homotopy per chamber, which let the front
    // run along a held object). Held for it (Uday 2026-11-26): what is not a boundary between
    // types. Under label growth: a held face that is the box, the input complex's or between cells
    // of one tag set (a sheet, a face tag), and the held curves and points; a boundary between two
    // tag sets, protected or not, is the types' to keep -- MEASURED (2026-11-25, double_sphere out
    // 0.15, whose sheet lies on tag_1's surface) with such a face held, growth refused 142 flips
    // at it and left the front 83 front_conv short. Read off what every operation carries (the
    // held faces, the tags), not off a face's sheet flag: 2D's edge twin of that flag is stale
    // after the loop's swaps and collapses (MEASURED 2026-11-27, unreachable-level-set-throws-in-
    // the-loop-2d: a curve edge read as not held, and the band took its corners). Without growth,
    // every held object, as main: a region boundary on the front has no face class there.
    struct CellType
    {
        int label;
        CellTag tag;
        bool operator==(const CellType& o) const { return label == o.label && tag == o.tag; }
    };
    const label_change::TetView view{*this};
    const auto type_of = [&](const size_t s) {
        return CellType{label_of(s), m_offset_params.topology_tags(m_tet_attribute[s].tag)};
    };
    const bool types_keep_regions = m_offset_params.label_growth;
    const auto mark_face_t = [&](const Tuple& f) {
        if (!types_keep_regions || !held_face(f)) return held_face(f);
        const std::optional<Tuple> opp = f.switch_tetrahedron(*this);
        if (!opp) return true; // the box
        if (m_face_extra[f.fid(*this)].label == 1) return true; // the input complex
        return m_tet_attribute[f.tid(*this)].tag == m_tet_attribute[opp->tid(*this)].tag;
    };
    const auto mark_face = [&](const std::array<size_t, 3>& fv) {
        return mark_face_t(std::get<0>(tuple_from_face(fv)));
    };
    const auto on_marked_face = [&](const size_t a, const size_t b) {
        for (const size_t c : get_incident_tids_for_edge(a, b)) {
            for (int k = 0; k < 4; ++k) {
                const Tuple f = tuple_from_face(c, k);
                const std::array<size_t, 3> fv = get_face_vids(f);
                const bool has_a = fv[0] == a || fv[1] == a || fv[2] == a;
                const bool has_b = fv[0] == b || fv[1] == b || fv[2] == b;
                if (has_a && has_b && mark_face_t(f)) return true;
            }
        }
        return false;
    };
    // An edge held by itself: a tagged edge, or one of the input complex.
    const auto curve_edge_bit = [&](const size_t a, const size_t b) {
        const size_t eid = tuple_from_edge({{a, b}}).eid(*this);
        return m_edge_attribute[eid].label == 1 ||
               (m_track_feature_edges && m_feature_edge_attribute[eid].is_tagged());
    };
    const auto mark_edge = [&](const size_t a, const size_t b) {
        if (!types_keep_regions) return held_object_edge(a, b);
        return curve_edge_bit(a, b) || on_marked_face(a, b);
    };
    const auto anchor = [&](const size_t v) {
        return m_track_feature_points &&
               m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT;
    };
    const auto on_marked_edge = [&](const size_t v) {
        for (const size_t s : get_one_ring_tids_for_vertex(v)) {
            for (const size_t w : oriented_tet_vids(s)) {
                if (w != v && mark_edge(v, w)) return true;
            }
        }
        return false;
    };
    const auto mark_vertex = [&](const size_t v) {
        if (!types_keep_regions) return held_object_vertex(v);
        return m_vertex_extra[v].label == 1 || anchor(v) || on_marked_edge(v);
    };
    // The held objects by kind, for the slides (LabelChangeSlides.hpp): a marked face (a
    // surface); an edge marked by itself, on no marked face (a curve; a tagged edge is a curve
    // wherever it lies); a vertex marked by itself, on no marked edge (a point; an anchor always).
    const auto held_curve_edge = [&](const size_t a, const size_t b) {
        const size_t eid = tuple_from_edge({{a, b}}).eid(*this);
        if (m_track_feature_edges && m_feature_edge_attribute[eid].is_tagged()) return true;
        return m_edge_attribute[eid].label == 1 && !on_marked_face(a, b);
    };
    const auto held_point = [&](const size_t v) {
        if (anchor(v)) return true;
        return m_vertex_extra[v].label == 1 && !on_marked_edge(v);
    };

    // The one-sided side test's non-band half (wants_flip()): d < the piece's target on all of
    // t, so the band reaches the level set only through t. A cell held objects keep out, so,
    // makes the level set out of reach (check_level_set_reachable()).
    const auto inside_level_set = [&](const size_t tid) {
        const std::array<size_t, 4> vs = oriented_tet_vids(tid);
        const int piece = place_piece(vs.data(), 4);
        const std::shared_ptr<const ExactBandIntegral>& be = band_exact_for(piece);
        if (!be || cell_off_offset_side(tid, piece)) return false;
        std::array<Vector3d, 4> p;
        for (int k = 0; k < 4; ++k) p[size_t(k)] = m_vertex_attribute[vs[size_t(k)]].m_posf;
        return be->distance_bound(p) < region_delta(piece);
    };
    // A held vertex's kind and position, for the message.
    const auto describe_held = [&](const size_t v) -> std::string {
        const bool anchored = m_track_feature_points &&
                              m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT;
        const char* kind = m_vertex_extra[v].label == 1 ? "the input complex"
                           : anchored
                               ? "an anchored point (an input point, a curve end or a junction)"
                           : !m_vertex_attribute[v].on_bbox_faces.empty() ? "the box"
                           : m_vertex_extra[v].m_is_on_region             ? "a region boundary"
                                                                          : "a held curve";
        const Vector3d& x = m_vertex_attribute[v].m_posf;
        return fmt::format("{} at ({:.4g}, {:.4g}, {:.4g})", kind, x[0], x[1], x[2]);
    };
    // How deep inside the level set t's held corners lie: the max over them of the piece's target
    // minus d, and the deepest one's kind and position. Within front_conv of the level set a front
    // passing outside the held object is already within the bar, so only a held object deeper
    // than that makes the level set out of reach (MEASURED, double_sphere with tag_1 held, 4
    // threads, exact_swept: a refused cell's held corner on tag_1's surface 0.001 inside, against
    // front_conv 0.005, threw at turn 5 before this; the held point, 0.05 inside against 0.03,
    // throws).
    const auto held_depth = [&](const size_t tid) {
        const std::array<size_t, 4> vs = oriented_tet_vids(tid);
        const int piece = place_piece(vs.data(), 4);
        const std::shared_ptr<const ExactBandIntegral>& be = band_exact_for(piece);
        double depth = -std::numeric_limits<double>::infinity();
        size_t deepest = vs[0];
        for (const size_t v : vs) {
            if (!be || !held_object_vertex(v)) continue;
            const double dv = region_delta(piece) - be->distance(m_vertex_attribute[v].m_posf);
            if (dv > depth) {
                depth = dv;
                deepest = v;
            }
        }
        return std::pair<double, std::string>(
            depth,
            fmt::format("{}, {:.4g} inside the level set", describe_held(deepest), depth));
    };

    // A flip, and everything derived from t's label, which lives on t's closure: the closed labels
    // of its faces, edges and corners (2 where some cell holding it is band, else 0; a simplex of
    // the input complex keeps its 1), the cached class of its four faces -- the only faces whose
    // two sides change -- and the front flags of its four corners, the only vertices on those
    // faces. The base's m_is_on_surface is re-derived for the same corners from their faces
    // (vertex_has_tracked_face()): raised for a corner that joins the front, as the split and the
    // collapse raise it, and cleared for one whose last tracked face the flip untracks. The
    // engine decides from the flag, so it must be exact: its collapse keeps a flagged vertex on
    // the surface. Until 2026-11-17 it was never cleared; 2D's twin measured what that left (see
    // TopoOffsetTriMesh::label_cleanup()).
    const auto any_band = [this](const std::vector<size_t>& tids) {
        return std::any_of(tids.begin(), tids.end(), [this](const size_t s) {
            return cell_is_offset_band(s);
        });
    };
    // A group of cells (one cell, a slide's group or a retreating star, LabelChangeSlides.hpp,
    // LabelChangeBall.hpp) takes the other label together: all labels and tags are set first,
    // then the faces, edges and corners are re-derived, so a face between two cells of the group
    // is never front on the way. A held face of the group becoming front is BOTH HELD AND FRONT:
    // a region boundary, which the types keep (a crossing's contact with it moves; under label
    // growth it keeps its region class, and so its tube, and is front by the labels; counted,
    // n_single_held). A held face the label-change test was given becoming front is a bug: rule
    // M forbids it, so it throws.
    size_t n_single_held = 0, n_released = 0;
    const auto flip = [&](const std::vector<std::pair<size_t, CellTag>>& group) {
        std::map<size_t, bool> front_before;
        for (const auto& [tid, tag] : group) {
            for (int j = 0; j < 4; ++j) {
                const Tuple f = tuple_from_face(tid, j);
                front_before[f.fid(*this)] = face_is_offset_surface_live(f);
            }
        }
        for (const auto& [tid, tag] : group) {
            m_tet_attribute[tid].label = label_of(tid) == 2 ? 0 : 2;
            m_tet_attribute[tid].tag = tag;
        }
        // A held face of the group that no longer bounds two regions is released at the flip
        // (untrack_unbounding()), not at the pass end: until 2026-11-27 it stayed held, in its
        // region's envelope, while front, until growth's splits replaced it (MEASURED,
        // prism_out_0.01D: the small cap's 57 top faces, front from growth's first flips, held
        // to frame 13).
        if (m_offset_params.label_growth) {
            std::vector<Tuple> fs;
            for (const auto& [tid, tag] : group) {
                for (int j = 0; j < 4; ++j) fs.push_back(tuple_from_face(tid, j));
            }
            n_released += untrack_unbounding(fs);
        }
        for (const auto& [tid, tag] : group) {
            for (int j = 0; j < 4; ++j) {
                const Tuple f = tuple_from_face(tid, j);
                const size_t fid = f.fid(*this);
                if (!front_before.at(fid) && held_face(f) && face_is_offset_surface_live(f)) {
                    if (mark_face_t(f)) {
                        log_and_throw_error(
                            "[label cleanup] {}: cell {} makes held face {} front, which the "
                            "label-change test forbids",
                            where,
                            tid,
                            fid);
                    }
                    ++n_single_held;
                }
                std::vector<size_t> sides{tid};
                if (const std::optional<Tuple> o = f.switch_tetrahedron(*this)) {
                    sides.push_back(o->tid(*this));
                }
                int& lf = m_face_extra[fid].label;
                if (lf != 1) lf = any_band(sides) ? 2 : 0;
                if (m_offset_params.label_growth && face_is_region(fid)) {
                    // held: keeps its class whether or not it is front now
                } else if (face_is_offset_surface_live(f)) {
                    m_face_attribute[fid].m_is_surface_fs = true;
                    m_face_attribute[fid].m_surface_class = OFFSET_SURFACE_CLASS;
                } else if (m_face_attribute[fid].m_surface_class == OFFSET_SURFACE_CLASS) {
                    m_face_attribute[fid].m_is_surface_fs = false;
                    m_face_attribute[fid].m_surface_class = 0; // left at 0 off the surface
                }
            }
            for (int j = 0; j < 6; ++j) {
                const Tuple e = tuple_from_edge(tid, j);
                int& le = m_edge_attribute[e.eid(*this)].label;
                if (le != 1) {
                    const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
                    le = any_band(get_incident_tids_for_edge(a, b)) ? 2 : 0;
                }
            }
            for (const size_t v : oriented_tet_vids(tid)) {
                int& lv = m_vertex_extra[v].label;
                if (lv != 1) lv = any_band(get_one_ring_tids_for_vertex(v)) ? 2 : 0;
                refresh_offset_membership(v);
                m_vertex_attribute[v].m_is_on_surface = vertex_has_tracked_face(v);
            }
        }
    };

    // THE INVARIANT'S MEASURES: connected components of one label's cells under face adjacency,
    // and front edges on more than two front faces (where the label changes more than twice
    // around the edge).
    const auto label_components = [this](const int l) {
        std::vector<size_t> parent(tet_capacity());
        std::iota(parent.begin(), parent.end(), size_t(0));
        const auto root = [&parent](size_t x) {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        };
        size_t n = 0;
        for (const Tuple& t : get_tets()) {
            const size_t tid = t.tid(*this);
            if (m_tet_attribute[tid].label != l) continue;
            ++n;
            for (int j = 0; j < 4; ++j) {
                const std::optional<Tuple> o = tuple_from_face(tid, j).switch_tetrahedron(*this);
                if (!o || m_tet_attribute[o->tid(*this)].label != l) continue;
                const size_t a = root(tid), b = root(o->tid(*this));
                if (a != b) {
                    parent[a] = b;
                    --n;
                }
            }
        }
        return n;
    };
    const auto nonmanifold_front_edges = [this]() {
        std::map<std::array<size_t, 2>, int> n;
        for (const std::array<size_t, 3>& f : offset_surface_faces()) { // sorted triples
            ++n[std::array<size_t, 2>{{f[0], f[1]}}];
            ++n[std::array<size_t, 2>{{f[1], f[2]}}];
            ++n[std::array<size_t, 2>{{f[0], f[2]}}];
        }
        size_t c = 0;
        for (const auto& ek : n) c += ek.second > 2 ? 1 : 0;
        return c;
    };

    const double e0 = global_energy();
    const size_t band0 = label_components(2), non0 = label_components(0);
    const size_t nm0 = nonmanifold_front_edges();
    std::vector<char> flipped(tet_capacity(), 0);
    std::vector<size_t> corners; // of the flipped cells
    size_t to_band = 0, to_non = 0, n_slides_face = 0, n_slides_edge = 0, n_slides_x = 0;
    int passes = 0;
    // The last pass's verdicts: that pass flips nothing, so they are what the clean-up leaves.
    size_t n_cand = 0, n_want = 0, n_skip = 0, n_refused_tag = 0;
    size_t n_unreachable = 0; // of the held refusals: non-band and wholly inside the level set
    std::string unreachable_where;
    std::array<size_t, 5> n_refused{}; // by label_change::Refusal
    // The slide group of a cell the label-change test refused for a held object: with its one
    // held face, the cell across it; with no held face and one held curve edge, all cells around
    // that edge. Every member has t's type, is eligible and not yet flipped, and -- read with the
    // other members already flipped -- wants the flip and takes t's tag; then the slide's rule
    // (LabelChangeSlides.hpp) decides. Empty if any of this fails.
    const auto slide_group = [&](const size_t tid, const CellTag& tag) -> std::vector<size_t> {
        const int to_label = label_of(tid) == 2 ? 0 : 2;
        const CellType to{to_label, m_offset_params.topology_tags(tag)};
        const std::array<size_t, 4> vs = oriented_tet_vids(tid);
        std::vector<std::array<size_t, 3>> faces;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            if (!mark_face_t(f)) continue;
            std::array<size_t, 3> fv = get_face_vids(f);
            std::sort(fv.begin(), fv.end());
            faces.push_back(fv);
        }
        std::vector<size_t> group;
        std::array<size_t, 2> curve{};
        if (faces.size() == 1) {
            const std::optional<size_t> n = view.cell_across(tid, faces[0]);
            if (!n) return {};
            group = {tid, *n};
        } else if (faces.empty()) {
            int found = 0;
            for (int i = 0; i < 4; ++i) {
                for (int j = i + 1; j < 4; ++j) {
                    if (held_curve_edge(vs[size_t(i)], vs[size_t(j)])) {
                        curve = {vs[size_t(i)], vs[size_t(j)]};
                        ++found;
                    }
                }
            }
            if (found != 1) return {};
            group = get_incident_tids_for_edge(curve[0], curve[1]);
        } else {
            return {};
        }
        const CellType a = type_of(tid);
        for (const size_t s : group) {
            if (!(type_of(s) == a) || !eligible(s)) return {};
            if (flipped[s] && !energy_decrease) return {};
        }
        std::vector<std::pair<int, CellTag>> saved;
        for (const size_t s : group)
            saved.emplace_back(m_tet_attribute[s].label, m_tet_attribute[s].tag);
        bool ok = true;
        for (size_t i = 0; i < group.size() && ok; ++i) {
            for (size_t j = 0; j < group.size(); ++j) {
                if (j == i) continue;
                m_tet_attribute[group[j]].label = to_label;
                m_tet_attribute[group[j]].tag = tag;
            }
            CellTag tg;
            ok = (group[i] == tid || wants_flip(group[i])) && joined_tag(group[i], tg) && tg == tag;
            for (size_t j = 0; j < group.size(); ++j) {
                m_tet_attribute[group[j]].label = saved[j].first;
                m_tet_attribute[group[j]].tag = saved[j].second;
            }
        }
        if (!ok) return {};
        const bool pass = faces.size() == 1 ? label_change::face_pair_3d(
                                                  view,
                                                  tid,
                                                  faces[0],
                                                  to,
                                                  type_of,
                                                  mark_face,
                                                  held_curve_edge,
                                                  held_point)
                                            : label_change::edge_star_3d(
                                                  view,
                                                  curve[0],
                                                  curve[1],
                                                  to,
                                                  type_of,
                                                  mark_face,
                                                  held_curve_edge,
                                                  held_point);
        return pass ? group : std::vector<size_t>{};
    };
    // THE PROTECTED CROSSING (2026-11-27). Where the front crosses a boundary between two tag
    // sets that differ in a protected tag, four types meet along the crossing -- band and
    // non-band on each side -- and no single cell moves it: one side's cell alone makes that
    // side's band meet the other side's non-band across the boundary, a new piece of interface
    // (MEASURED: label-growth-held-crossing-3d with B protected, the front left at 0.125 - 0.25 of
    // 0.3; the model check in 2D, lc/x_model_2d.py: the pair keeps the topology, either cell
    // alone does not). The two cells across one face of the boundary change together. Where
    // every cell around the pair's corners has the one type of its label and side (its protected
    // tags), the new two included, the types there are the label and the side; read by label
    // alone, with the boundary as a held surface, the move is the face-pair slide (face_pair_3d,
    // Theorem 4), whose homeomorphism maps the boundary onto itself and is the identity outside a
    // ball the boundary cuts in two, so it keeps each side and with it the four types.
    const auto label_type = [&](const size_t s) { return label_of(s); };
    const auto side_differs = [&](const Tuple& f) {
        const std::optional<Tuple> o = f.switch_tetrahedron(*this);
        return o && m_offset_params.protected_kept(m_tet_attribute[f.tid(*this)].tag) !=
                        m_offset_params.protected_kept(m_tet_attribute[o->tid(*this)].tag);
    };
    // The boundary alone is the slide's held surface; a held object the test is given (an
    // input-complex face lying on part of the boundary, a curve, a point) refuses the pair
    // wherever it touches it (rule M, strictly: any simplex of t or n). Merged with the boundary,
    // such a face on part of it let the front's point contact with it become a segment (the
    // fourth verifier, 2026-11-27: 1,476 of ~2,300 accepted pairs with random held faces on the
    // boundary changed it).
    const auto x_held_face = [&](const std::array<size_t, 3>& fv) {
        return side_differs(std::get<0>(tuple_from_face(fv)));
    };
    const auto touches_held = [&](const size_t c) {
        const std::array<size_t, 4> cv = oriented_tet_vids(c);
        for (int i = 0; i < 4; ++i) {
            if (mark_vertex(cv[size_t(i)])) return true;
            for (int j = i + 1; j < 4; ++j) {
                if (mark_edge(cv[size_t(i)], cv[size_t(j)])) return true;
            }
            if (mark_face_t(tuple_from_face(c, i))) return true;
        }
        return false;
    };
    // The partner n of t across t's one face on a protected boundary, with the tag n takes, if the
    // pair passes; nullopt otherwise. n has t's label and unprotected tags, is eligible and not
    // yet flipped, and -- read with t already flipped -- wants the flip and takes t's unprotected
    // tags (with its own protected ones).
    // The pair t, n across t's face fv on a protected boundary, to tags tag and ntag: no held
    // object on t or n, one type per (label, side) around their corners, the new two included,
    // and the face-pair slide read by label with the boundary held.
    const auto x_pair_ok = [&](const size_t tid,
                               const size_t n,
                               const std::array<size_t, 3>& fv,
                               const CellTag& tag,
                               const CellTag& ntag) {
        if (label_of(n) != label_of(tid)) return false;
        if (touches_held(tid) || touches_held(n)) return false;
        const int to = label_of(tid) == 2 ? 0 : 2;
        std::map<std::pair<int, CellTag>, CellTag> by;
        const auto fits = [&](const int l, const CellTag& g) {
            const auto key = std::make_pair(l, m_offset_params.protected_kept(g));
            const auto [it, fresh] = by.emplace(key, g);
            return fresh || it->second == g;
        };
        if (!fits(to, tag) || !fits(to, ntag)) return false;
        for (const size_t c : {tid, n}) {
            for (const size_t v : oriented_tet_vids(c)) {
                for (const size_t s : get_one_ring_tids_for_vertex(v)) {
                    if (!fits(label_of(s), m_tet_attribute[s].tag)) return false;
                }
            }
        }
        return label_change::face_pair_3d(
            view,
            tid,
            fv,
            to,
            label_type,
            x_held_face,
            held_curve_edge,
            held_point);
    };
    // The partner n of t across t's one face on a protected boundary, with the tag n takes, if the
    // pair passes; nullopt otherwise. n is eligible and not yet flipped, and -- read with t
    // already flipped -- wants the flip.
    const auto x_partner = [&](const size_t tid,
                               const CellTag& tag) -> std::optional<std::pair<size_t, CellTag>> {
        std::vector<std::array<size_t, 3>> faces;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(tid, j);
            if (!side_differs(f)) continue;
            std::array<size_t, 3> fv = get_face_vids(f);
            std::sort(fv.begin(), fv.end());
            faces.push_back(fv);
        }
        if (faces.size() != 1) return std::nullopt;
        const std::optional<size_t> n = view.cell_across(tid, faces[0]);
        if (!n || !eligible(*n)) return std::nullopt;
        if (flipped[*n] && !energy_decrease) return std::nullopt;
        const int l0 = m_tet_attribute[tid].label;
        const CellTag tag0 = m_tet_attribute[tid].tag;
        m_tet_attribute[tid].label = l0 == 2 ? 0 : 2;
        m_tet_attribute[tid].tag = tag;
        CellTag ntag;
        const bool ok = wants_flip(*n) && joined_tag(*n, ntag);
        m_tet_attribute[tid].label = l0;
        m_tet_attribute[tid].tag = tag0;
        if (!ok || !x_pair_ok(tid, *n, faces[0], tag, ntag)) return std::nullopt;
        return std::make_pair(*n, ntag);
    };
    // A GROUP'S CHANGE AS A SEQUENCE OF PROVEN STEPS (2026-11-27), where the ball rule refuses
    // it: each cell (to its own new tag set) changing alone by the label-change test, or with its
    // partner across a protected boundary by the protected crossing's pair, read on the types as
    // the steps before it leave them, in any order that gets every cell through. Each step keeps
    // the topology, so the group's change, the steps' composite, does. The labels and tags are
    // set back after the reading; the caller flips the group. MEASURED before it
    // (double_sphere in 0.1, tag_1 protected): every whole-star retreat at the protected crossing
    // was refused (5 a round), each half-star alone making a new piece of interface, and the run
    // did not converge in 15 turns (4 folds).
    const auto steps_ok = [&](const std::vector<std::pair<size_t, CellTag>>& group) {
        std::map<size_t, CellTag> to(group.begin(), group.end());
        std::vector<std::tuple<size_t, int, CellTag>> saved;
        for (const auto& [t, g] : group) {
            saved.emplace_back(t, m_tet_attribute[t].label, m_tet_attribute[t].tag);
        }
        const auto apply_to = [&](const size_t t) {
            m_tet_attribute[t].label = m_tet_attribute[t].label == 2 ? 0 : 2;
            m_tet_attribute[t].tag = to.at(t);
        };
        std::set<size_t> left;
        for (const auto& [t, g] : group) left.insert(t);
        for (bool progress = true; progress && !left.empty();) {
            progress = false;
            for (const size_t t : std::vector<size_t>(left.begin(), left.end())) {
                if (!left.count(t)) continue;
                const CellType tt{
                    label_of(t) == 2 ? 0 : 2,
                    m_offset_params.topology_tags(to.at(t))};
                if (label_change::keeps_topology_3d(
                        view,
                        t,
                        tt,
                        type_of,
                        mark_face,
                        mark_edge,
                        mark_vertex)) {
                    apply_to(t);
                    left.erase(t);
                    progress = true;
                    continue;
                }
                for (int j = 0; j < 4; ++j) {
                    const Tuple f = tuple_from_face(t, j);
                    if (!side_differs(f)) continue;
                    const size_t n = f.switch_tetrahedron(*this)->tid(*this);
                    if (!left.count(n)) continue;
                    std::array<size_t, 3> fv = get_face_vids(f);
                    std::sort(fv.begin(), fv.end());
                    if (!x_pair_ok(t, n, fv, to.at(t), to.at(n))) continue;
                    apply_to(t);
                    apply_to(n);
                    left.erase(t);
                    left.erase(n);
                    progress = true;
                    break;
                }
            }
        }
        for (const auto& [t, l, g] : saved) {
            m_tet_attribute[t].label = l;
            m_tet_attribute[t].tag = g;
        }
        return left.empty();
    };
    for (;;) {
        ++passes;
        std::vector<size_t> cands;
        for (const Tuple& t : get_tets()) {
            if (has_front_face(t.tid(*this))) cands.push_back(t.tid(*this));
        }
        std::sort(cands.begin(), cands.end());
        n_cand = cands.size();
        n_want = 0;
        n_skip = 0;
        n_refused_tag = 0;
        n_unreachable = 0;
        unreachable_where.clear();
        n_refused.fill(0);
        size_t n_now = 0;
        // The tests are pure reads, so the order they are asked in decides only what is counted:
        // the side test first, so that the counts are of cells on the other side.
        for (const size_t tid : cands) {
            // EXPERIMENTAL_band_volume_rule "surface": the tip / at-target rule reads the faces'
            // term, which depends on the neighbours' labels, so a flip next door can ask a cell
            // to flip back (MEASURED: piece08, 8 threads, turn 4: "cell 189689 flips a second
            // time"). A cell flips at most once per clean-up: one already flipped is not asked.
            if (surface_energy() && !energy_decrease && flipped[tid]) continue;
            if (!wants_flip(tid)) continue;
            ++n_want;
            if (!eligible(tid)) {
                ++n_skip;
                continue;
            }
            CellTag tag;
            if (!joined_tag(tid, tag)) {
                ++n_refused_tag;
                continue;
            }
            label_change::Refusal why = label_change::Refusal::None;
            if (!label_change::keeps_topology_3d(
                    view,
                    tid,
                    CellType{label_of(tid) == 2 ? 0 : 2, m_offset_params.topology_tags(tag)},
                    type_of,
                    mark_face,
                    mark_edge,
                    mark_vertex,
                    &why)) {
                // THE SLIDES (LabelChangeSlides.hpp): refused for a held object, the cell may still
                // change together with the cells on the held object's other side -- the two cells
                // beside its one held face, or all cells around its one held curve edge -- when
                // each wants the flip and takes the same tag with the others already flipped.
                if (why == label_change::Refusal::Held) {
                    const std::vector<size_t> group = slide_group(tid, tag);
                    if (!group.empty()) {
                        std::vector<std::pair<size_t, CellTag>> gt;
                        for (const size_t s : group) {
                            flipped[s] = 1;
                            ++(cell_is_offset_band(s) ? to_non : to_band);
                            gt.emplace_back(s, tag);
                        }
                        ++(group.size() == 2 ? n_slides_face : n_slides_edge);
                        flip(gt);
                        for (const size_t s : group) {
                            for (const size_t v : oriented_tet_vids(s)) corners.push_back(v);
                        }
                        n_now += group.size();
                        continue;
                    }
                }
                if (const auto xp = x_partner(tid, tag)) {
                    for (const size_t s : {tid, xp->first}) {
                        flipped[s] = 1;
                        ++(cell_is_offset_band(s) ? to_non : to_band);
                        for (const size_t v : oriented_tet_vids(s)) corners.push_back(v);
                    }
                    flip({{tid, tag}, *xp});
                    ++n_slides_x;
                    n_now += 2;
                    continue;
                }
                ++n_refused[size_t(why)];
                if (why == label_change::Refusal::Held && !cell_is_offset_band(tid) &&
                    inside_level_set(tid)) {
                    const auto [depth, at] = held_depth(tid);
                    if (depth > front_conv_of(place_piece(oriented_tet_vids(tid).data(), 4)) &&
                        n_unreachable++ == 0) {
                        unreachable_where = at;
                    }
                }
                continue;
            }
            if (flipped[tid] && !energy_decrease) {
                log_and_throw_error(
                    "[label cleanup] {}: cell {} flips a second time; its side test reads its own "
                    "corners alone, which the clean-up does not move",
                    where,
                    tid);
            }
            flipped[tid] = 1;
            ++(cell_is_offset_band(tid) ? to_non : to_band);
            flip({{tid, tag}});
            for (const size_t v : oriented_tet_vids(tid)) corners.push_back(v);
            ++n_now;
        }
        if (n_now == 0) break;
        // energy_decrease lets a cell flip again; each flip strictly lowers E, so the passes end,
        // but a cap keeps a rounding-level cycle from spinning.
        if (energy_decrease && passes >= kEnergyDecreasePasses) {
            logger().warn(
                "\t[label cleanup] {}: energy_decrease stopped after {} passes with {} flips in "
                "the last one",
                where,
                passes,
                n_now);
            break;
        }
    }
    // THE WHOLE-STAR RETREAT (EXPERIMENTAL_star_retreat, 2026-11-24). Growth only adds
    // cells to the band: its splits run from a front vertex into the non-band, so every piece's
    // other corners are fresh split points the band never touched, and each piece flips alone. The
    // loop must also take cells out, at a held front vertex v beyond the level set: its splits run
    // along front edges, their split points are on the front, and a piece whose one face to the
    // non-band lies opposite one would, flipped alone, make the non-band touch that point twice --
    // the region test refuses every such piece (MEASURED, double_sphere in 0.1, tag_1 protected:
    // 281 - 513 refusals a turn, the opposite corner a front vertex on the crossing in about 80%).
    // Taken out together, v's band cells move the front from v to those points with the topology
    // kept, when: (1) every corner of them other than v is at or beyond the level set; (2) they
    // form one cone over a disk (v's band link connected, Euler characteristic 1); (3) the faces
    // where they meet the rest of the band form one closed disk, and the band and the non-band
    // touch them nowhere else; (4) E falls (their band terms sum positive); (5) the non-band across
    // their boundary faces that are not held carries one tag set without its protected tags, which
    // each cell takes with its own protected tags, as a single cell leaving the band does
    // (joined_tag()). MEASURED before it (same case): every stuck held vertex passed (2) and (4),
    // 40 - 77% also (1).
    // THE SURFACE CUT (2026-11-24), where (5) refuses: unprotected, the band's tags replaced a
    // held surface B's two sides under it and untrack_covered_boundaries() untracked B there, so
    // v's star has the two sides of B across it and no face of B inside (MEASURED, double_sphere in
    // 0.1: 4 of 549 faces through the stuck vertices in B's envelope). B is made again in the star
    // from its input (held_surface_at()): every corner inside B's envelope is on B, every other on
    // one side of it (held_surface_side()). While an edge of the star runs from one side to the
    // other, the star is listed and the next round's split pass cuts every such edge at a point
    // on B (surface_cut_splits()); the cut star is a cone at v whose every cell has corners on one
    // side or on B. Then each cell takes the one tag set of the non-band across the star's
    // boundary faces with a corner on its side (with its own protected tags), and the faces the
    // retreat leaves between two tag sets -- on B -- become held faces of B, each inside the
    // envelope of the labels it takes. Topology: (1) - (4) hold for the cut star as for any star;
    // taking out first one side's cells H, the other's still in the band, then the other's, is two
    // whole-star retreats, each with one tag set: (2) and (3) are asked of each in turn (either
    // order), and the second's (5) reads the faces between them as the held faces they then are.
    // MEASURED before it (same case, the stars (5) refused at the first turns with stars, sides by
    // the plane of B's face at v): 12 of 14 pass, 17 of 24 at in 0.05, 7 of 7 at the simwild mesh.
    // THE BALL RULE for a group of cells, each to its own new tag set (LabelChangeBall.hpp,
    // Theorem 3, independently verified): the group parted by (type, new type), each part a ball
    // changing from one type to one other, asked in turn with the parts before it already
    // changed -- both orders for two parts (the surface cut's halves, as two whole-star
    // retreats), more parts refuse. Refusal::None if it passes.
    const auto ball_refusal = [&](const std::vector<std::pair<size_t, CellTag>>& group) {
        using R = label_change::Refusal;
        std::vector<std::pair<CellType, std::vector<size_t>>> parts; // by new type
        std::vector<CellType> from;
        for (const auto& [t, g] : group) {
            const CellType to{label_of(t) == 2 ? 0 : 2, m_offset_params.topology_tags(g)};
            const CellType fr = type_of(t);
            size_t k = 0;
            while (k < parts.size() && !(parts[k].first == to && from[k] == fr)) ++k;
            if (k == parts.size()) {
                parts.push_back({to, {}});
                from.push_back(fr);
            }
            parts[k].second.push_back(t);
        }
        if (parts.size() > 2) return R::Sides;
        R first = R::None;
        std::vector<size_t> order(parts.size());
        std::iota(order.begin(), order.end(), size_t(0));
        do {
            std::map<size_t, CellType> moved_to;
            const auto ty = [&](const size_t c) {
                const auto it = moved_to.find(c);
                return it != moved_to.end() ? it->second : type_of(c);
            };
            R why = R::None;
            for (const size_t k : order) {
                if (!label_change::keeps_topology_ball_3d(
                        view,
                        parts[k].second,
                        parts[k].first,
                        ty,
                        mark_face,
                        mark_edge,
                        mark_vertex,
                        &why)) {
                    break;
                }
                for (const size_t c : parts[k].second) moved_to.emplace(c, parts[k].first);
            }
            if (why == R::None) return R::None;
            if (first == R::None) first = why;
        } while (std::next_permutation(order.begin(), order.end()));
        return first;
    };
    size_t n_star_cand = 0, n_star = 0, n_star_cells = 0;
    std::array<size_t, 5> n_star_refused{}; // (1) side, (2) cone, (3) contact, (4) energy, (5) tags
    size_t n_cut = 0, n_two = 0, n_two_cells = 0, n_two_held = 0;
    // no held surface, a face across it, a side's tags, a cell on it, the halves, the envelope
    std::array<size_t, 6> n_two_refused{};
    size_t n_listed = 0, n_dry_refused = 0; // stars with a corner inside: listed, refused
    // ... refused by: cone, contact, energy, no held surface, a face across it, a side's tags, a
    // cell on it, the halves, the envelope, a split onto an end
    std::array<size_t, 10> n_dry_by{};
    if (star_side && !surface_energy()) {
        std::vector<size_t> cand;
        for (const Tuple& vt : get_vertices()) {
            const size_t v = vt.vid(*this);
            if (!m_vertex_extra[v].m_is_on_offset || !vertex_is_held(v)) continue;
            const int pc = place_piece(&v, 1);
            const std::shared_ptr<const ExactBandIntegral>& be = band_exact_for(pc);
            if (be &&
                be->distance(m_vertex_attribute[v].m_posf) - region_delta(pc) > front_conv_of(pc)) {
                cand.push_back(v);
            }
        }
        n_star_cand = cand.size();
        for (const size_t v : cand) {
            if (!m_vertex_extra[v].m_is_on_offset) continue; // an earlier star moved the front
            const int pc = place_piece(&v, 1);
            const ExactBandIntegral& be = *band_exact_for(pc);
            const double delta = region_delta(pc);
            std::vector<size_t> U;
            for (const size_t t : get_one_ring_tids_for_vertex(v))
                if (label_of(t) == 2) U.push_back(t);
            if (U.empty()) continue;
            std::sort(U.begin(), U.end());
            const auto in_U = [&](const size_t t) {
                return std::binary_search(U.begin(), U.end(), t);
            };
            // (1), a corner inside: more than front_conv inside the level set, as the retreat
            // splits read it (growth_splits()); one within front_conv is at it
            const double fc = front_conv_of(pc);
            const auto inside_corner = [&](const size_t u) {
                return delta - be.distance(m_vertex_attribute[u].m_posf) > fc;
            };
            bool blocked = false, inside = false;
            double bsum = 0.;
            for (const size_t t : U) {
                if (flipped[t] || cell_is_plastic(t)) blocked = true;
                const std::array<size_t, 4> vs = oriented_tet_vids(t);
                for (const size_t u : vs) {
                    if (u != v && inside_corner(u)) inside = true;
                }
                bsum += band_cell_term(vs);
            }
            if (blocked || (inside && !star_side)) {
                ++n_star_refused[0];
                continue;
            }
            // A corner inside (the star rounds): the rest of the test is asked of the star now,
            // and a star that passes it is listed for the next round's retreat splits
            // (growth_splits(), m_retreat_splits), which put those corners at the level set; one
            // that fails it is not split. MEASURED before (2026-11-24, double_sphere unprotected,
            // every held front vertex beyond split): in 0.05 retreated no star in 31 rounds and
            // ended with 40 folds against 4 with the star rounds off, in 0.1 13 against 6;
            // without the splits no star ever retreated (folds as with the rounds off).
            const bool dry = inside;
            if (dry) ++n_star_refused[0];
            // The star as the splits would leave it: each corner inside moved to the point its
            // split takes (bisection_on_edge() toward v, as growth_splits() asks it), the same
            // cone at v over the same link; the base face of a cell with a moved corner faces the
            // band piece the split leaves beyond it. (4) is asked of those cells.
            std::map<size_t, Vector3d> moved;
            bool unsplittable = false;
            if (dry) {
                for (const size_t t : U) {
                    for (const size_t u : oriented_tet_vids(t)) {
                        if (u == v || moved.count(u) || !inside_corner(u)) continue;
                        const double sb = bisection_on_edge(u, v, be, delta, true);
                        if (sb == 0. || sb == 1.) unsplittable = true;
                        moved[u] = to_double(growth_point(u, v, sb));
                    }
                }
                bsum = 0.;
                for (const size_t t : U) {
                    const std::array<size_t, 4> vs = oriented_tet_vids(t);
                    std::array<Vector3d, 4> p;
                    for (size_t k = 0; k < 4; ++k) {
                        const auto it = moved.find(vs[k]);
                        p[k] = it != moved.end() ? it->second : m_vertex_attribute[vs[k]].m_posf;
                    }
                    // band_cell_term()'s rule, at these positions
                    if (m_offset_params.band_volume_rule == "exact" ||
                        m_offset_params.band_volume_rule == "front_flux" || swept_rule()) {
                        bsum += be.value(p, delta) / delta;
                    } else {
                        int64_t best = -1;
                        const double vol =
                            std::abs((p[1] - p[0]).dot((p[2] - p[0]).cross(p[3] - p[0]))) / 6.;
                        const double md = min_mean_distance(
                            *envelope_for(pc),
                            m_input_complex_pad,
                            p.data(),
                            4,
                            best);
                        bsum += vol * ((md - delta) / delta);
                    }
                }
            }
            const auto has_moved = [&](const size_t t) {
                for (const size_t u : oriented_tet_vids(t))
                    if (moved.count(u)) return true;
                return false;
            };
            const auto is_base = [&](const Tuple& f) {
                const auto fv = get_face_vids(f);
                return fv[0] != v && fv[1] != v && fv[2] != v;
            };
            const auto refuse = [&](size_t& counter, const size_t k) {
                // k 9: a corner inside whose split rounds onto an end
                if (!dry) {
                    ++counter;
                    return;
                }
                ++n_dry_refused;
                ++n_dry_by[k];
            };
            // (2) and (3) for cells H at v (sorted, each a cone at v), the cells of X (sorted)
            // counted out of the band, as taken out before H: 0 passes, 1 not one cone over a
            // disk, 2 the contact. For H = U, X empty, the contact is the base faces' alone: a face
            // through v with a band cell across has that cell in U.
            const auto cone_contact = [&](const std::vector<size_t>& H,
                                          const std::vector<size_t>& X) -> int {
                const auto in_H = [&](const size_t t) {
                    return std::binary_search(H.begin(), H.end(), t);
                };
                const auto band = [&](const size_t t) {
                    return label_of(t) == 2 && !std::binary_search(X.begin(), X.end(), t);
                };
                // the cone's link: its vertices, edges, triangles
                std::set<size_t> lv;
                std::set<std::array<size_t, 2>> le;
                std::vector<std::array<size_t, 3>> base; // the face of each cell opposite v
                for (const size_t t : H) {
                    std::array<size_t, 3> o{};
                    int k = 0;
                    for (const size_t u : oriented_tet_vids(t)) {
                        if (u == v) continue;
                        o[size_t(k++)] = u;
                        lv.insert(u);
                    }
                    std::sort(o.begin(), o.end());
                    base.push_back(o);
                    for (int a = 0; a < 3; ++a)
                        for (int b = a + 1; b < 3; ++b) le.insert({{o[size_t(a)], o[size_t(b)]}});
                }
                // (2) one cone over a disk: the link connected (cells joined across faces
                // through v) with Euler characteristic 1
                {
                    std::vector<int> comp(H.size(), -1);
                    int nc = 0;
                    for (size_t i = 0; i < H.size(); ++i) {
                        if (comp[i] >= 0) continue;
                        std::vector<size_t> st{i};
                        comp[i] = nc;
                        while (!st.empty()) {
                            const size_t a = st.back();
                            st.pop_back();
                            for (size_t j = 0; j < H.size(); ++j) {
                                if (comp[j] >= 0) continue;
                                int shared = 0;
                                for (int x = 0; x < 3; ++x)
                                    shared += std::binary_search(
                                        base[j].begin(),
                                        base[j].end(),
                                        base[a][size_t(x)]);
                                if (shared == 2) {
                                    comp[j] = nc;
                                    st.push_back(j);
                                }
                            }
                        }
                        ++nc;
                    }
                    const long chi = long(lv.size()) - long(le.size()) + long(H.size());
                    if (nc != 1 || chi != 1) return 1;
                }
                // (3) D: H's faces with a band cell across, one closed disk; no other contact. On
                // the star as the retreat splits would leave it (moved), the base face of a cell
                // with a moved corner is D's (the band piece beyond it), and the contact is asked
                // at the link's other simplices only: a moved corner's split point is touched
                // only by the cells around its edge to v, on D's closure (every link triangle at
                // it is D's) and, if the edge is on the front, on the link's boundary.
                std::vector<std::array<size_t, 3>> D;
                for (const size_t t : H) {
                    for (int j = 0; j < 4; ++j) {
                        const Tuple f = tuple_from_face(t, j);
                        const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                        if (!(is_base(f) && has_moved(t)) &&
                            (!o || in_H(o->tid(*this)) || !band(o->tid(*this))))
                            continue;
                        std::array<size_t, 3> fv = get_face_vids(f);
                        std::sort(fv.begin(), fv.end());
                        D.push_back(fv);
                    }
                }
                bool contact = !D.empty();
                std::set<size_t> dv;
                std::map<std::array<size_t, 2>, int> de;
                for (const auto& f : D) {
                    for (const size_t u : f) dv.insert(u);
                    for (int a = 0; a < 3; ++a)
                        for (int b = a + 1; b < 3; ++b) ++de[{{f[size_t(a)], f[size_t(b)]}}];
                }
                if (contact) {
                    // D connected with Euler characteristic 1
                    std::vector<int> comp(D.size(), -1);
                    int nc = 0;
                    for (size_t i = 0; i < D.size(); ++i) {
                        if (comp[i] >= 0) continue;
                        std::vector<size_t> st{i};
                        comp[i] = nc;
                        while (!st.empty()) {
                            const size_t a = st.back();
                            st.pop_back();
                            for (size_t j = 0; j < D.size(); ++j) {
                                if (comp[j] >= 0) continue;
                                int shared = 0;
                                for (int x = 0; x < 3; ++x)
                                    shared +=
                                        std::find(D[j].begin(), D[j].end(), D[a][size_t(x)]) !=
                                        D[j].end();
                                if (shared == 2) {
                                    comp[j] = nc;
                                    st.push_back(j);
                                }
                            }
                        }
                        ++nc;
                    }
                    const long chi = long(dv.size()) - long(de.size()) + long(D.size());
                    contact = nc == 1 && chi == 1;
                }
                if (contact) {
                    // D's boundary (edges on one D face) and interior
                    std::set<size_t> dbv;
                    for (const auto& [e, n] : de)
                        if (n == 1) {
                            dbv.insert(e[0]);
                            dbv.insert(e[1]);
                        }
                    const auto other_cells_at = [&](const std::vector<size_t>& sig,
                                                    const bool want_band) {
                        // a cell outside H holding every vertex of sig, of the band or not
                        for (const size_t c : get_one_ring_tids_for_vertex(sig[0])) {
                            if (in_H(c) || band(c) != want_band) continue;
                            const auto cv = oriented_tet_vids(c);
                            bool all = true;
                            for (const size_t x : sig)
                                all = all && std::find(cv.begin(), cv.end(), x) != cv.end();
                            if (all) return true;
                        }
                        return false;
                    };
                    // the rest of the band touches H only on D's closure; v and its edges too,
                    // where H is one side of the cut star
                    std::set<size_t> hv = lv;
                    hv.insert(v);
                    std::set<std::array<size_t, 2>> he = le;
                    for (const size_t u : lv) he.insert({{std::min(u, v), std::max(u, v)}});
                    const auto at_moved = [&](const size_t a, const size_t b) {
                        return moved.count(a) > 0 || moved.count(b) > 0;
                    };
                    for (const size_t u : hv) {
                        if (moved.count(u)) continue;
                        if (!dv.count(u) && other_cells_at({u}, true)) contact = false;
                    }
                    for (const auto& e : he) {
                        if (at_moved(e[0], e[1])) continue;
                        if (!de.count(e) && other_cells_at({e[0], e[1]}, true)) contact = false;
                    }
                    // the non-band touches H only off D's interior
                    for (const size_t u : dv) {
                        if (moved.count(u)) continue;
                        if (!dbv.count(u) && other_cells_at({u}, false)) contact = false;
                    }
                    for (const auto& [e, n] : de) {
                        if (at_moved(e[0], e[1])) continue;
                        if (n == 2 && other_cells_at({e[0], e[1]}, false)) contact = false;
                    }
                }
                return contact ? 0 : 2;
            };
            if (unsplittable) {
                ++n_dry_refused;
                ++n_dry_by[9];
                continue;
            }
            // (2) and (3) of the star as the retreat splits would leave it (dry): cone_contact(), a
            // filter for which stars to list -- the splits keep the topology, and a listed star is
            // asked the ball rule when it retreats. The retreat itself: the ball rule (below).
            if (dry) {
                const int cc = cone_contact(U, {});
                if (cc != 0) {
                    refuse(n_star_refused[size_t(cc)], size_t(cc) - 1);
                    continue;
                }
            }
            // (4)
            if (!(bsum > 0.)) {
                refuse(n_star_refused[3], 2);
                continue;
            }
            // (5) the tags: the non-band's across U's boundary faces that are not held, without
            // their protected tags, one set; each cell takes it with its own protected tags
            std::optional<CellTag> base_tag;
            bool tags_ok = true;
            for (const size_t t : U) {
                for (int j = 0; j < 4 && tags_ok; ++j) {
                    const Tuple f = tuple_from_face(t, j);
                    if (held_face(f) || (is_base(f) && has_moved(t))) continue;
                    const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                    if (!o || in_U(o->tid(*this)) || label_of(o->tid(*this)) == 2) continue;
                    const CellTag b = without_protected(m_tet_attribute[o->tid(*this)].tag);
                    if (base_tag && *base_tag != b) tags_ok = false;
                    base_tag = b;
                }
            }
            const auto with_kept = [&](const size_t t, CellTag g) {
                const CellTag kept = m_offset_params.protected_kept(m_tet_attribute[t].tag);
                g.insert(kept.begin(), kept.end());
                return g;
            };
            if (tags_ok && base_tag && dry) {
                m_retreat_splits.push_back(v);
                ++n_listed;
                continue;
            }
            if (tags_ok && base_tag) {
                std::vector<std::pair<size_t, CellTag>> gt;
                for (const size_t t : U) gt.emplace_back(t, with_kept(t, *base_tag));
                const label_change::Refusal why = ball_refusal(gt);
                if (why != label_change::Refusal::None && !steps_ok(gt)) {
                    ++n_star_refused[why == label_change::Refusal::Sides ? 1 : 2];
                    continue;
                }
                for (const size_t t : U) {
                    flipped[t] = 1;
                    for (const size_t u : oriented_tet_vids(t)) corners.push_back(u);
                }
                flip(gt);
                to_non += U.size();
                ++n_star;
                n_star_cells += U.size();
                continue;
            }
            if (!dry) ++n_star_refused[4];
            // THE SURFACE CUT (see above): the star rounds' alone, whose split pass cuts
            if (!star_side) continue;
            const std::optional<HeldSurface> S = held_surface_at(v);
            if (!S) {
                refuse(n_two_refused[0], 3);
                continue;
            }
            // The sides; with a corner inside, B is cut first, at the corners where they are, and
            // the retreat splits come after: their split points then lie on B's new edges from v
            // where those cross the level set -- on the crossing curve, as the march puts them
            // (growth's crossing vertices). Split first, the cut's points would lie on chords
            // between two split points, off the curve by the chord's sag, the cause of the folds
            // at a crossing (findings 2026-11-24). So a star is asked as the retreat splits would
            // leave it (virt) only when no edge of it runs across B now.
            std::map<size_t, int> sd;
            bool across = false, virt = false;
            for (int pass = 0; pass < 2; ++pass) {
                sd.clear();
                for (const size_t t : U)
                    for (const size_t u : oriented_tet_vids(t))
                        if (!sd.count(u)) {
                            const auto it = virt ? moved.find(u) : moved.end();
                            sd[u] = u == v ? 0
                                           : held_surface_side(
                                                 *S,
                                                 it != moved.end() ? it->second
                                                                   : m_vertex_attribute[u].m_posf);
                        }
                across = false;
                for (const size_t t : U) {
                    const std::array<size_t, 4> vs = oriented_tet_vids(t);
                    for (size_t a = 0; a < 4; ++a)
                        for (size_t b = a + 1; b < 4; ++b)
                            if (sd[vs[a]] * sd[vs[b]] < 0) across = true;
                }
                if (pass == 1 || !dry || across) break;
                virt = true;
            }
            // per side of B, the non-band across U's boundary faces that are not held, with a
            // corner on that side; a face with corners on both is not cut, and refuses
            std::array<std::optional<CellTag>, 2> side_tag;
            bool straddle = false, agree = true;
            for (const size_t t : U) {
                for (int j = 0; j < 4; ++j) {
                    const Tuple f = tuple_from_face(t, j);
                    if (held_face(f) || (virt && is_base(f) && has_moved(t))) continue;
                    const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                    if (!o || in_U(o->tid(*this)) || label_of(o->tid(*this)) == 2) continue;
                    bool pos = false, neg = false;
                    for (const size_t x : get_face_vids(f)) {
                        pos = pos || sd[x] > 0;
                        neg = neg || sd[x] < 0;
                    }
                    if (pos && neg) straddle = true;
                    if (pos == neg) continue;
                    const CellTag b = without_protected(m_tet_attribute[o->tid(*this)].tag);
                    std::optional<CellTag>& st = side_tag[pos ? 0 : 1];
                    if (st && *st != b) agree = false;
                    st = b;
                }
            }
            if (straddle) {
                refuse(n_two_refused[1], 4);
                continue;
            }
            if (!agree || (across && (!side_tag[0] || !side_tag[1]))) {
                refuse(n_two_refused[2], 5);
                continue;
            }
            if (across && virt) {
                // the retreat splits first: the edge across B appears on the star they leave
                m_retreat_splits.push_back(v);
                ++n_listed;
                continue;
            }
            if (across) {
                m_surface_cuts.push_back(v);
                ++n_cut;
                continue;
            }
            if (dry) {
                m_retreat_splits.push_back(v);
                ++n_listed;
                continue;
            }
            // the cut star: each cell on one side, its corners there or on B. A cell with every
            // corner on B (inside its envelope: the cut and the retreat splits along B's new edges
            // from v leave such slivers) is on neither; either side is the surface's, its faces to
            // the other inside the envelope, so it takes the side of a cell of the star it shares a
            // face with (the first in tid order, passes until none changes), the halves' and the
            // envelope's tests deciding as for any cell. One with no such neighbour refuses.
            std::map<size_t, int> cs;
            for (const size_t t : U) {
                int s = 0;
                for (const size_t u : oriented_tet_vids(t))
                    if (sd[u] != 0) s = sd[u];
                cs[t] = s;
            }
            for (bool changed = true; changed;) {
                changed = false;
                for (const size_t t : U) {
                    if (cs[t] != 0) continue;
                    for (int j = 0; j < 4 && cs[t] == 0; ++j) {
                        const std::optional<Tuple> o =
                            tuple_from_face(t, j).switch_tetrahedron(*this);
                        if (o && in_U(o->tid(*this)) && cs[o->tid(*this)] != 0) {
                            cs[t] = cs[o->tid(*this)];
                            changed = true;
                        }
                    }
                }
            }
            std::array<std::vector<size_t>, 2> Hs;
            bool flat = false;
            for (const size_t t : U) {
                if (cs[t] == 0)
                    flat = true;
                else
                    Hs[cs[t] > 0 ? 0 : 1].push_back(t);
            }
            if (flat) {
                refuse(n_two_refused[3], 6);
                continue;
            }
            if ((!Hs[0].empty() && !side_tag[0]) || (!Hs[1].empty() && !side_tag[1])) {
                refuse(n_two_refused[2], 5);
                continue;
            }
            std::map<size_t, CellTag> nt;
            for (size_t s = 0; s < 2; ++s)
                for (const size_t t : Hs[s]) nt[t] = with_kept(t, *side_tag[s]);
            if (ball_refusal({nt.begin(), nt.end()}) != label_change::Refusal::None &&
                !steps_ok({nt.begin(), nt.end()})) {
                refuse(n_two_refused[4], 7);
                continue;
            }
            // the faces the retreat leaves between two tag sets, not held yet: B's from here
            struct NewHeld
            {
                size_t fid;
                std::array<size_t, 3> vids;
                LabelIds bits;
            };
            std::vector<NewHeld> nh;
            std::set<size_t> seen_f;
            bool in_env = true;
            for (const size_t t : U) {
                for (int j = 0; j < 4 && in_env; ++j) {
                    const Tuple f = tuple_from_face(t, j);
                    const size_t fid = f.fid(*this);
                    if (!seen_f.insert(fid).second || face_is_region(fid)) continue;
                    const std::optional<Tuple> o = f.switch_tetrahedron(*this);
                    if (!o) continue;
                    const size_t c = o->tid(*this);
                    if (!in_U(c) && label_of(c) == 2) continue; // the front
                    const CellTag& other = in_U(c) ? nt[c] : m_tet_attribute[c].tag;
                    if (other == nt[t]) continue;
                    NewHeld h{fid, get_face_vids(f), tag_boundary_labels(nt[t], other)};
                    FaceAttributes attr;
                    attr.labels_mut() = h.bits;
                    const std::shared_ptr<Envelope> env =
                        h.bits.none() ? nullptr
                                      : TetOptimizerMesh::surface_envelope_for_face(h.vids, attr);
                    const auto& VA = m_vertex_attribute;
                    if (!env || env->is_outside(
                                    std::array<Vector3d, 3>{
                                        {VA[h.vids[0]].m_posf,
                                         VA[h.vids[1]].m_posf,
                                         VA[h.vids[2]].m_posf}})) {
                        in_env = false;
                    }
                    nh.push_back(h);
                }
            }
            if (!in_env) {
                refuse(n_two_refused[5], 8);
                continue;
            }
            for (const size_t t : U) {
                flipped[t] = 1;
                for (const size_t u : oriented_tet_vids(t)) corners.push_back(u);
            }
            flip({nt.begin(), nt.end()});
            // tracked as the construction tracks a region boundary (assign_face_labels())
            for (const NewHeld& h : nh) {
                FaceAttributes& attr = m_face_attribute[h.fid];
                attr.m_is_surface_fs = true;
                attr.m_surface_class = INPUT_SURFACE_CLASS;
                attr.labels_mut() = h.bits;
                for (const size_t u : h.vids) {
                    m_vertex_extra[u].m_is_on_region = true;
                    m_vertex_attribute[u].m_is_on_surface = true;
                }
            }
            to_non += U.size();
            ++n_two;
            n_two_cells += U.size();
            n_two_held += nh.size();
        }
        logger().info(
            "\t[label cleanup growth] {}: whole-star retreats at held front vertices over "
            "front_conv "
            "beyond the level set: candidates {}, retreated {} ({} cells); refused: a corner "
            "inside "
            "{}, the ball rule's shape {}, an edge, a vertex or a held object {}, E would not fall "
            "{}, tags {}",
            where,
            n_star_cand,
            n_star,
            n_star_cells,
            n_star_refused[0],
            n_star_refused[1],
            n_star_refused[2],
            n_star_refused[3],
            n_star_refused[4]);
        if (star_side) {
            logger().info(
                "\t[retreat splits] {}: of the {} stars with a corner inside, {} pass every other "
                "test and are listed for the next round's splits, {} do not (not one cone {}, "
                "contact {}, E would not fall {}; tags, then: no held surface {}, a face across it "
                "{}, a side's tags {}, a cell on it {}, the halves {}, the envelope {}; a split "
                "onto an end {})",
                where,
                n_listed + n_dry_refused,
                n_listed,
                n_dry_refused,
                n_dry_by[0],
                n_dry_by[1],
                n_dry_by[2],
                n_dry_by[3],
                n_dry_by[4],
                n_dry_by[5],
                n_dry_by[6],
                n_dry_by[7],
                n_dry_by[8],
                n_dry_by[9]);
        }
        if (n_star_refused[4] > 0) {
            logger().info(
                "\t[surface cut] {}: of the {} stars refused on tags, {} listed for the cut, {} "
                "retreated ({} cells, {} faces of the held surface made); refused: no held surface "
                "{}, a boundary face across it {}, a side's tags {}, a cell on it {}, the ball "
                "rule "
                "{}, outside the envelope {}",
                where,
                n_star_refused[4],
                n_cut,
                n_two,
                n_two_cells,
                n_two_held,
                n_two_refused[0],
                n_two_refused[1],
                n_two_refused[2],
                n_two_refused[3],
                n_two_refused[4],
                n_two_refused[5]);
        }
    }
    m_unreachable_cells = n_unreachable;
    m_unreachable_where = unreachable_where;
    double e1 = e0;
    size_t band1 = band0, non1 = non0, nm1 = nm0;
    if (to_band + to_non > 0) {
        // What reads the front beyond the flipped cells' closure: the stored vertex order (the
        // collapse's link condition), from the tracked faces at the vertex, which changed only at
        // the flipped cells' corners; the band-region map, rebuilt as each turn rebuilds it;
        // DEBUG_crossings' snapshot, taken here so that the smoothing pass is compared with the
        // front it starts from.
        wmtk::vector_unique(corners);
        for (const size_t v : corners) m_vertex_attribute[v].m_order = compute_vertex_order(v);
        assign_band_regions(/*log=*/false);
        if (m_offset_params.debug_crossings && m_round > 0) {
            crossing_snapshot("label cleanup", true, true);
        }
        check_offset_membership("label cleanup"); // perform_sanity_checks only
        e1 = global_energy();
        band1 = label_components(2);
        non1 = label_components(0);
        nm1 = nonmanifold_front_edges();
    }
    logger().info(
        "\t[label cleanup] {}: {} | {} pass(es), flipped non-band -> band {}, band -> non-band {} "
        "| left after the last pass: {} cells with a front face, {} on the other side by the side "
        "test, of which {} skipped for eligibility, refused for no single tag {}, by the "
        "label-change test: no face-neighbour of one of the two types {}, an edge {}, a vertex {}, "
        "a held object {} ({} wholly inside the level set); slides across a held face {}, around a "
        "held curve edge {}, across a protected boundary {} | flips making a region boundary "
        "face front {}, held faces released at their flip (bounding no two regions) {} | "
        "E {:.9g} -> {:.9g} | "
        "components (face adjacency) band {} -> {}, non-band {} -> {} | non-manifold front edges "
        "(on more than two front faces) {} -> {}",
        where,
        mode,
        passes,
        to_band,
        to_non,
        n_cand,
        n_want,
        n_skip,
        n_refused_tag,
        n_refused[size_t(label_change::Refusal::Sides)],
        n_refused[size_t(label_change::Refusal::Edge)],
        n_refused[size_t(label_change::Refusal::Vertex)],
        n_refused[size_t(label_change::Refusal::Held)],
        n_unreachable,
        n_slides_face,
        n_slides_edge,
        n_slides_x,
        n_single_held,
        n_released,
        e0,
        e1,
        band0,
        band1,
        non0,
        non1,
        nm0,
        nm1);
    if (band1 != band0 || non1 != non0) {
        log_and_throw_error(
            "[label cleanup] {}: the flips changed the topology -- band components {} -> {}, "
            "non-band components {} -> {} -- which the label-change test forbids, a bug",
            where,
            band0,
            band1,
            non0,
            non1);
    }
    return to_band + to_non;
}

bool TopoOffsetTetMesh::optimize_offset_loop(
    const bool final_stage,
    const bool refine,
    const std::string& label,
    const int max_turns,
    const bool turned_free)
{
    // One loop: TetWild's operation groups (split / collapse / swap, each followed by smoothing)
    // with the front placed by the offset objective inside the smoothing passes. No envelope
    // holds the front in the loop, neither the operations nor the smoothing; only a TetWild pass
    // holds it to one (build_offset_envelope()).
    const int rounds = std::max(1, m_offset_params.max_rounds);
    const int a_iters = std::max(1, m_offset_params.max_iterations);
    check_no_vertex_on_both_surfaces("construction");
    audit_surface_containment("construction");
    m_unreachable_cells = 0; // each loop judges its own target (growth_mode's stages)
    needle_scan("after construction, before the loop");
    assign_band_regions();
    m_front_gradient_reference = front_gradient_linf();
    logger().info(
        "\tLOOP: TetWild's operation groups with the front placed inside their "
        "smoothing passes | front energy-gradient reference {:.6g} | ONE criterion: the RMS "
        "relative error over a stencil_order {} stencil ({} points per face, "
        "EXPERIMENTAL_stencil_type {}) against front_conv {:.6g} ({:.6g} x the configured "
        "target_distance)",
        m_front_gradient_reference,
        m_offset_params.stencil_order,
        stencil_points_per_face(),
        m_offset_params.stencil_type,
        m_offset_params.front_conv,
        m_offset_params.front_conv_rel);
    logger().info(
        "\t[offset envelope] the loop's operations and smoothing do not hold the offset surface "
        "to an envelope; a TetWild pass does (eps envelope_size {:.6g})",
        m_offset_params.envelope_size);
    (void)rounds;
    // max_turns > 0: growth_mode "smart"'s attempt (smart_growth_attempts) in place of max_rounds.
    const int budget = max_turns > 0 ? max_turns : std::max(1, m_offset_params.max_rounds);
    const char* budget_name = max_turns > 0 ? "smart_growth_attempts" : "max_rounds";
    // One turn is TetWild's operation groups, run here rather than through mesh_improvement().
    // What mesh_improvement() adds and is left out here on purpose is its stall response, which
    // refines around the worst elements: a moving front stretches cells by design.
    // interleaved_smoothing true is TetWild's shape of a turn: three groups, each one operation
    // pass followed by k smoothing passes. With it false (the default is true), a turn is ONE
    // group -- split, collapse and swap back to back -- followed by one smoothing block of
    // num_smoothing_passes. Why the switch reaches the loop: measured on the
    // deliverable cube at target_distance_rel 1e-2 / front_conv_rel 1e-4, of the six smoothing
    // passes per turn only the first after the split moved the front from turn 5 on; the other five
    // never moved a vertex across the bar, moved the background under 2% of its target edge length,
    // and cost 63% of the turn (43 of 68 s). What the combined group changes, to be measured and
    // not argued: the collapse and swap energy rules judge a front the split pass has not been
    // placed since.
    const bool interleaved = m_params.interleaved_smoothing;
    const int k = std::max(
        1,
        interleaved ? m_params.interleaved_smoothing_passes : m_params.num_smoothing_passes);
    const std::vector<std::array<int, 4>> groups =
        interleaved
            ? std::vector<std::array<int, 4>>{{{1, 0, 0, k}}, {{0, 1, 0, k}}, {{0, 0, 1, k}}}
            : std::vector<std::array<int, 4>>{{{1, 1, 1, k}}};
    const std::vector<const char*> group_names =
        interleaved ? std::vector<const char*>{"split", "collapse", "swap"}
                    : std::vector<const char*>{"ops"};
    logger().info(
        "\tTurn shape: {}",
        interleaved
            ? fmt::format(
                  "INTERLEAVED -- split, collapse, swap, each followed by {} smoothing "
                  "pass(es)",
                  k)
            : fmt::format(
                  "COMBINED -- split, collapse, swap back to back, then {} smoothing pass(es) "
                  "(interleaved_smoothing false)",
                  k));
    compute_vertex_partition_morton();
    // EXPERIMENTAL_settle_refinement: the settle test refines and exits (settle_refinement_turn());
    // the energy criterion's refinable sets, its sizing-floor warnings and its exit do not act.
    // settle_e_prev is the offset energy at the end of the previous turn, for turn 1 before its
    // first group.
    const bool settle = m_offset_params.settle_refinement;
    double settle_e_prev = 0.;
    // The turn line: max AMIPS, the exit test's measure and the diagnostics, at the end of every
    // turn and for the exit test at entry (turn 0).
    const auto log_turn_line = [&](const int turn,
                                   const double amips,
                                   const double bar,
                                   const EnergyCriterion& ec) {
        const Vector3d wx = ec.worst_vid != static_cast<size_t>(-1)
                                ? m_vertex_attribute[ec.worst_vid].m_posf
                                : Vector3d::Zero();
        if (ec.ring_exit) {
            // front_measure "vertex_ring": the ring measure is the exit test; the face measure
            // and the vertex measure are the same numbers the face mode prints, as diagnostics.
            const Vector3d rx = ec.worst_ring_vid != static_cast<size_t>(-1)
                                    ? m_vertex_attribute[ec.worst_ring_vid].m_posf
                                    : Vector3d::Zero();
            logger().info(
                "======== turn {} / {}: max AMIPS {:.4} (stop {:.4}) | {} max "
                "{:.4}x the bar (avg {:.4}x) (worst v{} at ({:.4}, {:.4}, {:.4})) over {} "
                "front vertices, {} rings unmeasurable, {} unmeasurable in all (the exit test) | "
                "diagnostic: faces max {:.4}x (avg {:.4}x), {} faces over the bar of {}; front "
                "vertices max {:.4}x (avg {:.4}x), {} not placed of {} | vertices over the bar: "
                "{}, refinable {} (at the sizing floor {}) ========",
                turn,
                budget,
                amips,
                bar,
                ec.ring_name(),
                ec.max_ring,
                ec.avg_ring(),
                ec.worst_ring_vid,
                rx.x(),
                rx.y(),
                rx.z(),
                ec.n_rings,
                ec.n_rings_unmeasurable,
                ec.n_unmeasurable,
                ec.max_face,
                ec.avg_face(),
                ec.n_faces_over,
                ec.n_faces,
                ec.max_vertex,
                ec.avg_vertex(),
                ec.n_unplaced,
                ec.n_vertices,
                ec.n_rings_over,
                ec.refinable_vertices.size(),
                ec.n_rings_at_floor);
        } else {
            logger().info(
                "======== turn {} / {}: max AMIPS {:.4} (stop {:.4}) | front vertices "
                "max {:.4}x the bar (avg {:.4}x) (worst v{} at ({:.4}, {:.4}, {:.4})) "
                "(diagnostic), faces max {:.4}x (avg {:.4}x), {} unmeasurable (the exit test) | {} "
                "vertices, {} faces | faces over the bar: {}, of which {} with all corners placed "
                "(worst {:.4}x, centroid ({:.4}, {:.4}, {:.4})) | refinable faces {} (at the "
                "sizing floor {}) ========",
                turn,
                budget,
                amips,
                bar,
                ec.max_vertex,
                ec.avg_vertex(),
                ec.worst_vid,
                wx.x(),
                wx.y(),
                wx.z(),
                ec.max_face,
                ec.avg_face(),
                ec.n_unmeasurable,
                ec.n_vertices,
                ec.n_faces,
                ec.n_faces_over,
                ec.n_faces_over_placed,
                ec.max_face_placed,
                ec.worst_placed_centroid.x(),
                ec.worst_placed_centroid.y(),
                ec.worst_placed_centroid.z(),
                ec.refinable.size(),
                ec.n_at_floor);
        }
    };
    const auto hold_for_folds = [&](const int turn, bool resolved) -> bool {
        // EXPERIMENTAL_exit_no_folds: no exit while a fold remains (fold_test(), through
        // count_folds()): an edge with two offset faces whose normals out of the band are within
        // foldover_angle of opposite, one of the two more than foldover_angle from the field's
        // normal at its centroid (front_face_field_angle()); a face that cannot be measured
        // counts as turned, so the exit is never released on what was not measured. The vertex exit
        // tests the front's vertices only; a flat sheet of inner cells within front_conv of the
        // level set passes it. MEASURED (cube_in at 0.45, front_conv 5%, 30 runs, 8 threads): one
        // run exited with an inner region of 0.5% of the target's volume, every front point within
        // 0.76 front_conv, 5 real folds; 5-7 of each batch's 28-30 exits had 1-5 real folds.
        //
        // Why two opposite faces that both follow the field are no fold (a ridge edge): where the
        // level set itself has a ridge sharper than 30 degrees, the correct front has such an
        // edge, and holding the exit for every pair of opposite faces (the key until 2026-10-27)
        // held such runs to the turn cap. MEASURED offline (every turn of the 10-26 batch held
        // for the pairs: 117 turns of 31 runs, d exact): in the 4 runs held to the 30-turn cap
        // (p70565 piece17 and input1, inward at 0.5 and 0.25 delta_1, 10%), 845 of 858 pairs had
        // both faces within 10 degrees of the field, on a level set 7.7 to 27 degrees sharp
        // there; the other 13, at 87 to 131 degrees, were at 2 early turns. In the 27 runs that
        // resolved, every one of the 74 pairs of their 32 held turns had a face 32 to 161
        // degrees from the field (median 108), though 73 had every
        // corner, edge midpoint and centroid of both faces within front_conv of the level set: a
        // test of the faces' distance instead would have let 31 of those 32 turns exit. MEASURED
        // with this rule (those 31 runs, 8 threads): all 31 resolved; the 4 in 38 turns against
        // 120 at the cap, each releasing once, 35 ridge edges whose faces lay within 0.57
        // front_conv of the level set, within 13.1 degrees of the field, on a level set 7.7 to 31.4
        // degrees sharp there; the 27 released none and exited with no fold. The counts are logged
        // every turn, the key on or off, so a run without it shows what it exited with.
        if (!m_region_sides.empty()) {
            logger().info(
                "\t[crossing step] turn {}: moves solved on a chart of the held surface so far {}, "
                "by the engine's step for want of one {} (no region side within reach {}, no face "
                "under the vertex {}, a patch not a disk {}, a degenerate image {}, the start off "
                "the chart {})",
                turn,
                m_crossing_chart_solved.load(),
                m_crossing_engine_step.load(),
                m_crossing_chart_why[0].load(),
                m_crossing_chart_why[1].load(),
                m_crossing_chart_why[2].load(),
                m_crossing_chart_why[3].load(),
                m_crossing_chart_why[4].load());
            logger().info(
                "\t[region sides] turn {}: moves and collapses refused so far for taking a cell "
                "outside the band past its region's input: {}",
                turn,
                m_region_side_refused.load());
        }
        {
            const FoldCount fc = count_folds();
            logger().info(
                "\t[exit folds] turn {}: folds {}{}",
                turn,
                fc.folds,
                resolved && fc.folds > 0
                    ? (m_offset_params.exit_no_folds
                           ? " -- the exit test passes; held for the folds"
                           : " -- the exit test passes; EXPERIMENTAL_exit_no_folds is off")
                    : "");
            if (fc.ridge_edges > 0) {
                logger().info(
                    "\t[exit ridge edges] turn {}: {} edges with two opposite offset faces both "
                    "within foldover_angle {} degrees of the field (not folds); their faces reach "
                    "{:.4} degrees",
                    turn,
                    fc.ridge_edges,
                    m_offset_params.foldover_angle,
                    fc.ridge_max_angle);
            }
            const bool held = resolved && m_offset_params.exit_no_folds && fc.folds > 0;
            m_exit_held_by_folds = held ? fc.folds : 0;
            if (held) resolved = false;
        }
        return resolved;
    };
    // A loop that passed the exit test (after `turns` turns; 0: the test at entry) leaves here.
    const auto leave = [&](const int turns,
                           const EnergyCriterion& ec,
                           const double amips,
                           const double bar) -> bool {
        // turned_free (growth_mode "smart"): a converged loop with an offset face turned from the
        // field has failed,
        // judged here, before the verdict and the final TetWild pass, which it does not get.
        if (turned_free) {
            const TurnedFaceCensus fc = turned_face_census();
            if (fc.n_turned > 0) {
                logger().warn(
                    "[{}] converged at target_distance {:.6g} after {} turn(s), but {} of {} "
                    "offset faces are turned from the field (more than foldover_angle {} degrees "
                    "from "
                    "grad d; the worst {:.4g} degrees, at ({:.4}, {:.4}, {:.4}))",
                    label,
                    m_offset_params.target_distance,
                    turns,
                    fc.n_turned,
                    fc.n_faces,
                    m_offset_params.foldover_angle,
                    fc.worst,
                    fc.worst_at[0],
                    fc.worst_at[1],
                    fc.worst_at[2]);
                return false;
            }
        }
        if (!final_stage) {
            // The init_optimize loop ends here; the final pass and the verdict belong to the
            // ordinary loop that follows it.
            logger().info(
                "[{}] converged at target_distance {:.6g} after {} turn(s): {}{} max {:.4}x the "
                "bar over {} front vertices, max AMIPS {:.4}",
                label,
                m_offset_params.target_distance,
                turns,
                settle ? "settled, no front face over the bar (EXPERIMENTAL_settle_refinement); "
                         "diagnostic: "
                       : "",
                ec.ring_exit ? std::string(ec.ring_name()) : std::string("faces"),
                (ec.ring_exit ? ec.max_ring : ec.max_face) / ec.bar,
                ec.n_vertices,
                amips);
            return true;
        }
        m_energy_verdict = ec;
        m_converged = true;
        // Provisional: the final pass below overwrites both when it runs. The verdict at the
        // end of optimize_offset() requires this AND the front's.
        m_quality_max_amips = amips;
        m_quality_converged = amips < bar;
        if (settle) {
            logger().info(
                "The front is resolved after {} iteration(s): the turn settled and no front "
                "face is more than front_conv from the level set "
                "(EXPERIMENTAL_settle_refinement); offset faces max {:.4}x with {} over the "
                "bar (diagnostic); front vertices max {:.4}x (diagnostic); max AMIPS {:.4} "
                "against stop {:.4}",
                turns,
                ec.max_face / ec.bar,
                ec.n_faces_over,
                ec.max_vertex / ec.bar,
                amips,
                bar);
        } else if (ec.ring_exit) {
            logger().info(
                "The front is resolved after {} iteration(s): every front "
                "vertex's {} within the bar (rings max {:.4}x), nothing unmeasurable; offset "
                "faces max {:.4}x with {} over the bar (diagnostic); front vertices max {:.4}x "
                "(diagnostic); max AMIPS {:.4} against stop {:.4}",
                turns,
                ec.ring_name(),
                ec.max_ring / ec.bar,
                ec.max_face / ec.bar,
                ec.n_faces_over,
                ec.max_vertex / ec.bar,
                amips,
                bar);
        } else {
            logger().info(
                "The front is resolved after {} iteration(s): every offset face "
                "within the bar (faces max {:.4}x), nothing unmeasurable; front vertices max "
                "{:.4}x (diagnostic); max AMIPS {:.4} against stop {:.4}",
                turns,
                ec.max_face / ec.bar,
                ec.max_vertex / ec.bar,
                amips,
                bar);
        }
        if (amips >= bar) {
            logger().info(
                "======== final pass, TetWild with the front held in its envelope: max AMIPS "
                "{:.6g} >= stop_energy {} "
                "========",
                amips,
                m_params.stop_energy);
            m_round = turns + 1;
            const double final_amips = tetwild_pass("final pass", a_iters, true);
            m_quality_max_amips = final_amips;
            m_quality_converged = final_amips < m_params.stop_energy;
            logger().log(
                m_quality_converged ? spdlog::level::info : spdlog::level::warn,
                "\t[final pass] max element quality {:.4} (stop {:.4}) -> {}",
                final_amips,
                optimization_stop_metric(),
                m_quality_converged ? "ok" : "STILL OVER: the run does not converge");
            // Under DEBUG_remote_output the "final" frame at the end of optimize_offset() is
            // this mesh.
            if (m_offset_params.debug_output && !remote_frames()) {
                write_optimization_debug_output(fmt::format("end_{}F", turns + 1));
            }
        } else if (m_params.coarsen_pass && coarsen_no_rise()) {
            // No final pass is needed, and the coarsening runs anyway under
            // EXPERIMENTAL_coarsen_guard "no_rise" (Spencer, 2026-10-28: "coarsening happens
            // regardless of whether the final tetwild pass is done"): the final pass's setup
            // and guard, coarsen_mesh() alone.
            logger().info(
                "======== final coarsening, the front held in its envelope (no final pass: "
                "max AMIPS {:.6g} < stop_energy {}) ========",
                amips,
                m_params.stop_energy);
            m_round = turns + 1;
            const double after = tetwild_pass("final coarsening", 0, true);
            m_quality_max_amips = after;
            m_quality_converged = after < m_params.stop_energy;
            logger().log(
                m_quality_converged ? spdlog::level::info : spdlog::level::warn,
                "\t[final coarsening] max element quality {:.4} (stop {:.4}) -> {}",
                after,
                optimization_stop_metric(),
                m_quality_converged ? "ok" : "OVER: the run does not converge");
            if (m_offset_params.debug_output && !remote_frames()) {
                write_optimization_debug_output(fmt::format("end_{}C", turns + 1));
            }
        }
        return true;
    };
    // The exit test at entry (Uday 2026-11-23): before any of the loop's work, pre_smooth
    // included, the test every turn ends with, reported as turn 0 -- in 3D the end of turn 0, the
    // TetWild pass on the mesh as constructed (optimize_construction_pass(), run before this
    // loop). A mesh that passes it leaves by the exit path of a turn that passed. The settle test
    // sees a turn of length zero (dE = 0, settled under every settle test); nothing is halved, the
    // halving answering a turn's operations, and there were none. So a mesh that fails the test
    // runs the loop exactly as without it: the test changes nothing (energy_criterion() writes
    // only its own locals, count_folds() and settle_metric() are const, settle_refinement_turn()
    // halves and lists splits only with refine_now). Why: label_growth can hand the loop a front
    // that already passes, and the loop ran at least one turn on it. MEASURED (screw15_in at 0.25
    // delta_1, label_growth, 7adaf0973a): every one of growth's 6876 front vertices on the level
    // set, none over front_conv after turn 0 (the worst 0.93 bars), then turn 1's smoothing moved
    // 68 of them up to 3.11 bars off and the loop exited at turn 7. That front had 2 fold faces at
    // entry, so this test does not shorten that run.
    m_iterations_used = 0;
    m_loop_turns = 0;
    {
        const double amips = std::get<0>(optimization_quality_stats());
        const double bar = optimization_stop_metric();
        const EnergyCriterion ec = energy_criterion();
        log_turn_line(0, amips, bar, ec);
        double no_turn = std::numeric_limits<double>::quiet_NaN(); // a turn of length zero
        const bool resolved = hold_for_folds(
            0,
            settle ? settle_refinement_turn(0, no_turn, /*refine_now=*/false) : ec.converged());
        if (resolved) return leave(0, ec, amips, bar);
    }
    // One turn of grace after the field is lowered: refine_front_by_halving() lowers sizing
    // scalars at the end of a turn, and the split pass
    // that realizes them does not run until the NEXT turn.
    if (m_offset_params.pre_smooth) {
        // One smoothing block on the constructed mesh before turn 1's split pass: the same
        // block every operation group is followed by. Frames are r0S*.
        m_round = 0;
        logger().info(
            "\t[pre_smooth] one smoothing block before turn 1: {} interleaved smoothing pass(es)",
            k);
        loop_group({{0, 0, 0, k}}, "pre_smooth");
    }
    op_accounting_reset(); // the [ops accounting] lines are per turn, from turn 1's first op
    m_split_order_waits = 0; // and so are the [split order] lines
    m_split_off_longest = 0;
    m_swap_scoring_checked = 0; // and the [swap scoring] lines
    m_swap_scoring_mismatch = 0;
    for (int it = 0; it < budget; ++it) {
        m_round = it + 1;
        m_iterations_used = it + 1;
        m_loop_turns = it + 1;
        for (size_t gi = 0; gi < groups.size(); ++gi) {
            ++m_smooth_group; // see VertexExtra::m_front_change
            // E before and after each group, the descent check (a collapse or swap group may not
            // raise it; a split group may).
            // The exact rules' value table, sized to the mesh as it is now (see
            // ExactBandIntegral::reserve_values()).
            if (m_band_exact) m_band_exact->reserve_values(2 * tet_capacity());
            for (const auto& eb : m_region_band_exact) eb->reserve_values(2 * tet_capacity());
            const double energy_before_group = global_energy();
            // EXPERIMENTAL_band_volume_rule "surface": the settle test reads O*, the max over the
            // stencil points of (d - delta)^2 (stencil_max_sq_error()), not the energy.
            if (settle && it == 0 && gi == 0) {
                settle_e_prev = settle_metric();
            }
            const int vol_c0 = m_volume_reject_collapse.load(),
                      vol_s0 = m_volume_reject_swap.load(), vol_p0 = m_volume_reject_split.load();
            const int tie_c0 = m_plastic_tie_collapse.load(), tie_s0 = m_plastic_tie_swap.load();
            const int fold_c0 = m_turned_reject_collapse.load(),
                      fold_s0 = m_turned_reject_swap.load(),
                      fold_m0 = m_turned_reject_smooth.load();
            if (gi == 1) needle_scan("collapse pass");
            if (!interleaved) needle_scan("combined ops pass");
            // [energy step] lines: the group's baseline here, then one per smoothing pass from
            // smoothing_pass_done() (see log_energy_step()).
            m_energy_step_turn = it + 1;
            m_energy_step_group = group_names[gi];
            m_energy_step_first = true;
            log_energy_step("start");
            loop_group(groups[gi], fmt::format("turn {} {} group", it + 1, group_names[gi]));
            m_energy_step_turn = 0;
            // Per group, so a containment violation is attributed to the pass that made it
            // rather than found at the end of the run. Same gate as the shared sanity check.
            if (m_params.perform_sanity_checks) {
                audit_surface_containment(fmt::format("turn {} after {}", it + 1, group_names[gi]));
            }
            {
                const double energy_after_group = global_energy();
                logger().info(
                    "\t[band volume energy] turn {} {} group: E {:.10g} -> {:.10g} ({:+.4g}) | "
                    "refused for raising E over the changed cells (the only rule): {} collapses, "
                    "{} swaps, {} splits",
                    it + 1,
                    group_names[gi],
                    energy_before_group,
                    energy_after_group,
                    energy_after_group - energy_before_group,
                    m_volume_reject_collapse.load() - vol_c0,
                    m_volume_reject_swap.load() - vol_s0,
                    m_volume_reject_split.load() - vol_p0);
                if (turned_reject_active()) {
                    logger().info(
                        "\t[op reject] turn {} {} group: refused for raising the offset faces "
                        "turned from the field (growth_mode individual_op_reject): {} collapses, "
                        "{} offset-surface "
                        "flips, {} smoothing moves",
                        it + 1,
                        group_names[gi],
                        m_turned_reject_collapse.load() - fold_c0,
                        m_turned_reject_swap.load() - fold_s0,
                        m_turned_reject_smooth.load() - fold_m0);
                }
                if (m_plastic_active) {
                    logger().info(
                        "\t[plastic tie] turn {} {} group: {} swaps refused outright, {} collapses "
                        "not gated by the energy (all-plastic, plastic_tie())",
                        it + 1,
                        group_names[gi],
                        m_plastic_tie_swap.load() - tie_s0,
                        m_plastic_tie_collapse.load() - tie_c0);
                }
            }
        }
        consolidate_mesh();
        m_cross_valid = false; // DEBUG_crossings: consolidation renumbered the vertices
        assign_band_regions();
        const double amips = std::get<0>(optimization_quality_stats());
        const double bar = optimization_stop_metric();
        const EnergyCriterion ec = energy_criterion();
        log_turn_line(it + 1, amips, bar, ec);
        // Faces over the bar with every corner at the sizing floor block the exit (they are over
        // the bar) and no refinement will ever take them, so a run that keeps them never
        // converges: a warning, every turn they exist. The turn line's "at the sizing floor"
        // count also holds faces whose corners are ABOVE the floor and whose longest edge the
        // split pass will shorten -- on the deliverable cube at target_distance_rel 1e-2 /
        // front_conv_rel 1e-4, every face it counted in turns 2, 4 and 5 (2, 2 and 16) was of
        // that kind, with corner scalars down to 0.0625 against a floor of 0.002 -- so the same
        // line says which, at info when none is at the floor. A turn with neither says nothing
        // beyond its turn line.
        //
        // Under the ring measure the same line names the VERTICES over the bar at the floor,
        // always a warning: the vertex form of the halving has no chord rule, so every vertex it
        // cannot take is one nothing will ever take.
        if (!settle && ec.n_at_floor > 0) {
            logger().log(
                ec.n_corners_at_floor > 0 ? spdlog::level::warn : spdlog::level::info,
                "\t[sizing floor] turn {}: {}",
                it + 1,
                ec.sizing_floor_fact());
        }
        if (!settle && ec.ring_exit && ec.n_rings_at_floor > 0) {
            logger().warn("\t[sizing floor] turn {}: {}", it + 1, ec.sizing_floor_fact());
        }
        // Every place a proposed swap can be turned down, counted for this turn. See
        // TetOptimizerMesh::SwapReject: this is instrumentation for why an offset-surface flip
        // is never accepted, and the counters are reset each turn so the line is per-turn.
        logger().info("\t[swap reject] turn {}: {}", it + 1, swap_reject_report());
        swap_counters_reset();
        // Every split, collapse and swap this turn attempted, each ended at exactly one named
        // place; see TetOptimizerMesh::op_accounting_report(). A line warns when a refusal was
        // made that no counter named -- that is a silent refusal site, i.e. a defect in the
        // accounting, and it should not exist.
        for (const OpKind k :
             {OpKind::split,
              OpKind::collapse,
              OpKind::swap_32,
              OpKind::swap_44,
              OpKind::swap_56,
              OpKind::swap_face}) {
            logger().log(
                op_accounting_unexplained(k) ? spdlog::level::warn : spdlog::level::info,
                "\t[ops accounting] turn {} {}",
                it + 1,
                op_accounting_report(k));
        }
        op_accounting_reset();
        // See split_edge_before(): splits that waited for a longer edge, and splits that
        // committed off the longest edge of an incident tet anyway -- every longer edge was under
        // the gate, which the order does not forbid. That count is NOT the threads defect: the
        // halving grades the sizing field, and the serial pass commits the same kind from turn 2
        // on (cube 1e-2 / 1e-4: 0, 379, 1577, 4573, 10539, 10843, 8298 per turn).
        logger().info(
            "\t[split order] turn {}: waited {} | committed off the longest edge {}",
            it + 1,
            m_split_order_waits.exchange(0),
            m_split_off_longest.exchange(0));
        logger().info("\t[flip funnel] turn {}: {}", it + 1, flip_funnel_report());
        flip_funnel_reset();
        // perform_sanity_checks only: m_is_on_offset against the labels, whole mesh. Free when
        // the key is off, which is the default.
        check_offset_membership(fmt::format("turn {}", it + 1).c_str());
        // Not gated on the key: silent unless a face lookup actually missed this run.
        report_offset_face_lookup_misses(fmt::format("turn {}", it + 1).c_str());
        // perform_sanity_checks only: the case search's and the face gate's scores of the cells
        // they picked, against the same cells read on the mesh (swap_scoring_check()). Each
        // mismatch warned as it happened, the first 8 per turn.
        if (m_params.perform_sanity_checks) {
            const long long checked = m_swap_scoring_checked.exchange(0);
            const long long bad = m_swap_scoring_mismatch.exchange(0);
            logger().log(
                bad > 0 ? spdlog::level::warn : spdlog::level::info,
                "\t[swap scoring] turn {}: {} of {} swap(s) scored before their cells existed "
                "read differently on the mesh{}",
                it + 1,
                bad,
                checked,
                bad > 8 ? fmt::format(" ({} not listed)", bad - 8) : std::string());
        }
        if (!settle && !refine &&
            (!ec.refinable.empty() || (ec.ring_exit && ec.n_rings_over > 0))) {
            logger().info(
                "\t[resolution] turn {}: {} -- no refinement ({} front vertex(es) / {} face(s) "
                "over the bar left as they are)",
                it + 1,
                label,
                ec.n_rings_over,
                ec.refinable.size());
        }
        if (!settle && refine && !ec.refinable.empty()) {
            // Refinement is the halving, and only the halving: every refinable face has the
            // sizing scalar at its corners halved.
            const size_t n = refine_front_by_halving(ec.refinable);
            logger().info(
                "\t[resolution] turn {}: {} front face(s) {} whose RMS "
                "relative error over {} stencil point(s) is over the bar (worst placed {:.4}x, "
                "centroid ({:.4}, {:.4}, {:.4})) -> sizing scalar halved at {} vertices",
                it + 1,
                ec.refinable.size(),
                "(placed or not)",
                stencil_points_per_face(),
                ec.max_face_placed,
                ec.worst_placed_centroid.x(),
                ec.worst_placed_centroid.y(),
                ec.worst_placed_centroid.z(),
                n);
        }
        if (!settle && refine && ec.ring_exit && ec.n_rings_over > 0) {
            // front_measure "vertex_ring": the halving takes each vertex over the bar, that
            // vertex alone. refinable is empty in this mode, so the face line above is silent.
            const size_t n = refine_front_by_halving(ec.refinable_vertices);
            logger().info(
                "\t[resolution] turn {}: {} front vertex(es) whose {} (the RMS of the face "
                "measures of its incident offset faces, each face weighted equally) is over the "
                "bar, {} of them at the sizing floor (worst {:.4}x) -> sizing scalar halved at {} "
                "vertices",
                it + 1,
                ec.n_rings_over,
                ec.ring_name(),
                ec.n_rings_at_floor,
                ec.max_ring,
                n);
        }
        // EXPERIMENTAL_settle_refinement: the settle test, the face test and the halving; true
        // when the loop may exit, which then replaces EnergyCriterion::converged() below.
        const bool settle_exit = settle && settle_refinement_turn(it + 1, settle_e_prev, refine);
        // At a settled turn the last clean-up's refusals are no longer the front on its way.
        if (settle && m_turn_settled) check_level_set_reachable(fmt::format("turn {}", it + 1));
        // The turn's "end" frame is written HERE, after the refinement, not before it: it is the
        // turn's final state, so what it carries is the sizing field the halving just lowered.
        // 3D ONLY; 2D still writes its end frame before the refinement. See .claude/CLAUDE.md.
        if (m_offset_params.debug_output) {
            write_optimization_debug_output(fmt::format("end_{}S", it + 1));
        }
        // Termination: every offset face's measure within the bar and nothing unmeasurable
        // (EnergyCriterion::converged()) -- then quality with the front held in its envelope
        // (below). The face measure is the one quantity the smoothing minimises and the refinement
        // reads; the vertex measure is reported on the turn line and in the verdict, and tested
        // nowhere. Nothing refinable is implied, a refinable face being over the bar. Under
        // front_measure "vertex_ring" the tested measure is every front vertex's ring measure
        // instead, and the face measure joins the vertex measure as a diagnostic
        // (EnergyCriterion::ring_exit).
        //
        // The loop exits on the FIRST turn that meets the criterion. It used to additionally
        // demand that the previous turn lowered no sizing scalar -- one turn of hysteresis,
        // which given that the exit required an empty refinable set amounted to two
        // consecutive turns without a lowering, the second of them converged. That was dropped
        // because it cost many turns waiting for two to line up, and TetWild's loop takes the
        // same choice: it breaks the moment its max energy is under stop_energy, that number
        // being a property of the mesh it is holding, where refinable is a request for work on
        // the next turn.
        //
        // EXPERIMENTAL_settle_refinement: the settle exit (settled, no front face more than
        // front_conv from the level set) in place of converged(); the criterion's measures are
        // then diagnostics.
        bool resolved = settle ? settle_exit : ec.converged();
        resolved = hold_for_folds(it + 1, resolved);
        if (resolved) return leave(it + 1, ec, amips, bar);
    }
    check_level_set_reachable("the loop's end");
    logger().warn(
        "The loop did not converge in {} turns ({}){}",
        budget,
        budget_name,
        label.empty() ? std::string()
                      : fmt::format(
                            " -- {} at target_distance {:.6g}",
                            label,
                            m_offset_params.target_distance));
    log_front_profile(energy_criterion().worst_vid);
    return false;
}

double TopoOffsetTetMesh::tetwild_pass(const char* what, const int max_its, const bool coarsen)
{
    // The final envelopes -- the front's envelope (build_final_envelopes()); every other tracked
    // surface stays in the loop's envelopes, where build_envelopes() captured it. TetWild's own
    // rules (m_op_rules: the smoother's raw AMIPS sum, the operations' max of AMIPS^3), no band
    // term, no plastic medium (AMIPS against the regular tet); the front smoothed inside its
    // envelope like any held vertex.
    build_final_envelopes();
    m_tetwild_pass = true;
    // TetWild's own rules for the operations and the smoother (m_op_rules).
    const OpRules rules_was = m_op_rules;
    m_op_rules = OpRules::TetWild;
    const bool plastic_was = m_plastic_active;
    m_plastic_active = false;
    // DEBUG_remote_output: the pass's start frame; its iterations' frames come from
    // optimization_iteration_done().
    if (remote_frames()) {
        write_debug_frame(fmt::format("{}r{}F_start", m_frame_prefix, m_round));
    }
    // The coarsening pass at mesh_improvement()'s end (coarsen_mesh()) runs where coarsen_pass
    // allows it: under EXPERIMENTAL_coarsen_guard "bar" (the default) at the end of every TetWild
    // pass; under "no_rise" only where the caller asks for it -- the final pass, or the final
    // coarsening -- the construction pass never coarsening. Its collapses are judged by
    // collapse_after_connectivity()'s coarsening guard.
    const bool no_rise = coarsen_no_rise();
    const bool coarsen_was = m_params.coarsen_pass;
    if (no_rise) m_params.coarsen_pass = coarsen && coarsen_was;
    m_coarsen_reject_amips = 0;
    m_coarsen_reject_offset = 0;
    const double o_star_before = no_rise && m_params.coarsen_pass ? stencil_max_sq_error() : 0.;
    if (max_its > 0 || !no_rise) {
        mesh_improvement(max_its);
    } else {
        // No iterations (the loop converged under stop_energy, so there is no final pass): the
        // coarsening alone, on the vertex partition mesh_improvement() would have computed first.
        compute_vertex_partition_morton();
        coarsen_mesh();
    }
    if (no_rise && m_params.coarsen_pass) {
        const double o_star = stencil_max_sq_error();
        const double fc = m_offset_params.front_conv;
        const auto bars = [fc](const double o) { return fc > 0. ? std::sqrt(o) / fc : 0.; };
        logger().info(
            "\t[coarsening] {}: {} collapses accepted | refused {} for raising the max AMIPS of "
            "the cells they change, {} for {} | max stencil-point |d - delta| at the pass's "
            "start {:.4g}, after {:.4g} ({:.4g} -> {:.4g} bars, front_conv {:.6g})",
            what,
            m_coarsen_stats.accepted,
            m_coarsen_reject_amips.load(),
            m_coarsen_reject_offset.load(),
            m_offset_params.settle_mark == "stencil"
                ? "a stencil point of the faces they make at or beyond front_conv, above the max "
                  "of the faces they remove (EXPERIMENTAL_settle_mark \"stencil\")"
                : "raising the offset face term of the faces they change",
            std::sqrt(o_star_before),
            std::sqrt(o_star),
            bars(o_star_before),
            bars(o_star),
            fc);
    }
    m_params.coarsen_pass = coarsen_was;
    logger().info(
        "\t[split order] {}: waited {} | committed off the longest edge {}",
        what,
        m_split_order_waits.exchange(0),
        m_split_off_longest.exchange(0));
    m_plastic_active = plastic_was;
    m_op_rules = rules_was;
    m_tetwild_pass = false;
    assign_band_regions();
    return std::get<0>(optimization_quality_stats());
}

void TopoOffsetTetMesh::optimize_construction_pass(const std::string& front_envelope)
{
    // See the declaration and the spec doc (optimize_construction).
    const auto t0 = std::chrono::steady_clock::now();
    // The sizing field at 1 everywhere. Nothing before this pass lowers it (the march's splits
    // carry it, at 1), so a vertex that needs resetting here is unexpected: counted and warned.
    size_t n_reset = 0;
    for (const Tuple& v : get_vertices()) {
        double& s = m_vertex_attribute[v.vid(*this)].m_sizing_scalar;
        if (s != 1.) {
            s = 1.;
            ++n_reset;
        }
    }
    if (n_reset > 0) {
        logger().warn(
            "\t[optimize construction] {} vertices had a sizing scalar other than 1; set to 1",
            n_reset);
    }
    // The offset surface's envelope in this pass only: half the distance the march traced it to
    // (d_0 when growth_mode applies, else target_distance); every other tracked
    // surface keeps m_envelope (envelope_size). Nothing marched: envelope_size for it too.
    // "envelope_size" / "front_conv" (EXPERIMENTAL_post_growth_front_envelope, the pass after label
    // growth): the front held in envelope_size, as the final pass holds it, or in front_conv, the
    // exit test's bar, and the pass run, as the final pass, only when the max AMIPS is at or over
    // stop_energy; for label_growth, whose front is exact when the pass starts. MEASURED
    // (double_sphere, tag_0 in to 0.1, tag_1 held): held to half the traced distance (11-13
    // front_conv), the pass left 93 of 395 front vertices over front_conv; in envelope_size, 8 of
    // 1298. The pass before label growth (EXPERIMENTAL_construction_pass_before_growth) holds it to
    // half the traced distance.
    m_construction_envelope_name = front_envelope;
    const bool tight = front_envelope != "half_traced_distance";
    m_construction_envelope_eps =
        front_envelope == "front_conv"
            ? m_offset_params.front_conv
            : (!tight && m_construction_distance > 0. ? 0.5 * m_construction_distance : 0.);
    const double amips0 = std::get<0>(optimization_quality_stats());
    if (tight && !(amips0 >= m_params.stop_energy)) {
        logger().info(
            "======== [optimize construction] not run: max AMIPS {:.6g} < stop_energy {} "
            "(front envelope \"{}\": the final pass's condition) ========",
            amips0,
            m_params.stop_energy,
            front_envelope);
        m_construction_envelope_eps = 0.;
        return;
    }
    logger().info(
        "======== [optimize construction] TetWild on the mesh as constructed, from the sizing "
        "field at 1, under TetWild's own rules (raw AMIPS sum, max-AMIPS guards; no band term), "
        "every tracked surface held (the offset surface to eps {:.6g}, {} {:.6g}; the rest to eps "
        "{:.6g}): max AMIPS {:.6g}, stop_energy {} | #V {}, #T {} ========",
        m_construction_envelope_eps > 0. ? m_construction_envelope_eps
                                         : m_offset_params.envelope_size,
        front_envelope == "front_conv"
            ? "front_conv; the traced distance"
            : (tight ? "envelope_size; the traced distance" : "half the traced distance"),
        m_construction_distance,
        m_envelope_eps,
        amips0,
        m_params.stop_energy,
        vertex_size(),
        tet_size());
    log_energy_step("start");
    m_frame_prefix = "c";
    m_round = 0;
    const double amips1 =
        tetwild_pass("optimize construction", std::max(1, m_offset_params.max_iterations));
    m_construction_envelope_eps = 0.;
    // The loop's setup, redone on what the pass left: a compact mesh, the band regions on it, the
    // vertex order, and under use_rest_pose the rests the loop measures plastic cells against.
    consolidate_mesh();
    assign_band_regions();
    init_vertex_order();
    stamp_plastic_rests();
    log_energy_step("tetwild");
    if (m_params.debug_output) write_optimization_debug_output("end_construction_tetwild");
    m_frame_prefix.clear();
    double s_min = std::numeric_limits<double>::infinity(), s_max = 0.;
    for (const Tuple& v : get_vertices()) {
        const double s = m_vertex_attribute[v.vid(*this)].m_sizing_scalar;
        s_min = std::min(s_min, s);
        s_max = std::max(s_max, s);
    }
    const bool under = amips1 < m_params.stop_energy;
    logger().log(
        under ? spdlog::level::info : spdlog::level::warn,
        "\t[optimize construction] max AMIPS {:.6g} -> {:.6g} (stop {}){} | #V {}, #T {} | sizing "
        "scalar {:.6g} .. {:.6g} | {:.3g} s",
        amips0,
        amips1,
        m_params.stop_energy,
        under ? "" : ", STILL OVER stop_energy",
        vertex_size(),
        tet_size(),
        s_min,
        s_max,
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
}

TopoOffsetTetMesh::MeshSnapshot TopoOffsetTetMesh::take_snapshot()
{
    // See the declaration.
    if (m_track_feature_edges || m_track_feature_points) {
        log_and_throw_error(
            "take_snapshot: feature-edge or feature-point tracking is on, and the image does not "
            "hold their collections");
    }
    consolidate_mesh();
    MeshSnapshot s;
    s.n_vertices = vert_capacity();
    const size_t n_tets = tet_capacity();
    s.tets.resize(n_tets);
    for (size_t t = 0; t < n_tets; ++t) s.tets[t] = oriented_tet_vids(t);
    // The live slots of a collection, [0, n): consolidate_mesh() packed them there.
    const auto head = [](const auto& c, const size_t n) {
        return std::vector(c.m_attributes.begin(), c.m_attributes.begin() + std::ptrdiff_t(n));
    };
    s.vertex = head(m_vertex_attribute, s.n_vertices);
    s.vertex_extra = head(m_vertex_extra, s.n_vertices);
    s.face = head(m_face_attribute, 4 * n_tets);
    s.face_extra = head(m_face_extra, 4 * n_tets);
    s.edge = head(m_edge_attribute, 6 * n_tets);
    s.tet = head(m_tet_attribute, n_tets);
    restore_snapshot(s);
    return s;
}

void TopoOffsetTetMesh::restore_snapshot(const MeshSnapshot& s)
{
    // See the declaration. init_with_isolated_vertices() leaves every collection cleared and
    // sized to the new capacity, at least the live count, so the copies fit.
    init_with_isolated_vertices(s.n_vertices, s.tets);
    const auto put = [](auto& c, const auto& v) {
        std::copy(v.begin(), v.end(), c.m_attributes.begin());
    };
    put(m_vertex_attribute, s.vertex);
    put(m_vertex_extra, s.vertex_extra);
    put(m_face_attribute, s.face);
    put(m_face_extra, s.face_extra);
    put(m_edge_attribute, s.edge);
    put(m_tet_attribute, s.tet);
    assign_band_regions(/*log=*/false);
}

double TopoOffsetTetMesh::growth_stage_target(
    const double d0,
    const double delta,
    const int k,
    const int n)
{
    return k >= n ? delta : d0 + double(k) * (delta - d0) / double(n);
}

void TopoOffsetTetMesh::linear_growth()
{
    // See the declaration and the spec doc (growth_mode "linear"). Between stages only
    // target_distance changes, and what init_offset_potential() builds on it: the field, the
    // per-piece fields, the exact integral's reach. Every other reader of target_distance (the
    // band term, the settle test, the measures, the front smoother) asks for it when it runs, and
    // no pass is running here.
    const double delta = m_offset_params.target_distance;
    const double d0 = m_growth_start;
    // growth_mode "individual_op_reject": d_0, then target_distance, nothing between.
    const int n = m_offset_params.growth_mode == "linear" ? m_offset_params.linear_growth_steps : 1;
    const auto set_target = [&](const double d) {
        m_offset_params.target_distance = d;
        init_offset_potential();
    };
    // Several entries of offsets (m_growth_starts): stage k at each entry's own stage target, from
    // its d_0 to its target_distance (region_delta() reads them, m_offset_levels); the run's
    // target the smallest. One entry: target_distance itself, as before.
    const bool several = !m_growth_starts.empty();
    const auto set_stage = [&](const int k) {
        if (!several) {
            set_target(growth_stage_target(d0, delta, k, n));
            return;
        }
        m_offset_levels.resize(m_growth_starts.size());
        for (size_t e = 0; e < m_growth_starts.size(); ++e) {
            m_offset_levels[e] = growth_stage_target(
                m_growth_starts[e],
                m_offset_params.offsets[e].target_distance,
                k,
                n);
            logger().info(
                "\t[incremental growth] stage {} / {}: offsets[{}] at {:.6g} (its target_distance "
                "{:.6g})",
                k,
                n,
                e,
                m_offset_levels[e],
                m_offset_params.offsets[e].target_distance);
        }
        set_target(*std::min_element(m_offset_levels.begin(), m_offset_levels.end()));
    };
    const auto set_final = [&]() {
        m_offset_levels.clear();
        set_target(delta);
    };
    std::string done; // the stages before the last, for the last one's header
    for (int k = 0; k < n; ++k) {
        set_stage(k);
        m_frame_prefix = fmt::format("g{}", k);
        logger().info(
            "======== [incremental growth] stage {} / {}: target_distance {:.6g} ({:.4g}x "
            "target_distance {:.6g}){} ========",
            k,
            n,
            m_offset_params.target_distance,
            m_offset_params.target_distance / delta,
            delta,
            k == 0 ? ", the distance the march traced to" : "");
        // Parameters::init() refuses front_conv above target_distance itself; a stage's target
        // below it is not refused, only said.
        if (m_offset_params.front_conv > m_offset_params.target_distance) {
            logger().warn(
                "[incremental growth] stage {} / {}: front_conv {:.6g} exceeds the stage's "
                "target_distance {:.6g}, so its tests read nearly every front vertex as within "
                "the bar",
                k,
                n,
                m_offset_params.front_conv,
                m_offset_params.target_distance);
        }
        const bool converged = optimize_offset_loop(
            /*final_stage=*/false,
            /*refine=*/true,
            fmt::format("incremental growth stage {} / {}", k, n));
        // The loop sets m_iterations_used every turn, and a stage before the last has no final
        // pass to reset it: its turns.
        done += fmt::format(
            "{}stage {} at {:.6g} in {} turn(s)",
            k == 0 ? "" : ", ",
            k,
            m_offset_params.target_distance,
            m_iterations_used);
        m_converged = false;
        m_energy_verdict.reset();
        if (!converged) {
            m_frame_prefix.clear();
            // The verdict and the report measure this mesh against target_distance itself.
            set_final();
            logger().warn(
                "[incremental growth] stage {} / {} at target_distance {:.6g} did not converge in "
                "max_rounds {} turns: the run stops here, stages {}..{} not run; the verdict "
                "measures this mesh against target_distance {:.6g}",
                k,
                n,
                growth_stage_target(d0, delta, k, n),
                m_offset_params.max_rounds,
                k + 1,
                n,
                delta);
            return;
        }
    }
    m_frame_prefix.clear();
    set_final();
    logger().info(
        "======== [incremental growth] stage {} / {}: target_distance {:.6g}, the ordinary loop "
        "(converged before it: {}) ========",
        n,
        n,
        delta,
        done);
    optimize_offset_loop();
}

void TopoOffsetTetMesh::smart_growth()
{
    // See the declaration and the spec doc (growth_mode "smart"). As in linear_growth(), only
    // target_distance changes between loops, and what init_offset_potential() builds on it.
    const auto t0 = std::chrono::steady_clock::now();
    const double delta = m_offset_params.target_distance;
    const double d0 = m_growth_start;
    const int attempts = m_offset_params.smart_growth_attempts;
    const auto set_target = [&](const double d) {
        m_offset_params.target_distance = d;
        init_offset_potential();
    };
    // Several entries of offsets (m_growth_starts): one schedule per entry, from its d_0 to its
    // target_distance, advanced in lockstep with sched below (the same successes and failures,
    // so the same j and level): each loop at each entry's own target (m_offset_levels), the run's
    // the smallest. One entry: sched alone, as before.
    const bool several = !m_growth_starts.empty();
    std::vector<SmartGrowthSchedule> entry_sched;
    for (size_t e = 0; e < m_growth_starts.size(); ++e) {
        entry_sched.push_back(
            {m_growth_starts[e],
             m_offset_params.offsets[e].target_distance,
             m_offset_params.smart_growth_max_fails});
    }
    const auto set_targets = [&](const double d, const bool level0) {
        if (!several) {
            set_target(d);
            return;
        }
        m_offset_levels.resize(entry_sched.size());
        for (size_t e = 0; e < entry_sched.size(); ++e) {
            const SmartGrowthSchedule& es = entry_sched[e];
            m_offset_levels[e] = level0 ? m_growth_starts[e] : es.j == 0 ? es.delta : es.target();
            logger().info(
                "\t[smart growth] offsets[{}] at {:.6g} (its target_distance {:.6g})",
                e,
                m_offset_levels[e],
                es.delta);
        }
        set_target(*std::min_element(m_offset_levels.begin(), m_offset_levels.end()));
    };
    const auto report_entries = [&](const bool ok) {
        for (SmartGrowthSchedule& es : entry_sched) es.report(ok);
    };
    // Parameters::init() refuses front_conv above target_distance itself; a smaller loop's target
    // below it is not refused, only said.
    const auto warn_front_conv = [&](const std::string& what) {
        if (m_offset_params.front_conv > m_offset_params.target_distance) {
            logger().warn(
                "[smart growth] {}: front_conv {:.6g} exceeds its target_distance {:.6g}, so its "
                "tests read nearly every front vertex as within the bar",
                what,
                m_offset_params.front_conv,
                m_offset_params.target_distance);
        }
    };

    // Level 0: the loop at d_0, from the front as the march left it.
    set_targets(d0, /*level0=*/true);
    m_frame_prefix = "s0";
    logger().info(
        "======== [smart growth] level 0: target_distance {:.6g} ({:.4g}x target_distance {:.6g}), "
        "the distance the march traced to; up to max_rounds {} turns ========",
        d0,
        d0 / delta,
        delta,
        m_offset_params.max_rounds);
    warn_front_conv("level 0");
    if (!optimize_offset_loop(/*final_stage=*/false, /*refine=*/true, "smart growth level 0")) {
        m_frame_prefix.clear();
        log_and_throw_error(
            "[smart growth] level 0 at the traced distance {:.6g} did not converge in max_rounds "
            "{} "
            "turns",
            d0,
            m_offset_params.max_rounds);
    }
    m_converged = false;
    m_energy_verdict.reset();
    std::string history = fmt::format("level 0 at {:.6g} in {} turn(s)", d0, m_iterations_used);
    MeshSnapshot snap = take_snapshot();
    logger().info(
        "[smart growth] level 0 converged at target_distance {:.6g}; the mesh is stored (#V {}, "
        "#T {})",
        d0,
        vertex_size(),
        tet_size());
    SmartGrowthSchedule sched{d0, delta, m_offset_params.smart_growth_max_fails};
    int n_reverted = 0;
    for (;;) {
        // j == 0 is target_distance itself, set exactly (not by the formula).
        const bool at_delta = sched.j == 0;
        const double t = at_delta ? delta : sched.target();
        const int level = sched.level, attempt = sched.j + 1;
        const std::string label = fmt::format("smart growth level {} attempt {}", level, attempt);
        set_targets(t, /*level0=*/false);
        m_frame_prefix = fmt::format("s{}a{}", level, attempt);
        logger().info(
            "======== [smart growth] level {} attempt {}: target_distance {:.6g} ({:.4g}x "
            "target_distance {:.6g}), from the converged {:.6g}{}; up to smart_growth_attempts {} "
            "turns, converged and free of turned faces to succeed ========",
            level,
            attempt,
            t,
            t / delta,
            delta,
            sched.base,
            at_delta ? ", the final stage" : "",
            attempts);
        warn_front_conv(label);
        const bool ok = optimize_offset_loop(
            /*final_stage=*/at_delta,
            /*refine=*/true,
            label,
            attempts,
            /*turned_free=*/true);
        // m_loop_turns, not m_iterations_used: the final stage can end in the final pass, whose
        // mesh_improvement() resets m_iterations_used and counts its own iterations there.
        const int turns = m_loop_turns;
        const double base = sched.base;
        report_entries(ok);
        switch (sched.report(ok)) {
        case SmartGrowthSchedule::Next::Done:
            m_frame_prefix.clear();
            m_offset_levels.clear(); // each entry at its target_distance
            logger().info(
                "[smart growth] target_distance {:.6g} reached: {}, level {} at it in {} turn(s); "
                "{} failed attempt(s) reverted; {:.3g} s",
                delta,
                history,
                level,
                turns,
                n_reverted,
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            return;
        case SmartGrowthSchedule::Next::Advance:
            m_converged = false;
            m_energy_verdict.reset();
            history += fmt::format(", level {} at {:.6g} in {} turn(s)", level, t, turns);
            snap = take_snapshot();
            logger().info(
                "[smart growth] level {} converged at target_distance {:.6g} (attempt {}); the "
                "mesh is stored (#V {}, #T {}), the next attempt is at target_distance {:.6g}",
                level,
                t,
                attempt,
                vertex_size(),
                tet_size(),
                delta);
            break;
        case SmartGrowthSchedule::Next::Retry:
        case SmartGrowthSchedule::Next::GiveUp:
            ++n_reverted;
            m_converged = false;
            m_energy_verdict.reset();
            restore_snapshot(snap);
            logger().warn(
                "[smart growth] level {} attempt {} at target_distance {:.6g} failed (not "
                "converged in {} turn(s), or with turned faces; see above): the mesh is back at "
                "the "
                "converged {:.6g} (#V {}, #T {}){}",
                level,
                attempt,
                t,
                turns,
                base,
                vertex_size(),
                tet_size(),
                sched.j < m_offset_params.smart_growth_max_fails
                    ? fmt::format("; next attempt at {:.6g}", sched.target())
                    : std::string());
            if (sched.j >= m_offset_params.smart_growth_max_fails) {
                m_frame_prefix.clear();
                log_and_throw_error(
                    "[smart growth] {} attempts from the converged distance {:.6g} failed "
                    "(smart_growth_max_fails), the last at target_distance {:.6g}; converged "
                    "before: {}",
                    m_offset_params.smart_growth_max_fails,
                    base,
                    t,
                    history);
            }
            break;
        }
    }
}

void TopoOffsetTetMesh::prepare_front()
{
    if (m_front_prepared) return;
    m_front_prepared = true;
    // From here on every edge split is an optimization split, run by the shared engine.
    m_edge_split_mode = EdgeSplitMode::Optimization;

    // label the offset surface, and with it the vertices the optimization places
    logger().info("\tLabel offset faces...");
    label_offset_boundary();
    // The baseline the propagation has to hold from here on. label_offset_boundary() marks the
    // flag from m_face_extra's construction labels; this asks the live cell-label test the same
    // question, so a disagreement at turn 0 would mean the two disagree about what the offset
    // surface IS, before any operation has run.
    check_offset_membership("construction");
    report_offset_face_lookup_misses("construction");
    held_topology_check("construction"); // DEBUG_held_topology's baseline

    init_vertex_order();

    // use_rest_pose: the plastic medium (cell_is_plastic()) -- every cell outside the band and
    // the input complex measures its AMIPS against its rest shape, stamped here so the first
    // operations already have one. Off, every cell is measured against the regular tet.
    m_plastic_active = m_offset_params.use_rest_pose;
    stamp_plastic_rests();
    if (m_plastic_active) {
        logger().info(
            "[plastic] use_rest_pose true: AMIPS of every cell outside the band and the input "
            "complex against its rest shape: stamped now, after every smoothing pass, and on every "
            "cell a split or swap creates or a collapse changes; all-plastic operations decided "
            "as exact ties; off in the final pass");
    } else {
        logger().info("[plastic] use_rest_pose false: equilateral AMIPS for every cell");
    }
}

double TopoOffsetTetMesh::bisection_on_edge(
    const size_t u,
    const size_t w,
    const ExactBandIntegral& be,
    const double delta,
    const bool beyond) const
{
    // d(x(lo)) < delta <= d(x(hi)) throughout, x(s) read at the rounding of its exact point, the
    // position the split gives the vertex (split_adjust_position()). Each midpoint of two dyadic
    // fractions k / 2^n is one with n + 1, so after 52 halvings s is still a double exactly; the
    // bracket stops earlier where its midpoint rounds onto an end. As 2D.
    double lo = 0., hi = 1.;
    Vector3d p_lo = to_double(growth_point(u, w, lo)), p_hi = to_double(growth_point(u, w, hi));
    for (int n = 0; n < 52; ++n) {
        const double mid = 0.5 * (lo + hi);
        const Vector3d p = to_double(growth_point(u, w, mid));
        if (p == p_lo || p == p_hi) break;
        if (be.distance(p) < delta) {
            lo = mid;
            p_lo = p;
        } else {
            hi = mid;
            p_hi = p;
        }
    }
    // `beyond` (the clean-up's retreat split, growth_splits(loop)): the first point at or beyond
    // the level set, so that the piece on the far side has every corner beyond.
    return beyond ? hi : lo;
}

std::array<size_t, 3> TopoOffsetTetMesh::growth_splits(const std::string& where, const bool retreat)
{
    // The edges first, each once, then the splits: a split replaces the cells at its edge, not
    // the other listed edges. An edge runs from a front vertex u to a vertex beyond, in any
    // non-band cell at u: the march's own rule, from the front. It is listed by the first such
    // cell, with that cell's piece's distance, target and front_conv. As 2D, whose measurement
    // motivates the front vertex (rather than a front face) as the condition.
    // `retreat` (EXPERIMENTAL_star_retreat's rounds): the band's retreat instead -- an edge from a
    // front vertex beyond to a vertex inside, in a band cell at it, split at the first point at or
    // beyond the level set -- only from a HELD front vertex more than front_conv beyond the level
    // set, and only one the star retreat listed: smoothing places every free front vertex on the
    // level set (it moves along the normal); a held one it cannot (its correction is a slide along
    // what holds it). MEASURED (2026-11-24, double_sphere in 0.1, tag_1 held) splitting, in both
    // directions, from every front vertex off by more than front_conv: 438 splits and 762 flips in
    // one turn while the front still moved, folds 9 -> 28 by turn 5.
    struct Pending
    {
        size_t u, w; // the split point is growth_point(u, w, s), u the inside end
        int piece;
        bool beyond; // the retreat: s the first point at or beyond the level set
    };
    std::vector<Pending> todo;
    std::set<std::array<size_t, 2>> seen;
    size_t n_at_end = 0;
    // `retreat`: from the vertices label_cleanup()'s star retreat listed alone
    std::vector<size_t> listed;
    if (retreat) {
        listed.swap(m_retreat_splits);
        std::sort(listed.begin(), listed.end());
    }
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        const int label = m_tet_attribute[tid].label;
        if (retreat) {
            if (label != 2) continue;
            const std::array<size_t, 4> vs = oriented_tet_vids(tid);
            const int piece = place_piece(vs.data(), 4);
            const std::shared_ptr<const ExactBandIntegral>& be = band_exact_for(piece);
            if (!be) continue;
            const double delta = region_delta(piece), fc = front_conv_of(piece);
            std::array<double, 4> d;
            for (int k = 0; k < 4; ++k)
                d[size_t(k)] = be->distance(m_vertex_attribute[vs[size_t(k)]].m_posf);
            for (size_t a = 0; a < 4; ++a) {
                if (!m_vertex_extra[vs[a]].m_is_on_offset ||
                    m_vertex_extra[vs[a]].m_growth_split_point)
                    continue;
                if (!vertex_is_held(vs[a]) || !(d[a] - delta > fc)) continue;
                if (!std::binary_search(listed.begin(), listed.end(), vs[a])) continue;
                // to a corner more than front_conv inside, as the advance splits from a vertex
                // more than front_conv inside: one within it is at the level set to the loop's
                // tolerance, and its crossing a sliver from it. MEASURED (2026-11-24,
                // double_sphere in 0.1, every corner below delta split): needles of volume 1e-21
                // from turn 4 (none with the star rounds off), 195 of 431 splits refused by the
                // orientation invariant -- corners growth left the last double inside.
                for (size_t b = 0; b < 4; ++b) {
                    if (b == a || !(delta - d[b] > fc)) continue;
                    const std::array<size_t, 2> key{
                        {std::min(vs[a], vs[b]), std::max(vs[a], vs[b])}};
                    if (!seen.insert(key).second) continue;
                    todo.push_back({vs[b], vs[a], piece, true});
                }
            }
            continue;
        }
        if (label != 0) continue;
        const std::array<size_t, 4> vs = oriented_tet_vids(tid);
        const auto on_front = [&](const size_t k) { return m_vertex_extra[vs[k]].m_is_on_offset; };
        if (!on_front(0) && !on_front(1) && !on_front(2) && !on_front(3)) continue;
        const int piece = place_piece(vs.data(), 4);
        const std::shared_ptr<const ExactBandIntegral>& be = band_exact_for(piece);
        if (!be) {
            log_and_throw_error(
                "[label growth] {}: cell {} has no exact band integral to read d from",
                where,
                tid);
        }
        const double delta = region_delta(piece);
        std::array<double, 4> d;
        for (int k = 0; k < 4; ++k)
            d[size_t(k)] = be->distance(m_vertex_attribute[vs[size_t(k)]].m_posf);
        // A front vertex inside, not itself a growth split point (on the level set to the trace's
        // tolerance already, so the rounds end), and a vertex beyond.
        const auto from = [&](const size_t k) {
            return on_front(k) && d[k] < delta && !m_vertex_extra[vs[k]].m_growth_split_point;
        };
        for (size_t a = 0; a < 4; ++a) {
            for (size_t b = a + 1; b < 4; ++b) {
                size_t u = 0, w = 0;
                if (from(a) && d[b] >= delta) {
                    u = vs[a];
                    w = vs[b];
                } else if (from(b) && d[a] >= delta) {
                    u = vs[b];
                    w = vs[a];
                } else {
                    continue;
                }
                const std::array<size_t, 2> key{{std::min(u, w), std::max(u, w)}};
                if (!seen.insert(key).second) continue;
                // From a front vertex u more than the march's tolerance inside the level set, so
                // the trace's point is more than it from u (d is 1-Lipschitz: the first step from u
                // is D - d(u)); a u within it is on the level set by the march's own standard:
                // nothing to split. To a w more than the tolerance beyond, by the same standard: a
                // w within it is on the level set too, and the corner rule (wants_flip()) already
                // takes it as the band's front, so the edge holds no crossing to resolve. The
                // trace's point as it is (edge_split_sphere_trace()), an edge whose point rounds
                // onto w not split. MEASURED (2026-11-25, a regular-grid test, label_growth on by
                // default that day): with the bisection to neighbouring doubles from front
                // vertices the march left on the level set to the last bits, splits a few doubles
                // from u made flat cells (flatness 0.12 -> 1e-17, AMIPS up to 5e51), and the
                // TetWild pass after growth refined without end (1.4e3 -> 5e6 edges in 50 minutes).
                // MEASURED (the same day, double_sphere in 0.1, the trace's splits, one variable):
                // without the rule on w the run did not converge in 15 turns (a crossing vertex at
                // the sizing floor left 5 front_conv beyond the level set, its every move refused
                // by its held faces' envelope); with it, converged at turn 9.
                const double tol = sphere_trace_tol(delta);
                const double du = u == vs[a] ? d[a] : d[b], dw = u == vs[a] ? d[b] : d[a];
                if (!(delta - du > tol) || !(dw - delta > tol)) {
                    ++n_at_end;
                    continue;
                }
                todo.push_back({u, w, piece, false});
            }
        }
    }
    size_t n_split = 0, n_refused = 0;
    for (const Pending& p : todo) {
        // the edge may be gone: an earlier split of this pass split a cell it was in
        if (get_incident_tids_for_edge(p.u, p.w).empty()) continue;
        // Growth: where the march's trace from u stops. The retreat: its bisection's first point at
        // or beyond the level set, which rounds onto w when w is at the level set as far as the
        // doubles tell (a split there would make an edge of length 0).
        double s = 0.;
        if (p.beyond) {
            s = bisection_on_edge(p.u, p.w, *band_exact_for(p.piece), region_delta(p.piece), true);
        } else {
            const ExactBandIntegral& be = *band_exact_for(p.piece);
            const Vector3d& pu = m_vertex_attribute[p.u].m_posf;
            const Vector3d& pw = m_vertex_attribute[p.w].m_posf;
            Vector3d x;
            size_t steps = 0;
            Rational fraction; // the march's exact point; growth places its own (growth_point())
            if (sphere_trace_on_edge(
                    [&](const Vector3d& q) { return be.distance(q); },
                    region_delta(p.piece),
                    pu,
                    pw,
                    x,
                    steps,
                    fraction))
                s = (x - pu).norm() / (pw - pu).norm();
        }
        if (s == 0. || s == 1.) {
            ++n_at_end;
            continue;
        }
        m_growth_split = {p.u, s, true};
        std::vector<Tuple> new_tets;
        const Tuple t = tuple_from_edge({{p.u, p.w}});
        // As the march: the mesh's slots are not reserved before the optimization, and a split
        // without free cell slots is refused (MEASURED in 2D, see its twin).
        reserve_free_slots(cell_slot_bound(t), 1); // serial: grow rather than refuse
        const bool ok = split_edge(t, new_tets);
        m_growth_split.active = false;
        if (ok) m_vertex_extra[m_growth_split.new_vertex].m_growth_split_point = true;
        ++(ok ? n_split : n_refused);
    }
    return {{n_split, n_refused, n_at_end}};
}

std::optional<TopoOffsetTetMesh::HeldSurface> TopoOffsetTetMesh::held_surface_at(
    const size_t v) const
{
    // See the declaration.
    std::optional<std::array<size_t, 3>> best;
    size_t best_fid = 0;
    for (const size_t t : get_one_ring_tids_for_vertex(v)) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            const size_t fid = f.fid(*this);
            if (!f.switch_tetrahedron(*this) || !face_is_region(fid)) continue;
            std::array<size_t, 3> fv = get_face_vids(f);
            if (fv[0] != v && fv[1] != v && fv[2] != v) continue;
            std::sort(fv.begin(), fv.end());
            if (!best || fv < *best) {
                best = fv;
                best_fid = fid;
            }
        }
    }
    if (!best) return std::nullopt;
    const FaceAttributes& attr = m_face_attribute[best_fid];
    if (!m_input_envelopes.empty() && attr.labels().count() != 1) return std::nullopt;
    const auto& VA = m_vertex_attribute;
    const Vector3d& a = VA[(*best)[0]].m_posf;
    HeldSurface S;
    S.n = (VA[(*best)[1]].m_posf - a).cross(VA[(*best)[2]].m_posf - a);
    S.env = TetOptimizerMesh::surface_envelope_for_face(*best, attr);
    if (!S.env || !(S.n.squaredNorm() > 0.)) return std::nullopt;
    return S;
}

int TopoOffsetTetMesh::held_surface_side(const HeldSurface& S, const Vector3d& x) const
{
    // See the declaration.
    if (!S.env->is_outside(x)) return 0;
    Vector3d y;
    S.env->nearest_point(x, y);
    const double s = S.n.dot(x - y);
    return s > 0. ? 1 : s < 0. ? -1 : 0;
}

std::array<size_t, 3> TopoOffsetTetMesh::surface_cut_splits(const std::string& where)
{
    // See the declaration. The edges first, each once, then the splits, as growth_splits(): a
    // split replaces the cells at its edge, not the other listed edges.
    std::vector<size_t> at;
    at.swap(m_surface_cuts);
    struct Pending
    {
        size_t a, b;
        HeldSurface S;
        int side_a;
    };
    std::vector<Pending> todo;
    std::set<std::array<size_t, 2>> seen;
    for (const size_t v : at) {
        if (!m_vertex_extra[v].m_is_on_offset) continue;
        const std::optional<HeldSurface> S = held_surface_at(v);
        if (!S) continue;
        for (const size_t t : get_one_ring_tids_for_vertex(v)) {
            if (m_tet_attribute[t].label != 2) continue;
            const std::array<size_t, 4> vs = oriented_tet_vids(t);
            std::array<int, 4> sd{};
            for (size_t k = 0; k < 4; ++k)
                sd[k] = vs[k] == v ? 0 : held_surface_side(*S, m_vertex_attribute[vs[k]].m_posf);
            for (size_t a = 0; a < 4; ++a) {
                for (size_t b = a + 1; b < 4; ++b) {
                    if (sd[a] * sd[b] >= 0) continue;
                    const std::array<size_t, 2> key{
                        {std::min(vs[a], vs[b]), std::max(vs[a], vs[b])}};
                    if (!seen.insert(key).second) continue;
                    todo.push_back({vs[a], vs[b], *S, sd[a]});
                }
            }
        }
    }
    size_t n_split = 0, n_refused = 0, n_none = 0;
    for (const Pending& p : todo) {
        if (get_incident_tids_for_edge(p.a, p.b).empty()) continue;
        // x(lo) on a's side and x(hi) on b's throughout, read at the rounding of the exact point,
        // until a midpoint is inside the envelope or rounds onto an end; s dyadic, exact in a
        // double
        double lo = 0., hi = 1., s = -1.;
        Vector3d p_lo = to_double(growth_point(p.a, p.b, lo));
        Vector3d p_hi = to_double(growth_point(p.a, p.b, hi));
        for (int n = 0; n < 64; ++n) {
            const double mid = 0.5 * (lo + hi);
            const Vector3d x = to_double(growth_point(p.a, p.b, mid));
            if (x == p_lo || x == p_hi) break;
            const int sx = held_surface_side(p.S, x);
            if (sx == 0) {
                s = mid;
                break;
            }
            if (sx == p.side_a) {
                lo = mid;
                p_lo = x;
            } else {
                hi = mid;
                p_hi = x;
            }
        }
        if (s < 0.) {
            ++n_none;
            continue;
        }
        m_growth_split = {p.a, s, true};
        std::vector<Tuple> new_tets;
        const Tuple t = tuple_from_edge({{p.a, p.b}});
        reserve_free_slots(cell_slot_bound(t), 1); // serial: grow rather than refuse
        const bool ok = split_edge(t, new_tets);
        m_growth_split.active = false;
        ++(ok ? n_split : n_refused);
    }
    if (!at.empty()) {
        logger().info(
            "\t[surface cut] {}: {} stars, {} edges across their held surfaces split, {} refused, "
            "{} "
            "with no point inside the envelope",
            where,
            at.size(),
            n_split,
            n_refused,
            n_none);
    }
    return {{n_split, n_refused, n_none}};
}

void TopoOffsetTetMesh::label_growth()
{
    // Euclidean only, as the 3D offset is (the driver refuses offset_field "smooth" in 3D). As 2D.
    logger().info("Label growth (3D)...");
    prepare_front();
    // EXPERIMENTAL_construction_pass_before_growth: optimize_construction's TetWild pass on the
    // march's front too, before growth flips and splits on it, the front held to half the
    // distance the march traced it to -- the march's rough front, which growth moves on anyway
    // (Uday 2026-11-25; the pass after growth holds the front to front_conv). Not run when the
    // march already traced every entry to its target_distance: growth has nothing to carry, and
    // half the traced distance would let the pass push the front up to half the target beyond the
    // level set, where growth, which only advances, cannot bring it back. The front's classes and
    // baselines redone on what it left.
    if (m_offset_params.construction_pass_before_growth && m_offset_params.optimize_construction) {
        bool reached = !m_construction_distances.empty();
        for (size_t k = 0; k < m_construction_distances.size(); ++k)
            reached = reached && !(m_construction_distances[k] < offset_target(k));
        if (reached) {
            logger().info(
                "\t[optimize construction] the pass before growth not run: the march traced every "
                "entry to its target_distance");
        } else {
            optimize_construction_pass("half_traced_distance");
            prepare_front();
        }
    }
    // Round 0 flips; every later round splits, then flips, so the flips take in the pieces its
    // splits made. A round that splits nothing flips nothing: the flips before it ran until
    // nothing flipped, and nothing has changed since. One frame after each step under
    // DEBUG_output. As 2D, whose measurement motivates the order.
    // After each flip pass the held faces are re-derived from the tags, as the construction does
    // (untrack_covered_boundaries()): a face with the band on both sides bounds no region and is
    // no longer held, so the patch where the band passes a held surface grows as the front moves
    // along it. THE REGION TEST (label_cleanup()) reads tags only, so it needs nothing else.
    // EXPERIMENTAL_resolve_crossing: held surfaces resolve the level set to front_conv near it.
    // Growth puts the front's crossing with a held surface on that surface's edges, at their exact
    // crossings, and the crossing edges between them are chords of the curve where the surface
    // meets the level set; a later vanilla split of one starts its new vertex -- held on the
    // surface, on the front -- at the chord's midpoint, off the level set by the chord's sag, and
    // smoothing has to slide it along the surface past the front vertices already on the level
    // set, which inverts their cells (a free front vertex corrects along the level set's normal and
    // never meets this). So every edge of a held surface near the level set (an end within one
    // edge length of it) is split at its midpoint while d along it, at the midpoint, departs from
    // linear by more than front_conv -- for an edge whose ends are on the curve, exactly the gap of
    // its midpoint to the curve. Vanilla splits. The departure falls with the edge, but splitting
    // an edge makes a new edge across each triangle at it about as long as the old one's height, so
    // a few spots just over the bar can take one split a pass: MEASURED (below) one a pass from
    // pass 8 on, at 1.06 - 1.29 front_conv; 16 passes cap it. Not in 2D: there a held curve meets
    // the front at a point.
    // MEASURED (2026-11-24, double_sphere, tag_0 in to 0.1, tag_1 held, the thin-envelope
    // setup): 1291 splits in 16 passes (1279 in the first 6); the crossing edges' worst midpoint
    // gap 12.1 -> 0.94 front_conv; converged at turn 7 with no fold at any turn, against 10 folds
    // at the turn cap; that setup's 11 cases (with the first 6 passes) all converged, with no fold
    // after turn 0.
    if (m_offset_params.resolve_crossing) {
        size_t total = 0;
        for (int pass = 0; pass < 16; ++pass) {
            std::vector<std::array<size_t, 2>> todo;
            double worst = 0., worst_len = 0.;
            Vector3d worst_at = Vector3d::Zero();
            for (const Tuple& et : get_edges()) {
                const size_t a = et.vid(*this), b = et.switch_vertex(*this).vid(*this);
                if (!vertex_is_on_region(a) || !vertex_is_on_region(b)) continue;
                if (m_edge_attribute[et.eid(*this)].label == 1 || !held_object_edge(a, b)) continue;
                const int pc = place_piece(&a, 1);
                const std::shared_ptr<const ExactBandIntegral>& be = band_exact_for(pc);
                if (!be) continue;
                const Vector3d& xa = m_vertex_attribute[a].m_posf;
                const Vector3d& xb = m_vertex_attribute[b].m_posf;
                const double da = be->distance(xa), db = be->distance(xb);
                const double delta = region_delta(pc);
                if (std::min(std::abs(da - delta), std::abs(db - delta)) > (xa - xb).norm())
                    continue;
                const double dep =
                    std::abs(be->distance((xa + xb) / 2.) - (da + db) / 2.) / front_conv_of(pc);
                if (dep > 1.) {
                    todo.push_back({{a, b}});
                    if (dep > worst) {
                        worst = dep;
                        worst_len = (xa - xb).norm();
                        worst_at = (xa + xb) / 2.;
                    }
                }
            }
            size_t n = 0;
            for (const std::array<size_t, 2>& e : todo) {
                const Tuple t = tuple_from_edge(e);
                reserve_free_slots(cell_slot_bound(t), 1); // serial: grow rather than refuse
                std::vector<Tuple> new_edges;
                m_pocket_splitting = true; // no longest-edge wait (split_edge_before())
                n += split_edge(t, new_edges) ? 1 : 0;
                m_pocket_splitting = false;
            }
            total += n;
            logger().info(
                "\t[resolve crossing] pass {}: {} held-surface edges near the level set with d "
                "more than front_conv from linear, {} split | the worst {:.3g} front_conv, length "
                "{:.3g}, at ({:.4f}, {:.4f}, {:.4f})",
                pass,
                todo.size(),
                n,
                worst,
                worst_len,
                worst_at.x(),
                worst_at.y(),
                worst_at.z());
            if (todo.empty() || n == 0) break;
        }
        consolidate_mesh();
        prepare_front();
        logger().info("\t[resolve crossing] {} splits", total);
    }
    size_t flips = label_cleanup("label growth round 0", FlipSide::Corners), splits = 0,
           refused = 0, at_u = 0;
    release_covered_face_tags();
    untrack_covered_boundaries();
    // No DEBUG_held_topology check here: it compares what the labels touch on a fixed set of
    // held faces, and growth untracks the faces the band covers, so the set changes by design
    // (MEASURED, double_sphere at 0.1: its non-band Euler characteristic 4 -> -11 -> 3 while
    // every region and every surface between two regions kept its number of pieces and its
    // Euler characteristic at every frame). The clean-up's component check still runs.
    logger().info("\t[label growth] round 0: {} flips", flips);
    if (stage_frames()) write_debug_frame("label_growth_0_flips");
    int round = 0;
    for (;;) {
        ++round;
        const std::string where = fmt::format("label growth round {}", round);
        const std::array<size_t, 3> sp = growth_splits(where);
        if (stage_frames()) write_debug_frame(fmt::format("label_growth_{}_splits", round));
        const size_t f = label_cleanup(where, FlipSide::Corners);
        release_covered_face_tags();
        untrack_covered_boundaries();
        if (stage_frames()) write_debug_frame(fmt::format("label_growth_{}_flips", round));
        flips += f;
        splits += sp[0];
        refused += sp[1];
        at_u += sp[2];
        logger().info(
            "\t[label growth] round {}: {} splits ({} refused by the split; {} edges not split, "
            "an end on the level set to the trace's tolerance), then {} flips",
            round,
            sp[0],
            sp[1],
            sp[2],
            f);
        if (sp[0] == 0 && f == 0) break;
    }
    consolidate_mesh();

    // What the growth left: the front vertices' distance to the level set, d - delta, over their
    // piece's front_conv (the loop's bar, a scale only: growth has no tolerance); and the front
    // faces on a held object (both held and front).
    std::set<size_t> front;
    size_t n_held_front = 0;
    for (const std::array<size_t, 3>& f : offset_surface_faces()) {
        front.insert({f[0], f[1], f[2]});
        n_held_front += held_object_face(std::get<0>(tuple_from_face(f))) ? 1 : 0;
    }
    size_t n_inside = 0, n_beyond = 0, n_off = 0;
    double worst = 0., mean = 0.;
    size_t worst_v = 0;
    for (const size_t v : front) {
        const int piece = place_piece(&v, 1);
        const double r =
            (band_exact_for(piece)->distance(m_vertex_attribute[v].m_posf) - region_delta(piece)) /
            front_conv_of(piece);
        ++(r < 0. ? n_inside : n_beyond);
        n_off += std::abs(r) > 1. ? 1 : 0;
        mean += r / double(front.size());
        if (std::abs(r) > std::abs(worst)) {
            worst = r;
            worst_v = v;
        }
    }
    const Vector3d& x = m_vertex_attribute[worst_v].m_posf;
    logger().info(
        "\t[label growth] {} round(s): {} flips, {} splits ({} refused; {} edges not split, "
        "an end on the level set) | front vertices {}: {} inside, {} beyond, {} more "
        "than front_conv from the level set; (d - delta) / front_conv mean {:.4g}, worst {:.4g} "
        "at ({:.4g}, {:.4g}, {:.4g}) | front faces on a held object {} | folds {} (the exit "
        "test's, count_folds())",
        round,
        flips,
        splits,
        refused,
        at_u,
        front.size(),
        n_inside,
        n_beyond,
        n_off,
        mean,
        worst,
        x[0],
        x[1],
        x[2],
        n_held_front,
        count_folds().folds);
}

void TopoOffsetTetMesh::optimize_offset(const std::filesystem::path& output_file)
{
    logger().info("Optimizing offset (3D)...");

    // The optimization split mode, the front face classes, the baselines, the vertex order and
    // the plastic medium; label_growth() may have run them already.
    prepare_front();

    // The front as constructed must already be inside the potential's support.
    check_offset_within_support("Offset as constructed");

    logger().info(
        "\tOffset criterion: |grad (Phi - c)^2 . n| <= (front_conv / target_distance) {} x "
        "max|grad (Phi - c)^2 . n| over the band AS CONSTRUCTED, with n the unit normal from "
        "the offset surface's own normal (Voronoi-weighted at vertices, the face's own inside "
        "a face). Measured over every band vertex and {} stencil point(s) "
        "per band face; the reference is reported next, before the loop starts.",
        m_offset_params.front_conv_frac(),
        stencil_points_per_face());

    // No sizing seed here: the loop starts from the field as construction left it, which with
    // no pre-optimization pass is 1.0 everywhere unless the input itself carried a scalar. The
    // front's resolution comes from the refinement rule once it is placed.
    {
        double s_min = std::numeric_limits<double>::infinity(), s_max = 0.;
        for (const Tuple& v : get_vertices()) {
            const double s = m_vertex_attribute[v.vid(*this)].m_sizing_scalar;
            s_min = std::min(s_min, s);
            s_max = std::max(s_max, s);
        }
        logger().info(
            "[sizing] the loop starts from the sizing field as is (whatever construction left): "
            "scalar {:.6g} .. {:.6g}",
            s_min,
            s_max);
    }
    // Unconditional: write_vtu() must not be the only consolidate here (see the 2D twin). No
    // frame here: nothing changes the mesh between this point and the "construction" frame the
    // optimization writes first, so one would duplicate the other.
    consolidate_mesh();

    iter_cnt_split = 0;
    iter_cnt_collapse = 0;
    iter_cnt_collapse_offset_removed = 0;
    iter_cnt_swap = 0;
    m_smooth_trace.reset();
    optimization_metrics.clear();

    // Frame 0 is the mesh as constructed, before the optimization touches it.
    if (remote_frames()) {
        write_debug_frame("construction"); // DEBUG_remote_output's first frame
    } else if (m_params.debug_output) {
        m_debug_pass_name = "construction";
        write_optimization_debug_output(fmt::format("debug_{}", m_debug_print_counter++));
    }

    // optimize_construction: TetWild on the mesh as constructed, from the sizing field at 1, the
    // offset surface held in EXPERIMENTAL_post_growth_front_envelope under label_growth
    // (optimize_construction_pass()), else in half the traced distance: after growth the front is
    // on the level set when the pass starts, and the pass
    // holds it within front_conv of where growth left it, the exit test's bar, rather than half the
    // traced distance, from which the loop's turns had to bring it back (Uday 2026-11-25). MEASURED
    // before (2026-11-25, Thingi10K screw15_in 0.25d1 / 0.5d1, piece20_in / piece24_in 0.25d1,
    // piece08_in 0.5d1, label_growth, half the traced distance): at the loop's entry 0, 0, 21, 19,
    // 6 front vertices marked over the bar, and folds 1, 0, 0, 0, 1; with no pass at all the 11
    // double_sphere cases' fronts passed the entry test in 10 (the pass after growth only).
    if (m_offset_params.optimize_construction) {
        optimize_construction_pass(
            m_offset_params.label_growth ? m_offset_params.post_growth_front_envelope
                                         : std::string("half_traced_distance"));
    }

    if (m_init_optimize) {
        // init_optimize (see marching_tets()): the loop first runs to
        // convergence under stencil_order without refinement, the sizing field left as it is, and
        // without the final pass or the verdict; then the ordinary loop below, with its
        // refinement. target_distance is not touched.
        m_frame_prefix = "i";
        logger().info(
            "======== [init_optimize] target_distance {:.6g}, stencil_order {}, no "
            "refinement ========",
            m_offset_params.target_distance,
            m_offset_params.stencil_order);
        optimize_offset_loop(/*final_stage=*/false, /*refine=*/false, "init_optimize");
        m_frame_prefix.clear();
        m_converged = false;
        m_energy_verdict.reset();
        logger().info(
            "======== [init_optimize] done; the loop at target_distance {:.6g}, "
            "stencil_order {}, with refinement ========",
            m_offset_params.target_distance,
            m_offset_params.stencil_order);
    }

    // growth_mode (see marching_tets()): "linear" in stages, the last of them the ordinary loop at
    // target_distance; "smart" in attempts, the one that reaches target_distance its final stage.
    if (m_growth_start > 0. && m_offset_params.growth_mode == "smart") {
        smart_growth();
    } else if (m_growth_start > 0.) {
        linear_growth();
    } else {
        optimize_offset_loop();
    }

    log_smooth_trace();
    logger().info(
        "splits = {} (offset-edge: {} offered -> {} accepted)  |  collapses = {} ({} removed an "
        "offset vertex, {} refused by the offset criterion)  |  swaps = {} ({} refused by the "
        "offset criterion)",
        iter_cnt_split.load(),
        iter_cnt_split_offset_before.load(),
        iter_cnt_split_offset.load(),
        iter_cnt_collapse.load(),
        iter_cnt_collapse_offset_removed.load(),
        iter_cnt_collapse_offset_reject.load(),
        iter_cnt_swap.load(),
        iter_cnt_swap_offset_reject.load());

    // Final metrics and the convergence verdict, one entry for the whole run.
    assign_band_regions();
    const auto [max_dist, avg_dist] = compute_distance_deviation();
    const DistanceSplit r = residual_split();
    const GradientSplit g = gradient_split();
    logger().info(
        "placement gradient (at band vertices): max {} (avg {}) | in-face diagnostic {} ({} face "
        "samples) | {} reachable, {} pinned (max {}), {} skipped ({} unrounded, {} inverted ring)",
        g.max_reachable,
        g.avg_reachable,
        g.max_in_face,
        g.n_face_samples,
        g.n_reachable,
        g.n_pinned,
        g.max_pinned,
        g.n_skipped_unrounded + g.n_skipped_inverted,
        g.n_skipped_unrounded,
        g.n_skipped_inverted);
    logger().info(
        "phi residual (diagnostic, absolute model units): max {} (avg {}) vs front_conv {} | at "
        "vertices {}, inside faces {} | {} samples, {} pinned vertices || euclid dist err: max {} "
        "| avg {}",
        r.max_reachable,
        r.avg_reachable,
        m_offset_params.front_conv,
        r.max_at_vertex,
        r.max_in_face,
        r.n_reachable,
        r.n_pinned,
        max_dist,
        avg_dist);
    optimization_metrics.push_back(
        {{max_dist,
          avg_dist,
          r.max_reachable,
          r.avg_reachable,
          g.max_reachable,
          g.avg_reachable,
          g.max_at_vertex,
          g.max_in_face}});
    log_worst_dist_vertex();

    bool front_ok = false;
    std::string floor_fact; // quoted again by throw_on_nonconvergence below
    std::string quality; // and so is this
    // "resolved" or "NOT resolved", naming the folds that held the exit (m_exit_held_by_folds)
    std::string front_state;
    // The quality half of the verdict is judged only once the front is resolved: the loop sets
    // m_quality_* at convergence or after the final pass. A run that ends with the front
    // unresolved never judged it, and printing the defaults read "final quality ok: max AMIPS 0"
    // on every run stopped at max_rounds (the slot model at 7 turns, 2026-10-06).
    const auto quality_fact = [&](const bool judged) {
        return judged ? fmt::format(
                            "final quality {}: max AMIPS {:.4} vs stop_energy {}",
                            m_quality_converged ? "ok" : "OVER",
                            m_quality_max_amips,
                            m_params.stop_energy)
                      : fmt::format(
                            "final quality not judged (the front is not resolved): max AMIPS "
                            "{:.4} now vs stop_energy {}",
                            std::get<0>(optimization_quality_stats()),
                            m_params.stop_energy);
    };
    {
        // Measured at convergence when the loop converged (see m_energy_verdict), else now.
        const EnergyCriterion ec = m_energy_verdict ? *m_energy_verdict : energy_criterion();
        // Two criteria, both required: the front resolved -- the loop's own exit test,
        // EnergyCriterion::converged() -- and the final quality under stop_energy (the finishing
        // pass's verdict; see m_quality_converged). The vertex numbers are printed as a
        // diagnostic and decide nothing.
        //
        // EXPERIMENTAL_settle_refinement: the front half is the loop's settle exit, the one place
        // that sets m_energy_verdict under the key; the criterion's measures and its sizing-floor
        // fact (about refinable sets that do not act) are diagnostics.
        const bool settle = m_offset_params.settle_refinement;
        front_ok = settle ? m_energy_verdict.has_value() : ec.converged();
        front_state = front_ok ? std::string("resolved")
                      : m_exit_held_by_folds > 0
                          ? fmt::format(
                                "NOT resolved (held by {} fold(s): the exit test passed at "
                                "the last turn, EXPERIMENTAL_exit_no_folds)",
                                m_exit_held_by_folds)
                          : std::string("NOT resolved");
        m_converged = front_ok && m_quality_converged;
        floor_fact = settle ? std::string() : ec.sizing_floor_fact();
        quality = quality_fact(front_ok);
        if (settle) {
            logger().info(
                "[settle] verdict: front {} -- tested: the loop's settle exit (a settled turn with "
                "no front face more than front_conv from the level set); the measures on the next "
                "line are diagnostics",
                front_state);
        }
        if (ec.ring_exit) {
            // front_measure "vertex_ring": the ring measure is what was tested; the face and
            // vertex measures are the diagnostics, the face one naming how many faces are still
            // over the bar at the verdict.
            logger().log(
                m_converged ? spdlog::level::info : spdlog::level::warn,
                "{}{}: front {} -- tested (every front vertex's {} within the bar, nothing "
                "unmeasurable): {} rings max {:.4}x the bar (avg {:.4}x), {} rings "
                "unmeasurable, {} unmeasurable in all | diagnostic, not tested: {} faces max "
                "{:.4}x the bar (avg {:.4}x), {} faces over the bar; {} front vertices max {:.4}x "
                "the bar (avg {:.4}x), {} | vertices to resolve {} (at the sizing floor {}) | "
                "front_conv {:.4} || {}{}{}",
                m_converged ? "Converged" : "Optimization did not converge",
                m_energy_verdict ? " (front measured at convergence, before the finishing pass)"
                                 : "",
                front_state,
                ec.ring_name(),
                ec.n_rings,
                ec.max_ring,
                ec.avg_ring(),
                ec.n_rings_unmeasurable,
                ec.n_unmeasurable,
                ec.n_faces,
                ec.max_face,
                ec.avg_face(),
                ec.n_faces_over,
                ec.n_vertices,
                ec.max_vertex,
                ec.avg_vertex(),
                ec.vertices_ok() ? std::string("all placed")
                                 : fmt::format("{} not placed", ec.n_unplaced),
                ec.refinable_vertices.size(),
                ec.n_rings_at_floor,
                m_offset_params.front_conv,
                quality,
                floor_fact.empty() ? "" : " || ",
                floor_fact);
        } else {
            logger().log(
                m_converged ? spdlog::level::info : spdlog::level::warn,
                "{}{}: front {} -- tested (every face within the bar, nothing unmeasurable): {} "
                "faces max {:.4}x the bar (avg {:.4}x), {} unmeasurable | diagnostic, not "
                "tested: {} front vertices max {:.4}x the bar (avg {:.4}x), {} | faces to resolve "
                "{} (at the sizing floor {}) | front_conv {:.4} || {}{}{}",
                m_converged ? "Converged" : "Optimization did not converge",
                m_energy_verdict ? " (front measured at convergence, before the finishing pass)"
                                 : "",
                front_state,
                ec.n_faces,
                ec.max_face,
                ec.avg_face(),
                ec.n_unmeasurable,
                ec.n_vertices,
                ec.max_vertex,
                ec.avg_vertex(),
                ec.vertices_ok() ? std::string("all placed")
                                 : fmt::format("{} not placed", ec.n_unplaced),
                ec.refinable.size(),
                ec.n_at_floor,
                m_offset_params.front_conv,
                quality,
                floor_fact.empty() ? "" : " || ",
                floor_fact);
        }
    }

    // DEBUG_remote_output: the final mesh, the one the driver writes.
    if (remote_frames()) write_debug_frame("final");

    // Offset faces turned from the field, checked UNCONDITIONALLY -- a defect in the delivered
    // mesh, not a debug curiosity, so it is reported whether or not debug_output wrote the
    // per-face field. Run here, at the end of optimize_offset, so it describes the mesh the
    // driver is about to write: after the finishing pass, not at the loop's verdict. Reported for
    // a run that did not converge too. A face is turned when its normal, out of the band, is more
    // than foldover_angle from the field's normal (front_face_turned()).
    {
        const TurnedFaceCensus fc = turned_face_census();
        if (fc.n_turned > 0) {
            logger().warn(
                "[turned faces] {} of {} offset faces are turned from the field: their normal, "
                "out of the band, is more than foldover_angle {} degrees from the field's normal "
                "(grad d at the centroid); "
                "the worst {:.4g} degrees, at ({:.4}, {:.4}, {:.4}). {} face(s) not measurable. {}",
                fc.n_turned,
                fc.n_faces,
                m_offset_params.foldover_angle,
                fc.worst,
                fc.worst_at[0],
                fc.worst_at[1],
                fc.worst_at[2],
                fc.n_unmeasured,
                m_offset_params.debug_output
                    ? "The per-face flag field_angle_turned is on the debug frames' _off files."
                    : "Set DEBUG_output to get the per-face field_angle_turned field.");
        }
    }

    // Escalate to a hard failure if the caller asked for it, AFTER the warnings above so the log
    // still names which criterion missed before the throw.
    if (!m_converged && m_offset_params.throw_on_nonconvergence) {
        log_and_throw_error(
            "Optimization did not converge and throw_on_nonconvergence is set: front {} (every "
            "{} within the bar, nothing unmeasurable), {}. Ran {} of {} iterations; see the "
            "warnings above.{}{}",
            front_state,
            m_offset_params.front_measure == "vertex_ring" ? "front vertex's ring measure" : "face",
            quality,
            optimization_metrics.size(),
            m_offset_params.max_iterations,
            floor_fact.empty() ? "" : " ",
            floor_fact);
    }
}

} // namespace wmtk::components::topological_offset
