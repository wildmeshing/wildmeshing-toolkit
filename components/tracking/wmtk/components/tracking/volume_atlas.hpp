#pragma once

#include "volume_complex.hpp"
#include "volume_geometry.hpp"

#include <wmtk/utils/Rational.hpp>

#include <Eigen/Core>

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

/**
 * The local atlas of a boundary edge collapse in a tet mesh, as BijectiveRemesh (Sec. 3.2.2)
 * builds it, made exact.
 *
 * The paper: the star St(i) of the boundary vertex i before the collapse of i into j, and the
 * same tets after it, are embedded into one common domain, a convex polyhedron whose face f_k
 * holds the flattened boundary umbrella of i (Tutte embedding, Maxwell-Cremona lift), with i in
 * f_k; then AMIPS on both patches is minimized jointly. A point goes physical-before ->
 * parameter (through the tet holding it) -> physical-after (through the tet of the after patch
 * holding the parameter point).
 *
 * What this implementation changes, and why (details in wmtk_tracking/atlas3d.md):
 *  - Chords. An edge (a, b) of i's link with a, b on the outline of f_k but not an outline edge
 *    makes the paper's graph not 3-connected (Steinitz fails), and the interior triangle
 *    (i, a, b) would lie flat in f_k: no embedding exists. Each chord is split at a virtual
 *    vertex. A chord away from j is split at its midpoint, an exact subdivision of the tets on
 *    it. A chord (j, b) leaves the patch after the collapse pinched along (j, b) whatever the
 *    parametrization; it is split at a virtual vertex moved off the edge (an identity map of
 *    the volume while every tet around it stays positive), and taken back by collapsing it
 *    into j after the collapse (again the identity).
 *  - The flattened face lies in the plane z = 0 exactly, every corner of it, i included, before
 *    and during the optimization. The paper constrains i alone to the plane of f_k; with the
 *    other corners free, f_k bends and the two patches cover different regions.
 *  - Tutte and the lift are exact rationals; the embedding used is certified exactly: every tet
 *    of both patches positive, the outline winding once around i in the plane, every other
 *    vertex above the plane. That certifies that both patches tile one region (the boundary
 *    currents agree, all tets positive), which the paper's Lemma argues for P_before only, with
 *    a step that does not hold as stated.
 *  - The map is evaluated in exact rationals and rounded once: the tet holding a point is found
 *    exactly, no tolerance decides where a point goes.
 */
namespace wmtk::components::tracking::volume::atlas {

using Q = wmtk::Rational;
using QVec = std::array<Q, 3>;

struct Options
{
    /// Split every chord of i's link at a virtual vertex. Off: the paper as written, which
    /// fails on any chord.
    bool split_chords = true;
    /// Tutte and Maxwell-Cremona in exact rationals; off: in doubles, as the paper.
    bool exact_init = true;
    /// Minimize the AMIPS energy of both patches (L-BFGS, every step certified exactly).
    bool optimize = true;
    int iterations = 300;
    /// The weight of the volume term in the energy: per tet AMIPS + volume_weight (r + 1/r - 2),
    /// r the tet's share of the domain's volume over its share of the patch's (det J over the
    /// domain's total over the patch's), so a thin tet gets a thin piece of the domain. 0: AMIPS
    /// alone, the paper's, which is scale-invariant and leaves a sliver an ordinary piece.
    double volume_weight = 1;
    /// The paper's constraint during the optimization: only i kept on the plane, the other
    /// corners of f_k free. The result is not certified; Report::outline_flatness says how far
    /// f_k bends.
    bool free_outline = false;
    /// Optimize i alone (in the plane), every other vertex kept at the convex embedding: the
    /// other reading of the paper's constraint, which keeps the common domain.
    bool only_i = false;
    /// A given layout of the flattened face f_k: a position in the plane z = 0 for i and every
    /// corner of the outline (input ids). Then f_k is laid out so, before and after the
    /// collapse, and stays so through the optimization: the atlas maps the faces of i's umbrella
    /// as the plane's two triangulations of that layout do -- as a surface map flattening the
    /// same umbrella to the same positions does. The rest is embedded over it: a Tutte
    /// embedding of the link with the outline at its corners, lifted by an LP that keeps every
    /// tet of both patches positive, certified exactly. Empty: the convex embedding.
    std::map<Vid, std::array<double, 2>> cap;
};

/// A boundary edge collapse: i collapsed into j, which keeps its position.
struct CollapseInput
{
    /// Every tet at i or j, any orientation, none flat.
    Tets tets;
    /// Positions by local id.
    Positions X;
    /// Exact positions by local id, X their roundings (vertices an application has not rounded
    /// yet, whose tets may be flat or turned over at X); empty: X is exact.
    std::vector<QVec> Xq;
    Vid i = 0, j = 0;
};

struct Report
{
    /// Empty when the atlas was built.
    std::string failure;
    /// Corners of f_k (the outline of i's umbrella), link faces, chords (all, and at j).
    size_t outline = 0, link_faces = 0, chords = 0, chords_at_j = 0;
    /// Tets of the two patches, chords split.
    size_t before_tets = 0, after_tets = 0;
    /// The convex embedding certified in its own arithmetic; and once rounded to doubles.
    bool init_certified = false, init_certified_double = false;
    /// The optimization ran (from a certified embedding in doubles).
    bool optimized = false;
    /// The embedding the map uses is certified (always, unless free_outline).
    bool certified = false;
    /// AMIPS (volume weighted mean over both patches), and the largest conformal distortion
    /// sigma_max / sigma_min of a tet, at the convex embedding and at the final one.
    double amips_init = 0, amips_final = 0;
    double conformal_init = 0, conformal_final = 0;
    /// The largest max(r, 1/r) of a tet (r as for Options::volume_weight), at the convex
    /// embedding and at the final one: 1 where every tet keeps its share of volume.
    double volume_init = 0, volume_final = 0;
    /// Tets left out of the energy: none, as every rest shape is computed exactly.
    size_t unweighted_tets = 0;
    /// With free_outline: the largest |z| of a corner of f_k over the size of the domain.
    double outline_flatness = 0;
    /// Bits of the largest numerator or denominator of the exact embedding.
    size_t init_bits = 0;
    double seconds_init = 0, seconds_opt = 0;
};

class CollapseAtlas
{
public:
    static CollapseAtlas build(const CollapseInput& in, const Options& opt = {});

    bool ok() const { return m_report.failure.empty(); }
    const Report& report() const { return m_report; }

    /// A point of the mesh before the collapse, where it goes: by the atlas inside the patch;
    /// nothing outside it, where the map is the identity.
    std::optional<Eigen::Vector3d> to_after(const Eigen::Vector3d& x) const;
    /// The inverse: a point of the mesh after the collapse; nothing outside the patch.
    std::optional<Eigen::Vector3d> to_before(const Eigen::Vector3d& y) const;
    /// The same maps in exact rationals, nothing rounded: an image's preimage is the point
    /// itself. `outside`: not in the patch (the identity there); `lost`: the parameter point
    /// is in no tet of the other patch, which a certified atlas never gives.
    enum class Where { outside, mapped, lost };
    Where to_after_exact(const QVec& x, QVec* y) const;
    Where to_before_exact(const QVec& y, QVec* x) const;
    /// A point of the patch before the collapse in the common domain, exactly.
    Where to_parameter_exact(const QVec& x, QVec* u) const;
    /// The Jacobian of to_after at x (in the cells holding x and its parameter point).
    std::optional<Eigen::Matrix3d> jacobian(const Eigen::Vector3d& x) const;

    /// The patches (chords split; virtual vertices past the input's ids), oriented positively.
    const Tets& before() const { return m_Tb; }
    const Tets& after() const { return m_Ta; }
    /// Physical positions (virtual vertices included), the parameter positions.
    const Positions& physical() const { return m_X; }
    const Positions& parameter() const { return m_U; }
    /// The parameter positions the map uses, exactly (parameter() is their rounding; the same
    /// numbers once optimized).
    const std::vector<QVec>& parameter_exact() const { return m_Uq; }
    /// The physical positions exactly (with the chords' virtual vertices).
    const std::vector<QVec>& physical_exact() const { return m_Xq; }
    /// The corners of f_k in order.
    const std::vector<Vid>& outline() const { return m_outline; }

private:
    Report m_report;
    Vid m_i = 0, m_j = 0;
    Tets m_Tb, m_Ta;
    std::vector<Vid> m_outline;
    Positions m_X, m_U;
    std::vector<QVec> m_Xq, m_Uq;
};

} // namespace wmtk::components::tracking::volume::atlas
