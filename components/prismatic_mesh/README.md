# Prismatic mesh input

`throw_open_boundary_elements` (default `true`) controls the construction-time
open-boundary element removal in Section 4.2.6. Set it to `false` to retain those
elements in the shell band for an ablation. Removal reclassifies the selected
tetrahedra as background; it does not delete them from a retained full-domain
mesh. This switch is independent of
`quality_improvement_options.preserve_open_boundary`, which controls curve
fitting during later quality optimization. The `open_boundary` report records
the setting, removal count and original construction-tet row IDs. With removal
disabled, its count is zero and boundary candidates are not evaluated.

`thicknessratio` sets the shell target from the current mean input surface edge length.
To retain a previously constructed offset's target through reconstruction, set the optional
`shell_target_thickness` to its absolute single-side normal distance. Zero (the default) uses
`thicknessratio`; a positive value fixes the shell target independently of edge-length changes.
`rod_radius` remains the separate absolute rod target radius.

## Region quality improvement after hybrid construction

Enable the mixed-cell remeshing pipeline with `quality_improvement: true`:

```json
{
  "application": "prismatic_mesh",
  "input": "construction.msh",
  "output": "improved.vtu",
  "iterations": 5,
  "prism_dominant": true,
  "keep_background_mesh": true,
  "export_input_and_shell": true,
  "quality_improvement": true,
  "quality_improvement_options": {
    "cycles": 4,
    "time_limit": 900,
    "initial_sizing_factor": 0.25,
    "quality_target": 20,
    "smoothing_target": 18,
    "mixed_smoothing_sweeps": 120,
    "thickness_weight": 100,
    "thickness_smoothing_weight": 10,
    "thickness_tolerance": 0.05,
    "thickness_feature_angle": 30,
    "preserve_open_boundary": false
  }
}
```

The option defaults to **false**. Enable it for region remeshing and native
AMIPS-plus-thickness smoothing after the hybrid build. When enabled, its mixed
smoothing replaces the separate Jacobian/background quality stages and transition
and thickness smoothing. Disabling it does not select another quality pipeline.
The original collapse/target construction iterations and hybrid build still run.
In rod mode, shell construction and this quality stage run first with rod tets,
vertices and attachment stars reserved. Rod geometry and native prism construction
then run while completed shell cells stay fixed. Rods use their own frame/radius
energy rather than shell height constraints. A finite positive nominal shell
thickness is required when a shell quality stage is present.

To run only the new native AMIPS/thickness smoothing, keep
`quality_improvement: true` and set
`quality_improvement_options.topology_enabled: false`. This skips post-build
split/collapse/swap stages. The removed 20 + 20 relocation workflow and its
configuration keys have been removed; delete them from older JSON files.
This pipeline uses strict positivity of actual cells; nonzero `min_tet_volume`
or `relative_tet_volume_floor` settings are rejected rather than silently ignored.

Each outer cycle performs mixed gradient smoothing, compatible prism-column
collapses/conforming splits/cap swaps, bulk tetrahedral split/collapse/swap/smoothing,
and another mixed smoothing stage. All actual tetrahedra, including input-volume
and background tets, enter the bulk optimizer. Its material and native interfaces
are fixed during this stage; shared vertices can move in the mixed smoothing stages.
Input faces between two shell tets are released. Other input patches preserve their
planes and coverage; coplanar patch interiors can be retriangulated while geometric
feature intersections constrain vertex motion. This exact patch policy can be
more restrictive than an approximation envelope.

The initial target edge length is `max(thickness, 0.25 * mean_offset_edge_length)`;
the mean counts unique edges of the construction's tagged offset triangles.
Before subsequent cycles, vertices of mixed cells above the quality target and
their one-ring neighbors have their sizing halved, with a nominal-thickness floor
and graded propagation to nearby vertices and paired columns.

Mixed smoothing minimizes squared excess native AMIPS above `smoothing_target`,
with a small log-AMIPS regularizer, plus `thickness_weight` times squared relative
reference-height error. The default thickness weight is `100`; an explicit JSON
value overrides it. Analytic gradients, projected input freedom and halving
Armijo line searches require lower local combined energy and positive cells;
individual cell qualities may worsen. Projection uses a slab whose relative width
is `max(0.25, current_error)`. The height direction is the original optimal normal,
or the initial column direction if unavailable. It is not nearest-surface distance
or every incident input face's normal thickness.

`quality_improvement_options.preserve_open_boundary` (default `false`) controls
open sheet rim curve constraints independently of quality improvement and joint
smoothing. Set it to `true` to enable the following fitting and projection rules;
`false` skips curve fitting and curve projections in both the shell and final
native joint stages, while retaining AMIPS and thickness optimization.

When enabled, open sheet rims use immutable input polylines and their two normal translations
at the target thickness. Referenced skin vertices slide along these curves;
feature corners above 30 degrees retain one pinned skin vertex per side, while
uncollapsed duplicates can slide on the adjacent segments. Skin identification
requires an offset triangle whose three distinct parents form an input face;
sharing a rim anchor or normal alone is insufficient. Interior cap points
at intermediate heights do not bind to a full-height skin curve. Splits propagate
the references. Initial fitting backtracks to retain positive native cells and
keeps each cell below the larger of 100 and its pre-fit AMIPS;
unresolved distances remain explicit in `final_open_boundary_features`. Exports
include `open_boundary_side`, `open_boundary_target` and
`open_boundary_curve_distance`; reference segments are recorded in
`open_boundary_reference_curves` for independent checking.

Thickness error also activates vertices whose incident cells already meet the
AMIPS target. `thickness_tolerance` defaults to a relative error of `0.05` (5%).
The neighbor term, weighted by `thickness_smoothing_weight` (default `10`), penalizes
differences of relative height error along shell-interface edges. Degree-normalized
pairs exclude opposite sheets, reference-normal changes above
`thickness_feature_angle` (default 30 degrees), and target-height ratios above 1.5.
It smooths the scalar height field rather than applying a position Laplacian across
features. Input feature constraints remain in force. Interface points without a
valid height reference remain eligible for AMIPS relocation under the existing
geometry, exterior and rod-reservation constraints. Their missing references are
counted in the report; no nearest-surface reference is invented for them.

Smoothing stops when no move is accepted or both AMIPS and enabled height criteria
are met. Zero weight disables its corresponding height criterion; setting both
thickness weights to zero disables height energies and height-based activation.
Topology operations have their
own validity/acceptance rules and can temporarily increase the combined energy.
Neighbor pairs are rebuilt after topology changes; split vertices retain interpolated
reference directions and heights.

Every completed stage checks positive actual cells, oriented conforming faces,
region connectivity/adjacency and shell-background interface Euler signatures,
input patch geometry, exterior preservation, and domain volume. Failed stages
roll back. A non-box exterior keeps its exact initial triangulation and fixed
vertices; this also fixes an exposed offset boundary if background was removed.
The time limit is soft and checked between operations. Output selects the valid
stage with the lowest global maximum native AMIPS. The combined AMIPS,
point-height and neighbor-height energies remain available as diagnostics, with
exact accumulation of floating-point contributions. This energy sum is not a
refinement-invariant functional and does not select the output checkpoint.

A final background-only cleanup targets native background tet/pyramid AMIPS above
100. It first relocates individual vertices, then jointly relocates a bad cell's
free vertices with a direction projected against the volume gradients of extreme
neighboring tets. A final pass expands to one ring of movable background vertices
(at most 48 per block). Every accepted step lowers incident AMIPS loss and preserves
positive native cells. Shell/input/exterior vertices and rod reservations remain
fixed, and connectivity is unchanged. The phase uses up to 80 vertex sweeps, 1000
joint sweeps and 1000 expanded sweeps, with a separate 120-second soft cap for the
whole cleanup. Its timing and residuals appear in `background_relocation`; it does
not guarantee that every background cell reaches 100. The repaired candidate is
compared with earlier valid stages using the same maximum-AMIPS checkpoint rule.
With `cycles: 0`, the shell quality API remains an export-only operation.

Rod runs retaining background perform this cleanup after rod construction even
when shell `quality_improvement` is disabled. Rod/frame geometry stays fixed; a
changed background is exported as native improved cells without stale construction
reference-tet IDs. The original radius, frame, joint and local remeshing options
continue to control the rod construction stages.

Reports include baseline/final energies and thickness errors, and
separate `quality_target_met` and `thickness_target_met` flags; `target_met` requires
both. Finite budgets do not guarantee AMIPS below the target or height convergence,
sizing convergence, or a global nonadjacent-cell intersection certificate.

`quality_improvement.hpp` exposes `QualityImprovementOptions`,
`improve_prismatic_mesh_quality`, and `write_improved_prismatic_mesh`. The returned
`ImprovedHybridMesh` owns its new coordinates, native cells, material regions,
source vertex IDs, geometric/discrete references, and quality report. The original
`PrismaticMeshInput` and `PrismDominantMesh` remain construction/reference data.
Remeshing changes cell ownership, so improved output omits construction-only
`source_tet_ids` and `tet_decomposition` rather than reporting stale references.
New vertices receive unique source IDs above the original range; existing IDs
are retained. Geometric references without a discrete input vertex export
`corr_input_vid = -1` and retain their `reference_base` field.

VTU, MSH, filtered input-and-shell exports, and the in-memory component route all
use the same final mesh. They include `AMIPS_native`, `cell_type` (10/13/14),
`region` (1 input, 2 shell, 3 background), `tag_0`, `offset_tag`,
`full_mesh_cell_id`, `vid`, `corr_input_vid`, `original_vertex_row`,
`reference_base`, `reference_normal`, `target_normal_thickness`,
`target_edge_length`, `projected_height`, and `reference_height_error_ratio`.
`thickness_constrained` is 1 where the height constraint applies and 0 elsewhere;
unconstrained points use zero target height, projection and error rather than NaN
tokens, so the ASCII MSH reader can load the same fields reliably.
Raw AMIPS has ideal value 3; prisms and pyramids use order-4 native integration,
not a maximum over tetrahedral decompositions. Reports are stored under
`quality_improvement` in `<output_stem>_hybrid.json` or the memory result's
`hybrid` report. The original reference-mesh offset-face companion is not exported
for this new row space.

## Rod rings in mixed volume/shell/rod meshes

`rod_mode` uses original vertex correspondence to construct rods. The same
input may contain curves, sheets and fixed input volume. For example:

```json
{
  "application": "prismatic_mesh",
  "input": "construction.vtu",
  "output": "result.vtu",
  "rod_mode": true,
  "rod_radius": 0.04,
  "iterations": 5,
  "prism_dominant": true,
  "keep_background_mesh": true,
  "thickness_smoothing_iterations": 60,
  "export_input_and_shell": true
}
```

The input supplies `labels`, `vid`, `corr_input_vid`, `tag_0` and `offset_tag`.
Input coordinates and volume cells stay fixed. Rod edges are maximal input edges
without input face/solid cofaces. Attachments and branch joints preserve their
original band one-rings and offset points. At a free end, the correspondence
boundary of its disk region supplies the terminal ring. A complete planar prism
fan defines a flat end; its exterior offset cap is returned to background.
Unsuccessful endpoint fans retain their supplied valid tet caps.

The default rod pipeline uses this construction path:

1. Group offset-front vertices by their original input correspondence. Collapse
   legal same-region surface edges until each ordinary region is a single cycle.
   Surface link, region topology and complete band/background volume checks apply.
   Protected endpoints of candidate collapse edges are excluded. Regions that
   remain triangular patches are reported and retain their tets.
2. Use the maximum valid ring degree on each rod as its target. Split deficient
   ring edges, including their background cofaces. No new centerline sections are
   inserted. Original correspondence is preserved; inserted offset points inherit
   their ring's input parent.
3. Build directed centerline frame fields. Each vertex frame is the equal-weight
   quaternion mean of its incident edge frames. Transport the circular reference
   direction through the averaged vertex planes, snap the terminal phase to a
   degree slot and distribute its residual by arc length. Failed transport paths
   retain their initial poses and record the reason.
4. Orient each ring and fit its cyclic origin to the transported frame. Adjacent
   rings connect the same material slot `k -> k`; later fitting preserves these
   labels. One rod layer contains every sector between a pair of rings.
5. Insert missing exterior correspondence edges by local surface swaps. Both
   incident volume stars are reconstructed together with positive tets, unchanged
   vertices and an identical combined cavity boundary. A bounded search may try
   pure-background 2-3 swaps first. Complete layer repairs commit together; failed
   repairs roll back.
6. Construct all sector prisms of a layer together. Old intra-layer tet faces do
   not constrain construction. Native prism Jacobians, positive compatible new
   reference splits, actual external caps and retained background interfaces are
   checked. Background requires a valid pyramid cavity for every exterior quad;
   a failed layer retains tets without propagating vertex marks to its neighbors.
7. Reconstruct shell prisms and shell pyramid/tet transitions with the existing
   shell converter. Native rod cells and their background pyramids are reserved;
   the combined mixed mesh is validated for complete source ownership, positive
   native cells and matching oriented interfaces.
8. Check free terminal rings against every actual prism cap. Reclassify exterior
   same-parent cap tets only when the full fan matches and the cap has no other
   band interface. Input coordinates and reference connectivity stay fixed.

`rod_radius` is an absolute radius; zero uses `thicknessratio` times the mean
centerline edge length. Optional final `thickness_smoothing_iterations` fits rod
radius/section planes and shell normal thickness while improving native prism
AMIPS. Input/protected points, correspondence and connectivity stay fixed.
Tet and pyramid shape quality is not optimized: positivity alone permits very
poor shapes. The final smoothing stage is opt-in and defaults to zero.

`rod_edge_based: true` selects the edge-link alternative for pure or mixed inputs
with `rod_mode: true`. Every source edge must be internal to the supplied
manifold tet mesh and have a complete offset-vertex link cycle. This topological
cycle does not imply that a geometrically valid prism pairing exists.

The preparation separates shared link vertices by stellar splits of complete
radial edge stars, including background cofaces. Each split strictly reduces
the excess frame ownership. It inserts an exact centerline midpoint for each
source edge and uses its half-edge link as the section, independently of whether
the corresponding offset-front region has already collapsed to a cycle.
Additional splits create the original-vertex transition regions between ports.
The rod domain is reselected as the remaining input-vertex stars; outer children
stay in the background. `edge_based_preparation` reports both band volumes, the
split operations and the removed frame overlap. All existing point coordinates
and the original embedded centerline are preserved during preparation.

The typical edge-section degree on each path supplies a coarsening preference.
After checked collapses, the largest surviving ring sets the common degree;
smaller rings are split until the valid section degrees agree. These full-star
splits can refine a protected joint port without moving its existing points;
the refined protection snapshot is refreshed before later operations.
Oriented ring cycles are extracted before material mapping. After all topology
and degree work, continuous rays are transported from the first actual section
control to the last, through geometric section planes. Edge-midpoint normals
follow their source edge; corner normals use the normalized sum of the incoming
and outgoing directed tangents, independent of ring phases. Only the terminal
section is rounded to its degree lattice. Its angular residual is wrapped to
[-pi, pi] and distributed by centerline arc length. Once this continuous field
is complete, intermediate rings choose their closest cyclic vertex origin
against it. This only assigns material indices; it does not rotate or refit
the transported poses. An arbitrary pre-transport vertex zero therefore cannot
force the optimizer to twist the physical mesh by a whole ring sector. There
is no cyclic-shift DP. An open path keeps its first origin fixed and applies
the terminal rounding permutation at its last ring. A closed path records
that terminal permutation on one seam without relabeling the shared first
section. `material_mapping` reports
the controls, terminal permutation and correction at each station.

Before constructing native prisms, `rod_position_iterations` (default 20) sweeps
optimize positions throughout the still-tetrahedral rod volume. Ring order and
connectivity are fixed. The energy combines AMIPS of all coupled rod/background
tets with transported circular-section and carrier-radius targets; `rod_position_weight`
(default 100) weights the radius-normalized geometric error against mean AMIPS.
Every valid prism-cap ring, including intermediate transition rings, receives
full frame targets directly from the corrected transported pose. Radial edge
`k` has angle `2*pi*k/n` for a ring with `n` edges (`k=0,...,n-1`). Their phase
is not refitted to current vertex positions. Points outside those rings use `rod_laplace_weight`
(default 10) penalizes Laplace residuals. Front vertices use surface neighbors
and a carrier-radius penalty to avoid shrinkage; other intermediate rod points
use their volume neighbors. One adjacent layer of pure-background interior
vertices can relax, while the outer boundary stays fixed. Damped
Newton directions with backtracking must decrease the combined energy and keep
every affected tet strictly positive. Input vertices and protected joint points
stay fixed. The `tet_position_optimization` report records energy history,
mapping/connectivity preservation and candidate prism geometry before/after.
Zero sweeps provides a comparison with degree alignment alone. Local interface
swaps and atomic layer/background-pyramid construction then use the same native
positivity and conformity checks as the default pipeline. Infeasible layers
retain tets. Structural refinement precedes junction protection; subsequent
operations preserve the refined junction stars. Rod edges are maximal input edges
with no input-face or solid cofaces; sharing an attachment vertex with a sheet is
allowed. Shell-owned link points are separated by radial splits before native
construction, retaining their shell correspondence. Input faces and solid cells
are retained. A particular prism percentage is not guaranteed.

Mixed processing orders the stages as shell construction, shell quality improvement
(when enabled), rod frame/radius geometry optimization, and atomic rod prism
construction. Shell remeshing reserves rod tets and attachment stars. Its native
result is handed back through compatible positive reference splits, preserving
the original rod vertex rows and mapping. If no compatible handoff exists, the
shell quality checkpoint is rejected and the valid shell construction is retained;
the report records the reason. During rod geometry, swaps, local BG remeshing and
pyramid reconstruction, completed shell cells and their BG pyramid bodies remain
fixed. After native reconstruction, enabled joint smoothing also releases local
shell/rod surface attachments and neighboring background interior points. This
pass scores actual native prisms, pyramids and tets with AMIPS, reference-height
and surface Laplace energy. Input, exterior and distant points stay fixed, as does
all connectivity. Each move lowers combined energy and retains positive incident
native cells. When `preserve_open_boundary` is enabled, its curve constraints also
remain active in this pass. The existing
`rod_joint_smoothing_iterations` and `rod_joint_smoothing_weight` control this pass,
with the quality options supplying the AMIPS target and thickness weight.
With background retained, background-only relocation also runs before this pass
to reduce extreme transition cells before they dominate its gradient. The
report records this as `background_before_joints`.
`native_joint_optimization` records its accepted moves and energy history. The
final mesh is validated together. Mixed quality exports retain
`construction_region`, `rod_region`, `joint_one_ring`, and native AMIPS fields.

`rod_background_remeshing` (default false) optionally remeshes pure background
after the rod position solve and before interface swaps/prism construction.
`rod_background_remeshing_radius` is the outward Euclidean distance from the
actual rod surface in mesh units; zero uses the rod radius. Background tets
with a vertex in that neighborhood form the patch. Rod cells, rod points,
the patch boundary faces, and existing points farther than the radius stay
fixed during this stage. TetWild split, collapse, swap and AMIPS smoothing
operate inside the patch; no CDT is used. The later interface swaps can then
adjust the rod/background triangulation using the updated background stars.
`rod_background_remeshing_target_length` defaults to the rod radius and grades
to twice that length away from the rod. `rod_background_remeshing_passes`
(default 2), `rod_background_remeshing_time_limit` (default 30 seconds), and
a 2000-split budget bound the experiment. The rod report includes the selected
neighborhood, operation counts, quality before/after and time-limit status.
This stage preserves the interface during remeshing; it does not guarantee
that the subsequent prism/pyramid construction will succeed on every layer.

`rod_coupled_optimization_rounds` (default 0, maximum 3) adds alternating
background-remeshing and simultaneous rod/joint/background geometry rounds.
It requires edge-based rods, retained background and local background
remeshing. A round first remeshes the background with the current rod fixed,
then optimizes the whole rod surface together with free pure-background
vertices throughout the surface-distance neighborhood. The neighborhood outer
boundary and input centerline stay fixed. `rod_coupled_optimization_iterations`
(default 20), `rod_coupled_geometry_weight` (default 100), and
`rod_coupled_smoothing_weight` (default 10) control each geometry round. Shared
surface Laplace rows include mapped ring points and tet/joint regions, without
a split by the eventual native cell type. Every move decreases combined energy
and retains positive incident tets. The joint displacement bound is measured
from its initial geometry across all rounds. Native prism/pyramid reconstruction
runs after the final round. `coupled_optimization` records each remeshing/geometry
report and how many newly created background points actually moved. Zero rounds
retains the prior single background-remeshing stage without this coupled solve.

`rod_joint_smoothing_iterations` (default 0) enables a separate joint geometry
pass between regular rod positions and background remeshing. Only branching
joint offset stars and their neighboring pure-background interior points move;
input positions, frame labels, and all tet connectivity remain fixed. The
energy combines incident rod/background AMIPS, transported port-frame targets,
joint-core radius fitting, and surface Laplace energy. `rod_joint_smoothing_weight`
(default 20) weights Laplace energy and `rod_joint_geometry_weight` (default 100)
weights geometry. The core reference is the union of incident capsules;
`rod_joint_blend_radius_ratio` (default 0) optionally smooths that union, with
a positive blend width in rod-radius units. Each accepted move decreases total energy
and keeps all incident tets positive. Joint offsets have no cumulative radius-based
displacement cap; frame/radius energy, descent and per-step backtracking control
movement. This pass explicitly refreshes the protected coordinate
snapshot after validation; joint collapse/swap protection remains in force.
`joint_smoothing` reports the released/moved points and energy history, and
`junction_protection` distinguishes initial coordinates from the accepted
protected geometry snapshot. The default zero iterations retains frozen joints.

`rod_position_smoothing_weight` enables optional surface fairing after the
existing tet position pass. Its default is zero, preserving that pass alone.
The extra pass uses `rod_position_smoothing_iterations` (default 20) and is
warm-started from the original pass. One layer of neighboring pure-background
interior vertices can relax with the surface; the outer boundary stays fixed.
Its `rod_position_smoothing_geometry_weight` (default 1000) fits physical radius
and section planes, with a weaker material-slot tether to discourage angular
crowding. This weight is separate from the unchanged original position pass.
It penalizes longitudinal second differences of the fixed mapped radial vectors
after parallel transport between section planes, with weights for nonuniform
centerline spacing. Circular stencils also regularize spacing around each ring.
Parallel-transported circular sections have zero fairing residual even at real
centerline bends; the centerline itself is not smoothed. Radius/plane fitting
and tet AMIPS stay in the energy, and the same positive-volume line search applies. Joint offsets
remain protected. Reports label the additional energy as
`surface_fairing_squared_error` in the separate `tet_surface_smoothing` report.
The original `tet_position_optimization` report is retained. Fairing operates
before prism reconstruction; it is distinct from the optional final `thickness_smoothing_iterations` pass,
whose non-prism tet objective is validity only.

`ignore_background_mesh: true` explicitly removes exterior cells before
preparation and all optimization/conversion checks, retaining input volume and
band. It overrides `keep_background_mesh`. Otherwise the supplied background
participates in geometric validity even if the output filters exterior cells.

Reports include `vertex_regions`, `target_degrees`, `ring_edge_splits`,
`frames`, `frame_mapping`, `frame_topology_rounds`, and per-layer acceptance
reasons. Mixed conversion nests rod-layer and shell reconstruction reports.
`construction_region` cell values distinguish fixed volume/background (0), shell
band (1), rod band (2) and shared transitions (3). `rod_region` distinguishes
prisms (1), other band tets (2), branch-joint tets (3) and other band cells (4).
The input-and-shell export omits background cells while retaining the same native
cells, coordinates and reference decompositions.

Ring-edge splitting changes circumferential degree; centerline edges and input
vertices stay fixed.

Atomic rod-layer reconstruction first plans disjoint background pyramid cavities
in a batch. Layers rejected specifically for `overlapping_cavity` then get a
sequential retry on a private updated tet mesh: materialize the accepted batch,
protect the two reference tets forming each pyramid body, and search again using
the remaining/new background tets. Each successful quad updates the temporary
face and edge-star indices before the next quad is planned. Any failed quad
rolls back that retry's entire rod layer, including new points and connectivity.
The successful retry sequence is replayed together with the original batch only
when the final hybrid mesh is assembled and validated. Other failure categories
are not retried by this stage. Existing coordinates, centerlines, input volumes,
and already accepted pyramid bodies remain fixed; no CDT is used.

`background_pyramid_reconstruction.initial_rejections` records the original
batch failures. `sequential_overlap_retry` records attempted/recovered layers,
per-layer retry failures and rollback progress; `sequential_applied` counts the
additional pyramids. A retry can still fail when the remaining tet sector is
disconnected, has no positive kernel, or needs an unsupported repartition. The
report's reference-tet row lists describe the corresponding reconstruction step;
later successful retries may reuse its supporting tet rows.

Shell exterior quads use the same batch-plus-sequential overlap retry. After the
shell marker solve selects the actual native cells, cavities are replanned for
only their emitted quads, so a retry cannot depend on an inactive candidate.
If the emitted set cannot be reconstructed, its affected offset corners become
transition marks and shell reconstruction is retried. The original candidate
diagnostics remain at the report root; `emitted_quad_planning` records the final
active-quad plan.

## Surface construction

Run from the repository root:

```sh
cmake --build build --target wmtk_app -j 4
./build/app/wmtk_app -j mydata/prismatic_mesh.json
```

The JSON `input` and `output` paths are relative to the JSON file's directory. Example:

```json
{
  "application": "prismatic_mesh",
  "input": "deliverable/cube/cube_2_construction_correspondence.vtu",
  "output": "resultmesh.vtu",
  "thicknessratio": 0.1,
  "iterations": 5,
  "keep_background_mesh": false,
  "prism_dominant": true,
  "min_tet_volume": 0,
  "smoothing_max_backtracks": 40
}
```

The input can also be a **Gmsh 4.1 `.msh` file**, in ASCII or native-endian binary
with 8-byte data sizes. For the Thingi10K construction sample, set the input directly:

```json
"input": "thingi10k_offset_construction_sample20/models/55928/out.msh"
```

No VTU conversion is needed. MSH input must contain only four-node tetrahedra and a
scalar `corr_input_vid` NodeData field covering every node. For construction exports,
the reader follows volume physical group **names**, through their entity associations:
`tag_0` = input solid, `offset` = offset band, `ambient` = background. The aliases
`input`, `offset_band`, and `background` are supported too; physical group numbers
are not hard-coded. Input vertex labels are derived from input tets, offset vertices
are identified by nonnegative correspondence, and other vertices are background.

Without a `vid` NodeData field, a node's source ID is **its Gmsh node tag minus one**,
matching the construction export's zero-based `corr_input_vid`. With `vid`, correspondence
refers to that explicit source ID instead. The reader never treats correspondence values
as file row indices. Noncontiguous tags and reordered node/element data are supported;
coordinates and tet corner order are preserved without rescaling or reorientation.

Pure-tet PRISM MSH exports are also readable: explicit scalar `labels`/`vid` NodeData
override inference, and the pair of `tag_0`/`offset_tag` ElementData fields override
physical group inference. Each supplied field must cover all nodes or all elements once.
Missing or invalid correspondence, ambiguous regions, duplicate IDs/tets and unknown
connectivity references are rejected. Mixed tet/prism/pyramid output must be decomposed
before loading as optimization input, just as with VTU.

The pipeline loads a tetrahedral construction mesh and its correspondence, computes targets
on the offset band (`offset_tet_tags == 1`), then optimizes offset vertices and writes the
**original input volume plus the optimized offset band** to `output`. Input volume cells
(`tag_0 == 1`) outside the band are saved before optimization and reattached afterwards.
Their connectivity is
unchanged, and all input vertices retain their original coordinates and source IDs. The input
volume and band share the same vertex rows at their interface.

By default, exterior background cells are omitted. Set `"keep_background_mesh": true` to
retain these cells and include them in the output. With background remeshing disabled, the active optimization mesh contains the
band plus background tetrahedra incident to an offset vertex, preserving the complete stars
needed for signed-volume and topology checks. Accepted topology changes update these incident
background cells. Other background cells are stored separately, checked once for positive
volume, and reattached unchanged alongside the input volume for output. Cutting away
cells with no offset vertex creates no new boundary face incident to an offset vertex.
Input vertices remain fixed. Background-only vertices also remain fixed unless the optional
background remeshing stage below is enabled. Components, normals, thickness
scale and fixed targets are computed on the band alone in both modes, so the switch compares
the effect of retaining the exterior constraints with the same target field. Background cells
must keep strictly positive volume; `min_tet_volume` applies to shell operations, newly
introduced reconstruction tets and candidate pyramid decompositions. The logs report
the optimization domain and per-iteration collapse, unlock and smoothing counts. Use distinct
output names for the two runs when comparing results.

Enable adaptive background remeshing with:

```json
"keep_background_mesh": true,
"background_remeshing": true,
"background_remeshing_passes": 2,
"background_quality_threshold": 0.1,
"background_remeshing_max_operations": 500,
"background_remeshing_max_attempts": 20000
```

This stage runs after each iteration's offset collapse/unlock/smoothing, followed by another
collapse pass. It selects background tets with **mean ratio** below the quality threshold,
and regions blocking a directed offset collapse. A repair target must pass the existing
shell-volume, orphan-vertex and link checks; at least one retained background tet must be
predicted to become nonpositive. Shell-floor failures are therefore excluded from these targets.
Mean ratio is `12 * (3 * signed_volume)^(2/3) / sum(squared_edge_lengths)`, with 1 for a regular
tet and 0 for a degenerate tet; this metric is invariant under uniform scaling.

The available operations are pure-background **2-to-3 face swaps**, **3-to-2 edge swaps**,
and backtracked interior-vertex relaxation. Vertex count, source IDs and correspondence are
preserved. Input and band connectivity/coordinates stay fixed during this stage, as do all
vertices on the exterior boundary. Enabled runs retain the entire background in the active
mesh so movable vertices have complete incident stars. This uses more memory than the default
offset-neighborhood domain. All new/moved background tets must pass the exact strictly-positive
volume predicate; background has no absolute volume floor. Quality operations strictly improve
the worst mean ratio in their cavity. Targeted repairs strictly reduce the cavity's collapse
blockers and retain at least half its previous worst mean ratio. Interior moves are bounded to
a quarter of their mean incident edge length and backtrack at most 12 times.

Operation and attempt budgets apply to each outer optimization iteration, across all local
passes. When repair targets exist, the quality phase leaves half the remaining budgets for
targeted repair. Budgets bound work; some bad tets or blocked edges may remain. The logs and
`<output_stem>_background_remeshing.json` report swaps, moves, low-quality counts before/after,
budget exhaustion, and collapses accepted by the retry. `rescued_background_blocked_collapses`
counts only accepted directions identified as background-blocked immediately before remeshing;
`additional_collapses_after_remesh` includes all retry successes. Hybrid reports include the
same diagnostics. The default `background_remeshing=false` preserves the existing algorithm.

Set `"jacobian_smoothing_iterations": 20` to enable a separate prism repair stage after
tet collapse/smoothing and before hybrid reconstruction. Its default is **0 (disabled)**.
The stage keeps input positions, connectivity and correspondence fixed and moves only offset
vertices in matched prism columns, including columns with negative Jacobians. It does not
require a valid target normal, so offset vertices skipped as singular by target smoothing
can participate here. Each move uses only the vertex's incident prisms and tetrahedra.

The local position problem is a convex squared-hinge QP: minimize deficits below
`jacobian_target` (default **0.01**, all sample weights are 1), plus
`jacobian_position_weight` (default **0.001**) times squared displacement from the position
at the start of this stage. Jacobians are divided by a fixed per-prism scale: twice the input
triangle area times the initial mean column length. Position displacements are divided by
the target thickness, or the initial column length if no target thickness is available.
The displacement penalty and bounds limit geometry and thickness changes; this stage does
not impose exact offset distance or a separate global collision constraint.

Slacks are eliminated as `max(0, target-J)`; a piecewise-quadratic Newton method with an
active-set constrained QP and line search solves each three-coordinate update. Hard
halfspaces protect incident tet volumes and already valid prisms. `jacobian_max_step_ratio`
(default **0.25**) and `jacobian_max_displacement_ratio` (default **0.5**) bound single moves
and total displacement, relative to the above thickness scale. Inscribed axis-aligned boxes
make these bounds linear and ensure the corresponding Euclidean displacement limits.
Accepted moves must reduce the actual Jacobian penalty and the penalty plus displacement
regularization. Therefore the positive target is a soft goal, not a mandatory final value.

Every trial checks the analytic side-edge Jacobian minima of **all** incident prisms, and
recomputes the exact tet volume predicate on the stored coordinates. Existing bad prisms may
improve gradually; already positive prisms must remain positive. New worst reference points
can be added to the local solve before retrying. Modified shell tets must exceed
`min_tet_volume`, while background tets only require positive volume. Failed local solves
leave the vertex unchanged; phase-I/search budget failures are reported without claiming
mathematical infeasibility. A round with no accepted moves stops this stage.

The hybrid report's `jacobian_smoothing` object contains options, initial/final metrics,
per-round progress and rejection categories, every moved vertex's old/new position and
column length, and all candidate prisms' normalization scales and minimum Jacobians.
For a paired experiment use the same executable with iterations 0 and 20, and separate outputs.

Set `"prism_dominant": true` to convert the optimized band into a conforming mixture of
prisms (VTK wedge, type 13), pyramids (14) and tetrahedra (10). The default is false for
compatibility with the tetrahedral workflow. Conversion is a separate final stage in
`prism_dominant.cpp`; existing vertex positions and attributes remain intact. Feasible
background interface cavities gain a new kernel point and a pyramid. The band tetrahedral
connectivity is updated to the final reference splits after optimization.
A filename without an extension gets `.vtu` appended.
For this example, the output is `mydata/resultmesh.vtu`.
To export the prism-dominant volume as MSH, set `"output": "resultmesh.msh"` and
`"prism_dominant": true`. The `.msh` writer uses **Gmsh 4.1 ASCII** with native linear
tetrahedra (Gmsh type 4), prisms (6) and pyramids (7). Coordinates are written with
round-trip double precision. Three volume physical groups identify `input` (1),
`offset_band` (2) and `background` (3), when present. Vertex correspondence and cell
attributes are preserved as NodeData and ElementData. Mesh node/element tags are
one-based export IDs; `vid` and `corr_input_vid` still contain the original source IDs.
The offset-face companion remains `<output_stem>_offset_faces.vtu`, and hybrid conversion
still writes `<output_stem>_hybrid.json`. Both `.vtu` and `.msh` also support pure tet output
when `prism_dominant` is false.

Set `"export_input_and_shell": true` to additionally write
`<output_stem>_input_shell.msh` and `<output_stem>_input_shell.vtu`. Both contain the **union
of input volume and shell** (`tag_0 == 1` or `offset_tag == 1`), with background cells and
unused background-only points omitted. These are filtered exports of the same final result;
coordinates, mixed-cell types, correspondence and reference decompositions are preserved.
All input points are retained, including isolated input points. The extra hybrid report records
the filtered cell counts; `source_tet_ids` continues to use rows in the full reconstructed
reference mesh. The main output is still written as configured. The option defaults to false.

`load_prismatic_mesh(path)` dispatches by `.vtu`/`.msh` extension and returns a
`PrismaticMeshInput` containing WMTK `TetMesh` connectivity, vertex coordinates,
tetrahedra, and the following required VTU fields (inferred or read as described above for MSH):

| Field | Association | Meaning |
| --- | --- | --- |
| `labels` | PointData | 0 = other, 1 = input complex (including volume-interior vertices), 2 = offset surface |
| `vid` | PointData | Unique original vertex ID |
| `corr_input_vid` | PointData | Original input vertex ID for every offset vertex; -1 elsewhere |
| `tag_0` | CellData | Input volume membership (0/1) |
| `offset_tag` | CellData | Offset band membership (0/1) |

`offset_tag` is intentional: `offset` is zero in the construction export.
On loading, VTU `labels` becomes `vertex_tags` (1 = input, 2 = offset, -1 = other),
and VTU `offset_tag` becomes `offset_tet_tags` (1 = band, -1 = other).
The source VTU uses 0 for these other vertices/cells; it is converted to -1 in memory.
`keep_offset_band(input)` filters tetrahedra and cell attributes together, preserving their
order and tag values, and rebuilds the WMTK mesh. Vertex arrays, IDs, tags and correspondence
remain unchanged; vertices unused by the band are inactive in the rebuilt mesh.
The loaded input-vertex count includes those inactive vertices. Compare component coverage
against the **active input vertices in the band**, not against the full-file input count.
The logs report both counts and the number of active input vertices with zero, one or multiple
components; two-sided sheets can have more than one component per input vertex.
The component entry point in `prismatic_mesh.cpp` handles configuration and loading, then
calls `prism_main(input)` in `prism_main.cpp`, where the algorithm pipeline continues.
After filtering, `label_offset_faces(input)` labels each unique face whose three vertices
have `vertex_tags == 2`. `offset_face_tags[face.fid(*input.mesh)]` is 1 for three distinct
`corr_input_vid` values (bijective), 2 for exactly two equal values, 3 for all equal,
and -1 for non-offset faces. The vertex rule applies to all faces, not just boundary faces.
Face tags must be recomputed after topology or correspondence changes.

Before extracting the band, `handle_open_boundaries(input)` processes the full construction
mesh according to Section 4.2.6. An open input edge has exactly one incident shell input
triangle and belongs to no input-volume tetrahedron (`input_cells == 1`). A shell input
triangle has three input vertices and an incident band tet; shared triangles are counted once,
including on two-sided sheets. Input-volume membership is checked before filtering the mesh.
Candidates are band tets in the union of the two input endpoint stars, so they include
configurations with only one input vertex.

Protection uses curve endpoints, not an interior-fan classification. Count incident
input surface triangles per edge: one identifies an input open-boundary edge; more than
two identifies a shell-intersection edge. A shell-intersection graph vertex with degree
one is an endpoint. Protect its one-ring only if it is not an input open-boundary vertex.
Interior vertices along X or T intersection lines are not protected merely by their
nonmanifold incidence. Rod ends attached to non-rod faces/solids and branching rod
joints protect their connection stars, including attachments on shell open boundaries.
Free rod ends and isolated loops have no protected one-ring. Path stops are classified
separately from protection, so free ends still terminate graph traversal safely.
The open-boundary exclusion applies only to shell-curve endpoints.

`initialize_junction_protection()` captures each connection point's band-tet one-ring
before rod preprocessing or open-boundary trimming. Collapse cannot remove an offset
vertex belonging to those cells. Collapse/unlock retain the current protected reference;
explicit conforming rod refinement may replace it. Shell reconstruction and shell-to-rod
handoff also refresh the reference after validating their positive, conforming partition,
unchanged source connections and protected geometry, domain volume, and the topology of
each connection point's complete and per-material links. The protected vertex set follows
the accepted current star, including inserted offset vertices. Nonplanar exterior quad
diagonals remain fixed during handoff. `validated_reconstruction_updates` records these
accepted reference updates. Subsequent collapse/unlock checks still require every tet in
the accepted protected reference to survive. This is a no-collapse rule,
not a blanket freeze of all nonmanifold vertices or of all vertices with the same parent.
During collapse and target smoothing, protected offset vertices retain their distinct original
positions instead of following a shared component target that assumes they can collapse.
Target smoothing and optional Jacobian smoothing skip these vertices; ordinary vertices
continue to optimize. After hybrid reconstruction, the residual-edge AMIPS and surface
AMIPS/thickness passes may relocate no-collapse junction offsets without changing connectivity
or removing vertices. Their incident-cell validity and energy checks still apply. Existing
rod-attachment/joint and fixed-background position constraints apply separately.
The hybrid report's `junction_protection` records the two kinds of centers, original
current protected-cell count, no-collapse offset vertices and connectivity verification result.
Output fields `connection_kind` (1 protected rod attachment/joint, 2 off-boundary shell-curve end, 3 both),
`no_collapse` and `connection_one_ring` make the protected region inspectable.

Set `"transition_smoothing_iterations": 8` for optional geometry relaxation after hybrid
reconstruction (default 0, range 0--100; requires `prism_dominant`). The no-collapse mask
still protects topology, while protected and marked outer offset vertices and one adjacent
surface ring may move. Input points and completed rod-prism frames remain fixed. First,
inward correspondence rays relax toward the convex envelope of the input vertex's active
one-ring, computed from an immutable snapshot. Then a bounded local descent reduces squared
positive signed heights across oriented surface hinges. This penalizes concave folds without
flattening already convex parts. It is a local objective, not a guarantee of global convexity
when the fixed input or interface requires concavity.

Each move preserves exact-positive reference tets, the volume floor for modified band tets,
both pyramid decompositions and analytic global prism Jacobians. Reference tet determinants
and minimum native Jacobians retain at least 25% of their pre-smoothing values.
Native tet/pyramid AMIPS cannot exceed the greater of 10
and its initial value; prisms use a conservative native AMIPS bound from the maximum corner
Frobenius norm and the global minimum determinant. Total motion is limited to half a local
mean surface edge length; fairing retains at least half the initial column's projection along
its original direction. Failed moves backtrack or leave the point unchanged.

The `transition_smoothing` report records before/after coordinates, concavity energy and
the safeguards. Reconstruction-only position/boundary checks are distinguished from final
geometry, since this stage intentionally adjusts the offset boundary. The no-collapse and
connection fields continue to describe topology protection even when those coordinates move.

Stacked offset constructions may use the same vertex as one layer's offset and another
layer's source. The readers retain the raw source/target links in
`junction_protection.layered_correspondence`, compose chains to their original input root,
and protect the shared vertices, affected descendants and source-volume offset vertices as
junction stars. Cyclic or unresolved chains remain errors. Source curve/sheet simplices
provided by the memory input are retained; a shared vertex keeps its original geometry
without being relabeled as an ordinary input vertex. Existing volume vertices also remain
fixed even when they carry offset correspondence. Protected junction cofaces with composed
parents are counted separately from invalid ordinary rod cofaces.

This is a conservative union-band policy, not a separate role/optimizer per offset layer.
Large or extended overlaps can remain mostly tetrahedral. `connection_kind` uses bit 4 for
these layered junction centers, alongside bits 1 (rod connection) and 2 (shell terminal).

The type `tau^n_m` counts offset vertices (`n`) and their distinct input identifiers (`m`).
The pass unmarks `tau^2_1` only when the edge between its two input vertices is on the open
boundary, and unmarks `tau^3_1`. It unmarks `tau^3_2` unless its distinct labels map to an
existing input edge outside the open boundary. `tau^1_1` and `tau^3_3` are preserved.
A `tau^2_2` is unmarked only when its offset label set matches its two input vertices and
that input edge is open. Decisions use the initial boundary and candidate sets, with resolved
correspondence rows preserving the meaning of noncontiguous source IDs.

Unmarking only sets `offset_tet_tags` to -1. The pass preserves all tetrahedra, coordinates,
input-volume tags and vertex attributes. The subsequent extraction computes targets on the
remaining band; with `keep_background_mesh=true`, unmarked cells join the background
optimization domain. They are excluded from the shell unlocking schedule. Logs report open
edges, candidate tets, unmarked tets, junction vertices and protected candidate tets.

`evaluate_target_positions(input, thicknessratio)` then computes targets without moving
the mesh. `thicknessratio` defaults to 0.1 and must be finite and positive. Its length scale
is the mean length of **unique input surface edges** in the band mesh (edges of faces whose
three vertices have tag 1), not the mean over ambient or input volume diagonals. The target is
`p + optimal_normal * thicknessratio * input_average_edge_length`.

Active offset vertices form a graph using mesh edges with two offset endpoints and equal
source `corr_input_vid`. Connected components never traverse an input vertex or a vertex
with a different correspondence. Each component appears in `offset_components`, and
`input_to_components[input_row]` indexes the components belonging to that input vertex.
`vertex_component_ids` assigns a component to each active offset vertex; other entries are -1.

Normals come from input faces incident to the corresponding input vertex. Input faces
separate sectors in that vertex's tetrahedral one-ring. For each sector, input face normals
are oriented into its band tetrahedra and assigned to the correspondence components touching
that sector. This preserves opposite normal orientations for a two-sided sheet. A component
touching both sides inherits both constraints rather than arbitrarily flipping one side.

For unit face normals, solve `min_d sum_f (n_f.dot(d) - 1)^2`, then normalize `d`.
The solver forms an orthonormal basis of the normal span (rank tolerance 1e-10) and solves
the reduced normal equations using Eigen dense `FullPivLU` (relative pivot threshold 1e-12).
This returns a minimum-norm LS direction without regularization and supports planar rank-one
and crease rank-two normal sets. Every `n_f.dot(d)` must exceed 1e-8 after normalization.
Missing normals, degenerate supporting geometry, unavailable thickness scale, or a failed
solve/validity check mark the whole component singular. This is a conservative LS validity
test, not an independent proof that no direction could satisfy the original constrained problem.

Each component stores `optimal_normal`, `target_position`, `singular`, and `singular_reason`.
Each member vertex gets the same valid normal and target. For singular vertices the normal is
zero and the target array keeps the current position as an **invalid placeholder**; later
optimization must branch on `singular_vertex_tags` (1 singular, 0 valid, -1 non-offset/inactive).
The optimization below deliberately freezes these initial targets and component IDs.
Recomputing them is necessary only when deliberately changing the reference correspondence
or reference geometry, not during this fixed-target optimization.

`optimize_prismatic_mesh` runs `iterations` rounds (default 5), each in the order
**collapse → unlock → smoothing**. Set
`iterations` to 0 to compute targets without the original collapse/smoothing stage.
For a hybrid export without region quality improvement, set
`quality_improvement` to `false`.
For a positive iteration count, a final exhaustive collapse pass runs after the
last smoothing sweep. This consumes edges that became admissible at the final
positions before hybrid marking; otherwise they would seed unnecessary
pyramid/tet transitions. It uses the same correspondence, protection, link and
volume checks, and its counts are included in the last optimization record.
Each round attempts edges whose endpoints are both offset vertices in the same component
and with the same correspondence. A successful collapse keeps one endpoint's position,
source ID, correspondence and component. The endpoint nearer the fixed target is preferred;
if that directed collapse fails, the other direction is tried. Newly affected edges are
queued for another attempt within the same collapse pass.

Every collapse must pass WMTK's boundary-aware link condition and connectivity checks.
Before changing connectivity, the tetrahedral stars of **both** endpoints are checked for
positive volume. Retained shell cells whose connectivity changes must exceed the operation's
volume floor; background cells only need positive volume, even when changed. Unchanged shell
cells may already be smaller. Tets containing the collapsed edge
are deleted rather than kept as degenerate cells, and may also have started below the floor.
Rejected operations leave geometry and attributes unchanged. The actual survivor star is
checked again before external metadata is committed, applying the floor only to changed shell cells.

Smoothing processes each active offset vertex sequentially, trying its component's fixed
target first (`alpha=1`), then `alpha=1/2,1/4,...` until all incident tetrahedra pass. It tries
at most `smoothing_max_backtracks` halvings (default 40, range 0--60); exhaustion leaves the
vertex unchanged. Singular components are eligible for safe collapse but skip this smoothing
until a separate singular optimization rule is implemented. Smoothing changes no connectivity,
so it preserves the existing link relations. Each tet determinant is affine along a single-
vertex move, making a segment between valid endpoints safe as well.

New or modified shell tetrahedra produced by an accepted operation require the **signed** volume
`det(p1-p0,p2-p0,p3-p0)/6` to be strictly greater than `min_tet_volume`
(default 0, finite and nonnegative). Zero requires strict positivity without an
absolute size cutoff. An explicitly positive floor has coordinate units cubed;
it is not a normalized shape-quality metric.
GMP rational arithmetic evaluates the comparison exactly on the stored double coordinates,
including the threshold. This is an operation acceptance condition, not a global mesh minimum:
existing positive cells at or below the floor may remain in the band or background and do not
abort the pipeline. An operation that would leave its changed shell cells below the floor is
skipped; other operations continue. Background cells only require strictly positive volume
throughout collapse, smoothing and unlock, regardless of their size. Smoothing may raise an
existing small positive shell cell above the floor.
Initial optimization and fixed-background cells are still rejected if their volume is
nonpositive or their coordinates are nonfinite.

Unlock identifies a tau22 tetrahedron by its two input vertices (source IDs `a`, `b`)
and two offset vertices with distinct correspondences exactly matching `a`, `b`.
Input vertices' own source IDs are used here, since their `corr_input_vid` is `-1`.
Two input and two offset vertices alone do not make a tau22: a normal tetrahedralization of
a prism can contain such cells with three distinct correspondence identities. The initial
band log reports both the broad 2-input/2-offset count and the stricter tau22 count.
For each tau22, first split `(input a, offset b)` at its midpoint `x`, then collapse
`x → offset a`. If that attempt fails, try the symmetric split `(input b, offset a)`
and collapse `x → offset b`. The collapse always keeps the original offset endpoint.

The entire split/collapse pair is atomic, using a temporary mesh until both operations
succeed. Every shell split child must exceed the volume floor; background split children
only need positive volume. The subsequent collapse passes
the same link, inversion and volume checks as ordinary collapse. Failure leaves the
original mesh and attributes unchanged. Successful unlock changes connectivity only:
all original vertices keep their positions, labels, correspondence, component IDs, normals
and targets, and no midpoint remains. Split children inherit their parent's cell tags.
Each pass visits its starting tau22 candidates once, trying both directions when needed;
newly created tau22 cells wait for the next iteration. Unsafe tau22 cells may remain.
Logs and `optimization_iterations[i].unlock` report starting candidates, attempted cells,
successful operations and remaining tau22 cells.

In rod or mixed runs, this shell unlock skips candidates containing a rod offset vertex.

The optimizer preserves vertex row indices and original IDs. Collapse candidates, unlock
candidates and smoothing vertices are enumerated from the offset vertices and their stars.
After each accepted collapse, only the two endpoint stars are synchronized, with deleted cell
rows marked inactive; component membership and reverse correspondence lists are updated too.
Cell arrays and WMTK connectivity are compacted together once at the end of the collapse pass,
before unlock and smoothing. The standalone `try_collapse_offset_edge` API compacts before
returning. Vertex rows are never renumbered. Existing face tuples/IDs are invalidated by
topology edits and rebuilds; face classification is
recomputed after optimization. Iteration counts are recorded in `optimization_iterations`.
`write_vtu.cpp` exports retained tetrahedra, their active vertices and all input vertices
(including input points with no incident retained cell). Interior input vertices have
`component_id = -1`: components belong to offset vertices, not to the input volume.
Output connectivity
uses compact row indices; `vid` and `corr_input_vid` preserve the original source IDs.
The output fields are `labels` (1 = input, 2 = offset, -1 = other), `vid`,
`corr_input_vid`, `tag_0` and `offset_tag` (1 = band, -1 = other).
Volume CellData also includes `tau22` (1 = tau22, -1 = other), evaluated on retained tetrahedra;
prisms and pyramids have -1.
The loader accepts both the construction file's 0 and the output's -1 for other elements.
Face classification is exported separately as `<output_stem>_offset_faces.vtu`, a triangle
mesh with `offset_face_tag` in CellData and source IDs/correspondence in PointData.
It also contains the binary CellData field `non_surjective`: 1 for faces with repeated
`corr_input_vid` values (face tags 2 or 3), and 0 for three distinct values (face tag 1).
Here the flag identifies offset triangles mapping to an input edge or vertex rather than
covering an input triangle; it does not measure coverage of the entire input surface.
In ParaView, open `<output_stem>_offset_faces.vtu` and color by `non_surjective`, or apply a
Threshold on that cell field with lower and upper bounds both set to 1 to isolate these faces.
For the example this is `mydata/resultmesh_offset_faces.vtu`; color by `offset_face_tag`
to inspect the three regions. The volume output retains its tetrahedral cell tags.
The volume output and offset-face VTU also export `component_id`, `singular_component`,
`optimal_normal` and `target_position` as point/node data. Mesh coordinates contain the optimized positions; the target
and normal fields retain their initially computed values.
`corr_input_vertex` resolves source IDs to mesh row indices, and
`input_to_offset_vertices[input_row]` contains all corresponding offset rows.
Several offset vertices may correspond to one input vertex. Positions and attributes
are owned by the returned input object alongside `TetMesh`. The component's optimizer keeps
them synchronized; direct external WMTK operations do not automatically update these arrays.

## Prism dominant conversion

Conversion starts from offset triangles on the **band boundary**. Three distinct
correspondences identify a candidate input triangle, which must actually exist in the band
(including an input sheet shared by the bands on its two sides). Its six corners must contain
exactly one of the six standard three-tet
prism triangulations in the current mesh. Source tetrahedra cannot belong to two output cells.
Unmatched or overlapping candidates remain tetrahedral.

Offset vertices carry a binary transition mark. On a repeated-correspondence boundary face,
only the two endpoints of each same-correspondence edge are marked; the other corner of an
`(a,a,b)` triangle is not a collapse seed. Only the protected endpoints described above mark their complete one-ring columns
as tet regions. A regular nonmanifold crossing is not automatically marked or locked.
An unmatched/fixed triangular interface without an accepted background pyramid marks its
offset edge endpoints at initialization.

Each offset triangle determines its column's output shape: zero marked corners produces a
prism; one produces an input-apex pyramid plus a tet; two or three produces a tet region.
The unique marked corner fixes the pyramid direction: for marked `a'` on input/offset
triangles `abc` / `a'b'c'`, the pyramid has base `bcc'b'`, apex `a`, and the remainder is
`aa'b'c'`. A conforming direct triangular interface between a shell pyramid and an unmatched
band tet is valid; no extra prism-derived tet buffer is required. The input triangular caps
and their adjacent input-volume tetrahedra stay unchanged.

When background is retained, each candidate lateral quad may instead receive a background
pyramid. Its two reference triangles must each have one band and one background owner.
The cavity is the connected background sector of the existing quad-diagonal edge star;
its link must be a simple path between the other two quad vertices and its boundary a
closed triangulated sphere. Input-volume cells and mixed background region tags are excluded.
Cavities are reserved deterministically and cannot overlap. Only reservations whose quad
survives the shell shape solve are applied.

With cavity boundary vertices fixed, a normalized four-variable linear program maximizes
the new apex's minimum signed distance to all cavity boundary planes and the four pyramid
corner planes (both base diagonals). The implementation enumerates rank-four active sets;
at most 64 constraints are admitted per cavity to bound work. A positive clearance is followed
by exact rational positivity/floor tests on every coned tet and all four pyramid corner
determinants, plus exact cavity volume conservation. The two cones at the quad base merge
into the background pyramid; all other boundary cones remain background tets. New points
have unique source IDs, no input correspondence, and inactive target/component attributes.
Existing points, cavity boundary triangles, input cells and non-cavity background cells stay
unchanged. A geometric failure, overlap or search limit leaves the original interface for
ordinary conforming prism/pyramid/tet degradation; it never emits an unmatched quad.
The search-limit reason is distinct from an empty positive kernel. There is no vertex-moving
nonlinear repair or enlargement of an infeasible cavity in this pass.

Prism admission checks the six-node wedge's **minimum signed Jacobian determinant over the
reference element**, together with the existing 21 sample points.
Using reference coordinates `r >= 0, s >= 0, r+s <= 1, 0 <= t <= 1`, the mapping is
`x(r,s,t) = (1-t)*((1-r-s)*p0+r*p1+s*p2) + t*((1-r-s)*p3+r*p4+s*p5)`.
At each of `t = 0, 0.5, 1`, the triangle's three corners, three edge midpoints and centroid
are sampled. Every sampled determinant must be finite and strictly positive; no volume floor
is imposed on the Jacobian. In addition, `det(J)` is affine in `(r,s)` on a fixed-height
triangle and quadratic in `t`, so its global minimum occurs on one of the three
input-to-offset column edges. Each edge is checked at both endpoints and any interior
quadratic minimum. This catches folds between the fixed samples; coefficient calculations
and stationary-point evaluations use floating-point arithmetic. The node ordering and interpolation follow the
[VTK six-node wedge](https://github.com/Kitware/VTK/blob/master/Common/DataModel/vtkWedge.cxx).
A prism is no longer rejected just because an unused tetrahedral split is invalid.

The actual reference tetrahedra must still all have positive signed volume. When reconstruction
changes a split, each newly introduced tet must exceed `min_tet_volume`; original unchanged
tets only need positive volume. Both candidate pyramid decompositions still require all tets
above `min_tet_volume`, using the same exact rational predicate as optimization. Templates
are oriented on reference cells; negative signs are never repaired with absolute values.
A failed prism Jacobian check marks one previously unmarked offset corner on the column
edge with the lowest Jacobian. A failed pyramid check marks the offset corner associated
with its worst base-corner Jacobian; all four normalized pyramid corner determinants are
checked by requiring both tetrahedral decompositions to be positive. Geometry failures,
volume-floor failures and a missing positive pyramid/remainder split have distinct reasons.
Marks are monotone and affected shapes are reconstructed until the prism and pyramid
checks pass. Existing small positive band tets may remain or be grouped into a valid prism
without turning the operation floor into a program failure.

Prisms and matched tet regions can select any positive three-tet decomposition to satisfy
pyramid side orientations. Tet regions participate in the same solve rather than retaining
an incompatible old diagonal. Each shared quadrilateral carries one consistent reference
diagonal, including quad/quad interfaces. Interfaces to fixed/unmatched cells retain their
triangulations. An exterior quad can change diagonal only when exact predicates certify
that it is planar and strictly convex. Validation checks its two-triangle coverage and
oriented four-edge boundary, so this changes the triangulation without changing the domain
geometry; nonplanar exterior patches remain fixed.

Constraint propagation followed by deterministic search selects a positive joint assignment,
preferentially retaining original splits. If these fixed interfaces admit no positive joint
assignment, one additional offset corner of the affected one-mark transition is marked and
reported as `no_compatible_positive_transition`, separately from a Jacobian failure. This
is a remaining conservative fallback for fixed/nonplanar interfaces, not a proof of an
invalid pyramid Jacobian. Search uses at most 10,000 states per attempt and records a search
limit separately. No failed solve freezes a whole column or automatically marks all three
corners. Every unsuccessful iteration adds a new mark, so the marking loop terminates.
Unmatched tet cores themselves are not remeshed in this pass.

The final reference tetrahedral mesh is built privately and committed only after validation.
Existing vertex coordinates, IDs, correspondence, normals and targets, input cells and
non-cavity background cells remain unchanged. The output point field `transition_mark` is
0/1 on offset vertices and -1 on other vertices. The hybrid report includes
`marker_iterations`, per-corner `marker_updates` with reasons, `marked_offset_source_vids`,
`flexible_planar_exterior_quads`, and `interface_reconstruction_updates`.

The hybrid JSON report records the Jacobian sample positions, minimum sampled determinant
among output prisms, `invalid_prism_jacobian` rejections, and the histogram
`jacobian_valid_candidate_admissible_split_counts`. Validation reports sampled and global prism Jacobians,
positive reference tets, new-tet volume floors and pyramid decompositions separately.

Validation checks positive reference tets, exact coverage of the final reference mesh,
triangle/quad interface agreement, opposite face orientations, input-side shell pyramid apices
and background kernel-point pyramid apices.
The new reference mesh must have exactly the same oriented exterior triangles as the original
volume mesh. A changed diagonal on a warped internal quad is always changed on both sides;
this may redistribute volume between adjacent candidate prisms, while preserving the boundary
of their union. No coplanarity assumption is used for shared faces.

Hybrid VTU adds these CellData fields:

| Field | Meaning |
| --- | --- |
| `cell_type` | 10 = tetrahedron, 13 = prism, 14 = pyramid |
| `prism_candidate` | Candidate index, or -1 for cells outside a matched candidate |
| `source_tet_count` | 1, 2 or 3 final reference tetrahedra represented by the cell |
| `source_tet_ids` | Up to three row IDs in the final reconstructed reference tet mesh, padded with -1 |
| `tet_decomposition` | Up to three oriented tets, each four **local corner indices** in this cell; 12 entries padded with -1 |
| `retriangulated` | 1 if the cell belongs to a prism region whose reference split changed, otherwise 0 |
| `background_transition` | 1 for a reconstructed background pyramid or one of its supporting cavity tets |

The decomposition field preserves the precise prism/pyramid subdivision and the shared-face
diagonals for downstream tetrahedralization. `<output_stem>_hybrid.json` records cell counts,
validation results, rejected candidates and transition/tet regions. Its `retriangulated_regions`
records the original and new tets using source vertex IDs, along with the affected reference row
IDs. After a split changes, `source_tet_ids` refers to these final reference rows, not a claim
that the new cell is a union of those pre-reconstruction tets. In ParaView, color the
volume by `cell_type`; select `offset_tag = 1` to inspect only the reconstructed band.
`shell_pyramids` and `background_pyramids` split the total `pyramids` count in the report.
`background_pyramid_reconstruction` records accepted/applied cavity counts, rejection reasons,
new point rows/IDs, original and replacement reference rows, clearance and exact checks.
Unchanged reference row IDs are retained; removed cavity rows are reused before appending
additional reference tets. Input/shell-only exports omit the new background points and cells.
MSH exports the same attributes, except that the 12-component `tet_decomposition` is split
into scalar fields `tet_decomposition_0` through `tet_decomposition_11`: Gmsh view data
supports 1, 3 or 9 components. The local corner indices remain zero-based and padded with -1.
The `cell_type` attribute keeps its VTK values (10/13/14); the actual MSH element types are
4/6/7. Elements are grouped by region and type, with their attributes reordered together.

### Final rod tet quality repair

With `rod_mode` and retained background, `quality_improvement_options.rod_tet_remeshing`
processes every rod tet region and its adjacent BG tets, including components without bad
cells. It also runs when shell `quality_improvement` is false. Completed shell cells,
existing prisms/pyramids, input centerline features and the outer patch boundary stay fixed.
The rod/BG tet interface may move, split, collapse and swap while retaining material labels,
region connectivity and interface topology.

The default geometry policy uses distance to the embedded centerline (the union of its
capsules). It does not project onto the old offset surface, hold to an old-surface envelope,
or require reverse coverage of the old triangulation. Smoothing minimizes tet AMIPS plus a
squared relative-radius penalty. Checkpoints compare mean AMIPS plus `radius_weight`
(default 100) times mean squared relative-radius error on movable interface vertices.
A broad radial bound prevents runaway positions; the configured radius is a soft fitting
target, not a guaranteed tolerance. The report records the bound, radius RMS/max errors,
AMIPS, selected checkpoint and whether the material topology was retained.

`face_fitting=true` (default false) additionally fits the remeshable triangular
rod/BG interface, including joints. It samples each face's three edge midpoints
and centroid and measures `distance_to_nearest_centerline / rod_radius - 1`.
An area-weighted squared face residual, normalized by the fixed entry reference
area and weighted by `radius_weight`, enters both relocation and checkpoint
selection. Its gradient includes the sample interpolation and triangle area.
The initial broad radius bound and later face checks use the same vertices,
midpoints and centroid; it is not enlarged by later operations.

Faces exceeding `face_distance_tolerance_ratio` (default 0.1, relative to radius)
trigger refinement even when their tets already meet the AMIPS threshold.
Their local target length is reduced by `sqrt(tolerance / error)`, clamped to
between one eighth and one times the usual target, and their eligible interface
edges take priority in the sizing split queue. The neighboring BG sizing follows
the same grading and fixed-interface policies. Existing native cells, centerline
features and patch cuts retain their protections. The face tolerance guides
refinement rather than imposing a hard acceptance limit; the report separately
records face RMS/max residuals, faces over tolerance and whether this target was
met. This sampled fit is not a full-face Hausdorff bound. For example:

```json
"quality_improvement_options": {
  "rod_tet_remeshing": {
    "face_fitting": true,
    "face_distance_tolerance_ratio": 0.1
  }
}
```

The isotropic sizing field starts at `target_length_ratio * rod_radius` (default 0.25).
In radius mode this applies to every rod tet and `background_rings` shared-vertex rings
of BG tets (default 2), including healthy cells. Two additional BG rings form a transition
buffer before the fixed cut boundary. Mutable sizing-core vertices retain this target or
a finer adaptive size; coarse exterior sizing cannot overwrite it. Immutable input/native
and cut-boundary edges keep their sizing floors, so those interfaces can limit refinement.
Fine sizes grade outward through the buffer. Bad cells trigger further local refinement.
Bounded single-generation split batches share `split_budget`; subsequent collapse, swap
and AMIPS plus radius smoothing repair the result. Finite pass/time budgets do not
guarantee quality, sizing or radius convergence. Rejected candidates cannot replace an
earlier valid state.

Bad rod neighborhoods receive an additional local relaxation: free BG interior vertices
are smoothed first, followed by the shared interface and rod interiors. All incident rod
and BG tets participate in each move's energy and positivity checks, including BG cells
already below the quality threshold. In each radius-mode remeshing batch, bad rod and
neighboring BG cells get their longest eligible edges split in descending AMIPS order,
using up to half the batch budget. The remaining budget first serves sizing-core edges
in descending edge-length/target-length ratio, then the global edge-length queue. This
lets healthy neighboring BG refine as well as the bad cells. All phases share the same
batch/total split limits and leave input features, native interfaces and the outer patch
boundary fixed. The report separates BG interior moves, interface moves, priority and
sizing-driven splits involving BG cofaces, and sizing-core coverage/target lengths.

`topology_enabled=false` inside `rod_tet_remeshing` runs only coordinate optimization.
`preserve_offset_surface=true` explicitly selects the previous reference-surface policy
for comparison; only that policy uses `surface_tolerance_ratio`, projected relocation,
selection by bad components, and bidirectional old-surface envelope checks. The default
radius policy requires the embedded centerline; a direct caller without it must supply one
or explicitly request the legacy policy.

### Final thickness and prism smoothing

`thickness_smoothing_iterations` enables a geometry pass **after** hybrid construction,
flat terminal sections and optional transition smoothing. The default
is `0`; use e.g. `60` to enable it (allowed range `0..200`). It requires `prism_dominant`.

The physical targets reuse the construction parameters: shell distance along the component's
unit optimal normal is `thicknessratio * input_average_edge_length`; a rod frame uses
`rod_radius` (or the existing automatically derived radius) and its material-frame plane.
Unassigned rod surface vertices use distance to their incident source centerline segment.
Shell tangential coordinates and rod section angles remain available for shape improvement,
with a weak tether to the existing material slots. Already attained shell thickness and rod
radius/plane constraints are preserved, rather than traded for shape quality.

The shape objective is squared **native prism AMIPS**, normalized to `3` for an equilateral
unit prism. Its maximum is evaluated on the three triangle-corner paths, including roots of
the cubic stationarity equation in height. No tetrahedral surrogate is used. The maximum
over prisms cannot exceed its value on entry. This is a constrained local optimizer; it may
stop with thickness residuals or uneven prism quality when no further feasible step is found.

The pass solves for offset displacements together. Linearized cell inequalities are projected
in a block Hessian metric; nonlinear volume/Jacobian corrections then release neighboring
free offsets that would block a pointwise target move. Every accepted step rechecks exact
reference-tet positivity, both pyramid decompositions, and the global native prism Jacobian.
Tets and pyramids have **no shape-quality objective**. A positive `min_tet_volume` is respected
by changed band tets and pyramid decompositions; an existing below-floor source cell is held
unchanged. No relative tet-quality or relative-volume floor is introduced.

Input vertices, protected offsets, non-offset background points, connectivity, source IDs and
correspondence stay fixed. Protected positions are those on entry to this pass. The hybrid
report's `thickness_smoothing` records physical errors and prism quality before/after, accepted
step history, the stop reason and validation. Tet quality may worsen while remaining valid;
improving it is a separate task. Existing pre-construction frame-fit diagnostics describe the
earlier stage; use this final-stage report for the exported geometry's thickness errors.

Supported **input** VTU: a single UnstructuredGrid piece with four-node tetrahedra, ASCII or
uncompressed inline base64 arrays, UInt32/UInt64 binary headers and either byte order.
A missing byte_order defaults to LittleEndian for the existing paraviewo exports.
Compressed, appended, multi-piece and mixed-cell input files are rejected explicitly. The
hybrid result is intended for visualization/downstream use and cannot be loaded as a new
tetrahedral optimization input without first applying its stored decomposition.
Missing fields, invalid indices and invalid correspondence also cause an error.

Tests:

```sh
cmake --build build --target wmtk_test_prismatic_mesh -j 4
ctest --test-dir build -R '^wmtk_test_prismatic_mesh$' --output-on-failure
```
