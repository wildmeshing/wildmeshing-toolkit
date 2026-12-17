#pragma once

#include <wmtk/MeshData.hpp>

#include <wmtk/TetMesh.h>
#include <filesystem>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace wmtk::components::prismatic_mesh {

struct RodMeshState;
struct JunctionProtection;
struct ImprovedHybridMesh;

struct OffsetComponent
{
    size_t input_vertex; // mesh row of the corresponding input vertex
    std::vector<size_t> vertices;
    Vector3d optimal_normal = Vector3d::Zero(); // unit direction, zero for singular components
    Vector3d target_position = Vector3d::Zero(); // valid only when !singular
    bool singular = true;
    std::string singular_reason;
};

struct JacobianSmoothingOptions
{
    int iterations = 0; // opt-in postprocess, after tet optimization and before hybrid conversion
    double target = 0.01; // det(J) / (twice input area * initial mean column length)
    double position_weight = 1e-3;
    double max_step_ratio = 0.25; // Euclidean bound relative to target/initial column thickness
    double max_displacement_ratio = 0.5; // total displacement from the post-tet-optimization mesh
};

struct BackgroundRemeshingOptions
{
    bool enabled = false;
    int passes = 2;
    double quality_threshold = 0.1; // mean ratio: 1 regular, 0 degenerate
    int max_operations = 500; // accepted swaps/moves per optimization iteration
    int max_attempts = 20000; // bounds work even when no operation is admissible
};

struct OptimizationOptions
{
    int iterations = 5;
    // Floor for new/modified shell tets and background pyramid reconstruction cones.
    // Background optimization and unchanged background tets only require positive volume.
    double min_tet_volume = 0; // strictly positive signed volume; optional absolute floor
    int smoothing_max_backtracks = 40; // try alpha=1, then halve at most this many times
    double relative_tet_volume_floor = 0; // optional per-move floor relative to each star tet
    bool keep_background_mesh = false; // include exterior tets in optimization validity checks
    bool throw_open_boundary_elements = true; // reclassify open-rim band cells as background
    JacobianSmoothingOptions jacobian_smoothing;
    BackgroundRemeshingOptions background_remeshing;
};

struct Tau22Element
{
    std::array<size_t, 2> input_vertices;
    // offset_vertices[i] corresponds to input_vertices[i]. All entries are mesh row IDs.
    std::array<size_t, 2> offset_vertices;
};

struct UnlockStatistics
{
    size_t candidates = 0;
    size_t attempted = 0;
    size_t unlocked = 0;
    size_t remaining = 0;
};

struct OpenBoundaryStatistics
{
    size_t open_boundary_edges = 0;
    size_t candidate_tets = 0;
    size_t unmarked_tets = 0;
    size_t junction_vertices = 0;
    size_t protected_candidate_tets = 0;
};

struct OptimizationIteration
{
    size_t collapse_attempts = 0;
    size_t collapses = 0;
    size_t smoothed_vertices = 0;
    size_t smoothing_failures = 0;
    size_t singular_skipped = 0;
    UnlockStatistics unlock;
};

// Row indices address the loaded mesh. Source IDs are preserved separately and need not
// equal row indices. The optimizer preserves vertex rows and synchronizes cell arrays
// after accepted collapses. Deleted cell rows are -1 inside a collapse pass and compacted
// before returning; direct external WMTK edits require equivalent synchronization.
struct PrismaticMeshInput
{
    std::unique_ptr<TetMesh> mesh;
    MatrixXd vertices;
    MatrixXi tetrahedra;
    std::vector<int> vertex_tags; // -1: other, 1: input, 2: offset
    std::vector<int64_t> source_vertex_ids;
    std::vector<int64_t> corr_input_vid; // source input ID, or -1
    std::vector<int64_t> corr_input_vertex; // resolved mesh row, or -1
    std::vector<size_t> input_vertices;
    std::vector<size_t> offset_vertices;
    // Original maximal simplices can share vertices with an earlier offset layer.
    std::vector<std::array<size_t, 2>> source_edges;
    std::vector<std::array<size_t, 3>> source_faces;
    std::set<size_t> layered_junction_vertices;
    nlohmann::json layered_correspondence_report;
    std::vector<std::vector<size_t>> input_to_offset_vertices; // indexed by mesh row
    std::vector<int> input_cells; // tag_0
    std::vector<int> offset_tet_tags; // 1: offset band, -1: other; derived from VTU offset_tag
    // Without background remeshing, far background cells live outside mesh. A marked vertex
    // has a static incident cell even if its entire active one-ring disappears in a collapse.
    std::vector<bool> fixed_background_vertices;
    // Indexed by face.fid(*mesh). -1: non-offset; 1: three distinct correspondence IDs;
    // 2: exactly two equal; 3: all equal. Recompute after topology/correspondence changes.
    std::vector<int> offset_face_tags;
    std::vector<OffsetComponent> offset_components;
    std::vector<std::vector<size_t>> input_to_components; // indexed by input vertex row
    std::vector<int64_t> vertex_component_ids; // -1 outside active offset components
    std::vector<int> singular_vertex_tags; // 1: singular, 0: valid, -1: not active offset
    MatrixXd optimal_normals; // per-vertex unit directions; zero where no valid direction exists
    MatrixXd target_positions; // singular/non-offset entries retain current positions
    double input_average_edge_length = 0; // unique edges of the input surface in the band
    double target_thickness = 0;
    double target_thickness_override = 0; // positive: fixed absolute shell normal distance
    double relative_tet_volume_floor = 0;
    std::vector<OptimizationIteration> optimization_iterations;
    nlohmann::json jacobian_smoothing_report;
    nlohmann::json background_remeshing_report;
    nlohmann::json open_boundary_report;
    // Optional rod preparation/targets in the shared mixed-dimensional optimizer.
    std::shared_ptr<RodMeshState> rod_state;
    // Connection-point one-rings; independent of ordinary nonmanifold crossings.
    std::shared_ptr<JunctionProtection> junction_protection;
};

enum class HybridCellType : int { Tetrahedron = 10, Prism = 13, Pyramid = 14 };

struct HybridCell
{
    HybridCellType type = HybridCellType::Tetrahedron;
    std::vector<size_t> vertices; // VTK corner ordering; rows in PrismaticMeshInput::vertices
    std::vector<size_t> source_tets; // exact partition of the final reference tetrahedral mesh
    int64_t prism_candidate = -1;
    bool background_transition = false; // reconstructed background pyramid or its supporting tet
};

struct PrismDominantMesh
{
    std::vector<HybridCell> cells;
    std::vector<size_t> source_tet_to_cell;
    nlohmann::json report;
};

// Matched, nonoverlapping six-corner band columns, including geometrically invalid prisms.
std::vector<HybridCell> prism_candidates_for_smoothing(const PrismaticMeshInput& input);
void smooth_prism_jacobians(
    PrismaticMeshInput& input,
    double min_tet_volume,
    const JacobianSmoothingOptions& options);

// Reconstruct the band, with input-apex pyramids and compatible prism triangulations.
// Updates band tetrahedra to compatible reference splits and replaces feasible disjoint
// background edge-star cavities by a new kernel point, pyramid and supporting tets.
// Existing vertex rows/positions and input volume stay fixed; failed/overlapping cavities
// retain a conforming tetrahedral interface. Reports record both kinds of reconstruction.
// Prisms require positive Jacobians at 21 samples and all side-edge quadratic minima;
// unused bad tet splits do not reject the prism. The interface solve admits positive splits,
// requiring newly introduced tets to exceed the operation floor. Existing tets need only positive
// volume. Pyramids still require both base-diagonal decompositions to exceed the volume floor.
// Extra marks are offset vertex rows. They participate in the same transition
// shape/interface solve as the automatically discovered marks; labels stay intact.
PrismDominantMesh build_prism_dominant_mesh(
    PrismaticMeshInput& input,
    double min_tet_volume,
    const std::set<size_t>& extra_transition_marks = {});
// Throws on invalid geometry, incomplete/overlapping source ownership or nonconforming faces.
void validate_prism_dominant_mesh(
    const PrismaticMeshInput& input,
    const PrismDominantMesh& hybrid,
    double min_tet_volume);
PrismDominantMesh build_shell_prism_mesh(PrismaticMeshInput& input, double min_tet_volume);
PrismDominantMesh build_rod_prism_mesh(PrismaticMeshInput& input, double min_tet_volume);
// Transactionally recover a compatible positive tet reference after shell remeshing.
PrismDominantMesh adopt_improved_shell_mesh(
    PrismaticMeshInput& input,
    const ImprovedHybridMesh& mesh);

// Tetrahedral VTU (ASCII/uncompressed inline binary) or Gmsh 4.1 MSH (ASCII/binary).
PrismaticMeshInput load_prismatic_mesh(const std::filesystem::path& path);
// Export tetrahedra or validated hybrid cells as VTU or Gmsh 4.1 ASCII (.msh),
// plus all input vertices and a companion offset-face VTU.
// Hybrid output includes oriented reference decompositions and a companion _hybrid.json report.
// include_background=false exports the union of input volume and offset band only,
// retaining reference tet IDs in the full reconstructed mesh.
void write_prismatic_mesh(
    const PrismaticMeshInput& input,
    const std::filesystem::path& path,
    const PrismDominantMesh* hybrid = nullptr,
    bool include_background = true,
    MeshMap* output = nullptr,
    nlohmann::json* hybrid_report = nullptr);
// Keep band tetrahedra in their original order and filter cell attributes with them.
// Vertex arrays/IDs stay unchanged; unused vertices are inactive in the rebuilt TetMesh.
void keep_offset_band(PrismaticMeshInput& input);
// Explicitly remove exterior cells before preprocessing/optimization while keeping
// all input volume and offset-band cells. The removed background is not reattached.
void discard_background_mesh(PrismaticMeshInput& input);
// Preprocess the full construction mesh before extracting the band or computing targets.
// Candidates are band tets incident to either endpoint of an open input edge. Only clears
// offset_tet_tags to -1; connectivity, coordinates, input volume and vertex labels stay intact.
// Input edges with >=3 incident shell faces protect both endpoints' complete tet stars.
OpenBoundaryStatistics handle_open_boundaries(PrismaticMeshInput& input);
void label_offset_faces(PrismaticMeshInput& input);
// Computes targets only; does not move vertices. Call on the band mesh.
void evaluate_target_positions(PrismaticMeshInput& input, double thicknessratio);
// Minimum-norm least-squares solution in the normals' span, using dense LU, then normalized.
// Returns false if no usable LS direction satisfies n.dot(direction) > 1e-8 for every normal.
bool solve_target_direction(const std::vector<Vector3d>& normals, Vector3d& direction);
// Exact signed-volume comparison on the stored double coordinates; zero/negative volumes fail.
bool tet_volume_above_threshold(
    const MatrixXd& vertices,
    const std::array<size_t, 4>& tet,
    double threshold);
// Keep the survivor's position/IDs. No state changes on rejection.
bool try_collapse_offset_edge(
    PrismaticMeshInput& input,
    size_t removed,
    size_t survivor,
    double min_tet_volume);
// Return accepted alpha along current->fixed target; zero means no move.
double smooth_offset_vertex(
    PrismaticMeshInput& input,
    size_t vertex,
    double min_tet_volume,
    int max_backtracks,
    double relative_volume_floor = 0);
void optimize_prismatic_mesh(PrismaticMeshInput& input, const OptimizationOptions& options);
std::optional<Tau22Element> classify_tau22(const PrismaticMeshInput& input, size_t tet_id);
// side=0: split(input a,offset b), then collapse(x->offset a); side=1: symmetric.
// Atomic: rejection leaves the entire input unchanged. No original vertex is moved.
bool try_unlock_tau22(PrismaticMeshInput& input, size_t tet_id, int side, double min_tet_volume);
// One pass over the starting tau22 candidates; newly created tau22s wait for the next round.
UnlockStatistics unlock_tau22(PrismaticMeshInput& input, double min_tet_volume);
// Compute targets on the band, optionally include offset-incident background in optimization,
// then reattach fixed background/input volume for output. Background remeshing, when enabled,
// retains all background stars and can move their interior vertices and swap interior faces/edges.
void prism_main(
    PrismaticMeshInput& input,
    double thicknessratio = 0.1,
    const OptimizationOptions& optimization = {});
void prismatic_mesh(nlohmann::json json_params);
ComponentResult prismatic_mesh(nlohmann::json json_params, const MeshMap& meshes);
PrismaticMeshInput load_prismatic_data(const MeshData& data);

} // namespace wmtk::components::prismatic_mesh
