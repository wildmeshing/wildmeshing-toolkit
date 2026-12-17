#pragma once

#include "prismatic_mesh.hpp"

namespace wmtk::components::prismatic_mesh {

namespace quality {
struct BoundaryFeatures;
}

struct RodTetRemeshingOptions
{
    bool enabled = true;
    bool topology_enabled = true;
    bool preserve_offset_surface = false;
    double radius_weight = 100;
    bool face_fitting = false;
    double face_distance_tolerance_ratio = 0.1;
    double bad_quality_threshold = 100;
    double target_length_ratio = 0.25;
    int background_rings = 2;
    int passes = 4;
    int smoothing_sweeps = 1;
    size_t split_budget = 6000;
    size_t split_batch_size = 256;
    double surface_tolerance_ratio = 0.01;
    double time_limit = 60;

    static RodTetRemeshingOptions from_json(const nlohmann::json& options);
    nlohmann::json json() const;
    void validate() const;
};

struct QualityImprovementOptions
{
    int cycles = 4;
    int mixed_smoothing_sweeps = 120;
    int volume_passes = 2;
    size_t column_collapse_attempts = 100;
    size_t surface_split_budget = 1200;
    size_t surface_flip_attempts = 1200;
    size_t volume_split_budget = 12000;
    double time_limit = 900;
    double initial_sizing_factor = 0.25;
    double quality_target = 20;
    double smoothing_target = 18;
    double thickness_weight = 100;
    double thickness_smoothing_weight = 10;
    double thickness_tolerance = 0.05;
    double thickness_feature_angle = 30;
    bool topology_enabled = true;
    bool preserve_open_boundary = false;
    RodTetRemeshingOptions rod_tet_remeshing;

    static QualityImprovementOptions from_json(const nlohmann::json& options);
    nlohmann::json json() const;
    void validate() const;
};

struct ImprovedHybridCell
{
    HybridCellType type;
    std::vector<size_t> vertices; // VTK ordering; the native prism reference reverses each cap
    int region = 3; // 1: input volume, 2: shell, 3: background
    double amips = 0; // raw AMIPS; ideal = 3; native order-4 prism/pyramid integral
};

// Retopology has its own vertex/cell row space. The original hybrid's reference
// tetrahedra describe the construction, not this result, and are left untouched.
struct ImprovedHybridMesh
{
    std::shared_ptr<const quality::BoundaryFeatures> boundary_features;
    std::vector<int> open_boundary_side; // 0 none, 1 input curve, 2/3 translated skin curves
    std::vector<double> open_boundary_error;
    MatrixXd open_boundary_target;
    MatrixXd vertices;
    std::vector<ImprovedHybridCell> cells;
    std::vector<int64_t> source_vertex_ids;
    std::vector<int64_t> correspondence; // rows in vertices; negative means geometric/free
    std::vector<int64_t> original_vertex_rows; // -1 for inserted vertices
    std::vector<int> vertex_tags;
    MatrixXd reference_base;
    MatrixXd reference_normals;
    std::vector<double> target_heights; // zero where no active reference-height constraint exists
    std::vector<double> target_edge_lengths;
    std::vector<int> construction_regions, rod_regions, joint_one_ring;
    nlohmann::json report;
};

// Does not mutate the construction/reference mesh. Preserves material interfaces,
// retained input geometry, positive actual cells, and the exterior domain. The
// returned checkpoint minimizes the global maximum native AMIPS over valid stages.
ImprovedHybridMesh improve_prismatic_mesh_quality(
    const PrismaticMeshInput& input,
    const PrismDominantMesh& hybrid,
    const QualityImprovementOptions& options = {});

ImprovedHybridMesh finalize_staged_mixed_mesh(
    const PrismaticMeshInput& input,
    const PrismDominantMesh& hybrid,
    const ImprovedHybridMesh* shell_stage = nullptr,
    bool improve_background = false,
    const QualityImprovementOptions& quality_options = {});

void write_improved_prismatic_mesh(
    const ImprovedHybridMesh& mesh,
    const std::filesystem::path& path,
    bool include_background = true,
    MeshMap* output = nullptr,
    nlohmann::json* report = nullptr);

} // namespace wmtk::components::prismatic_mesh
