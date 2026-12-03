#pragma once

#include <set>
#include "../quality_improvement.hpp"

namespace wmtk::components::prismatic_mesh::quality {

// Transactional post-build optimization. Completed shell and native cells, input
// edges and the local cut boundary stay fixed. Rod/BG tet interfaces are remeshed
// together, retaining their labels and topology. A rejected proposal leaves mesh intact.
nlohmann::json remesh_rod_tet_regions(
    ImprovedHybridMesh& mesh,
    double radius,
    const RodTetRemeshingOptions& options,
    const std::set<size_t>& joint_vertices = {},
    const std::vector<std::array<Vector3d, 2>>& centerline = {});

} // namespace wmtk::components::prismatic_mesh::quality
