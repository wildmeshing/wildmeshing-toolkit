#pragma once

#include <wmtk/MeshData.hpp>

#include <nlohmann/json.hpp>

namespace wmtk::components::topological_growth {

void topological_growth(nlohmann::json json_params);
ComponentResult topological_growth(nlohmann::json json_params, const MeshMap& meshes);

} // namespace wmtk::components::topological_growth
