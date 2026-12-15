#pragma once

#include "VolumeMap.hpp"

#include <wmtk/MeshData.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/VolumeHistory.hpp>

#include <nlohmann/json.hpp>

#include <filesystem>

namespace wmtk::components::tracking {

/**
 * @brief The tracking app's `volume`: builds the map of `volume`, recorded with `h`, and checks it
 * on `samples` points sampled near the tracked surface of `tet_mesh`, the mesh the volume history
 * starts from -- how far they move, the map's conformal distortion and Jacobian there, whether
 * they end in their region of `output_tet_mesh` (if given), the mesh it ends at, and how close
 * the inverse brings them back. Without tet_mesh, every operation's map is built. Returns what it
 * found, as it logs it: the report of both routes.
 */
nlohmann::json volume_info(
    const history::SurfaceHistory& h,
    history::VolumeHistory volume,
    const MeshData* tet_mesh,
    const MeshData* output_tet_mesh,
    size_t samples,
    const VolumeMapOptions& options = {});
/// The map options of the tracking app's json: collapse_atlas.
VolumeMapOptions volume_map_options(const nlohmann::json& json_params);
/// A surface mesh in a volume, exactly: `v x y z [x y z]...` per vertex (its doubles, then its
/// further terms, VolumePoint::tail), `f a b c sheet [region]` per triangle (vertices from 0,
/// region -1 or none: any). Comments after '#'.
VolumeSurfaceMesh read_volume_surface(const std::string& path);
/// Writes it so (every term, 17 digits); a path ending in .obj: an OBJ of the doubles, a group
/// per sheet.
void write_volume_surface(const VolumeSurfaceMesh& s, const std::string& path);
/// The tracking app's `map_volume_surfaces` (file route only): maps the surfaces of the file
/// `points` (read_volume_surface) to the output or back, writes them to `output_points`, and
/// the stats to `output_points`.json.
void map_volume_surfaces(
    const history::SurfaceHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root);
/// The tracking app's `map_volume` (file route only): maps the points of the file `points`.
void map_volume_points(
    const history::SurfaceHistory& h,
    const nlohmann::json& json_params,
    const std::filesystem::path& root);

} // namespace wmtk::components::tracking
