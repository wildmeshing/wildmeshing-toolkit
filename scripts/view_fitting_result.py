#!/usr/bin/env python3
"""View a PolyFEM C0/C1 fit and closest points to the dense input in Polyscope.

Requires numpy, vtk and polyscope. For a PolyFEM VTU, the point-data
'solution' vector is applied as displacement when present.
"""
import argparse
import os
from pathlib import Path

import numpy as np
import polyscope as ps
import polyscope.imgui as psim
import vtk
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy


def read_mesh(path):
    readers = {
        ".vtu": vtk.vtkXMLUnstructuredGridReader,
        ".vtp": vtk.vtkXMLPolyDataReader,
        ".obj": vtk.vtkOBJReader,
        ".ply": vtk.vtkPLYReader,
        ".stl": vtk.vtkSTLReader,
    }
    reader_type = readers.get(path.suffix.lower())
    if reader_type is None:
        raise ValueError(f"Unsupported mesh format: {path.suffix}")
    reader = reader_type()
    reader.SetFileName(str(path))
    reader.Update()
    mesh = reader.GetOutput()
    if not mesh.GetNumberOfPoints() or not mesh.GetNumberOfCells():
        raise ValueError(f"Could not read a nonempty mesh from {path}")
    return mesh


def fitted_surface(mesh, subdivisions, winding_file, cutoff, already_deformed):
    is_volume = mesh.IsA("vtkUnstructuredGrid")
    if is_volume:
        ids = numpy_to_vtk(np.arange(mesh.GetNumberOfCells(), dtype=np.int64), deep=True)
        ids.SetName("Original VTU cell ID")
        mesh.GetCellData().AddArray(ids)
        winding = mesh.GetCellData().GetArray("winding_number_input")
        if winding_file:
            values = np.loadtxt(winding_file, ndmin=1)
            if values.shape != (mesh.GetNumberOfCells(),) or not np.isfinite(values).all():
                raise ValueError("Expected one finite winding value per result cell.")
            winding = numpy_to_vtk(values, deep=True)
            winding.SetName("winding_number_input")
            mesh.GetCellData().AddArray(winding)
        # PolyFEM's high-order export can duplicate nodes per element.
        cleaner = vtk.vtkStaticCleanUnstructuredGrid()
        cleaner.SetInputData(mesh)
        cleaner.SetTolerance(1e-10)
        cleaner.Update()
        mesh = cleaner.GetOutput()

    if not already_deformed and mesh.GetPointData().HasArray("solution"):
        warp = vtk.vtkWarpVector()
        warp.SetInputData(mesh)
        warp.SetInputArrayToProcess(0, 0, 0, vtk.vtkDataObject.FIELD_ASSOCIATION_POINTS,
                                    "solution")
        warp.SetScaleFactor(1.0)
        warp.Update()
        mesh = warp.GetOutput()

    full_mesh = mesh
    if is_volume and winding is not None:
        threshold = vtk.vtkThreshold()
        threshold.SetInputData(mesh)
        threshold.SetInputArrayToProcess(0, 0, 0, vtk.vtkDataObject.FIELD_ASSOCIATION_CELLS,
                                        "winding_number_input")
        threshold.SetUpperThreshold(np.nextafter(cutoff, np.inf))
        threshold.SetThresholdFunction(vtk.vtkThreshold.THRESHOLD_UPPER)
        threshold.Update()
        mesh = threshold.GetOutput()

    surface = vtk.vtkDataSetSurfaceFilter()
    surface.SetNonlinearSubdivisionLevel(subdivisions)
    surface.SetInputData(mesh)
    triangulate = vtk.vtkTriangleFilter()
    triangulate.SetInputConnection(surface.GetOutputPort())
    triangulate.PassLinesOff()
    triangulate.PassVertsOff()
    triangulate.Update()
    result = triangulate.GetOutput()
    if not result.GetNumberOfPolys():
        raise ValueError("Surface extraction left no triangles. Check the winding threshold.")
    return result, mesh, full_mesh


def cubic_edges(mesh, intervals):
    """Sample the original edges of boundary tetrahedron faces."""
    faces = {}
    for ci in range(mesh.GetNumberOfCells()):
        cell = mesh.GetCell(ci)
        if cell.GetCellDimension() != 3:
            continue
        for fi in range(cell.GetNumberOfFaces()):
            face = cell.GetFace(fi)
            key = tuple(sorted(face.GetPointId(i) for i in range(face.GetNumberOfPoints())))
            faces[key] = None if key in faces else (ci, fi)
    seen = set()
    points, segments = [], []
    for entry in faces.values():
        if entry is None:
            continue
        ci, fi = entry
        face = mesh.GetCell(ci).GetFace(fi)
        for ei in range(face.GetNumberOfEdges()):
            edge = face.GetEdge(ei)
            count = edge.GetNumberOfPoints()
            if count < 4:
                continue
            key = tuple(sorted(edge.GetPointId(i) for i in range(count)))
            if key in seen:
                continue
            seen.add(key)
            start = len(points)
            weights = [0.0] * count
            for t in np.linspace(0, 1, intervals + 1):
                point = [0.0, 0.0, 0.0]
                edge.EvaluateLocation(vtk.reference(0), (t, 0.0, 0.0), point, weights)
                points.append(point)
            segments.extend((i, i + 1) for i in range(start, start + intervals))
    return np.asarray(points), np.asarray(segments)


def tetrahedron_neighborhood(mesh, owner):
    """Return the selected tet ID followed by its face neighbor IDs."""
    tet_types = {vtk.VTK_TETRA, vtk.VTK_QUADRATIC_TETRA,
                 vtk.VTK_LAGRANGE_TETRAHEDRON, vtk.VTK_BEZIER_TETRAHEDRON}
    if mesh.GetCellType(owner) not in tet_types:
        raise ValueError("The selected surface face does not belong to a tetrahedron.")
    corners = vtk.vtkIdList()
    mesh.GetCellPoints(owner, corners)
    owner_corners = {corners.GetId(i) for i in range(4)}
    neighbors = [owner]
    for index in range(mesh.GetNumberOfCells()):
        if index == owner or mesh.GetCellType(index) not in tet_types:
            continue
        mesh.GetCellPoints(index, corners)
        tet = tuple(corners.GetId(i) for i in range(4))
        if len(owner_corners.intersection(tet)) == 3:
            neighbors.append(index)
    return neighbors


def curved_tetrahedron(mesh, cell_id, subdivisions):
    """Tessellate all four curved faces of one deformed tetrahedron."""
    cell_ids = vtk.vtkIdList()
    cell_ids.InsertNextId(cell_id)
    extract = vtk.vtkExtractCells()
    extract.SetInputData(mesh)
    extract.SetCellList(cell_ids)
    boundary = vtk.vtkDataSetSurfaceFilter()
    boundary.SetInputConnection(extract.GetOutputPort())
    boundary.SetNonlinearSubdivisionLevel(subdivisions)
    triangles = vtk.vtkTriangleFilter()
    triangles.SetInputConnection(boundary.GetOutputPort())
    triangles.Update()
    shell = triangles.GetOutput()
    vertices = vtk_to_numpy(shell.GetPoints().GetData()).copy()
    faces = vtk_to_numpy(shell.GetPolys().GetConnectivityArray()).reshape(-1, 3).copy()
    edge_vertices, edges = cubic_edges(extract.GetOutput(), max(8, 2 ** subdivisions))
    return vertices, faces, edge_vertices, edges


def closest_points(surface, targets):
    locator = vtk.vtkStaticCellLocator()
    locator.SetDataSet(surface)
    locator.BuildLocator()
    result = np.empty_like(targets, dtype=float)
    point = [0.0, 0.0, 0.0]
    cell = vtk.vtkGenericCell()
    cell_id, sub_id, distance = vtk.reference(0), vtk.reference(0), vtk.reference(0.0)
    for index, target in enumerate(targets):
        locator.FindClosestPoint(target, point, cell, cell_id, sub_id, distance)
        result[index] = point
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path, help="Fitted C0/C1 volume or surface mesh")
    parser.add_argument("dense_input", type=Path, help="Dense target mesh in the same coordinates")
    parser.add_argument("--winding", type=Path, help="Winding values in result cell order")
    parser.add_argument("--winding-threshold", type=float, default=0.1)
    parser.add_argument("--subdivisions", type=int, default=3,
                        help="VTK subdivision level for curved faces")
    parser.add_argument("--already-deformed", action="store_true",
                        help="Use the result coordinates directly, even if solution is present")
    parser.add_argument("--vectors", action="store_true", help="Show correspondence vectors at startup")
    parser.add_argument("--specular", action="store_true", help="Use a glossy surface at startup")
    parser.add_argument("--cubic-edges", action="store_true",
                        help="Show original curved cubic tetrahedron edges at startup")
    parser.add_argument("--dense-mesh", action="store_true",
                        help="Show the dense input surface at startup")
    parser.add_argument("--dense-edges", action="store_true",
                        help="Show the dense input triangle edges at startup")
    parser.add_argument("--inspect-cell", type=int,
                        help="Open an original VTU cell and its curved face neighbors")
    args = parser.parse_args()
    if args.subdivisions < 1:
        parser.error("--subdivisions must be at least 1")
    try:
        surface, fitted_mesh, full_mesh = fitted_surface(read_mesh(args.result), args.subdivisions, args.winding,
                                 args.winding_threshold, args.already_deformed)
        dense_input = read_mesh(args.dense_input)
        dense = vtk_to_numpy(dense_input.GetPoints().GetData()).copy()
        dense_surface, _, _ = fitted_surface(dense_input, args.subdivisions, None,
                                          args.winding_threshold, already_deformed=True)
        points = vtk_to_numpy(surface.GetPoints().GetData())
        if not np.isfinite(dense).all() or not np.isfinite(points).all():
            raise ValueError("Non-finite vertex coordinates.")
        if args.inspect_cell is not None:
            if not full_mesh.IsA("vtkUnstructuredGrid") or not (
                    0 <= args.inspect_cell < full_mesh.GetNumberOfCells()):
                raise ValueError("--inspect-cell must be a valid volume cell index.")
            tetrahedron_neighborhood(full_mesh, args.inspect_cell)
        origins = closest_points(surface, dense)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    vectors = dense - origins
    errors = np.linalg.norm(vectors, axis=1)
    rms = np.sqrt(np.mean(errors**2))
    print(f"{len(dense):,} correspondences. RMS distance {rms:.6g}. "
          f"Max distance {errors.max():.6g}.")

    mock = os.environ.get("WM_VIEWER_SCREENSHOTS") == "mock"
    ps.init("openGL_mock" if mock else "auto")
    ps.set_up_dir("z_up")
    ps.set_ground_plane_mode("none")
    faces = vtk_to_numpy(surface.GetPolys().GetConnectivityArray()).reshape(-1, 3)
    result = ps.register_surface_mesh("Fitted surface", points, faces, smooth_shade=True,
                                      material="wax" if args.specular else "flat")
    dense_points = vtk_to_numpy(dense_surface.GetPoints().GetData())
    dense_faces = vtk_to_numpy(dense_surface.GetPolys().GetConnectivityArray()).reshape(-1, 3)
    target = ps.register_surface_mesh("Dense input mesh", dense_points, dense_faces,
                                      color=(0.88, 0.48, 0.20), enabled=args.dense_mesh)
    ps.register_point_cloud("Dense input vertices", dense, enabled=False)
    samples = ps.register_point_cloud("Correspondence origins", origins, radius=0.001)
    samples.add_scalar_quantity("Distance to dense input", errors, enabled=False)
    samples.add_vector_quantity("To dense input", vectors, vectortype="ambient", enabled=True)
    samples.set_enabled(args.vectors)
    show_dense = args.dense_mesh
    show_dense_wireframe = args.dense_edges
    dense_wireframe = None

    def update_dense_wireframe():
        nonlocal dense_wireframe
        if dense_wireframe is None and show_dense_wireframe:
            edges = np.concatenate((dense_faces[:, [0, 1]], dense_faces[:, [1, 2]],
                                    dense_faces[:, [2, 0]]))
            edges = np.unique(np.sort(edges, axis=1), axis=0)
            dense_wireframe = ps.register_curve_network(
                "Dense input edges", dense_points, edges, color=(0.88, 0.48, 0.20),
                radius=0.0005)
        if dense_wireframe is not None:
            dense_wireframe.set_enabled(show_dense_wireframe)

    update_dense_wireframe()
    edge_overlay = None
    show_vectors, specular, show_edges = args.vectors, args.specular, args.cubic_edges

    def show_cubic_edges():
        nonlocal edge_overlay
        if edge_overlay is None and show_edges:
            nodes, edges = cubic_edges(fitted_mesh, max(8, 2 ** args.subdivisions))
            if len(edges):
                edge_overlay = ps.register_curve_network(
                    "Cubic surface edges", nodes, edges, color=(0.06, 0.08, 0.12),
                    radius=0.0007)
        if edge_overlay is not None:
            edge_overlay.set_enabled(show_edges and not hide_surface)


    owner_array = surface.GetCellData().GetArray("Original VTU cell ID")
    owner_ids = vtk_to_numpy(owner_array) if owner_array is not None else None
    pick_locator = vtk.vtkStaticCellLocator()
    pick_locator.SetDataSet(surface)
    if owner_ids is not None:
        pick_locator.BuildLocator()
    neighborhood = None
    selected_cell = None
    neighbor_ids = []
    hide_surface = False
    show_cubic_edges()

    def clear_neighborhood():
        nonlocal neighborhood
        for name, has_edges in neighborhood or []:
            ps.remove_surface_mesh(name)
            if has_edges:
                ps.remove_curve_network(f"{name} edges")
        neighborhood = None

    def inspect_cell(owner):
        nonlocal neighborhood, selected_cell, neighbor_ids
        neighbors = tetrahedron_neighborhood(full_mesh, owner)
        clear_neighborhood()
        neighborhood = []
        for cell_id in neighbors:
            picked = cell_id == owner
            role = "Picked tetrahedron" if picked else "Face neighbor"
            name = f"{role} {cell_id}"
            vertices, faces, edge_vertices, edges = curved_tetrahedron(
                full_mesh, cell_id, max(3, args.subdivisions))
            color = (0.93, 0.28, 0.08) if picked else (0.95, 0.73, 0.25)
            ps.register_surface_mesh(name, vertices, faces, color=color,
                                     smooth_shade=True, transparency=1.0 if picked else 0.5)
            if len(edges):
                ps.register_curve_network(f"{name} edges", edge_vertices, edges,
                                          color=(0.22, 0.14, 0.10), radius=0.0005)
            neighborhood.append((name, bool(len(edges))))
        selected_cell, neighbor_ids = owner, neighbors[1:]
        print(f"Selected VTU cell {owner}; face neighbors: {neighbor_ids}", flush=True)

    if args.inspect_cell is not None:
        inspect_cell(args.inspect_cell)
        hide_surface = True
        result.set_enabled(False)
        if edge_overlay is not None:
            edge_overlay.set_enabled(False)
        vertices, _, _, _ = curved_tetrahedron(full_mesh, args.inspect_cell, 3)
        center = vertices.mean(axis=0)
        size = np.linalg.norm(np.ptp(vertices, axis=0))
        ps.look_at(center + size * np.array([2.4, -2.4, 1.6]), center)

    def panel():
        nonlocal show_vectors, specular, show_edges, show_dense, show_dense_wireframe
        nonlocal hide_surface, selected_cell, neighborhood
        if owner_ids is not None:
            psim.TextUnformatted("Double-click the fitted surface to inspect its tetrahedra.")
            if (not hide_surface and not psim.GetIO().WantCaptureMouse
                    and psim.IsMouseDoubleClicked(0)):
                start = np.asarray(ps.get_view_camera_parameters().get_position())
                direction = ps.screen_coords_to_world_ray(psim.GetMousePos())
                distance = np.linalg.norm(start - points.mean(axis=0)) + np.linalg.norm(np.ptp(points, axis=0))
                end = start + 2 * distance * direction
                cell_id = vtk.reference(-1)
                if pick_locator.IntersectWithLine(
                        start, end, 1e-10, vtk.reference(0.0), [0.0]*3, [0.0]*3,
                        vtk.reference(0), cell_id, vtk.vtkGenericCell()):
                    inspect_cell(int(owner_ids[int(cell_id)]))
            if neighborhood is not None:
                psim.TextUnformatted(f"VTU cell {selected_cell}; face neighbors: {neighbor_ids}")
                changed, hide_surface = psim.Checkbox("Hide fitted surface", hide_surface)
                if changed:
                    result.set_enabled(not hide_surface)
                    if edge_overlay is not None:
                        edge_overlay.set_enabled(show_edges and not hide_surface)
                if psim.Button("Clear tetrahedra"):
                    clear_neighborhood()
                    hide_surface = False
                    result.set_enabled(True)
                    if edge_overlay is not None:
                        edge_overlay.set_enabled(show_edges)
        changed, show_dense = psim.Checkbox("Dense input mesh", show_dense)
        if changed:
            target.set_enabled(show_dense)
        changed, show_dense_wireframe = psim.Checkbox("Dense input edges", show_dense_wireframe)
        if changed:
            update_dense_wireframe()
        changed, show_vectors = psim.Checkbox("Correspondence vectors", show_vectors)
        if changed:
            samples.set_enabled(show_vectors)
        changed, specular = psim.Checkbox("Specular surface", specular)
        if changed:
            result.set_material("wax" if specular else "flat")
        changed, show_edges = psim.Checkbox("Cubic surface edges", show_edges)
        if changed:
            show_cubic_edges()
        if show_edges and edge_overlay is None:
            psim.TextUnformatted("No cubic volume edges in this mesh.")
        psim.TextUnformatted(f"RMS distance: {rms:.6g}")

    ps.set_user_callback(panel)
    if mock:
        ps.frame_tick()
    else:
        ps.show()


if __name__ == "__main__":
    main()
