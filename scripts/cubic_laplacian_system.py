#!/usr/bin/env python3
"""Export a PolyFEM soft constraint LB dx = -LB x0 from a tetra20 mesh.

Input point rows are Bézier controls in the node order written by
vtu_to_cubic.py. Ordinary curved Gmsh meshes store interpolating nodes
instead and must be converted to controls before using this script.
"""
import argparse
from collections import Counter
from pathlib import Path

import h5py
import meshio
import numpy as np
from scipy.sparse import coo_matrix, diags

# meshio tetra20 uses Gmsh ordering.
EDGES = ((0, 1), (1, 2), (2, 0), (3, 0), (3, 2), (3, 1))
FACES = ((0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3))
PATCH_EDGES = ((0, 1), (1, 2), (2, 0))


def surface_patches(cells, correspondence=None, *, surface_faces=None):
    counts = Counter()
    patches = {}
    for tet in cells:
        corners = tet[:4]
        edges = {}
        for k, (i, j) in enumerate(EDGES):
            a, b = corners[i], corners[j]
            pair = tuple(tet[4 + 2*k:6 + 2*k])
            edges[a, b], edges[b, a] = pair, pair[::-1]
        for k, face in enumerate(FACES):
            a, b, c = sorted(corners[list(face)])
            key = (a, b, c)
            patch = (*key, *edges[a, b], *edges[b, c], *edges[c, a], tet[16 + k])
            if key in patches and patches[key] != patch:
                raise ValueError(f"Inconsistent controls on face {key}.")
            patches[key] = patch
            counts[key] += 1

    if surface_faces is not None:
        selected = {tuple(sorted(row)) for row in surface_faces}
    elif correspondence is None:
        selected = {key for key, count in counts.items() if count == 1}
    else:
        data = np.loadtxt(correspondence, ndmin=2)
        if data.shape[1] != 13:
            raise ValueError("Expected a remapped 13-column dense_to_tet file.")
        ids = data[(data[:, 1] == 1) & (data[:, 2] == 1), 4:7]
        if not np.isfinite(ids).all() or np.any(ids != np.floor(ids)):
            raise ValueError("Expected integer face corner IDs.")
        selected = {tuple(sorted(row)) for row in ids.astype(np.int64)}
    if selected - patches.keys():
        raise ValueError("Selected faces must index the output cubic mesh.")
    if not selected:
        raise ValueError("No surface patches selected.")
    return [patches[key] for key in sorted(selected)]


def sample_surface(patches, n, num_controls):
    """Weld by topological lattice coordinates, including across patch seams."""
    grid = [(n-i-j, i, j) for i in range(n+1) for j in range(n-i+1)]
    bary = np.asarray(grid, dtype=float) / n
    weights = np.column_stack([
        bary**3,
        *[np.column_stack((3*bary[:, i]**2*bary[:, j],
                           3*bary[:, i]*bary[:, j]**2)) for i, j in PATCH_EDGES],
        6*np.prod(bary, axis=1),
    ])
    sample_ids, rows, cols, values, triangles = {}, [], [], [], []
    for patch in patches:
        local = {}
        for (a, i, j), w in zip(grid, weights):
            key = tuple((v, k) for v, k in zip(patch, (a, i, j)) if k)
            idx = len(sample_ids)
            sample = sample_ids.setdefault(key, idx)
            local[i, j] = sample
            if sample == idx:
                for control, value in zip(patch, w):
                    if value:
                        rows.append(sample)
                        cols.append(control)
                        values.append(value)
        for _, i, j in grid:
            if i+j < n:
                triangles.append((local[i, j], local[i+1, j], local[i, j+1]))
            if i+j < n-1:
                triangles.append((local[i+1, j], local[i+1, j+1], local[i, j+1]))
    B = coo_matrix((values, (rows, cols)), shape=(len(sample_ids), num_controls))
    return B.tocsr(), np.asarray(triangles)


def surface_laplacian(y, triangles):
    """Intrinsic cotangent Laplace–Beltrami matrix with lumped vertex areas."""
    p = y[triangles]
    twice_area = np.linalg.norm(np.cross(p[:, 1]-p[:, 0], p[:, 2]-p[:, 0]), axis=1)
    if not np.isfinite(twice_area).all() or np.any(twice_area <= 0):
        raise ValueError("Sampled surface contains degenerate or invalid triangles.")
    mass = np.bincount(triangles.ravel(), weights=np.repeat(twice_area / 6, 3),
                       minlength=len(y))
    rows, cols, values = [], [], []
    for i in range(3):
        j, k = (i+1) % 3, (i+2) % 3
        a, b = triangles[:, j], triangles[:, k]
        w = np.einsum("ij,ij->i", p[:, j]-p[:, i], p[:, k]-p[:, i]) / (2*twice_area)
        rows.extend((a, b, a, b))
        cols.extend((a, b, b, a))
        values.extend((w, w, -w, -w))
    stiffness = coo_matrix((np.concatenate(values), (np.concatenate(rows),
                            np.concatenate(cols))), shape=(len(y), len(y))).tocsr()
    return diags(1 / mass) @ stiffness, mass


def write_laplacian_system(output, x0, patches, *, subdivisions=6, area_weighted=False, force=False):
    B, triangles = sample_surface(patches, subdivisions, len(x0))
    y = B @ x0
    L, mass = surface_laplacian(y, triangles)
    if area_weighted:
        L = diags(np.sqrt(mass)) @ L
    A = (L @ B).tocoo()
    b = -(A @ x0)
    if not np.isfinite(A.data).all() or not np.isfinite(b).all():
        raise ValueError("Laplacian system contains non-finite entries.")
    if max(A.shape) > np.iinfo(np.int32).max:
        raise ValueError("Matrix shape exceeds the supported int32 index range.")
    with h5py.File(output, "w" if force else "x") as file:
        file["b"] = b
        file["x0"] = x0
        file["A_triplets/values"] = A.data
        file["A_triplets/rows"] = A.row.astype(np.int32)
        file["A_triplets/cols"] = A.col.astype(np.int32)
        file["A_triplets/shape"] = A.shape
        file.attrs["equation"] = "A @ dx = b; A = sqrt(M) @ L @ B; b = -A @ x0" if area_weighted else (
            "A @ dx = b; A = L @ B; b = -A @ x0"
        )
        file.attrs["index_base"] = 0
        file.attrs["subdivisions"] = subdivisions
        file.attrs["area_weighted"] = area_weighted
    print(f"Wrote {output}: {len(patches)} patches, {len(y)} samples, "
          f"{len(triangles)} linear triangles, matrix {A.shape}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", type=Path, help="Cubic tetra20 mesh from vtu_to_cubic.py")
    parser.add_argument("output", type=Path, nargs="?", help="Output HDF5 system")
    parser.add_argument("--subdivisions", type=int, default=6,
                        help="Uniform barycentric intervals per patch edge (default: 6)")
    parser.add_argument("--correspondence", type=Path,
                        help="Select tracked faces from the remapped output dense_to_tet file, including embedded faces")
    parser.add_argument("--area-weighted", action="store_true",
                        help="Weight each squared Laplacian residual by its lumped vertex area")
    parser.add_argument("--force", action="store_true", help="Overwrite output")
    args = parser.parse_args()
    if args.subdivisions < 3:
        parser.error("--subdivisions must be at least 3 to sample patch interiors")
    output = args.output or args.mesh.with_name(args.mesh.stem + "_laplacian_system.h5")
    if output.resolve() == args.mesh.resolve() or (
            args.correspondence and output.resolve() == args.correspondence.resolve()):
        parser.error("Output must differ from input files.")
    try:
        mesh = meshio.read(args.mesh)
        x0 = np.asarray(mesh.points, dtype=float)
        cells = mesh.cells_dict.get("tetra20")
        if cells is None or not len(cells):
            raise ValueError("Expected a mesh containing tetra20 elements.")
        if x0.ndim != 2 or x0.shape[1] != 3 or not np.isfinite(x0).all():
            raise ValueError("Expected finite 3D control positions.")
        patches = surface_patches(cells, args.correspondence)
        write_laplacian_system(output, x0, patches, subdivisions=args.subdivisions,
                               area_weighted=args.area_weighted, force=args.force)
    except (OSError, ValueError, meshio.ReadError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
