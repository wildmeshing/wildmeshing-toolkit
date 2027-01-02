"""Conforming interface collapses with geometric, rather than triangulation, constraints."""

from collections import Counter
from itertools import combinations
import copy
import numpy as np

from native import minimum_jacobian


def link(simplices, sigma):
    sigma = set(sigma)
    result = set()
    for simplex in simplices:
        if not sigma.issubset(simplex):
            continue
        rest = sorted(set(simplex) - sigma)
        for count in range(len(rest) + 1):
            result.update(combinations(rest, count))
    return result


def link_condition(simplices, a, b):
    return (link(simplices, [a]) & link(simplices, [b])) == link(simplices, [a, b])


def carrier_geometry_compatible(points, faces, a, b, tolerance):
    """Preserve every incident support plane and open carrier boundary line.

    Together with the carrier link and orientation tests, this permits planar
    retriangulation and contraction along a crease, without flattening a crease
    or cutting a corner off the boundary. The later envelope checks also use
    the immutable input geometry to avoid accumulating tolerance over steps.
    """
    for f in faces:
        if a not in f:
            continue
        triangle = points[f]
        normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
        scale = np.linalg.norm(normal)
        if scale == 0 or abs(normal @ (points[b] - points[a])) > tolerance * scale:
            raise ValueError("carrier_support_plane")
    edge_counts = Counter(tuple(sorted(e)) for f in faces for e in combinations(f, 2))
    for edge, count in edge_counts.items():
        if a not in edge or count == 2:
            continue
        neighbor = next(v for v in edge if v != a)
        direction = points[neighbor] - points[a]
        if np.linalg.norm(np.cross(direction, points[b] - points[a])) > tolerance * np.linalg.norm(
            direction
        ):
            raise ValueError("carrier_boundary_line")


def contract_star(points, cells, carrier, a, b):
    """Contract a to b through its entire tetrahedral star, keeping cell regions."""
    incident = [i for i, c in enumerate(cells) if a in c["v"]]
    if any(cells[i]["kind"] != "tetrahedron" for i in incident):
        raise ValueError("native_cell_vertex")
    neighborhood = [c for c in cells if c["kind"] == "tetrahedron" and (a in c["v"] or b in c["v"])]
    for label, selected in [
        ("volume", neighborhood),
        ("rod", [c for c in neighborhood if c["region"] == 2]),
        ("BG", [c for c in neighborhood if c["region"] == 3]),
    ]:
        if not link_condition([c["v"] for c in selected], a, b):
            raise ValueError("link_" + label)
    local_faces = [f for f in carrier if a in f or b in f]
    if not link_condition(local_faces, a, b):
        raise ValueError("link_carrier")
    result = []
    changed = []
    for i, c in enumerate(cells):
        if a not in c["v"]:
            result.append(c)
            continue
        if b in c["v"]:
            continue
        child = copy.deepcopy(c)
        child["v"] = [b if v == a else v for v in c["v"]]
        if minimum_jacobian(points, "tetrahedron", child["v"]) <= 0:
            raise ValueError("inversion")
        result.append(child)
        changed.append(child)
    face_rows = []
    new_faces = []
    for i, f in enumerate(carrier):
        new = [b if v == a else int(v) for v in f]
        if len(set(new)) < 3:
            continue
        if a in f:
            old = np.asarray(points)[f]
            q = np.asarray(points)[new]
            if np.cross(old[1] - old[0], old[2] - old[0]) @ np.cross(q[1] - q[0], q[2] - q[0]) <= 0:
                raise ValueError("carrier_orientation")
        face_rows.append(i)
        new_faces.append(new)
    if len({tuple(sorted(f)) for f in new_faces}) != len(new_faces):
        raise ValueError("duplicate_carrier_face")
    return (
        result,
        np.asarray(new_faces, np.int64),
        np.asarray(face_rows, np.int64),
        incident,
        changed,
    )


def samples(triangles):
    triangles = np.asarray(triangles)
    if not len(triangles):
        return np.empty((0, 3))
    return np.concatenate(
        [
            triangles.reshape(-1, 3),
            triangles.mean(1),
            ((triangles + np.roll(triangles, -1, axis=1)) / 2).reshape(-1, 3),
        ]
    )
