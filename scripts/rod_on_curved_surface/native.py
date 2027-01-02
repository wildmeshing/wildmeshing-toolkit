"""Native mixed-cell checks for the surface-rod experiment."""

from collections import Counter, defaultdict
from fractions import Fraction
import numpy as np

FACES = {
    "tetrahedron": [(1, 2, 3), (0, 3, 2), (0, 1, 3), (0, 2, 1)],
    "prism": [(0, 2, 1), (3, 4, 5), (0, 1, 4, 3), (1, 2, 5, 4), (2, 0, 3, 5)],
    "pyramid": [(0, 3, 2, 1), (0, 1, 4), (1, 2, 4), (2, 3, 4), (3, 0, 4)],
}


def tet_determinant(points):
    """Signed determinant, with an exact sign for nearly flat double coordinates."""
    p = np.asarray(points, dtype=float)
    d = p[1:] - p[0]
    value = float(np.linalg.det(d))
    scale = sum(
        abs(d[0, i])
        * (abs(d[1, (i + 1) % 3] * d[2, (i + 2) % 3]) + abs(d[1, (i + 2) % 3] * d[2, (i + 1) % 3]))
        for i in range(3)
    )
    if abs(value) > 64 * np.finfo(float).eps * scale:
        return value
    q = [[Fraction(float(x)) for x in row] for row in p]
    a, b, c = [[q[i][j] - q[0][j] for j in range(3)] for i in range(1, 4)]
    exact = (
        a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
    )
    return float(exact)


def minimum_jacobian(points, kind, cell):
    p = np.asarray(points)[np.asarray(cell)]
    if kind == "tetrahedron":
        return tet_determinant(p)
    p = p - p[0]

    def det(r, s, t):
        if kind == "prism":
            g = np.array(
                [
                    [-(1 - t), -(1 - t), -(1 - r - s)],
                    [1 - t, 0, -r],
                    [0, 1 - t, -s],
                    [-t, -t, 1 - r - s],
                    [t, 0, r],
                    [0, t, s],
                ]
            )
        else:
            b = np.array([-0.25, 0.25, 0.25, -0.25, 0])
            c = np.array([-0.25, -0.25, 0.25, 0.25, 0])
            d = np.array([0.25, -0.25, 0.25, -0.25, 0])
            e = np.array([-0.25, -0.25, -0.25, -0.25, 1])
            g = np.column_stack([2 * (b + d * s), 2 * (c + d * r), np.sqrt(2) * (e + d * r * s)])
        return float(np.linalg.det(p.T @ g))

    if kind == "pyramid":
        return min(det(r, s, 0) for r in [-1, 1] for s in [-1, 1])
    answer = np.inf
    for r, s in [(0, 0), (1, 0), (0, 1)]:
        d0, dm, d1 = det(r, s, 0), det(r, s, 0.5), det(r, s, 1)
        a = 2 * (d0 + d1 - 2 * dm)
        b = d1 - d0 - a
        answer = min(answer, d0, d1)
        if a > 0:
            t = -b / (2 * a)
            if 0 < t < 1:
                answer = min(answer, d0 + b * t + a * t * t)
    return answer


class CellValidity:
    """Batched positivity checks for a fixed mixed-cell star.

    Well-separated tet signs are evaluated together. Near-flat tets use the
    same exact-sign fallback as minimum_jacobian; native prism/pyramid checks
    retain their existing analytic minimum rules.
    """

    def __init__(self, cells, indices=None):
        selected = cells if indices is None else [cells[i] for i in indices]
        self.tets = np.asarray(
            [c["v"] for c in selected if c["kind"] == "tetrahedron"], np.int64
        ).reshape(-1, 4)
        self.mixed = [c for c in selected if c["kind"] != "tetrahedron"]

    def __call__(self, points):
        p = np.asarray(points)
        if len(self.tets):
            q = p[self.tets]
            d = q[:, 1:] - q[:, :1]
            det = np.einsum("ij,ij->i", d[:, 0], np.cross(d[:, 1], d[:, 2]))
            scale = sum(
                np.abs(d[:, 0, i])
                * (
                    np.abs(d[:, 1, (i + 1) % 3] * d[:, 2, (i + 2) % 3])
                    + np.abs(d[:, 1, (i + 2) % 3] * d[:, 2, (i + 1) % 3])
                )
                for i in range(3)
            )
            bound = 64 * np.finfo(float).eps * scale
            if not np.isfinite(det).all() or np.any(det < -bound):
                return False
            if any(tet_determinant(q[i]) <= 0 for i in np.flatnonzero(det <= bound)):
                return False
        for c in self.mixed:
            value = minimum_jacobian(p, c["kind"], c["v"])
            if not np.isfinite(value) or value <= 0:
                return False
        return True


def oriented_prism(points, vertices):
    c = list(vertices)
    if minimum_jacobian(points, "prism", c) <= 0:
        c = [c[i] for i in [0, 2, 1, 3, 5, 4]]
    if minimum_jacobian(points, "prism", c) <= 0:
        raise ValueError("nonpositive_native_prism")
    return c


def amips(points, kind, cells, order=4):
    original = np.asarray(points)[np.asarray(cells)]
    p = original - original[:, :1]
    if kind == "tetrahedron":
        d = np.asarray([tet_determinant(row) for row in original])
        s = sum(np.sum((p[:, i] - p[:, j]) ** 2, axis=1) for i in range(4) for j in range(i + 1, 4))
        if np.any(d <= 0):
            raise ValueError("nonpositive_AMIPS_tet_Jacobian")
        return s / (16 ** (1 / 3) * d ** (2 / 3))
    z, w = np.polynomial.legendre.leggauss(order)
    w = w / 2
    energy = np.zeros(len(cells))
    inv = np.array([[1, -1 / np.sqrt(3), 0], [0, 2 / np.sqrt(3), 0], [0, 0, 1]])
    for ia in range(order):
        for ib in range(order):
            for ih in range(order if kind == "prism" else 1):
                if kind == "prism":
                    u, v, t = (z[ia] + 1) / 2, (z[ib] + 1) / 2, (z[ih] + 1) / 2
                    r, s = u, (1 - u) * v
                    g = (
                        np.array(
                            [
                                [-(1 - t), -(1 - t), -(1 - r - s)],
                                [1 - t, 0, -r],
                                [0, 1 - t, -s],
                                [-t, -t, 1 - r - s],
                                [t, 0, r],
                                [0, t, s],
                            ]
                        )
                        @ inv
                    )
                    weight = 2 * w[ia] * w[ib] * w[ih] * (1 - u)
                else:
                    r, s = z[ia], z[ib]
                    weight = w[ia] * w[ib]
                    b = np.array([-0.25, 0.25, 0.25, -0.25, 0])
                    c = np.array([-0.25, -0.25, 0.25, 0.25, 0])
                    d = np.array([0.25, -0.25, 0.25, -0.25, 0])
                    e = np.array([-0.25, -0.25, -0.25, -0.25, 1])
                    g = np.column_stack(
                        [2 * (b + d * s), 2 * (c + d * r), np.sqrt(2) * (e + d * r * s)]
                    )
                j = np.einsum("nvi,vj->nij", p, g)
                det = np.linalg.det(j)
                if np.any(det <= 0):
                    raise ValueError("nonpositive_AMIPS_quadrature_Jacobian")
                energy += weight * np.sum(j * j, axis=(1, 2)) / det ** (2 / 3)
    return energy


def cell_faces(cell):
    return [tuple(cell["v"][i] for i in f) for f in FACES[cell["kind"]]]


def volume(points, cell):
    p = np.asarray(points)
    center = p[cell["v"]].mean(0)
    answer = 0.0
    for f in cell_faces(cell):
        x = p[list(f)] - center

        def d(a, b, c):
            return float(x[a] @ np.cross(x[b], x[c])) / 6

        if len(f) == 3:
            answer += d(0, 1, 2)
        else:
            answer += (d(0, 1, 2) + d(0, 2, 3) + d(0, 1, 3) + d(1, 2, 3)) / 2
    return answer


def owners(cells):
    result = defaultdict(list)
    for i, c in enumerate(cells):
        for f in cell_faces(c):
            result[tuple(sorted(f))].append((i, f))
    return result


def canonical_cycle(f):
    f = list(f)
    i = f.index(min(f))
    return tuple(f[i:] + f[:i])


def reversed_cycle(f):
    f = canonical_cycle(f)
    return (f[0], *f[:0:-1])


def boundary(cells):
    return {k: v[0][1] for k, v in owners(cells).items() if len(v) == 1}


def same_boundary(points, before, after, max_quad_warp=1e-10):
    old = boundary(before)
    new = boundary(after)
    remaining = set(old)
    maximum_warp = 0.0
    changed = 0
    consumed = set()
    for k, f in new.items():
        if k in consumed:
            continue
        if k in remaining:
            if canonical_cycle(f) != canonical_cycle(old[k]):
                raise ValueError("exterior_face_orientation_changed")
            remaining.remove(k)
            continue
        if len(f) == 3:
            found = False
            for old_key in list(remaining):
                if len(old_key) != 4 or not set(k).issubset(old_key):
                    continue
                q = old[old_key]
                p = np.asarray(points)[list(q)]
                scale = max(np.linalg.norm(p - p[0], axis=1).max(), 1e-20)
                warp = abs(np.linalg.det(p[1:] - p[0])) / scale**3
                if warp > max_quad_warp:
                    continue
                for pair in [
                    [(q[0], q[1], q[2]), (q[0], q[2], q[3])],
                    [(q[0], q[1], q[3]), (q[1], q[2], q[3])],
                ]:
                    keys = [tuple(sorted(t)) for t in pair]
                    if k not in keys or not all(x in new for x in keys):
                        continue
                    if not all(
                        canonical_cycle(new[x]) == canonical_cycle(t) for x, t in zip(keys, pair)
                    ):
                        continue
                    remaining.remove(old_key)
                    consumed.update(keys)
                    maximum_warp = max(maximum_warp, warp)
                    found = True
                    break
                if found:
                    break
            if found:
                continue
            raise ValueError(f"new_unmatched_exterior_triangle:{k}")
        p = np.asarray(points)[list(f)]
        scale = max(np.linalg.norm(p - p[0], axis=1).max(), 1e-20)
        warp = abs(np.linalg.det(p[1:] - p[0])) / scale**3
        maximum_warp = max(maximum_warp, warp)
        changed += 1
        if warp > max_quad_warp:
            raise ValueError("nonplanar_exterior_quad_replaces_triangles")
        found = False
        for pair in [
            [(f[0], f[1], f[2]), (f[0], f[2], f[3])],
            [(f[0], f[1], f[3]), (f[1], f[2], f[3])],
        ]:
            keys = [tuple(sorted(t)) for t in pair]
            if all(k in remaining for k in keys):
                if not all(
                    canonical_cycle(old[k]) == canonical_cycle(t) for k, t in zip(keys, pair)
                ):
                    continue
                remaining.difference_update(keys)
                found = True
                break
        if not found:
            raise ValueError(f"quad_has_no_original_two_triangle_cover:{k}")
    if remaining:
        raise ValueError(f"old_exterior_faces_missing:{len(remaining)}")
    return dict(
        maximum_new_exterior_quad_warp_ratio=maximum_warp,
        exterior_triangle_pairs_replaced_by_quad=changed,
        exact_exterior_geometry_preserved=bool(maximum_warp <= 1e-10),
    )


def audit(
    points, cells, reference=None, check_boundary=True, volume_tolerance=1e-9, max_quad_warp=1e-10
):
    p = np.asarray(points)
    assert np.isfinite(p).all()
    minima = {}
    parts = Counter()
    total = 0.0
    regions = {}
    for c in cells:
        d = minimum_jacobian(p, c["kind"], c["v"])
        if not np.isfinite(d) or d <= 0:
            raise ValueError(f"invalid_{c['kind']}_Jacobian:{d}")
        minima[c["kind"]] = min(minima.get(c["kind"], np.inf), d)
        parts[(c.get("part", 0), c["kind"])] += 1
        cell_volume = volume(p, c)
        total += cell_volume
        region = regions.setdefault(
            str(c.get("region", 2)), dict(cells=0, volume=0.0, minimum_Jacobian=np.inf)
        )
        region["cells"] += 1
        region["volume"] += cell_volume
        region["minimum_Jacobian"] = min(region["minimum_Jacobian"], d)
    face_owners = owners(cells)
    adj = [set() for c in cells]
    for key, items in face_owners.items():
        if len(items) > 2:
            raise ValueError("nonmanifold_native_face")
        if len(items) == 2:
            (a, fa), (b, fb) = items
            if canonical_cycle(fa) != reversed_cycle(fb):
                raise ValueError("internal_face_orientation")
            adj[a].add(b)
            adj[b].add(a)
    visited = set()
    components = 0
    for i in range(len(cells)):
        if i in visited:
            continue
        components += 1
        todo = [i]
        visited.add(i)
        while todo:
            for j in adj[todo.pop()]:
                if j not in visited:
                    visited.add(j)
                    todo.append(j)
    result = dict(
        positive_native_Jacobians=True,
        minimum_native_Jacobians=minima,
        faces_consistently_oriented=True,
        connected_components=components,
        volume=total,
        counts={f"{part}_{kind}": n for (part, kind), n in parts.items()},
        regions=regions,
    )
    if reference is not None:
        initial = sum(volume(p, c) for c in reference)
        result["relative_volume_difference"] = abs(total - initial) / max(abs(initial), 1e-30)
        if result["relative_volume_difference"] > volume_tolerance:
            raise ValueError("reconstruction_changed_volume")
        if check_boundary:
            details = same_boundary(p, reference, cells, max_quad_warp=max_quad_warp)
            result.update(details)
        result["original_exterior_geometry_preserved"] = bool(
            check_boundary and result.get("exact_exterior_geometry_preserved")
        )
    return result


def from_mesh(mesh):
    cells = []
    for kind, b in mesh["cells"].items():
        if kind not in FACES:
            continue
        attr = b.get("attributes", {})

        def field(name, default):
            return (
                np.asarray(attr[name]["values"]).ravel()
                if name in attr
                else np.full(len(b["connectivity"]), default)
            )

        regions = field("region", 2).astype(int)
        if "region" not in attr:
            regions[field("offset_tag", 1) < 0] = 3
            regions[field("tag_0", 0) > 0] = 1
        parts = field("surface_rod_part", 0).astype(int)
        if "surface_rod_part" not in attr:
            parts[regions == 3] = 4
        for j, v in enumerate(np.asarray(b["connectivity"])):
            cells.append(
                dict(
                    kind=kind,
                    v=list(map(int, v)),
                    region=int(regions[j]),
                    part=int(parts[j]),
                    source=[len(cells), -1],
                )
            )
    return np.asarray(mesh["V"]).copy(), cells


def to_mesh(points, cells, vertex_attributes=None):
    mesh = dict(V=np.asarray(points), cells={}, vertex_attributes=vertex_attributes or {})
    for kind in FACES:
        selected = [c for c in cells if c["kind"] == kind]
        if not selected:
            continue
        mesh["cells"][kind] = dict(
            connectivity=np.array([c["v"] for c in selected], np.int64),
            attributes={
                "region": {"values": np.array([c.get("region", 2) for c in selected], np.int64)},
                "surface_rod_part": {
                    "values": np.array([c.get("part", 0) for c in selected], np.int64)
                },
                "source_shell_cell_0": {
                    "values": np.array([c.get("source", [-1, -1])[0] for c in selected], np.int64)
                },
                "source_shell_cell_1": {
                    "values": np.array([c.get("source", [-1, -1])[1] for c in selected], np.int64)
                },
            },
        )
    return mesh
