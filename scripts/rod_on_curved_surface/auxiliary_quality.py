"""Native mixed-cell AMIPS optimization of interior auxiliary pyramid apices."""

from collections import defaultdict
import copy

import numpy as np

from native import amips, audit, cell_faces, from_mesh, minimum_jacobian, owners


def optimize_apices(mesh):
    from scipy.optimize import LinearConstraint, minimize

    result = copy.deepcopy(mesh)
    p, cells = from_mesh(result)
    entry = p.copy()
    pairs = owners(cells)
    fixed = {v for c in cells if c["kind"] == "prism" or c["region"] == 1 for v in c["v"]}
    fixed.update(v for c in cells if c["kind"] == "pyramid" for v in c["v"][:4])
    fixed.update(
        v
        for face, u in pairs.items()
        if len(u) == 1 or len({cells[i]["region"] for i, _ in u}) > 1
        for v in face
    )
    if "rod_center_vid" in mesh["vertex_attributes"]:
        parent = np.asarray(mesh["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
        fixed.update(np.flatnonzero(parent >= 0).tolist())
    if "labels" in mesh["vertex_attributes"]:
        fixed.update(
            np.flatnonzero(
                np.asarray(mesh["vertex_attributes"]["labels"]["values"]).reshape(-1) == 1
            ).tolist()
        )
    stars = defaultdict(list)
    for i, c in enumerate(cells):
        for v in c["v"]:
            stars[v].append(i)

    def energies(indices):
        return np.array(
            [float(amips(p, cells[i]["kind"], np.array([cells[i]["v"]]))[0]) for i in indices]
        )

    initial = np.empty(len(cells))
    for kind in ("tetrahedron", "prism", "pyramid"):
        indices = [i for i, c in enumerate(cells) if c["kind"] == kind]
        if indices:
            initial[indices] = amips(p, kind, np.array([cells[i]["v"] for i in indices]))
    ceilings = {}
    for i, c in enumerate(cells):
        key = (c["region"], c["kind"])
        ceilings[key] = max(ceilings.get(key, 0.0), initial[i])
    apices = {c["v"][4] for c in cells if c["kind"] == "pyramid"} - fixed
    candidates = {v for i, c in enumerate(cells) if initial[i] > 100 for v in c["v"] if v in apices}
    operations = []
    rejected = []
    for vertex in sorted(candidates):
        indices = stars[vertex]
        normals = []
        bounds = []
        for i in indices:
            c = cells[i]
            if c["kind"] == "tetrahedron":
                faces = [next(f for f in cell_faces(c) if vertex not in f)]
            elif c["kind"] == "pyramid" and c["v"][4] == vertex:
                base = cell_faces(c)[0]
                faces = [tuple(base[(j + k) % 4] for k in range(3)) for j in range(4)]
            else:
                raise ValueError("auxiliary AMIPS reached an immutable native corner")
            for f in faces:
                a, b, d = p[list(f)]
                n = np.cross(b - a, d - a)
                n /= np.linalg.norm(n)
                normals.append(n)
                bounds.append(n @ a)
        used = sorted({v for i in indices for v in cells[i]["v"] if v != vertex})
        lo = p[used].min(0)
        hi = p[used].max(0)
        start = p[vertex].copy()
        before = energies(indices)
        limits = np.array(
            [
                max(initial[i], min(99.0, ceilings[cells[i]["region"], cells[i]["kind"]]))
                for i in indices
            ]
        )
        normals = np.asarray(normals)
        bounds = np.asarray(bounds)
        margin = max(np.linalg.norm(hi - lo), 1.0) * 1e-12
        cache = {}

        def energy_at(x):
            key = tuple(x)
            if key not in cache:
                p[vertex] = x
                if any(minimum_jacobian(p, cells[i]["kind"], cells[i]["v"]) <= 0 for i in indices):
                    value = np.full(len(indices), 1e12)
                else:
                    value = energies(indices)
                cache[key] = value
            return cache[key]

        scale = np.maximum(hi - lo, max(float(np.max(hi - lo)), 1e-12) * 1e-6)
        at = lambda z: energy_at(start + scale * z)
        fit = minimize(
            lambda z: float(np.log(at(z).max())),
            np.zeros(3),
            method="SLSQP",
            bounds=list(zip((lo - start) / scale, (hi - start) / scale)),
            constraints=[
                LinearConstraint(normals * scale, -np.inf, bounds - normals @ start - margin),
                dict(type="ineq", fun=lambda z: (limits - at(z)) / np.maximum(limits, 1.0)),
            ],
            options=dict(maxiter=100, ftol=1e-10),
        )
        # Keep the best feasible iterate even if SLSQP stops on a later line
        # search. The original apex is always an available feasible fallback.
        feasible = [
            (float(value.max()), np.asarray(x))
            for x, value in cache.items()
            if np.all(value <= limits * (1 + 1e-8))
            and np.all((initial[indices] > 100) | (value <= 100))
            and np.all(normals @ np.asarray(x) <= bounds - margin)
        ]
        p[vertex] = min(feasible, key=lambda item: item[0])[1] if feasible else start
        valid = all(minimum_jacobian(p, cells[i]["kind"], cells[i]["v"]) > 0 for i in indices)
        after = energies(indices) if valid else np.full(len(indices), np.inf)
        if (
            valid
            and np.all(after <= limits * (1 + 1e-8))
            and after.max() < before.max() * (1 - 1e-6)
        ):
            operations.append(
                dict(
                    vertex=vertex,
                    maximum_before=float(before.max()),
                    maximum_after=float(after.max()),
                    over100_before=int((before > 100).sum()),
                    over100_after=int((after > 100).sum()),
                    displacement=float(np.linalg.norm(p[vertex] - start)),
                )
            )
        else:
            p[vertex] = start
            rejected.append(dict(vertex=vertex, solver_message=str(fit.message)))
    result["V"] = p
    check = audit(p, cells)
    np.testing.assert_array_equal(p[sorted(fixed)], entry[sorted(fixed)])
    return result, dict(
        method="native mixed-cell AMIPS on complete stars of interior auxiliary apices; fixed prism/Shell corners and all material faces",
        operations=operations,
        rejected=rejected,
        new_vertices=0,
        connectivity_unchanged=True,
        audit=check,
        maximum_fixed_vertex_displacement=0.0,
    )
