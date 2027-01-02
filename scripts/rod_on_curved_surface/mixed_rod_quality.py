"""Coupled native AMIPS on retained normal Rod cells and their complete BG stars."""

from collections import defaultdict
import copy

import numpy as np

from native import amips, audit, from_mesh, minimum_jacobian, owners


def optimize_corners(
    mesh, controls, radius, max_iterations=100, include_tets=False, auxiliary_only=False
):
    from scipy.optimize import minimize

    result = copy.deepcopy(mesh)
    p, cells = from_mesh(result)
    entry = p.copy()
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    labels = np.asarray(mesh["vertex_attributes"]["labels"]["values"]).reshape(-1)
    parent = np.asarray(mesh["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
    fixed = {
        v
        for c in cells
        if c["region"] == 1 or (c["kind"] == "prism" and c.get("part") == 1)
        for v in c["v"]
    }
    fixed.update(np.flatnonzero(labels == 1).tolist())
    fixed.update(rows[v] for v in controls["fixed_sheet_vids"] if v in rows)
    for frame in controls["frames"].values():
        fixed.add(rows[frame["center_vid"]])
        fixed.update(rows[v] for v in frame["anchor_vids"])
    joints = {rows[v] for v in controls.get("joint_vids", []) if v in rows}
    fixed.update(v for c in cells if joints.intersection(c["v"]) for v in c["v"])
    for face, u in owners(cells).items():
        if len(u) == 1:
            fixed.update(face)
    initial = np.empty(len(cells))
    stars = defaultdict(set)
    for kind in ("tetrahedron", "prism", "pyramid"):
        indices = [i for i, c in enumerate(cells) if c["kind"] == kind]
        if indices:
            initial[indices] = amips(p, kind, np.array([cells[i]["v"] for i in indices]))
    for i, c in enumerate(cells):
        for v in c["v"]:
            stars[v].add(i)
    bad = [
        i
        for i, c in enumerate(cells)
        if c["region"] == 2
        and (include_tets or c["kind"] in ("prism", "pyramid"))
        and initial[i] > 100
    ]
    groups = []
    for i in bad:
        vertices = set(cells[i]["v"]) - fixed
        if auxiliary_only:
            vertices = {v for v in vertices if parent[v] < 0}
        if not vertices:
            continue
        overlap = [g for g in groups if g["vertices"] & vertices]
        group = dict(vertices=vertices, targets={i})
        for g in overlap:
            group["vertices"].update(g["vertices"])
            group["targets"].update(g["targets"])
            groups.remove(g)
        groups.append(group)
    operations = []
    rejected = []
    for group in groups:
        vertices = sorted(group["vertices"])
        indices = sorted(set().union(*(stars[v] for v in vertices)))
        # Include interior auxiliary apices sharing a changed pyramid base.
        extra = {
            cells[i]["v"][4]
            for i in indices
            if cells[i]["kind"] == "pyramid"
            and cells[i]["v"][4] not in fixed
            and parent[cells[i]["v"][4]] < 0
        }
        vertices = sorted(set(vertices) | extra)
        indices = sorted(set().union(*(stars[v] for v in vertices)))
        start = p[vertices].copy()
        scale = np.full((len(vertices), 3), radius)
        bounds = [(-0.5, 0.5) for _ in vertices for _ in range(3)]
        grouped = {
            kind: [i for i in indices if cells[i]["kind"] == kind]
            for kind in ("tetrahedron", "prism", "pyramid")
        }
        index_row = {i: j for j, i in enumerate(indices)}
        caps = np.maximum(initial[indices], 99.0)
        if include_tets:
            # Balance inherited bad tets as a block. Good cells stay below
            # 100; an already bad cell may trade energy with another bad cell
            # while the block maximum decreases.
            for j, i in enumerate(indices):
                if initial[i] > 100:
                    peers = [
                        k
                        for k in indices
                        if cells[k]["region"] == cells[i]["region"]
                        and cells[k]["kind"] == cells[i]["kind"]
                    ]
                    caps[j] = max(initial[peers])
        initial_j = np.array(
            [minimum_jacobian(p, cells[i]["kind"], cells[i]["v"]) for i in indices]
        )
        target_rows = [
            index_row[i]
            for i in indices
            if cells[i]["region"] == 2
            and (include_tets or cells[i]["kind"] in ("prism", "pyramid"))
        ]
        frames = []
        for j, v in enumerate(vertices):
            frame = controls["frames"].get(str(int(parent[v])))
            if labels[v] != 2 or frame is None:
                continue
            center = p[rows[frame["center_vid"]]]
            t = np.asarray(frame["tangent"])
            t /= np.linalg.norm(t)
            d = p[v] - center
            radial = np.linalg.norm(d - t * (d @ t))
            plane = abs(d @ t)
            frames.append((j, center, t, abs(radial - radius), plane))
        cache = {}

        def evaluate(z):
            key = tuple(z)
            if key in cache:
                return cache[key]
            p[vertices] = start + scale * np.asarray(z).reshape(-1, 3)
            jac = np.array([minimum_jacobian(p, cells[i]["kind"], cells[i]["v"]) for i in indices])
            energy = np.full(len(indices), 1e12)
            if np.all(jac > 0):
                for kind, selected in grouped.items():
                    if selected:
                        values = amips(p, kind, np.array([cells[i]["v"] for i in selected]))
                        energy[[index_row[i] for i in selected]] = values
            geometry = []
            for j, center, t, error, plane in frames:
                d = p[vertices[j]] - center
                radial = np.linalg.norm(d - t * (d @ t))
                geometry.extend(
                    [
                        (error + 1e-9 - abs(radial - radius)) / radius,
                        (max(plane, 0.02 * radius) + 1e-9 - abs(d @ t)) / radius,
                    ]
                )
            value = (energy, jac, np.array(geometry))
            cache[key] = value
            return value

        zero = np.zeros(len(vertices) * 3)
        before = evaluate(zero)[0]
        constraints = [
            dict(type="ineq", fun=lambda z: (caps - evaluate(z)[0]) / caps),
            dict(type="ineq", fun=lambda z: evaluate(z)[1] / initial_j - 1e-6),
        ]
        if frames:
            constraints.append(dict(type="ineq", fun=lambda z: evaluate(z)[2]))
        score = lambda values: float(np.log(max(values[target_rows])))
        fit = minimize(
            lambda z: score(evaluate(z)[0]),
            zero,
            method="SLSQP",
            bounds=bounds,
            constraints=constraints,
            options=dict(maxiter=max_iterations, ftol=1e-9),
        )
        feasible = [
            (score(energy), np.array(z), energy)
            for z, (energy, jac, geometry) in cache.items()
            if np.all(jac > 0)
            and np.all(energy <= caps * (1 + 1e-8))
            and np.all((initial[indices] > 100) | (energy <= 100))
            and np.all(geometry >= -1e-8)
        ]
        best = min(feasible, key=lambda x: x[0]) if feasible else None
        if best is not None and best[0] < score(before) - 1e-6:
            _, z, after = best
            p[vertices] = start + scale * z.reshape(-1, 3)
            operations.append(
                dict(
                    vertices=vertices,
                    target_cells=sorted(group["targets"]),
                    maximum_native_rod_before=float(max(before[target_rows])),
                    maximum_native_rod_after=float(max(after[target_rows])),
                    over100_before=int((before > 100).sum()),
                    over100_after=int((after > 100).sum()),
                    maximum_displacement=float(np.linalg.norm(p[vertices] - start, axis=1).max()),
                    iterations=int(fit.nit),
                )
            )
        else:
            p[vertices] = start
            rejected.append(dict(vertices=vertices, solver_message=str(fit.message)))
        print(
            "coupled Rod quality",
            len(operations),
            "accepted",
            len(rejected),
            "rejected",
            flush=True,
        )
    result["V"] = p
    np.testing.assert_array_equal(p[sorted(fixed)], entry[sorted(fixed)])
    check = audit(p, cells)
    return result, dict(
        method="coupled native Rod prism/pyramid AMIPS with complete mixed BG stars and fixed Shell/source/axial-prism vertices",
        operations=operations,
        rejected=rejected,
        connectivity_unchanged=True,
        new_vertices=0,
        radius_vertex_errors_nonincreasing=True,
        audit=check,
    )
