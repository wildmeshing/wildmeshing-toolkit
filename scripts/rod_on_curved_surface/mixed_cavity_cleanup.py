"""Retriangulate actual tetrahedral stars while preserving all native cells."""

from collections import defaultdict
import copy
from itertools import combinations

import numpy as np

from native import amips, audit, from_mesh, to_mesh


def improve_tet_stars(mesh):
    """Retriangulate actual homogeneous stars, keeping all native cells fixed."""
    from cap_cavity_remesh import remove_interior_tet_edge

    points, cells = from_mesh(mesh)
    original = copy.deepcopy(cells)
    labels = np.asarray(mesh["vertex_attributes"]["labels"]["values"]).reshape(-1)
    operations = []
    rejected = []
    failed = set()
    while True:
        indices = [
            i for i, c in enumerate(cells) if c["kind"] == "tetrahedron" and c["region"] == 2
        ]
        if not indices:
            break
        values = amips(points, "tetrahedron", np.array([cells[i]["v"] for i in indices]))
        energies = dict(zip(indices, values))
        bad = {i for i, v in energies.items() if v > 100}
        candidates = {
            tuple(sorted(e))
            for i in bad
            for e in combinations(cells[i]["v"], 2)
            if not all(labels[v] == 1 for v in e)
        }
        stars = defaultdict(set)
        for i, c in enumerate(cells):
            for v in c["v"]:
                stars[v].add(i)
        accepted = False
        for edge in sorted(candidates):
            selected = stars[edge[0]] & stars[edge[1]]
            if any(cells[i]["kind"] != "tetrahedron" or cells[i]["region"] != 2 for i in selected):
                continue
            parents = [cells[i] for i in sorted(selected)]
            key = (edge, tuple(tuple(c["v"]) for c in parents))
            if key in failed:
                continue
            try:
                children = remove_interior_tet_edge(points, parents, edge)
                before = np.array([energies[i] for i in selected])
                after = amips(points, "tetrahedron", np.array([c["v"] for c in children]))
                if (
                    after.max() >= before.max() * (1 - 1e-6)
                    or (after > 100).sum() > (before > 100).sum()
                ):
                    raise ValueError("tet_star_quality_did_not_improve")
                check = audit(points, children, parents)
            except ValueError as error:
                failed.add(key)
                rejected.append(dict(edge=list(edge), reason=str(error).split(":")[0]))
                continue
            cells = [c for i, c in enumerate(cells) if i not in selected] + children
            operations.append(
                dict(
                    edge=list(edge),
                    source_tets=len(parents),
                    new_tets=len(children),
                    maximum_before=float(before.max()),
                    maximum_after=float(after.max()),
                    over100_before=int((before > 100).sum()),
                    over100_after=int((after > 100).sum()),
                    relative_volume_difference=check["relative_volume_difference"],
                )
            )
            accepted = True
            break
        if not accepted:
            break
    result = to_mesh(points, cells, copy.deepcopy(mesh["vertex_attributes"]))
    check = audit(points, cells, original)
    return result, dict(
        method="positive closed-link tet-star retriangulation with every actual prism/pyramid and material interface fixed",
        operations=operations,
        rejected=rejected,
        new_vertices=0,
        all_vertex_coordinates_unchanged=True,
        audit=check,
    )
