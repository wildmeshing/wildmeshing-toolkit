"""Measure native shell-prism coverage on the actual carried 2D rod strip."""

from collections import Counter
from pathlib import Path

import numpy as np
import wildmeshing as wm

from native import from_mesh, owners
from pipeline_input import selected, save


def audit_strip(folder, mesh_name="shell_prisms.msh", output="inward_strip_shell_audit.json"):
    folder = Path(folder)
    seed = wm.read_mesh(str(folder / "seed/surface_rod_seed.msh"))
    labels = np.asarray(seed["vertex_attributes"]["labels"]["values"]).reshape(-1)
    strip = [t for t in selected(seed, "triangle", "sheet") if np.all(np.isin(labels[t], [1, 2]))]
    mesh = wm.read_mesh(str(folder / mesh_name))
    p, cells = from_mesh(mesh)
    positions = {tuple(q): i for i, q in enumerate(p)}
    face_owners = owners(cells)
    records = []
    for t in strip:
        if any(tuple(seed["V"][i]) not in positions for i in t):
            raise ValueError("a carried 2D strip vertex is missing or moved in the shell stage")
        face = tuple(sorted(positions[tuple(seed["V"][i])] for i in t))
        adjacent = [
            dict(cell=i, kind=cells[i]["kind"], region=cells[i]["region"])
            for i, _ in face_owners.get(face, [])
        ]
        records.append(
            dict(
                source_triangle=list(map(int, t)),
                prism_sides=sum(c["kind"] == "prism" for c in adjacent),
                owners=adjacent,
            )
        )
    counts = Counter(r["prism_sides"] for r in records)
    report = dict(
        method="exact carried 2D strip triangles matched to actual native cell faces",
        input_mesh=mesh_name,
        strip_triangles=len(strip),
        prism_sides=dict(counts),
        triangles_with_two_shell_prisms=counts[2],
        triangles_without_shell_prisms=counts[0],
        source_sheet_points_unchanged=True,
        triangles=records,
    )
    save(folder / output, report)
    return report
