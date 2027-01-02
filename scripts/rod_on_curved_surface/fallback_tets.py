"""Record actual retained rod tetrahedra for later radius/quality work."""

import json
from pathlib import Path

import numpy as np


def record(out, model, controls):
    ids = np.asarray(model["vertex_attributes"]["vid"]["values"]).reshape(-1)
    labels = np.asarray(model["vertex_attributes"]["labels"]["values"]).reshape(-1)
    corr = np.asarray(model["vertex_attributes"]["corr_input_vid"]["values"]).reshape(-1)
    parents = {
        int(ids[i]): int(ids[i]) if labels[i] == 1 else int(corr[i]) for i in range(len(ids))
    }
    if "rod_center_vid" in model["vertex_attributes"]:
        centers = np.asarray(model["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
        parents = {int(v): int(c) for v, c in zip(ids, centers)}
    edges = [set(map(int, e)) for e in controls["source_rod_edges"]]
    joints = set(controls["joint_vids"])
    records = []
    for kind, block in model["cells"].items():
        regions = np.asarray(block["attributes"]["region"]["values"]).reshape(-1)
        flags = ((regions == 2) & (kind == "tetrahedron")).astype(np.int64)
        block["attributes"]["rod_fallback_tet"] = dict(values=flags)
        if kind != "tetrahedron":
            continue
        for cell, flag in zip(block["connectivity"], flags):
            if not flag:
                continue
            vertices = sorted(int(ids[v]) for v in cell)
            source = {parents[v] for v in vertices if parents[v] >= 0}
            records.append(
                dict(
                    vertex_vids=vertices,
                    source_parent_vids=sorted(source),
                    incident_source_edges=[i for i, e in enumerate(edges) if e <= source],
                    touches_source_joint=bool(source & joints),
                )
            )
    result = dict(
        method="actual region-2 tetrahedra; identity is the sorted tuple of vertex VIDs",
        source_edge_association="exact radial parent incidence, without nearest assignment",
        count=len(records),
        tets=records,
    )
    Path(out, "retained_rod_tets.json").write_text(json.dumps(result, indent=2) + "\n")
    return result
