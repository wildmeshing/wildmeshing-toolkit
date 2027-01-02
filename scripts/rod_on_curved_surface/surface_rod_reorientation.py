"""Material and radial-frame handoff for shell-first surface-rod reorientation."""

from itertools import combinations
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm

from native import from_mesh, to_mesh
from pipeline_input import save, verify_source
from reconstruct import build_frames
from rod_display import annotate


def classify_shell(out, seed):
    out = Path(out)
    mesh = wm.read_mesh(str(out / "shell_prisms.msh"))
    p, cells = from_mesh(mesh)
    preparation, frames, source_parent, faces = build_frames(out, mesh, p)
    source = wm.read_mesh(str(out / "rod.msh"))
    positions = {tuple(q): i for i, q in enumerate(p)}
    centers = {positions[tuple(q)] for q in source["V"]}
    labels = np.asarray(mesh["vertex_attributes"]["labels"]["values"]).reshape(-1)
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    corr = np.asarray(mesh["vertex_attributes"]["corr_input_vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    # A strip simplex is selected by exact carried 2D parents on source rods.
    band = [f for f in faces if all(v in source_parent for v in f)]
    closure = {frozenset(sub) for f in band for n in [1, 2, 3] for sub in combinations(f, n)}
    for c in cells:
        if c["region"] == 3:
            c["part"] = 4
            continue
        roots = {v if labels[v] == 1 else rows.get(int(corr[v]), -1) for v in c["v"]}
        roots.discard(-1)
        rod = bool(roots & centers) or bool(roots and frozenset(roots) in closure)
        c["region"] = 2 if rod else 1
        c["part"] = 3 if rod and c["kind"] == "tetrahedron" else 0
    result = to_mesh(p, cells, mesh["vertex_attributes"])
    wm.write_mesh(str(out / "shell_materials.msh"), result)
    verify_source(result, source, 2)
    save(
        out / "material_handoff_report.json",
        dict(
            method="exact prepared strip closure and source-curve stars",
            strip_faces=len(band),
            source_graph_preserved=True,
        ),
    )
    return result


def tag_model(model, controls):
    ids = np.asarray(model["vertex_attributes"]["vid"]["values"]).reshape(-1)
    joints = set(controls["joint_vids"])
    rids = {}
    jids = {}
    for kind, b in model["cells"].items():
        r = np.asarray(b["attributes"]["region"]["values"]).reshape(-1)
        part = np.asarray(b["attributes"]["surface_rod_part"]["values"]).reshape(-1)
        rids[kind] = (r == 2).astype(np.int64)
        jids[kind] = np.array(
            [
                int(rr == 2 and bool(set(int(ids[v]) for v in t) & joints))
                for t, rr in zip(b["connectivity"], r)
            ],
            np.int64,
        )
        free = [set(e) for e in controls.get("free_rod_edges", [])]
        existing = (
            np.asarray(
                b["attributes"].get("axial_rod_prism", dict(values=np.zeros(len(r))))["values"]
            )
            .reshape(-1)
            .astype(np.int64)
        )
        existing = existing | np.array(
            [
                int(kind == "prism" and any(e <= set(int(ids[v]) for v in t) for e in free))
                for t in b["connectivity"]
            ],
            np.int64,
        )
        b["attributes"]["axial_rod_prism"] = dict(
            values=((kind == "prism") & (r == 2) & ((part == 1) | (existing == 1))).astype(np.int64)
        )
    model = annotate(model, rids, jids)
    model["vertex_attributes"]["joint_vertex"] = dict(
        values=np.array([int(v) in joints for v in ids], np.int64)
    )
    return model


def radial_handoff(out, seed):
    out = Path(out)
    state = json.loads((out / "reconstruction_state.json").read_text())
    mesh = wm.read_mesh(str(out / "surface_rod_reconstructed.msh"))
    p, cells = from_mesh(mesh)
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    positions = {tuple(q): i for i, q in enumerate(p)}
    prepared = wm.read_mesh(str(out / "surface_prepared.msh"))
    pi = np.asarray(prepared["vertex_attributes"]["vid"]["values"]).reshape(-1)
    pr = {int(v): i for i, v in enumerate(pi)}
    mapping = {
        int(v): int(ids[positions[tuple(prepared["V"][i])]])
        for v, i in pr.items()
        if tuple(prepared["V"][i]) in positions
    }
    controls = {
        k: v
        for k, v in seed.items()
        if k not in ["frames", "source_sha256", "audit", "regular_paths"]
    }
    for key in [
        "joint_vids",
        "endpoint_vids",
        "stop_vids",
        "fixed_sheet_vids",
        "centerline_vids",
        "source_rod_vertex_vids",
        "surface_to_free_rod_joint_vids",
    ]:
        if key in controls:
            controls[key] = [mapping[v] for v in controls[key]]
    for key in ["source_rod_edges", "free_rod_edges"]:
        if key in controls:
            controls[key] = [[mapping[a], mapping[b]] for a, b in controls[key]]
    controls["source_vertex_rod_ids"] = {
        str(mapping[int(k)]): v for k, v in seed["source_vertex_rod_ids"].items()
    }
    frames = {int(k): v for k, v in state["frames"].items()}
    source_parent = {int(k): v for k, v in state["source_parent"].items()}
    input_parent = {int(k): v for k, v in state["input_parent"].items()}
    labels = np.asarray(mesh["vertex_attributes"]["labels"]["values"]).reshape(-1)
    corr = np.asarray(mesh["vertex_attributes"]["corr_input_vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    for old, role in seed["surface_vertex_roles"].items():
        if role != "off_surface" or int(old) in seed["joint_vids"]:
            continue
        vid = mapping[int(old)]
        center = rows[vid]
        neighbors = [
            rows[b if a == vid else a] for a, b in controls["source_rod_edges"] if vid in (a, b)
        ]
        candidates = np.flatnonzero((labels == 2) & (corr == vid))
        if len(candidates) < 3:
            continue
        tangent = (
            p[neighbors[-1]] - p[center]
            if len(neighbors) == 1
            else p[neighbors[-1]] - p[neighbors[0]]
        )
        tangent /= np.linalg.norm(tangent)
        delta = p[candidates] - p[center]
        delta -= np.outer(delta @ tangent, tangent)
        unit = delta / np.maximum(np.linalg.norm(delta, axis=1)[:, None], 1e-30)
        a = int(candidates[0])
        b = int(candidates[np.argmin(unit @ unit[0])])
        normal = np.cross(tangent, unit[0])
        normal /= np.linalg.norm(normal)
        key = min([0, *frames]) - 1
        frames[key] = dict(
            center=center,
            anchors=[a, b],
            tangent=tangent.tolist(),
            normal=normal.tolist(),
            original_center=p[center].tolist(),
            joint=False,
            free_rod=True,
        )
        source_parent[center] = key
    state["frames"] = frames
    state["source_parent"] = {str(k): v for k, v in source_parent.items()}
    assignment = {
        v: source_parent[root]
        for v, root in input_parent.items()
        if root in source_parent and source_parent[root] in frames
    }
    centers = np.full(len(ids), -1, np.int64)
    for v, key in assignment.items():
        centers[v] = ids[frames[key]["center"]]
    # Retain the joint parent as well, although it has no regular radial frame.
    prep = json.loads((out / "surface_prepare_report.json").read_text())
    center_rows = {f["parent_row"]: positions[tuple(f["center"])] for f in prep["frames"]}
    for key, f in frames.items():
        center_rows[key] = f["center"]
    for v, root in input_parent.items():
        if root in source_parent:
            centers[v] = ids[center_rows[source_parent[root]]]
    for e in controls["source_rod_edges"]:
        for v in e:
            centers[np.flatnonzero(ids == v)[0]] = v
    mesh["vertex_attributes"]["rod_center_vid"] = dict(values=centers)
    controls["frames"] = {
        str(int(ids[f["center"]])): dict(
            f,
            center_vid=int(ids[f["center"]]),
            anchor_vids=[int(ids[v]) for v in f["anchors"]],
            cycle=False,
        )
        for f in frames.values()
    }
    save(out / "prism_controls.json", controls)
    mesh = tag_model(mesh, controls)
    wm.write_mesh(str(out / "model_reoriented.msh"), mesh)
    # Keep the state cells' station lineage for conforming prism splits.
    state["immutable_vertices"] = []
    save(out / "radial_state.json", state)
    return mesh, state, assignment, controls
