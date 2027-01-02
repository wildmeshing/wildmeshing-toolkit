"""Hand a bijective sheet offset to the 3D rod stage without losing its anchors."""

from collections import defaultdict
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm

from degree_alignment import rod_paths
from native import audit, from_mesh
from rod_identity import bind_source_graph, graph_ids


def make_seed(source, out):
    source = Path(source).resolve()
    out = Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    preparation = json.loads((source / "surface_prepare_report.json").read_text())
    regular = [f for f in preparation["frames"] if not f["joint"]]
    if not regular or any(not f.get("bijective", f["bijective_two_sides"]) for f in regular):
        raise ValueError("the 3D rod seed requires bijective surface frames")
    prepared = wm.read_mesh(str(source / "surface_prepared.msh"))
    raw = wm.read_mesh(str(source / "surface_prepare_input.msh"))
    ids = np.asarray(prepared["vertex_attributes"]["vid"]["values"]).reshape(-1).astype(np.int64)
    row = {int(v): i for i, v in enumerate(ids)}
    raw_ids = np.asarray(raw["vertex_attributes"]["vid"]["values"]).reshape(-1).astype(np.int64)
    raw_corr = (
        np.asarray(raw["vertex_attributes"]["corr_input_vid"]["values"])
        .reshape(-1)
        .astype(np.int64)
    )
    correspondence = dict(zip(map(int, raw_ids), map(int, raw_corr)))
    active = set(map(int, np.asarray(prepared["cells"]["tetrahedron"]["connectivity"]).ravel()))
    sheet_block = prepared["cells"]["triangle"]
    tags = sheet_block["attributes"]["tags"]
    values = np.asarray(tags["values"])
    sheet_faces = np.asarray(sheet_block["connectivity"])[
        values[:, tags["labels"].index("sheet")] != 0
    ]
    on_sheet = set(map(int, sheet_faces.ravel()))
    corr = np.full(len(ids), -1, np.int64)
    labels = np.zeros(len(ids), np.int64)
    for v in active:
        parent = correspondence[int(ids[v])]
        if parent >= 0:
            if v not in on_sheet:
                raise ValueError("a carried 2D offset vertex left the sheet")
            corr[v] = parent
            labels[v] = 2
    original = wm.read_mesh(str(source / "rod.msh"))
    records = copy.deepcopy(preparation["frames"])
    positions = {tuple(f["center"]) for f in records}
    prepared_rows = {tuple(p): i for i, p in enumerate(prepared["V"])}
    original_graph, _ = graph_ids(original["cells"]["edge"]["connectivity"])
    for i, point in enumerate(original["V"]):
        if tuple(point) in positions:
            continue
        if tuple(point) not in prepared_rows:
            raise ValueError("an original free-rod point moved")
        v = prepared_rows[tuple(point)]
        if v in on_sheet:
            raise ValueError("missing surface frame")
        records.append(
            dict(
                parent_row=-i - 1,
                parent_vid=int(ids[v]),
                center=point.tolist(),
                joint=len(original_graph[i]) != 2,
                free_rod=True,
                original_vertex=i,
                bijective_two_sides=False,
                sides=[],
            )
        )
    by_key = {f["parent_row"]: f for f in records}
    neighbors = defaultdict(set)
    for a, b in preparation["source_rod_edges"]:
        neighbors[a].add(b)
        neighbors[b].add(a)
    frames = {}
    joint_ids = []
    for key, f in by_key.items():
        center = row[int(f["parent_vid"])]
        np.testing.assert_array_equal(prepared["V"][center], f["center"])
        if center not in active:
            raise ValueError("centerline vertex is inactive")
        labels[center] = 1
        if f["joint"]:
            joint_ids.append(int(ids[center]))
            continue
        if f.get("free_rod"):
            a, b = sorted(original_graph[f["original_vertex"]])
            tangent = np.asarray(original["V"])[b] - np.asarray(original["V"])[a]
            tangent /= np.linalg.norm(tangent)
            u = np.eye(3)[np.argmin(np.abs(tangent))]
            u -= tangent * (u @ tangent)
            u /= np.linalg.norm(u)
            frames[int(f["parent_vid"])] = dict(
                center=center,
                center_vid=int(f["parent_vid"]),
                anchors=[],
                anchor_vids=[],
                surface_degree=0,
                tangent=tangent.tolist(),
                normal=np.cross(tangent, u).tolist(),
                free_rod=True,
                joint=False,
            )
            continue
        anchor_ids = [int(s["vertices"][0]["vid"]) for s in f["sides"]]
        anchors = [row[v] for v in anchor_ids]
        if any(v not in active or corr[v] != f["parent_vid"] for v in anchors):
            raise ValueError("surface anchor lost its original center correspondence")
        a, b = sorted(neighbors[key])
        tangent = np.asarray(by_key[b]["center"]) - np.asarray(by_key[a]["center"])
        tangent /= np.linalg.norm(tangent)
        delta = np.asarray(prepared["V"])[anchors] - prepared["V"][center]
        projected = delta - np.outer(delta @ tangent, tangent)
        lengths = np.linalg.norm(projected, axis=1)
        if np.min(lengths) <= 1e-12:
            raise ValueError("surface anchor has no frame-plane direction")
        directions = projected / lengths[:, None]
        normal = np.cross(tangent, directions[0])
        normal /= np.linalg.norm(normal)
        angle = (
            float(np.arctan2(directions[1] @ normal, directions[1] @ directions[0]) % (2 * np.pi))
            if len(anchors) == 2
            else 2 * np.pi
        )
        frames[int(f["parent_vid"])] = dict(
            center=center,
            center_vid=int(f["parent_vid"]),
            anchors=anchors,
            anchor_vids=anchor_ids,
            surface_degree=len(anchors),
            tangent=tangent.tolist(),
            fixed_directions=directions.tolist(),
            fixed_angles_radians=[0.0, angle] if len(anchors) == 2 else [0.0],
            surface_arc_angles_radians=[angle, 2 * np.pi - angle]
            if len(anchors) == 2
            else [2 * np.pi],
            anchor_positions=np.asarray(prepared["V"])[anchors].tolist(),
            anchor_plane_deviation=(delta @ tangent).tolist(),
            normal=normal.tolist(),
            joint=False,
        )
    # Keep ids and the original ambient cells. The 3D march reads this carried
    # correspondence instead of cutting the two already-completed sheet rays.
    seed = copy.deepcopy(prepared)
    seed["vertex_attributes"]["corr_input_vid"] = dict(values=corr)
    seed["vertex_attributes"]["labels"] = dict(values=labels)
    wm.write_mesh(str(out / "surface_rod_seed.msh"), seed)
    reread = wm.read_mesh(str(out / "surface_rod_seed.msh"))
    p, c = from_mesh(reread)
    check = audit(p, c)
    np.testing.assert_array_equal(p, prepared["V"])
    np.testing.assert_array_equal(
        reread["cells"]["tetrahedron"]["connectivity"],
        prepared["cells"]["tetrahedron"]["connectivity"],
    )
    source_edges = [
        [int(by_key[a]["parent_vid"]), int(by_key[b]["parent_vid"])]
        for a, b in preparation["source_rod_edges"]
    ]
    identity = bind_source_graph(original, prepared, records, sheet_faces)
    # The embedded subset is a topological role of the original graph, not a
    # fixture-supplied auxiliary curve. Keep the full original graph intact.
    source_rows = [prepared_rows[tuple(p)] for p in original["V"]]
    surface_edges = {
        tuple(sorted((int(f[j]), int(f[(j + 1) % 3])))) for f in sheet_faces for j in range(3)
    }
    edge_block = original["cells"]["edge"]
    keep = np.asarray(
        [
            tuple(sorted((source_rows[int(a)], source_rows[int(b)]))) in surface_edges
            for a, b in edge_block["connectivity"]
        ]
    )
    surface_original = copy.deepcopy(original)
    surface_original["cells"]["edge"]["connectivity"] = np.asarray(edge_block["connectivity"])[keep]
    for attr in surface_original["cells"]["edge"].get("attributes", {}).values():
        attr["values"] = np.asarray(attr["values"])[keep]
    surface_identity = bind_source_graph(surface_original, prepared, records, sheet_faces)
    if {tuple(sorted(e)) for e in surface_identity["source_rod_edges"]} != {
        tuple(sorted(e)) for e in source_edges
    }:
        raise ValueError("the original rod edge mesh was changed by surface preparation")
    source_edges = identity["source_rod_edges"]
    report = dict(
        method="carry bijective sheet anchors and fixed directions into vertex frames for the 3D rod stage",
        rod_radius=json.loads((source / "surface_prepare_config.json").read_text())["radius"]
        if (source / "surface_prepare_config.json").exists()
        else 0.1,
        source=str(source),
        source_sha256={
            name: hashlib.sha256((source / name).read_bytes()).hexdigest()
            for name in [
                "surface_prepared.msh",
                "surface_prepare_input.msh",
                "surface_prepare_report.json",
            ]
        },
        frames=frames,
        source_rod_edges=source_edges,
        joint_vids=identity["joint_vids"],
        endpoint_vids=identity["endpoint_vids"],
        stop_vids=joint_ids,
        regular_paths=rod_paths(frames, source_edges),
        frame_count=len(frames),
        carried_surface_offset_vertices=int(np.count_nonzero(corr >= 0)),
        fixed_sheet_vids=[int(ids[v]) for v in sorted(on_sheet)],
        centerline_vids=identity["source_rod_vertex_vids"],
        original_vertices_unchanged=True,
        ambient_tet_connectivity_unchanged=True,
        fixed_surface_directions_per_regular_frame=sorted(
            {f["surface_degree"] for f in frames.values() if not f.get("free_rod")}
        ),
        edge_frames_used=False,
        audit=check,
    )
    report["free_rod_edges"] = [
        e
        for e in identity["source_rod_edges"]
        if tuple(sorted(e)) not in {tuple(sorted(f)) for f in surface_identity["source_rod_edges"]}
    ]
    report["free_rod_mode"] = (
        "ordinary vertex rings without surface anchors; native prism layers with joint/end fallbacks"
        if report["free_rod_edges"]
        else None
    )
    report["free_regular_frames"] = sum(f.get("free_rod", False) for f in frames.values())
    report.update(identity)
    frames = {k: f for k, f in frames.items() if k not in set(identity["joint_vids"])}
    report["frames"] = frames
    report["frame_count"] = len(frames)
    counts = sorted({len(f["anchor_vids"]) for f in frames.values() if not f.get("free_rod")})
    report["fixed_surface_directions_per_regular_frame"] = counts[0] if len(counts) == 1 else counts
    for key, frame in frames.items():
        frame["rod_id"] = identity["source_vertex_rod_ids"][str(key)]
    original["vertex_attributes"] = dict(
        source_vid=dict(values=np.asarray(identity["source_rod_vertex_vids"], np.int64)),
        is_joint=dict(
            values=np.asarray(
                [v in identity["joint_vids"] for v in identity["source_rod_vertex_vids"]], np.int64
            )
        ),
    )
    original["cells"]["edge"].setdefault("attributes", {})["rod_id"] = dict(
        values=np.asarray(identity["source_edge_rod_ids"], np.int64)
    )
    wm.write_mesh(str(out / "original_rod_graph.msh"), original)
    (out / "surface_rod_seed.json").write_text(json.dumps(report, indent=2) + "\n")
    return seed, report
