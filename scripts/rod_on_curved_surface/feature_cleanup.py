"""Restore original curve edges after conforming embedding inserts degree-two nodes."""

from collections import defaultdict
import copy
import numpy as np

from native import from_mesh, audit, amips
from surface_collapse import carrier_geometry_compatible, contract_star


def restore_source_curve(mesh, source_curve, tag="rod"):
    from scipy.spatial import cKDTree

    points, cells = from_mesh(mesh)
    if any(c["kind"] != "tetrahedron" for c in cells):
        raise ValueError("curve embedding cleanup needs a tetrahedral ambient mesh")
    distances, pins = cKDTree(points).query(source_curve["V"])
    if distances.max() > 1e-10:
        raise ValueError("an original curve vertex moved during embedding")
    pins = set(map(int, pins))
    original_cells = copy.deepcopy(cells)
    parents = np.arange(len(points))
    faces = np.asarray(mesh["cells"]["triangle"]["connectivity"])
    face_rows = np.arange(len(faces))
    ops = []
    edges = mesh["cells"]["edge"]
    bits = np.asarray(edges["attributes"]["tags"]["values"])
    selected = np.asarray(edges["connectivity"])[
        bits[:, edges["attributes"]["tags"]["labels"].index(tag)] != 0
    ]
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1).astype(np.int64)

    def root(v):
        while parents[v] != v:
            v = int(parents[v])
        return v

    while True:
        graph = defaultdict(set)
        for a, b in selected:
            a, b = root(int(a)), root(int(b))
            if a != b:
                graph[a].add(b)
                graph[b].add(a)
        extras = set(graph) - pins
        if not extras:
            break
        options = []
        for a in sorted(extras):
            if len(graph[a]) != 2:
                raise ValueError("embedding added a curve branch rather than a redundant station")
            u, v = sorted(graph[a])
            direction = points[v] - points[u]
            if np.linalg.norm(np.cross(points[a] - points[u], direction)) > 1e-10 * np.linalg.norm(
                direction
            ):
                raise ValueError("extra curve point is not on the original polyline")
            for b in [u, v]:
                try:
                    carrier_geometry_compatible(points, faces, a, b, 1e-8)
                    proposed, ff, fr, incident, changed = contract_star(points, cells, faces, a, b)
                    check = audit(points, proposed, cells)
                    energy = (
                        amips(points, "tetrahedron", [c["v"] for c in changed])
                        if changed
                        else np.array([0.0])
                    )
                    options.append((float(energy.max()), a, b, proposed, ff, fr, check))
                except ValueError:
                    continue
        if not options:
            raise ValueError("no valid conforming contraction restores the original curve graph")
        quality, a, b, proposed, ff, fr, check = min(options, key=lambda x: x[:3])
        ops.append(
            dict(
                removed_vid=int(ids[a]),
                survivor_vid=int(ids[b]),
                removed_tets=len(cells) - len(proposed),
                maximum_changed_tet_amips=quality,
            )
        )
        parents[a] = b
        cells = proposed
        faces = ff
        face_rows = face_rows[fr]
    result = copy.deepcopy(mesh)
    result["cells"]["triangle"]["connectivity"] = faces
    for attr in result["cells"]["triangle"]["attributes"].values():
        attr["values"] = np.asarray(attr["values"])[face_rows]
    result["cells"]["tetrahedron"]["connectivity"] = np.asarray([c["v"] for c in cells], np.int64)
    for attr in result["cells"]["tetrahedron"]["attributes"].values():
        attr["values"] = np.asarray(attr["values"])[[c["source"][0] for c in cells]]
    for kind in ["edge", "point"]:
        if kind not in result["cells"]:
            continue
        old = mesh["cells"][kind]
        unique = {}
        groups = []
        connectivity = []
        for i, f in enumerate(old["connectivity"]):
            mapped = tuple(root(int(v)) for v in f)
            if len(set(mapped)) != len(mapped):
                continue
            key = tuple(sorted(mapped))
            if key not in unique:
                unique[key] = len(groups)
                groups.append([])
                connectivity.append(mapped)
            groups[unique[key]].append(i)
        result["cells"][kind]["connectivity"] = np.asarray(connectivity, np.int64)
        for name, attr in result["cells"][kind]["attributes"].items():
            values = np.asarray(old["attributes"][name]["values"])
            attr["values"] = np.asarray(
                [
                    np.bitwise_or.reduce(values[g], axis=0) if name == "tags" else values[g[0]]
                    for g in groups
                ]
            )
    edge_bits = result["cells"]["edge"]["attributes"]["tags"]
    values = np.asarray(edge_bits["values"])
    actual = {
        tuple(sorted(f))
        for f in result["cells"]["edge"]["connectivity"][
            values[:, edge_bits["labels"].index(tag)] != 0
        ]
    }
    lookup = {tuple(v): i for i, v in enumerate(points)}
    source_rows = [lookup[tuple(v)] for v in source_curve["V"]]
    expected = {
        tuple(sorted([source_rows[int(a)], source_rows[int(b)]]))
        for a, b in source_curve["cells"]["edge"]["connectivity"]
    }
    if actual != expected:
        raise ValueError("restored input curve graph differs from the original")
    # The native reader compacts inactive vertices. Compact here as well so
    # subsequent sheet-march checks compare the same row space on both sides.
    used = np.unique(
        np.concatenate(
            [np.asarray(b["connectivity"]).reshape(-1) for b in result["cells"].values()]
        )
    )
    remap = np.full(len(points), -1, np.int64)
    remap[used] = np.arange(len(used))
    result["V"] = points[used]
    for block in result["cells"].values():
        block["connectivity"] = remap[np.asarray(block["connectivity"])]
    for attr in result["vertex_attributes"].values():
        attr["values"] = np.asarray(attr["values"])[used]
    return result, dict(
        method="full-star contractions of embedding-only collinear degree-two curve nodes",
        operations=ops,
        original_curve_vertices=len(source_curve["V"]),
        original_curve_edges=len(expected),
        source_graph_exactly_preserved=True,
        all_positions_unchanged=True,
        compacted_unused_vertices=len(points) - len(used),
        audit=audit(points, cells, original_cells),
    )
