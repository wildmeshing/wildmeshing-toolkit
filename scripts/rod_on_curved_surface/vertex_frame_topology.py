"""Orient surface-constrained vertex rings along the unchanged source graph."""

import copy
from collections import defaultdict

import numpy as np


def orient_frames(mesh, controls):
    result = copy.deepcopy(controls)
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    row = {int(v): i for i, v in enumerate(ids)}
    p = np.asarray(mesh["V"])
    neighbors = defaultdict(set)
    for a, b in controls["source_rod_edges"]:
        neighbors[a].add(b)
        neighbors[b].add(a)
    unused = {tuple(sorted((a, b))) for a, b in controls["source_rod_edges"]}
    paths = []
    while unused:
        endpoints = sorted(v for e in unused for v in e if len(neighbors[v]) != 2)
        start = endpoints[0] if endpoints else min(v for e in unused for v in e)
        path = [start]
        current = start
        while True:
            next_vertices = sorted(
                v for v in neighbors[current] if tuple(sorted((current, v))) in unused
            )
            if not next_vertices:
                break
            nxt = next_vertices[0]
            unused.remove(tuple(sorted((current, nxt))))
            path.append(nxt)
            if nxt == start or len(neighbors[nxt]) != 2:
                break
            current = nxt
        paths.append(path)
    reversed_frames = []
    for path in paths:
        closed = path[-1] == path[0]
        vertices = path[:-1] if closed else path
        for j, key in enumerate(vertices):
            f = result["frames"].get(str(key))
            if f is None or len(neighbors[key]) != 2:
                continue
            if not closed and j in [0, len(vertices) - 1]:
                continue
            previous = vertices[(j - 1) % len(vertices)]
            following = vertices[(j + 1) % len(vertices)]
            tangent = p[row[following]] - p[row[previous]]
            tangent /= np.linalg.norm(tangent)
            old = np.asarray(f["tangent"])
            if tangent @ old < 0:
                if f.get("cycle"):
                    f["ring_vids"] = [f["ring_vids"][0], *f["ring_vids"][:0:-1]]
                reversed_frames.append(key)
            f["tangent"] = tangent.tolist()
            if f["anchor_vids"]:
                u = p[row[f["anchor_vids"][0]]] - p[row[key]]
                u -= tangent * (u @ tangent)
                u /= np.linalg.norm(u)
                f["normal"] = np.cross(tangent, u).tolist()
    return result, dict(
        method="source-graph traversal orients vertex tangents and ring winding; fixed first anchor unchanged",
        edge_frames_used=False,
        paths=paths,
        reversed_frames=reversed_frames,
        source_rod_edges_unchanged=result["source_rod_edges"] == controls["source_rod_edges"],
    )
