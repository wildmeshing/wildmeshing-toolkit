"""Rod identity comes from the source edge mesh, independently of prism coverage."""

from collections import defaultdict
import numpy as np


def graph_ids(edges):
    graph = defaultdict(set)
    for a, b in edges:
        a, b = int(a), int(b)
        if a == b:
            raise ValueError("source rod has a zero-topology edge")
        graph[a].add(b)
        graph[b].add(a)
    remaining = set(graph)
    ids = {}
    component = 0
    while remaining:
        component += 1
        todo = [min(remaining)]
        while todo:
            v = todo.pop()
            if v in ids:
                continue
            ids[v] = component
            todo.extend(graph[v] - set(ids))
        remaining -= set(ids)
    return graph, ids


def surface_vertex_role(vertex, faces):
    link = defaultdict(set)
    for face in faces:
        if vertex not in face:
            continue
        a, b = [int(v) for v in face if v != vertex]
        link[a].add(b)
        link[b].add(a)
    if not link:
        return "off_surface"
    remaining = set(link)
    components = 0
    while remaining:
        components += 1
        todo = [min(remaining)]
        seen = set()
        while todo:
            v = todo.pop()
            if v in seen:
                continue
            seen.add(v)
            todo.extend(link[v] - seen)
        remaining -= seen
    degrees = [len(v) for v in link.values()]
    if components != 1:
        return "nonmanifold_surface_joint"
    if all(d == 2 for d in degrees):
        return "regular_surface"
    if degrees.count(1) == 2 and all(d in [1, 2] for d in degrees):
        return "surface_boundary"
    return "nonmanifold_surface_joint"


def bind_source_graph(original, prepared, frame_records, sheet_faces):
    positions = {tuple(f["center"]): int(f["parent_vid"]) for f in frame_records}
    try:
        source_vids = [positions[tuple(p)] for p in np.asarray(original["V"])]
    except KeyError as e:
        raise ValueError("the original rod vertex positions changed") from e
    edges = np.asarray(original["cells"]["edge"]["connectivity"], np.int64)
    source_edges = [[source_vids[int(a)], source_vids[int(b)]] for a, b in edges]
    graph, rod_ids = graph_ids(source_edges)
    ids = np.asarray(prepared["vertex_attributes"]["vid"]["values"]).reshape(-1)
    row = {int(v): i for i, v in enumerate(ids)}
    for i, v in enumerate(source_vids):
        if not np.array_equal(np.asarray(prepared["V"])[row[v]], np.asarray(original["V"])[i]):
            raise ValueError("an original rod vertex moved")
    roles = {v: surface_vertex_role(row[v], sheet_faces) for v in graph}
    joints = [v for v in graph if len(graph[v]) > 2 or roles[v] == "nonmanifold_surface_joint"]
    surface_edges = {
        tuple(sorted((int(ids[f[j]]), int(ids[f[(j + 1) % 3]]))))
        for f in sheet_faces
        for j in range(3)
    }
    edge_on_surface = [tuple(sorted(e)) in surface_edges for e in source_edges]
    incident_roles = defaultdict(set)
    for e, on_surface in zip(source_edges, edge_on_surface):
        for v in e:
            incident_roles[v].add(on_surface)
    transitions = [v for v in graph if incident_roles[v] == {False, True}]
    joints = sorted(set(joints) | set(transitions))
    endpoints = [v for v in graph if len(graph[v]) == 1]
    return dict(
        source_rod_edges=source_edges,
        source_rod_vertex_vids=source_vids,
        source_rod_edge_ids=list(range(len(edges))),
        source_vertex_rod_ids={str(v): r for v, r in rod_ids.items()},
        source_edge_rod_ids=[rod_ids[a] for a, b in source_edges],
        rod_component_count=len(set(rod_ids.values())),
        joint_vids=sorted(joints),
        endpoint_vids=sorted(endpoints),
        surface_vertex_roles={str(k): v for k, v in roles.items()},
        surface_to_free_rod_joint_vids=transitions,
        source_edge_on_surface=edge_on_surface,
        original_input_vertices_unchanged=True,
        original_input_edges_unchanged=True,
    )
