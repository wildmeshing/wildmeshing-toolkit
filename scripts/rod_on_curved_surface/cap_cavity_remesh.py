"""Retriangulate actual tetrahedral interface stars without adding vertices."""

from collections import defaultdict

import numpy as np

from native import amips, minimum_jacobian


def flip_tet_star(points, cells, edge, ends):
    """Native open-link polygon DP, applied to one homogeneous material star."""
    if not cells or any(c["kind"] != "tetrahedron" for c in cells):
        raise ValueError("non_tetrahedral_interface_star")
    if len({c["region"] for c in cells}) != 1:
        raise ValueError("mixed_material_interface_star")
    graph = defaultdict(set)
    for c in cells:
        other = [v for v in c["v"] if v not in edge]
        if len(other) != 2:
            raise ValueError("invalid_interface_star_edge")
        a, b = other
        graph[a].add(b)
        graph[b].add(a)
    if {v for v, ns in graph.items() if len(ns) == 1} != set(ends) or any(
        len(ns) > 2 for ns in graph.values()
    ):
        raise ValueError("interface_star_link_not_a_path")
    path = [ends[0]]
    previous = None
    current = ends[0]
    while current != ends[1]:
        neighbors = graph[current] - ({previous} if previous is not None else set())
        if len(neighbors) != 1:
            raise ValueError("disconnected_interface_star_link")
        nxt = next(iter(neighbors))
        path.append(nxt)
        previous, current = current, nxt
        if len(path) > len(graph):
            raise ValueError("cyclic_interface_star_link")
    if len(path) != len(graph):
        raise ValueError("disconnected_interface_star_link")
    if minimum_jacobian(points, "tetrahedron", [*edge, *path[:2]]) < 0:
        path.reverse()
    if any(
        minimum_jacobian(points, "tetrahedron", [*edge, a, b]) <= 0 for a, b in zip(path, path[1:])
    ):
        raise ValueError("inconsistent_interface_star_link")
    count = len(path)
    dp = {(j, j + 1): (0.0, []) for j in range(count - 1)}
    for width in range(2, count):
        for i in range(count - width):
            j = i + width
            best = None
            for k in range(i + 1, j):
                if (i, k) not in dp or (k, j) not in dp:
                    continue
                a = [edge[0], path[i], path[k], path[j]]
                b = [edge[1], path[i], path[j], path[k]]
                if (
                    min(
                        minimum_jacobian(points, "tetrahedron", a),
                        minimum_jacobian(points, "tetrahedron", b),
                    )
                    <= 0
                ):
                    continue
                value = max(
                    dp[i, k][0],
                    dp[k, j][0],
                    float(amips(points, "tetrahedron", np.array([a, b])).max()),
                )
                if best is None or value < best[0]:
                    best = (value, dp[i, k][1] + dp[k, j][1] + [a, b])
            if best is not None:
                dp[i, j] = best
    if (0, count - 1) not in dp:
        raise ValueError("no_positive_interface_link_triangulation")
    reference = cells[0]
    return [
        dict(
            kind="tetrahedron",
            v=v,
            region=reference["region"],
            part=reference.get("part", 3),
            source=reference.get("source", [-1, -1]),
        )
        for v in dp[0, count - 1][1]
    ]


def remove_interior_tet_edge(points, cells, edge):
    """Native closed-link polygon DP: remove an actual internal tet edge."""
    if not cells or any(c["kind"] != "tetrahedron" for c in cells):
        raise ValueError("non_tetrahedral_edge_star")
    if len({c["region"] for c in cells}) != 1:
        raise ValueError("mixed_material_edge_star")
    graph = defaultdict(set)
    for c in cells:
        other = [v for v in c["v"] if v not in edge]
        if len(other) != 2:
            raise ValueError("invalid_interior_edge_star")
        a, b = other
        graph[a].add(b)
        graph[b].add(a)
    if len(graph) < 3 or any(len(ns) != 2 for ns in graph.values()):
        raise ValueError("interior_edge_link_not_cycle")
    start = min(graph)
    path = [start]
    previous = start
    current = min(graph[start])
    while current != start and current not in path:
        path.append(current)
        previous, current = current, next(v for v in graph[current] if v != previous)
    if current != start or len(path) != len(graph):
        raise ValueError("disconnected_interior_edge_link")
    if minimum_jacobian(points, "tetrahedron", [*edge, *path[:2]]) < 0:
        path = [path[0], *path[:0:-1]]
    if any(
        minimum_jacobian(points, "tetrahedron", [*edge, a, b]) <= 0
        for a, b in zip(path, path[1:] + path[:1])
    ):
        raise ValueError("inconsistent_interior_edge_link")
    count = len(path)
    dp = {(j, j + 1): (0.0, []) for j in range(count - 1)}
    for width in range(2, count):
        for i in range(count - width):
            j = i + width
            best = None
            for k in range(i + 1, j):
                if (i, k) not in dp or (k, j) not in dp:
                    continue
                a = [edge[0], path[i], path[k], path[j]]
                b = [edge[1], path[i], path[j], path[k]]
                if (
                    min(
                        minimum_jacobian(points, "tetrahedron", a),
                        minimum_jacobian(points, "tetrahedron", b),
                    )
                    <= 0
                ):
                    continue
                score = max(
                    dp[i, k][0],
                    dp[k, j][0],
                    float(amips(points, "tetrahedron", np.array([a, b])).max()),
                )
                if best is None or score < best[0]:
                    best = (score, dp[i, k][1] + dp[k, j][1] + [a, b])
            if best is not None:
                dp[i, j] = best
    if (0, count - 1) not in dp:
        raise ValueError("no_positive_interior_edge_retriangulation")
    reference = cells[0]
    return [
        dict(
            kind="tetrahedron",
            v=v,
            region=reference["region"],
            part=reference.get("part", 3),
            source=reference.get("source", [-1, -1]),
        )
        for v in dp[0, count - 1][1]
    ]
