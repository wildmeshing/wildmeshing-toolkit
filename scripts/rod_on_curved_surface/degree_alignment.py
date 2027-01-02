"""Align complete surface-rod sections to the initial maximum on each path."""

from collections import defaultdict
import copy

import numpy as np
from native import audit, boundary, canonical_cycle, cell_faces, minimum_jacobian


def sections(points, cells, frames, assignment):
    """Extract full section links from prism, pyramid AND retained tet faces."""
    p = np.asarray(points)
    center_keys = {f["center"]: k for k, f in frames.items()}
    center_rows = set(center_keys)
    edges = defaultdict(set)
    for cell in cells:
        if cell.get("region", 2) == 3:
            continue
        centers = set(cell["v"]) & center_rows
        if not centers:
            continue
        for face in cell_faces(cell):
            for center in centers & set(face):
                key = center_keys[center]
                if any(assignment.get(v) != key for v in face):
                    continue
                for a, b in zip(face, face[1:] + face[:1]):
                    if center not in (a, b):
                        edges[key].add(tuple(sorted((a, b))))
    result = {}
    for key, f in frames.items():
        graph = defaultdict(set)
        for a, b in edges[key]:
            graph[a].add(b)
            graph[b].add(a)
        row = dict(valid=False, degree=None, reason="section_link_not_single_cycle")
        anchors = f["anchors"]
        if (
            len(graph) < 3
            or any(len(ns) != 2 for ns in graph.values())
            or any(v not in graph for v in anchors)
        ):
            result[key] = row
            continue
        start = anchors[0]
        previous = start
        current = min(graph[start])
        ring = [start]
        while current != start and current not in ring:
            ring.append(current)
            next_vertex = next(v for v in graph[current] if v != previous)
            previous, current = current, next_vertex
        if current != start or len(ring) != len(graph):
            result[key] = row
            continue

        def arcs(ring):
            if len(anchors) == 1:
                return [ring + [ring[0]]]
            i = ring.index(anchors[1])
            return [ring[: i + 1], ring[i:] + [ring[0]]]

        paths = arcs(ring)
        center = p[f["center"]]
        normal = np.asarray(f["normal"])

        def score(path):
            return float(np.mean((p[path] - center) @ normal))

        if len(paths) == 2 and score(paths[0]) < score(paths[1]):
            ring = [ring[0], *ring[:0:-1]]
            paths = arcs(ring)
        row.update(
            valid=True,
            degree=len(ring),
            reason=None,
            ring=ring,
            arcs=paths,
            arc_degrees=[len(path) - 1 for path in paths],
        )
        result[key] = row
    return result


def rod_paths(frames, source_edges):
    neighbors = {key: set() for key in frames}
    for a, b in source_edges:
        if a in frames and b in frames:
            neighbors[a].add(b)
            neighbors[b].add(a)
    remaining = set(frames)
    paths = []
    while remaining:
        component = set()
        todo = [min(remaining)]
        while todo:
            v = todo.pop()
            if v in component:
                continue
            component.add(v)
            todo.extend(neighbors[v] - component)
        remaining -= component
        paths.append(sorted(component))
    return paths


def _tet(points, vertices):
    v = list(vertices)
    if minimum_jacobian(points, "tetrahedron", v) < 0:
        v[0], v[1] = v[1], v[0]
    if minimum_jacobian(points, "tetrahedron", v) <= 0:
        raise ValueError("nonpositive_degree_split_tet")
    return v


def _subdivision_boundary(points, before, after, edge, midpoint):
    expected = {}
    for face in boundary(before).values():
        if all(v in face for v in edge):
            if len(face) != 3:
                raise ValueError("degree_split_would_change_exterior_quad")
            for endpoint in edge:
                child = tuple(midpoint if v == endpoint else v for v in face)
                expected[tuple(sorted(child))] = canonical_cycle(child)
        else:
            expected[tuple(sorted(face))] = canonical_cycle(face)
    actual = {key: canonical_cycle(face) for key, face in boundary(after).items()}
    if expected != actual:
        raise ValueError("degree_split_boundary_or_interface_mismatch")


def split_full_star(points, cells, edge, check_entire_mesh=True):
    """One midpoint; split every incident tet and supported pyramid atomically."""
    edge = tuple(edge)
    incident = [i for i, c in enumerate(cells) if all(v in c["v"] for v in edge)]
    if not incident:
        raise ValueError("degree_split_edge_has_no_star")
    for i in incident:
        c = cells[i]
        if c["kind"] == "tetrahedron":
            continue
        if c["kind"] == "pyramid" and c["v"][4] in edge:
            continue
        raise ValueError("degree_split_star_contains_unsupported_" + c["kind"])
    p = np.asarray(points)
    midpoint = len(p)
    candidate = p.tolist() + [p[list(edge)].mean(0).tolist()]
    result = []
    children = []
    counts = defaultdict(int)
    incident_set = set(incident)
    for i, c in enumerate(cells):
        if i not in incident_set:
            result.append(c)
            continue
        if c["kind"] == "tetrahedron":
            for endpoint in edge:
                child = copy.deepcopy(c)
                child["v"] = [midpoint if v == endpoint else v for v in c["v"]]
                if minimum_jacobian(candidate, "tetrahedron", child["v"]) <= 0:
                    raise ValueError("nonpositive_degree_split_tet")
                result.append(child)
                children.append(child)
            counts["background_tet_splits" if c.get("region", 2) == 3 else "band_tet_splits"] += 1
        else:
            apex = c["v"][4]
            corner = next(v for v in edge if v != apex)
            base = c["v"][:4]
            k = base.index(corner)
            base = base[k:] + base[:k]
            child = copy.deepcopy(c)
            child["v"] = base + [midpoint]
            if minimum_jacobian(candidate, "pyramid", child["v"]) <= 0:
                raise ValueError("nonpositive_degree_split_pyramid")
            result.append(child)
            children.append(child)
            for tri in [base[1:3], base[2:4]]:
                child = copy.deepcopy(c)
                child["kind"] = "tetrahedron"
                child["v"] = _tet(candidate, [midpoint, *tri, apex])
                result.append(child)
                children.append(child)
            counts["pyramid_apex_edge_splits"] += 1
    # Only this complete star changes. Check its native cells, volume and
    # subdivided boundary; all faces outside the star retain their endpoints.
    # Auditing the entire ambient volume for every ring slot is quadratic in
    # mesh size and unnecessary once this local conformity check passes.
    parents = [cells[i] for i in incident]
    check = (
        audit(candidate, result, cells, check_boundary=False)
        if check_entire_mesh
        else audit(candidate, children, parents, check_boundary=False)
    )
    _subdivision_boundary(candidate, parents, children, edge, midpoint)
    return (
        candidate,
        result,
        midpoint,
        dict(
            incident_cells=incident,
            counts=dict(counts),
            relative_volume_difference=check["relative_volume_difference"],
        ),
    )


def align_maximum(points, cells, frames, assignment, source_edges, target_degree=None):
    """Keep each path's initial maximum fixed; add only its missing degree slots."""
    p = np.asarray(points).tolist()
    current = copy.deepcopy(cells)
    assignment = dict(assignment)
    initial = sections(p, current, frames, assignment)
    paths = rod_paths(frames, source_edges)
    report = dict(
        method="complete mixed-cell section links; per-path initial maximum degree",
        paths=[],
        operations=[],
        blocked=[],
        invalid_sections=[k for k, r in initial.items() if not r["valid"]],
        before={str(k): r for k, r in initial.items()},
        new_vertices=0,
    )
    added = {}
    current_sections = initial
    for path in paths:
        eligible = [k for k in path if initial[k]["valid"]]
        if not eligible:
            report["paths"].append(dict(frames=path, target_degree=None))
            continue
        reference = max(eligible, key=lambda k: (initial[k]["degree"], -k))
        target = initial[reference]["degree"] if target_degree is None else target_degree
        layout = (
            initial[reference]["arc_degrees"]
            if target_degree is None
            else [target]
            if len(frames[reference]["anchors"]) == 1
            else [target // 2, target - target // 2]
        )
        report["paths"].append(
            dict(
                frames=path,
                target_degree=target,
                target_arc_degrees=layout,
                reference_frame=reference,
            )
        )
        for key in eligible:
            while True:
                before = current_sections[key]
                if not before["valid"]:
                    report["blocked"].append(dict(frame=key, reason="section_link_became_invalid"))
                    break
                if any(a > b for a, b in zip(before["arc_degrees"], layout)):
                    report["blocked"].append(
                        dict(
                            frame=key,
                            reason="fixed_anchor_arc_layout_conflict",
                            arc_degrees=before["arc_degrees"],
                            target_arc_degrees=layout,
                        )
                    )
                    break
                if before["degree"] == target:
                    break
                center = np.asarray(p[frames[key]["center"]])
                t = np.asarray(frames[key]["tangent"])
                candidates = []
                for index, path_vertices in enumerate(before["arcs"]):
                    if before["arc_degrees"][index] >= layout[index]:
                        continue
                    for a, b in zip(path_vertices, path_vertices[1:]):
                        x, y = np.asarray(p)[[a, b]] - center
                        x = x - t * (x @ t)
                        y = y - t * (y @ t)
                        angle = float(np.arctan2(np.linalg.norm(np.cross(x, y)), x @ y))
                        candidates.append((-angle, tuple(sorted((a, b)))))
                rejected = []
                accepted = False
                for _, edge in sorted(candidates):
                    try:
                        proposed, new_cells, midpoint, details = split_full_star(
                            p, current, edge, check_entire_mesh=False
                        )
                        new_assignment = dict(assignment)
                        new_assignment[midpoint] = key
                        after = sections(proposed, new_cells, frames, new_assignment)
                        if not after[key]["valid"] or after[key]["degree"] != before["degree"] + 1:
                            raise ValueError("degree_split_did_not_add_one_section_slot")
                        if any(
                            not after[k]["valid"] or after[k]["degree"] > target for k in eligible
                        ):
                            raise ValueError("degree_split_would_exceed_path_maximum")
                    except ValueError as error:
                        rejected.append(dict(edge=list(edge), reason=str(error)))
                        continue
                    p, current, assignment = proposed, new_cells, new_assignment
                    current_sections = after
                    added[midpoint] = key
                    accepted = True
                    report["operations"].append(
                        dict(
                            frame=key,
                            edge=list(edge),
                            new_vertex=midpoint,
                            degree_before=before["degree"],
                            degree_after=after[key]["degree"],
                            target_degree=target,
                            **details,
                        )
                    )
                    break
                if not accepted:
                    report["blocked"].append(
                        dict(
                            frame=key,
                            degree=before["degree"],
                            target_degree=target,
                            reason="no_supported_positive_full_star_split",
                            candidates=rejected,
                        )
                    )
                    break
    final = current_sections
    report["after"] = {str(k): r for k, r in final.items()}
    report["new_vertices"] = len(added)
    report["existing_vertex_displacement"] = float(
        np.max(np.linalg.norm(np.asarray(p)[: len(points)] - np.asarray(points), axis=1))
    )
    report["all_eligible_sections_aligned"] = not report["blocked"]
    report["full_volume_audit"] = audit(p, current, cells, check_boundary=False)
    report["full_volume_audit"]["boundary_subdivision_verified_per_operation"] = True
    return p, current, added, report
