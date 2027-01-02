"""Complete curved-boundary rod frames using actual mixed-mesh cavities.

The shell cells are immutable. Cap simplification operates on complete tet
stars, including their background side, and never changes the source curve.
"""

from collections import Counter, defaultdict
import copy
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm

from native import (
    audit,
    boundary,
    canonical_cycle,
    cell_faces,
    from_mesh,
    minimum_jacobian,
    owners,
    to_mesh,
)
from pipeline_input import save
from surface_rod_reorientation import tag_model
from background import kernel_point


def material_front(cells):
    result = []
    for items in owners(cells).values():
        if len(items) != 2:
            continue
        regions = {cells[i]["region"] for i, _ in items}
        if 2 not in regions or len(regions) != 2:
            continue
        face = next(f for i, f in items if cells[i]["region"] == 2)
        # Virtual diagonals are only used to inspect the surface link. All
        # vertices of actual quads are fixed during tet-star collapses.
        result.extend(
            [face] if len(face) == 3 else [(face[0], face[1], face[2]), (face[0], face[2], face[3])]
        )
    return result


def frame_front(cells, assignment):
    front = material_front(cells)
    edges = defaultdict(set)
    patches = defaultdict(list)
    for face in front:
        for a, b in zip(face, face[1:] + face[:1]):
            if assignment.get(a) is not None and assignment.get(a) == assignment.get(b):
                edges[assignment[a]].add(tuple(sorted((a, b))))
        if len({assignment.get(v) for v in face}) == 1 and assignment.get(face[0]) is not None:
            patches[assignment[face[0]]].append(face)
    return front, edges, patches


def surface_link(front, vertex):
    return {v for f in front if vertex in f for v in f if v != vertex}


def collapse(points, cells, remove, keep, move_keep=False):
    """Contract one complete ambient tet star; keep all other cell faces."""
    incident = [
        i for i, c in enumerate(cells) if remove in c["v"] or (move_keep and keep in c["v"])
    ]
    if not incident or any(cells[i]["kind"] != "tetrahedron" for i in incident):
        raise ValueError("collapse_reaches_native_cell")
    parents = [cells[i] for i in incident]
    children = []
    for c in parents:
        if keep in c["v"] and remove in c["v"]:
            continue
        child = copy.deepcopy(c)
        child["v"] = [keep if v == remove else v for v in c["v"]]
        children.append(child)
    if not children:
        raise ValueError("collapse_erases_star")
    candidate = np.asarray(points).copy()
    if any(minimum_jacobian(candidate, "tetrahedron", c["v"]) <= 0 for c in children):
        if not move_keep:
            raise ValueError("collapse_nonpositive_tet")
        # Exact linear half-space constraints for a contraction point on the
        # original edge. This cannot send a surface point to a cavity center.
        from scipy.optimize import linprog

        normals = []
        bounds = []
        origin = points[keep]
        direction = points[remove] - origin
        for c in children:
            face = next(f for f in cell_faces(c) if keep not in f)
            a, b, d = points[list(face)]
            n = np.cross(b - a, d - a)
            n /= np.linalg.norm(n)
            normals.append([n @ direction, 1.0])
            bounds.append(n @ (a - origin))
        lp = linprog(
            [0.0, -1.0], A_ub=normals, b_ub=bounds, bounds=[(0, 1), (0, None)], method="highs"
        )
        if not lp.success or lp.x[1] <= 1e-12:
            raise ValueError("collapse_no_positive_edge_position")
        candidate[keep] = origin + lp.x[0] * direction
        if any(minimum_jacobian(candidate, "tetrahedron", c["v"]) <= 0 for c in children):
            raise ValueError("collapse_nonpositive_tet")
    check = audit(candidate, children, parents)
    removed = set(incident)
    return candidate, [c for i, c in enumerate(cells) if i not in removed] + children, check


def relaxed_collapse(points, cells, remove, keep, movable_aux):
    """Contract a surface sample while relocating only interior cavity apices.

    A retained tetrahedron can block a legal surface contraction just because
    its old cavity apex lies on the wrong side of the new interface. Relocate
    that auxiliary vertex in the exact positive kernel of its complete star;
    source points, material-front survivors and native prism corners stay put.
    """
    from scipy.optimize import linprog

    incident = {i for i, c in enumerate(cells) if remove in c["v"]}
    if any(cells[i]["kind"] != "tetrahedron" for i in incident):
        raise ValueError("relaxed_collapse_native_corner")
    current = []
    source = []
    for i, c in enumerate(cells):
        if i in incident and keep in c["v"]:
            continue
        child = copy.deepcopy(c) if i in incident else c
        if i in incident:
            child["v"] = [keep if v == remove else v for v in c["v"]]
        current.append(child)
        source.append(i)
    p = np.asarray(points).copy()
    stars = defaultdict(list)
    for i, c in enumerate(current):
        for v in c["v"]:
            if v in movable_aux:
                stars[v].append(i)
    moved = set()
    changed = set(incident)
    for _ in range(8):
        bad = [
            i
            for i, c in enumerate(current)
            if source[i] in changed and minimum_jacobian(p, c["kind"], c["v"]) <= 0
        ]
        if not bad:
            break
        candidates = sorted({v for i in bad for v in current[i]["v"] if v in movable_aux})
        accepted = False
        for vertex in candidates:
            normals = []
            bounds = []
            indices = stars[vertex]
            for i in indices:
                c = current[i]
                if c["kind"] == "tetrahedron":
                    faces = [next(f for f in cell_faces(c) if vertex not in f)]
                elif c["kind"] == "pyramid" and c["v"][4] == vertex:
                    base = cell_faces(c)[0]
                    faces = [tuple(base[(j + k) % 4] for k in range(3)) for j in range(4)]
                else:
                    raise ValueError("relaxed_collapse_aux_is_native_corner")
                for face in faces:
                    a, b, d = p[list(face)]
                    n = np.cross(b - a, d - a)
                    length = np.linalg.norm(n)
                    if length <= 1e-20:
                        raise ValueError("relaxed_collapse_degenerate_kernel_face")
                    n /= length
                    normals.append(n)
                    bounds.append(n @ a)
            used = sorted({v for i in indices for v in current[i]["v"] if v != vertex})
            lo = p[used].min(0)
            hi = p[used].max(0)
            lp = linprog(
                [0.0, 0.0, 0.0, -1.0],
                A_ub=np.column_stack([normals, np.ones(len(normals))]),
                b_ub=bounds,
                bounds=[*zip(lo, hi), (0, None)],
                method="highs",
            )
            if not lp.success or lp.x[3] <= max(np.linalg.norm(hi - lo), 1.0) * 1e-12:
                continue
            candidate = p.copy()
            candidate[vertex] = lp.x[:3]
            if any(
                minimum_jacobian(candidate, current[i]["kind"], current[i]["v"]) <= 0
                for i in indices
            ):
                continue
            p = candidate
            moved.add(vertex)
            changed.update(source[i] for i in indices)
            accepted = True
        if not accepted:
            raise ValueError("relaxed_collapse_no_positive_auxiliary_kernel")
    children = [c for i, c in enumerate(current) if source[i] in changed]
    check = audit(p, children, [cells[i] for i in sorted(changed)])
    check["relocated_auxiliary_vertices"] = sorted(moved)
    return p, current, check


def extract_cycles(points, cells, controls, assignment, rows):
    front, edges, patches = frame_front(cells, assignment)
    result = {}
    hist = Counter()
    for key, frame in controls["frames"].items():
        key = int(key)
        graph = defaultdict(set)
        for a, b in edges[key]:
            graph[a].add(b)
            graph[b].add(a)
        anchors = [rows[v] for v in frame["anchor_vids"]]
        row = dict(cycle=False, vertices=len(graph), patch_triangles=len(patches[key]))
        if (
            graph
            and not patches[key]
            and all(len(ns) == 2 for ns in graph.values())
            and all(v in graph for v in anchors)
        ):
            start = anchors[0]
            ring = [start]
            previous = start
            current = min(graph[start])
            while current != start and current not in ring:
                ring.append(current)
                previous, current = current, next(v for v in graph[current] if v != previous)
            if current == start and len(ring) == len(graph):
                q = np.asarray(points)[ring] - np.asarray(points)[rows[frame["center_vid"]]]
                if np.cross(q, np.roll(q, -1, axis=0)).sum(0) @ np.asarray(frame["tangent"]) < 0:
                    ring = [ring[0], *ring[:0:-1]]
                row.update(cycle=True, ring=ring, degree=len(ring))
                hist[len(ring)] += 1
        result[key] = row
    return result, dict(hist)


def prepare(mesh, controls):
    p, cells = from_mesh(mesh)
    original = copy.deepcopy(cells)
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    owner = np.asarray(mesh["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
    frames = {int(k): v for k, v in controls["frames"].items()}
    assignment = {i: int(k) for i, k in enumerate(owner) if int(k) in frames}
    fixed = {v for c in cells if c["kind"] != "tetrahedron" or c["region"] == 1 for v in c["v"]}
    fixed.update(v for f in boundary(cells).values() for v in f)
    fixed.update(rows[v] for v in controls["fixed_sheet_vids"] if v in rows)
    fixed.update(rows[f["center_vid"]] for f in frames.values())
    for f in frames.values():
        fixed.update(rows[v] for v in f["anchor_vids"])
    joints = {rows[v] for v in controls.get("joint_vids", []) if v in rows}
    fixed.update(v for c in cells if joints.intersection(c["v"]) for v in c["v"])
    before, hist_before = extract_cycles(p, cells, controls, assignment, rows)
    front_vertices = {v for f in material_front(cells) for v in f}
    native_corners = {v for c in cells if c["kind"] == "prism" or c["region"] == 1 for v in c["v"]}
    native_corners.update(v for c in cells if c["kind"] == "pyramid" for v in c["v"][:4])
    aux = (
        {v for v in range(len(p)) if v not in assignment}
        - front_vertices
        - native_corners
        - set(v for f in boundary(cells).values() for v in f)
    )
    aux -= {rows[v] for v in controls["fixed_sheet_vids"] if v in rows}
    if "labels" in mesh["vertex_attributes"]:
        aux -= set(
            np.flatnonzero(
                np.asarray(mesh["vertex_attributes"]["labels"]["values"]).reshape(-1) == 1
            )
        )
    aux -= set(v for c in cells if joints.intersection(c["v"]) for v in c["v"])
    operations = []
    rejected = Counter()
    while True:
        front, edges, patches = frame_front(cells, assignment)
        candidates = []
        for key, faces in patches.items():
            frame = frames[key]
            center = p[rows[frame["center_vid"]]]
            t = np.asarray(frame["tangent"])
            for a, b in {tuple(sorted((a, b))) for f in faces for a, b in zip(f, f[1:] + f[:1])}:
                for remove, keep in [(a, b), (b, a)]:
                    if remove in fixed:
                        continue
                    # Prefer the actual front sample closest to the vertex
                    # frame's section plane. No new geometry is fabricated.
                    score = (abs((p[keep] - center) @ t), np.linalg.norm(p[a] - p[b]), remove, keep)
                    candidates.append((score, key, remove, keep))
        accepted = False
        for _, key, remove, keep in sorted(candidates):
            shared = {
                v for f in front if remove in f and keep in f for v in f if v not in (remove, keep)
            }
            if (
                len(shared) != 2
                or surface_link(front, remove) & surface_link(front, keep) != shared
            ):
                rejected["surface_link_condition"] += 1
                continue
            try:
                try:
                    new_points, new, check = collapse(
                        p, cells, remove, keep, move_keep=keep not in fixed
                    )
                except ValueError:
                    new_points, new, check = relaxed_collapse(p, cells, remove, keep, aux)
            except ValueError as error:
                rejected[str(error).split(":")[0]] += 1
                continue
            displacement = float(np.linalg.norm(new_points[keep] - p[keep]))
            p, cells = new_points, new
            operations.append(
                dict(
                    frame=key,
                    removed_vid=int(ids[remove]),
                    kept_vid=int(ids[keep]),
                    kept_displacement=displacement,
                    relocated_auxiliary_vids=[
                        int(ids[v]) for v in check.get("relocated_auxiliary_vertices", [])
                    ],
                    relative_volume_difference=check["relative_volume_difference"],
                )
            )
            accepted = True
            break
        if accepted and len(operations) % 20 == 0:
            print("outer cap contractions", len(operations), flush=True)
        if not accepted:
            break
    after, hist_after = extract_cycles(p, cells, controls, assignment, rows)
    check = audit(p, cells, original)
    result = to_mesh(p, cells, copy.deepcopy(mesh["vertex_attributes"]))
    result = tag_model(result, controls)
    revised = copy.deepcopy(controls)
    for key, row in after.items():
        f = revised["frames"][str(key)]
        f["cycle"] = row["cycle"]
        if row["cycle"]:
            f["ring_vids"] = [int(ids[v]) for v in row["ring"]]
    report = dict(
        method="same-parent exterior material-front collapse with optional positive-kernel relocation of interior auxiliary apices",
        immutable_prisms=True,
        immutable_shell=True,
        source_curve_unchanged=True,
        auxiliary_relocations=sum(bool(x["relocated_auxiliary_vids"]) for x in operations),
        collapses=len(operations),
        operations=operations,
        rejections=dict(rejected),
        complete_frames_before=sum(r["cycle"] for r in before.values()),
        complete_frames_after=sum(r["cycle"] for r in after.values()),
        degree_before=hist_before,
        degree_after=hist_after,
        frames=after,
        audit=check,
    )
    return result, revised, report


def mesh_with_points(mesh, points, cells, added_owners):
    attributes = copy.deepcopy(mesh["vertex_attributes"])
    old = len(mesh["V"])
    extra = len(points) - old
    ids = np.asarray(attributes["vid"]["values"]).reshape(-1)
    for name, a in attributes.items():
        value = np.asarray(a["values"])
        tail = np.full((extra, *value.shape[1:]), -1, value.dtype)
        if name == "vid":
            tail = np.arange(
                int(ids.max()) + 1, int(ids.max()) + 1 + extra, dtype=value.dtype
            ).reshape(tail.shape)
        for row, key in added_owners.items():
            if row < old:
                continue
            if name in ("rod_center_vid", "corr_input_vid"):
                tail[row - old] = key
            elif name == "labels":
                tail[row - old] = 2
        a["values"] = np.concatenate([value, tail])
    return to_mesh(points, cells, attributes)


def align_exterior(mesh, controls, target=8):
    """Split only supported full stars; all existing native prisms stay fixed."""
    from degree_alignment import split_full_star

    p, cells = from_mesh(mesh)
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    frames = {int(k): v for k, v in controls["frames"].items()}
    owner = np.asarray(mesh["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
    assignment = {i: int(k) for i, k in enumerate(owner) if int(k) in frames}
    added = {}
    operations = []
    blocked = []
    cycles, _ = extract_cycles(p, cells, controls, assignment, rows)
    for key, section in cycles.items():
        if not section["cycle"] or frames[key].get("joint"):
            continue
        while section["degree"] < target:
            ring = section["ring"]
            center = p[rows[key]]
            t = np.asarray(frames[key]["tangent"])
            q = np.asarray(p)[ring] - center
            q -= np.outer(q @ t, t)
            candidates = []
            for j, a in enumerate(ring):
                b = ring[(j + 1) % len(ring)]
                x, y = q[j], q[(j + 1) % len(ring)]
                angle = float(np.arctan2(np.linalg.norm(np.cross(x, y)), x @ y))
                candidates.append((-angle, a, b))
            accepted = False
            errors = Counter()
            for _, a, b in sorted(candidates):
                if any(c["region"] == 1 and a in c["v"] and b in c["v"] for c in cells):
                    errors["outer_degree_reaches_shell"] += 1
                    continue
                try:
                    new, new_cells, midpoint, check = split_full_star(
                        p, cells, (a, b), check_entire_mesh=False
                    )
                except ValueError as error:
                    errors[str(error).split(":")[0]] += 1
                    continue
                test = dict(assignment)
                test[midpoint] = key
                new_sections, _ = extract_cycles(new, new_cells, controls, test, rows)
                if (
                    not new_sections[key]["cycle"]
                    or new_sections[key]["degree"] != section["degree"] + 1
                ):
                    raise ValueError("outer_cap_split_did_not_add_one_slot")
                p = np.asarray(new)
                cells = new_cells
                assignment = test
                added[midpoint] = key
                section = new_sections[key]
                operations.append(
                    dict(frame=key, edge=[a, b], midpoint=midpoint, degree=section["degree"])
                )
                accepted = True
                break
            if not accepted:
                blocked.append(dict(frame=key, degree=section["degree"], reasons=dict(errors)))
                break
    result = mesh_with_points(mesh, p, cells, added)
    ids = np.asarray(result["vertex_attributes"]["vid"]["values"]).reshape(-1)
    revised = copy.deepcopy(controls)
    after, hist = extract_cycles(p, cells, revised, assignment, rows)
    for key, row in after.items():
        revised["frames"][str(key)]["cycle"] = row["cycle"]
        if row["cycle"]:
            revised["frames"][str(key)]["ring_vids"] = [int(ids[v]) for v in row["ring"]]
    report = dict(
        target=target,
        operations=operations,
        new_vertices=len(added),
        blocked=blocked,
        degree_after=hist,
        complete_frames=sum(r["cycle"] for r in after.values()),
        audit=audit(p, cells, check_boundary=False),
    )
    return tag_model(result, revised), revised, report


def reconstruct_layers(mesh, controls):
    """Replace real mixed Rod cavities; rebuild their BG diagonal stars."""
    from native import oriented_prism

    p, cells = from_mesh(mesh)
    original = copy.deepcopy(cells)
    points = p.tolist()
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    frames = {int(k): v for k, v in controls["frames"].items()}
    owner = np.asarray(mesh["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
    unknown = defaultdict(set)
    for cell in cells:
        if cell["region"] != 2:
            continue
        known = {int(owner[v]) for v in cell["v"] if int(owner[v]) in frames}
        for v in cell["v"]:
            if int(owner[v]) not in frames:
                unknown[v].update(known)

    def parent_keys(cell):
        return set().union(
            *[
                {int(owner[v])} if v < len(owner) and int(owner[v]) in frames else unknown[v]
                for v in cell["v"]
            ]
        )

    rejected = Counter()
    patches = []
    for av, bv in controls["source_rod_edges"]:
        fa, fb = frames.get(av), frames.get(bv)
        if av in controls.get("joint_vids", []) or bv in controls.get("joint_vids", []):
            rejected["protected_joint"] += 1
            continue
        if not fa or not fb or not fa.get("cycle") or not fb.get("cycle"):
            rejected["incomplete_vertex_frame"] += 1
            continue
        if len(fa["ring_vids"]) != len(fb["ring_vids"]):
            rejected["degree_mismatch"] += 1
            continue
        p = np.asarray(points)
        A, B = rows[av], rows[bv]
        d = p[B] - p[A]
        rings = []
        for frame in (fa, fb):
            ring = [rows[v] for v in frame["ring_vids"]]
            q = p[ring] - p[rows[frame["center_vid"]]]
            if np.cross(q, np.roll(q, -1, axis=0)).sum(0) @ d < 0:
                ring = [ring[0], *ring[:0:-1]]
            rings.append(ring)
        ra, rb = rings
        try:
            proposal = [
                dict(
                    kind="prism",
                    v=oriented_prism(
                        p, [A, ra[j], ra[(j + 1) % len(ra)], B, rb[j], rb[(j + 1) % len(rb)]]
                    ),
                    region=2,
                    part=1,
                    source=[-1, -1],
                )
                for j in range(len(ra))
            ]
            parents = {
                i for i, c in enumerate(cells) if c["region"] == 2 and parent_keys(c) == {av, bv}
            }
            if not parents:
                raise ValueError("no_source_edge_cavity")
            skin = boundary([cells[i] for i in sorted(parents)])
            faces = owners(cells)
            groups = []
            consumed = set()
            proposed_skin = boundary(proposal)
            split_neighbors = defaultdict(dict)
            split_triangles = set()
            for f in proposed_skin.values():
                key = tuple(sorted(f))
                if key in split_triangles:
                    continue
                if key in skin:
                    if canonical_cycle(skin[key]) != canonical_cycle(f):
                        raise ValueError("layer_orientation_mismatch")
                    consumed.add(key)
                    continue
                if len(f) == 3:
                    quads = [q for q in skin if len(q) == 4 and set(f) <= set(q)]
                    if len(quads) == 1:
                        q = quads[0]
                        triangles = [
                            t for t in proposed_skin.values() if len(t) == 3 and set(t) <= set(q)
                        ]
                        if len(triangles) != 2 or set(triangles[0]) | set(triangles[1]) != set(q):
                            raise ValueError("station_quad_has_no_fan_triangle_pair")
                        outside = {i for i, _ in faces[q] if i not in parents}
                        if len(outside) != 1:
                            raise ValueError("station_quad_missing_neighbor")
                        neighbor = next(iter(outside))
                        cell = cells[neighbor]
                        if cell["region"] != 2 or (
                            cell["kind"] == "prism" and cell.get("part") == 1
                        ):
                            raise ValueError("station_quad_reaches_shell_or_completed_axial_prism")
                        split_neighbors[neighbor][q] = triangles
                        split_triangles.update(tuple(sorted(t)) for t in triangles)
                        consumed.add(q)
                        continue
                covers = [q for q in skin if len(q) == 3 and set(q) <= set(f)]
                if len(f) != 4 or len(covers) != 2 or set(covers[0]) | set(covers[1]) != set(f):
                    raise ValueError("layer_front_not_two_triangle_cover")
                consumed.update(covers)
                outside = {i for q in covers for i, _ in faces[q] if i not in parents}
                if len(outside) != 2 or any(cells[i]["region"] != 3 for i in outside):
                    raise ValueError("layer_quad_not_on_background")
                diagonal = set(covers[0]) & set(covers[1])
                cavity = {
                    i for i, c in enumerate(cells) if c["region"] == 3 and diagonal <= set(c["v"])
                }
                if not outside <= cavity:
                    raise ValueError("incomplete_background_star")
                group = dict(cells=cavity, targets=[(f, covers)])
                for previous in list(groups):
                    if previous["cells"] & cavity:
                        group["cells"].update(previous["cells"])
                        group["targets"].extend(previous["targets"])
                        groups.remove(previous)
                groups.append(group)
            if consumed != set(skin):
                raise ValueError("uncovered_source_edge_cavity")
            local = points.copy()
            children = proposal.copy()
            changed = set(parents)
            from reconstruct import cone_cell

            for neighbor, splits in split_neighbors.items():
                children.extend(cone_cell(local, cells[neighbor], splits, neighbor))
                changed.add(neighbor)
            for group in groups:
                forbidden = set().union(*(g["cells"] for g in groups if g is not group))
                for growth in range(4):
                    cavity_skin = boundary([cells[i] for i in sorted(group["cells"])])
                    original_skin = list(cavity_skin)
                    for f, covers in group["targets"]:
                        for q in covers:
                            if q not in cavity_skin:
                                raise ValueError("background_target_not_exterior")
                            del cavity_skin[q]
                        cavity_skin[tuple(sorted(f))] = tuple(reversed(f))
                    try:
                        kernel = kernel_point(local, list(cavity_skin.values()))
                        break
                    except ValueError:
                        if growth == 3:
                            raise
                        neighbors = (
                            {
                                i
                                for face in original_skin
                                for i, _ in faces[face]
                                if cells[i]["region"] == 3
                            }
                            - group["cells"]
                            - forbidden
                        )
                        if not neighbors:
                            raise
                        group["cells"].update(neighbors)
                center = len(local)
                local.append(kernel.tolist())
                for face in cavity_skin.values():
                    child = dict(
                        kind="tetrahedron" if len(face) == 3 else "pyramid",
                        v=list(reversed(face)) + [center],
                        region=3,
                        part=4,
                        source=[min(group["cells"]), -1],
                    )
                    if minimum_jacobian(local, child["kind"], child["v"]) <= 0:
                        raise ValueError("nonpositive_background_child")
                    children.append(child)
                changed.update(group["cells"])
            check = audit(local, children, [cells[i] for i in sorted(changed)])
            old_count = Counter(cells[i]["kind"] for i in changed if cells[i]["region"] == 2)
            for child in children:
                if child["region"] != 2:
                    continue
                known = parent_keys(child)
                for v in child["v"]:
                    if v >= len(owner) or int(owner[v]) not in frames:
                        unknown[v].update(known)
            points = local
            cells = [c for i, c in enumerate(cells) if i not in changed] + children
            patches.append(
                dict(
                    edge=[av, bv],
                    rod_cells_before=dict(old_count),
                    rod_prisms_after=len(proposal),
                    background_cavities=len(groups),
                    frame_quad_neighbors_split=len(split_neighbors),
                    source_cells=sorted(changed),
                    relative_volume_difference=check["relative_volume_difference"],
                )
            )
        except ValueError as error:
            rejected[str(error).split(":")[0]] += 1
    check = audit(points, cells, original)
    result = mesh_with_points(mesh, points, cells, {})
    report = dict(
        method="actual mixed-cell edge cavity to centered axial prism fan; same-BG diagonal-star pyramids",
        accepted_edges=len(patches),
        patches=patches,
        rejections=dict(rejected),
        audit=check,
        new_axial_prisms=sum(x["rod_prisms_after"] for x in patches),
        net_new_rod_prisms=sum(
            x["rod_prisms_after"] - x["rod_cells_before"].get("prism", 0) for x in patches
        ),
    )
    return tag_model(result, controls), report


def align_station_caps(mesh, controls):
    """Insert missing source-center spokes at internal Rod frame interfaces.

    Adjacent original source edges define the two chambers, both physically
    Rod. Only their shared internal triangulation changes. This is the same
    full-star operation used for the exterior, with actual region tags kept.
    """
    from cap_cavity_remesh import flip_tet_star

    p, cells = from_mesh(mesh)
    original = copy.deepcopy(cells)
    points = p.tolist()
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    owner = np.asarray(mesh["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
    frames = {int(k): v for k, v in controls["frames"].items()}
    source_pairs = {frozenset(e) for e in controls["source_rod_edges"]}
    joints = set(controls.get("joint_vids", []))
    operations = []
    rejected = Counter()
    failed = set()
    while True:
        unknown = defaultdict(set)
        for c in cells:
            if c["region"] != 2:
                continue
            known = {int(owner[v]) for v in c["v"] if v < len(owner) and int(owner[v]) in frames}
            for v in c["v"]:
                if v >= len(owner) or int(owner[v]) not in frames:
                    unknown[v].update(known)

        def keys(vs):
            return frozenset().union(
                *[
                    frozenset([int(owner[v])])
                    if v < len(owner) and int(owner[v]) in frames
                    else unknown[v]
                    for v in vs
                ]
            )

        chambers = {i: keys(c["v"]) for i, c in enumerate(cells) if c["region"] == 2}
        interfaces = defaultdict(list)
        for items in owners(cells).values():
            if len(items) != 2:
                continue
            (a, fa), (b, fb) = items
            if a not in chambers or b not in chambers or chambers[a] == chambers[b]:
                continue
            pair_a, pair_b = chambers[a], chambers[b]
            joint = pair_a & pair_b
            if (
                pair_a not in source_pairs
                or pair_b not in source_pairs
                or len(joint) != 1
                or len(fa) != 3
            ):
                continue
            key = next(iter(joint))
            if key in joints or keys(fa) != {key}:
                continue
            interface_key = (key, tuple(sorted(pair_a)), tuple(sorted(pair_b)))
            # Orient every interface consistently from its first chamber.
            if interface_key[1] > interface_key[2]:
                interface_key = (key, interface_key[2], interface_key[1])
                fa = fb
            interfaces[interface_key].append(fa)
        candidates = []
        for interface_key, faces in interfaces.items():
            key = interface_key[0]
            center = rows[key]
            edge_faces = defaultdict(list)
            for f in faces:
                for a, b in zip(f, f[1:] + f[:1]):
                    edge_faces[tuple(sorted((a, b)))].append(f)
            for edge, adjacent in edge_faces.items():
                if center in edge or len(adjacent) != 2:
                    continue
                x = next(v for v in adjacent[0] if v not in edge)
                y = next(v for v in adjacent[1] if v not in edge)
                if center not in (x, y) or tuple(sorted((x, y))) in edge_faces:
                    continue
                u, v = edge
                j = adjacent[0].index(u)
                if adjacent[0][(j + 1) % 3] != v:
                    u, v = v, u
                candidates.append((interface_key, (u, v, x, y), adjacent))
        stars = defaultdict(set)
        for i, c in enumerate(cells):
            for v in c["v"]:
                stars[v].add(i)
        accepted = False
        for interface_key, (u, v, x, y), old_front in sorted(candidates):
            key, ka, kb = interface_key
            incident = stars[u] & stars[v]
            pair_a, pair_b = frozenset(ka), frozenset(kb)
            star_key = (
                u,
                v,
                x,
                y,
                frozenset((cells[i]["kind"], tuple(cells[i]["v"])) for i in incident),
            )
            if star_key in failed:
                continue
            if any(
                cells[i]["kind"] == "prism"
                or i not in chambers
                or chambers[i] not in (pair_a, pair_b)
                for i in incident
            ):
                rejected["completed_cell_or_chamber_barrier"] += 1
                failed.add(star_key)
                continue
            local = points.copy()
            children = []
            new_front = [(x, y, v), (x, u, y)]
            try:
                for chamber in (pair_a, pair_b):
                    part = {i for i in incident if chambers[i] == chamber}
                    try:
                        children.extend(
                            flip_tet_star(local, [cells[i] for i in sorted(part)], (u, v), (x, y))
                        )
                        continue
                    except ValueError:
                        pass
                    skin = boundary([cells[i] for i in sorted(part)])
                    for face in old_front:
                        f = tuple(sorted(face))
                        if f not in skin:
                            raise ValueError("station_front_not_on_complete_star")
                        del skin[f]
                    for f in new_front:
                        skin[tuple(sorted(f))] = f if chamber == pair_a else tuple(reversed(f))
                    center = len(local)
                    local.append(kernel_point(local, list(skin.values())).tolist())
                    for f in skin.values():
                        child = dict(
                            kind="tetrahedron" if len(f) == 3 else "pyramid",
                            v=list(reversed(f)) + [center],
                            region=2,
                            part=3,
                            source=[min(part), -1],
                        )
                        if minimum_jacobian(local, child["kind"], child["v"]) <= 0:
                            raise ValueError("nonpositive_station_swap_child")
                        children.append(child)
                check = audit(local, children, [cells[i] for i in sorted(incident)])
            except ValueError as error:
                rejected[str(error).split(":")[0]] += 1
                failed.add(star_key)
                continue
            points = local
            cells = [c for i, c in enumerate(cells) if i not in incident] + children
            operations.append(
                dict(
                    frame=key,
                    old_diagonal=[u, v],
                    new_diagonal=[x, y],
                    relative_volume_difference=check["relative_volume_difference"],
                )
            )
            accepted = True
            break
        if not accepted:
            break
    check = audit(points, cells, original)
    result = mesh_with_points(mesh, points, cells, {})
    return tag_model(result, controls), dict(
        method="center-spoke triangulation of internal vertex-frame caps; original source-edge Rod chambers",
        swaps=len(operations),
        operations=operations,
        rejections=dict(rejected),
        audit=check,
        material_regions_unchanged=True,
    )


def handoff(out, model, controls):
    """Update real cell/station lineage for the existing degree/radius stages."""
    out = Path(out)
    state = json.loads((out / "radial_state.json").read_text())
    p, cells = from_mesh(model)
    ids = np.asarray(model["vertex_attributes"]["vid"]["values"]).reshape(-1)
    frame_by_vid = {int(ids[f["center"]]): int(k) for k, f in state["frames"].items()}
    frame_by_row = {f["center"]: int(k) for k, f in state["frames"].items()}
    parents = {int(k): int(v) for k, v in state["source_parent"].items()}
    input_parent = {int(k): int(v) for k, v in state["input_parent"].items()}
    owner = np.asarray(model["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
    for v, vid in enumerate(owner):
        if int(vid) in frame_by_vid:
            key = frame_by_vid[int(vid)]
            root = state["frames"][str(key)]["center"]
            parents[root] = key
            input_parent[v] = root
    for c in cells:
        if c["kind"] == "prism" and c.get("part") == 1:
            if c["v"][0] not in frame_by_row or c["v"][3] not in frame_by_row:
                raise ValueError("outer cap prism lost source-axis stations")
            c["stations"] = [frame_by_row[c["v"][0]], frame_by_row[c["v"][3]]]
    # Shell offsets have already been accepted. Radius fitting acts on the
    # exterior cap and its BG extension while retaining these actual cells.
    state.update(
        points=p.tolist(),
        cells=cells,
        source_parent=parents,
        input_parent=input_parent,
        immutable_vertices=sorted({v for c in cells if c["region"] == 1 for v in c["v"]}),
    )
    save(out / "outer_cap_radial_state.json", state)
    wm.write_mesh(str(out / "model_outer_cap.msh"), model)
    save(out / "outer_cap_controls.json", controls)


def complete(out, target=8, input_name="model_reoriented.msh", controls_name="prism_controls.json"):
    out = Path(out)
    mesh = wm.read_mesh(str(out / input_name))
    controls = json.loads((out / controls_name).read_text())
    result, controls, prepare_report = prepare(mesh, controls)
    save(out / "outer_cap_prepare_report.json", prepare_report)
    wm.write_mesh(str(out / "outer_cap_prepared.msh"), result)
    result, controls, degree = align_exterior(result, controls, target)
    save(out / "outer_cap_degree_report.json", degree)
    wm.write_mesh(str(out / "outer_cap_degree.msh"), result)
    result, topology = align_front(result, controls)
    save(out / "outer_cap_topology_report.json", topology)
    wm.write_mesh(str(out / "outer_cap_topology.msh"), result)
    result, station = align_station_caps(result, controls)
    save(out / "outer_cap_station_report.json", station)
    wm.write_mesh(str(out / "outer_cap_station.msh"), result)
    result, report = reconstruct_layers(result, controls)
    save(out / "outer_cap_report.json", report)
    handoff(out, result, controls)
    return report


def align_front(mesh, controls):
    """Flip the actual Rod/BG front, rebuilding both complete material stars.

    Completed prisms and all Shell cells are barriers. Native pyramid faces
    on the outside of a changed star are retained as pyramid bases.
    """
    p, cells = from_mesh(mesh)
    original = copy.deepcopy(cells)
    points = p.tolist()
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    owner = np.asarray(mesh["vertex_attributes"]["rod_center_vid"]["values"]).reshape(-1)
    frames = {int(k): v for k, v in controls["frames"].items()}
    slots = {}
    degrees = {}
    for key, f in frames.items():
        if f.get("cycle"):
            ring = [rows[v] for v in f["ring_vids"]]
            degrees[key] = len(ring)
            slots.update({v: j for j, v in enumerate(ring)})
    joints = set(controls.get("joint_vids", []))
    pairs = {tuple(sorted(e)) for e in controls["source_rod_edges"] if not joints.intersection(e)}

    def distance(a, b):
        if a not in slots or b not in slots:
            return None
        ka, kb = int(owner[a]), int(owner[b])
        if tuple(sorted((ka, kb))) not in pairs or ka == kb or degrees.get(ka) != degrees.get(kb):
            return None
        n = degrees[ka]
        d = abs(slots[a] - slots[b])
        return min(d, n - d)

    operations = []
    rejected = Counter()
    visited = set()
    failed = set()
    while True:
        front = []
        for items in owners(cells).values():
            if len(items) == 2 and {cells[i]["region"] for i, _ in items} == {2, 3}:
                f = next(f for i, f in items if cells[i]["region"] == 2)
                if len(f) == 3:
                    front.append(f)
        edge_faces = defaultdict(list)
        for f in front:
            for a, b in zip(f, f[1:] + f[:1]):
                edge_faces[tuple(sorted((a, b)))].append(f)
        signature = frozenset(tuple(sorted(f)) for f in front)
        if signature in visited:
            break
        visited.add(signature)
        candidates = []
        for edge, faces in edge_faces.items():
            cost = distance(*edge)
            if not cost or len(faces) != 2:
                continue
            u, v = edge
            f = faces[0]
            j = f.index(u)
            if f[(j + 1) % 3] != v:
                u, v = v, u
            x = next(w for w in faces[0] if w not in edge)
            y = next(w for w in faces[1] if w not in edge)
            newcost = distance(x, y)
            if newcost is None or newcost >= cost or tuple(sorted((x, y))) in edge_faces:
                continue
            candidates.append(((newcost, newcost - cost, edge), (u, v, x, y), faces))
        accepted = False
        stars = defaultdict(set)
        for i, c in enumerate(cells):
            for v in c["v"]:
                stars[v].add(i)
        for _, (u, v, x, y), old_front in sorted(candidates):
            key = tuple(sorted((int(owner[u]), int(owner[v]))))
            incident = stars[u] & stars[v]
            star_key = (
                u,
                v,
                x,
                y,
                frozenset(
                    (cells[i]["kind"], cells[i]["region"], tuple(cells[i]["v"])) for i in incident
                ),
            )
            if star_key in failed:
                continue
            if any(
                cells[i]["region"] not in (2, 3) or cells[i]["kind"] == "prism" for i in incident
            ):
                rejected["native_prism_or_shell_barrier"] += 1
                continue
            known = {
                int(owner[w])
                for i in incident
                if cells[i]["region"] == 2
                for w in cells[i]["v"]
                if w < len(owner) and int(owner[w]) in frames
            }
            if known != set(key):
                rejected["star_crosses_source_frame"] += 1
                continue
            new_front = [(x, y, v), (x, u, y)]
            local = points.copy()
            children = []
            try:
                for region in (2, 3):
                    part = {i for i in incident if cells[i]["region"] == region}
                    if not part:
                        raise ValueError("missing_material_star")
                    from cap_cavity_remesh import flip_tet_star

                    try:
                        partition = flip_tet_star(
                            local, [cells[i] for i in sorted(part)], (u, v), (x, y)
                        )
                        # Verify the DP boundary together with the opposite
                        # material below before adopting either side.
                        children.extend(partition)
                        continue
                    except ValueError:
                        pass
                    skin = boundary([cells[i] for i in sorted(part)])
                    for face in old_front:
                        k = tuple(sorted(face))
                        if k not in skin:
                            raise ValueError("front_not_on_complete_star")
                        del skin[k]
                    for f in new_front:
                        skin[tuple(sorted(f))] = f if region == 2 else tuple(reversed(f))
                    center = len(local)
                    local.append(kernel_point(local, list(skin.values())).tolist())
                    for f in skin.values():
                        child = dict(
                            kind="tetrahedron" if len(f) == 3 else "pyramid",
                            v=list(reversed(f)) + [center],
                            region=region,
                            part=3 if region == 2 else 4,
                            source=[min(part), -1],
                        )
                        if minimum_jacobian(local, child["kind"], child["v"]) <= 0:
                            raise ValueError("nonpositive_interface_swap_child")
                        children.append(child)
                check = audit(local, children, [cells[i] for i in sorted(incident)])
            except ValueError as error:
                rejected[str(error).split(":")[0]] += 1
                failed.add(star_key)
                continue
            proposed = [c for i, c in enumerate(cells) if i not in incident] + children
            new_signature = (signature - {tuple(sorted(f)) for f in old_front}) | {
                tuple(sorted(f)) for f in new_front
            }
            if new_signature in visited:
                rejected["visited_front"] += 1
                continue
            points, cells = local, proposed
            operations.append(
                dict(
                    edge=list(key),
                    old_diagonal=[u, v],
                    new_diagonal=[x, y],
                    old_distance=distance(u, v),
                    new_distance=distance(x, y),
                    relative_volume_difference=check["relative_volume_difference"],
                )
            )
            if len(operations) % 10 == 0:
                print("outer cap front swaps", len(operations), "cells", len(cells), flush=True)
            accepted = True
            break
        if not accepted:
            break
    check = audit(points, cells, original)
    result = mesh_with_points(mesh, points, cells, {})
    return tag_model(result, controls), dict(
        method="complete actual mixed Rod/BG star interface flips; native prisms and Shell immutable",
        swaps=len(operations),
        operations=operations,
        rejections=dict(rejected),
        audit=check,
        edge_frames_used=False,
    )
