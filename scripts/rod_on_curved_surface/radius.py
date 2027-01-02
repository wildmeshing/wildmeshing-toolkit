"""Flat-quad refinement and two-arc radius fitting using only vertex frames."""

from collections import Counter, defaultdict
from pathlib import Path
import copy
import json
import numpy as np
import wildmeshing as wm

from native import (
    FACES,
    amips,
    audit,
    boundary,
    minimum_jacobian,
    oriented_prism,
    owners,
    volume,
    same_boundary,
    CellValidity,
)
from reconstruct import export, save
from background import background_interface_audit, HarmonicBackground, HarmonicBackgroundGraph
from degree_alignment import align_maximum


def edge_key(a, b):
    return tuple(sorted((int(a), int(b))))


def pyramid_split_edges(cell, edges):
    v = cell["v"]
    touched = {e for e in edges if all(x in v for x in e)}
    options = [
        {edge_key(v[0], v[1]), edge_key(v[2], v[3])},
        {edge_key(v[1], v[2]), edge_key(v[3], v[0])},
    ]
    return next((i for i, pair in enumerate(options) if touched == pair), None)


def refine(points, cells, frames, vertex_frames, requested_edges=None):
    p = np.asarray(points)
    face_owners = owners(cells)
    requested = set()
    for c in cells:
        if c.get("part") != 1:
            continue
        a, b = c["stations"]
        v = c["v"]
        outer = tuple(sorted((v[1], v[2], v[5], v[4])))
        if len(face_owners[outer]) == 1 or any(
            cells[i].get("region") == 3 for i, f in face_owners[outer]
        ):
            requested.add((a, edge_key(v[1], v[2])))
            requested.add((b, edge_key(v[4], v[5])))
    if requested_edges is not None:
        requested = set(requested_edges)
    # A section-edge split is shared by both adjacent rod layers. Propagate its
    # partner to the next section until every prism has two matching new nodes.
    changed = True
    while changed:
        changed = False
        for c in cells:
            if c.get("part") != 1:
                continue
            a, b = c["stations"]
            v = c["v"]
            ka = (a, edge_key(v[1], v[2]))
            kb = (b, edge_key(v[4], v[5]))
            if (ka in requested) != (kb in requested):
                requested.update([ka, kb])
                changed = True
    edges = {edge for frame, edge in requested}
    for c in cells:
        if c["kind"] == "tetrahedron" or c.get("part") == 1:
            continue
        if c["kind"] == "pyramid" and pyramid_split_edges(c, edges) is not None:
            continue
        if any(a in c["v"] and b in c["v"] for a, b in edges):
            return (
                points,
                cells,
                dict(applied=False, reason="split_reaches_unhandled_native_shell_cell"),
            )
    result_points = p.tolist()
    mid = {}
    for frame, e in sorted(requested):
        if e not in mid:
            mid[e] = len(result_points)
            result_points.append(p[list(e)].mean(0).tolist())
            vertex_frames[mid[e]] = frame
    result = []
    rod_parents = 0
    tet_splits = 0
    pyramid_splits = 0
    bg_tet_splits = 0
    for c in cells:
        if c.get("part") == 1:
            v = c["v"]
            e0 = edge_key(v[1], v[2])
            e1 = edge_key(v[4], v[5])
            if e0 in mid and e1 in mid:
                for vertices in [
                    [v[0], v[1], mid[e0], v[3], v[4], mid[e1]],
                    [v[0], mid[e0], v[2], v[3], mid[e1], v[5]],
                ]:
                    child = copy.deepcopy(c)
                    child["v"] = oriented_prism(result_points, vertices)
                    result.append(child)
                rod_parents += 1
                continue
        if c["kind"] == "pyramid":
            choice = pyramid_split_edges(c, set(mid))
            if choice is not None:
                v = c["v"]
                base = v[:4] if choice == 0 else v[1:4] + v[:1]
                a, b, d, e = base
                m0 = mid[edge_key(a, b)]
                m1 = mid[edge_key(d, e)]
                for vertices in [[a, m0, m1, e, v[4]], [m0, b, d, m1, v[4]]]:
                    child = copy.deepcopy(c)
                    child["v"] = vertices
                    if minimum_jacobian(result_points, "pyramid", vertices) <= 0:
                        raise ValueError("invalid_propagated_pyramid_split")
                    result.append(child)
                pyramid_splits += 1
                continue
        if c["kind"] == "tetrahedron":
            children = [copy.deepcopy(c)]
            for (a, b), m in mid.items():
                next_children = []
                for child in children:
                    if a not in child["v"] or b not in child["v"]:
                        next_children.append(child)
                        continue
                    for endpoint in [a, b]:
                        new = copy.deepcopy(child)
                        new["v"] = [m if v == endpoint else v for v in child["v"]]
                        if minimum_jacobian(result_points, "tetrahedron", new["v"]) <= 0:
                            raise ValueError("invalid_propagated_tet_split")
                        next_children.append(new)
                    tet_splits += 1
                    bg_tet_splits += c.get("region") == 3
                children = next_children
            result.extend(children)
            continue
        result.append(copy.deepcopy(c))
    has_background = any(c.get("region") == 3 for c in cells)
    check = audit(result_points, result, cells, check_boundary=has_background)
    # Every added boundary node is an exact midpoint on its original edge, and
    # all incident tet/rod cells were split. This is a conforming subdivision.
    check.update(
        applied=True,
        new_vertices=len(mid),
        split_rod_prisms=rod_parents,
        propagated_tet_edge_splits=tet_splits,
        original_geometry_preserved=True,
    )
    check.update(
        propagated_pyramid_splits=pyramid_splits, propagated_background_tet_splits=bg_tet_splits
    )
    return result_points, result, check


def vertex_profiles(points, cells, frames):
    profiles = defaultdict(set)
    for c in cells:
        if c.get("part") != 1:
            continue
        for station, tri in zip(c["stations"], [c["v"][:3], c["v"][3:]]):
            profiles[station].add(tuple(sorted(tri)))
    answer = {}
    for station, triangles in profiles.items():
        counts = Counter(edge_key(t[j], t[(j + 1) % 3]) for t in triangles for j in range(3))
        answer[station] = set(v for e, n in counts.items() if n == 1 for v in e)
    return answer


def frame_basis(points, frame):
    center = np.asarray(points[frame["center"]])
    t = np.asarray(frame["tangent"], dtype=float)
    t /= np.linalg.norm(t)
    u = np.asarray(points[frame["anchors"][0]]) - center
    u -= t * (u @ t)
    u /= np.linalg.norm(u)
    v = np.cross(t, u)
    if v @ np.asarray(frame["normal"]) < 0:
        v = -v
    if len(frame["anchors"]) == 1:
        angle = 2 * np.pi
    else:
        second = np.asarray(points[frame["anchors"][1]]) - center
        angle = float(np.arctan2(second @ v, second @ u) % (2 * np.pi))
    return center, t, u, v, angle


def errors(points, vertex_frames, frames, radius, movable=None):
    radii = []
    planes = []
    for v, key in vertex_frames.items():
        if movable is not None and v not in movable:
            continue
        f = frames[key]
        center, t, u, w, angle = frame_basis(points, f)
        q = np.asarray(points[v]) - center
        planes.append(abs(q @ t))
        radii.append(np.hypot(q @ u, q @ w) / radius - 1)
    return dict(
        samples=len(radii),
        radius_RMS=float(np.sqrt(np.mean(np.square(radii)))) if radii else 0,
        radius_max=float(np.max(np.abs(radii))) if radii else 0,
        maximum_frame_plane_error=float(max(planes, default=0.0)),
    )


def skin_error(points, cells, preparation, radius):
    centers = {f["parent_row"]: np.asarray(f["center"]) for f in preparation["frames"]}
    a = np.array([centers[x] for x, y in preparation["source_rod_edges"]])
    b = np.array([centers[y] for x, y in preparation["source_rod_edges"]])
    d = b - a
    samples = []
    for key, items in owners(cells).items():
        rod = [(i, f) for i, f in items if cells[i].get("part") == 1]
        if not rod or not (len(items) == 1 or any(cells[i].get("region") == 3 for i, f in items)):
            continue
        f = np.asarray(points)[list(rod[0][1])]
        samples.extend(f)
        samples.append(f.mean(0))
        samples.extend((f + np.roll(f, -1, axis=0)) / 2)
    if not samples:
        return dict(samples=0)
    p = np.asarray(samples)
    q = p[:, None, :] - a
    parameter = np.clip(np.einsum("nei,ei->ne", q, d) / np.sum(d * d, axis=1), 0, 1)
    dist = np.linalg.norm(q - parameter[:, :, None] * d, axis=2).min(axis=1)
    relative = dist / radius - 1
    return dict(
        samples=len(p),
        relative_RMS=float(np.sqrt(np.mean(relative**2))),
        relative_max=float(np.abs(relative).max()),
        sampling="rod-prism exterior vertices, edge midpoints and face centers; distance to embedded centerline segments",
    )


def fit(
    folder,
    rounds=None,
    iterations=30,
    amips_cap=False,
    source_prefix="shell_prisms",
    profile_rings=None,
    radius=0.1,
):
    if not np.isfinite(radius) or radius <= 0:
        raise ValueError("rod radius must be finite and positive")
    folder = Path(folder)
    state = json.loads((folder / "reconstruction_state.json").read_text())
    points = state["points"]
    cells = state["cells"]
    frames = {int(k): v for k, v in state["frames"].items()}
    source_parent = {int(k): v for k, v in state["source_parent"].items()}
    input_parent = {int(k): v for k, v in state["input_parent"].items()}
    frozen = set(state["frozen"])
    original = (
        wm.load(str(folder / source_prefix))["mesh"]
        if source_prefix == "shell_prisms"
        else wm.read_mesh(str(folder / (source_prefix + ".msh")))
    )
    attributes = original["vertex_attributes"]
    labels = np.asarray(attributes["labels"]["values"]).ravel().astype(int)
    active = set(v for c in cells for v in c["v"])
    vertex_frames = {}
    alignment = None
    aligned_vertices = {}
    if rounds is None:
        assignment = {
            v: source_parent[p]
            for v, p in input_parent.items()
            if p in source_parent and source_parent[p] in frames and labels[v] in [1, 2]
        }
        preparation = json.loads((folder / "surface_prepare_report.json").read_text())
        points, cells, aligned_vertices, alignment = align_maximum(
            points, cells, frames, assignment, preparation["source_rod_edges"]
        )
        save(folder / "degree_alignment_report.json", alignment)
    for v, p in input_parent.items():
        if v in active and labels[v] == 2 and p in source_parent and source_parent[p] in frames:
            vertex_frames[v] = source_parent[p]
    profiles = (
        {int(k): set(v) for k, v in profile_rings.items()}
        if profile_rings is not None
        else {int(k): set(r["ring"]) for k, r in alignment["after"].items() if r["valid"]}
        if alignment is not None
        else vertex_profiles(points, cells, frames)
    )
    for key, vs in profiles.items():
        for v in vs:
            vertex_frames[v] = key
    vertex_frames.update(aligned_vertices)
    # Partial rod sectors can expose their center at a joint. It is an input
    # centerline point, not a sample of the intended circular exterior.
    for f in frames.values():
        vertex_frames.pop(f["center"], None)
    refinements = []
    for round_ in range(rounds or 0):
        points, cells, report = refine(points, cells, frames, vertex_frames)
        refinements.append(report)
        if not report["applied"]:
            break
    export(folder, "surface_rod_refined", points, cells, attributes)
    profiles = (
        {int(k): set(v) for k, v in profile_rings.items()}
        if profile_rings is not None
        else {int(k): set(r["ring"]) for k, r in alignment["after"].items() if r["valid"]}
        if alignment is not None
        else vertex_profiles(points, cells, frames)
    )
    # Own joint points stay fixed. Regular-frame ports incident to a joint can
    # move with that joint cavity, checked against all its incident native cells.
    fixed = set(frozen) - set(vertex_frames)
    fixed.update(int(v) for v in np.flatnonzero(labels == 1))
    for f in frames.values():
        fixed.update(f["anchors"])
        fixed.add(f["center"])
    fixed.update(state.get("immutable_vertices", []))
    movable = set(vertex_frames) - fixed
    targets = {}
    arcs = {}
    # The two surface anchors fix the angular boundaries. Each of their two
    # arcs is smoothed separately; nothing is transported through edge frames.
    for key, vs in profiles.items():
        f = frames[key]
        center, t, u, w, cut = frame_basis(points, f)
        for lower, upper in [(0.0, cut), (cut, 2 * np.pi)]:
            row = []
            for v in vs:
                if v in f["anchors"]:
                    continue
                q = np.asarray(points[v]) - center
                angle = float(np.arctan2(q @ w, q @ u) % (2 * np.pi))
                if lower < angle < upper:
                    row.append((angle, v))
            row.sort()
            for j, (angle, v) in enumerate(row):
                uniform = lower + (upper - lower) * (j + 1) / (len(row) + 1)
                theta = 0.25 * angle + 0.75 * uniform
                targets[v] = center + radius * (np.cos(theta) * u + np.sin(theta) * w)
                arcs[v] = (lower, upper)
    for v, key in vertex_frames.items():
        if v in targets or v in fixed:
            continue
        center, t, u, w, cut = frame_basis(points, frames[key])
        q = np.asarray(points[v]) - center
        angle = float(np.arctan2(q @ w, q @ u) % (2 * np.pi))
        targets[v] = center + radius * (np.cos(angle) * u + np.sin(angle) * w)
        arcs[v] = (0.0, cut) if angle < cut else (cut, 2 * np.pi)
    points = np.asarray(points)
    entry = points.copy()
    neighbors = defaultdict(list)
    for i, c in enumerate(cells):
        for v in c["v"]:
            neighbors[v].append(i)
    before = errors(points, vertex_frames, frames, radius, movable)
    all_before = errors(points, vertex_frames, frames, radius)
    preparation = json.loads((folder / "surface_prepare_report.json").read_text())
    skin_before = skin_error(points, cells, preparation, radius)
    # The current experiment ignores AMIPS during movement by default. The old
    # per-cell ceiling remains opt-in for reproducing the earlier comparison.
    quality_limits = {}
    if amips_cap:
        for kind in FACES:
            indices = [i for i, c in enumerate(cells) if c["kind"] == kind]
            if not indices:
                continue
            energies = amips(points, kind, [cells[i]["v"] for i in indices])
            for i, e in zip(indices, energies):
                quality_limits[i] = 100.0 * (1 - 1e-9) if e < 100 else float(e) * (1 + 1e-10)

    def quality_allowed(incident):
        if not amips_cap:
            return True
        for kind in FACES:
            indices = [i for i in incident if cells[i]["kind"] == kind]
            if not indices:
                continue
            energies = amips(points, kind, [cells[i]["v"] for i in indices])
            if any(e > quality_limits[i] for i, e in zip(indices, energies)):
                return False
        return True

    history = []
    accepted = 0
    failed = set()
    fallback_vertices = set()
    bg_graph = HarmonicBackgroundGraph(cells) if any(c.get("region") == 3 for c in cells) else None
    extension = (
        HarmonicBackground(
            points, cells, movable, fixed=fixed, freeze_extreme_amips=amips_cap, graph=bg_graph
        )
        if bg_graph
        else None
    )
    coupled_moves = 0
    coupled_history = []
    local_extensions = (
        {
            v: HarmonicBackground(
                points,
                cells,
                {v},
                fixed=fixed | (movable - {v}),
                rings=1,
                freeze_extreme_amips=amips_cap,
                graph=bg_graph,
            )
            for v in movable
            if v in targets
        }
        if extension
        else {}
    )
    global_validity = CellValidity(cells, extension.cells) if extension else None
    local_validity = {
        v: CellValidity(cells, local_extensions[v].cells if v in local_extensions else neighbors[v])
        for v in movable
        if v in targets
    }
    local_bg_steps = 0
    for c in cells:
        if c.get("part") == 3:
            fallback_vertices.update(c["v"])
    for iteration in range(iterations):
        moves = 0
        maximum_step = 0.0
        if extension is not None and iteration % 5 == 0:
            known = {v: targets[v] - points[v] for v in movable if v in targets}
            bg_delta = extension.displacement(known)
            vertices = sorted(known) + extension.vertices
            delta = (
                np.vstack([*[known[v] for v in sorted(known)], *bg_delta])
                if vertices
                else np.empty((0, 3))
            )
            start = points[vertices].copy()
            if len(delta) and np.linalg.norm(delta) > 1e-10:
                committed = False
                for backtrack in range(28):
                    points[vertices] = start + 2.0 ** (-backtrack) * delta
                    if global_validity(points) and quality_allowed(extension.cells):
                        committed = True
                        coupled_moves += 1
                        maximum_step = float(
                            np.max(np.linalg.norm(points[vertices] - start, axis=1))
                        )
                        coupled_history.append(
                            dict(
                                iteration=iteration,
                                step=2.0 ** (-backtrack),
                                maximum_step=maximum_step,
                            )
                        )
                        moves += 1
                        break
                    points[vertices] = start
                if not committed:
                    points[vertices] = start
        for v in sorted(movable):
            if v not in targets:
                continue
            old = points[v].copy()
            goal = targets[v]
            if np.linalg.norm(goal - old) < 1e-9:
                continue
            center, t, u, w, cut = frame_basis(points, frames[vertex_frames[v]])
            old_error = np.sum((old - goal) ** 2)
            committed = False
            local = local_extensions.get(v)
            local_vertices = [v] + local.vertices if local else [v]
            local_start = points[local_vertices].copy()
            local_delta = (
                np.vstack([goal - old, *local.displacement({v: goal - old})])
                if local
                else np.array([goal - old])
            )
            incident = local.cells if local else neighbors[v]
            for backtrack in range(28):
                candidate = old + 2.0 ** (-backtrack) * (goal - old)
                q = candidate - center
                theta = float(np.arctan2(q @ w, q @ u) % (2 * np.pi))
                lower, upper = arcs[v]
                if not lower < theta < upper:
                    continue
                points[local_vertices] = local_start + 2.0 ** (-backtrack) * local_delta
                if local_validity[v](points) and quality_allowed(incident):
                    if np.sum((candidate - goal) ** 2) < old_error:
                        committed = True
                        moves += 1
                        maximum_step = max(maximum_step, float(np.linalg.norm(candidate - old)))
                        if local and local.vertices:
                            local_bg_steps += 1
                        break
                points[local_vertices] = local_start
            if not committed:
                points[local_vertices] = local_start
                failed.add(v)
        accepted += moves
        history.append(
            dict(
                iteration=iteration,
                moves=moves,
                maximum_step=maximum_step,
                **errors(points, vertex_frames, frames, radius, movable),
            )
        )
        print(
            "radius iteration", iteration, "moves", moves, "maximum step", maximum_step, flush=True
        )
        if not moves or maximum_step < 1e-8:
            break
    final = audit(points, cells)
    has_background = any(c.get("region") == 3 for c in cells)
    if has_background:
        # Radius fitting changes the internal material interface, never the
        # ambient outer boundary or the complete ambient volume.
        same_boundary(points, state["cells"], cells)
        exterior_vertices = list({v for f in boundary(cells).values() for v in f})
        exterior_displacement = float(
            np.max(np.linalg.norm(points[exterior_vertices] - entry[exterior_vertices], axis=1))
        )
        if exterior_displacement != 0:
            raise ValueError("ambient_exterior_vertex_moved")
        final["ambient_exterior_unchanged"] = True
        final["ambient_exterior_displacement"] = exterior_displacement
        initial_volume = sum(volume(entry, c) for c in cells)
        final["ambient_relative_volume_change"] = abs(final["volume"] - initial_volume) / abs(
            initial_volume
        )
        if final["ambient_relative_volume_change"] > 1e-9:
            raise ValueError("radius_fit_changed_ambient_volume")
    fixed_displacement = (
        float(np.max(np.linalg.norm(points[list(fixed)] - entry[list(fixed)], axis=1)))
        if fixed
        else 0
    )
    if fixed_displacement != 0:
        raise ValueError("fixed_surface_anchor_or_joint_moved")
    after = errors(points, vertex_frames, frames, radius, movable)
    all_after = errors(points, vertex_frames, frames, radius)
    quality = {}
    for kind in FACES:
        selected = [c for c in cells if c["kind"] == kind]
        if not selected:
            continue
        q = amips(points, kind, [c["v"] for c in selected])
        parts = np.array([c.get("part", 0) for c in selected])
        for part in np.unique(parts):
            v = q[parts == part]
            quality[f"{part}_{kind}"] = dict(
                count=len(v),
                mean=float(v.mean()),
                maximum=float(v.max()),
                over100=int((v > 100).sum()),
            )
    export(folder, "surface_rod_radius_fit", points, cells, attributes)
    fixed_counts = {str(k): len(f["anchors"]) for k, f in frames.items()}
    report = dict(
        method="fixed surface directions; independent arc targets in vertex frames; native-cell-positive line search",
        fixed_surface_directions_by_frame=fixed_counts,
        edge_frames_used=False,
        refinement=refinements,
        requested_split_rounds=rounds,
        radius=radius,
        degree_alignment=alignment,
        radius_profile_source="carried_surface_seeded_volume_rings"
        if profile_rings is not None
        else (
            "complete_mixed_cell_section" if alignment is not None else "longitudinal_prism_caps"
        ),
        amips_used_for_acceptance=amips_cap,
        amips_used_for_background_freezing=amips_cap,
        quality_acceptance="per-cell integrated native AMIPS <= max(100, value before radius fit)"
        if amips_cap
        else "none; native Jacobian positivity only",
        before=before,
        after=after,
        all_frame_vertices_before=all_before,
        all_frame_vertices_after=all_after,
        exterior_skin_before=skin_before,
        exterior_skin_after=skin_error(points, cells, preparation, radius),
        quality_by_part=quality,
        accepted_moves=accepted,
        blocked_vertices=sorted(failed),
        fixed_surface_and_joint_displacement=fixed_displacement,
        movable_vertices=len(movable),
        movable_fallback_tet_vertices=len(movable & fallback_vertices),
        moved_fallback_tet_vertices=int(
            sum(np.linalg.norm(points[v] - entry[v]) > 1e-12 for v in fallback_vertices)
        ),
        maximum_fallback_tet_vertex_displacement=max(
            (float(np.linalg.norm(points[v] - entry[v])) for v in fallback_vertices), default=0.0
        ),
        history=history,
        audit=final,
        background_interface=background_interface_audit(points, cells),
        background_coupled_steps=coupled_moves,
        background_coupled_history=coupled_history,
        background_local_coupled_steps=local_bg_steps,
        background_free_vertices=len(extension.vertices) if extension else 0,
        maximum_background_displacement=float(
            np.max(np.linalg.norm(points[extension.vertices] - entry[extension.vertices], axis=1))
        )
        if extension and extension.vertices
        else 0.0,
        radius_target_reached=all_after["radius_max"] <= 0.01,
        scope="radius-fit prototype; native positivity is enforced; AMIPS is diagnostic only"
        if not amips_cap
        else "radius-fit prototype; native positivity and a quality ceiling are enforced; inherited bad cells and blocked radius targets remain",
    )
    save(folder / "radius_report.json", report)
    save(
        folder / "radius_state.json",
        dict(
            points=points.tolist(),
            cells=cells,
            frames=frames,
            vertex_frames={str(k): v for k, v in vertex_frames.items()},
            frozen=sorted(fixed),
        ),
    )
    print(
        "radius RMS",
        before["radius_RMS"],
        "->",
        after["radius_RMS"],
        "after",
        len(refinements),
        "quad split rounds",
        flush=True,
    )
    return report
