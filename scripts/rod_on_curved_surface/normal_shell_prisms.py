"""Emit native normal-shell columns with conforming rod-cap/BG transitions.

Candidates and their exact three-tet partitions come from the repository's
prism_candidates_for_smoothing API. Unclaimed rod-cap band tets are a transition
material, rather than a reason to mark away the neighboring shell column.
"""

from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm

from background import kernel_point
from native import from_mesh, owners, boundary, minimum_jacobian, audit
from pipeline_input import save, verify_source, selected
from reconstruct import export


def construct(folder):
    folder = Path(folder)
    mesh = wm.read_mesh(str(folder / "native_shell_candidate_tets.msh"))
    p, old = from_mesh(mesh)
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1)
    rows = {int(v): i for i, v in enumerate(ids)}
    source = {tuple(sorted(int(ids[v]) for v in c["v"])): i for i, c in enumerate(old)}
    native = json.loads((folder / "native_candidate_report.json").read_text())
    locked = {source[tuple(sorted(t))] for t in native.get("protected_source_tets", [])}
    candidates = []
    rejections = Counter()
    for j, c in enumerate(json.loads((folder / "native_shell_candidates.json").read_text())):
        vertices = [rows[v] for v in c["vertices"]]
        if c.get("protected_joint"):
            rejections["protected_joint_candidate"] += 1
            continue
        if (
            c["minimum_Jacobian"] is None
            or not np.isfinite(c["minimum_Jacobian"])
            or c["minimum_Jacobian"] <= 0
            or minimum_jacobian(p, "prism", vertices) <= 0
        ):
            rejections["nonpositive_native_candidate"] += 1
            continue
        parents = {source[tuple(sorted(t))] for t in c["source_tets"]}
        if len(parents) != 3 or any(old[i]["region"] != 2 for i in parents):
            raise ValueError("a native shell candidate lost its actual band partition")
        candidates.append(
            dict(
                cell=dict(kind="prism", v=vertices, region=2, part=0, source=[min(parents), -1]),
                parents=parents,
                id=j,
                boundary=boundary([old[i] for i in sorted(parents)]),
            )
        )
    faces = owners(old)
    stars = defaultdict(set)
    for i, c in enumerate(old):
        for a in c["v"]:
            for b in c["v"]:
                if a < b:
                    stars[(a, b)].add(i)
    active = set(range(len(candidates)))
    history = []

    def plan(active):
        claimed = {}
        for k in active:
            for i in candidates[k]["parents"]:
                if i in claimed:
                    raise ValueError("native shell source partitions overlap")
                claimed[i] = k
        chosen = [candidates[k]["cell"] for k in sorted(active)]
        keys = sorted(active)
        groups = []
        for items in owners(chosen).values():
            if len(items) != 1:
                continue
            index, f = items[0]
            if len(f) != 4:
                continue
            owner = keys[index]
            nodes = set(f)
            covers = [q for q in candidates[owner]["boundary"] if len(q) == 3 and set(q) <= nodes]
            if len(covers) != 2 or set(covers[0]) | set(covers[1]) != nodes:
                return None, dict(reason="normal_quad_missing_source_cover", owners=[owner])
            outside = {
                i for q in covers for i, _ in faces[q] if i not in candidates[owner]["parents"]
            }
            if not outside and all(len(faces[q]) == 1 for q in covers):
                continue
            if len(outside) != 2 or any(i in claimed for i in outside):
                return None, dict(reason="normal_quad_reaches_another_column", owners=[owner])
            if outside & locked:
                return None, dict(reason="normal_quad_touches_joint", owners=[owner])
            materials = {old[i]["region"] for i in outside}
            if len(materials) != 1:
                return None, dict(reason="normal_quad_crosses_materials", owners=[owner])
            material = materials.pop()
            diagonal = tuple(sorted(set(covers[0]) & set(covers[1])))
            available = {
                i
                for i in stars[diagonal]
                if i not in claimed and i not in locked and old[i]["region"] == material
            }
            cavity = set()
            todo = [min(outside)]
            while todo:
                i = todo.pop()
                if i in cavity:
                    continue
                cavity.add(i)
                for q in boundary([old[i]]):
                    todo.extend(j for j, _ in faces[q] if j in available and j not in cavity)
            if not outside <= cavity:
                return None, dict(reason="normal_quad_disconnected_transition", owners=[owner])
            # A full connected material sector is required. Never cut a mixed
            # material star or steal the exact partition of another column.
            target = dict(face=f, covers=covers, owner=owner)
            group = dict(cells=cavity, targets=[target], region=material)
            for g in list(groups):
                if not g["cells"] & cavity:
                    continue
                if g["region"] != material:
                    raise ValueError("overlapping transition materials")
                group["cells"].update(g["cells"])
                group["targets"].extend(g["targets"])
                groups.remove(g)
            groups.append(group)
        points = p.tolist()
        children = []
        removed = set(claimed)
        records = []
        reserved = {i for g in groups for i in g["cells"]}
        for g in groups:
            initial_size = len(g["cells"])

            def make_skin(cavity):
                skin = boundary([old[i] for i in sorted(cavity)])
                for target in g["targets"]:
                    for q in target["covers"]:
                        if q not in skin:
                            raise ValueError("normal_transition_cover_not_on_boundary")
                        del skin[q]
                    skin[tuple(sorted(target["face"]))] = tuple(reversed(target["face"]))
                return skin

            center = None
            for growth in range(4):
                skin = make_skin(g["cells"])
                try:
                    center = kernel_point(points, list(skin.values()))
                    break
                except ValueError:
                    pass
                if growth == 3:
                    break
                neighbors = {
                    j
                    for q in boundary([old[i] for i in sorted(g["cells"])])
                    for j, _ in faces[q]
                    if j not in claimed
                    and j not in reserved
                    and j not in locked
                    and j not in g["cells"]
                    and old[j]["region"] == g["region"]
                }
                if not neighbors:
                    break
                # First try a single local neighbor; otherwise grow one full
                # material-homogeneous face ring. Other columns/cavities stay fixed.
                for neighbor in sorted(neighbors):
                    trial = g["cells"] | {neighbor}
                    trial_skin = make_skin(trial)
                    try:
                        center = kernel_point(points, list(trial_skin.values()))
                    except ValueError:
                        continue
                    g["cells"] = trial
                    skin = trial_skin
                    break
                if center is not None:
                    break
                g["cells"].update(neighbors)
            if center is None:
                return None, dict(
                    reason="normal_transition_no_positive_kernel",
                    owners=sorted({t["owner"] for t in g["targets"]}),
                    cavity_tets=len(g["cells"]),
                    material=g["region"],
                )
            reserved.update(g["cells"])
            apex = len(points)
            points.append(center.tolist())
            local = []
            local_points = np.asarray(points)
            for f in skin.values():
                cell = dict(
                    kind="tetrahedron" if len(f) == 3 else "pyramid",
                    v=list(reversed(f)) + [apex],
                    region=g["region"],
                    part=4 if g["region"] == 3 else 3 if len(f) == 3 else 2,
                    source=[min(g["cells"]), -1],
                )
                if minimum_jacobian(local_points, cell["kind"], cell["v"]) <= 0:
                    return None, dict(
                        reason="nonpositive_normal_transition",
                        owners=sorted({t["owner"] for t in g["targets"]}),
                    )
                local.append(cell)
            children.extend(local)
            removed.update(g["cells"])
            records.append(
                dict(
                    material=g["region"],
                    source_tets=sorted(g["cells"]),
                    quads=len(g["targets"]),
                    new_cells=len(local),
                    growth_tets=len(g["cells"]) - initial_size,
                )
            )
        cells = [c for i, c in enumerate(old) if i not in removed] + chosen + children
        check = audit(points, cells, old)
        return (points, cells, check, records), None

    for attempt in range(len(candidates) + 1):
        result, failure = plan(active)
        if result is not None:
            break
        owners_to_remove = set(failure["owners"]) & active
        if not owners_to_remove:
            raise ValueError("normal shell transition fallback made no progress")
        history.append(failure)
        rejections[failure["reason"]] += len(owners_to_remove)
        print(
            "normal shell fallback",
            failure["reason"],
            "columns",
            len(owners_to_remove),
            "remaining",
            len(active) - len(owners_to_remove),
            flush=True,
        )
        active -= owners_to_remove
    if result is None:
        raise ValueError("no conforming native shell-column selection")
    points, cells, check, records = result
    carrier = []
    if "triangle" in mesh["cells"]:
        carrier = [tuple(sorted(map(int, t))) for t in selected(mesh, "triangle", "sheet")]
        actual = owners(cells)
        if any(t not in actual for t in carrier):
            raise ValueError("normal shell reconstruction erased a source sheet triangle")
    export(folder, "shell_prisms", points, cells, mesh["vertex_attributes"])
    verify_source(
        wm.read_mesh(str(folder / "shell_prisms.msh")), wm.read_mesh(str(folder / "rod.msh"))
    )
    report = dict(
        method="native normal-shell candidates; homogeneous unclaimed-band and BG pyramid transitions",
        native_candidate_count=len(candidates),
        prisms=len(active),
        rejected_candidates=len(candidates) - len(active),
        candidate_rejections=dict(rejections),
        transition_fallbacks=history,
        transition_regions=records,
        open_boundary=native["open_boundary"],
        source_partitions_from_native_prism_code=True,
        source_carrier_triangles_preserved=len(carrier),
        boundary_fiber_preparation=native.get("boundary_fiber_preparation", {}),
        existing_vertex_positions_unchanged=True,
        edge_frames_used=False,
        audit=check,
    )
    save(folder / "normal_shell_report.json", report)
    save(
        folder / "shell_prisms.json",
        dict(
            shell_stage=report,
            open_boundary=native["open_boundary"],
            layers=[],
            source_rod_edges=[],
        ),
    )
    print(
        "native normal shell columns",
        len(active),
        "/",
        len(candidates),
        "transition groups",
        len(records),
        flush=True,
    )
    return report
