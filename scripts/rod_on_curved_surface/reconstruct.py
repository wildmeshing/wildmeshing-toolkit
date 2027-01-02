"""Replace paired real shell prisms by longitudinal surface-rod prisms."""

from collections import defaultdict, Counter
from pathlib import Path
import copy
import json
import numpy as np
import wildmeshing as wm

from native import audit, cell_faces, from_mesh, minimum_jacobian, oriented_prism, to_mesh, volume
from background import BackgroundCavities, background_interface_audit, kernel_point


def save(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


class PointIndex:
    """Small experiment meshes; bounded NumPy batches avoid a SciPy dependency."""

    def __init__(self, points):
        self.points = np.asarray(points)

    def query(self, points):
        points = np.asarray(points)
        rows = []
        distances = []
        for start in range(0, len(points), 128):
            q = points[start : start + 128]
            d = np.sum((q[:, None, :] - self.points[None, :, :]) ** 2, axis=2)
            ix = np.argmin(d, axis=1)
            rows.extend(ix)
            distances.extend(np.sqrt(d[np.arange(len(q)), ix]))
        return np.asarray(distances), np.asarray(rows)


def locate(tree, points):
    d, rows = tree.query(np.asarray(points))
    if np.max(d) > 1e-9:
        raise ValueError(f"prepared_surface_geometry_not_retained:{np.max(d)}")
    return np.asarray(rows, dtype=int)


def centered_prism_pair(points, A, B, P, Q, mapping):
    caps = [
        [A, P, mapping[P], B, Q, mapping[Q]],
        [A, mapping[P], mapping[A], B, mapping[Q], mapping[B]],
    ]
    return [oriented_prism(points, c) for c in caps]


def export(folder, name, points, cells, attributes):
    attr = {}
    n = len(points)
    for key, value in attributes.items():
        a = np.asarray(value["values"])
        tail = np.full((n - len(a), a.shape[1] if a.ndim > 1 else 1), -1, a.dtype)
        attr[key] = {"values": np.concatenate([a.reshape(len(a), -1), tail])}
    if "vid" in attr and n > len(attributes["vid"]["values"]):
        old = len(attributes["vid"]["values"])
        attr["vid"]["values"][old:, 0] = (
            np.arange(n - old) + np.max(attr["vid"]["values"][:old]) + 1
        )
    mesh = to_mesh(points, cells, attr)
    wm.write_mesh(str(folder / (name + ".msh")), mesh)
    mesh = copy.deepcopy(mesh)
    if "prism" in mesh["cells"]:
        b = mesh["cells"]["prism"]
        b["connectivity"] = np.asarray(b["connectivity"])[:, [0, 2, 1, 3, 5, 4]]
    wm.write_mesh(str(folder / (name + ".vtu")), mesh)


def cone_cell(points, old, splits, source_id):
    if old["kind"] == "pyramid" and tuple(sorted(old["v"][:4])) in splits:
        result = []
        for face in splits[tuple(sorted(old["v"][:4]))]:
            vertices = list(face) + [old["v"][4]]
            if minimum_jacobian(points, "tetrahedron", vertices) < 0:
                vertices[0], vertices[1] = vertices[1], vertices[0]
            if minimum_jacobian(points, "tetrahedron", vertices) <= 0:
                raise ValueError("invalid_frame_pyramid_split")
            result.append(
                dict(
                    kind="tetrahedron",
                    v=vertices,
                    region=old.get("region", 2),
                    part=3 if old.get("region", 2) == 2 else 0,
                    source=[source_id, -1],
                )
            )
        return result
    skin = []
    for f in cell_faces(old):
        for part in splits.get(tuple(sorted(f)), [f]):
            skin.append(tuple(v for v in f if v in set(part)))
    center = len(points)
    points.append(kernel_point(points, skin).tolist())
    p = np.asarray(points)
    result = []
    for face in skin:
        f = list(reversed(face))
        c = dict(
            kind="tetrahedron" if len(f) == 3 else "pyramid",
            v=f + [center],
            region=old.get("region", 2),
            part=2,
            source=[source_id, -1],
        )
        if minimum_jacobian(p, c["kind"], c["v"]) <= 0:
            raise ValueError("joint_cavity_has_no_positive_kernel")
        result.append(c)
    return result


def build_frames(folder, mesh, points):
    report = json.loads((folder / "surface_prepare_report.json").read_text())
    tree = PointIndex(points)
    frames = {}
    by_parent = {}
    for f in report["frames"]:
        if not f.get("bijective", f["bijective_two_sides"]):
            continue
        positions = [f["center"]] + [s["vertices"][0]["point"] for s in f["sides"]]
        rows = locate(tree, positions)
        frames[f["parent_row"]] = dict(
            center=int(rows[0]),
            anchors=list(map(int, rows[1:])),
            original_center=f["center"],
            joint=False,
        )
    prepared = wm.read_mesh(str(folder / "surface_prepared.msh"))
    raw = wm.read_mesh(str(folder / "surface_prepare_input.msh"))
    raw_ids = np.asarray(raw["vertex_attributes"]["vid"]["values"]).ravel().astype(int)
    raw_corr = np.asarray(raw["vertex_attributes"]["corr_input_vid"]["values"]).ravel().astype(int)
    raw_labels = np.asarray(raw["vertex_attributes"]["labels"]["values"]).ravel().astype(int)
    pre_ids = np.asarray(prepared["vertex_attributes"]["vid"]["values"]).ravel().astype(int)
    id_row = {int(v): i for i, v in enumerate(raw_ids)}
    rod_roots = {int(f["parent_vid"]): int(f["parent_row"]) for f in report["frames"]}
    source_rows = set(np.asarray(prepared["cells"]["triangle"]["connectivity"]).ravel())
    for row in source_rows:
        r = id_row[int(pre_ids[row])]
        root = int(raw_ids[r]) if raw_labels[r] == 1 else int(raw_corr[r])
        if root in rod_roots:
            dest = int(locate(tree, [np.asarray(prepared["V"])[row]])[0])
            by_parent[dest] = rod_roots[root]
    original_faces = np.asarray(prepared["cells"]["triangle"]["connectivity"])
    face_rows = locate(tree, np.asarray(prepared["V"])[np.unique(original_faces)])
    rowmap = dict(zip(map(int, np.unique(original_faces)), map(int, face_rows)))
    source_faces = {tuple(sorted(rowmap[int(v)] for v in f)) for f in original_faces}
    neighbors = defaultdict(set)
    for a, b in report["source_rod_edges"]:
        neighbors[a].add(b)
        neighbors[b].add(a)
    centers = {f["parent_row"]: np.asarray(f["center"]) for f in report["frames"]}
    for key, f in frames.items():
        ns = sorted(neighbors[key])
        t = centers[ns[1]] - centers[ns[0]]
        t /= np.linalg.norm(t)
        s = (
            points[f["anchors"][1]] - points[f["anchors"][0]]
            if len(f["anchors"]) == 2
            else points[f["anchors"][0]] - points[f["center"]]
        )
        s -= t * (s @ t)
        s /= np.linalg.norm(s)
        normal = np.cross(t, s)
        normal /= np.linalg.norm(normal)
        if len(f["anchors"]) == 2 and normal[2] < 0:
            normal = -normal
        f.update(
            tangent=t.tolist(),
            side=s.tolist(),
            normal=normal.tolist(),
            fixed_surface_directions=len(f["anchors"]),
        )
    boundary_frames = {
        f["center"]: dict(
            tangent=f["tangent"], normal=f["normal"], anchor_vids=f["anchors"], cycle=False
        )
        for f in frames.values()
        if len(f["anchors"]) == 1
    }
    if boundary_frames:
        from vertex_frame_topology import orient_frames

        all_centers = {
            f["parent_row"]: int(locate(tree, [f["center"]])[0]) for f in report["frames"]
        }
        controls = dict(
            frames={str(k): f for k, f in boundary_frames.items()},
            source_rod_edges=[
                [all_centers[a], all_centers[b]] for a, b in report["source_rod_edges"]
            ],
        )
        oriented, _ = orient_frames(
            dict(
                V=np.asarray(points), vertex_attributes={"vid": dict(values=np.arange(len(points)))}
            ),
            controls,
        )
        for f in frames.values():
            if len(f["anchors"]) == 1:
                g = oriented["frames"][str(f["center"])]
                f.update(tangent=g["tangent"], normal=g["normal"])
    return report, frames, by_parent, source_faces


def reconstruct(
    folder,
    allow_warped_quads=False,
    pair_volume_tolerance=None,
    allow_empty=False,
    joint_vids=(),
    compensate_interface_volume=False,
    input_mesh="shell_prisms.msh",
):
    folder = Path(folder)
    pair_volume_tolerance = (
        (1e-4 if allow_warped_quads else 1e-9)
        if pair_volume_tolerance is None
        else float(pair_volume_tolerance)
    )
    if not np.isfinite(pair_volume_tolerance) or pair_volume_tolerance <= 0:
        raise ValueError("pair volume tolerance must be finite and positive")
    mesh = wm.read_mesh(str(folder / input_mesh))
    points, old = from_mesh(mesh)
    old_audit = audit(points, old)
    preparation, frames, source_parent, source_faces = build_frames(folder, mesh, points)
    excluded = {
        f["parent_row"] for f in preparation["frames"] if int(f["parent_vid"]) in set(joint_vids)
    }
    frames = {k: f for k, f in frames.items() if k not in excluded}
    labels = np.asarray(mesh["vertex_attributes"]["labels"]["values"]).ravel().astype(int)
    ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).ravel().astype(int)
    corr = np.asarray(mesh["vertex_attributes"]["corr_input_vid"]["values"]).ravel().astype(int)
    row_for_id = {int(v): i for i, v in enumerate(ids)}
    input_parent = {
        v: (v if labels[v] == 1 else row_for_id.get(int(corr[v]), -1)) for v in range(len(points))
    }
    # Explicit graph identities survive simwild and are matched to the same input
    # points after the second offset. No edge frames are built.
    joint_centers = {f["parent_row"] for f in preparation["frames"] if f["joint"]} | excluded
    frozen = set()
    fallback_ids = []
    for i, c in enumerate(old):
        roots = {source_parent[input_parent[v]] for v in c["v"] if input_parent[v] in source_parent}
        if roots & joint_centers:
            frozen.update(c["v"])
        if c["kind"] == "tetrahedron" and roots and c.get("region") != 3:
            c["part"] = 3
            fallback_ids.append(i)
    prisms = defaultdict(list)
    for i, c in enumerate(old):
        if c["kind"] != "prism":
            continue
        on = [v for v in c["v"] if labels[v] == 1]
        off = [v for v in c["v"] if labels[v] == 2]
        if len(on) != 3 or len(off) != 3:
            continue
        mapping = {input_parent[v]: v for v in off}
        if set(mapping) != set(on):
            continue
        prisms[tuple(sorted(on))].append((i, mapping))
    removed = set()
    replacements = []
    rejections = Counter()
    patches = []
    volume_diagnostics = []
    background = BackgroundCavities(points, old)
    for a, b in preparation["source_rod_edges"]:
        if a not in frames or b not in frames:
            rejections["joint_or_nonbijective_frame"] += 1
            continue
        A, B = frames[a]["center"], frames[b]["center"]
        for P in frames[a]["anchors"]:
            for Q in frames[b]["anchors"]:
                nodes = {A, B, P, Q}
                tris = [f for f in source_faces if set(f).issubset(nodes)]
                if len(tris) != 2 or set().union(*map(set, tris)) != nodes:
                    continue
                source_by_side = defaultdict(list)
                n = np.asarray(frames[a]["normal"]) + np.asarray(frames[b]["normal"])
                n /= np.linalg.norm(n)
                for f in tris:
                    for i, mapping in prisms.get(tuple(f), []):
                        delta = np.mean([points[mapping[v]] - points[v] for v in f], axis=0)
                        source_by_side[1 if delta @ n > 0 else -1].append((i, mapping))
                # Replace both sides of the original sheet together: their two
                # source triangles become one common quad, with two owners.
                if any(len(source_by_side[s]) != 2 for s in [-1, 1]):
                    rejections["shell_stage_missing_prism_pair"] += 1
                    continue
                proposal = []
                parents = []
                good = True
                for sign in [-1, 1]:
                    pair = source_by_side[sign]
                    mapping = {}
                    for i, m in pair:
                        for v, w in m.items():
                            if v in mapping and mapping[v] != w:
                                good = False
                            mapping[v] = w
                    if not good or set(mapping) != nodes:
                        break
                    if any(i in removed for i, m in pair):
                        good = False
                        break
                    try:
                        new = [
                            dict(
                                kind="prism",
                                v=c,
                                region=2,
                                part=1,
                                source=[pair[0][0], pair[1][0]],
                                stations=[a, b],
                            )
                            for c in centered_prism_pair(points, A, B, P, Q, mapping)
                        ]
                        before = sum(volume(points, old[i]) for i, m in pair)
                        after = sum(volume(points, c) for c in new)
                        relative_error = abs(after - before) / max(abs(before), 1e-30)
                        if relative_error > 1e-9:
                            volume_diagnostics.append(
                                dict(
                                    edge=[a, b],
                                    side=sign,
                                    quad=[A, B, Q, P],
                                    before=before,
                                    after=after,
                                    relative_difference=(after - before) / before,
                                    original_cells=[old[i] for i, m in pair],
                                    new_cells=new,
                                )
                            )
                            if not compensate_interface_volume and (
                                not allow_warped_quads or relative_error > pair_volume_tolerance
                            ):
                                raise ValueError("pair_volume_changed")
                        proposal.extend(new)
                        parents.extend(i for i, m in pair)
                    except ValueError as error:
                        rejections[str(error)] += 1
                        good = False
                        break
                if not good:
                    rejections["incompatible_or_invalid_pair"] += 1
                    continue
                try:
                    bg_proposals = background.propose(proposal, parents)
                except ValueError as error:
                    rejections[str(error)] += 1
                    continue
                background.commit(bg_proposals)
                removed.update(parents)
                replacements.extend(proposal)
                patches.append(
                    dict(
                        edge=[a, b],
                        source_quad=[A, B, Q, P],
                        source_shell_cells=parents,
                        new_rod_prisms=len(proposal),
                    )
                )
    new_triangles = defaultdict(list)
    for c in replacements:
        for f in cell_faces(c):
            if len(f) == 3:
                new_triangles[tuple(sorted(f))].append(f)
    points = points.tolist()
    unchanged = []
    joint_cells = 0
    joint_source = []
    split_pyramids = 0
    coned_prisms = 0
    for i, c in enumerate(old):
        if i in removed or i in background.reserved:
            continue
        splits = {}
        for f in cell_faces(c):
            if len(f) != 4:
                continue
            fs = set(f)
            parts = [v[0] for k, v in new_triangles.items() if len(v) == 1 and set(k).issubset(fs)]
            if len(parts) == 2 and set(parts[0]) | set(parts[1]) == fs:
                splits[tuple(sorted(f))] = parts
        if splits:
            split_pyramids += c["kind"] == "pyramid"
            coned_prisms += c["kind"] == "prism"
            children = cone_cell(points, c, splits, i)
            unchanged.extend(children)
            joint_cells += len(children)
            joint_source.append(i)
        else:
            unchanged.append(c)
    bg_children, bg_records = background.construct(points)
    cells = unchanged + replacements + bg_children
    result = audit(
        points,
        cells,
        old,
        volume_tolerance=1e-9
        if compensate_interface_volume
        else 1e-6
        if allow_warped_quads
        else 1e-9,
        max_quad_warp=1e-3 if allow_warped_quads else 1e-10,
    )
    if not replacements:
        save(
            folder / "reconstruction_failure.json",
            dict(
                reason="no_surface_rod_prism_pairs_reconstructed",
                rejections=dict(rejections),
                volume_diagnostics=volume_diagnostics,
            ),
        )
        if not allow_empty:
            raise ValueError("no_surface_rod_prism_pairs_reconstructed")
    export(folder, "surface_rod_reconstructed", points, cells, mesh["vertex_attributes"])
    result.update(
        method="native sheet-rod preparation, ordinary shell prisms, local paired-prism reorientation",
        frames=frames,
        patches=patches,
        rejections=dict(rejections),
        removed_shell_prisms=len(removed),
        longitudinal_rod_prisms=len(replacements),
        joint_reconstruction_source_cells=joint_source,
        joint_reconstruction_children=joint_cells,
        frame_pyramids_split_without_new_vertices=split_pyramids,
        remaining_prism_transition_cavities=coned_prisms,
        shell_stage_fallback_tet_cells=fallback_ids,
        unmodified_existing_vertices=True,
        centered_configuration_unique=True,
        rod_axis_is_common_prism_edge=True,
        interface_volume_compensated_and_global_volume_checked=compensate_interface_volume,
        fixed_two_surface_directions_per_frame=all(len(f["anchors"]) == 2 for f in frames.values()),
        fixed_surface_directions_per_frame=sorted({len(f["anchors"]) for f in frames.values()}),
        edge_frames_used=False,
        allow_warped_quads=allow_warped_quads,
        pair_volume_diagnostics=volume_diagnostics,
        pair_volume_tolerance=pair_volume_tolerance,
        frozen_joint_vertices=sorted(frozen),
        before=old_audit,
    )
    result["background_cavities"] = bg_records
    result["background_interface"] = background_interface_audit(points, cells)
    save(folder / "reconstruction_report.json", result)
    # Complete lineage and frames for the following native-quad refinement and
    # vertex-frame radius fit. This is an experiment checkpoint, not old tet IDs.
    save(
        folder / "reconstruction_state.json",
        dict(
            points=points,
            cells=cells,
            frames=frames,
            source_parent={str(k): v for k, v in source_parent.items()},
            input_parent={str(k): v for k, v in input_parent.items()},
            frozen=sorted(frozen),
        ),
    )
    print(
        "reconstructed",
        len(replacements),
        "rod prisms;",
        len(fallback_ids),
        "recorded fallback tets",
        flush=True,
    )
    return result
