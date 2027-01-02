"""Repair BG topology before retrying blocked sheet-rail contractions."""

import json
import shutil
from pathlib import Path
import numpy as np
import wildmeshing as wm


def repair(out, cfg, rounds=2):
    from scipy.spatial import cKDTree
    from pipeline_input import helper as call_helper
    from joint_skin import triangle_distances
    from surface_collapse import samples

    out = Path(out)
    raw = wm.read_mesh(str(out / "surface_prepare_input.msh"))
    source = wm.read_mesh(str(out / "rod.msh"))
    reference = wm.read_mesh(str(out / "sheet.msh"))
    raw_ids = np.asarray(raw["vertex_attributes"]["vid"]["values"]).reshape(-1).astype(int)
    raw_rows = {int(v): i for i, v in enumerate(raw_ids)}
    attempts = []
    archive = out / "diagnostics/before_bijection_bg_repair"
    archive.mkdir(parents=True, exist_ok=True)
    for name in ["surface_prepared.msh", "surface_prepare_report.json"]:
        if not (archive / name).exists():
            shutil.copy2(out / name, archive / name)
    for iteration in range(rounds):
        before = json.loads((out / "surface_prepare_report.json").read_text())
        regular = sum(not f["joint"] for f in before["frames"])
        if before["bijective_regular_frames"] == regular:
            break
        target = out / "surface_prepared_repaired.msh"
        report_path = out / "surface_prepare_repaired_report.json"
        reuse = (
            target.exists()
            and report_path.exists()
            and target.stat().st_mtime > (out / "surface_prepared.msh").stat().st_mtime
        )
        if not reuse:
            mesh = wm.read_mesh(str(out / "surface_prepared.msh"))
            ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1).astype(int)
            # Early checkpoints exported just VID. The original correspondence
            # is unchanged for all surviving rail vertices and can be restored.
            for key in ["labels", "corr_input_vid"]:
                if key not in mesh["vertex_attributes"]:
                    mesh["vertex_attributes"][key] = dict(
                        values=np.asarray(raw["vertex_attributes"][key]["values"])[
                            [raw_rows[int(v)] for v in ids]
                        ]
                    )
            n = len(mesh["cells"]["tetrahedron"]["connectivity"])
            mesh["cells"]["tetrahedron"]["attributes"]["tags"] = dict(
                values=np.column_stack(
                    [np.zeros(n, np.uint8), np.zeros(n, np.uint8), np.ones(n, np.uint8)]
                ),
                labels=["tag_0", "offset", "ambient"],
            )
            distance, rows = cKDTree(mesh["V"]).query(source["V"])
            if distance.max() > 1e-12:
                raise ValueError("BG repair seed changed an input curve point")
            controls = dict(centerline_vids=ids[rows].tolist(), frames={})
            (out / "surface_bg_controls.json").write_text(json.dumps(controls, indent=2) + "\n")
            wm.write_mesh(str(out / "surface_bg_repair_input.msh"), mesh)
            call_helper(
                out,
                "optimize_joint_amips",
                dict(
                    input=str(out / "surface_bg_repair_input.msh"),
                    frames=str(out / "surface_bg_controls.json"),
                    output=str(out / "surface_bg_repaired.msh"),
                    report=str(out / "surface_bg_repair_report.json"),
                    radius=cfg["radius"],
                    passes=4,
                    time_limit=40.0,
                    quality_target=50.0,
                    topology=True,
                    track_internal_faces=True,
                ),
                "surface_bg_repair",
            )
            next_cfg = dict(
                cfg,
                input=str(out / "surface_bg_repaired.msh"),
                output=str(target),
                report=str(report_path),
            )
            call_helper(out, "prepare_surface", next_cfg, "surface_prepare_repaired")
        after = json.loads(report_path.read_text())
        mesh = wm.read_mesh(str(target))
        ids = np.asarray(mesh["vertex_attributes"]["vid"]["values"]).reshape(-1).astype(int)
        distance, rows = cKDTree(mesh["V"]).query(source["V"])
        if distance.max() > 1e-12:
            raise ValueError("BG repair moved an input rod vertex")
        tet = mesh["cells"]["tetrahedron"]["connectivity"]
        edges = {
            tuple(sorted((int(ids[t[a]]), int(ids[t[b]]))))
            for t in tet
            for a in range(4)
            for b in range(a + 1, 4)
        }
        if not all(
            tuple(sorted([int(ids[rows[a]]), int(ids[rows[b]])])) in edges
            for a, b in source["cells"]["edge"]["connectivity"]
        ):
            raise ValueError("BG repair removed an original rod edge")
        if after["bijective_regular_frames"] <= before["bijective_regular_frames"]:
            break
        tri = mesh["cells"]["triangle"]
        flags = np.asarray(tri["attributes"]["tags"]["values"])
        faces = np.asarray(tri["connectivity"])[
            flags[:, tri["attributes"]["tags"]["labels"].index("sheet")] != 0
        ]
        old = np.asarray(reference["V"])[reference["cells"]["triangle"]["connectivity"]]
        new = np.asarray(mesh["V"])[faces]
        deviation = max(
            float(triangle_distances(samples(new), old).max()),
            float(triangle_distances(samples(old), new).max()),
        )
        if deviation > cfg["carrier_tolerance"]:
            raise ValueError("BG bijection repair exceeds the original surface envelope")
        after["original_surface_bidirectional_sampled_distance"] = deviation
        shutil.copy2(target, out / "surface_prepared.msh")
        (out / "surface_prepare_report.json").write_text(json.dumps(after, indent=2) + "\n")
        attempts.append(
            dict(
                iteration=iteration,
                before=before["bijective_regular_frames"],
                after=after["bijective_regular_frames"],
                regular_frames=regular,
                source_rod_coordinates_and_edges_preserved=True,
                original_surface_sampled_distance=deviation,
            )
        )
    result = json.loads((out / "surface_prepare_report.json").read_text())
    (out / "surface_bijection_bg_repair.json").write_text(
        json.dumps(
            dict(
                method="native AMIPS BG swaps/collapses with fixed carrier faces and source curve, then native sheet-rail collapse retry",
                attempts=attempts,
            ),
            indent=2,
        )
        + "\n"
    )
    return result
