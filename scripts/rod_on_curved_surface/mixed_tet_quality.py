"""Run the repository's native AMIPS backend on tets of a real mixed mesh.

Completed prisms/pyramids, material faces, original input points and source
curve edges stay fixed. No reference tetrahedra are invented for native cells.
"""

import copy
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm

from native_helpers import executable
from native import amips, audit, from_mesh, boundary, canonical_cycle
from rod_display import annotate


def quality(mesh):
    result = {}
    for kind, block in mesh["cells"].items():
        if kind not in ["tetrahedron", "prism", "pyramid"]:
            continue
        energy = amips(mesh["V"], kind, block["connectivity"])
        regions = np.asarray(block["attributes"]["region"]["values"]).reshape(-1)
        for region in np.unique(regions):
            values = energy[regions == region]
            result.setdefault(str(int(region)), {})[kind] = dict(
                count=len(values),
                maximum=float(values.max()),
                over100=int(np.count_nonzero(values > 100)),
            )
    return result


def optimize(mesh, source_edges, out, radius, time_limit=40.0, passes=4, fixed_vids=None):
    import subprocess

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    data = copy.deepcopy(mesh)
    ids = np.asarray(data["vertex_attributes"]["vid"]["values"]).reshape(-1).astype(np.int64)
    points, cells = from_mesh(data)
    before = audit(points, cells)
    old_boundary = {k: canonical_cycle(f) for k, f in boundary(cells).items()}
    labels = np.asarray(
        data["vertex_attributes"].get("labels", dict(values=np.zeros(len(points))))["values"]
    ).reshape(-1)
    for block in data["cells"].values():
        regions = np.asarray(block["attributes"]["region"]["values"]).reshape(-1).astype(np.int64)
        block["attributes"]["tags"] = dict(
            values=np.column_stack(
                [np.zeros(len(regions), np.uint8), regions != 3, regions == 3]
            ).astype(np.uint8),
            labels=["tag_0", "offset", "ambient"],
        )
    controls = dict(
        centerline_vids=sorted({int(v) for edge in source_edges for v in edge}),
        source_rod_edges=source_edges,
        fixed_vids=sorted(
            set(ids[labels == 1].tolist()) | (set(fixed_vids or []) & set(map(int, ids)))
        ),
        frames={},
    )
    wm.write_mesh(str(out / "input.msh"), data)
    (out / "controls.json").write_text(json.dumps(controls, indent=2) + "\n")
    config = dict(
        input=str((out / "input.msh").resolve()),
        output=str((out / "output.msh").resolve()),
        frames=str((out / "controls.json").resolve()),
        report=str((out / "native_report.json").resolve()),
        radius=radius,
        time_limit=time_limit,
        passes=passes,
        quality_target=100.0,
        topology=True,
        track_internal_faces=True,
    )
    (out / "config.json").write_text(json.dumps(config, indent=2) + "\n")
    with (out / "native.log").open("w") as log:
        subprocess.run(
            [str(executable("optimize_joint_amips")), str((out / "config.json").resolve())],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    result = wm.read_mesh(str(out / "output.msh"))
    np.testing.assert_array_equal(
        np.asarray(result["vertex_attributes"]["vid"]["values"]).reshape(-1), ids
    )
    for kind in ["prism", "pyramid"]:
        if kind not in mesh["cells"]:
            continue
        np.testing.assert_array_equal(
            result["cells"][kind]["connectivity"], mesh["cells"][kind]["connectivity"]
        )
        used = np.unique(mesh["cells"][kind]["connectivity"])
        np.testing.assert_array_equal(result["V"][used], points[used])
    rod_ids = {}
    joint_ids = {}
    for kind, block in result["cells"].items():
        region = np.asarray(block["attributes"]["region"]["values"]).reshape(-1).astype(np.int64)
        rod_ids[kind] = (region == 2).astype(np.int64)
        if kind == "tetrahedron":
            count = len(block["connectivity"])
            block["attributes"]["surface_rod_part"] = dict(
                values=np.where(region == 3, 4, np.where(region == 2, 3, 0)).astype(np.int64)
            )
            block["attributes"]["source_shell_cell_0"] = dict(values=np.full(count, -1, np.int64))
            block["attributes"]["source_shell_cell_1"] = dict(values=np.full(count, -1, np.int64))
            block["attributes"]["axial_rod_prism"] = dict(values=np.zeros(count, np.int64))
            joint_ids[kind] = np.zeros(count, np.int64)
        else:
            joint_ids[kind] = (
                np.asarray(
                    block["attributes"].get("joint_id", dict(values=np.zeros(len(region))))[
                        "values"
                    ]
                )
                .reshape(-1)
                .astype(np.int64)
            )
    # Preserve joint labels by fixed source-joint identities, when supplied by
    # the caller's mesh. Cells are newly remeshed, so no old cell IDs are reused.
    joint_vertices = set()
    if "joint_vertex" in mesh["vertex_attributes"]:
        joint_vertices = set(
            np.flatnonzero(
                np.asarray(mesh["vertex_attributes"]["joint_vertex"]["values"]).reshape(-1)
            )
        )
    if joint_vertices:
        block = result["cells"]["tetrahedron"]
        region = np.asarray(block["attributes"]["region"]["values"]).reshape(-1)
        joint_ids["tetrahedron"] = np.asarray(
            [
                int(r == 2 and bool(joint_vertices.intersection(t)))
                for t, r in zip(block["connectivity"], region)
            ],
            np.int64,
        )
    result = annotate(result, rod_ids, joint_ids)
    # One shared VTU cell-data schema across all native types.
    examples = {name: a for b in result["cells"].values() for name, a in b["attributes"].items()}
    for block in result["cells"].values():
        for name, example in examples.items():
            if name in block["attributes"]:
                continue
            a = copy.deepcopy(example)
            v = np.asarray(a["values"])
            a["values"] = np.full(
                (len(block["connectivity"]), *v.shape[1:]),
                -1 if name.startswith("source_") else 0,
                v.dtype,
            )
            block["attributes"][name] = a
    p, cc = from_mesh(result)
    check = audit(p, cc)
    if old_boundary != {k: canonical_cycle(f) for k, f in boundary(cc).items()}:
        raise ValueError("AMIPS changed the ambient exterior")
    relative = abs(check["volume"] - before["volume"]) / before["volume"]
    if relative > 1e-9:
        raise ValueError("AMIPS changed the ambient volume")
    old_quality = quality(mesh)
    new_quality = quality(result)
    for region, types in old_quality.items():
        for kind, values in types.items():
            after = new_quality[region][kind]
            if (
                after["maximum"] > values["maximum"] * (1 + 1e-8)
                or after["over100"] > values["over100"]
            ):
                raise ValueError("AMIPS quality checkpoint regressed")
    report = dict(
        method="native TetOptimizerMesh chambers on actual tets; native prisms and pyramids immutable",
        before=old_quality,
        after=new_quality,
        audit=check,
        ambient_relative_volume_change=relative,
        split_budget=0,
        inserted_vertices=0,
        completed_native_cells_unchanged=True,
    )
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    return result, report
