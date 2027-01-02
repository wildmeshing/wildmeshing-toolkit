"""Construct a sheet-only marching-triangle band, retaining the full ambient mesh."""

import json
import subprocess
from pathlib import Path

import numpy as np
import wildmeshing as wm
from wildmeshing.pipeline import _prismatic_input

from native_helpers import executable
from native import audit, from_mesh, same_boundary


def march(out, mesh, radius=0.1, protected_tags="sheet | rim_left | rim_right", rod_tag="rod"):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    wm.write_mesh(str(out / "surface_march_input.msh"), mesh)
    cfg = dict(
        input=str(out / "surface_march_input.msh"),
        output=str(out / "surface_rod_offset.msh"),
        report=str(out / "surface_march_report.json"),
        radius=radius,
        protected_tags=protected_tags,
        rod_tag=rod_tag,
    )
    (out / "surface_march_config.json").write_text(json.dumps(cfg, indent=2) + "\n")
    with (out / "surface_march.log").open("w") as log:
        subprocess.run(
            [str(executable("march_surface")), str(out / "surface_march_config.json")],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    result = wm.read_mesh(str(out / "surface_rod_offset.msh"))
    # A surface band has triangles, not a solid tube. The shared cleanup loader
    # needs empty input/offset tet regions and the actual vertex correspondence.
    construction = _prismatic_input(result, "ambient & !ambient", "ambient & !ambient")
    wm.write_mesh(str(out / "surface_prepare_input.msh"), construction)
    report = json.loads((out / "surface_march_report.json").read_text())
    before, old = from_mesh(mesh)
    after, cells = from_mesh(result)
    report["input_audit"] = audit(before, old)
    report["output_audit"] = audit(after, cells)
    same_boundary(after, old, cells)
    np.testing.assert_array_equal(after[: len(before)], before)
    relative = abs(report["output_audit"]["volume"] - report["input_audit"]["volume"]) / abs(
        report["input_audit"]["volume"]
    )
    if relative > 1e-12:
        raise ValueError("surface_marching_changed_ambient_volume")
    report.update(
        all_existing_vertices_unchanged=True,
        ambient_exterior_unchanged=True,
        ambient_relative_volume_change=relative,
    )
    (out / "surface_march_report.json").write_text(json.dumps(report, indent=2) + "\n")
    return construction, report
