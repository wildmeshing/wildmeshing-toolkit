"""Continue a validated boundary Rod/Shell result through mixed quality and cap repair."""

from pathlib import Path

import wildmeshing as wm

from auxiliary_quality import optimize_apices
from mixed_cavity_cleanup import improve_tet_stars
from mixed_rod_quality import optimize_corners
from pipeline_input import save
from surface_rod_reorientation import tag_model


def final_quality(out, controls, radius, checkpoints):
    out = Path(out)

    def apices():
        mesh, report = optimize_apices(wm.read_mesh(str(out / "model_quality.msh")))
        wm.write_mesh(str(out / "model_mixed_quality.msh"), mesh)
        save(out / "auxiliary_quality_report.json", report)

    checkpoints.run(
        "mixed_cavity_AMIPS",
        [out / "model_quality.msh"],
        ["model_mixed_quality.msh", "auxiliary_quality_report.json"],
        dict(_code=["auxiliary_quality.py", "native.py"]),
        apices,
    )

    def corners():
        mesh, report = optimize_corners(
            wm.read_mesh(str(out / "model_mixed_quality.msh")), controls, radius
        )
        wm.write_mesh(str(out / "model_rod_quality.msh"), mesh)
        save(out / "coupled_final_report.json", report)

    checkpoints.run(
        "coupled_rod_AMIPS",
        [out / "model_mixed_quality.msh", out / "outer_cap_controls.json"],
        ["model_rod_quality.msh", "coupled_final_report.json"],
        dict(radius=radius, _code=["mixed_rod_quality.py"]),
        corners,
    )

    def blocks():
        mesh, report = optimize_corners(
            wm.read_mesh(str(out / "model_rod_quality.msh")),
            controls,
            radius,
            include_tets=True,
            auxiliary_only=True,
            max_iterations=200,
        )
        wm.write_mesh(str(out / "model_block_quality.msh"), mesh)
        save(out / "auxiliary_block_report.json", report)

    checkpoints.run(
        "auxiliary_block_AMIPS",
        [out / "model_rod_quality.msh", out / "outer_cap_controls.json"],
        ["model_block_quality.msh", "auxiliary_block_report.json"],
        dict(radius=radius, _code=["mixed_rod_quality.py"]),
        blocks,
    )

    def swaps():
        mesh, report = improve_tet_stars(wm.read_mesh(str(out / "model_block_quality.msh")))
        mesh = tag_model(mesh, controls)
        wm.write_mesh(str(out / "model_final.msh"), mesh)
        save(out / "tet_star_quality_report.json", report)

    checkpoints.run(
        "tet_star_AMIPS",
        [out / "model_block_quality.msh"],
        ["model_final.msh", "tet_star_quality_report.json"],
        dict(_code=["mixed_cavity_cleanup.py", "cap_cavity_remesh.py"]),
        swaps,
    )
    return wm.read_mesh(str(out / "model_final.msh"))
