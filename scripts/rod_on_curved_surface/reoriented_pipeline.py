"""Shell prism first, unique centered surface-rod reorientation second."""

import copy
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm
from wildmeshing.pipeline import _prismatic_input

from pipeline_input import Checkpoints, prepare, shell_seed, save, verify_source
from native import from_mesh, audit, boundary, canonical_cycle
from rod_display import write_view, without_background, compact_view
from surface_rod_reorientation import classify_shell, radial_handoff, tag_model
from mixed_tet_quality import optimize, quality

ORDER = [
    "simwild",
    "surface_rod_offset",
    "surface_rod_bijection",
    "global_shell_rod_offset",
    "native_shell_and_free_rod_prisms",
    "centered_surface_rod_reorientation",
    "pre_refinement_AMIPS",
    "boundary_outer_cap",
    "degree_split",
    "radius",
    "AMIPS",
    "mixed_cavity_AMIPS",
    "coupled_rod_AMIPS",
    "auxiliary_block_AMIPS",
    "tet_star_AMIPS",
]


def degree_stage(out, target):
    from degree_alignment import align_maximum, sections, rod_paths
    from radius import refine
    from reconstruct import export

    outer = (out / "model_outer_cap.msh").exists()
    mesh = wm.read_mesh(str(out / ("model_outer_cap.msh" if outer else "model_reoriented.msh")))
    state = json.loads(
        (out / ("outer_cap_radial_state.json" if outer else "radial_state.json")).read_text()
    )
    frames = {int(k): v for k, v in state["frames"].items()}
    parents = {int(k): v for k, v in state["source_parent"].items()}
    input_parent = {int(k): v for k, v in state["input_parent"].items()}
    assignment = {
        v: parents[r] for v, r in input_parent.items() if r in parents and parents[r] in frames
    }
    curved = {k: f for k, f in frames.items() if not f.get("free_rod")}
    source = json.loads((out / "surface_prepare_report.json").read_text())["source_rod_edges"]
    p = state["points"]
    cells = state["cells"]
    extra = {}
    prism_splits = []
    # A degree-8 centered section already has four sectors on each surface side.
    # Degree 10 adds one sector on each side, propagating every prism-cap split.
    if target == 10:
        before = sections(p, cells, curved, assignment)
        requested = set()
        for path in rod_paths(curved, source):
            candidates = [k for k in path if before[k]["valid"] and before[k]["degree"] == 8]
            if not candidates:
                continue
            key = candidates[0]
            for arc in before[key]["arcs"]:
                edges = list(zip(arc, arc[1:]))
                a, b = max(
                    edges, key=lambda e: np.linalg.norm(np.asarray(p)[e[0]] - np.asarray(p)[e[1]])
                )
                requested.add((key, tuple(sorted((a, b)))))
        if requested:
            vertex_frames = dict(assignment)
            p, cells, r = refine(p, cells, frames, vertex_frames, requested_edges=requested)
            prism_splits.append(r)
            if r.get("applied"):
                extra = {v: k for v, k in vertex_frames.items() if v not in assignment}
                assignment.update(extra)
    p, cells, added, report = align_maximum(
        p, cells, curved, assignment, source, target_degree=target
    )
    extra.update(added)
    assignment.update(added)
    report.update(requested_degree=target, prism_quad_splits=prism_splits)
    state.update(points=p, cells=cells)
    save(out / "degree_report.json", report)
    export(out, "model_degree", p, cells, mesh["vertex_attributes"])
    result = wm.read_mesh(str(out / "model_degree.msh"))
    ids = np.asarray(result["vertex_attributes"]["vid"]["values"]).reshape(-1)
    for name in ["labels", "corr_input_vid", "rod_center_vid"]:
        values = np.asarray(result["vertex_attributes"][name]["values"]).reshape(-1)
        for v, key in extra.items():
            values[v] = 2 if name == "labels" else ids[frames[key]["center"]]
        result["vertex_attributes"][name] = dict(values=values)
    result = tag_model(result, json.loads((out / "prism_controls.json").read_text()))
    wm.write_mesh(str(out / "model_degree.msh"), result)
    valid = sections(p, cells, frames, assignment)
    profiles = {k: r["ring"] for k, r in valid.items() if r["valid"]}
    save(out / "degree_profiles.json", {str(k): v for k, v in profiles.items()})
    save(out / "degree_state.json", state)


def radius_stage(out, args):
    from radius import fit

    folder = out / "optimization"
    folder.mkdir(exist_ok=True)
    mesh = wm.read_mesh(str(out / "model_degree.msh"))
    state = json.loads((out / "degree_state.json").read_text())
    wm.write_mesh(str(folder / "native_model.msh"), mesh)
    save(folder / "reconstruction_state.json", state)
    save(
        folder / "surface_prepare_report.json",
        json.loads((out / "surface_prepare_report.json").read_text()),
    )
    profiles = {
        int(k): v for k, v in json.loads((out / "degree_profiles.json").read_text()).items()
    }
    report = fit(
        folder,
        rounds=0,
        iterations=args.radius_iterations,
        amips_cap=True,
        source_prefix="native_model",
        profile_rings=profiles,
        radius=args.radius,
    )
    result = wm.read_mesh(str(folder / "surface_rod_radius_fit.msh"))
    controls = json.loads((out / "prism_controls.json").read_text())
    result = tag_model(result, controls)
    wm.write_mesh(str(out / "model_radius.msh"), result)
    report["retained_rod_tets_participate"] = True
    save(folder / "radius_report.json", report)


def boundary_diagnostics(out):
    out = Path(out)
    if not (out / "normal_shell_report.json").exists():
        return {}
    shell = json.loads((out / "normal_shell_report.json").read_text())
    strip = json.loads((out / "inward_strip_shell_audit.json").read_text())
    controls = json.loads((out / "prism_controls.json").read_text())
    degree = json.loads((out / "degree_report.json").read_text())
    result = dict(
        construction_route="shell_normal_columns_then_centered_boundary_rod_reorientation",
        native_shell_candidate_api="prism_candidates_for_smoothing",
        normal_shell_transition_method=shell["method"],
        normal_shell_prisms_before_reorientation=shell["prisms"],
        inward_strip_shell_prism_coverage={k: v for k, v in strip.items() if k != "triangles"},
        fixed_surface_directions_per_frame=sorted(
            {len(f["anchor_vids"]) for f in controls["frames"].values()}
        ),
        edge_frames_used=False,
        degree_complete_frames=sum(r["valid"] for r in degree["after"].values()),
        degree_total_frames=len(degree["after"]),
    )
    if (out / "outer_cap_report.json").exists():
        cap = json.loads((out / "outer_cap_report.json").read_text())
        front = json.loads((out / "outer_cap_topology_report.json").read_text())
        prep = json.loads((out / "outer_cap_prepare_report.json").read_text())
        result["outer_cap"] = dict(
            accepted_source_edges=cap["accepted_edges"],
            net_new_rod_prisms=cap["net_new_rod_prisms"],
            same_parent_collapses=prep["collapses"],
            material_front_swaps=front["swaps"],
            complete_frames=prep["complete_frames_after"],
            total_frames=len(prep["frames"]),
            rejections=cap["rejections"],
        )
        if (out / "outer_cap_station_report.json").exists():
            station = json.loads((out / "outer_cap_station_report.json").read_text())
            result["outer_cap"].update(
                internal_frame_spoke_swaps=station["swaps"],
                auxiliary_apex_relocations=sum(
                    bool(x.get("relocated_auxiliary_vids")) for x in prep["operations"]
                ),
                frame_quad_neighbors_split=sum(
                    x.get("frame_quad_neighbors_split", 0) for x in cap["patches"]
                ),
            )
    return result


def finish(out, model, evidence, args, cp):
    from fallback_tets import record

    controls = json.loads((out / "prism_controls.json").read_text())
    model = tag_model(model, controls)
    if (out / "outer_cap_report.json").exists():
        original = wm.read_mesh(str(out / "model_reoriented.msh"))
        oldids = np.asarray(original["vertex_attributes"]["vid"]["values"]).reshape(-1)
        oldprisms = {
            tuple(sorted(int(oldids[v]) for v in t))
            for t in original["cells"]["prism"]["connectivity"]
        }
        ids = np.asarray(model["vertex_attributes"]["vid"]["values"]).reshape(-1)
        for kind, b in model["cells"].items():
            region = np.asarray(b["attributes"]["region"]["values"]).reshape(-1)
            b["attributes"]["outer_cap_prism"] = dict(
                values=np.array(
                    [
                        int(
                            kind == "prism"
                            and r == 2
                            and tuple(sorted(int(ids[v]) for v in t)) not in oldprisms
                        )
                        for t, r in zip(b["connectivity"], region)
                    ],
                    np.int64,
                )
            )
    retained = record(out, model, controls)
    source = wm.read_mesh(str(out / "rod.msh"))
    rows = verify_source(model, source, 2)
    p, cells = from_mesh(model)
    check = audit(p, cells)
    rodcheck = audit(p, [c for c in cells if c["region"] == 2])
    if rodcheck["connected_components"] != controls["rod_component_count"]:
        raise ValueError("rod material disconnected from original graph")
    initial, ic = from_mesh(wm.read_mesh(str(out / "global_offset.msh")))
    positions = {tuple(q): i for i, q in enumerate(p)}
    old = {}
    for f in boundary(ic).values():
        face = tuple(positions[tuple(initial[v])] for v in f)
        old[tuple(sorted(face))] = canonical_cycle(face)
    if old != {k: canonical_cycle(f) for k, f in boundary(cells).items()}:
        raise ValueError("ambient exterior changed")
    delta = abs(check["volume"] - audit(initial, ic)["volume"]) / check["volume"]
    if delta > 1e-9:
        raise ValueError("ambient volume changed")
    bg = copy.deepcopy(model)
    bg["cells"] = {}
    for kind, b in model["cells"].items():
        keep = np.asarray(b["attributes"]["region"]["values"]).reshape(-1) == 3
        if not keep.any():
            continue
        child = copy.deepcopy(b)
        child["connectivity"] = np.asarray(child["connectivity"])[keep]
        for a in child["attributes"].values():
            a["values"] = np.asarray(a["values"])[keep]
        bg["cells"][kind] = child
    files = {}
    views = [
        ("with_bg", model),
        ("no_bg", without_background(model)),
        ("bg_only", compact_view(bg)),
    ]
    if (out / "outer_cap_report.json").exists():
        cap = copy.deepcopy(model)
        cap["cells"] = {}
        for kind, b in model["cells"].items():
            keep = np.asarray(b["attributes"]["outer_cap_prism"]["values"]).reshape(-1) == 1
            if not keep.any():
                continue
            child = copy.deepcopy(b)
            child["connectivity"] = np.asarray(child["connectivity"])[keep]
            for a in child["attributes"].values():
                a["values"] = np.asarray(a["values"])[keep]
            cap["cells"][kind] = child
        views.append(("outer_cap_only", compact_view(cap)))
    for name, view in views:
        stem = out / ("model_" + name)
        write_view(stem, view, scalars="cell_type")
        files[name] = str(stem.with_suffix(".vtu"))
        re = wm.read_mesh(str(stem.with_suffix(".msh")))
        np.testing.assert_array_equal(re["V"], view["V"])
        for kind, b in view["cells"].items():
            np.testing.assert_array_equal(re["cells"][kind]["connectivity"], b["connectivity"])
    rec = json.loads((out / "reconstruction_report.json").read_text())
    prep = json.loads((out / "surface_prepare_report.json").read_text())
    bykey = {f["parent_row"]: tuple(f["center"]) for f in prep["frames"]}
    converted = {}
    for patch in rec["patches"]:
        a, b = patch["edge"]
        key = tuple(sorted((bykey[a], bykey[b])))
        converted[key] = converted.get(key, 0) + patch["new_rod_prisms"]
    native = json.loads((out / "shell_prisms.json").read_text())
    ids = np.asarray(model["vertex_attributes"]["vid"]["values"]).reshape(-1)
    outer_edges = {}
    if (out / "outer_cap_report.json").exists():
        cap = json.loads((out / "outer_cap_report.json").read_text())
        outer_edges = {tuple(sorted(x["edge"])): x for x in cap["patches"]}
    open_boundary = native.get("open_boundary", {})
    if not open_boundary.get("throw_open_boundary_elements"):
        raise ValueError("native open-boundary construction was not enabled")
    free_layers = {tuple(sorted(x["input_vertex_ids"])): x for x in native.get("layers", [])}
    coverage = []
    for i, (a, b) in enumerate(source["cells"]["edge"]["connectivity"]):
        key = tuple(sorted((tuple(source["V"][a]), tuple(source["V"][b]))))
        edge = tuple(sorted((int(ids[rows[a]]), int(ids[rows[b]]))))
        if edge in outer_edges:
            item = dict(
                accepted=True,
                method="centered_boundary_rod_fan_including_outer_cap",
                reoriented_prisms=outer_edges[edge]["rod_prisms_after"],
                complete_boundary_frame=True,
            )
        elif key in converted:
            item = dict(
                accepted=True,
                method="unique_centered_prism_reorientation",
                reoriented_prisms=converted[key],
                complete_two_sided_reorientation=converted[key] == 8,
            )
        elif edge in free_layers:
            item = free_layers[edge]
        else:
            item = dict(accepted=False, reason="retained_joint_or_missing_bijective_shell_pair")
        coverage.append(dict(source_edge=i, **item))
    save(out / "source_edge_coverage.json", coverage)
    stats = quality(model)
    rad = json.loads((out / "optimization/radius_report.json").read_text())
    degree = json.loads((out / "degree_report.json").read_text())
    radius_state = out / "optimization/radius_state.json"
    if radius_state.exists():
        from radius import errors, skin_error

        state = json.loads(radius_state.read_text())
        frames = {int(k): f for k, f in state["frames"].items()}
        assignment = {int(v): int(k) for v, k in state["vertex_frames"].items()}
        rad["after_final_mixed_quality"] = errors(p, assignment, frames, args.radius)
        rad["skin_after_final_mixed_quality"] = skin_error(
            p, cells, json.loads((out / "surface_prepare_report.json").read_text()), args.radius
        )
        save(out / "final_radius_report.json", rad)
    axial = sum(
        int(np.asarray(b["attributes"]["axial_rod_prism"]["values"]).sum())
        for kind, b in model["cells"].items()
        if kind == "prism"
    )
    optional = {
        "boundary_outer_cap": "outer_cap_report.json",
        "pre_refinement_AMIPS": "pre_refinement_quality_report.json",
        "mixed_cavity_AMIPS": "auxiliary_quality_report.json",
        "coupled_rod_AMIPS": "coupled_final_report.json",
        "auxiliary_block_AMIPS": "auxiliary_block_report.json",
        "tet_star_AMIPS": "tet_star_quality_report.json",
    }
    order = [
        stage
        for stage in ORDER
        if not (args.no_amips and stage.endswith("AMIPS"))
        and (stage not in optional or (out / optional[stage]).exists())
    ]
    report = dict(
        completed=True,
        pipeline_order=order,
        simwild=evidence,
        source_rod_vertices=len(source["V"]),
        source_rod_edges=len(coverage),
        original_rod_coordinates_and_edges_unchanged=True,
        centered_configuration_unique=True,
        accepted_surface_rod_edges=len(converted),
        longitudinal_surface_rod_prisms=axial,
        accepted_rod_edges=sum(x.get("accepted", False) for x in coverage),
        retained_rod_tetrahedra=retained["count"],
        retained_tets_in_radius_optimization=True,
        surface_to_free_joint_vids=controls["surface_to_free_rod_joint_vids"],
        open_boundary=open_boundary,
        requested_surface_degree=args.surface_degree,
        degree_alignment=degree,
        degree_eligible_sections_aligned=degree["all_eligible_sections_aligned"],
        degree_converged=degree["all_eligible_sections_aligned"] and not degree["invalid_sections"],
        quality_converged=not any(x["over100"] for group in stats.values() for x in group.values()),
        radius_converged=rad.get("after_final_mixed_quality", rad["all_frame_vertices_after"])[
            "radius_max"
        ]
        <= 0.01,
        radius_error=rad.get("after_final_mixed_quality", rad["all_frame_vertices_after"]),
        cell_counts_and_quality=stats,
        native_audit=check,
        ambient_relative_volume_change=delta,
        files=files,
    )
    report.update(boundary_diagnostics(out))
    save(out / "pipeline_report.json", report)
    save(out / "pipeline_checkpoints.json", cp.records)
    save(out / "pipeline_status.json", dict(completed=True, order=order))
    (out / "pipeline_failure.json").unlink(missing_ok=True)
    (out / "REPORT.md").write_text(
        "# Centered rod reorientation\n\n"
        + " → ".join(order)
        + "\n\n"
        + f"Surface rod: {len(converted)} input edges, {axial} axial prisms. Retained rod tets: {retained['count']}; these participate in radius optimization.\n\n"
        + f"Quality converged: {report['quality_converged']}. Radius converged: {report['radius_converged']}. All native Jacobians positive; ambient relative volume change {delta:.3g}.\n\n[No BG](model_no_bg.vtu) · [With BG](model_with_bg.vtu) · [Report](pipeline_report.json)\n"
    )
    print(
        json.dumps(
            {
                k: report[k]
                for k in [
                    "completed",
                    "accepted_surface_rod_edges",
                    "longitudinal_surface_rod_prisms",
                    "retained_rod_tetrahedra",
                    "quality_converged",
                    "files",
                ]
            },
            indent=2,
        ),
        flush=True,
    )
    return report


def run(args):
    from pipeline_input import source_scene, helper
    from surface_rod_seed import make_seed
    from reconstruct import reconstruct

    if (
        not np.isfinite(args.radius)
        or not np.isfinite(args.shell_half_thickness)
        or not 0 < args.shell_half_thickness < args.radius
    ):
        raise ValueError("require finite 0 < shell half-thickness < rod radius")
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if args.prepared_input and out == args.prepared_input.resolve():
        raise ValueError("use a separate output directory")
    cp = Checkpoints(out, args.resume)
    try:
        evidence = source_scene(args, out, cp)
        prepare(args, out, cp)
        prep = json.loads((out / "surface_prepare_report.json").read_text())
        regular = [f for f in prep["frames"] if not f["joint"]]
        boundary_mode = bool(regular) and all(
            f.get("fixed_surface_directions", 2) == 1 for f in regular
        )
        if boundary_mode:
            print(
                "one-sided boundary rod: normal shell columns first, then centered rod reorientation",
                flush=True,
            )

        def offset():
            carried, _ = make_seed(out, out / "seed")
            seed = shell_seed(carried)
            wm.write_mesh(str(out / "shell_stage_seed.msh"), seed)
            helper(
                out,
                "offset_sheet_rod",
                dict(
                    input=str(out / "shell_stage_seed.msh"),
                    rod_source=str(out / "rod.msh"),
                    output=str(out / "global_offset.msh"),
                    report=str(out / "global_offset_report.json"),
                    radius=args.radius,
                    half_thickness=args.shell_half_thickness,
                ),
            )
            result = wm.read_mesh(str(out / "global_offset.msh"))
            wm.write_mesh(
                str(out / "shell_construction.msh"),
                _prismatic_input(result, "shell_rod_band & !shell_rod_band", "shell_rod_band"),
            )

        cp.run(
            "global_shell_rod_offset",
            [
                out / "surface_prepared.msh",
                out / "surface_prepare_input.msh",
                out / "surface_prepare_report.json",
                out / "rod.msh",
            ],
            [
                "global_offset.msh",
                "global_offset_report.json",
                "shell_construction.msh",
                "seed/surface_rod_seed.json",
            ],
            dict(
                radius=args.radius,
                half_thickness=args.shell_half_thickness,
                _code=["offset_sheet_rod.cpp", "surface_rod_seed.py", "rod_identity.py"],
            ),
            offset,
        )

        def shell():
            seed = json.loads((out / "seed/surface_rod_seed.json").read_text())
            mapping = json.loads((out / "global_offset_report.json").read_text())[
                "source_vid_to_global_vid"
            ]
            deferred = [
                int(mapping[k]) for k, f in seed["frames"].items() if f["surface_degree"] == 1
            ]
            cfg = dict(
                input=str(out / "shell_construction.msh"),
                output=str(out / "shell_prisms.msh"),
                report=str(out / "shell_prisms.json"),
                radius=args.radius,
                half_thickness=args.shell_half_thickness,
                deferred_boundary_rod_vids=deferred,
                structural_joint_vids=[int(mapping[str(k)]) for k in seed["joint_vids"]],
            )
            if boundary_mode:
                cfg.update(
                    candidate_output=str(out / "native_shell_candidates.json"),
                    candidate_mesh=str(out / "native_shell_candidate_tets.msh"),
                    report=str(out / "native_candidate_report.json"),
                    candidates_only=True,
                    boundary_vertex_frames={
                        str(mapping[k]): f
                        for k, f in seed["frames"].items()
                        if f["surface_degree"] == 1
                    },
                )
            helper(out, "shell_before_surface_rod", cfg)
            if boundary_mode:
                from normal_shell_prisms import construct
                from sheet_prism_audit import audit_strip

                construct(out)
                coverage = audit_strip(out)
                if not any(int(k) > 0 and n for k, n in coverage["prism_sides"].items()):
                    raise ValueError("the inward 2D strip did not enter shell-prism construction")

        shell_outputs = ["shell_prisms.msh", "shell_prisms.json"] + (
            [
                "native_shell_candidates.json",
                "native_shell_candidate_tets.msh",
                "native_candidate_report.json",
                "normal_shell_report.json",
                "inward_strip_shell_audit.json",
            ]
            if boundary_mode
            else []
        )
        cp.run(
            "native_shell_and_free_rod_prisms",
            [
                out / "shell_construction.msh",
                out / "seed/surface_rod_seed.json",
                out / "global_offset_report.json",
            ],
            shell_outputs,
            dict(
                boundary_mode=boundary_mode,
                _code=[
                    "shell_before_surface_rod.cpp",
                    "normal_shell_prisms.py",
                    "sheet_prism_audit.py",
                ],
            ),
            shell,
        )

        def reorient():
            seed = json.loads((out / "seed/surface_rod_seed.json").read_text())
            classify_shell(out, seed)
            reconstruct(
                out,
                allow_empty=True,
                joint_vids=seed["joint_vids"],
                compensate_interface_volume=True,
                input_mesh="shell_materials.msh",
            )
            radial_handoff(out, seed)

        cp.run(
            "centered_surface_rod_reorientation",
            [
                out / "global_offset.msh",
                out / "seed/surface_rod_seed.json",
                out / "shell_prisms.msh",
            ],
            [
                "model_reoriented.msh",
                "reconstruction_report.json",
                "radial_state.json",
                "prism_controls.json",
            ],
            dict(
                _code=[
                    "reconstruct.py",
                    "surface_rod_reorientation.py",
                    "background.py",
                    "vertex_frame_topology.py",
                ]
            ),
            reorient,
        )
        degree_inputs = [out / "model_reoriented.msh", out / "radial_state.json"]
        if boundary_mode:
            from boundary_outer_cap import complete

            cp.run(
                "boundary_outer_cap",
                degree_inputs + [out / "prism_controls.json"],
                [
                    "model_outer_cap.msh",
                    "outer_cap_radial_state.json",
                    "outer_cap_controls.json",
                    "outer_cap_prepare_report.json",
                    "outer_cap_topology_report.json",
                    "outer_cap_degree_report.json",
                    "outer_cap_report.json",
                    "outer_cap_station_report.json",
                ],
                dict(
                    target=args.surface_degree,
                    _code=[
                        "boundary_outer_cap.py",
                        "cap_cavity_remesh.py",
                        "degree_alignment.py",
                        "background.py",
                        "reconstruct.py",
                    ],
                ),
                lambda: complete(out, args.surface_degree),
            )
            degree_inputs = [out / "model_outer_cap.msh", out / "outer_cap_radial_state.json"]
        cp.run(
            "degree_split",
            degree_inputs,
            ["model_degree.msh", "degree_report.json", "degree_state.json", "degree_profiles.json"],
            dict(target=args.surface_degree, _code=["degree_alignment.py", "radius.py"]),
            lambda: degree_stage(out, args.surface_degree),
        )
        cp.run(
            "radius",
            [out / "model_degree.msh", out / "degree_state.json"],
            ["model_radius.msh", "optimization/radius_report.json"],
            dict(
                radius=args.radius,
                iterations=args.radius_iterations,
                _code=["radius.py", "background.py", "surface_rod_reorientation.py"],
            ),
            lambda: radius_stage(out, args),
        )
        model = wm.read_mesh(str(out / "model_radius.msh"))
        controls = json.loads((out / "prism_controls.json").read_text())
        if not args.no_amips:

            def amp():
                result, _ = optimize(
                    model,
                    controls["source_rod_edges"],
                    out / "quality",
                    args.radius,
                    time_limit=args.quality_time_limit,
                    fixed_vids=controls["fixed_sheet_vids"],
                )
                wm.write_mesh(str(out / "model_quality.msh"), result)

            cp.run(
                "AMIPS",
                [out / "model_radius.msh", out / "prism_controls.json"],
                ["model_quality.msh", "quality/report.json"],
                dict(
                    time_limit=args.quality_time_limit,
                    _code=["mixed_tet_quality.py", "optimize_joint_amips.cpp"],
                ),
                amp,
            )
            model = wm.read_mesh(str(out / "model_quality.msh"))
            if boundary_mode:
                from refine_boundary_rod import final_quality

                model = final_quality(
                    out, json.loads((out / "outer_cap_controls.json").read_text()), args.radius, cp
                )
        return finish(out, model, evidence, args, cp)
    except Exception as error:
        save(
            out / "pipeline_failure.json",
            dict(completed=False, error=str(error), completed_stages=list(cp.records), order=ORDER),
        )
        raise
