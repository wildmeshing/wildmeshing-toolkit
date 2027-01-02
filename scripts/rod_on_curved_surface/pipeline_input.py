"""Shared input preparation for the ordered rod-shell pipeline."""

import copy
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np
import wildmeshing as wm

from native_helpers import executable
from native import from_mesh, cell_faces


PREPARED_FILES = [
    "rod.msh",
    "sheet.msh",
    "surface_prepared.msh",
    "surface_prepare_input.msh",
    "surface_rod_offset.msh",
    "surface_prepare_report.json",
    "surface_prepare_config.json",
]


def save(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Checkpoints:
    def __init__(self, out, resume):
        self.out = Path(out)
        self.resume = resume
        self.records = {}
        (self.out / "checkpoints").mkdir(parents=True, exist_ok=True)

    def run(self, name, inputs, outputs, parameters, operation):
        code = [
            "rod_shell_pipeline.py",
            "pipeline_input.py",
            "reoriented_pipeline.py",
        ] + parameters.pop("_code", [])
        signature = dict(
            inputs={str(Path(p).resolve()): digest(p) for p in inputs},
            parameters=parameters,
            code={p: digest(Path(__file__).with_name(p)) for p in code},
        )
        record = self.out / "checkpoints" / (name + ".json")
        outputs = [self.out / p for p in outputs]
        if self.resume and record.exists():
            old = json.loads(record.read_text())
            if old["signature"] == signature and all(
                p.exists() and digest(p) == old["outputs"].get(str(p.relative_to(self.out)))
                for p in outputs
            ):
                self.records[name] = old
                print(name, "reused verified checkpoint", flush=True)
                return
        started = time.monotonic()
        print(name, "running", flush=True)
        operation()
        value = dict(
            signature=signature,
            outputs={str(p.relative_to(self.out)): digest(p) for p in outputs},
            seconds=time.monotonic() - started,
        )
        save(record, value)
        self.records[name] = value


def canonical_tags(mesh, sheet_tag, rod_tag):
    result = copy.deepcopy(mesh)
    for kind, source, target in [("triangle", sheet_tag, "sheet"), ("edge", rod_tag, "rod")]:
        block = result["cells"][kind]
        tag = block["attributes"]["tags"]
        labels = list(tag["labels"])
        values = np.asarray(tag["values"])
        if source not in labels:
            raise ValueError(f"{kind} has no tag {source!r}")
        if target != source:
            if target in labels:
                raise ValueError("canonical tag conflicts with another existing tag: " + target)
            tag["values"] = np.column_stack([values, values[:, labels.index(source)]]).astype(
                np.uint8
            )
            tag["labels"] = labels + [target]
    return result


def selected(mesh, kind, tag):
    b = mesh["cells"][kind]
    a = b["attributes"]["tags"]
    return np.asarray(b["connectivity"])[np.asarray(a["values"])[:, a["labels"].index(tag)] != 0]


def free_rod_edges(mesh):
    surface = {
        tuple(sorted((int(f[i]), int(f[(i + 1) % 3]))))
        for f in selected(mesh, "triangle", "sheet")
        for i in range(3)
    }
    return [e for e in selected(mesh, "edge", "rod") if tuple(sorted(e)) not in surface]


def verify_source(mesh, source, material=None):
    points, cells = from_mesh(mesh)
    positions = {tuple(p): i for i, p in enumerate(points)}
    try:
        rows = [positions[tuple(p)] for p in source["V"]]
    except KeyError as error:
        raise ValueError("an original rod coordinate is missing") from error
    chosen = cells if material is None else [c for c in cells if c["region"] == material]
    edges = {
        tuple(sorted((a, b)))
        for c in chosen
        for f in cell_faces(c)
        for a, b in zip(f, f[1:] + f[:1])
    }
    missing = [
        i
        for i, (a, b) in enumerate(source["cells"]["edge"]["connectivity"])
        if tuple(sorted((rows[a], rows[b]))) not in edges
    ]
    if missing:
        raise ValueError("original source edges lost: " + str(missing[:12]))
    return rows


def shell_seed(mesh):
    result = copy.deepcopy(mesh)
    if "corr_input_vid" in result["vertex_attributes"]:
        result["vertex_attributes"]["surface_rod_parent_vid"] = result["vertex_attributes"].pop(
            "corr_input_vid"
        )
    result["vertex_attributes"].pop("labels", None)
    return result


def prepare(args, out, checkpoints):
    if args.prepared_input:
        src = args.prepared_input.resolve()
        cfg = json.loads((src / "surface_prepare_config.json").read_text())
        if cfg["radius"] != args.radius:
            raise ValueError("2D checkpoint radius differs from requested radius")
        if cfg.get("sheet_tag", "sheet") != "sheet":
            raise ValueError(
                "prepared checkpoint must use the canonical sheet tag; use --input for tag normalization"
            )

        def copy_prepared():
            for name in PREPARED_FILES:
                shutil.copy2(src / name, out / name)

        checkpoints.run(
            "surface_bijection",
            [src / p for p in PREPARED_FILES],
            PREPARED_FILES,
            dict(radius=args.radius, source="prepared"),
            copy_prepared,
        )
    else:
        if not args.source_rod or not args.source_sheet:
            raise ValueError("--input requires the original --source-rod and --source-sheet")

        def embed():
            from feature_cleanup import restore_source_curve

            mesh = canonical_tags(wm.read_mesh(str(args.input)), args.sheet_tag, args.rod_tag)
            source = wm.read_mesh(str(args.source_rod))
            sheet = wm.read_mesh(str(args.source_sheet))
            mesh, report = restore_source_curve(mesh, source)
            verify_source(mesh, source)
            surface_edges = {
                tuple(sorted((int(f[i]), int(f[(i + 1) % 3]))))
                for f in selected(mesh, "triangle", "sheet")
                for i in range(3)
            }
            block = mesh["cells"]["edge"]
            tag = block["attributes"]["tags"]
            bits = np.asarray(tag["values"])
            labels = list(tag["labels"])
            flags = np.asarray(
                [
                    bool(r[labels.index("rod")]) and tuple(sorted(e)) in surface_edges
                    for e, r in zip(block["connectivity"], bits)
                ],
                np.uint8,
            )
            if not flags.any():
                raise ValueError("no source rod edge is embedded on the tagged sheet")
            name = "surface_rod"
            if name in labels:
                bits = bits.copy()
                bits[:, labels.index(name)] = flags
            else:
                bits = np.column_stack([bits, flags])
                labels.append(name)
            tag.update(values=bits.astype(np.uint8), labels=labels)
            wm.write_mesh(str(out / "embedding_feature_exact.msh"), mesh)
            wm.write_mesh(str(out / "rod.msh"), source)
            wm.write_mesh(str(out / "sheet.msh"), sheet)
            save(out / "embedding_cleanup_report.json", report)

        checkpoints.run(
            "source_embedding",
            [args.input, args.source_rod, args.source_sheet],
            [
                "embedding_feature_exact.msh",
                "rod.msh",
                "sheet.msh",
                "embedding_cleanup_report.json",
            ],
            dict(sheet_tag=args.sheet_tag, rod_tag=args.rod_tag, _code=["feature_cleanup.py"]),
            embed,
        )

        def march_sheet():
            from surface_march import march

            march(
                out,
                wm.read_mesh(str(out / "embedding_feature_exact.msh")),
                radius=args.radius,
                protected_tags="sheet | rod",
                rod_tag="surface_rod",
            )

        checkpoints.run(
            "sheet_march",
            [out / "embedding_feature_exact.msh"],
            ["surface_rod_offset.msh", "surface_prepare_input.msh", "surface_march_report.json"],
            dict(radius=args.radius, _code=["surface_march.py", "march_surface.cpp"]),
            march_sheet,
        )

        def prepare_sheet():
            cfg = dict(
                input=str(out / "surface_prepare_input.msh"),
                output=str(out / "surface_prepared.msh"),
                report=str(out / "surface_prepare_report.json"),
                radius=args.radius,
                passes=18,
                sheet_tag="sheet",
                rod_tag="surface_rod",
                protected_curve_tag="rod",
                carrier_tolerance=args.carrier_tolerance,
            )
            save(out / "surface_prepare_config.json", cfg)
            with (out / "surface_prepare.log").open("w") as log:
                subprocess.run(
                    [str(executable("prepare_surface")), str(out / "surface_prepare_config.json")],
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    check=True,
                )
            report = json.loads((out / "surface_prepare_report.json").read_text())
            if report["bijective_regular_frames"] != sum(not f["joint"] for f in report["frames"]):
                from surface_bijection_repair import repair

                repair(out, cfg)

        checkpoints.run(
            "surface_bijection",
            [out / "surface_prepare_input.msh", out / "rod.msh", out / "sheet.msh"],
            ["surface_prepared.msh", "surface_prepare_report.json", "surface_prepare_config.json"],
            dict(
                radius=args.radius,
                carrier_tolerance=args.carrier_tolerance,
                _code=["prepare_surface.cpp", "surface_bijection_repair.py"],
            ),
            prepare_sheet,
        )
    report = json.loads((out / "surface_prepare_report.json").read_text())
    regular = [f for f in report["frames"] if not f["joint"]]
    if any(not f.get("bijective", f["bijective_two_sides"]) for f in regular):
        raise ValueError("sheet bijection is incomplete; shell construction was not run")
    verify_source(
        wm.read_mesh(str(out / "surface_prepared.msh")), wm.read_mesh(str(out / "rod.msh"))
    )


def helper(out, name, config, stem=None):
    stem = stem or name
    path = out / (stem + "_config.json")
    save(path, config)
    with (out / (stem + ".log")).open("w") as log:
        subprocess.run(
            [str(executable(name)), str(path)], stdout=log, stderr=subprocess.STDOUT, check=True
        )


def source_scene(args, out, cp):
    if not args.scene:
        return dict(
            mode="supplied_bijective_checkpoint"
            if args.prepared_input
            else "supplied_simwild_embedding"
        )
    scene = json.loads(args.scene.read_text())
    entries = scene["inputs"]
    base = args.scene.resolve().parent
    paths = {e["name"]: (base / e["file"]).resolve() for e in entries}
    types = [e["type"] for e in entries]
    rod_name = scene.get("rod", "rod")
    sheet_name = scene.get("sheet", "sheet")
    args.source_rod = paths[rod_name]
    args.source_sheet = paths[sheet_name]
    args.rod_tag = rod_name
    args.sheet_tag = sheet_name

    def run_simwild():
        meshes = {k: wm.read_mesh(str(p)) for k, p in paths.items()}
        rod = meshes[rod_name]
        name = "rod_input_stations"
        if name in meshes:
            raise ValueError("reserved scene input name: " + name)
        meshes[name] = dict(
            V=np.asarray(rod["V"]).copy(),
            cells={"point": dict(connectivity=np.arange(len(rod["V"]), dtype=np.int64)[:, None])},
        )
        options = dict(
            input=list(meshes),
            input_names=list(meshes),
            input_type=types + ["point"],
            simplify=False,
            preserve_topology=True,
            split_connected_components=False,
            length_rel=0.07,
            eps_rel=1e-6,
            max_iterations=0,
            coarsen_pass=False,
            num_threads=0,
        )
        options.update(scene.get("simwild", {}))
        save(out / "simwild_options.json", options)
        result, report = wm.simwild(options, meshes)
        wm.save(result, str(out / "simwild_embedding"), report)
        verify_source(result["mesh"], rod)

    cp.run(
        "simwild",
        [args.scene, *paths.values()],
        ["simwild_embedding.msh", "simwild_embedding.json"],
        dict(input_types=types),
        run_simwild,
    )
    args.input = out / "simwild_embedding.msh"
    return dict(mode="executed", scene=str(args.scene.resolve()), source_vertices_pinned=True)
