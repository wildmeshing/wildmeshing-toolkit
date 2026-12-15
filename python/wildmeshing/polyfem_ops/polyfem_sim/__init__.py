#!/usr/bin/env python3
"""
polyfem_sim — build a PolyFEM simulation.json from a Python config
and run PolyFEM on it. Pairs with the boundary-extraction outputs
(`m_sim.msh` + `m_bdry_selection.txt` + `m_bdry_selection_id_map.txt`),
or with a mesh written from msh_boundary_extractor.simulation_mesh, whose
selections are physical groups of the mesh itself (no selection file, no
id_map): materials and BCs are given by physical-group / tag NAME (e.g.
"tag_0", "tag_0 & ambient") and resolved to polyfem integer ids.

Config (dict):
  input_msh          : str   — boundary-extracted _sim.msh
  input_selection    : str   — boundary selection file (polyfem
                               surface_selection); default
                               <stem>_bdry_selection.txt next to input_msh.
                               `selection_file` is a legacy alias.
  id_map             : str   — default <stem>_bdry_selection_id_map.txt
  scale              : float — geometry scale (default 0.001); shorthand for
                               transformation.scale = [scale]*mesh_dim
  transformation     : dict  — polyfem geometry transform, deep-merged over
                               the scale (so {"scale": [0.001,-0.001,0.001]}
                               flips y; translation/rotation also allowed)
  materials          : dict  — {tag_name|phys_tag: polyfem material fields}
  boundary_conditions: dict  — pass-through, except dirichlet/neumann items
                               may use "selection": "tag_0 & ambient" (or a
                               list of names) instead of "id"
  initial_conditions : dict  — pass-through; "id" is the volumetric body id
                               from the boundary-extraction output_groups,
                               or a body's tag name
  contact / time / solver / output / space : dict — optional pass-through
  save_vtu           : bool  — emit paraview .vtu/.pvd (default True)
  save_restart       : bool  — have PolyFEM write a checkpoint after every time
                               step, overwriting sim_output/checkpoint.hdf5, so
                               a later run can resume (default False; a
                               time-dependent simulation only)
  resume             : bool  — resume from sim_output/checkpoint.hdf5 if there
                               is one (default False). PolyFEM takes the whole
                               configuration from the checkpoint, so cfg must
                               build the simulation.json that wrote it;
                               force_resume resumes anyway, on the
                               checkpoint's settings

Example:
  cfg = {
    "input_msh": "output/m_sim.msh",
    "materials": {"tag_0": {"type": "NeoHookean", "E": 1e9, "nu": 0.3, "rho": 1000}},
    "boundary_conditions": {
        "rhs": [0, -9.81, 0],
        "dirichlet_boundary": [{"selection": "tag_0 & ambient", "value": [0, 0, 0]}],
    },
    "time": {"integrator": "ImplicitEuler", "tend": 2.0, "dt": 0.05},
  }
  polyfem_sim.run(cfg, out_dir=Path("output/sim"))
"""

import copy
import json
import math
import re
from pathlib import Path

import gmsh
import numpy as np

from ..polyfem_utils import (PARAVIEW_DEFAULTS, deep_merge, mesh_group_resources,
                             polyfem_bin as _polyfem_bin,
                             geometry_block, get_mesh_info,
                             run_streaming)


def _diff_json_keys(a, b, path: str = "") -> list:
    """Return dotted-path strings of fields where two json structures differ.
    Recurses into dicts; lists and scalars compared atomically."""
    if isinstance(a, dict) and isinstance(b, dict):
        out = []
        for k in sorted(set(a) | set(b)):
            out.extend(_diff_json_keys(a.get(k), b.get(k), f"{path}.{k}" if path else k))
        return out
    return [] if a == b else [path or "<root>"]


SIM_DEFAULTS = {
    "scale":        0.001,
    "save_vtu":     True,
    "save_restart": False,
    "resume":       False,
}

# The checkpoint save_restart has PolyFEM write, in its output directory. No `{}`
# in the name, which PolyFEM would fill with the time step: one file, overwritten
# every step.
CHECKPOINT = "checkpoint.hdf5"

# Polyfem JSON section defaults — match the in-tree reference simulation.json
# (lego-head-3d-coarse). These are merged shallowly with whatever the user
# passes in cfg[<section>], so user values override individual fields.
SIM_SECTION_DEFAULTS = {
    "space": {
        "discr_order": 1,
        "advanced": {"bc_method": "sample"},
    },
    "time": {
        "tend": 0.5,
        "dt": 0.01,
        "integrator": "ImplicitEuler",
    },
    "contact": {
        "enabled": True,
        "dhat": 1e-5,
        "friction_coefficient": 0.0,
        "epsv": 1e-3,
        "use_gcp_formulation": True,
        "use_adaptive_dhat": False,
    },
    "solver": {
        "linear": {
            "solver": ["Eigen::AccelerateLDLT", "Eigen::PardisoLDLT", "Eigen::CholmodDecomposition"],
        },
        "nonlinear": {
            "x_delta_tol": 0,
            "grad_norm_tol": 1e-6,
            "max_iterations": 500,
        },
        "advanced": {
            "lump_mass_matrix": False,
        },
        "contact": {
            "friction_convergence_tol": 0.01,
            "friction_iterations": 1,
            "barrier_stiffness": 1e2,
            "CCD": {
                "broad_phase": "BVH",
            },
        },
        "augmented_lagrangian": {
            "nonlinear": {
                "max_iterations": 500,
            },
        },
    },
}


# ---------------------------------------------------------------------------
# Parsers
# ---------------------------------------------------------------------------

def parse_id_map(path: str) -> dict:
    """Parse the *_id_map.txt written by msh_boundary_extractor. Returns
    {"bodies": {phys tag: group name}, "selections": {(region, filter|None):
    surface id}} — selections keyed by their exact expression strings."""
    bodies: dict = {}
    selections: dict = {}
    section = None
    body_re = re.compile(r"^\s*(\d+)\s*←\s*'([^']*)'\s*$")
    sel_re = re.compile(
        r"^\s*(\d+)\s*←\s*region='([^']*)'(?:\s+filter='([^']*)')?\s*$")
    with open(path) as f:
        for line in f:
            stripped = line.strip()
            if not stripped:
                continue
            if stripped.startswith("#"):
                low = stripped.lower()
                section = ("bodies" if "body" in low
                           else "selections" if "surface selection" in low
                           else None)
                continue
            if section == "bodies":
                m = body_re.match(line)
                if m:
                    bodies[int(m.group(1))] = m.group(2)
            elif section == "selections":
                m = sel_re.match(line)
                if m:
                    selections[(m.group(2), m.group(3))] = int(m.group(1))
    return {"bodies": bodies, "selections": selections}

def _selection_desc(region: str, filt) -> str:
    """A selection as the id_map writes it: region='...' [filter='...']. `filt` is None for
    a selection without a filter (the region's whole boundary)."""
    return f"region='{region}'" + (f" filter='{filt}'" if filt is not None else "")


# A selection's name in a simulation mesh (msh_boundary_extractor._sel_desc).
_SELECTION_NAME = re.compile(r"^region='([^']*)'(?:\s+filter='([^']*)')?$")


def msh_selections(msh_path: str, mesh_dim: int) -> dict:
    """The selections of a mesh written from simulation_mesh: its facet
    physical groups (2D: edges), named as the id_map names them. Returns
    {(region, filter|None): surface id}, as parse_id_map's "selections"."""
    selections: dict = {}
    gmsh.initialize()
    gmsh.open(str(msh_path))
    for d, ptag in gmsh.model.getPhysicalGroups(dim=mesh_dim - 1):
        m = _SELECTION_NAME.match(gmsh.model.getPhysicalName(d, ptag))
        if m:
            selections[(m.group(1), m.group(2))] = int(ptag)
    gmsh.finalize()
    return selections

# The boundary-condition lists whose items may name a "selection" instead of an "id".
_BC_LISTS = ("dirichlet_boundary", "neumann_boundary", "pressure_boundary",
             "obstacle_displacements")


def _resolve_bc_list(bc_list: list, selection_map: dict) -> list:
    """Resolve named surface selections to polyfem ids in a list of BC items.
    Items may carry `"selection": {"region": expr, "filter": expr?}` instead
    of `"id"`; the pair is matched against the id_map written by
    msh_boundary_extractor (exact expression strings)."""
    out = []
    for item in bc_list:
        if not isinstance(item, dict):
            out.append(item)
            continue
        item = dict(item)
        if "selection" in item and "id" not in item:
            sel = item.pop("selection")
            if not isinstance(sel, dict) or "region" not in sel:
                raise ValueError(
                    f"BC selection must be {{'region': expr, 'filter': expr?}} "
                    f"matching the id_map, got {sel!r} (name lists and "
                    f"'a & b' strings are no longer supported)")
            key = (sel["region"], sel.get("filter"))
            if key not in selection_map:
                avail = [_selection_desc(r, f)
                         for r, f in sorted(selection_map,
                                            key=lambda k: (k[0], k[1] or ""))]
                raise ValueError(
                    f"BC selection region='{key[0]}' filter='{key[1]}' not in "
                    f"id_map. Available: {avail}")
            item["id"] = selection_map[key]
        out.append(item)
    return out

def build_polyfem_sim_json(cfg: dict, msh_path: Path, sim_out_dir: Path,
                            name_to_tag: dict, id_map: dict,
                            mesh_dim: int, selections_in_mesh: bool = False) -> dict:
    scale = cfg.get("scale", SIM_DEFAULTS["scale"])
    save_vtu = cfg.get("save_vtu", SIM_DEFAULTS["save_vtu"])
    save_restart = cfg.get("save_restart", SIM_DEFAULTS["save_restart"])

    # ---- scale: scalar -> per-dim list (matches reference simulation.json)
    if isinstance(scale, (int, float)):
        scale_val = [float(scale)] * mesh_dim
    else:
        scale_val = list(scale)

    # ---- materials: keyed by tag name OR phys_tag int
    raw_mats = cfg.get("materials", {})
    materials = []
    for k, mat_def in raw_mats.items():
        if isinstance(k, str) and not k.lstrip("-").isdigit():
            if k not in name_to_tag:
                raise ValueError(
                    f"materials key '{k}' is not a physical group in the mesh. "
                    f"Available: {sorted(name_to_tag)}")
            phys_tag = name_to_tag[k]
        else:
            phys_tag = int(k)
        item = {"id": phys_tag}
        item.update(mat_def)
        materials.append(item)

    # ---- boundary conditions: resolve "selection" -> "id" and default
    # `dimension` to all-true at mesh_dim if user omits it.
    raw_bc = dict(cfg.get("boundary_conditions", {}))
    sel_map = id_map["selections"]
    for key in _BC_LISTS:
        if key in raw_bc and isinstance(raw_bc[key], list):
            raw_bc[key] = _resolve_bc_list(raw_bc[key], sel_map)
    for item in raw_bc.get("dirichlet_boundary", []):
        if isinstance(item, dict) and "dimension" not in item:
            item["dimension"] = [True] * mesh_dim

    # ---- geometry: include the boundary selection file if it exists alongside
    # `transformation` starts from cfg["scale"] (or the default) and is
    # deep-merged with cfg["transformation"]. So `sim_cfg["scale"]` still
    # works as before, and users who want translation / rotation / a flipped
    # axis (e.g. {"scale": [1, -1, 1]}) just set transformation directly.
    sel_file = cfg.get("input_selection") or cfg.get("selection_file")
    if sel_file is None and not selections_in_mesh:
        sel_default = msh_path.parent / (
            msh_path.stem.removesuffix("_sim") + "_bdry_selection.txt"
            if msh_path.stem.endswith("_sim")
            else msh_path.stem + "_bdry_selection.txt"
        )
        if sel_default.exists():
            sel_file = str(sel_default)
    geom = geometry_block(msh_path, scale_val,
                          transformation=cfg.get("transformation"),
                          surface_selection=sel_file)

    j: dict = {
        "geometry": [geom],
        "materials": materials,
        "space": deep_merge(SIM_SECTION_DEFAULTS["space"], cfg.get("space", {})),
        "time": deep_merge(SIM_SECTION_DEFAULTS["time"], cfg.get("time", {})),
        "boundary_conditions": raw_bc,
        "contact": deep_merge(SIM_SECTION_DEFAULTS["contact"], cfg.get("contact", {})),
        "solver": deep_merge(SIM_SECTION_DEFAULTS["solver"], cfg.get("solver", {})),
    }
    if "initial_conditions" in cfg:
        # An item's "id" may be a body's tag name, as materials keys may.
        def body(it):
            if not (isinstance(it, dict) and isinstance(it.get("id"), str)):
                return it
            if it["id"] not in name_to_tag:
                raise ValueError(
                    f"initial_conditions id '{it['id']}' is not a physical group in "
                    f"the mesh. Available: {sorted(name_to_tag)}")
            return dict(it, id=name_to_tag[it["id"]])
        j["initial_conditions"] = {
            key: [body(it) for it in items] if isinstance(items, list) else items
            for key, items in cfg["initial_conditions"].items()}

    # Pass-through sections (skip the ones with defaults; keep this loop for
    # any future top-level section the user wants to inject).
    for section in ():
        if section in cfg:
            j[section] = cfg[section]

    # Output: only emit the `paraview` block when save_vtu is on (matches
    # the reference simulation.json which only has the paraview section).
    output: dict = dict(cfg.get("output", {}))
    if save_vtu:
        output["paraview"] = deep_merge(
            deep_merge(PARAVIEW_DEFAULTS, {"skip_frame": 1}),
            output.get("paraview", {}))
    if save_restart:
        output["checkpoint"] = deep_merge({"path": CHECKPOINT}, output.get("checkpoint", {}))
    j["output"] = output

    return j


# ---------------------------------------------------------------------------
# Runner
# ---------------------------------------------------------------------------

def run(cfg: dict, out_dir=None, in_dirname: str = "sim_input",
        out_dirname: str = "sim_output") -> Path:
    msh_path = Path(cfg["input_msh"]).resolve()
    if not msh_path.exists():
        raise FileNotFoundError(f"input_msh not found: {msh_path}")

    out_dir = Path(out_dir) if out_dir is not None else (
        msh_path.parent / "sim")
    # Generated polyfem inputs go to
    # in_dirname/, everything polyfem writes (vtu/pvd, log, checkpoint)
    # to out_dirname/. Override the names e.g. to "input"/"output" when
    # out_dir is already a per-simulation folder.
    sim_in_dir = out_dir / in_dirname
    sim_out_dir = out_dir / out_dirname
    sim_in_dir.mkdir(parents=True, exist_ok=True)
    sim_out_dir.mkdir(parents=True, exist_ok=True)

    polyfem = _polyfem_bin()

    _, mesh_dim, name_to_tag, _, _ = get_mesh_info(str(msh_path))

    # id_map: explicit cfg["id_map"] wins; else derive from input_selection
    # (replace ".txt" with "_id_map.txt"); else the mesh's own selections
    # (simulation_mesh), with any selection file or id_map next to it an
    # older run's; else fall back to the mesh stem.
    id_map_path = cfg.get("id_map")
    sel_cfg = cfg.get("input_selection") or cfg.get("selection_file")
    mesh_selections = (msh_selections(msh_path, mesh_dim)
                       if id_map_path is None and sel_cfg is None else {})
    if id_map_path is None and sel_cfg is not None:
        sel_path = Path(sel_cfg)
        id_map_path = sel_path.with_name(sel_path.stem + "_id_map.txt")
    if mesh_selections:
        id_map = {"bodies": {}, "selections": mesh_selections}
    else:
        if id_map_path is None:
            stem = msh_path.stem
            if stem.endswith("_sim"):
                stem = stem[: -len("_sim")]
            id_map_path = msh_path.parent / f"{stem}_bdry_selection_id_map.txt"
        id_map_path = Path(id_map_path)
        id_map = (parse_id_map(str(id_map_path))
                  if id_map_path.exists() else {"bodies": {}, "selections": {}})

    print(f"\n[polyfem_sim] mesh: {msh_path} (dim={mesh_dim})")
    if name_to_tag:
        print(f"  bodies: {name_to_tag}")
    if id_map["selections"]:
        print("  surface selections: " + ", ".join(
            f"{sid} ← {_selection_desc(region, filt)}"
            for (region, filt), sid in id_map["selections"].items()))

    sim_json = build_polyfem_sim_json(
        cfg, msh_path, out_dir, name_to_tag, id_map, mesh_dim,
        selections_in_mesh=bool(mesh_selections))

    sim_json_path = sim_in_dir / "simulation.json"

    # Resume from the checkpoint a save_restart run left in sim_output/. PolyFEM
    # takes the whole configuration from the checkpoint, so it resumes only the
    # simulation.json that wrote it: a change to cfg since would be ignored.
    json_to_run = sim_json_path
    checkpoint = sim_out_dir / CHECKPOINT
    if cfg.get("resume", SIM_DEFAULTS["resume"]) and checkpoint.exists():
        try:
            prior_json = json.loads(sim_json_path.read_text())
        except (FileNotFoundError, json.JSONDecodeError):
            prior_json = None
        if prior_json != json.loads(json.dumps(sim_json)):
            diffs = (_diff_json_keys(prior_json, sim_json) if prior_json is not None
                     else [f"no readable {sim_json_path.name}"])
            if not cfg.get("force_resume", False):
                raise RuntimeError(
                    f"cfg has changed since {checkpoint.name} was written: {diffs}\n"
                    f"  PolyFEM resumes on the checkpoint's own settings, so these changes\n"
                    f"  would be ignored. Fix one of:\n"
                    f"    - cfg['resume'] = False  (start fresh)\n"
                    f"    - delete {checkpoint}  (start fresh)\n"
                    f"    - cfg['force_resume'] = True  (resume on the checkpoint's settings)\n"
                    f"    - revert cfg so it matches {sim_json_path}")
            print(f"  resume: WARNING force_resume=True; the checkpoint's settings win over: {diffs}")
        json_to_run = sim_in_dir / "resume.json"
        json_to_run.write_text(json.dumps(
            {"input": {"checkpoint": {"path": str(checkpoint.resolve())}}}, indent=4))
        print(f"  resuming from {checkpoint} "
              f"(set cfg['resume']=False or delete it to start fresh)")
    else:
        sim_json_path.write_text(json.dumps(sim_json, indent=4))
        print(f"  wrote {sim_json_path}")

    cmd = [polyfem, "-j", str(json_to_run), "-o", str(sim_out_dir)]
    print(f"  running: {' '.join(cmd)}\n")
    returncode, stdout_lines = run_streaming(cmd, log_path=sim_out_dir / "polyfem.log")

    if returncode != 0:
        last = next((l.strip() for l in reversed(stdout_lines) if "Finished:" in l),
                    None)
        banner = "=" * 72
        print(f"\n{banner}\nPOLYFEM SIM FAILED (rc={returncode})", flush=True)
        if last:
            print(f"  last 'Finished:' line: {last}", flush=True)
        print(f"{banner}\n", flush=True)
        raise RuntimeError(
            f"PolyFEM sim failed (return code {returncode}); "
            f"last Finished line: {last!r}")

    return out_dir


# ---------------------------------------------------------------------------
# In process (wildmeshing built with WMTK_WITH_POLYFEM)
# ---------------------------------------------------------------------------

# The name the simulation JSON's geometry gives the mesh simulate() hands PolyFEM.
MESH_RESOURCE = "simulation_mesh"


def in_process() -> bool:
    """Whether this wildmeshing runs PolyFEM in process (built with WMTK_WITH_POLYFEM)."""
    from ... import _core
    return hasattr(_core, "polyfem_simulate")


def polyfem_mesh(mesh: dict) -> tuple:
    """PolyFEM's mesh group of a simulation mesh dictionary (simulation_mesh),
    numbered as from the file: wm.write_mesh numbers the physical groups of the
    faces (2D: edges) first, then of the cells, each in label order, and PolyFEM
    gives a face the first of its groups. So the selections are 1..S and the
    bodies S+1..S+B. Returns (group, mesh_dim, name_to_tag, selections), the
    last as msh_selections returns them."""
    if "tetrahedron" in mesh["cells"]:
        cell, face_cell, mesh_dim = "tetrahedron", "triangle", 3
    elif "triangle" in mesh["cells"]:
        cell, face_cell, mesh_dim = "triangle", "edge", 2
    else:
        raise ValueError("polyfem_mesh: the mesh has no tetrahedra or triangles")
    cells = mesh["cells"][cell]
    faces = mesh["cells"].get(face_cell)
    sel_labels = list(faces["attributes"]["tags"]["labels"]) if faces else []
    body_labels = list(cells["attributes"]["tags"]["labels"])
    in_body = np.asarray(cells["attributes"]["tags"]["values"]) != 0
    if (in_body.sum(axis=1) != 1).any():
        raise ValueError("polyfem_mesh: every cell must be in exactly one body")
    # PolyFEM's mesh keeps as many coordinates as its cells have dimensions, as its
    # .msh reader does.
    group = {"vertices": np.asarray(mesh["V"], dtype=float)[:, :mesh_dim],
             "cells": np.asarray(cells["connectivity"], dtype=np.int64),
             "body_ids": len(sel_labels) + 1 + in_body.argmax(axis=1)}
    if sel_labels:
        member = np.asarray(faces["attributes"]["tags"]["values"]) != 0
        selected = member.any(axis=1)
        group["boundary_elements"] = np.asarray(faces["connectivity"], dtype=np.int64)[selected]
        group["boundary_ids"] = 1 + member[selected].argmax(axis=1)
    name_to_tag = {name: len(sel_labels) + 1 + i for i, name in enumerate(body_labels)}
    selections = {}
    for i, label in enumerate(sel_labels):
        m = _SELECTION_NAME.match(label)
        if m:
            selections[(m.group(1), m.group(2))] = i + 1
    return group, mesh_dim, name_to_tag, selections


def simulate(cfg: dict, mesh: dict, out_dir=None, step_callback=None,
             out_dirname: str = "sim_output", obstacles: dict | None = None) -> np.ndarray:
    """Run cfg's simulation, as run() does, in this process, on a simulation
    mesh dictionary (simulation_mesh) instead of a mesh file. cfg is run()'s,
    without input_msh, input_selection and id_map. Needs a wildmeshing built
    with WMTK_WITH_POLYFEM (in_process()).

    Returns the final displacement at the rows of mesh["V"], in PolyFEM's
    units (after cfg's scale and transformation); step_callback(step,
    displacement) is called after each time step.

    Files: without out_dir, none. save_vtu and save_restart are off, and PolyFEM's
    per-step output (output.advanced.save_time_sequence) too unless cfg's output
    sets it. With out_dir, PolyFEM writes into out_dir/out_dirname what run()
    has it write. There is no resume in process.

    obstacles: {name: PolyFEM surface mesh group} (msh_boundary_extractor.obstacle_surfaces),
    each a fixed obstacle in mesh units, transformed as the mesh is; they need contact enabled.
    The displacement is still only at the rows of mesh["V"]."""
    from ... import _core
    if not hasattr(_core, "polyfem_simulate"):
        raise RuntimeError(
            "polyfem_sim.simulate: this wildmeshing is built without PolyFEM "
            "(WMTK_WITH_POLYFEM); use run() with a mesh file")
    for key in ("input_msh", "input_selection", "selection_file", "id_map"):
        if key in cfg:
            raise ValueError(f"polyfem_sim.simulate: '{key}' is for run(); the mesh is the argument")
    group, mesh_dim, name_to_tag, selections = polyfem_mesh(mesh)
    cfg = dict(cfg)
    if out_dir is None:
        for key in ("save_vtu", "save_restart"):
            if cfg.get(key):
                raise ValueError(f"polyfem_sim.simulate: {key} writes files; give an out_dir")
            cfg[key] = False
    sim_json = build_polyfem_sim_json(
        cfg, Path(MESH_RESOURCE), out_dir, name_to_tag,
        {"bodies": {}, "selections": selections}, mesh_dim, selections_in_mesh=True)
    output = sim_json["output"]
    if out_dir is None:
        output["advanced"] = deep_merge({"save_time_sequence": False}, output.get("advanced", {}))
    else:
        # As run() passes PolyFEM_bin -o.
        sim_out_dir = Path(out_dir).resolve() / out_dirname
        sim_out_dir.mkdir(parents=True, exist_ok=True)
        output["directory"] = str(sim_out_dir)

    print(f"\n[polyfem_sim] in process (dim={mesh_dim})")
    if name_to_tag:
        print(f"  bodies: {name_to_tag}")
    if selections:
        print("  surface selections: " + ", ".join(
            f"{sid} ← {_selection_desc(region, filt)}"
            for (region, filt), sid in selections.items()))
    resources, attributes = mesh_group_resources(MESH_RESOURCE, group)
    if obstacles:
        if not sim_json["contact"].get("enabled", False):
            raise ValueError("polyfem_sim.simulate: obstacles need contact enabled")
        transformation = sim_json["geometry"][0]["transformation"]
        if "dimensions" in transformation:  # relative to each mesh's own size
            raise ValueError("polyfem_sim.simulate: with obstacles, give the transformation's "
                             "scale, not its dimensions")
        for i, (name, surface) in enumerate(obstacles.items()):
            resource = f"obstacle_{i}"
            r, a = mesh_group_resources(resource, surface, mesh_type="surface")
            resources.update(r)
            attributes.update(a)
            sim_json["geometry"].append({"mesh": resource, "is_obstacle": True,
                                         "transformation": copy.deepcopy(transformation)})
        print("  obstacles: " + ", ".join(
            f"{name} ({len(surface.get('faces', surface.get('edges', [])))} "
            f"{'faces' if 'faces' in surface else 'edges'})"
            for name, surface in obstacles.items()))
    return _core.polyfem_simulate(sim_json, resources, attributes, step_callback)["displacement"]


# simulation()'s options that go to PolyFEM as run() passes them, checked by PolyFEM.
_SECTIONS = ("transformation", "materials", "boundary_conditions", "initial_conditions",
             "contact", "time", "solver", "space", "output")


def time_steps(options: dict):
    """The last step simulation(options, ...) solves: its steps run from 0 to it. Read as
    PolyFEM's State reads the time section it gets (options' "time" over SIM_SECTION_DEFAULTS'):
    time_steps when set, else ceil((tend - t0) / dt), t0 being 0 when not set. None when those
    are not plain numbers (a time with a unit)."""
    time = deep_merge(SIM_SECTION_DEFAULTS["time"], (options or {}).get("time") or {})

    def number(key, default=None):
        value = time.get(key, default)
        return None if isinstance(value, bool) or not isinstance(value, (int, float)) else value
    if time.get("time_steps") is not None:
        n = number("time_steps")
        return None if n is None else int(n)
    tend, dt, t0 = number("tend"), number("dt"), number("t0", 0)
    if tend is None or dt is None or t0 is None or dt <= 0:
        return None
    return math.ceil((tend - t0) / dt)


def _cell_vertices(mesh: dict, tags: list) -> np.ndarray:
    """The vertices of the cells of `tags` in a tagged mesh dictionary, sorted: the rows of
    mesh["V"] that simulation_mesh(mesh, tags, ...) keeps, in its order."""
    block = mesh["cells"]["tetrahedron" if "tetrahedron" in mesh["cells"] else "triangle"]
    labels = list(block["attributes"]["tags"]["labels"])
    M = np.asarray(block["attributes"]["tags"]["values"]) != 0
    C = np.asarray(block["connectivity"], dtype=np.int64)
    return np.unique(C[M[:, [labels.index(t) for t in tags]].any(axis=1)])


def _selection_key(selection) -> tuple:
    """A selection as assign_selection_ids tells selections apart: (region, filter|None)."""
    from ..mesh_core import normalize_selection
    region, filt, _ = normalize_selection(selection)
    return region.strip(), (filt.strip() if filt is not None else None)


def simulation(options: dict, meshes: dict, on_frame=None) -> tuple:
    """Simulate the cells of options["bodies"] of the tagged mesh dictionary
    meshes[options["input"]] in this process (a wildmeshing built with
    WMTK_WITH_POLYFEM), as a component's memory interface, against the fixed
    obstacles options["obstacles"] (msh_boundary_extractor.obstacle_surfaces), whose
    faces glued to a body hold that body's faces fixed. Options: spec.json; the
    sections run() passes to PolyFEM are PolyFEM's to check. The mesh is cut to its
    simulation mesh (simulation_mesh) on the selections the boundary conditions name.

    Returns ({"mesh": the simulation mesh at rest, with the obstacles' cells, a vertex
    attribute "displacement_<step>" for each step kept}, {"steps", "time",
    "max_displacement"}): the steps PolyFEM's own output keeps
    (output.paraview.skip_frame), each step's time, and the displacements in mesh units
    (the transformation's scale undone), zero at the obstacles' own vertices.
    on_frame(mesh, step, time, displacement), when given, is called with each step
    kept as soon as it is solved -- the result's mesh at rest (the same dictionary
    each call), the step, its time and its displacements as the result holds them --
    so that a window can show the frames so far. Writes no files."""
    from .. import spec as _spec
    from .msh_boundary_extractor import obstacle_surfaces, simulation_mesh
    p = _spec.validate(_spec.load_spec("polyfem_sim"),
                       {k: v for k, v in options.items() if k not in _SECTIONS})
    cfg = {k: options[k] for k in _SECTIONS if k in options}
    for key, value in cfg.items():
        if not isinstance(value, dict):
            raise ValueError(f"polyfem_sim: {key} must be an object, got {value!r}")
    moved = sorted(set(cfg.get("transformation", {})) - {"scale", "translation"})
    if moved:  # a rotation turns the displacements: undone only for a scale
        raise ValueError(f"polyfem_sim: transformation {moved} is not undone on the "
                         "displacements; give a scale and a translation only")
    skip = cfg.get("output", {}).get("paraview", {}).get("skip_frame", 1)
    if not isinstance(skip, int) or skip < 1:
        raise ValueError(f"polyfem_sim: output.paraview.skip_frame must be >= 1, got {skip!r}")
    if p["input"] not in meshes:
        raise KeyError(f"polyfem_sim: no mesh '{p['input']}' in meshes")
    if "obstacle_displacements" in cfg.get("boundary_conditions", {}):
        raise ValueError("polyfem_sim: boundary_conditions.obstacle_displacements: obstacles "
                         "are fixed; moving obstacles are not supported")
    mesh, bodies, obstacles = meshes[p["input"]], list(p["bodies"]), list(p["obstacles"])
    dim = 3 if "tetrahedron" in mesh["cells"] else 2

    surfaces = {}
    if obstacles:
        with_material = sorted(set(cfg.get("materials", {})) & set(obstacles))
        if with_material:
            raise ValueError(f"polyfem_sim: materials {with_material} are obstacles, which "
                             "take no material")
        surfaces, glued = obstacle_surfaces(mesh, bodies, obstacles)
        # A body glued to an obstacle is held there, after the conditions given: a face
        # one of those names keeps its value (simulation_mesh gives a face its first selection).
        bc = dict(cfg.get("boundary_conditions", {}))
        dirichlet = list(bc.get("dirichlet_boundary", []))
        given = {_selection_key(item["selection"]) for item in dirichlet
                 if isinstance(item, dict) and "selection" in item}
        for body, obstacle, n in glued:
            selection = {"region": body, "filter": obstacle}
            print(f"  {body} is glued to obstacle {obstacle} by {n} "
                  f"{'faces' if dim == 3 else 'edges'}: held fixed there")
            if _selection_key(selection) not in given:
                dirichlet.append({"selection": selection, "value": [0] * dim})
        if glued:
            cfg["boundary_conditions"] = dict(bc, dirichlet_boundary=dirichlet)

    selections = []
    for key in _BC_LISTS:
        for item in cfg.get("boundary_conditions", {}).get(key, []):
            if isinstance(item, dict) and "selection" in item and item["selection"] not in selections:
                selections.append(item["selection"])
    sim = simulation_mesh(mesh, bodies, selections)
    # The result's mesh: the bodies and the obstacles; the bodies' vertices are its rows `rows`.
    result, rows = sim, None
    if obstacles:
        result = simulation_mesh(mesh, bodies + obstacles, selections, verbose=False)
        rows = np.searchsorted(_cell_vertices(mesh, bodies + obstacles), _cell_vertices(mesh, bodies))
    scale = np.broadcast_to(np.asarray(cfg.get("transformation", {}).get("scale", p["scale"]),
                                       dtype=float), (dim,))
    time = deep_merge(SIM_SECTION_DEFAULTS["time"], cfg.get("time", {}))
    frames = {}

    def keep(step, displacement):
        if step % skip == 0:
            u = np.array(displacement, dtype=float) / scale  # -> mesh units
            if rows is not None:
                full = np.zeros((len(result["V"]), u.shape[1]))
                full[rows] = u
                u = full
            frames[step] = u
            if on_frame is not None:
                on_frame(result, step, time.get("t0", 0.0) + step * time["dt"], frames[step])

    simulate(dict(cfg, scale=p["scale"]), sim, step_callback=keep, obstacles=surfaces)
    steps = sorted(frames)
    attributes = dict(result.get("vertex_attributes") or {})
    attributes.update({f"displacement_{step}": frames[step] for step in steps})
    return {"mesh": dict(result, vertex_attributes=attributes)}, {
        "steps": steps,
        "time": [time.get("t0", 0.0) + step * time["dt"] for step in steps],
        "max_displacement": max((float(np.abs(u).max()) for u in frames.values()), default=0.0)}


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main():
    import argparse
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config", help="Path to config JSON")
    ap.add_argument("--out-dir", default=None, help="Output directory")
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = json.load(f)
    run(cfg, out_dir=args.out_dir)


if __name__ == "__main__":
    main()
