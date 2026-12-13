"""laplacian_smoothing -- smooth a selection's surfaces (3D; curves in 2D) or, with
smooth_dimension codimension_2, its curves in 3D, with a single polyfem solve: AMIPS on every
cell, a Laplacian penalty on the free vertices of what is smoothed and a fitting penalty (on by
default). Every other region boundary and tracked simplex, the boundary of what is smoothed and
its non-manifold vertices are held where they are by hard constraints (surface_selection: which
vertices); the mesh boundary by a Dirichlet condition, as before.

Options: spec.json here. smooth(options, meshes) runs on a mesh dictionary in this process (a
wildmeshing built with WMTK_WITH_POLYFEM), as a component's memory interface;
laplacian_smoothing(options) on a .msh through PolyFEM_bin. Both hand polyfem what problem()
builds. Their report holds why polyfem stopped (stop_reason, from its log) and after how many
iterations.
"""

import os
import re
from pathlib import Path

import numpy as np

from .. import spec as _spec
from ..constraints import fitting_constraint, laplacian_constraint, pin_constraint, write_hdf5
from ..mesh_core import TaggedMesh
from ..polyfem_utils import (OPT_DEFAULTS, PARAVIEW_DEFAULTS, _ANSI_RE, _resolve_amips_weights,
                             build_polyfem_json, deep_merge, mesh_group_resources, polyfem_bin,
                             reduced_mesh, step_run_polyfem_single)
from ..surface_selection import select_surface


_SMOOTHING_IGNORED_KEYS = (
    "sep", "init_dhat", "rtol",
    "barrier_stiffness", "alpha_n", "alpha_t",
    "use_adaptive_dhat",
)
# The names the smoothing JSON gives the mesh and the constraints (build_polyfem_json's soft
# constraints, the hard pin of the fixed vertices).
_MESH = "smoothing_mesh"
_FITTING, _LAPLACIAN = "interface_constraint.hdf5", "interface_constraint_laplacian.hdf5"
_PIN = "fixed_vertices.hdf5"
_FINISHED = re.compile(r"Finished: (.+?) took [^(]*\(iters=(\d+)")


def _engine_cfg(p: dict) -> dict:
    """The engine keys build_polyfem_json reads, from validated options (spec.json)."""
    return {
        "scale": p["scale"],
        "useFitting": p["use_fitting"],
        "useLaplacian": p["use_laplacian"],
        "useGraphLaplacian": p["use_graph_laplacian"],
        "normalizePenalties": p["normalize_penalties"],
        "weight_fitting": p["weight_fitting"],
        "weight_laplacian": p["weight_laplacian"],
        "max_iterations": p["max_iterations"],
        "smoothDisplacementsOrPositions": 1 if p["smooth_positions"] else 0,
        "save_vtu": p["save_vtu"],
        "ambient_like_tags": p["ambient_like_tags"],
    }


def _validated(options: dict) -> dict:
    """The options validated against spec.json, and against each other: a weight above 0 with
    use_fitting."""
    p = _spec.validate(_spec.load_spec("laplacian_smoothing"), options)
    p["selection"] = p["selection"].strip()
    if p["use_fitting"] and not p["weight_fitting"] > 0:
        raise ValueError("laplacian_smoothing: use_fitting needs a weight_fitting above 0 "
                         f"(got {p['weight_fitting']}); use_fitting false drops fitting")
    return p


def _prepare(cfg: dict) -> dict:
    """The smoothing's settings on engine keys: no contact, max_iterations as the nonlinear
    solver's cap, the body's AMIPS weight low."""
    cfg = dict(cfg)
    ignored_present = [k for k in _SMOOTHING_IGNORED_KEYS if k in cfg]
    if ignored_present:
        print(f"[run_smoothing] ignoring separation-only cfg keys: {ignored_present}")
    cfg["contact_enabled"] = False
    # In smoothing there's no outer dhat loop, so `max_iterations` is unambiguous —
    # alias it to `nl_max_iterations` for the polyfem nonlinear solver.
    if "max_iterations" in cfg and "nl_max_iterations" not in cfg:
        cfg["nl_max_iterations"] = cfg["max_iterations"]
    # With volume-normalized AMIPS the weights share the Laplacian's
    # currency; smoothing wants the fairing to win, so the body's
    # element-quality guard defaults low (pre-normalization it was
    # effectively ~1e-9 relative to the Laplacian).
    if "amips_body_weight" not in cfg and not any(
            k != "ambient" for k in (cfg.get("amips_weights") or {})):
        cfg["amips_body_weight"] = 1e-4
    return cfg


def problem(p: dict, mesh: dict) -> tuple:
    """What polyfem is handed for the validated options `p` on the mesh dictionary `mesh`:
    (sim_json, resources, attributes, scale, info, surface), the mesh and the constraints under
    the names sim_json gives them, info the sizes of what is smoothed ("selected": its simplices,
    faces or edges; "free": its free vertices; "frozen": the vertices held off the mesh boundary;
    "freed": the held vertices free_selection lets move, "ignored_edges", "ignored_vertices"),
    surface select_surface()'s result: the Laplacian's rows are its free vertices, in that order;
    a freed vertex gets no row, keeps its fitting term if it lies on what is smoothed, and else
    moves under AMIPS alone. Curves (codimension 2, or a 2D mesh's facets) get the
    1D Laplacian: 1/length weights, half the incident edges' lengths as mass."""
    cfg = _prepare(_engine_cfg(p))
    scale = cfg.get("scale", OPT_DEFAULTS["scale"])
    codimension = 2 if p["smooth_dimension"] == "codimension_2" else 1
    surface = select_surface(mesh, p["selection"], codimension, p["free_selection"])
    tagged = TaggedMesh.from_mesh(mesh)
    dim = tagged.mesh_dim
    simplices = surface["simplices"]
    nodes = surface["vertices"].astype(np.int32)  # polyfem reads local2global as int32
    if simplices.shape[1] == 3:  # faces, in 3D
        triangles = [tuple(int(v) for v in f) for f in simplices]
        edges = sorted({tuple(sorted(e))
                        for a, b, c in triangles for e in ((a, b), (b, c), (a, c))})
    else:  # edges: a 2D mesh's facets, or the curves of codimension 2
        triangles = None
        edges = [tuple(int(v) for v in e) for e in simplices]
    graph = cfg["useGraphLaplacian"]
    normalize = cfg["normalizePenalties"]
    local = {int(v): i for i, v in enumerate(nodes)}
    rows = [local[int(v)] for v in surface["free"]]

    constraints = {}
    if cfg["useFitting"]:
        constraints[_FITTING] = fitting_constraint(
            nodes, dim=dim, coords=tagged.coords, interface_edges=edges, graph=graph,
            normalize=normalize, interface_faces=triangles)
    if cfg["useLaplacian"] or graph:
        constraints[_LAPLACIAN] = laplacian_constraint(
            nodes, tagged.coords, edges, graph=graph, scale=scale, normalize=normalize,
            interface_faces=triangles,
            smooth_positions=cfg["smoothDisplacementsOrPositions"] == 1, rows=rows)
    else:  # the Laplacian is off
        cfg["useLaplacian"] = cfg["useGraphLaplacian"] = False

    group, material_tags, name_to_tag, tag_to_count, tag_to_volume = reduced_mesh(
        tagged, cfg.get("ambient_like_tags", []))
    cfg["amips_weights"] = _resolve_amips_weights(cfg)
    # out_dir "": the constraints' names are the files' names, here resources.
    sim_json = build_polyfem_json(
        cfg, Path(_MESH), Path(""), material_tags, dim, Path(""),
        name_to_tag=name_to_tag, tag_to_count=tag_to_count, tag_to_volume=tag_to_volume)
    sim_json["geometry"][0]["mesh"] = _MESH
    sim_json["output"] = {"advanced": {"save_time_sequence": False}}
    frozen = surface["frozen"]
    if len(frozen):  # as minimum_separation's protected_regions: a hard constraint
        constraints[_PIN], _ = pin_constraint(frozen, dim)
        sim_json.setdefault("constraints", {})["hard"] = [_PIN]

    resources, attributes = mesh_group_resources(_MESH, group)
    resources.update({f"{name}/{field}": values
                      for name, data in constraints.items() for field, values in data.items()})
    info = {"selected": int(len(simplices)), "free": len(rows), "frozen": int(len(frozen)),
            "freed": int(len(surface["freed"])),
            "ignored_edges": surface["ignored_edges"],
            "ignored_vertices": surface["ignored_vertices"]}
    return sim_json, resources, attributes, scale, info, surface


def _finish(lines) -> tuple:
    """Why polyfem's nonlinear solver stopped and after how many iterations, from its log: the
    last "Finished:" line; ("unknown", -1) without one."""
    found = [m for m in (_FINISHED.search(_ANSI_RE.sub("", line)) for line in lines) if m]
    if not found:
        return "unknown", -1
    return found[-1].group(1).strip(), int(found[-1].group(2))


def _check(p: dict, reason: str, iterations: int) -> None:
    """With throw_on_nonconvergence, refuse a solve stopped at max_iterations."""
    if p["throw_on_nonconvergence"] and "Iteration limit" in reason:
        raise RuntimeError(
            f"laplacian_smoothing: polyfem stopped at max_iterations ({iterations}) without "
            f"converging ({reason}); raise max_iterations, or unset throw_on_nonconvergence")


def smooth(options: dict, meshes: dict) -> tuple:
    """Smooth the tagged mesh dictionary meshes[options["input"]] in this process (a
    wildmeshing built with WMTK_WITH_POLYFEM). Options: spec.json; "output" is unused. Returns
    ({"mesh": the input mesh, its vertices moved}, report: "max_displacement" in mesh units,
    "stop_reason" and "iterations" of polyfem's nonlinear solve, and problem()'s sizes), as a
    component's memory interface; writes no files."""
    from ... import _core
    if not hasattr(_core, "polyfem_simulate"):
        raise RuntimeError("laplacian_smoothing.smooth: this wildmeshing is built without "
                           "PolyFEM (WMTK_WITH_POLYFEM); use laplacian_smoothing()")
    p = _validated(options)
    if p["save_vtu"]:
        raise ValueError("laplacian_smoothing.smooth: save_vtu writes files; smooth writes none")
    if p["input"] not in meshes:
        raise KeyError(f"laplacian_smoothing.smooth: no mesh '{p['input']}' in meshes")
    mesh = meshes[p["input"]]
    sim_json, resources, attributes, scale, info, _ = problem(p, mesh)
    result = _core.polyfem_simulate(sim_json, resources, attributes)
    reason, iterations = _finish(result.get("log", []))
    _check(p, reason, iterations)
    u = np.asarray(result["displacement"])
    V = np.array(mesh["V"], dtype=np.float64)
    V[:, :u.shape[1]] += u / scale          # solver units -> mesh units
    return {"mesh": dict(mesh, V=V)}, {"max_displacement": float(np.abs(u).max() / scale),
                                       "stop_reason": reason, "iterations": iterations, **info}


def _write_reduced_msh(group: dict, path: Path, dim: int) -> None:
    """problem()'s reduced mesh as the .msh PolyFEM_bin reads: every vertex, node tag = its
    index + 1; the ambient cells (body 1) and the body cells (body 2) as physical groups 1 and
    2, named "ambient" and "body"."""
    import gmsh
    V = np.asarray(group["vertices"], dtype=np.float64)
    cells = np.asarray(group["cells"], dtype=np.int64)
    body = np.asarray(group["body_ids"])
    coords = np.zeros((len(V), 3))
    coords[:, :dim] = V[:, :dim]
    gmsh.initialize()
    try:
        gmsh.model.add("polyfem_reduced_input")
        entities = [gmsh.model.addDiscreteEntity(dim) for _ in (1, 2)]
        gmsh.model.mesh.addNodes(dim, entities[0], list(range(1, len(V) + 1)),
                                 coords.ravel().tolist())
        next_id = 1
        for entity, b in zip(entities, (1, 2)):
            rows = cells[body == b]
            if len(rows):
                gmsh.model.mesh.addElementsByType(entity, 4 if dim == 3 else 2,
                                                  list(range(next_id, next_id + len(rows))),
                                                  (rows + 1).ravel().tolist())
                next_id += len(rows)
        for entity, b, name in zip(entities, (1, 2), ("ambient", "body")):
            gmsh.model.setPhysicalName(dim, gmsh.model.addPhysicalGroup(dim, [entity], b), name)
        gmsh.option.setNumber("Mesh.MshFileVersion", 4.1)
        gmsh.write(str(path))
    finally:
        gmsh.finalize()


def laplacian_smoothing(options: dict) -> dict:
    """Smooth the .msh options["input"] through PolyFEM_bin ($POLYFEM_BIN): what smooth() does,
    the problem written to files -- the constraints (.hdf5), the reduced mesh and smoothing.json
    in <output dir>/smooth_input, polyfem's output and log in <output dir>/smooth_output -- and
    the smoothed mesh to <options["output"]>.msh. Returns the validated options, the report as
    smooth() gives it under "report"."""
    import wildmeshing as wm
    p = _validated(options)
    out_dir = Path(os.path.dirname(p["output"]) or ".").resolve()
    sim_in, sim_out = out_dir / "smooth_input", out_dir / "smooth_output"
    sim_in.mkdir(parents=True, exist_ok=True)
    sim_out.mkdir(parents=True, exist_ok=True)
    mesh = wm.read_mesh(str(Path(p["input"]).resolve()))
    sim_json, resources, attributes, scale, info, _ = problem(p, mesh)

    for name in (_FITTING, _LAPLACIAN, _PIN):
        fields = {k[len(name) + 1:]: v for k, v in resources.items() if k.startswith(name + "/")}
        if fields:
            write_hdf5(str(sim_in / name), fields)
    constraints = sim_json.get("constraints", {})
    for soft in constraints.get("soft", []):
        soft["data"] = str(sim_in / soft["data"])
    if "hard" in constraints:
        constraints["hard"] = [str(sim_in / h) for h in constraints["hard"]]
    reduced = sim_in / f"{Path(p['input']).stem}_polyfem.msh"
    group = {k[len(_MESH) + 1:]: v for k, v in resources.items() if k.startswith(_MESH + "/")}
    _write_reduced_msh(group, reduced, np.asarray(group["vertices"]).shape[1])
    sim_json["geometry"][0]["mesh"] = str(reduced)
    solution = sim_out / "solution.txt"
    sim_json["output"] = {
        **({"paraview": deep_merge(PARAVIEW_DEFAULTS, {})} if p["save_vtu"] else {}),
        "data": {"solution": str(solution), "advanced": {"reorder_nodes": True}}}

    step_run_polyfem_single(polyfem_bin(), sim_json, sim_in / "smoothing.json", sim_out)
    with open(sim_out / "polyfem.log", encoding="utf-8", errors="replace") as f:
        reason, iterations = _finish(f.read().splitlines())
    _check(p, reason, iterations)
    u = np.loadtxt(str(solution))
    if u.ndim == 1:
        u = u[:, None]
    V = np.array(mesh["V"], dtype=np.float64)
    V[:, :u.shape[1]] += u / scale
    wm.write_mesh(f"{p['output']}.msh", dict(mesh, V=V))
    report = {"max_displacement": float(np.abs(u).max() / scale), "stop_reason": reason,
              "iterations": iterations, **info}
    print(f"[laplacian_smoothing] {report}")
    return dict(p, report=report)
