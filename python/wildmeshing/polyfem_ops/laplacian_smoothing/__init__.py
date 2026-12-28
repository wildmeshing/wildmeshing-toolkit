"""laplacian_smoothing -- smooth a selection's surfaces (3D; curves in 2D) or, with
smooth_dimension codimension_2, its curves in 3D, with one PolyFEM solve on the mesh of AMIPS and
a low-pass filter of the surface S's positions x (mesh units), smoothing_mode saying which:

  bilaplacian_c1 (the default)
    E(x) = sum_T w_T AMIPS_T(x)
           + 1 / (|S| t) [ 1/2 sum_{i in F} m_i |x_i - X_i|^2 + t^2 / 2 sum_{i in R} |(C x)_i|^2 / m_i ]
  laplacian_c0
    E(x) = sum_T w_T AMIPS_T(x)
           + 1 / (|S| t) [ 1/2 sum_{i in F} m_i |x_i - X_i|^2 + t / 2 x^T (-C) x ].

A fitting term holds the surface to its rest positions X; the bilaplacian (the second sum
approximates the integral of |Laplacian x|^2 over S) or the Laplacian (the Dirichlet energy, the
integral of |grad x|^2) smooths it. t (a length squared) sets the cutoff, near sqrt(t): without
AMIPS, on a closed surface, a mode of -C phi = lambda M phi is scaled by 1 / (1 + t^2 lambda^2),
or by 1 / (1 + t lambda) -- the same cutoff, a softer roll-off, and large features shrink more. C
is S's cotangent Laplacian (1/length weights on a curve), M its lumped mass (barycentric areas;
half the incident edges' lengths on a curve), both from the rest surface as it is (no
retriangulation); |S| is M's trace.

What is pinned (hard constraints): what surface_selection holds -- every other region boundary and
tracked simplex, the boundary of what is smoothed and its non-manifold vertices -- and, in
bilaplacian_c1, the one-ring of those on the surface: the two outermost layers fix the position
and the tangent at the boundary (C1), which the fourth-order bilaplacian needs. In laplacian_c0
those vertices alone (C0, the position), all the second-order Laplacian needs. The mesh boundary is
fixed (Dirichlet). F, the fitted vertices: the free ones but the pinned one-ring; R, the
bilaplacian's rows: every free vertex, the one-ring's included. A vertex free_selection frees is
not pinned and has no fitting term (nor a bilaplacian row of its own); in bilaplacian_c1 its
one-ring is pinned as the held vertices' is.

The Laplacian term is (1/2) ||G x||^2 / |S| with G the per-element gradients (gradient_operator):
G^T G = -C exactly, an obtuse triangle's negative cotangent weights included, so it is a PolyFEM
soft constraint without clamping a weight or retriangulating.

AMIPS is a barrier at det J_T = 0 that keeps every cell valid: with use_rest_pose false (the
default) J_T is measured against the regular cell, which PolyFEM's AMIPS counts once per cell, so
each cell's weight is w_T = w_A V_T / V (one material per distinct weight, each cell's body id its
weight's material); with use_rest_pose true J_T is the deformation gradient from the rest cell,
which PolyFEM integrates over the rest volume, one material of weight w_A / (V scale^d). PolyFEM's
backtracking line search keeps every det J_T > 0.

Options: spec.json here. smooth(options, meshes) runs on a mesh dictionary in this process (a
wildmeshing built with WMTK_WITH_POLYFEM), as a component's memory interface. The report holds why
the solve stopped (from its log) and after how many Newton iterations.
"""

import numpy as np
import scipy.sparse as sp

from .. import spec as _spec
from ..constraints import get_mass_matrix, get_stiffness_matrix, pin_constraint
from ..mesh_core import TaggedMesh
from ..polyfem_utils import geometry_block, mesh_group_resources, polyfem_stop
from ..surface_selection import select_surface


# The names the smoothing JSON gives the mesh and the constraints (the fitting soft constraint,
# the smoothing mode's soft constraint, the hard pin of the held vertices and, in bilaplacian_c1,
# their one-ring).
_MESH = "smoothing_mesh"
_FITTING = "fitting.hdf5"
_SMOOTHING = {"bilaplacian_c1": "bilaplacian.hdf5", "laplacian_c0": "laplacian.hdf5"}
_PIN = "fixed_vertices.hdf5"


def _validated(options: dict) -> dict:
    """The options validated against spec.json, and t and amips_weight above 0."""
    p = _spec.validate(_spec.load_spec("laplacian_smoothing"), options)
    p["selection"] = p["selection"].strip()
    if not p["t"] > 0:
        raise ValueError(f"laplacian_smoothing: t must be above 0 (a length squared), got {p['t']}")
    if not p["amips_weight"] > 0:
        raise ValueError(f"laplacian_smoothing: amips_weight must be above 0, got "
                         f"{p['amips_weight']}")
    return p


def _edges(simplices: np.ndarray) -> np.ndarray:
    """The distinct edges of faces (rows of 3) or the edges themselves (rows of 2), sorted rows."""
    if simplices.shape[1] == 3:
        e = np.concatenate([simplices[:, [0, 1]], simplices[:, [1, 2]], simplices[:, [0, 2]]])
    else:
        e = simplices
    return np.unique(np.sort(e, axis=1), axis=0)


def one_ring(simplices: np.ndarray, mask: np.ndarray) -> np.ndarray:
    """The vertices that share an edge of `simplices` with a vertex of `mask` (a boolean array
    over the vertices), those of `mask` excepted."""
    E = _edges(simplices)
    ring = np.zeros(len(mask), dtype=bool)
    ring[E[mask[E[:, 0]], 1]] = True
    ring[E[mask[E[:, 1]], 0]] = True
    return ring & ~mask


def _surface_lists(simplices: np.ndarray) -> tuple:
    """(edges, faces or None) of a surface (rows of 3) or a curve (rows of 2), as
    get_stiffness_matrix and get_mass_matrix take them."""
    edges = [tuple(int(v) for v in e) for e in _edges(simplices)]
    faces = [tuple(int(v) for v in f) for f in simplices] if simplices.shape[1] == 3 else None
    return edges, faces


def gradient_operator(X: np.ndarray, simplices: np.ndarray) -> sp.csr_matrix:
    """G with ||G f||^2 = f^T (-C) f for every function f on the vertices of a surface or curve
    (C its cotangent Laplacian, 1/length weights on a curve): on each face (rows of 3, X with 3
    columns) the three components of f's gradient times the square root of the face's area, on
    each edge (rows of 2) f's difference along it over the square root of its length. Exact, an
    obtuse triangle's negative cotangent weights included. ValueError for a face with no area or
    an edge with no length."""
    n, k = len(X), len(simplices)
    if simplices.shape[1] == 3:
        P = X[simplices]
        normal = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        twice_area = np.linalg.norm(normal, axis=1)
        if not np.all(twice_area > 0):
            raise ValueError(f"laplacian_smoothing: {int((twice_area <= 0).sum())} faces of the "
                             "surface have no area; the Laplacian needs every one")
        unit = normal / twice_area[:, None]
        root_area = np.sqrt(twice_area / 2)
        rows, cols, values = [], [], []
        for a in range(3):
            # the gradient of vertex a's hat function: the opposite edge turned in the face
            grad = np.cross(unit, P[:, (a + 2) % 3] - P[:, (a + 1) % 3]) / twice_area[:, None]
            for c in range(3):
                rows.append(3 * np.arange(k) + c)
                cols.append(simplices[:, a])
                values.append(root_area * grad[:, c])
        shape = (3 * k, n)
    else:
        length = np.linalg.norm(X[simplices[:, 1]] - X[simplices[:, 0]], axis=1)
        if not np.all(length > 0):
            raise ValueError(f"laplacian_smoothing: {int((length <= 0).sum())} edges of the "
                             "curve have no length; the Laplacian needs every one")
        weight = 1.0 / np.sqrt(length)
        rows = [np.arange(k), np.arange(k)]
        cols = [simplices[:, 0], simplices[:, 1]]
        values = [-weight, weight]
        shape = (k, n)
    return sp.coo_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(cols))),
                         shape=shape).tocsr()


def _positions_constraint(A_mesh: sp.spmatrix, X: np.ndarray, scale: float,
                          ids: np.ndarray) -> dict:
    """(1/2) ||A_mesh x||^2 on the positions x = X + u / scale as PolyFEM's soft constraint
    (1/2) ||A u - b||^2 on the displacements u (solver units): A = A_mesh / scale,
    b = -A_mesh X; as {dataset path: array}, local2global `ids`."""
    A = (sp.csr_matrix(A_mesh) / scale).tocoo()
    return {"local2global": ids,
            "A_triplets/rows": A.row.astype(np.int32),
            "A_triplets/cols": A.col.astype(np.int32),
            "A_triplets/values": A.data.astype(np.float64),
            "A_triplets/shape": np.array([A_mesh.shape[0], len(X)], dtype=np.int64),
            "b": np.asarray(-(A_mesh @ X), dtype=np.float64)}


def surface_terms(X: np.ndarray, simplices: np.ndarray, fitted: np.ndarray, rows: np.ndarray,
                  t: float, scale: float, node_ids=None, mode: str = "bilaplacian_c1") -> tuple:
    """The surface terms of the energy, 1 / (|S| t) [ 1/2 sum_{i in fitted} m_i |x_i - X_i|^2 +
    the smoothing term ], the smoothing term t^2 / 2 sum_{i in rows} |(C x)_i|^2 / m_i
    (bilaplacian_c1) or t / 2 x^T (-C) x (laplacian_c0, over every element; `rows` unused), as two
    PolyFEM soft constraints (1/2) ||A u - b||^2 on the displacements u (solver units,
    x = X + u / scale). Fitting: A = diag(sqrt(m_i / (|S| t))) / scale on the fitted vertices,
    b = 0. Bilaplacian: A = sqrt(t / |S|) M_rows^-1/2 S_rows / scale, S = -C. Laplacian:
    A = G / (sqrt|S| scale), G the gradient_operator. Both smoothing terms on the positions:
    b = -A X scale. X (n x dim) is the surface's rest positions (mesh units), simplices its faces
    (rows of 3: cotangent weights, barycentric areas) or edges (rows of 2: 1/length weights, half
    the incident edges' lengths), fitted and rows local vertex indices, |S| the trace of M (every
    vertex's mass), node_ids the vertices' mesh ids (local2global; default 0..n-1). Returns
    (fitting, smoothing, |S|), each term as {dataset path: array}. ValueError for a vertex with no
    mass, for an unknown mode, and from gradient_operator."""
    n = len(X)
    local = np.arange(n)
    edges, faces = _surface_lists(simplices)
    _, _, m = get_mass_matrix(X, edges, local, False, interface_faces=faces)
    m = np.asarray(m, dtype=np.float64)
    if not np.all(m > 0):
        raise ValueError(f"laplacian_smoothing: {int((m <= 0).sum())} vertices of the surface have "
                         "no area (degenerate faces); the mass matrix needs every one")
    area = float(m.sum())
    ids = (np.arange(n) if node_ids is None else np.asarray(node_ids)).astype(np.int32)
    fitted = np.asarray(fitted, dtype=np.int64)

    k = len(fitted)
    diagonal = np.arange(k, dtype=np.int32)
    fitting = {"local2global": ids[fitted],
               "A_triplets/rows": diagonal,
               "A_triplets/cols": diagonal,
               "A_triplets/values": np.sqrt(m[fitted] / (area * t)) / scale,
               "A_triplets/shape": np.array([k, k], dtype=np.int64),
               "b": np.zeros((k, X.shape[1]), dtype=np.float64)}

    if mode == "bilaplacian_c1":
        r, c, v = get_stiffness_matrix(X, edges, local, False, interface_faces=faces)
        S = sp.coo_matrix((v, (r, c)), shape=(n, n)).tocsr()      # -C
        rows = np.asarray(rows, dtype=np.int64)
        A_mesh = sp.diags(np.sqrt(t / area) / np.sqrt(m[rows])) @ S[rows]
    elif mode == "laplacian_c0":
        A_mesh = gradient_operator(X, simplices) / np.sqrt(area)
    else:
        raise ValueError(f"laplacian_smoothing: smoothing_mode {mode!r}: bilaplacian_c1 or "
                         "laplacian_c0")
    return fitting, _positions_constraint(A_mesh, X, scale, ids), area


def _sim_json(scale: float, dim: int, max_nl_iterations: int, materials: list, smoothing: str,
              hard: bool) -> dict:
    """The smoothing's PolyFEM JSON: the mesh (scaled to solver units), the AMIPS materials, the
    fitting and the smoothing mode's soft constraints (weight 1), the pins (hard), the mesh
    boundary fixed, one quasistatic step, no contact, no output files."""
    constraints = {"soft": [{"data": _FITTING, "weight": 1.0},
                            {"data": smoothing, "weight": 1.0}]}
    if hard:
        constraints["hard"] = [_PIN]
    return {
        "geometry": [geometry_block(_MESH, scale)],
        "materials": materials,
        "space": {"advanced": {"bc_method": "sample"}},
        "solver": {
            "max_threads": 0,
            "linear": {"solver": ["Eigen::PardisoLDLT", "Eigen::CholmodDecomposition",
                                  "Eigen::AccelerateLDLT"]},
            "nonlinear": {"grad_norm_tol": 1e-10, "rel_grad_norm_tol": 1e-8,
                          "max_iterations": max_nl_iterations, "allow_out_of_iterations": True,
                          "Newton": {"residual_tolerance": 1e-3}},
            "advanced": {"lump_mass_matrix": True},
        },
        "time": {"quasistatic": True, "dt": 1, "time_steps": 1},
        "boundary_conditions": {"rhs": [0.0] * 3, "dirichlet_boundary": [
            {"id": "all", "value": [0.0] * dim, "dimension": [True] * dim}]},
        "output": {"advanced": {"save_time_sequence": False}},
        "constraints": constraints,
    }


def problem(p: dict, mesh: dict) -> dict:
    """What PolyFEM is handed for the validated options `p` on the mesh dictionary `mesh`:
    {"sim_json", "resources", "attributes" (the mesh and the constraints under the names sim_json
    gives them), "scale", "fitted" (the fitted vertices F, mesh ids), "rows" (the bilaplacian's
    rows R, mesh ids; None in laplacian_c0, whose rows are the elements), "surface"
    (select_surface()'s result), "info" (sizes: "selected", "free", "frozen", "freed",
    "ignored_edges", "ignored_vertices" as select_surface counts them; "ring" = the free vertices
    the held ones' one-ring pins (0 in laplacian_c0), "fitted" = |F|, "pinned" = all the pins;
    "surface_measure" = |S|, mesh units; "smoothing_mode")}. ValueError when nothing is left to
    move."""
    scale = p["scale"]
    mode = p["smoothing_mode"]
    codimension = 2 if p["smooth_dimension"] == "codimension_2" else 1
    surface = select_surface(mesh, p["selection"], codimension, p["free_selection"])
    tagged = TaggedMesh.from_mesh(mesh)
    dim = tagged.mesh_dim
    nodes = surface["vertices"]
    local = np.full(len(tagged.coords), -1, dtype=np.int64)
    local[nodes] = np.arange(len(nodes))
    simplices = local[surface["simplices"]]
    free = np.isin(nodes, surface["free"])
    # bilaplacian_c1: the held (or freed) vertices' one-ring is pinned too (C1)
    ring = (one_ring(simplices, ~free) if mode == "bilaplacian_c1"
            else np.zeros(len(nodes), dtype=bool))
    fitted = free & ~ring
    if not fitted.any():
        raise ValueError(
            f"laplacian_smoothing: nothing to smooth: the {int(free.sum())} free vertices of the "
            "surface all lie within one ring of a held vertex (bilaplacian_c1 pins that ring; "
            "smoothing_mode laplacian_c0 pins the held vertices only)")
    fitting, smoothing, area = surface_terms(
        tagged.coords[nodes], simplices, np.flatnonzero(fitted), np.flatnonzero(free), p["t"],
        scale, node_ids=nodes, mode=mode)

    # Every tagged cell; AMIPS against the regular cell counts each cell once (PolyFEM normalizes
    # its quadrature weights per cell), so the volume weighting V_T / V goes into the cell's
    # material: one AMIPS material per distinct weight, each cell's body id its weight's material.
    # (Not one per-element resource: PolyFEM initializes the material once per element and would
    # copy such a resource whole into every element.) Against the rest cell PolyFEM integrates over
    # the rest volume (solver units) itself: one material.
    keys = [k for k, tags in tagged.prim_tags.items() if tags]
    cells = np.array([tagged.prim_nodes[k] for k in keys], dtype=np.int64).reshape(-1, dim + 1)
    P = tagged.coords[cells]
    cell_volume = np.abs(np.linalg.det(P[:, 1:] - P[:, :1])) / (6.0 if dim == 3 else 2.0)
    volume = float(cell_volume.sum())
    if p["use_rest_pose"]:
        weights = np.array([p["amips_weight"] / (volume * scale ** dim)])
        body = np.zeros(len(cells), dtype=np.int64)
    else:
        weights, body = np.unique(p["amips_weight"] * cell_volume / volume, return_inverse=True)
    materials = [{"id": i + 1, "type": "AMIPS", "use_rest_pose": bool(p["use_rest_pose"]),
                  "weight": float(w)} for i, w in enumerate(weights)]
    group = {"vertices": tagged.coords, "cells": cells,
             "body_ids": np.asarray(body).reshape(-1).astype(np.int64) + 1}

    constraints = {_FITTING: fitting, _SMOOTHING[mode]: smoothing}
    pins = np.union1d(surface["frozen"], nodes[ring])
    if len(pins):
        constraints[_PIN], _ = pin_constraint(pins, dim)
    sim_json = _sim_json(scale, dim, p["max_nl_iterations"], materials, _SMOOTHING[mode],
                         bool(len(pins)))
    resources, attributes = mesh_group_resources(_MESH, group)
    resources.update({f"{name}/{field}": values
                      for name, data in constraints.items() for field, values in data.items()})
    info = {"selected": int(len(surface["simplices"])), "free": int(free.sum()),
            "frozen": int(len(surface["frozen"])), "freed": int(len(surface["freed"])),
            "ignored_edges": surface["ignored_edges"],
            "ignored_vertices": surface["ignored_vertices"],
            "ring": int(ring.sum()), "fitted": int(fitted.sum()), "pinned": int(len(pins)),
            "surface_measure": area, "smoothing_mode": mode}
    return {"sim_json": sim_json, "resources": resources, "attributes": attributes,
            "scale": scale, "fitted": nodes[fitted],
            "rows": nodes[free] if mode == "bilaplacian_c1" else None, "surface": surface,
            "info": info}


def smooth(options: dict, meshes: dict) -> tuple:
    """Smooth the tagged mesh dictionary meshes[options["input"]] in this process (a
    wildmeshing built with WMTK_WITH_POLYFEM). Options: spec.json. Returns ({"mesh": the input
    mesh, its vertices moved}, report: "max_displacement" (mesh units), "stop_reason" and
    "iterations" of PolyFEM's solve (from its log), "t", and problem()'s info), as a component's
    memory interface; writes no files."""
    from ... import _core
    if not hasattr(_core, "polyfem_simulate"):
        raise RuntimeError("laplacian_smoothing.smooth: this wildmeshing is built without "
                           "PolyFEM (WMTK_WITH_POLYFEM)")
    p = _validated(options)
    if p["input"] not in meshes:
        raise KeyError(f"laplacian_smoothing.smooth: no mesh '{p['input']}' in meshes")
    mesh = meshes[p["input"]]
    pr = problem(p, mesh)
    info = pr["info"]
    # The setting a reader of the log needs (the window's progress, gui._polyfem).
    print(f"[laplacian_smoothing] max_nl_iterations {p['max_nl_iterations']}")
    print(f"  {info['smoothing_mode']}, t {p['t']:g}, surface measure "
          f"{info['surface_measure']:.6g} (mesh units), {info['fitted']} fitted vertices, "
          f"{info['ring']} more pinned as one-ring, {info['pinned']} pinned in all; AMIPS against "
          f"the {'rest' if p['use_rest_pose'] else 'regular'} cell, amips_weight "
          f"{p['amips_weight']:g}")
    result = _core.polyfem_simulate(pr["sim_json"], pr["resources"], pr["attributes"])
    reason, iterations = polyfem_stop(result.get("log", []))
    if p["throw_on_nonconvergence"] and "Iteration limit" in reason:
        raise RuntimeError(
            f"laplacian_smoothing: polyfem stopped at max_nl_iterations ({iterations}) without "
            f"converging ({reason}); raise max_nl_iterations, or unset throw_on_nonconvergence")
    u = np.asarray(result["displacement"]) / pr["scale"]          # solver units -> mesh units
    V = np.array(mesh["V"], dtype=np.float64)
    V[:, :u.shape[1]] += u
    return {"mesh": dict(mesh, V=V)}, {"max_displacement": float(np.abs(u).max()),
                                       "stop_reason": reason, "iterations": iterations,
                                       "t": p["t"], **info}
