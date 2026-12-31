"""laplacian_smoothing -- smooth a selection's surfaces (3D; curves in 2D) or, with
smooth_dimension codimension_2, its curves in 3D, with one PolyFEM solve on the mesh of AMIPS and
a low-pass filter of the surface S's positions x (mesh units), smoothing_mode saying which:

  bilaplacian_c1 (the default)
    E(x) = sum_T w_T AMIPS_T(x)
           + 1 / (|S| t) [ 1/2 sum_{i in F} m_i |x_i - X_i|^2
                           + t^2 / 2 sum_{i in R} |(C x)_i + N_i|^2 / m_i ]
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
tracked simplex, the boundary of what is smoothed and its non-manifold vertices. The mesh boundary
is fixed (Dirichlet). F, the fitted vertices: the free ones.

At the boundary, laplacian_c0 fixes the position alone (C0), all the second-order Laplacian needs.
The fourth-order bilaplacian needs the tangent too: bilaplacian_c1 asks for it weakly, in its
rows. N_i is the boundary term of the Laplacian integrated against vertex i's hat function,
the integral over S's boundary of that function times g (boundary_flux): g the direction in which
the rest surface leaves S there, the unit vector in the boundary edge's own face, normal to the
edge, pointing out (on a curve, its end edge's direction). (C x)_i + N_i is 0 on a flat surface
that meets its boundary along g, so N, which does not depend on x, only shifts the constraint's
right-hand side; it is 0 off the boundary. R, the rows: every vertex of S, the held ones included
(theirs are the only rows N enters), but those free_selection frees. The tangent is a term of the
energy, traded against the fitting and AMIPS, not a constraint.

Where S is not manifold, or touches itself at a vertex, each of its sheets has its own row there,
on its own faces and mass (cut_sheets): one row for all would only hold the sum of their tangents.

A vertex free_selection frees is not pinned and has no fitting term, nor a bilaplacian row.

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
from scipy.sparse.csgraph import connected_components

from .. import spec as _spec
from ..constraints import get_mass_matrix, get_stiffness_matrix, pin_constraint
from ..mesh_core import TaggedMesh
from ..polyfem_utils import geometry_block, mesh_group_resources, polyfem_stop
from ..surface_selection import select_surface


# The names the smoothing JSON gives the mesh and the constraints (the fitting soft constraint,
# the smoothing mode's soft constraint, the hard pin of the held vertices).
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


def _sides(simplices: np.ndarray) -> tuple:
    """The sides of a surface's faces (its edges) or of a curve's edges (its vertices), side j
    opposite corner j: (corners, count), the corners of each side (a row per side) and how many
    simplices share it (simplices x sides)."""
    corners = np.array([[1, 2], [2, 0], [0, 1]] if simplices.shape[1] == 3 else [[1], [0]])
    sides = np.sort(simplices[:, corners], axis=2).reshape(-1, corners.shape[1])
    _, index, count = np.unique(sides, axis=0, return_inverse=True, return_counts=True)
    return corners, count[index.reshape(-1)].reshape(len(simplices), -1)


def cut_sheets(simplices: np.ndarray) -> tuple:
    """A surface (rows of 3) or curve (rows of 2) cut into its sheets: a vertex is copied once per
    fan of simplices around it, two simplices in one fan when a side only they share joins them.
    Returns (cut, vertex): the same simplices on the copies, and each copy's vertex. A vertex
    with one fan, as every free one, has one copy."""
    corners, count = _sides(simplices)
    k, size = simplices.shape
    # each side shared by exactly two simplices, with its two (simplex, side)
    simplex, side = np.nonzero(count == 2)
    keys = np.sort(simplices[simplex[:, None], corners[side]], axis=1)
    order = np.lexsort(keys.T)
    first, second = order[::2], order[1::2]
    # join their corners at each vertex of the side
    joined = []
    for which in (first, second):
        c = corners[side[which]]
        v = simplices[simplex[which][:, None], c]
        c = np.take_along_axis(c, np.argsort(v, axis=1), axis=1)
        joined.append((size * simplex[which][:, None] + c).reshape(-1))
    graph = sp.coo_matrix((np.ones(len(joined[0])), tuple(joined)), shape=(size * k, size * k))
    _, copy = connected_components(graph, directed=False)
    _, start = np.unique(copy, return_index=True)
    return copy.reshape(k, size).astype(np.int64), simplices.reshape(-1)[start]


def boundary_flux(X: np.ndarray, simplices: np.ndarray, copies: np.ndarray,
                  n: int) -> np.ndarray:
    """N (n x dim) at the n copies of cut_sheets (`copies`, its simplices on them): the integral
    over the sheets' boundary of each copy's hat function times the unit direction that leaves
    the surface X there, in the boundary edge's face and normal to the edge -- half of length
    times direction from each boundary edge; on a curve, the direction of its end edge. 0 off the
    boundary: the sides not shared by exactly two simplices. ValueError for a boundary face with
    no area or an edge with no length."""
    corners, count = _sides(simplices)
    N = np.zeros((n, X.shape[1]))
    simplex, side = np.nonzero(count != 2)
    c = corners[side]
    P = X[simplices[simplex[:, None], c]]
    out = P[:, 0] - X[simplices[simplex, side]]
    share = np.ones(len(simplex))
    if simplices.shape[1] == 3:
        along = P[:, 1] - P[:, 0]
        length2 = (along ** 2).sum(axis=1)
        if not np.all(length2 > 0):
            raise ValueError(f"laplacian_smoothing: {int((length2 <= 0).sum())} edges of the "
                             "surface's boundary have no length; its tangent there needs every one")
        out = out - ((out * along).sum(axis=1) / length2)[:, None] * along
        share = np.sqrt(length2) / 2
    norm = np.linalg.norm(out, axis=1)
    if not np.all(norm > 0):
        what = "faces" if simplices.shape[1] == 3 else "edges"
        raise ValueError(f"laplacian_smoothing: {int((norm <= 0).sum())} {what} at the boundary "
                         "are degenerate; the surface's tangent there needs every one")
    flux = (share / norm)[:, None] * out
    for j in range(c.shape[1]):
        np.add.at(N, copies[simplex, c[:, j]], flux)
    return N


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
                          ids: np.ndarray, target=0.0) -> dict:
    """(1/2) ||A_mesh x - target||^2 on the positions x = X + u / scale as PolyFEM's soft
    constraint (1/2) ||A u - b||^2 on the displacements u (solver units): A = A_mesh / scale,
    b = target - A_mesh X; as {dataset path: array}, local2global `ids`."""
    A = (sp.csr_matrix(A_mesh) / scale).tocoo()
    return {"local2global": ids,
            "A_triplets/rows": A.row.astype(np.int32),
            "A_triplets/cols": A.col.astype(np.int32),
            "A_triplets/values": A.data.astype(np.float64),
            "A_triplets/shape": np.array([A_mesh.shape[0], len(X)], dtype=np.int64),
            "b": np.asarray(target - A_mesh @ X, dtype=np.float64)}


def surface_terms(X: np.ndarray, simplices: np.ndarray, fitted: np.ndarray, rows: np.ndarray,
                  t: float, scale: float, node_ids=None, mode: str = "bilaplacian_c1") -> tuple:
    """The surface terms of the energy, 1 / (|S| t) [ 1/2 sum_{i in fitted} m_i |x_i - X_i|^2 +
    the smoothing term ], the smoothing term t^2 / 2 sum_{i in rows} |(C x)_i + N_i|^2 / m_i
    (bilaplacian_c1) or t / 2 x^T (-C) x (laplacian_c0, over every element; `rows` unused), as two
    PolyFEM soft constraints (1/2) ||A u - b||^2 on the displacements u (solver units,
    x = X + u / scale). Fitting: A = diag(sqrt(m_i / (|S| t))) / scale on the fitted vertices,
    b = 0. Bilaplacian: A = K S / scale, b = K (N - S X), K = sqrt(t / |S|) M^-1/2, S = -C and N
    boundary_flux at X, one row per vertex of `rows` and sheet there (cut_sheets), in the order
    of the vertices. Laplacian: A = G / (sqrt|S| scale), G the gradient_operator, b = -A X scale.
    X (n x dim) is the surface's rest positions (mesh units), simplices its faces (rows of 3:
    cotangent weights, barycentric areas) or edges (rows of 2: 1/length weights, half the incident
    edges' lengths), fitted and rows local vertex indices, |S| the trace of M (every vertex's
    mass), node_ids the vertices' mesh ids (local2global; default 0..n-1). Returns
    (fitting, smoothing, |S|), each term as {dataset path: array}. ValueError for a vertex with no
    mass, for an unknown mode, and from gradient_operator and boundary_flux."""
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
        simplices = np.asarray(simplices, dtype=np.int64)
        cut, vertex = cut_sheets(simplices)
        k = len(vertex)
        edges, faces = _surface_lists(cut)
        r, c, v = get_stiffness_matrix(X[vertex], edges, np.arange(k), False,
                                       interface_faces=faces)
        S = sp.coo_matrix((v, (r, vertex[c])), shape=(k, n)).tocsr()      # -C, a row per copy
        _, _, mass = get_mass_matrix(X[vertex], edges, np.arange(k), False, interface_faces=faces)
        N = boundary_flux(X, simplices, cut, k)
        kept = np.flatnonzero(np.isin(vertex, rows))
        kept = kept[np.argsort(vertex[kept], kind="stable")]
        K = np.sqrt(t / area) / np.sqrt(np.asarray(mass, dtype=np.float64)[kept])
        A_mesh, target = sp.diags(K) @ S[kept], K[:, None] * N[kept]
    elif mode == "laplacian_c0":
        A_mesh, target = gradient_operator(X, simplices) / np.sqrt(area), 0.0
    else:
        raise ValueError(f"laplacian_smoothing: smoothing_mode {mode!r}: bilaplacian_c1 or "
                         "laplacian_c0")
    return fitting, _positions_constraint(A_mesh, X, scale, ids, target), area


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
    gives them), "scale", "fitted" (the fitted vertices F, mesh ids), "rows" (the vertices R with
    a bilaplacian row, mesh ids; None in laplacian_c0, whose rows are the elements), "surface"
    (select_surface()'s result), "info" (sizes: "selected", "free", "frozen", "freed",
    "ignored_edges", "ignored_vertices" as select_surface counts them; "fitted" = |F|, "pinned" =
    the pins; "surface_measure" = |S|, mesh units; "smoothing_mode")}."""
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
    # bilaplacian_c1: a row at every vertex but the freed ones, the held ones' with the tangent
    rows = ~np.isin(nodes, surface["freed"])
    fitting, smoothing, area = surface_terms(
        tagged.coords[nodes], simplices, np.flatnonzero(free), np.flatnonzero(rows), p["t"],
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
    pins = surface["frozen"]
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
            "fitted": int(free.sum()), "pinned": int(len(pins)),
            "surface_measure": area, "smoothing_mode": mode}
    return {"sim_json": sim_json, "resources": resources, "attributes": attributes,
            "scale": scale, "fitted": nodes[free],
            "rows": nodes[rows] if mode == "bilaplacian_c1" else None, "surface": surface,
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
          f"{info['pinned']} pinned; AMIPS against the "
          f"{'rest' if p['use_rest_pose'] else 'regular'} cell, amips_weight "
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
