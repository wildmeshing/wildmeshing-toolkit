"""The surface laplacian_smoothing smooths, and the vertices it holds fixed.

On a tagged mesh dictionary (wildmeshing.read_mesh, a pipeline stage's mesh) of dimension d: a
simplex of dimension below d is on a region boundary when the cells around it carry different
tag sets, and tracked when it is a tagged face, edge or point of the mesh's lower blocks or lies
on one (rows labelled EnvelopeSurface are the stored envelope, not tracked). Its labels are the
tags of the cells around it and the tags of the tracked simplices it lies on.

The surface S: the facets (faces in 3D, edges in 2D) between two cells that are on a region
boundary or tracked, whose labels satisfy the selection, a tag expression; an empty selection
takes every such facet (every interface). A facet on the mesh boundary is never in S: the mesh
boundary is held fixed anyway. With a non-empty selection, every edge and vertex on a region
boundary or tracked whose labels satisfy it must be on S: one that is not (two regions touching
along an edge or at a vertex only) makes the selection no pure surface, refused.

Free: the vertices of S where S is a disk (a cycle of S triangles around the vertex in 3D, two S
edges in 2D), off the mesh boundary, and every vertex on no region boundary and nothing tracked.
Held fixed: every other vertex -- on another region boundary or tracked simplex, on S's boundary
or where S is not a disk; the mesh boundary's vertices are reported apart (outer), as the
mesh's own Dirichlet boundary holds them.
"""
from itertools import combinations

import numpy as np

from .mesh_core import _expr_atoms, parse_expression

ENVELOPE = "EnvelopeSurface"


def _rows(block):
    """Each row's tag names, EnvelopeSurface left out."""
    tags = block.get("attributes", {}).get("tags")
    n = len(block["connectivity"])
    if not tags:
        return [frozenset()] * n
    labels = list(tags["labels"])
    member = np.asarray(tags["values"]) != 0
    return [frozenset(labels[j] for j in np.flatnonzero(row) if labels[j] != ENVELOPE)
            for row in member]


def _simplices(cells, k):
    """The k-simplices of the cells (sorted rows, unique), and for each (cell, k-simplex) pair
    the simplex's index and the cell's: (simplices, simplex index, cell index)."""
    local = list(combinations(range(cells.shape[1]), k + 1))
    every = np.sort(cells[:, local], axis=2).reshape(-1, k + 1)
    simplices, index = np.unique(every, axis=0, return_inverse=True)
    return simplices, index.reshape(-1), np.repeat(np.arange(len(cells)), len(local))


def select_surface(mesh, selection=""):
    """The surface S of `selection` (a tag expression; empty: every interface) on the mesh
    dictionary `mesh`, and the vertices held fixed (see the module docstring). Returns {"dim", "faces": S's
    facets (rows of vertex ids), "vertices": S's vertices, "free": its free vertices, "frozen":
    the vertices held fixed off the mesh boundary, "outer": the mesh boundary's vertices}, each a
    sorted int64 array but faces. ValueError when S is empty or no pure surface."""
    cells_by_kind = mesh["cells"]
    top = "tetrahedron" if "tetrahedron" in cells_by_kind else "triangle"
    d = 3 if top == "tetrahedron" else 2
    block = cells_by_kind[top]
    C = np.asarray(block["connectivity"], dtype=np.int64)
    n = len(mesh["V"])
    cell_sets = _rows(block)
    set_ids = {}
    cell_set = np.array([set_ids.setdefault(s, len(set_ids)) for s in cell_sets], dtype=np.int64)
    sets = list(set_ids)  # by id

    # the tracked simplices of the lower blocks, by sorted vertex tuple: their tags
    lower = {1: "point", 2: "edge", 3: "triangle"}
    tracked = {}
    for k in range(d):
        kind = lower[k + 1]
        if kind not in cells_by_kind:
            continue
        rows = np.sort(np.asarray(cells_by_kind[kind]["connectivity"], dtype=np.int64).reshape(
            len(cells_by_kind[kind]["connectivity"]), -1), axis=1)
        for row, tags in zip(rows, _rows(cells_by_kind[kind])):
            if tags:
                key = tuple(int(v) for v in row)
                tracked[key] = tracked.get(key, frozenset()) | tags

    # the tags of the tracked simplices each vertex, and each edge, lies on
    v_own, e_own = {}, {}
    for key, tags in tracked.items():
        for v in key:
            v_own[v] = v_own.get(v, frozenset()) | tags
        for e in combinations(key, 2):
            e_own[e] = e_own.get(e, frozenset()) | tags

    # per simplex dimension below d: the simplices, the distinct cell tag sets around each, and
    # their tracked tags
    def boundary_simplices(k):
        S, index, owner = _simplices(C, k)
        pairs = np.unique(np.stack([index, cell_set[owner]], axis=1), axis=0)
        distinct = np.bincount(pairs[:, 0], minlength=len(S))
        around = {}
        for s, cs in pairs:
            around.setdefault(int(s), []).append(int(cs))
        incident = np.bincount(index, minlength=len(S))
        return S, distinct, around, incident

    facets, f_distinct, f_around, f_incident = boundary_simplices(d - 1)
    by_tuple = {tuple(int(v) for v in f): i for i, f in enumerate(facets)} if tracked else {}
    f_tracked = {}
    for key, tags in tracked.items():
        if len(key) == d:  # a tracked facet itself
            i = by_tuple.get(key)
            if i is not None:
                f_tracked[i] = tags
    outer_facets = facets[f_incident == 1]
    outer = np.unique(outer_facets) if len(outer_facets) else np.zeros(0, dtype=np.int64)

    pred = None
    selection = selection.strip()
    every = not selection
    if not every:
        atoms = _expr_atoms(selection)
        if "_" in atoms:
            raise ValueError(f"selection {selection!r}: '_' has no meaning here, write 'ambient'")
        pred, names = parse_expression(selection)
        known = set().union(*sets, *tracked.values())
        unknown = names - known
        if unknown:
            raise ValueError(f"selection {selection!r} names unknown tag(s) {sorted(unknown)}; "
                             f"the mesh has {sorted(known)}")
    cache = {}

    def holds(labels):
        if pred is None:
            return True
        if labels not in cache:
            cache[labels] = bool(pred(labels))
        return cache[labels]

    def labels_of(around_ids, extra):
        out = extra
        for cs in around_ids:
            out = out | sets[cs]
        return out

    chosen = []
    for i in range(len(facets)):
        if f_incident[i] != 2:
            continue
        own_tags = f_tracked.get(i, frozenset())
        if f_distinct[i] < 2 and not own_tags:
            continue
        if holds(labels_of(f_around.get(i, []), own_tags)):
            chosen.append(i)
    faces = facets[chosen]
    what = "the empty selection (every interface)" if every else f"selection {selection!r}"
    on_surface = np.unique(faces) if len(faces) else np.zeros(0, dtype=np.int64)

    # every vertex on a region boundary or tracked: with a selection, those it holds on must be
    # on S (and in 3D the edges likewise)
    verts, v_distinct, v_around, _ = boundary_simplices(0)
    v_tracked = np.zeros(n, dtype=bool)
    v_tracked[list(v_own)] = True
    on_boundary = np.zeros(n, dtype=bool)
    on_boundary[verts[:, 0][v_distinct >= 2]] = True
    on_boundary |= v_tracked
    if not every:
        in_s = np.zeros(n, dtype=bool)
        in_s[on_surface] = True
        floating_vertices = []
        for i, v in enumerate(verts[:, 0]):
            if (on_boundary[v] and not in_s[v]
                    and holds(labels_of(v_around.get(i, []), v_own.get(int(v), frozenset())))):
                floating_vertices.append(int(v))
        floating_edges = []
        if d == 3:
            edges, e_distinct, e_around, _ = boundary_simplices(1)
            s_edges = {tuple(e) for f in faces.tolist() for e in combinations(sorted(f), 2)}
            for i, e in enumerate(edges.tolist()):
                key = tuple(e)
                if key in s_edges:
                    continue
                extra = e_own.get(key, frozenset())
                if (e_distinct[i] >= 2 or extra) and holds(labels_of(e_around.get(i, []), extra)):
                    floating_edges.append(key)
        if floating_vertices or floating_edges:
            V = np.asarray(mesh["V"], dtype=float)
            at = V[floating_edges[0][0] if floating_edges else floating_vertices[0]]
            raise ValueError(
                f"laplacian_smoothing: {what} is no pure surface: "
                + (f"{len(floating_edges)} edges and " if d == 3 else "")
                + f"{len(floating_vertices)} vertices it holds on are not on its "
                f"{'faces' if d == 3 else 'edges'} (two regions touch there along an edge or at a "
                f"vertex only), e.g. at ({', '.join(f'{c:.6g}' for c in at)}). Seal the interface "
                "first (tight_seal_topo or tight_seal_geom)")
    if not len(faces):
        raise ValueError(f"laplacian_smoothing: {what} holds on no {'face' if d == 3 else 'edge'} "
                         "between two cells on a region boundary or tracked surface")

    # free vertices of S: where S is a disk, off the mesh boundary
    disk = np.zeros(n, dtype=bool)
    if d == 2:
        degree = np.bincount(faces.reshape(-1), minlength=n)
        disk[degree == 2] = True
    else:
        link = {}
        for a, b, c in faces.tolist():
            link.setdefault(a, []).append((b, c))
            link.setdefault(b, []).append((c, a))
            link.setdefault(c, []).append((a, b))
        for v, ring in link.items():
            neighbours = {}
            for p, q in ring:
                neighbours.setdefault(p, []).append(q)
                neighbours.setdefault(q, []).append(p)
            if any(len(x) != 2 for x in neighbours.values()) or len(ring) != len(neighbours):
                continue
            start = next(iter(neighbours))
            seen, stack = {start}, [start]
            while stack:
                for w in neighbours[stack.pop()]:
                    if w not in seen:
                        seen.add(w)
                        stack.append(w)
            disk[v] = len(seen) == len(neighbours)
    is_outer = np.zeros(n, dtype=bool)
    is_outer[outer] = True
    free = on_surface[disk[on_surface] & ~is_outer[on_surface]]
    held = on_boundary.copy()
    held[free] = False
    held[is_outer] = False
    return {"dim": d, "faces": faces, "vertices": on_surface, "free": free,
            "frozen": np.flatnonzero(held).astype(np.int64), "outer": outer.astype(np.int64)}
