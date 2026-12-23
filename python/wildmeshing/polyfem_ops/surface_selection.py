"""The part of a selection laplacian_smoothing smooths, and the vertices it holds fixed.

On a tagged mesh dictionary (wildmeshing.read_mesh, a pipeline stage's mesh) of dimension d: a
simplex of dimension below d is on a region boundary when the cells around it carry different
tag sets, and tracked when it is a tagged face, edge or point of the mesh's lower blocks or lies
on one (rows labelled EnvelopeSurface are the stored envelope, not tracked). Its labels are the
tags of the cells around it and the tags of the tracked simplices it lies on.

The selection, a tag expression, holds on the simplices on a region boundary or tracked whose
labels satisfy it; an empty one holds on all of them. A facet (face in 3D, edge in 2D) on the
mesh boundary is never selected: the mesh boundary is held fixed anyway. Of what it holds on:
  - its surface S: the facets between two cells;
  - its curves D (3D): the edges on no facet of S;
  - its points: the vertices on neither S nor D.
codimension 1 smooths S: a vertex of S where S is a disk (a cycle of S triangles around it in 3D,
two S edges in 2D), off the mesh boundary, is free. D and the points are ignored, with a
warning (regions touching along an edge or at a vertex only, tracked curves and points).
codimension 2 (3D only) smooths the curve network C: D and the boundary of S (the edges of S
with exactly one S face). A vertex where C is a line (exactly two C edges), off the mesh
boundary, is free. The points are ignored, with a warning.
Free besides: every vertex on no region boundary and nothing tracked. Held fixed: every other
vertex on a region boundary or tracked simplex; the mesh boundary's vertices are reported apart
(outer), as the mesh's own Dirichlet boundary holds them. ValueError if no vertex is free.

free_selection, a second tag expression (empty: none), frees the held vertices whose labels
satisfy it, the mesh boundary's excepted; it frees nothing else, and one that frees no vertex is
refused (ValueError).
"""
import warnings
from collections import Counter
from itertools import combinations
from types import SimpleNamespace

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


def _index(mesh):
    """What select_surface and select_faces read off the mesh dictionary `mesh` of dimension d:
    the cells, their distinct tag sets, the tracked simplices of the lower blocks and the tags
    of those each vertex and each edge lies on, the facets with the tag sets around each, and
    the mesh boundary's vertices. A SimpleNamespace."""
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

    known = set().union(*sets, *tracked.values())
    return SimpleNamespace(d=d, C=C, n=n, sets=sets, v_own=v_own, e_own=e_own,
                           boundary_simplices=boundary_simplices, facets=facets,
                           f_distinct=f_distinct, f_around=f_around, f_incident=f_incident,
                           f_tracked=f_tracked, outer=outer, known=known)


def _compiled(expression, name, known):
    """The test of a tag expression on a set of labels, cached; ValueError if it names a tag the
    mesh does not have (`known`), or '_'."""
    if "_" in _expr_atoms(expression):
        raise ValueError(f"{name} {expression!r}: '_' has no meaning here, write 'ambient'")
    pred, names = parse_expression(expression)
    unknown = names - known
    if unknown:
        raise ValueError(f"{name} {expression!r} names unknown tag(s) {sorted(unknown)}; "
                         f"the mesh has {sorted(known)}")
    cache = {}

    def test(labels):
        if labels not in cache:
            cache[labels] = bool(pred(labels))
        return cache[labels]
    return test


def _labels_of(sets, around_ids, extra):
    """A simplex's labels: the tag sets of the cells around it (by id) and its tracked tags."""
    out = extra
    for cs in around_ids:
        out = out | sets[cs]
    return out


def _held_facets(ix, holds):
    """The facets of _index `ix` the test `holds` takes, by index: those between two cells, on a
    region boundary (the cells around carry different tag sets) or tracked, whose labels pass."""
    chosen = []
    for i in range(len(ix.facets)):
        if ix.f_incident[i] != 2:
            continue
        own_tags = ix.f_tracked.get(i, frozenset())
        if ix.f_distinct[i] < 2 and not own_tags:
            continue
        if holds(_labels_of(ix.sets, ix.f_around.get(i, []), own_tags)):
            chosen.append(i)
    return chosen


def select_faces(mesh, selection, name="selection"):
    """The faces (edges in 2D) the tag expression `selection` holds on in the mesh dictionary
    `mesh`, as select_surface takes its surface S: those between two cells, on a region boundary
    or tracked, whose labels satisfy it (empty: every one). Returns (faces, cells): faces, rows of
    sorted vertex ids, in select_surface's order; cells, the two cells around each face (rows of
    the top block), in no particular order. ValueError, naming the expression `name`, for a tag
    the mesh does not have or '_'."""
    ix = _index(mesh)
    selection = selection.strip()
    holds = (lambda labels: True) if not selection else _compiled(selection, name, ix.known)
    chosen = np.asarray(_held_facets(ix, holds), dtype=np.int64)
    # the same facets as _index's (_simplices on the same cells), each pair (cell, facet) once
    _, index, owner = _simplices(ix.C, ix.d - 1)
    order = np.argsort(index, kind="stable")
    start = np.cumsum(ix.f_incident) - ix.f_incident
    cells = np.stack([owner[order[start[chosen]]], owner[order[start[chosen] + 1]]], axis=1)
    return ix.facets[chosen], cells


def select_surface(mesh, selection="", codimension=1, free_selection=""):
    """The part of `selection` (a tag expression; empty: every interface) that codimension 1 or 2
    smooths on the mesh dictionary `mesh`, and the vertices held fixed (see the module
    docstring), but for those `free_selection` (a tag expression; empty: none) frees: each held
    vertex whose labels satisfy it, the mesh boundary's excepted. Returns {"dim",
    "codimension", "simplices": the smoothed simplices (rows of vertex ids: S's facets, or C's
    edges), "vertices": their vertices, "free": the free ones, "frozen": the vertices held fixed
    off the mesh boundary, "freed": the ones free_selection freed from it, "outer": the mesh
    boundary's vertices, "ignored_edges", "ignored_vertices": the counts of what was ignored},
    each array a sorted int64 array but simplices. ValueError when no vertex is free, for
    codimension 2 on a 2D mesh, for an expression naming an unknown tag, or for a
    free_selection that frees no vertex."""
    if codimension not in (1, 2):
        raise ValueError(f"laplacian_smoothing: codimension {codimension!r}: 1 or 2")
    d = 3 if "tetrahedron" in mesh["cells"] else 2
    if codimension == 2 and d == 2:
        raise ValueError("laplacian_smoothing: smooth_dimension codimension_2 smooths curves of a "
                         "3D mesh; in a 2D mesh its simplices would be points")
    ix = _index(mesh)
    n, sets, v_own, e_own = ix.n, ix.sets, ix.v_own, ix.e_own
    boundary_simplices, facets, outer = ix.boundary_simplices, ix.facets, ix.outer

    selection = selection.strip()
    every = not selection
    holds = (lambda labels: True) if every else _compiled(selection, "selection", ix.known)
    free_selection = free_selection.strip()
    frees = _compiled(free_selection, "free_selection", ix.known) if free_selection else None

    def labels_of(around_ids, extra):
        return _labels_of(sets, around_ids, extra)

    faces = facets[_held_facets(ix, holds)]
    what = "the empty selection (every interface)" if every else f"selection {selection!r}"
    facet_name = "face" if d == 3 else "edge"

    # the vertices on a region boundary or tracked
    verts, v_distinct, v_around, _ = boundary_simplices(0)
    v_tracked = np.zeros(n, dtype=bool)
    v_tracked[list(v_own)] = True
    on_boundary = np.zeros(n, dtype=bool)
    on_boundary[verts[:, 0][v_distinct >= 2]] = True
    on_boundary |= v_tracked

    # 3D: the edges of S, by the number of S faces on each, and the curves D: the edges on a
    # region boundary or tracked the selection holds on, on no S face
    s_edges = Counter()
    dangling = []
    if d == 3:
        for f in faces.tolist():
            for e in combinations(sorted(f), 2):
                s_edges[e] += 1
        edges, e_distinct, e_around, _ = boundary_simplices(1)
        for i, e in enumerate(edges.tolist()):
            key = tuple(e)
            if key in s_edges:
                continue
            extra = e_own.get(key, frozenset())
            if (e_distinct[i] >= 2 or extra) and holds(labels_of(e_around.get(i, []), extra)):
                dangling.append(key)
    covered = np.zeros(n, dtype=bool)
    covered[faces.reshape(-1)] = True
    covered[np.asarray(dangling, dtype=np.int64).reshape(-1)] = True
    # the points: the vertices the selection holds on, on neither S nor D
    points = [int(v) for i, v in enumerate(verts[:, 0])
              if on_boundary[v] and not covered[v]
              and holds(labels_of(v_around.get(i, []), v_own.get(int(v), frozenset())))]

    V = np.asarray(mesh["V"], dtype=float)

    def at(v):
        return ", ".join(f"{c:.6g}" for c in V[v])
    if codimension == 1:
        ignored_edges, ignored_vertices = len(dangling), len(points)
        smoothed = faces
    else:
        ignored_edges, ignored_vertices = 0, len(points)
        boundary = [e for e, count in s_edges.items() if count == 1]
        smoothed = np.array(sorted(set(dangling) | set(boundary)), dtype=np.int64).reshape(-1, 2)
    if ignored_edges or ignored_vertices:
        first = dangling[0][0] if ignored_edges else points[0]
        warnings.warn(
            f"laplacian_smoothing: {what} also holds on "
            + (f"{ignored_edges} edges and " if ignored_edges else "")
            + f"{ignored_vertices} vertices off what codimension {codimension} smooths (regions "
            f"touching along an edge or at a vertex only, tracked curves or points), e.g. at "
            f"({at(first)}): ignored, held fixed", stacklevel=2)

    if not len(smoothed):
        if not (len(faces) or dangling or points):
            kinds = "face, edge or vertex" if d == 3 else "edge or vertex"
            raise ValueError(f"laplacian_smoothing: {what} holds on no {kinds} on a region "
                             "boundary or tracked")
        if codimension == 1:
            raise ValueError(
                f"laplacian_smoothing: {what} holds on no {facet_name} between two cells, which "
                "codimension_1 smooths"
                + (f"; it holds on {len(dangling)} edges off any face: codimension_2 smooths "
                   "those" if dangling else ""))
        raise ValueError(f"laplacian_smoothing: {what} has no curve for codimension_2 to smooth: "
                         "it holds on no edge off its faces, and its surface has no boundary")

    # the free vertices: where the smoothed part is a disk (codimension 1 in 3D) or a line,
    # off the mesh boundary
    on_part = np.unique(smoothed)
    manifold = np.zeros(n, dtype=bool)
    if smoothed.shape[1] == 2:
        degree = np.bincount(smoothed.reshape(-1), minlength=n)
        manifold[degree == 2] = True
    else:
        link = {}
        for a, b, c in smoothed.tolist():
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
            manifold[v] = len(seen) == len(neighbours)
    is_outer = np.zeros(n, dtype=bool)
    is_outer[outer] = True
    free = on_part[manifold[on_part] & ~is_outer[on_part]]
    if not len(free):
        shape = ("a disk of its faces" if smoothed.shape[1] == 3 else
                 "a line of its curves" if codimension == 2 else "a line of its edges")
        raise ValueError(f"laplacian_smoothing: {what} leaves no vertex to smooth at codimension "
                         f"{codimension}: none of the {len(on_part)} vertices of what it smooths "
                         f"is at {shape}, off the mesh boundary")
    held = on_boundary.copy()
    held[free] = False
    held[is_outer] = False

    # free_selection: each held vertex whose labels satisfy it is freed; it frees nothing else,
    # and the mesh boundary stays fixed (its picks there are counted in a warning)
    freed = np.zeros(0, dtype=np.int64)
    if frees is not None:
        picked = np.zeros(n, dtype=bool)
        for i, v in enumerate(verts[:, 0]):
            if (held[v] or is_outer[v]) and frees(
                    labels_of(v_around.get(i, []), v_own.get(int(v), frozenset()))):
                picked[v] = True
        on_mesh_boundary = int((picked & is_outer).sum())
        if on_mesh_boundary:
            warnings.warn(f"laplacian_smoothing: free_selection {free_selection!r} picks "
                          f"{on_mesh_boundary} vertices on the mesh boundary: they stay fixed",
                          stacklevel=2)
        freed = np.flatnonzero(picked & held).astype(np.int64)
        if not len(freed):
            raise ValueError(f"laplacian_smoothing: free_selection {free_selection!r} frees no "
                             f"vertex: it picks none of the {int(held.sum())} vertices {what} "
                             "holds fixed")
        held[freed] = False
    return {"dim": d, "codimension": codimension, "simplices": smoothed, "vertices": on_part,
            "free": free, "frozen": np.flatnonzero(held).astype(np.int64), "freed": freed,
            "outer": outer.astype(np.int64), "ignored_edges": ignored_edges,
            "ignored_vertices": ignored_vertices}
