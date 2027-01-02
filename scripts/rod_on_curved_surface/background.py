"""Conforming local background cavities for triangle-pair to quad interfaces."""

from collections import defaultdict
import numpy as np

from native import amips, boundary, cell_faces, minimum_jacobian, owners, volume


def kernel_point(points, faces):
    # Maximize signed clearance from every outward boundary plane. Quad corner
    # planes also constrain the actual native pyramid Jacobians.
    from scipy.optimize import linprog

    p = np.asarray(points)
    normals = []
    bounds = []
    for f in faces:
        triangles = (
            [f] if len(f) == 3 else [(f[i], f[(i + 1) % 4], f[(i + 2) % 4]) for i in range(4)]
        )
        for t in triangles:
            a, b, c = p[list(t)]
            n = np.cross(b - a, c - a)
            length = np.linalg.norm(n)
            if length <= 1e-20:
                raise ValueError("degenerate_background_cavity_face")
            n /= length
            normals.append(n)
            bounds.append(n @ a)
    used = np.unique([v for f in faces for v in f])
    lo = p[used].min(0)
    hi = p[used].max(0)
    result = linprog(
        [0.0, 0.0, 0.0, -1.0],
        A_ub=np.column_stack([normals, np.ones(len(normals))]),
        b_ub=bounds,
        bounds=[*zip(lo, hi), (0, None)],
        method="highs",
    )
    if not result.success or result.x[3] <= max(np.linalg.norm(hi - lo), 1.0) * 1e-12:
        raise ValueError("background_cavity_has_no_positive_kernel")
    return result.x[:3]


class BackgroundCavities:
    """Reserve disjoint original BG edge stars; a failed proposal changes nothing."""

    def __init__(self, points, cells):
        self.points = np.asarray(points)
        self.cells = cells
        self.face_owners = owners(cells)
        self.reserved = set()
        self.proposals = []
        self.edge_stars = defaultdict(set)
        for i, c in enumerate(cells):
            if c.get("region") != 3:
                continue
            for a in c["v"]:
                for b in c["v"]:
                    if a < b:
                        self.edge_stars[(a, b)].add(i)

    def propose(self, replacements, parents):
        old_faces = {tuple(sorted(f)): f for i in parents for f in cell_faces(self.cells[i])}
        targets = []
        for key, items in owners(replacements).items():
            if len(items) != 1 or len(key) != 4 or key in old_faces:
                continue
            covers = [k for k in old_faces if len(k) == 3 and set(k).issubset(key)]
            if len(covers) != 2 or set(covers[0]) | set(covers[1]) != set(key):
                continue
            adjacent = []
            for k in covers:
                adjacent.extend(i for i, f in self.face_owners[k] if i not in parents)
            if not adjacent or not any(self.cells[i].get("region") == 3 for i in adjacent):
                continue
            if len(adjacent) != 2 or any(self.cells[i].get("region") != 3 for i in adjacent):
                raise ValueError("rod_quad_has_mixed_background_cover")
            diagonal = tuple(sorted(set(covers[0]) & set(covers[1])))
            if len(diagonal) != 2:
                raise ValueError("background_cover_has_no_diagonal")
            cavity = set(self.edge_stars[diagonal])
            if not set(adjacent).issubset(cavity) or any(
                self.cells[i]["kind"] != "tetrahedron" for i in cavity
            ):
                raise ValueError("background_diagonal_star_not_pure_tets")
            targets.append(dict(quad=list(items[0][1]), covers=covers, cavity=cavity))
        # Overlapping stars in this proposal are processed as one cavity. Other
        # proposals remain disjoint so adopting/rejecting a patch is atomic.
        groups = []
        for target in targets:
            intersect = [g for g in groups if g["cells"] & target["cavity"]]
            group = dict(cells=set(target["cavity"]), targets=[target])
            for previous in intersect:
                group["cells"].update(previous["cells"])
                group["targets"].extend(previous["targets"])
                groups.remove(previous)
            groups.append(group)
        proposals = []
        for group in groups:
            cavity = group["cells"]
            if cavity & self.reserved:
                raise ValueError("background_cavity_overlaps_reserved_patch")
            faces = boundary([self.cells[i] for i in sorted(cavity)])
            for target in group["targets"]:
                for key in target["covers"]:
                    if key not in faces:
                        raise ValueError("background_cavity_interface_not_on_boundary")
                    del faces[key]
                f = target["quad"]
                faces[tuple(sorted(f))] = tuple(reversed(f))
            point = kernel_point(self.points, list(faces.values()))
            proposals.append(
                dict(
                    source_cells=sorted(cavity),
                    faces=list(faces.values()),
                    point=point.tolist(),
                    interface_quads=[t["quad"] for t in group["targets"]],
                )
            )
        return proposals

    def commit(self, proposals):
        for p in proposals:
            self.reserved.update(p["source_cells"])
        self.proposals.extend(proposals)

    def construct(self, points):
        result = []
        records = []
        for proposal in self.proposals:
            center = len(points)
            points.append(proposal["point"])
            children = []
            p = np.asarray(points)
            for face in proposal["faces"]:
                f = list(reversed(face))
                c = dict(
                    kind="tetrahedron" if len(f) == 3 else "pyramid",
                    v=f + [center],
                    region=3,
                    part=4,
                    source=[proposal["source_cells"][0], -1],
                )
                if minimum_jacobian(p, c["kind"], c["v"]) <= 0:
                    raise ValueError("nonpositive_background_cavity_child")
                children.append(c)
            result.extend(children)
            before = sum(volume(p, self.cells[i]) for i in proposal["source_cells"])
            after = sum(volume(p, c) for c in children)
            records.append(
                dict(
                    source_cells=proposal["source_cells"],
                    new_cells=len(children),
                    kernel_vertex=center,
                    new_pyramids=sum(c["kind"] == "pyramid" for c in children),
                    interface_quads=proposal["interface_quads"],
                    volume_change=after - before,
                )
            )
        return result, records


def background_interface_audit(points, cells):
    pairs = owners(cells)
    count = 0
    quads = 0
    vertices = set()
    for key, items in pairs.items():
        if len(items) != 2:
            continue
        regions = [cells[i].get("region", 2) for i, f in items]
        if (regions[0] == 3) == (regions[1] == 3):
            continue
        count += 1
        quads += len(key) == 4
        vertices.update(key)
    return dict(
        background_cells=sum(c.get("region") == 3 for c in cells),
        interface_faces=count,
        interface_quads=quads,
        interface_vertices=len(vertices),
    )


class HarmonicBackgroundGraph:
    """Reusable adjacency for geometry solves on unchanged cell connectivity."""

    def __init__(self, cells):
        self.cells = cells
        self._quality_positions = None
        self._extreme_vertices = set()
        self.neighbors = defaultdict(set)
        self.nonbg = set()
        self.boundary_vertices = set()
        self.vertex_cells = defaultdict(list)
        for i, c in enumerate(cells):
            for v in c["v"]:
                self.vertex_cells[v].append(i)
            if c.get("region") != 3:
                self.nonbg.update(c["v"])
                continue
            for v in c["v"]:
                self.neighbors[v].update(set(c["v"]) - {v})
        for key, items in owners(cells).items():
            if len(items) == 1:
                self.boundary_vertices.update(key)

    def extreme_amips_vertices(self, points):
        p = np.asarray(points)
        if self._quality_positions is None or not np.array_equal(self._quality_positions, p):
            tets = [c for c in self.cells if c.get("region") == 3 and c["kind"] == "tetrahedron"]
            self._extreme_vertices = set()
            if tets:
                energies = amips(p, "tetrahedron", [c["v"] for c in tets])
                for c, e in zip(tets, energies):
                    if e > 1e6:
                        self._extreme_vertices.update(c["v"])
            self._quality_positions = p.copy()
        return self._extreme_vertices


class HarmonicBackground:
    """Extend prescribed rod movement through a bounded interior BG patch."""

    def __init__(
        self, points, cells, driven, fixed=(), rings=2, freeze_extreme_amips=True, graph=None
    ):
        from scipy.sparse import coo_matrix
        from scipy.sparse.linalg import factorized

        p = np.asarray(points)
        graph = graph if graph is not None else HarmonicBackgroundGraph(cells)
        neighbors = graph.neighbors
        nonbg = graph.nonbg
        boundary_vertices = set(graph.boundary_vertices)
        # The coarse embedding can contain nearly coplanar far-field BG tets.
        # Keep their stars unchanged instead of making their roundoff-sensitive
        # positivity constrain an otherwise unrelated harmonic patch.
        if freeze_extreme_amips:
            boundary_vertices.update(graph.extreme_amips_vertices(p))
        patch = set(driven)
        for _ in range(rings):
            patch.update(w for v in list(patch) for w in neighbors[v])
        self.vertices = sorted(
            (patch & set(neighbors)) - nonbg - boundary_vertices - set(driven) - set(fixed)
        )
        self.rows = {v: i for i, v in enumerate(self.vertices)}
        self.boundary = []
        self.cells = sorted(
            {i for v in set(driven) | set(self.vertices) for i in graph.vertex_cells[v]}
        )
        if not self.vertices:
            self.solve = None
            return
        rows = []
        cols = []
        values = []
        for v, i in self.rows.items():
            total = 0.0
            for w in neighbors[v]:
                weight = 1 / max(np.linalg.norm(p[v] - p[w]), 1e-10)
                total += weight
                if w in self.rows:
                    rows.append(i)
                    cols.append(self.rows[w])
                    values.append(-weight)
                elif w in driven:
                    self.boundary.append((i, w, weight))
            rows.append(i)
            cols.append(i)
            values.append(total)
        self.solve = factorized(
            coo_matrix(
                (values, (rows, cols)), shape=(len(self.vertices), len(self.vertices))
            ).tocsc()
        )

    def displacement(self, known):
        if self.solve is None:
            return np.zeros((0, 3))
        rhs = np.zeros((len(self.vertices), 3))
        for i, v, w in self.boundary:
            rhs[i] += w * known.get(v, np.zeros(3))
        return self.solve(rhs)
