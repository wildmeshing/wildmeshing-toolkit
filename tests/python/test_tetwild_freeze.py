"""tetwild's freeze_tracked_faces, freeze_boundary and carry_tet_fields on the tagged route: a
jittered grid of the unit cube with the plane z = 1/2 as its tracked faces, the tets below the
plane labelled 1 and those above 0."""

import numpy as np
import pytest
import wildmeshing as wm


def volumes(points, cells):
    p = points[cells]
    return np.linalg.det(p[:, 1:] - p[:, :1]) / 6


def amips(points, cells):
    """The AMIPS energy of each tet, 3 for a regular one."""
    p = points[cells]
    det = np.linalg.det(p[:, 1:] - p[:, :1])
    return 2 * np.sum((p - p.mean(axis=1, keepdims=True)) ** 2, axis=(1, 2)) / np.cbrt(2 * det**2)


def tet_faces(cells):
    f = np.concatenate([np.delete(cells, j, axis=1) for j in range(4)])
    return np.sort(f, axis=1), np.tile(np.arange(len(cells)), 4)


def boundary(cells):
    f, _ = tet_faces(cells)
    unique, counts = np.unique(f, axis=0, return_counts=True)
    return unique[counts == 1]


def edges(cells):
    e = cells[:, [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]]].reshape(-1, 2)
    return np.unique(np.sort(e, axis=1), axis=0)


def interfaces(cells, labels):
    """The faces between tets of different labels, as sorted vertex triples."""
    f, tet = tet_faces(cells)
    order = np.lexsort(f.T[::-1])
    f, tet = f[order], tet[order]
    pair = np.all(f[1:] == f[:-1], axis=1)
    differ = pair & (labels[tet[1:]] != labels[tet[:-1]])
    return rows(f[1:][differ])


def rows(a):
    return set(map(tuple, np.sort(np.asarray(a), axis=1)))


def grid(n=4, jitter=0.35, seed=0):
    """The unit cube in n^3 cubes of six tets around their main diagonals; the interior vertices
    off the plane z = 1/2 jittered by up to `jitter` cells."""
    ijk = np.stack(np.meshgrid(*[np.arange(n + 1)] * 3, indexing="ij"), -1).reshape(-1, 3)
    points = ijk / n

    def index(c):
        return (c[0] * (n + 1) + c[1]) * (n + 1) + c[2]

    cells = []
    for corner in np.ndindex(n, n, n):
        for order in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):
            c = np.array(corner)
            path = [index(c)]
            for axis in order:
                c[axis] += 1
                path.append(index(c))
            cells.append(path)
    cells = np.array(cells, dtype=np.int64)
    negative = volumes(points, cells) < 0
    cells[negative] = cells[negative][:, [0, 2, 1, 3]]
    free = np.all((ijk > 0) & (ijk < n), axis=1) & (ijk[:, 2] * 2 != n)
    rng = np.random.default_rng(seed)
    points[free] += rng.uniform(-jitter, jitter, (free.sum(), 3)) / n
    return points, cells


class Case:
    def __init__(self, seed=0):
        self.points, self.cells = grid(seed=seed)
        f, _ = tet_faces(self.cells)
        unique = np.unique(f, axis=0)
        self.triangles = unique[np.all(self.points[unique][:, :, 2] == 0.5, axis=1)]
        self.boundary = boundary(self.cells)
        self.labels = (self.points[self.cells][:, :, 2].mean(axis=1) < 0.5).astype(float)

    def mesh(self, **tet_fields):
        fields = {"label": {"values": self.labels[:, None]}}
        fields.update(tet_fields)
        return {"V": self.points,
                "cells": {"tetrahedron": {"connectivity": self.cells, "attributes": fields},
                          "triangle": {"connectivity": self.triangles, "attributes": {"tags": {
                              "values": np.ones((len(self.triangles), 1), np.uint8),
                              "labels": ["plane"]}}}}}


# A fixed resolution: no stuck refinement, which lowers the sizing around the worst tets.
OPTIONS = {"input": ["m"], "filter": "none", "length": 0.2, "max_iterations": 3,
           "stop_energy": 5.0, "stuck_refine_factor": 1.0, "stuck_refine_force_split": False,
           "num_threads": 1}


def run(case, mesh=None, **options):
    out, _ = wm.tetwild({**OPTIONS, **options}, {"m": case.mesh() if mesh is None else mesh})
    return out["mesh"]


@pytest.fixture(params=[0, 1], ids=["seed0", "seed1"])
def case(request):
    return Case(request.param)


@pytest.mark.parametrize("threads", [1, 4])
def test_frozen_faces_boundary_and_labels(case, threads):
    """The tracked faces and the boundary as they were, exactly; the labels carried, their
    interface the tracked faces; no edge between frozen vertices that the input lacked; the
    quality better than the input's. With threads as without: the operations run in another
    order, under the same rules."""
    m = run(case, freeze_tracked_faces=True, freeze_boundary=True, carry_tet_fields=["label"],
            num_threads=threads)
    x, t = m["V"], m["cells"]["tetrahedron"]["connectivity"]
    label = m["cells"]["tetrahedron"]["attributes"]["label"]["values"][:, 0]
    iv = m["vertex_attributes"]["input_vertex"]["values"][:, 0]
    assert m["vertex_attributes"]["input_vertex"]["values"].dtype == np.int64

    frozen = np.union1d(np.unique(case.triangles), np.unique(case.boundary))
    where = {int(i): k for k, i in enumerate(iv) if i >= 0}
    assert all(int(v) in where for v in frozen)
    out_of = np.full(len(case.points), -1)
    out_of[frozen] = [where[int(v)] for v in frozen]
    assert np.array_equal(x[out_of[frozen]], case.points[frozen])
    assert rows(m["cells"]["triangle"]["connectivity"]) == rows(out_of[case.triangles])
    assert rows(boundary(t)) == rows(out_of[case.boundary])

    v = volumes(x, t)
    assert np.all(v > 0)
    v_in = volumes(case.points, case.cells)
    for value in (0.0, 1.0):
        assert v[label == value].sum() == pytest.approx(v_in[case.labels == value].sum(), abs=1e-12)
    assert interfaces(t, label) == rows(out_of[case.triangles])

    frozen_out = set(out_of[frozen].tolist())
    in_frozen = set(frozen.tolist())
    e_in = {tuple(sorted(out_of[list(e)])) for e in edges(case.cells) if set(e) <= in_frozen}
    e_out = {tuple(e) for e in edges(t) if e[0] in frozen_out and e[1] in frozen_out}
    assert e_out <= e_in

    assert amips(x, t).max() < amips(case.points, case.cells).max()
    assert amips(x, t).mean() < amips(case.points, case.cells).mean()


def test_tracked_faces_only(case):
    """Without freeze_boundary, the boundary is remeshed in the box's planes; the tracked faces
    and the labels are kept as with it."""
    m = run(case, freeze_tracked_faces=True, carry_tet_fields=["label"])
    x, t = m["V"], m["cells"]["tetrahedron"]["connectivity"]
    label = m["cells"]["tetrahedron"]["attributes"]["label"]["values"][:, 0]
    iv = m["vertex_attributes"]["input_vertex"]["values"][:, 0]
    where = {int(i): k for k, i in enumerate(iv) if i >= 0}
    tracked = np.unique(case.triangles)
    out_of = np.full(len(case.points), -1)
    out_of[tracked] = [where[int(v)] for v in tracked]
    assert np.array_equal(x[out_of[tracked]], case.points[tracked])
    assert rows(m["cells"]["triangle"]["connectivity"]) == rows(out_of[case.triangles])
    assert interfaces(t, label) == rows(out_of[case.triangles])
    assert volumes(x, t).sum() == pytest.approx(1, abs=1e-12)


def test_stuck_refinement_and_extrusion_recovery():
    """Stuck refinement on (it lowers the sizing around the worst tets, never at a frozen vertex)
    and extrusion recovery on: the frozen faces as they were, every vertex with a direction."""
    case = Case()
    out, report = wm.tetwild(
        {**OPTIONS, "stuck_refine_factor": 0.5, "stuck_refine_force_split": True,
         "stop_energy": 3.2, "max_iterations": 6, "freeze_tracked_faces": True,
         "freeze_boundary": True, "force_extrusion_directions": True},
        {"m": case.mesh()})
    m = out["mesh"]
    iv = m["vertex_attributes"]["input_vertex"]["values"][:, 0]
    where = {int(i): k for k, i in enumerate(iv) if i >= 0}
    frozen = np.union1d(np.unique(case.triangles), np.unique(case.boundary))
    out_of = np.full(len(case.points), -1)
    out_of[frozen] = [where[int(v)] for v in frozen]
    t = m["cells"]["tetrahedron"]["connectivity"]
    assert len(t) > 10 * len(case.cells)  # refined
    assert np.array_equal(m["V"][out_of[frozen]], case.points[frozen])
    assert rows(m["cells"]["triangle"]["connectivity"]) == rows(out_of[case.triangles])
    assert rows(boundary(t)) == rows(out_of[case.boundary])
    assert np.all(volumes(m["V"], t) > 0)
    assert report["extrusion_direction_failures"] == 0
    assert report["extrusion_recovery_success"]


def test_carried_fields_keep_their_type():
    """An integer field comes back integer, a multi-column field with its columns."""
    case = Case()
    region = case.labels.astype(np.int64)[:, None]
    pair = np.stack([case.labels, 2 * case.labels], 1)
    mesh = case.mesh(region={"values": region}, pair={"values": pair})
    m = run(case, mesh, freeze_tracked_faces=True, carry_tet_fields=["region", "pair", "label"])
    a = m["cells"]["tetrahedron"]["attributes"]
    assert a["region"]["values"].dtype == np.int64
    assert a["pair"]["values"].shape[1] == 2
    assert np.array_equal(a["region"]["values"][:, 0].astype(float), a["label"]["values"][:, 0])
    assert np.array_equal(a["pair"]["values"][:, 1], 2 * a["label"]["values"][:, 0])


def test_refused():
    case = Case()
    # Labels that change across faces nothing freezes.
    split = case.mesh()
    split["cells"]["tetrahedron"]["attributes"]["label"]["values"] = (
        case.points[case.cells][:, :, 0].mean(axis=1) < 0.5).astype(float)[:, None]
    with pytest.raises(RuntimeError, match="carry_tet_fields"):
        run(case, split, freeze_tracked_faces=True, carry_tet_fields=["label"])
    with pytest.raises(RuntimeError, match="no field nope"):
        run(case, freeze_tracked_faces=True, carry_tet_fields=["nope"])
    with pytest.raises(RuntimeError, match="tagged route"):
        surface = {"V": case.points, "cells": {"triangle": {"connectivity": case.triangles}}}
        wm.tetwild({**OPTIONS, "freeze_tracked_faces": True}, {"m": surface})
