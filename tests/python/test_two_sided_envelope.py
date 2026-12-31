"""tetwild's, triwild's and simwild's two_sided_envelope: where the input comes back within eps of
itself, all of it stays within eps of the output; without the option a part of it is lost."""

import numpy as np
import pytest
import wildmeshing as wm


def to_segments(p, a, b):
    """The distance from each point of p to the nearest of the segments (a, b)."""
    d = b - a
    t = np.einsum("ijk,jk->ij", p[:, None] - a, d) / np.maximum(np.einsum("jk,jk->j", d, d), 1e-300)
    return np.linalg.norm(p[:, None] - a - np.clip(t, 0, 1)[..., None] * d, axis=2).min(1)


def to_triangles(p, v, f):
    """The distance from each point of p to the nearest of the triangles f of v."""
    x = v[f]
    out = np.minimum.reduce([to_segments(p, x[:, k], x[:, (k + 1) % 3]) for k in range(3)])
    n = np.cross(x[:, 1] - x[:, 0], x[:, 2] - x[:, 0])
    area = np.linalg.norm(n, axis=1)
    x, n = x[area > 0], (n[area > 0].T / area[area > 0]).T
    w = p[:, None] - x[:, 0]
    inside = np.ones(w.shape[:2], bool)
    for k in range(3):
        side = np.cross(n, x[:, (k + 1) % 3] - x[:, k])
        inside &= np.einsum("ijk,jk->ij", p[:, None] - x[:, k], side) >= 0
    h = np.where(inside, np.abs(np.einsum("ijk,jk->ij", w, n)), np.inf)
    return np.minimum(out, h.min(1))


def on_edges(v, e, n=5):
    """Points along the segments e of v."""
    t = np.linspace(0, 1, n)[:, None, None]
    return np.concatenate((1 - t) * v[e[:, 0]] + t * v[e[:, 1]])


def cells(mesh, kind):
    return np.asarray(mesh["cells"][kind]["connectivity"])


# ------------------------------------------------------------------------------------ 2D

def stroke():
    """A stroke from x = 2 out to 8 and back to 3, in a square."""
    x = np.r_[np.linspace(2, 8, 61), np.linspace(8, 3, 51)[1:]]
    y = 5 + np.r_[np.zeros(61), np.full(50, 0.004)]
    corners = np.array([[0, 0], [10, 0], [10, 10], [0, 10.0]])
    v = np.r_[np.c_[x, y], corners]
    n = len(x)
    e = np.r_[np.c_[np.arange(n - 1), np.arange(1, n)], n + np.c_[np.arange(4), (np.arange(4) + 1) % 4]]
    return np.c_[v, np.zeros(len(v))], e.astype(np.int64)


def lost_2d(v, e, mesh, eps):
    x, s = np.asarray(mesh["V"]), cells(mesh, "edge")
    return to_segments(on_edges(v, e), x[s[:, 0]], x[s[:, 1]]).max() / eps


TRIWILD = {"num_threads": 1, "eps_rel": 1e-3, "length_rel": 0.05, "max_iterations": 5}


@pytest.mark.parametrize("options", [{}, {"simplify": False}, {"preserve_topology": True}, {"num_threads": 4}],
                         ids=["default", "no_simplify", "preserve_topology", "threads"])
def test_triwild_holds_a_stroke_out_and_back(options):
    v, e = stroke()
    lost = {}
    for on in (False, True):
        out, report = wm.triwild({**TRIWILD, "input": ["c"], "two_sided_envelope": on, **options},
                                 {"c": {"V": v, "cells": {"edge": {"connectivity": e}}}})
        lost[on] = lost_2d(v, e, out["mesh"], report["eps"])
    assert lost[True] < 1.01
    assert lost[False] > 10  # what the option is for


def test_triwild_holds_a_tagged_mesh():
    v, e = stroke()  # both halves of it in the mesh, with an eps far below their distance
    out, _ = wm.triwild({**TRIWILD, "input": ["c"], "eps_rel": 1e-5, "simplify": False},
                        {"c": {"V": v, "cells": {"edge": {"connectivity": e}}}})
    m = out["mesh"]
    lost = {}
    for on in (False, True):
        again, report = wm.triwild({**TRIWILD, "input": ["m"], "two_sided_envelope": on}, {"m": m})
        lost[on] = lost_2d(np.asarray(m["V"]), cells(m, "edge"), again["mesh"], report["eps"])
    assert lost[True] < 1.01
    assert lost[False] > 10


# ------------------------------------------------------------------------------------ 3D

def sheet(n, z, seed):
    """An open square sheet of side 6 at height z, its interior vertices jittered."""
    rng = np.random.default_rng(seed)
    h = 6 / (n - 1)
    x, y = np.meshgrid(np.linspace(0, 6, n), np.linspace(0, 6, n), indexing="ij")
    x[1:-1, 1:-1] += rng.uniform(-0.3 * h, 0.3 * h, (n - 2, n - 2))
    y[1:-1, 1:-1] += rng.uniform(-0.3 * h, 0.3 * h, (n - 2, n - 2))
    a = (np.arange(n - 1)[:, None] * n + np.arange(n - 1)).ravel()
    return (np.c_[x.ravel(), y.ravel(), np.full(n * n, z)],
            np.r_[np.c_[a, a + n, a + n + 1], np.c_[a, a + n + 1, a + 1]].astype(np.int64))


def two_sheets():
    """Two sheets with the same border, half an eps apart."""
    (v1, f1), (v2, f2) = sheet(17, 0, 1), sheet(10, TETWILD["eps_rel"] * 6 * 2**0.5 / 2, 2)
    return np.r_[v1, v2], np.r_[f1, f2 + len(v1)]


def lost_3d(v, f, mesh, eps):
    e = np.unique(np.sort(np.r_[f[:, :2], f[:, 1:], f[:, [2, 0]]], axis=1), axis=0)
    return to_triangles(on_edges(v, e), np.asarray(mesh["V"]), cells(mesh, "triangle")).max() / eps


TETWILD = {"num_threads": 1, "eps_rel": 2e-3, "length_rel": 0.1, "max_iterations": 5}


@pytest.mark.parametrize("options", [{}, {"simplify": False}, {"num_threads": 4}],
                         ids=["default", "no_simplify", "threads"])
def test_tetwild_holds_two_sheets_with_one_border(options):
    v, f = two_sheets()
    lost = {}
    for on in (False, True):
        out, report = wm.tetwild({**TETWILD, "input": ["s"], "two_sided_envelope": on, **options},
                                 {"s": {"V": v, "cells": {"triangle": {"connectivity": f}}}})
        lost[on] = lost_3d(v, f, out["mesh"], report["eps"])
    assert lost[True] < 1.01
    assert lost[False] > 5  # what the option is for


def test_tetwild_holds_each_input_with_its_own():
    """The two sheets as two inputs: each stays near the output's faces of its own tag."""
    parts = {k: sheet(n, z, s) for k, n, z, s in (("a", 17, 0, 1), ("b", 10, 0.0085, 2))}
    out, report = wm.tetwild({**TETWILD, "input": ["a", "b"], "two_sided_envelope": True},
                             {k: {"V": v, "cells": {"triangle": {"connectivity": f}}} for k, (v, f) in parts.items()})
    m = out["mesh"]
    tags = m["cells"]["triangle"]["attributes"]["tags"]
    for k, (v, f) in parts.items():
        own = np.asarray(tags["values"])[:, tags["labels"].index(f"tag_{'ab'.index(k)}")] != 0
        mesh = {"V": m["V"], "cells": {"triangle": {"connectivity": cells(m, "triangle")[own]}}}
        assert lost_3d(v, f, mesh, report["eps"]) < 1.01


def test_tetwild_holds_a_tagged_mesh():
    v, f = two_sheets()  # both in the mesh, with an eps far below their distance
    out, _ = wm.tetwild({**TETWILD, "input": ["s"], "eps_rel": 1e-5, "simplify": False, "max_iterations": 1},
                        {"s": {"V": v, "cells": {"triangle": {"connectivity": f}}}})
    m = out["mesh"]
    lost = {}
    for on in (False, True):
        again, report = wm.tetwild({**TETWILD, "input": ["m"], "two_sided_envelope": on}, {"m": m})
        lost[on] = lost_3d(np.asarray(m["V"]), cells(m, "triangle"), again["mesh"], report["eps"])
    assert lost[True] < 1.01
    assert lost[False] > 5


# ------------------------------------------------------------------------------------ simwild

SIMWILD = {"num_threads": 1, "eps_rel": 2e-3, "eps_simplify_rel": 1e-3, "length_rel": 0.1, "max_iterations": 5}


def loop(corners, h):
    """A closed polyline through `corners`, sampled at h."""
    p = np.asarray(corners, float)
    x = np.concatenate([a + np.linspace(0, 1, max(2, round(np.linalg.norm(b - a) / h) + 1))[:-1, None] * (b - a)
                        for a, b in zip(p, np.roll(p, -1, axis=0))])
    n = len(x)
    return np.c_[x, np.zeros(n)], np.c_[np.arange(n), (np.arange(n) + 1) % n].astype(np.int64)


def slit_square():
    """A square region with a slit half an eps wide, from its right side to the middle."""
    g = SIMWILD["eps_rel"] * 10 * 2**0.5 / 2
    return loop([[0, 0], [10, 0], [10, 5], [4, 5], [4, 5 + g], [10, 5 + g], [10, 10], [0, 10]], 0.2)


def box(lo, hi, n):
    """A closed box, each side cut n x n."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    u = np.stack(np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij"), -1).reshape(-1, 2)
    a = (np.arange(n)[:, None] * (n + 1) + np.arange(n)).ravel()
    quad = np.r_[np.c_[a, a + n + 1, a + n + 2], np.c_[a, a + n + 2, a + 1]]
    v, f = [], []
    for axis in range(3):
        for side in (0, n):
            p = np.zeros((len(u), 3), int)
            p[:, axis], p[:, (axis + 1) % 3], p[:, (axis + 2) % 3] = side, u[:, 0], u[:, 1]
            f.append((quad if side else quad[:, ::-1]) + len(v) * len(u))
            v.append(p)
    v, i = np.unique(np.concatenate(v), axis=0, return_inverse=True)
    return lo + v / n * (hi - lo), i.reshape(-1)[np.concatenate(f)].astype(np.int64)


def tagged(mesh, kind, name):
    tags = mesh["cells"][kind]["attributes"]["tags"]
    return cells(mesh, kind)[np.asarray(tags["values"])[:, tags["labels"].index(name)] != 0]


def boundary(mesh, kind, name):
    """The boundary of the region `name`: the sides of its cells no other of them has."""
    c = tagged(mesh, kind, name)
    side = np.sort(np.concatenate([np.delete(c, k, axis=1) for k in range(c.shape[1])]), axis=1)
    side, n = np.unique(side, axis=0, return_counts=True)
    return side[n == 1]


def simwild_lost(shape, kind, on, options, name="r"):
    """How far, in eps, the input `shape` gets from its own region's boundary (`kind` "volume"), or
    from the faces or edges with its tag."""
    v, f = shape
    cell, region = ("edge", "triangle") if f.shape[1] == 2 else ("triangle", "tetrahedron")
    out, report = wm.simwild({**SIMWILD, "input": [name], "input_names": [name], "input_type": [kind],
                              "two_sided_envelope": on, **options},
                             {name: {"V": v, "cells": {cell: {"connectivity": f}}}})
    m = out["mesh"]
    held = boundary(m, region, name) if kind == "volume" else tagged(m, cell, name)
    if len(held) == 0:
        return np.inf
    if cell == "edge":
        return lost_2d(v, f, {"V": np.c_[np.asarray(m["V"])[:, :2], np.zeros(len(m["V"]))],
                              "cells": {"edge": {"connectivity": held}}}, report["eps"])
    return lost_3d(v, f, {"V": m["V"], "cells": {"triangle": {"connectivity": held}}}, report["eps"])


TOPOLOGY = [{"preserve_topology": True}, {"preserve_topology": False}]


@pytest.mark.parametrize("options", [*TOPOLOGY, {"preserve_topology": False, "envelope_reference": "simplified"},
                                     {"preserve_topology": False, "num_threads": 4}],
                         ids=["preserve_topology", "default_topology", "simplified_reference", "threads"])
@pytest.mark.parametrize("shape,kind", [(stroke, "curve"), (slit_square, "volume")], ids=["stroke", "slit"])
def test_simwild_holds_curves_and_regions(shape, kind, options):
    assert simwild_lost(shape(), kind, True, options) < 1.01
    assert simwild_lost(shape(), kind, False, options) > 5  # what the option is for


def test_simwild_holds_two_sheets_with_one_border():
    options = {"preserve_topology": False}
    assert simwild_lost(two_sheets(), "surface", True, options) < 1.01
    assert simwild_lost(two_sheets(), "surface", False, options) > 5


def test_simwild_holds_a_region_thinner_than_eps():
    """A plate half an eps thick: a region of its own, which goes missing without the option."""
    plate = box([0, 0, 0], [1, 1, 0.5 * 0.02 * 2**0.5], 4)
    options = {"preserve_topology": False, "eps_rel": 0.02, "eps_simplify_rel": 0.01, "max_iterations": 3}
    assert simwild_lost(plate, "volume", True, options) < 1.01
    assert simwild_lost(plate, "volume", False, options) > 5


def test_simwild_holds_a_strip_between_a_region_and_the_outside():
    """A strip half an eps thick along a square: where it collapses, the square's side keeps the
    strip's label and still bounds a region, but no longer the strip."""
    g = SIMWILD["eps_rel"] * 10 * 2**0.5 / 2
    shapes = {"c": loop([[0, 0], [10, 0], [10, 10], [0, 10]], 0.5),
              "s": loop([[1, 10], [9, 10], [9, 10 + g], [1, 10 + g]], 0.4)}
    lost = {}
    for on in (False, True):
        out, report = wm.simwild({**SIMWILD, "input": ["c", "s"], "input_names": ["c", "s"],
                                  "preserve_topology": False, "eps_simplify_rel": 2e-4, "two_sided_envelope": on},
                                 {k: {"V": v, "cells": {"edge": {"connectivity": e}}} for k, (v, e) in shapes.items()})
        m = out["mesh"]
        x = np.c_[np.asarray(m["V"])[:, :2], np.zeros(len(m["V"]))]
        for k, (v, e) in shapes.items():
            held = boundary(m, "triangle", k)
            lost[on, k] = np.inf if len(held) == 0 else lost_2d(
                v, e, {"V": x, "cells": {"edge": {"connectivity": held}}}, report["eps"])
    assert lost[True, "c"] < 1.01 and lost[True, "s"] < 1.01
    assert lost[False, "s"] > 5


def test_simwild_holds_a_tagged_mesh():
    v, f = two_sheets()  # both in the mesh, with an eps far below their distance
    out, _ = wm.simwild({**SIMWILD, "input": ["s"], "input_names": ["s"], "input_type": ["surface"],
                         "eps_rel": 1e-5, "simplify": False, "max_iterations": 1},
                        {"s": {"V": v, "cells": {"triangle": {"connectivity": f}}}})
    m = out["mesh"]
    lost = {}
    for on in (False, True):
        again, report = wm.simwild({**SIMWILD, "input": ["m"], "preserve_topology": False, "two_sided_envelope": on},
                                   {"m": m})
        held = {"V": again["mesh"]["V"], "cells": {"triangle": {"connectivity": tagged(again["mesh"], "triangle", "s")}}}
        lost[on] = lost_3d(np.asarray(m["V"]), tagged(m, "triangle", "s"), held, report["eps"])
    assert lost[True] < 1.01
    assert lost[False] > 5
