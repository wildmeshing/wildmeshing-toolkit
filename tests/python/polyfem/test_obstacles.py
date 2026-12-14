"""polyfem_sim's fixed obstacles: msh_boundary_extractor.obstacle_surfaces, and polyfem_sim.simulation
with options["obstacles"]. The simulations need a wildmeshing built with WMTK_WITH_POLYFEM."""
import numpy as np
import pytest

import wildmeshing as wm
from wildmeshing import pipeline
from wildmeshing.polyfem_ops import polyfem_sim
from wildmeshing.polyfem_ops.polyfem_sim.msh_boundary_extractor import obstacle_surfaces

from conftest import needs_in_process


def _grid2d(nx, ny, tags_of, labels):
    """A tagged mesh dictionary: the unit squares of an nx x ny grid, two triangles each (counter
    clockwise), tagged with tags_of(i, j), a set of labels."""
    V = np.array([(i, j) for j in range(ny + 1) for i in range(nx + 1)], dtype=float)

    def nid(i, j):
        return i + j * (nx + 1)

    C, T = [], []
    for j in range(ny):
        for i in range(nx):
            a, b, c, d = nid(i, j), nid(i + 1, j), nid(i, j + 1), nid(i + 1, j + 1)
            row = [int(label in tags_of(i, j)) for label in labels]
            C += [(a, b, d), (a, d, c)]
            T += [row, row]
    return {"V": V, "vertex_attributes": {}, "cells": {"triangle": {
        "connectivity": np.array(C, dtype=np.int64),
        "attributes": {"tags": {"values": np.array(T, dtype=np.uint8), "labels": labels}}}}}


def _post(i, j):
    """8 x 6: a floor (row 0), a slab (rows 2-3, columns 1-6) and a post (column 3, row 1) that
    is part of the slab and shares one edge with the floor, from (3, 1) to (4, 1)."""
    if j == 0:
        return {"floor"}
    if (j in (2, 3) and 1 <= i <= 6) or (i == 3 and j == 1):
        return {"slab"}
    return {"ambient"}


@pytest.fixture()
def post2d():
    return _grid2d(8, 6, _post, ["ambient", "slab", "floor"])


def _cell_block(mesh):
    return mesh["cells"]["tetrahedron" if "tetrahedron" in mesh["cells"] else "triangle"]


def _vertices_of(mesh, label):
    block = _cell_block(mesh)
    tags = block["attributes"]["tags"]
    column = np.asarray(tags["values"])[:, tags["labels"].index(label)] != 0
    return np.unique(np.asarray(block["connectivity"])[column])


def test_obstacle_surface_leaves_out_the_glued_edges(post2d):
    surfaces, glued = obstacle_surfaces(post2d, ["slab"], ["floor"])
    assert glued == [("slab", "floor", 1)]
    assert list(surfaces) == ["floor"]
    floor = surfaces["floor"]
    assert set(floor) == {"vertices", "edges"} and floor["vertices"].shape[1] == 2
    # The floor's boundary is 8 + 8 + 2 edges; the 3 top edges at (3, 1) or (4, 1) touch the slab.
    assert len(floor["edges"]) == 15
    ends = floor["vertices"][floor["edges"]].reshape(-1, 2)
    assert not any(np.array_equal(p, q) for p in ends for q in ([3, 1], [4, 1]))


def test_obstacles_touching_each_other_share_no_face():
    def tags(i, j):
        return {"a"} if i < 2 else {"b"} if i < 4 else {"body"} if i == 5 else {"ambient"}

    surfaces, glued = obstacle_surfaces(_grid2d(6, 2, tags, ["ambient", "a", "b", "body"]),
                                        ["body"], ["a", "b"])
    assert glued == []
    # a and b: a 2 x 2 block each, side by side; the 2 edges between them are on neither.
    assert len(surfaces["a"]["edges"]) == 6 and len(surfaces["b"]["edges"]) == 6


def test_a_vertex_alone_refused():
    def tags(i, j):
        return {"body"} if (i, j) == (1, 1) else {"wall"} if (i, j) == (2, 2) else {"ambient"}

    with pytest.raises(ValueError, match="without a face"):
        obstacle_surfaces(_grid2d(4, 4, tags, ["ambient", "body", "wall"]), ["body"], ["wall"])


def test_a_cell_in_a_body_and_an_obstacle_refused(post2d):
    values = post2d["cells"]["triangle"]["attributes"]["tags"]["values"]
    values[0, 1] = 1  # a floor triangle in the slab too
    with pytest.raises(ValueError, match="in a body and an obstacle"):
        obstacle_surfaces(post2d, ["slab"], ["floor"])


@pytest.mark.parametrize("change, message", [
    ({"bodies": ["slab", "floor"]}, "both bodies and obstacles"),
    ({"boundary_conditions": {"obstacle_displacements": [{"id": 1, "value": [0, 0]}]}},
     "moving obstacles are not supported"),
    ({"materials": {"floor": {"type": "NeoHookean", "E": 1e3, "nu": 0.3, "rho": 1000}}},
     "take no material"),
])
def test_simulation_refuses(post2d, change, message):
    options = dict({"input": "m", "bodies": ["slab"], "obstacles": ["floor"]}, **change)
    with pytest.raises(ValueError, match=message):
        polyfem_sim.simulation(options, {"m": post2d})


def _slab_falling(**extra):
    return dict({
        "input": "m", "bodies": ["slab"], "obstacles": ["floor"],
        "materials": {"slab": {"type": "NeoHookean", "E": 1e3, "nu": 0.3, "rho": 1000}},
        "initial_conditions": {"velocity": [{"id": "slab", "value": [0, -0.3]}]},
        "time": {"tend": 0.02, "dt": 0.002},
    }, **extra)


@needs_in_process
def test_simulation_without_contact_refused(post2d):
    with pytest.raises(ValueError, match="obstacles need contact enabled"):
        polyfem_sim.simulation(_slab_falling(contact={"enabled": False}), {"m": post2d})


@needs_in_process
def test_glued_slab_lands_on_the_floor(post2d, tmp_path):
    """The slab, glued to the floor by its post, falls at 0.6 units a step: its free ends come
    down to the floor, short of it by about contact's dhat (1e-5 m: 0.01 units), and no
    further; the post's glued edge and the floor stay put."""
    frames = []
    outputs, report = polyfem_sim.simulation(
        _slab_falling(), {"m": post2d}, on_frame=lambda *frame: frames.append(frame))
    mesh = outputs["mesh"]
    assert _cell_block(mesh)["attributes"]["tags"]["labels"] == ["slab", "floor"]
    assert report["steps"] == list(range(11))
    V = mesh["V"]
    slab = _vertices_of(mesh, "slab")
    free, glued = slab[V[slab, 1] >= 2], slab[V[slab, 1] == 1]
    floor = np.setdiff1d(np.arange(len(V)), slab)
    assert len(glued) == 2
    lowest = []
    for step in report["steps"]:
        u = mesh["vertex_attributes"][f"displacement_{step}"]
        assert u.shape == (len(V), 2)
        assert not np.abs(u[glued]).any() and not np.abs(u[floor]).any()
        lowest.append((V[free, 1] + u[free, 1]).min())
    assert 1.0 < min(lowest) < 1.05
    # on_frame gets the result's mesh, obstacles included, and the same displacements.
    assert [step for _, step, _, _ in frames] == report["steps"]
    assert all(m is frames[0][0] and len(m["V"]) == len(V) for m, _, _, _ in frames)
    np.testing.assert_array_equal(frames[-1][3], mesh["vertex_attributes"]["displacement_10"])

    pipeline.write_frames(mesh, report, str(tmp_path / "frames"), "sim")
    assert (tmp_path / "frames" / "sim.pvd").exists()
    assert all((tmp_path / "frames" / f"sim_{step}.vtu").exists() for step in report["steps"])


@needs_in_process
def test_glued_condition_given_keeps_its_value(post2d):
    """A Dirichlet condition already on the glued edge keeps its value: here it lifts the post."""
    bc = {"dirichlet_boundary": [{"selection": {"region": "slab", "filter": "floor"},
                                  "value": [0, "0.01*t"]}]}
    outputs, report = polyfem_sim.simulation(
        _slab_falling(boundary_conditions=bc, initial_conditions={}), {"m": post2d})
    mesh = outputs["mesh"]
    glued = [v for v in _vertices_of(mesh, "slab") if mesh["V"][v, 1] == 1]
    u = mesh["vertex_attributes"]["displacement_10"]
    np.testing.assert_allclose(u[glued, 1], 0.01 * 0.02 / 0.001, rtol=1e-6)  # mesh units


@needs_in_process
def test_box_stops_at_the_obstacle(boxes3d):
    """tag_0 (x in [1, 2]) moves at 0.4 units a step toward the obstacle tag_1 (x from 3): it
    stops about dhat (0.01 units) short of it."""
    outputs, report = polyfem_sim.simulation({
        "input": "b", "bodies": ["tag_0"], "obstacles": ["tag_1"],
        "materials": {"tag_0": {"type": "NeoHookean", "E": 1e6, "nu": 0.3, "rho": 1000}},
        "initial_conditions": {"velocity": [{"id": "tag_0", "value": [0.2, 0, 0]}]},
        "time": {"tend": 0.02, "dt": 0.002},
    }, {"b": wm.read_mesh(str(boxes3d))})
    mesh = outputs["mesh"]
    assert _cell_block(mesh)["attributes"]["tags"]["labels"] == ["tag_0", "tag_1"]
    V = mesh["V"]
    body = _vertices_of(mesh, "tag_0")
    obstacle_only = np.setdiff1d(np.arange(len(V)), body)
    front = []
    for step in report["steps"]:
        u = mesh["vertex_attributes"][f"displacement_{step}"]
        assert not np.abs(u[obstacle_only]).any()
        front.append((V[body, 0] + u[body, 0]).max())
    assert max(front) < 3.0 and front[-1] > 2.95
