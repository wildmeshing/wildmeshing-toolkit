"""minimum_separation's collision sides: tag expressions (laplacian smoothing's grammar) whose
faces must each lie between a background cell and a body cell, oriented out of the body
(constraints._side_interfaces through load_mesh). 2D strips of unit squares, two triangles each."""
import numpy as np
import pytest

from wildmeshing.polyfem_ops import constraints as mic
from wildmeshing.polyfem_ops import minimum_separation as ms
from wildmeshing.polyfem_ops import spec
from wildmeshing.polyfem_ops.mesh_core import TaggedMesh


def _grid(nx, ny, tags_of, labels, overlays=()):
    """nx x ny unit squares, two counterclockwise triangles each, tagged tags_of(i, j)."""
    V = np.array([(i, j) for j in range(ny + 1) for i in range(nx + 1)], dtype=float)

    def nid(i, j):
        return i + j * (nx + 1)

    C, T = [], []
    for j in range(ny):
        for i in range(nx):
            a, b, c, d = nid(i, j), nid(i + 1, j), nid(i, j + 1), nid(i + 1, j + 1)
            C += [(a, b, d), (a, d, c)]
            T += [[int(name in tags_of(i, j)) for name in labels]] * 2
    tags = {"values": np.array(T, dtype=np.uint8), "labels": labels}
    if overlays:
        tags["overlays"] = list(overlays)
    return {"V": V, "vertex_attributes": {}, "cells": {"triangle": {
        "connectivity": np.array(C, dtype=np.int64), "attributes": {"tags": tags}}}}


def _strip():
    """6 x 2: a in columns 0-1, b in 2-3, the background in 4-5, the overlay box over column 4.
    a touches b along x = 2 (2 edges) and the mesh boundary; b touches the background along
    x = 4 (2 edges); the box's background meets the plain background along x = 5 (2 edges)."""
    def tags(i, j):
        if i < 2:
            return {"a"}
        if i < 4:
            return {"b"}
        return {"ambient", "box"} if i == 4 else {"ambient"}
    return _grid(6, 2, tags, ["ambient", "a", "b", "box"], overlays=["box"])


def _sides(mesh, sides):
    """load_mesh's faces (2D: edges) and their side ids."""
    _, _, edges, _, _, _, _, _, tags = mic.load_mesh(mesh, sides=sides)
    return edges, tags


def test_a_2d_side_is_oriented_into_its_body():
    """A square body in the background: each edge's left normal points into it (GCP's 2D
    convention, the one the loop pass keeps)."""
    def tags(i, j):
        return {"a"} if 1 <= i <= 2 and 1 <= j <= 2 else {"ambient"}
    mesh = _grid(4, 4, tags, ["ambient", "a"])
    edges, ids = _sides(mesh, ["a & ambient"])
    V = mesh["V"]
    assert len(edges) == 8 and all(t == [1] for t in ids)
    for p, q in edges:
        t = V[q] - V[p]
        left = np.array([-t[1], t[0]])
        assert np.dot(left, np.array([2.0, 2.0]) - (V[p] + V[q]) / 2) > 0


def test_faces_several_sides_hold_on_carry_each_id():
    edges, ids = _sides(_strip(), ["b & ambient", "b & !a"])
    assert len(edges) == 2 and ids == [[1, 2], [1, 2]]


@pytest.mark.parametrize("sides, lines", [
    (["a & b", "b & ambient"],
     ["side 1 ('a & b'): 2 of 2 faces (2 between two body cells), e.g. at (2, ",
      "side 2 ('b & ambient'): 0 of 2 faces"]),
    (["b"], ["side 1 ('b'): 2 of 4 faces (2 between two body cells)"]),
    (["box"], ["side 1 ('box'): 2 of 4 faces (2 between two background cells), e.g. at (5, "]),
])
def test_a_side_with_a_face_not_between_a_body_and_the_background_is_refused(sides, lines):
    with pytest.raises(ValueError) as error:
        _sides(_strip(), sides)
    message = str(error.value)
    assert "must lie between a body cell and a background cell" in message
    for line in lines:
        assert line in message


def test_a_side_on_no_face_is_refused():
    with pytest.raises(ValueError, match=r"collision side 1 \('a & ambient'\) holds on no face"):
        _sides(_strip(), ["a & ambient"])


def test_an_unknown_tag_is_refused():
    with pytest.raises(ValueError, match=r"collision side 2 'c & ambient' names unknown tag"):
        _sides(_strip(), ["b & ambient", "c & ambient"])


def test_sides_need_the_mesh_dictionary():
    with pytest.raises(ValueError, match="not a TaggedMesh"):
        mic.load_mesh(TaggedMesh.from_mesh(_strip()), sides=["b & ambient"])


def test_background_is_ambient_or_overlays_alone():
    block = {"connectivity": np.zeros((5, 3), dtype=np.int64), "attributes": {"tags": {
        "labels": ["ambient", "a", "box"], "overlays": ["box"],
        "values": np.array([[1, 0, 0], [1, 0, 1], [0, 0, 1], [0, 1, 0], [0, 1, 1]])}}}
    background, body = mic._background_and_body(block)
    assert background.tolist() == [True, True, True, False, False]
    assert body.tolist() == [False, False, False, True, True]


def test_minimum_separation_refuses_a_side_not_between_a_body_and_the_background():
    p = spec.validate(spec.load_spec("minimum_separation"),
                      {"input": "m", "sep": 0.5, "scale": 1.0,
                       "collision_pairs": [["b & ambient", "a & b"]]})
    with pytest.raises(ValueError, match=r"side 2 \('a & b'\): 2 of 2 faces"):
        ms._inputs(p, _strip())
