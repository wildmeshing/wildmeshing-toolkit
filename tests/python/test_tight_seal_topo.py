"""tight_seal_topo: tag sets of two or more expressions.

A tag set's holes are the largest connected sets (through edges in 2D, faces in 3D) of the cells
in none of its regions. A hole is filled if it does not touch the mesh boundary and is next to
every region of the set; it is then next to those alone, as another tag's cells are part of it.
Each cell joins the nearest region (the march of tight_seal_geom's fill).

Needs the wildmeshing bindings; no external data."""
import numpy as np
import pytest

import wildmeshing as wm
from test_tight_seal_geom import (TAGS, _area, _cells, _components_and_euler, _four_bodies,
                                  _grid_mesh, _grid_mesh_3d, _measure, _tagged)


def _seal(mesh, *tag_sets):
    outputs, _ = wm.simwild({"operation": "tight_seal_topo", "input": ["m"],
                             "tight_seal_tag_sets": [list(s) for s in tag_sets]}, {"m": mesh})
    return outputs["mesh"]


def _unchanged(out, mesh, tags):
    for tag in tags:
        assert _measure(out, tag) == pytest.approx(_measure(mesh, tag)), tag


def _gap_between_two(dim=2):
    """Body a (2 < x < 4) and body b, a C opening onto it, enclose a hole (4 < x < 6, 3 < y < 5);
    body c (9 < x < 10) lies apart. Ambient around all three."""
    def tag_of(x, y):
        if not 2 < y < 6:
            return None
        if 2 < x < 4:
            return "a"
        if 4 < x < 7 and not (x < 6 and 3 < y < 5):
            return "b"
        return "c" if 9 < x < 10 else None
    return _grid_mesh(12, 8, tag_of)


def _cavity_3d():
    """A hollow cube (2 < x, y, z < 6 without 3 < x, y, z < 5) of four walls: a (x < 3), b
    (x > 5), c (y < 3 or y > 5) and d (z < 3 or z > 5), each wall over the ones after it. The
    cavity is next to all four."""
    def tag_of(x, y, z):
        if not all(2 < t < 6 for t in (x, y, z)) or all(3 < t < 5 for t in (x, y, z)):
            return None
        if x < 3:
            return "a"
        if x > 5:
            return "b"
        return "c" if y < 3 or y > 5 else "d"
    return _grid_mesh_3d(8, 8, 8, tag_of)


def test_a_set_of_one_is_refused():
    # the holes next to one region alone are fill_holes_topo's
    with pytest.raises(Exception):
        _seal(_four_bodies(), ["a"])


def test_overlapping_regions_of_a_set_throw():
    # one cell of a also in b: refused before anything is filled, pointing to resolve_overlaps
    mesh = _four_bodies()
    tags = mesh["cells"]["triangle"]["attributes"]["tags"]
    labels = list(tags["labels"])
    cell = int(np.flatnonzero(tags["values"][:, labels.index("a")])[0])
    tags["values"][cell, labels.index("b")] = 1
    with pytest.raises(Exception, match="overlap.*resolve_overlaps"):
        _seal(mesh, TAGS)
    _seal(mesh, ["c", "d"])  # a set without both is not refused


def test_a_hole_next_to_four_regions_is_filled_by_the_four():
    mesh = _four_bodies()
    out = _seal(mesh, TAGS)
    # the whole hole goes, each side of it to the bar beside it
    for tag in TAGS:
        assert _area(out, tag) == pytest.approx(_area(mesh, tag) + 1)
        assert _components_and_euler(_cells(out, tag)) == (1, 1)


def test_a_set_leaving_out_a_region_next_to_the_hole_fills_nothing():
    # bar d is then part of the hole, which reaches the ambient around the bars and the boundary
    mesh = _four_bodies()
    _unchanged(_seal(mesh, ["a", "b", "c"]), mesh, TAGS)


def test_a_hole_is_filled_by_the_set_it_is_next_to():
    mesh = _gap_between_two()
    out = _seal(mesh, ["a", "b"])
    gained = sum(_area(out, t) - _area(mesh, t) for t in ["a", "b"])
    assert gained == pytest.approx(4)  # the hole, 2 x 2
    assert _area(out, "a") > _area(mesh, "a") and _area(out, "b") > _area(mesh, "b")
    _unchanged(out, mesh, ["c"])


@pytest.mark.parametrize("tag_set", [["a", "b", "c"], ["a", "c"]])
def test_a_hole_not_next_to_every_region_of_the_set_is_left(tag_set):
    # with c, which the hole is not next to; without b, whose cells are then part of the hole,
    # which reaches the boundary through the ambient around b
    mesh = _gap_between_two()
    _unchanged(_seal(mesh, tag_set), mesh, ["a", "b", "c"])


def test_a_cavity_next_to_four_regions_is_filled_by_the_nearest_3d():
    mesh = _cavity_3d()
    walls = ["a", "b", "c", "d"]
    out = _seal(mesh, walls)
    gained = sum(_measure(out, t) - _measure(mesh, t) for t in walls)
    assert gained == pytest.approx(8)  # the cavity, 2 x 2 x 2
    # in the cavity the distances to the walls are x - 3, 5 - x, the nearer of y - 3 and 5 - y,
    # and the nearer of z - 3 and 5 - z: every tet there takes the wall nearest all its corners
    lo, hi = 3 - 1e-12, 5 + 1e-12
    for tag in walls:
        corners = _tagged(out, tag)
        inside = np.all((corners >= lo) & (corners <= hi), axis=(1, 2))
        assert inside.sum() > 0, tag
        x, y, z = (corners[inside][:, :, k] for k in range(3))
        d = {"a": x - 3, "b": 5 - x, "c": np.minimum(y - 3, 5 - y), "d": np.minimum(z - 3, 5 - z)}
        for other in walls:
            if other != tag:
                assert np.all(d[tag] <= d[other] + 1e-9), (tag, other)


def test_a_cavity_with_a_wall_left_out_is_left_3d():
    # wall d is then part of the cavity, which reaches the ambient above and below the cube
    mesh = _cavity_3d()
    _unchanged(_seal(mesh, ["a", "b", "c"]), mesh, ["a", "b", "c", "d"])
