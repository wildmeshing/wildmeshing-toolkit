"""Laplacian smoothing: one surface (2D: curve) smoothed, the rest of the tracked structure held.

Tier 2, end to end through PolyFEM_bin (needs POLYFEM_BIN): fair a staircase tag_0/ambient
interface (2D) and verify roughness drops while the mesh stays valid; the same smoothing in
process (smooth) against PolyFEM_bin. In process (a wildmeshing built with WMTK_WITH_POLYFEM):
which vertices stay and which move, the selection's checks, the options' checks, the report."""
from itertools import permutations

import numpy as np
import pytest

import wildmeshing as wm
from wildmeshing.polyfem_ops.laplacian_smoothing import laplacian_smoothing, smooth
from wildmeshing.polyfem_ops.surface_selection import select_surface

from conftest import needs_in_process, needs_polyfem
from geo import (interface_polyline_2d, polyline_length, roughness_2d,
                 signed_volumes)

SEL = {"region": "tag_0", "filter": "ambient"}
OPTIONS = {
    "selection": "tag_0 & ambient",
    "use_fitting": True,
    "weight_fitting": 1.0,
    "use_laplacian": True,
    "weight_laplacian": 1e3,
    "normalize_penalties": True,
    "scale": 1e-3,
}


@needs_polyfem
def test_smoothing_reduces_interface_roughness(jagged2d, tmp_path):
    coords0, edges0 = interface_polyline_2d(jagged2d, SEL)
    rough0 = roughness_2d(coords0, edges0)
    len0 = polyline_length(coords0, edges0)
    assert rough0 > np.pi, "fixture should start visibly jagged"

    out_msh = tmp_path / "smooth" / "smoothed.msh"
    laplacian_smoothing(dict(OPTIONS, input=str(jagged2d), output=str(out_msh.with_suffix(""))))

    assert out_msh.exists()

    coords1, edges1 = interface_polyline_2d(out_msh, SEL)
    rough1 = roughness_2d(coords1, edges1)
    len1 = polyline_length(coords1, edges1)

    # 1. The staircase got measurably straighter and shorter.
    assert rough1 < 0.7 * rough0, f"roughness {rough0:.3f} -> {rough1:.3f}"
    assert len1 < len0

    # 2. Nothing inverted.
    a0 = signed_volumes(jagged2d)
    a1 = signed_volumes(out_msh)
    assert np.all(np.sign(a1) == np.sign(a0))

    # 3. Fitting kept the interface anchored: same topology, bounded motion.
    assert edges1.shape == edges0.shape
    moved = np.linalg.norm(coords1 - coords0, axis=1)
    assert moved.max() < 2.0, f"max node displacement {moved.max():.2f}"


@needs_in_process
@needs_polyfem
@pytest.mark.parametrize("fixture", ["jagged2d", "boxes3d"])
def test_smooth_in_process_matches_polyfem_bin(fixture, request, tmp_path, monkeypatch):
    """smooth() on the mesh dictionary moves the vertices as laplacian_smoothing()
    moves them through PolyFEM_bin, and writes no files."""
    msh = request.getfixturevalue(fixture)
    out_msh = tmp_path / "file" / "smoothed.msh"
    laplacian_smoothing(dict(OPTIONS, input=str(msh), output=str(out_msh.with_suffix(""))))

    memory = tmp_path / "memory"
    memory.mkdir()
    monkeypatch.chdir(memory)
    mesh = wm.read_mesh(msh)
    meshes, report = smooth(dict(OPTIONS, input="m"), {"m": mesh})
    assert list(memory.iterdir()) == []

    smoothed = meshes["mesh"]
    file_V = wm.read_mesh(out_msh)["V"]
    assert report["max_displacement"] > 0.1      # mesh units: it did smooth
    np.testing.assert_allclose(smoothed["V"], file_V, rtol=0, atol=1e-9)
    for cell, block in mesh["cells"].items():    # all but the vertices as they were
        np.testing.assert_array_equal(smoothed["cells"][cell]["connectivity"], block["connectivity"])


def grid_2d(nx, ny, tags_of):
    """[0, nx] x [0, ny] in unit squares, each cut in two along a diagonal that alternates from
    square to square. tags_of(x, y), at a triangle's centroid, gives its tags (a tuple; empty:
    ambient)."""
    ids = np.arange((nx + 1) * (ny + 1)).reshape(ny + 1, nx + 1)
    V = np.array([(i, j, 0) for j in range(ny + 1) for i in range(nx + 1)], dtype=float)
    tris = []
    for j in range(ny):
        for i in range(nx):
            a, b, c, d = ids[j, i], ids[j, i + 1], ids[j + 1, i + 1], ids[j + 1, i]
            tris += [(a, b, c), (a, c, d)] if (i + j) % 2 == 0 else [(a, b, d), (b, c, d)]
    tris = np.array(tris, dtype=np.int64)
    names = [tuple(tags_of(*c)) for c in V[tris][:, :, :2].mean(axis=1).tolist()]
    labels = ["ambient"] + sorted({t for row in names for t in row})
    values = np.zeros((len(tris), len(labels)), dtype=np.uint8)
    for f, row in enumerate(names):
        for t in row or ("ambient",):
            values[f, labels.index(t)] = 1
    return {"V": V, "cells": {"triangle": {
        "connectivity": tris, "attributes": {"tags": {"values": values, "labels": labels}}}}}


def grid_3d(nx, ny, nz, tag_of):
    """[0, nx] x [0, ny] x [0, nz] in unit cubes, six tets each around its diagonal, positively
    oriented; tag_of(x, y, z), at a tet's centroid, gives its tag or None (ambient)."""
    ids = np.arange((nx + 1) * (ny + 1) * (nz + 1)).reshape(nz + 1, ny + 1, nx + 1)
    V = np.array([(i, j, k) for k in range(nz + 1) for j in range(ny + 1) for i in range(nx + 1)],
                 dtype=float)
    tets = []
    for k in range(nz):
        for j in range(ny):
            for i in range(nx):
                for axes in permutations(range(3)):
                    corner, tet = [0, 0, 0], [ids[k, j, i]]
                    for axis in axes:
                        corner[axis] = 1
                        tet.append(ids[k + corner[2], j + corner[1], i + corner[0]])
                    tets.append(tet)
    tets = np.array(tets, dtype=np.int64)
    P = V[tets]
    negative = np.einsum("ij,ij->i", np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]),
                         P[:, 3] - P[:, 0]) < 0
    tets[negative, 2], tets[negative, 3] = tets[negative, 3].copy(), tets[negative, 2].copy()
    names = [tag_of(*c) for c in V[tets].mean(axis=1).tolist()]
    labels = ["ambient"] + sorted({t for t in names if t})
    values = np.zeros((len(tets), len(labels)), dtype=np.uint8)
    for t, name in enumerate(names):
        values[t, labels.index(name or "ambient")] = 1
    return {"V": V, "cells": {"tetrahedron": {
        "connectivity": tets, "attributes": {"tags": {"values": values, "labels": labels}}}}}


def bar(x, y, crossing=False):
    """A bar (2 < x < 12, 2 < y < 6) of left and right, meeting at a staircase seam (x = 7 on
    even rows, 8 on odd ones); with `crossing`, a band c (3 < y < 4) laid over it, across the
    seam: its cells are c and left or right."""
    if not (2 < x < 12 and 2 < y < 6):
        return ()
    side = "left" if x < 7 + int(y) % 2 else "right"
    return (side, "c") if crossing and 3 < y < 4 else (side,)


def moved(mesh, out):
    return np.linalg.norm(np.asarray(out["mesh"]["V"]) - np.asarray(mesh["V"]), axis=1)


@needs_in_process
def test_the_surface_moves_and_everything_held_stays():
    """The seam's free vertices move; every other region boundary, the seam's two ends (on
    the bar's edges) and the mesh boundary stay exactly where they were."""
    mesh = grid_2d(14, 8, bar)
    surface = select_surface(mesh, "left & right")
    ends = sorted(set(surface["vertices"].tolist()) - set(surface["free"].tolist()))
    assert len(ends) == 2 and {mesh["V"][v][1] for v in ends} == {2.0, 6.0}
    out, report = smooth({"input": "m", "selection": "left & right", "weight_laplacian": 1e3},
                         {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["frozen"]].max() == 0 and d[surface["outer"]].max() == 0
    assert d[surface["free"]].max() > 1e-3
    assert report["selected"] == len(surface["faces"]) and report["free"] == len(surface["free"])
    assert report["frozen"] == len(surface["frozen"])
    assert report["stop_reason"] != "unknown" and report["iterations"] > 0


@needs_in_process
def test_where_another_boundary_crosses_the_surface_it_stays_free():
    """A band laid over the seam crosses it: where its edges (y = 3, 4) meet the seam, the
    vertices are the seam's own, two seam edges around each, so they are free, while the rest of
    the band's boundary is held. (The staircase steps sideways on those lines: two seam vertices
    on each.)"""
    mesh = grid_2d(14, 8, lambda x, y: bar(x, y, crossing=True))
    surface = select_surface(mesh, "left & right")
    V = np.asarray(mesh["V"])
    crossing = [v for v in surface["vertices"] if V[v][1] in (3.0, 4.0)]
    assert len(crossing) == 4 and set(crossing) <= set(surface["free"].tolist())
    band_edge = [v for v in surface["frozen"] if V[v][1] in (3.0, 4.0) and 2 < V[v][0] < 12]
    assert band_edge  # the band's boundary off the seam: held
    out, _ = smooth({"input": "m", "selection": "left & right", "weight_laplacian": 1e3},
                    {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["frozen"]].max() == 0 and d[crossing].max() > 0


def test_an_empty_selection_smooths_every_interface_and_holds_its_junctions():
    """An empty selection: every edge between cells of different tags; where three or more meet
    (the seam's ends on the bar's edges, the band's corners on the seam) the curve is no disk:
    held."""
    mesh = grid_2d(14, 8, lambda x, y: bar(x, y, crossing=True))
    surface = select_surface(mesh, "")
    degree = np.bincount(surface["faces"].reshape(-1), minlength=len(mesh["V"]))
    assert set(surface["free"].tolist()) == set(np.flatnonzero(degree == 2).tolist()) - set(
        surface["outer"].tolist())
    assert set(np.flatnonzero(degree >= 3).tolist()) <= set(surface["frozen"].tolist())


@needs_in_process
def test_no_selection_given_smooths_every_interface():
    mesh = grid_2d(14, 8, lambda x, y: bar(x, y, crossing=True))
    surface = select_surface(mesh, "")
    out, report = smooth({"input": "m", "weight_laplacian": 1e3}, {"m": mesh})
    assert report["selected"] == len(surface["faces"]) and report["free"] == len(surface["free"])
    d = moved(mesh, out)
    assert d[surface["frozen"]].max() == 0 and d[surface["free"]].max() > 0


def test_a_selection_must_be_a_pure_surface():
    """Two regions touching at a vertex only (2D), along an edge only (3D): refused, pointing to
    the tight seals; a selection naming no tag of the mesh, or holding on nothing: refused."""
    def pinch(x, y):
        if 2 < x < 4 and 2 < y < 4:
            return ("a",)
        return ("b",) if 4 < x < 6 and 4 < y < 6 else ()
    with pytest.raises(ValueError, match="no pure surface.*tight_seal"):
        select_surface(grid_2d(8, 8, pinch), "a & b")

    def edge_only(x, y, z):
        if not 1 < z < 2:
            return None
        if 1 < x < 2 and 1 < y < 2:
            return "a"
        return "b" if 2 < x < 3 and 2 < y < 3 else None
    with pytest.raises(ValueError, match="1 edges and 2 vertices.*tight_seal"):
        select_surface(grid_3d(4, 4, 3, edge_only), "a & b")
    mesh = grid_2d(14, 8, bar)
    with pytest.raises(ValueError, match="unknown tag"):
        select_surface(mesh, "left & nope")
    with pytest.raises(ValueError, match="holds on no edge"):
        select_surface(mesh, "left & !left")


@needs_in_process
def test_the_options_are_checked_together():
    mesh = grid_2d(14, 8, bar)
    for options, message in [
            ({"selection": "left & right", "weight_fitting": 0.0}, "weight_fitting above 0"),
            ({"select_all": True}, "unknown parameter"),
            ({"interfaces": ["left"]}, "unknown parameter")]:
        with pytest.raises(ValueError, match=message):
            smooth(dict(options, input="m"), {"m": mesh})


@needs_in_process
def test_the_report_says_why_polyfem_stopped_and_the_cap_can_throw():
    mesh = grid_2d(14, 8, bar)
    capped = {"input": "m", "selection": "left & right", "weight_laplacian": 1e3,
              "max_iterations": 1}
    _, report = smooth(capped, {"m": mesh})
    assert report["stop_reason"] == "Iteration limit reached" and report["iterations"] == 1
    with pytest.raises(RuntimeError, match="stopped at max_iterations"):
        smooth(dict(capped, throw_on_nonconvergence=True), {"m": mesh})


@needs_in_process
def test_a_closed_surface_in_3d_is_free_and_the_other_body_stays(boxes3d):
    """tag_0's skin, a closed surface: every vertex of it free; tag_1's skin held."""
    mesh = wm.read_mesh(boxes3d)
    surface = select_surface(mesh, "tag_0 & ambient")
    assert set(surface["free"].tolist()) == set(surface["vertices"].tolist())
    out, report = smooth({"input": "m", "selection": "tag_0 & ambient"}, {"m": mesh})
    d = moved(mesh, out)
    assert len(surface["frozen"]) > 0 and d[surface["frozen"]].max() == 0
    assert d[surface["free"]].max() > 0 and report["free"] == len(surface["vertices"])
