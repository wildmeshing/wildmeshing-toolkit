"""Laplacian smoothing: one surface (2D: curve) smoothed, the rest of the tracked structure held.

Tier 2, end to end through PolyFEM_bin (needs POLYFEM_BIN): fair a staircase tag_0/ambient
interface (2D) and verify roughness drops while the mesh stays valid; the same smoothing in
process (smooth) against PolyFEM_bin. In process (a wildmeshing built with WMTK_WITH_POLYFEM):
which vertices stay and which move, the selection's checks, the options' checks, the report."""
from itertools import permutations

import numpy as np
import pytest

import wildmeshing as wm
from wildmeshing.polyfem_ops.laplacian_smoothing import (MATERIAL_DEFAULTS, _validated,
                                                       laplacian_smoothing, problem, smooth)
from wildmeshing.polyfem_ops.surface_selection import select_surface

from conftest import needs_in_process, needs_polyfem
from geo import (interface_polyline_2d, polyline_length, roughness_2d,
                 signed_volumes)

SEL = "tag_0 & ambient"


def soft(mesh, factor=1e-3):
    """`materials` that make every class of the mesh `factor` times as stiff as the defaults:
    at 1e-3, the Laplacian (weight 1) weighs against the elastic energy as the old
    weight_laplacian 1e3 did."""
    block = next(b for kind, b in mesh["cells"].items() if kind in ("triangle", "tetrahedron"))
    tags = block["attributes"]["tags"]
    labels, values = list(tags["labels"]), np.asarray(tags["values"]) != 0
    ambient = values[:, labels.index("ambient")] if "ambient" in labels else np.zeros(
        len(values), dtype=bool)
    names = " | ".join(label for label in labels if label != "ambient")
    entries = []
    if (~ambient).any():
        entries.append({"selection": f"({names}) & !ambient" if "ambient" in labels else names,
                        "E": MATERIAL_DEFAULTS["body"]["E"] * factor,
                        "nu": MATERIAL_DEFAULTS["body"]["nu"]})
    if ambient.any():
        entries.append({"selection": "ambient", "E": MATERIAL_DEFAULTS["ambient"]["E"] * factor,
                        "nu": MATERIAL_DEFAULTS["ambient"]["nu"]})
    return entries


# Both PolyFEM_bin fixtures (jagged2d, boxes3d) have body cells and background cells.
OPTIONS = {
    "selection": "tag_0 & ambient",
    "use_laplacian": True,
    "normalize_penalties": True,
    "scale": 1e-3,
    "materials": [{"selection": "!ambient", "E": MATERIAL_DEFAULTS["body"]["E"] * 1e-3,
                   "nu": MATERIAL_DEFAULTS["body"]["nu"]},
                  {"selection": "ambient", "E": MATERIAL_DEFAULTS["ambient"]["E"] * 1e-3,
                   "nu": MATERIAL_DEFAULTS["ambient"]["nu"]}],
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

    # 3. The interface stayed in place: same topology, bounded motion.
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
    out, report = smooth({"input": "m", "selection": "left & right", "materials": soft(mesh)},
                         {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["frozen"]].max() == 0 and d[surface["outer"]].max() == 0
    assert d[surface["free"]].max() > 1e-3
    assert report["selected"] == len(surface["simplices"]) and report["free"] == len(surface["free"])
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
    out, _ = smooth({"input": "m", "selection": "left & right", "materials": soft(mesh)},
                    {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["frozen"]].max() == 0 and d[crossing].max() > 0


def test_an_empty_selection_smooths_every_interface_and_holds_its_junctions():
    """An empty selection: every edge between cells of different tags; where three or more meet
    (the seam's ends on the bar's edges, the band's corners on the seam) the curve is no disk:
    held."""
    mesh = grid_2d(14, 8, lambda x, y: bar(x, y, crossing=True))
    surface = select_surface(mesh, "")
    degree = np.bincount(surface["simplices"].reshape(-1), minlength=len(mesh["V"]))
    assert set(surface["free"].tolist()) == set(np.flatnonzero(degree == 2).tolist()) - set(
        surface["outer"].tolist())
    assert set(np.flatnonzero(degree >= 3).tolist()) <= set(surface["frozen"].tolist())


@needs_in_process
def test_no_selection_given_smooths_every_interface():
    mesh = grid_2d(14, 8, lambda x, y: bar(x, y, crossing=True))
    surface = select_surface(mesh, "")
    out, report = smooth({"input": "m", "materials": soft(mesh)}, {"m": mesh})
    assert report["selected"] == len(surface["simplices"]) and report["free"] == len(surface["free"])
    d = moved(mesh, out)
    assert d[surface["frozen"]].max() == 0 and d[surface["free"]].max() > 0


def test_what_codimension_1_cannot_smooth_is_ignored_with_a_warning():
    """What the selection holds on off its surface (regions touching at a vertex or along an
    edge only) is ignored, counted, warned about and held; a selection naming no tag of the
    mesh, holding on nothing, or leaving nothing to smooth: refused."""
    def pinch_beside_interface(x, y):
        # a and b share the edges on x = 3 (1 < y < 3); a second part of a touches b at (5, 3)
        if 1 < x < 3 and 1 < y < 3 or 5 < x < 6 and 3 < y < 4:
            return ("a",)
        return ("b",) if 3 < x < 5 and 1 < y < 3 else ()
    with pytest.warns(UserWarning, match="1 vertices off what codimension 1 smooths"):
        surface = select_surface(grid_2d(7, 5, pinch_beside_interface), "a & b")
    assert surface["ignored_vertices"] == 1 and surface["ignored_edges"] == 0
    assert 3 * 8 + 5 in set(surface["frozen"].tolist())  # the pinch, (5, 3): held
    assert surface["free"].tolist() == [2 * 8 + 3]  # (3, 2): the shared edges' middle

    def pinch(x, y):
        if 2 < x < 4 and 2 < y < 4:
            return ("a",)
        return ("b",) if 4 < x < 6 and 4 < y < 6 else ()
    with pytest.warns(UserWarning):
        with pytest.raises(ValueError, match="holds on no edge between two cells"):
            select_surface(grid_2d(8, 8, pinch), "a & b")

    def edge_only(x, y, z):
        if not 1 < z < 2:
            return None
        if 1 < x < 2 and 1 < y < 2:
            return "a"
        return "b" if 2 < x < 3 and 2 < y < 3 else None
    with pytest.warns(UserWarning, match="1 edges and 0 vertices"):
        with pytest.raises(ValueError, match="codimension_2 smooths those"):
            select_surface(grid_3d(4, 4, 3, edge_only), "a & b")
    with pytest.raises(ValueError, match="leaves no vertex to smooth"):  # a single edge
        select_surface(grid_3d(4, 4, 3, edge_only), "a & b", codimension=2)
    mesh = grid_2d(14, 8, bar)
    with pytest.raises(ValueError, match="unknown tag"):
        select_surface(mesh, "left & nope")
    with pytest.raises(ValueError, match="holds on no edge or vertex"):
        select_surface(mesh, "left & !left")


def test_codimension_2_needs_a_3d_mesh():
    with pytest.raises(ValueError, match="3D mesh"):
        select_surface(grid_2d(14, 8, bar), "left & right", codimension=2)


def two_boxes(x, y, z):
    """a (1 < x < 3) and b (3 < x < 5), both 1 < y, z < 3, in ambient: a square wall between
    them, on x = 3."""
    if not (1 < y < 3 and 1 < z < 3):
        return None
    return "a" if 1 < x < 3 else "b" if 3 < x < 5 else None


def stepped_junction(x, y, z):
    """a (x < 2) and b (x > 2) under c, between z = 1 and z = 3, c stepping up from y > 2 to
    y > 3 at z = 2: the curve where all three meet runs (2,2,1) (2,2,2) (2,3,2) (2,3,3)."""
    if not 1 < z < 3:
        return None
    if y > (2 if z < 2 else 3):
        return "c"
    return "a" if x < 2 else "b"


def at_points(mesh, points):
    V = np.asarray(mesh["V"])
    index = {tuple(int(c) for c in v): i for i, v in enumerate(V)}
    return {index[p] for p in points}


@needs_in_process
def test_codimension_2_smooths_the_boundary_of_an_open_surface_and_holds_the_rest():
    mesh = grid_3d(6, 4, 4, two_boxes)
    surface = select_surface(mesh, "a & b", codimension=2)
    rim = {(3, y, z) for y in (1, 2, 3) for z in (1, 2, 3)} - {(3, 2, 2)}
    assert surface["simplices"].shape == (8, 2)
    assert set(surface["free"].tolist()) == at_points(mesh, rim)
    assert at_points(mesh, [(3, 2, 2)]) <= set(surface["frozen"].tolist())  # the wall's middle
    options = {"input": "m", "selection": "a & b", "smooth_dimension": "codimension_2",
               "materials": soft(mesh)}
    out, report = smooth(options, {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["free"]].max() > 1e-3 and d[surface["frozen"]].max() == 0
    assert report["selected"] == 8 and report["free"] == 8


@needs_in_process
def test_codimension_2_smooths_a_curve_on_no_face():
    mesh = grid_3d(4, 4, 4, stepped_junction)
    with pytest.warns(UserWarning, match="3 edges and 0 vertices"):
        with pytest.raises(ValueError, match="codimension_2 smooths those"):
            select_surface(mesh, "a & b & c")
    surface = select_surface(mesh, "a & b & c", codimension=2)
    assert surface["simplices"].shape == (3, 2)
    assert set(surface["free"].tolist()) == at_points(mesh, [(2, 2, 2), (2, 3, 2)])
    assert at_points(mesh, [(2, 2, 1), (2, 3, 3)]) <= set(surface["frozen"].tolist())  # its ends
    out, _ = smooth({"input": "m", "selection": "a & b & c", "smooth_dimension": "codimension_2",
                     "materials": soft(mesh)}, {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["free"]].min() > 1e-3 and d[surface["frozen"]].max() == 0


def test_codimension_2_refuses_a_closed_surface_with_no_curve():
    # the two boxes' skins and their wall: three faces on every edge of the wall's rim, no
    # boundary, no curve off them
    with pytest.raises(ValueError, match="no curve for codimension_2"):
        select_surface(grid_3d(6, 4, 4, two_boxes), "a | b", codimension=2)


def test_free_selection_frees_only_what_the_selection_holds():
    """free_selection frees the held vertices whose labels satisfy it and nothing else: the
    seam's free vertices stay as they were, the mesh boundary stays fixed (warned about), and a
    free_selection that frees nothing is refused, as one naming an unknown tag is."""
    mesh = grid_2d(14, 8, bar)
    before = select_surface(mesh, "left & right")
    assert before["freed"].size == 0
    with pytest.warns(UserWarning, match="on the mesh boundary: they stay fixed"):
        surface = select_surface(mesh, "left & right", free_selection="ambient")
    held, freed = set(before["frozen"].tolist()), set(surface["freed"].tolist())
    ends = set(before["vertices"].tolist()) - set(before["free"].tolist())
    assert ends <= freed <= held  # the seam's ends, on the bar's edges, among them
    assert set(surface["frozen"].tolist()) == held - freed
    assert surface["free"].tolist() == before["free"].tolist()
    with pytest.raises(ValueError, match="free_selection 'left & !right & !ambient' frees no "
                                         "vertex"):
        select_surface(mesh, "left & right", free_selection="left & !right & !ambient")
    with pytest.raises(ValueError, match="free_selection 'nope' names unknown tag"):
        select_surface(mesh, "left & right", free_selection="nope")


def test_free_selection_frees_a_surface_codimension_2_holds():
    mesh = grid_3d(6, 4, 4, two_boxes)
    surface = select_surface(mesh, "a & b", codimension=2, free_selection="a & b")
    assert at_points(mesh, [(3, 2, 2)]) <= set(surface["freed"].tolist())  # the wall's middle
    assert not set(surface["freed"].tolist()) & set(surface["free"].tolist())


@needs_in_process
def test_freed_vertices_move_with_no_laplacian_row_of_their_own():
    """free_selection "left & right" frees the seam's two ends (on the bar's edges, held by the
    selection): they move, though the Laplacian has no row for them; the bar's outline stays."""
    mesh = grid_2d(14, 8, bar)
    surface = select_surface(mesh, "left & right", free_selection="left & right")
    ends = sorted(set(surface["vertices"].tolist()) - set(surface["free"].tolist()))
    assert surface["freed"].tolist() == ends
    out, report = smooth({"input": "m", "selection": "left & right",
                          "free_selection": "left & right", "materials": soft(mesh)}, {"m": mesh})
    d = moved(mesh, out)
    assert d[ends].min() > 1e-3
    assert d[surface["frozen"]].max() == 0 and d[surface["outer"]].max() == 0
    assert report["freed"] == 2 and report["free"] == len(surface["free"])


def test_the_curve_energy_is_normalized_like_the_surface_one():
    """The curve's Laplacian (here the wall's rim: eight unit edges) has Frobenius norm 1, as the
    surface's has; it is the only soft term, at weight 1."""
    p = _validated({"input": "m", "selection": "a & b", "smooth_dimension": "codimension_2"})
    sim_json, resources, _, _, info, _ = problem(p, grid_3d(6, 4, 4, two_boxes))
    lap = resources["interface_constraint_laplacian.hdf5/A_triplets/values"]
    assert np.isclose((lap ** 2).sum(), 1)
    assert not any(k.startswith("interface_constraint.hdf5/") for k in resources)
    assert [soft["weight"] for soft in sim_json["constraints"]["soft"]] == [1.0]
    assert info["selected"] == 8 and info["ignored_edges"] == 0 and info["ignored_vertices"] == 0


@needs_in_process
def test_the_options_are_checked_together():
    mesh = grid_2d(14, 8, bar)
    for options, message in [
            ({"selection": "left & right", "materials": [{"selection": "left", "E": 0.0,
                                                          "nu": 0.3}]}, "E 0.0 is not above 0"),
            ({"selection": "left & right", "weight_fitting": 1.0}, "unknown parameter"),
            ({"selection": "left & right", "weight_laplacian": 1.0}, "unknown parameter"),
            ({"select_all": True}, "unknown parameter"),
            ({"interfaces": ["left"]}, "unknown parameter"),
            ({"selection": "left & right", "smooth_dimension": "curve"}, "not in")]:
        with pytest.raises(ValueError, match=message):
            smooth(dict(options, input="m"), {"m": mesh})


@needs_in_process
def test_the_report_says_why_polyfem_stopped_and_the_cap_can_throw():
    mesh = grid_2d(14, 8, bar)
    capped = {"input": "m", "selection": "left & right", "materials": soft(mesh),
              "max_nl_iterations": 1}
    _, report = smooth(capped, {"m": mesh})
    assert report["stop_reason"] == "Iteration limit reached" and report["iterations"] == 1
    with pytest.raises(RuntimeError, match=r"stopped at max_nl_iterations \(1\)"):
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
