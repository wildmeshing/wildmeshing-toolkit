"""Laplacian smoothing: one surface (2D: curve) smoothed, the rest of the tracked structure held.

The surface terms on their own (surface_terms, cut_sheets, gradient_operator): on a regular polygon
the fitting, bilaplacian and Laplacian energies are exact and do not depend on the units; a plane
costs the bilaplacian nothing, up to its boundary, which holds the surface's tangent there, each
sheet's its own; a plane is where the Laplacian is stationary with its boundary pinned; the
per-element gradients give the cotangent Laplacian exactly, negative weights included. In process (a wildmeshing built with WMTK_WITH_POLYFEM), the
solve in both smoothing modes: PolyFEM starts from AMIPS (by cell volume, either use_rest_pose)
plus the surface terms, a staircase interface gets straighter with every cell valid, which
vertices stay and which move, the selection's checks, the options' checks, the report."""
import re
from itertools import permutations

import numpy as np
import pytest
import scipy.sparse as sp
from scipy.sparse.linalg import spsolve

import wildmeshing as wm
from wildmeshing.polyfem_ops.constraints import get_stiffness_matrix
from wildmeshing.polyfem_ops.laplacian_smoothing import (_validated, cut_sheets,
                                                       gradient_operator, problem, smooth,
                                                       surface_terms)
from wildmeshing.polyfem_ops.surface_selection import select_surface

from conftest import needs_in_process
from geo import (interface_polyline_2d, polyline_length, roughness_2d,
                 signed_volumes)

SEL = "tag_0 & ambient"


def _polygon(n, r):
    """A regular n-gon on the circle of radius r, closed: (X (n, 2), edges (n, 2))."""
    a = 2 * np.pi * np.arange(n) / n
    return (r * np.stack([np.cos(a), np.sin(a)], axis=1),
            np.array([(i, (i + 1) % n) for i in range(n)], dtype=np.int64))


def _matrix(term):
    """A soft constraint's A (surface_terms' dictionary), sparse."""
    return sp.coo_matrix((term["A_triplets/values"],
                          (term["A_triplets/rows"], term["A_triplets/cols"])),
                         shape=tuple(term["A_triplets/shape"])).tocsr()


def _energy(term, u):
    """1/2 ||A u - b||^2 of a soft constraint at the displacements u (solver units), one row per
    vertex id."""
    r = _matrix(term) @ u[term["local2global"]] - term["b"]
    return 0.5 * float((r ** 2).sum())


def test_the_surface_terms_of_a_regular_polygon_are_exact():
    # A regular n-gon of radius r: C X = -M X / r^2 exactly (1/length weights, half the incident
    # edges as mass). Scaled to lam X, the fitting costs (lam - 1)^2 r^2 / (2 t) and the
    # bilaplacian lam^2 t / (2 r^2), whatever the solver units; |S| is the perimeter.
    n, r, t, scale = 32, 2.0, 0.7, 1e-3
    X, edges = _polygon(n, r)
    every = np.arange(n)
    fitting, bilaplacian, area = surface_terms(X, edges, every, every, t, scale)
    assert area == pytest.approx(2 * n * r * np.sin(np.pi / n), rel=1e-12)
    for lam in (1.0, 0.8, 1.3):
        u = (lam - 1) * X * scale
        assert _energy(fitting, u) == pytest.approx((lam - 1) ** 2 * r ** 2 / (2 * t), rel=1e-10,
                                                    abs=1e-14)
        assert _energy(bilaplacian, u) == pytest.approx(lam ** 2 * t / (2 * r ** 2), rel=1e-10)


def test_the_surface_terms_do_not_depend_on_the_units():
    # Lengths times c, t times c^2: the same energies for the same change of shape.
    rng = np.random.default_rng(3)
    X, edges = _polygon(24, 1.0)
    X = X + 0.05 * rng.standard_normal(X.shape)
    u = 0.02e-3 * rng.standard_normal(X.shape)
    u[:2] = 0
    free = np.arange(2, 24)
    terms = surface_terms(X, edges, free[1:-1], free, 0.3, 1e-3)[:2]
    terms10 = surface_terms(10 * X, edges, free[1:-1], free, 30.0, 1e-3)[:2]
    np.testing.assert_allclose([_energy(term, 10 * u) for term in terms10],
                               [_energy(term, u) for term in terms], rtol=1e-10)


def _planar_patch(k=7):
    """A tilted, irregular planar patch of (k + 1)^2 vertices: (X, faces, inner), inner the
    vertices off its boundary (moved within the plane)."""
    rng = np.random.default_rng(5)
    u, v = np.meshgrid(np.arange(k + 1.0), np.arange(k + 1.0))
    uv = np.stack([u.ravel(), v.ravel()], axis=1)
    inner = (uv[:, 0] > 0) & (uv[:, 0] < k) & (uv[:, 1] > 0) & (uv[:, 1] < k)
    uv[inner] += 0.25 * rng.uniform(-1, 1, (inner.sum(), 2))
    X = np.stack([uv[:, 0], uv[:, 1], 0.3 * uv[:, 0] - 0.2 * uv[:, 1]], axis=1)
    ids = np.arange((k + 1) ** 2).reshape(k + 1, k + 1)
    faces = np.array([f for j in range(k) for i in range(k)
                      for f in ((ids[j, i], ids[j, i + 1], ids[j + 1, i + 1]),
                                (ids[j, i], ids[j + 1, i + 1], ids[j + 1, i]))], dtype=np.int64)
    return X, faces, inner


def test_a_plane_costs_nothing_up_to_its_boundary():
    # C x + N is 0 at every vertex of a planar patch, the boundary's and its corners' included,
    # and of a straight curve, its ends included: the plane is where the surface terms are 0.
    X, faces, inner = _planar_patch()
    every, zero = np.arange(len(X)), np.zeros_like(X)
    fitting, bilaplacian, _ = surface_terms(X, faces, np.flatnonzero(inner), every, 2.0, 1.0)
    np.testing.assert_allclose(bilaplacian["b"], 0, atol=1e-12)
    assert _energy(fitting, zero) == 0 and _energy(bilaplacian, zero) < 1e-24
    line = np.array([[0.0, 0.0], [1.0, 0.5], [3.0, 1.5], [4.0, 2.0]])
    _, bilaplacian, _ = surface_terms(line, np.array([[0, 1], [2, 1], [2, 3]]), [1, 2],
                                      np.arange(4), 2.0, 1.0)
    np.testing.assert_allclose(bilaplacian["b"], 0, atol=1e-12)


def _cap(n, height):
    """A shallow cap over the unit disk, z = height (1 - r^2), of n rings around its top (vertex
    0): (X, faces, the number of vertices off its boundary, which come first)."""
    X, faces, start = [(0.0, 0.0)], [], [0] + [1 + 3 * k * (k - 1) for k in range(1, n + 1)]
    for k in range(1, n + 1):
        a = 2 * np.pi * np.arange(6 * k) / (6 * k)
        X += (np.stack([np.cos(a), np.sin(a)], axis=1) * k / n).tolist()
        size = max(6 * (k - 1), 1)
        for i in range(6 * k):
            j, after = i * (k - 1) // k, (i + 1) * (k - 1) // k
            p, q = start[k] + i, start[k] + (i + 1) % (6 * k)
            faces.append((start[k - 1] + j % size, p, q))
            if after != j:
                faces.append((start[k - 1] + j % size, q, start[k - 1] + after % size))
    X = np.array(X)
    z = height * (1 - (X ** 2).sum(axis=1))
    return np.concatenate([X, z[:, None]], axis=1), np.array(faces, dtype=np.int64), start[n]


def test_the_bilaplacian_keeps_the_tangent_at_the_boundary():
    # A shallow cap, its boundary's position pinned, the bilaplacian alone (z = 1 - r^2 is where
    # it is least for the position and slope it has at r = 1). With the boundary's rows the cap
    # keeps its height, the better the finer; without them nothing asks for a slope, and it falls
    # flat onto the plane of its boundary.
    def top(n, boundary_rows):
        X, faces, free = _cap(n, 0.03)
        rows = np.arange(len(X) if boundary_rows else free)
        _, term, _ = surface_terms(X, faces, np.arange(free), rows, 1.0, 1.0)
        A = _matrix(term)[:, :free]
        return 1 + spsolve((A.T @ A).tocsc(), A.T @ term["b"][:, 2])[0] / 0.03
    assert 0 < 1 - top(20, True) < 0.6 * (1 - top(10, True)) < 0.06
    assert abs(top(10, False)) < 1e-6


def test_each_sheet_keeps_its_own_tangent():
    # Three half-planes meeting along a line, and two squares touching at a corner: a row per
    # sheet at the shared vertices, each 0 where its own sheet is flat, though the sheets'
    # tangents there differ.
    V = np.array([(0, 0, 0), (0, 1, 0), (0, 2, 0), (1, 0, 0), (1, 1, 0), (1, 2, 0),
                  (-1, 0, 1), (-1, 1, 1), (-1, 2, 1), (0, 0, -1), (0, 1, -1), (0, 2, -1)], float)
    faces = np.array([f for o in (3, 6, 9) for i in (0, 1)
                      for f in ((i, i + 1, o + i), (i + 1, o + i + 1, o + i))])
    cut, vertex = cut_sheets(faces)
    copies = np.bincount(vertex, minlength=len(V))
    assert copies[:3].tolist() == [3, 3, 3] and (copies[3:] == 1).all()
    np.testing.assert_array_equal(vertex[cut], faces)
    _, bilaplacian, _ = surface_terms(V, faces, np.arange(3, 12), np.arange(12), 2.0, 1.0)
    assert bilaplacian["A_triplets/shape"].tolist() == [3 * 3 + 9, 12]
    np.testing.assert_allclose(bilaplacian["b"], 0, atol=1e-12)
    # one with the rows of a vertex left out, as a freed one's
    _, fewer, _ = surface_terms(V, faces, np.arange(3, 12), np.arange(1, 12), 2.0, 1.0)
    assert fewer["A_triplets/shape"].tolist() == [2 * 3 + 9, 12]

    touching = np.array([(0, 1, 2), (0, 2, 3), (0, 4, 5), (0, 5, 6)])
    V = np.array([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (-1, 0, 0), (-1, 0, 1), (0, 0, 1)],
                 float)
    assert np.bincount(cut_sheets(touching)[1]).tolist() == [2, 1, 1, 1, 1, 1, 1]
    _, bilaplacian, _ = surface_terms(V, touching, [], np.arange(7), 2.0, 1.0)
    np.testing.assert_allclose(bilaplacian["b"], 0, atol=1e-12)


def test_the_laplacian_term_of_a_regular_polygon_is_exact():
    # A regular n-gon of radius r: x^T (-C) x = lam^2 |S| at x = lam X (1/length weights), so the
    # Laplacian term costs lam^2 / 2 and the fitting (lam - 1)^2 r^2 / (2 t), whatever the solver
    # units: their sum is least at lam = 1 / (1 + t / r^2), the mode's 1 / (1 + t lambda).
    n, r, t, scale = 32, 2.0, 0.7, 1e-3
    X, edges = _polygon(n, r)
    every = np.arange(n)
    fitting, laplacian, _ = surface_terms(X, edges, every, every, t, scale, mode="laplacian_c0")
    for lam in (1.0, 0.8, 1.3):
        u = (lam - 1) * X * scale
        assert _energy(fitting, u) == pytest.approx((lam - 1) ** 2 * r ** 2 / (2 * t), rel=1e-10,
                                                    abs=1e-14)
        assert _energy(laplacian, u) == pytest.approx(lam ** 2 / 2, rel=1e-10)

    def total(lam):
        u = (lam - 1) * X * scale
        return _energy(fitting, u) + _energy(laplacian, u)
    best = 1 / (1 + t / r ** 2)
    assert total(best) < min(total(best - 1e-3), total(best + 1e-3))


def test_the_gradient_operator_gives_the_cotangent_laplacian_exactly():
    # G^T G = -C on a surface with an obtuse triangle (edge 0-1 faces 157 degrees on one side, 90
    # on the other: a negative cotangent weight, which no per-edge square root could take) and on
    # a curve of uneven edges (1/length weights).
    X = np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [1.0, 0.2, 0.1], [1.0, -1.0, 0.05],
                  [3.0, 0.5, -0.1]])
    faces = np.array([[0, 1, 2], [1, 0, 3], [1, 4, 2]])
    edges = sorted({tuple(sorted(e)) for f in faces.tolist()
                    for e in ((f[0], f[1]), (f[1], f[2]), (f[0], f[2]))})
    r, c, v = get_stiffness_matrix(X, edges, np.arange(5), False, interface_faces=faces.tolist())
    S = sp.coo_matrix((v, (r, c)), shape=(5, 5)).toarray()        # -C
    assert (S - np.diag(np.diag(S)) > 0).any()                    # a negative cotangent weight
    G = gradient_operator(X, faces).toarray()
    np.testing.assert_allclose(G.T @ G, S, rtol=0, atol=1e-12 * np.abs(S).max())

    curve = np.array([[0.0, 0.0], [1.0, 0.2], [1.5, 1.0], [3.0, 1.1]])
    segments = np.array([[0, 1], [1, 2], [2, 3]])
    r, c, v = get_stiffness_matrix(curve, [tuple(e) for e in segments.tolist()], np.arange(4),
                                   False)
    S = sp.coo_matrix((v, (r, c)), shape=(4, 4)).toarray()
    G = gradient_operator(curve, segments).toarray()
    np.testing.assert_allclose(G.T @ G, S, rtol=0, atol=1e-12 * np.abs(S).max())
    with pytest.raises(ValueError, match="1 faces of the surface have no area"):
        gradient_operator(X, np.array([[0, 1, 2], [0, 1, 0]]))


def test_a_plane_is_where_the_laplacian_term_is_stationary():
    # With its boundary pinned (C0), the Laplacian term's gradient vanishes at every interior
    # vertex of a planar patch: the plane is its minimum (the term is convex), though not 0 --
    # it is the patch's Dirichlet energy over |S|, its area over its area, 1.
    X, faces, inner = _planar_patch()
    free = np.flatnonzero(inner)
    _, laplacian, _ = surface_terms(X, faces, free, free, 2.0, 1.0, mode="laplacian_c0")
    gradient = -(_matrix(laplacian).T @ laplacian["b"])           # at u = 0, scale 1
    np.testing.assert_allclose(gradient[inner], 0, atol=1e-12)
    assert _energy(laplacian, np.zeros_like(X)) == pytest.approx(1.0, rel=1e-12)
    with pytest.raises(ValueError, match="smoothing_mode 'laplacian'"):
        surface_terms(X, faces, free, free, 2.0, 1.0, mode="laplacian")


def _f0(log):
    """PolyFEM's initial energy, from its log."""
    for line in log:
        if m := re.search(r"f₀=([-+0-9.eE]+)", line):
            return float(m.group(1))
    raise AssertionError("no initial energy in the log")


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


def orientations(mesh, V=None):
    """The sign of each triangle's area, at V (default: the mesh's own vertices)."""
    V = np.asarray(mesh["V"] if V is None else V)[:, :2]
    T = np.asarray(mesh["cells"]["triangle"]["connectivity"])
    e1, e2 = V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]
    return np.sign(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0])


@needs_in_process
def test_polyfem_starts_from_amips_by_cell_volume_plus_the_surface_terms():
    """PolyFEM's initial energy on an irregular grid is (w_A / V) sum_T V_T AMIPS_T plus the
    surface terms at rest (the smoothing term's 1/2 ||b||^2, either mode; the fitting is 0 there):
    AMIPS_T against the equilateral triangle (use_rest_pose false) or against the cell itself
    (true: AMIPS_T = d = 2 at rest)."""
    from wildmeshing import _core
    mesh = grid_2d(14, 8, bar)
    V = np.asarray(mesh["V"]).copy()
    inner = (V[:, 0] > 0) & (V[:, 0] < 14) & (V[:, 1] > 0) & (V[:, 1] < 8)
    V[inner, :2] += 0.15 * np.random.default_rng(7).uniform(-1, 1, (inner.sum(), 2))
    mesh["V"] = V
    T = mesh["cells"]["triangle"]["connectivity"]
    E = np.stack([V[T[:, 1], :2] - V[T[:, 0], :2], V[T[:, 2], :2] - V[T[:, 0], :2]], axis=2)
    J = E @ np.linalg.inv(np.array([[1.0, 0.5], [0.0, np.sqrt(3) / 2]]))
    amips = np.einsum("tij,tij->t", J, J) / np.linalg.det(J)
    area = np.linalg.det(E) / 2
    assert area.min() > 0
    for mode, term in (("bilaplacian_c1", "bilaplacian.hdf5"), ("laplacian_c0", "laplacian.hdf5")):
        for rest, expected in ((False, (area * amips).sum() / area.sum()), (True, 2.0)):
            pr = problem(_validated({"input": "m", "selection": "left & right", "t": 1.0,
                                     "amips_weight": 1.0, "use_rest_pose": rest,
                                     "smoothing_mode": mode, "max_nl_iterations": 1}), mesh)
            at_rest = 0.5 * (pr["resources"][f"{term}/b"] ** 2).sum()
            result = _core.polyfem_simulate(pr["sim_json"], pr["resources"], pr["attributes"])
            assert _f0(result["log"]) == pytest.approx(expected + at_rest, rel=1e-5)


@needs_in_process
def test_smoothing_reduces_interface_roughness(jagged2d, tmp_path):
    """The staircase tag_0/ambient interface (period two rows) gets straighter and shorter, no
    cell inverts, the topology is kept and the motion bounded."""
    coords0, edges0 = interface_polyline_2d(jagged2d, SEL)
    rough0 = roughness_2d(coords0, edges0)
    len0 = polyline_length(coords0, edges0)
    assert rough0 > np.pi, "fixture should start visibly jagged"
    out, report = smooth({"input": "m", "selection": SEL, "t": 4.0},
                         {"m": wm.read_mesh(jagged2d)})
    out_msh = tmp_path / "smoothed.msh"
    wm.write_mesh(str(out_msh), out["mesh"])
    coords1, edges1 = interface_polyline_2d(out_msh, SEL)
    rough1 = roughness_2d(coords1, edges1)
    assert rough1 < 0.7 * rough0, f"roughness {rough0:.3f} -> {rough1:.3f}"
    assert polyline_length(coords1, edges1) < len0
    assert np.all(np.sign(signed_volumes(out_msh)) == np.sign(signed_volumes(jagged2d)))
    assert edges1.shape == edges0.shape
    assert np.linalg.norm(coords1 - coords0, axis=1).max() < 2.0
    assert "Iteration limit" not in report["stop_reason"] and report["t"] == 4.0


@needs_in_process
def test_the_solve_is_amips_plus_the_fitting_and_bilaplacian_terms():
    """What PolyFEM gets: AMIPS against the regular cell, one material per distinct cell weight
    w_A V_T / V (every cell here has area 0.5, so one material), or against the rest cell, one
    material w_A / (V scale^d); the fitting term on the free vertices, the bilaplacian's rows and
    columns on every vertex of the surface, its held ends included; every vertex held off the mesh
    boundary pinned, and no other."""
    mesh = grid_2d(14, 8, bar)
    pr = problem(_validated({"input": "m", "selection": "left & right", "t": 1.0}), mesh)
    j, res, surface, info = pr["sim_json"], pr["resources"], pr["surface"], pr["info"]
    assert j["materials"] == [{"id": 1, "type": "AMIPS", "use_rest_pose": False,
                               "weight": pytest.approx(1e-3 * 0.5 / (14 * 8), rel=1e-12)}]
    assert set(res["smoothing_mesh/body_ids"].tolist()) == {1}
    assert j["constraints"] == {"soft": [{"data": "fitting.hdf5", "weight": 1.0},
                                         {"data": "bilaplacian.hdf5", "weight": 1.0}],
                                "hard": ["fixed_vertices.hdf5"]}
    assert pr["fitted"].tolist() == surface["free"].tolist()
    assert pr["rows"].tolist() == surface["vertices"].tolist()
    assert len(surface["vertices"]) == len(surface["free"]) + 2
    assert res["fixed_vertices.hdf5/local2global"].tolist() == surface["frozen"].tolist()
    assert info["fitted"] == info["free"] == len(surface["free"])
    assert info["pinned"] == len(surface["frozen"]) and "ring" not in info
    np.testing.assert_array_equal(res["fitting.hdf5/local2global"], pr["fitted"])
    np.testing.assert_array_equal(res["bilaplacian.hdf5/local2global"], surface["vertices"])
    assert res["bilaplacian.hdf5/A_triplets/shape"].tolist() == [len(surface["vertices"])] * 2
    rest = problem(_validated({"input": "m", "selection": "left & right", "t": 1.0,
                               "use_rest_pose": True}), mesh)
    assert rest["sim_json"]["materials"] == [
        {"id": 1, "type": "AMIPS", "use_rest_pose": True,
         "weight": pytest.approx(1e-3 / (14 * 8 * 1e-3 ** 2), rel=1e-12)}]


@needs_in_process
def test_every_cell_stays_valid_in_every_mode():
    mesh = grid_2d(14, 8, bar)
    for mode in ("bilaplacian_c1", "laplacian_c0"):
        for rest in (False, True):
            out, report = smooth({"input": "m", "selection": "left & right", "t": 1.0,
                                  "use_rest_pose": rest, "smoothing_mode": mode}, {"m": mesh})
            assert np.all(orientations(mesh, out["mesh"]["V"]) == orientations(mesh))
            assert report["max_displacement"] > 1e-3 and report["smoothing_mode"] == mode


@needs_in_process
def test_the_surface_moves_and_everything_held_stays():
    """The seam's free vertices move; every other region boundary, the seam's two ends (on
    the bar's edges) and the mesh boundary stay exactly where they were."""
    mesh = grid_2d(14, 8, bar)
    surface = select_surface(mesh, "left & right")
    ends = sorted(set(surface["vertices"].tolist()) - set(surface["free"].tolist()))
    assert len(ends) == 2 and {mesh["V"][v][1] for v in ends} == {2.0, 6.0}
    out, report = smooth({"input": "m", "selection": "left & right", "t": 1.0},
                         {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["frozen"]].max() == 0 and d[surface["outer"]].max() == 0
    assert d[surface["free"]].max() > 1e-3
    held = np.isin(surface["simplices"], ends)
    ring = surface["simplices"][held.any(axis=1)][~held[held.any(axis=1)]]
    assert len(ring) == 2 and d[ring].min() > 0  # the ends' neighbours move too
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
    out, _ = smooth({"input": "m", "selection": "left & right", "t": 1.0},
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
    out, report = smooth({"input": "m", "t": 1.0}, {"m": mesh})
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
               "t": 1.0}
    out, report = smooth(options, {"m": mesh})
    d = moved(mesh, out)
    assert d[surface["free"]].max() > 1e-3 and d[surface["frozen"]].max() == 0
    assert report["selected"] == 8 and report["free"] == 8


@needs_in_process
def test_codimension_2_picks_a_curve_on_no_face():
    """The curve where a, b and c meet: three edges, its two free vertices move in either
    mode, its held ends stay."""
    mesh = grid_3d(4, 4, 4, stepped_junction)
    with pytest.warns(UserWarning, match="3 edges and 0 vertices"):
        with pytest.raises(ValueError, match="codimension_2 smooths those"):
            select_surface(mesh, "a & b & c")
    surface = select_surface(mesh, "a & b & c", codimension=2)
    assert surface["simplices"].shape == (3, 2)
    assert set(surface["free"].tolist()) == at_points(mesh, [(2, 2, 2), (2, 3, 2)])
    assert at_points(mesh, [(2, 2, 1), (2, 3, 3)]) <= set(surface["frozen"].tolist())  # its ends
    options = {"input": "m", "selection": "a & b & c", "smooth_dimension": "codimension_2",
               "t": 1.0}
    for mode in ("bilaplacian_c1", "laplacian_c0"):
        out, report = smooth(dict(options, smoothing_mode=mode), {"m": mesh})
        assert (report["fitted"], report["pinned"]) == (2, len(surface["frozen"]))
        d = moved(mesh, out)
        assert d[surface["free"]].min() > 0 and d[surface["frozen"]].max() == 0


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
def test_laplacian_c0_pins_only_the_held_vertices():
    """smoothing_mode laplacian_c0: the held vertices alone are pinned (C0), every free vertex is
    fitted, the Laplacian's rows are the surface's elements (one per edge of this curve); the
    held vertices' one-ring moves, the held vertices and the mesh boundary stay."""
    mesh = grid_2d(14, 8, bar)
    options = {"input": "m", "selection": "left & right", "t": 1.0,
               "smoothing_mode": "laplacian_c0"}
    pr = problem(_validated(options), mesh)
    j, surface, res, info = pr["sim_json"], pr["surface"], pr["resources"], pr["info"]
    assert j["constraints"] == {"soft": [{"data": "fitting.hdf5", "weight": 1.0},
                                         {"data": "laplacian.hdf5", "weight": 1.0}],
                                "hard": ["fixed_vertices.hdf5"]}
    assert set(res["fixed_vertices.hdf5/local2global"].tolist()) == set(surface["frozen"].tolist())
    assert pr["fitted"].tolist() == surface["free"].tolist() and pr["rows"] is None
    assert info["fitted"] == len(surface["free"])
    assert res["laplacian.hdf5/A_triplets/shape"].tolist() == [len(surface["simplices"]),
                                                               len(surface["vertices"])]
    edges = {tuple(sorted(e)) for e in surface["simplices"].tolist()}
    held = set(surface["vertices"].tolist()) - set(surface["free"].tolist())
    ring = sorted({v for e in edges for v in e if set(e) & held} - held)
    assert len(ring) == 2
    out, _ = smooth(options, {"m": mesh})
    d = moved(mesh, out)
    assert d[ring].min() > 0
    assert d[surface["frozen"]].max() == 0 and d[surface["outer"]].max() == 0


@needs_in_process
def test_freed_vertices_are_neither_pinned_nor_fitted_and_move():
    """free_selection "left & right" frees the seam's two ends (on the bar's edges, held by the
    selection): they are not pinned and have no fitting term and no bilaplacian row of their own;
    they move."""
    mesh = grid_2d(14, 8, bar)
    surface = select_surface(mesh, "left & right", free_selection="left & right")
    ends = sorted(set(surface["vertices"].tolist()) - set(surface["free"].tolist()))
    assert surface["freed"].tolist() == ends
    options = {"input": "m", "selection": "left & right", "free_selection": "left & right",
               "t": 1.0}
    pr = problem(_validated(options), mesh)
    assert not set(ends) & set(pr["resources"]["fixed_vertices.hdf5/local2global"].tolist())
    assert not set(ends) & set(pr["fitted"].tolist())
    assert not set(ends) & set(pr["rows"].tolist())
    assert pr["fitted"].tolist() == pr["rows"].tolist() == surface["free"].tolist()
    out, report = smooth(options, {"m": mesh})
    d = moved(mesh, out)
    assert d[ends].max() > 1e-3
    assert d[surface["frozen"]].max() == 0 and d[surface["outer"]].max() == 0
    assert report["freed"] == 2 and report["free"] == len(surface["free"])


@needs_in_process
def test_the_options_are_checked_together():
    mesh = grid_2d(14, 8, bar)
    for options, message in [
            ({"selection": "left & right"}, r"missing required parameter\(s\): \['t'\]"),
            ({"selection": "left & right", "t": 0.0}, "t must be above 0"),
            ({"selection": "left & right", "t": 1.0, "amips_weight": 0.0},
             "amips_weight must be above 0"),
            ({"selection": "left & right", "t": 1.0, "use_rest_pose": 1}, "expected bool"),
            ({"t": 1.0, "boundary_enforce_C1": False}, "unknown parameter"),
            ({"t": 1.0, "smoothing_mode": "laplacian"}, "not in"),
            ({"t": 1.0, "continuation_steps": 4}, "unknown parameter"),
            ({"t": 1.0, "materials": []}, "unknown parameter"),
            ({"t": 1.0, "use_laplacian": True}, "unknown parameter"),
            ({"t": 1.0, "weight_laplacian": 1.0}, "unknown parameter"),
            ({"t": 1.0, "smooth_positions": True}, "unknown parameter"),
            ({"t": 1.0, "save_vtu": False}, "unknown parameter"),
            ({"t": 1.0, "output": "out"}, "unknown parameter"),
            ({"t": 1.0, "select_all": True}, "unknown parameter"),
            ({"t": 1.0, "selection": "left & right", "smooth_dimension": "curve"}, "not in")]:
        with pytest.raises(ValueError, match=message):
            smooth(dict(options, input="m"), {"m": mesh})


@needs_in_process
def test_the_report_says_why_polyfem_stopped_and_the_cap_can_throw():
    mesh = grid_2d(14, 8, bar)
    capped = {"input": "m", "selection": "left & right", "t": 1.0,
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
    out, report = smooth({"input": "m", "selection": "tag_0 & ambient", "t": 0.5}, {"m": mesh})
    d = moved(mesh, out)
    assert len(surface["frozen"]) > 0 and d[surface["frozen"]].max() == 0
    assert d[surface["free"]].max() > 0 and report["free"] == len(surface["vertices"])
