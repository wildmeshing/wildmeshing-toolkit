"""V_rational: the exact positions of the vertices a run could not round, handed on in memory.

A square (2D) or its extrusion (3D) with an interior vertex P 2^-80 above the edge from (0, 0)
to (3, 1): its rounding lies below that edge and inverts the sliver beside it, so P cannot be
rounded. Given only the rounding, simwild and topological_offset refuse the mesh; given P exactly
(V_rational), a tag operation or manifold_extraction keeps P exact, returns it in V_rational and
warns (UnroundedVerticesWarning), and remeshing from that result rounds every vertex.

topological_offset runs on the same square inside a ring of ambient cells (3D: in the middle of
three layers), so that region a is off the domain's walls. Its construction keeps P exact and
returns it in V_rational, with the march's vertices that could not be rounded either; its
optimization rounds every vertex.

Needs the wildmeshing bindings; no external data."""
import math
import os
import warnings
from fractions import Fraction

import numpy as np
import pytest

import wildmeshing as wm

P = (Fraction(1), Fraction(1, 3) + Fraction(1, 2**80))
# A, (3, 0), B = (3, 1), (3, 3), (0, 3), P; the sliver is (A, B, P).
POINTS = [(0, 0), (3, 0), (3, 1), (3, 3), (0, 3), P]
TRIANGLES = [[0, 1, 2], [0, 2, 5], [5, 2, 3], [5, 3, 4], [0, 5, 4]]
IN_A = [0, 0, 0, 1, 1]
# The ambient ring around the square, for topological_offset: the corners of [-3, 6]^2, then the
# ring's triangles, counterclockwise.
OUTER = [(-3, -3), (6, -3), (6, 6), (-3, 6)]
RING = [[6, 7, 1], [6, 1, 0], [7, 8, 3], [7, 3, 2], [7, 2, 1], [8, 9, 4], [8, 4, 3], [9, 6, 0],
        [9, 0, 4]]


def _orientation(points):
    """The sign of the simplex's signed volume, exactly."""
    e = [[q - p for p, q in zip(points[0], r)] for r in points[1:]]
    if len(e) == 2:
        return np.sign(e[0][0] * e[1][1] - e[0][1] * e[1][0])
    return np.sign(e[0][0] * (e[1][1] * e[2][2] - e[1][2] * e[2][1])
                   - e[0][1] * (e[1][0] * e[2][2] - e[1][2] * e[2][0])
                   + e[0][2] * (e[1][0] * e[2][1] - e[1][1] * e[2][0]))


def _mesh(dim, padded=False):
    """(the mesh with V the rounding only, the same mesh with V_rational, P's exact rows).

    padded: inside the ambient ring, and in 3D three layers with region a in the middle one."""
    points = POINTS + OUTER if padded else POINTS
    triangles = [list(t) for t in TRIANGLES] + (RING if padded else [])
    in_a_2d = IN_A + [0] * (len(RING) if padded else 0)
    if dim == 2:
        exact = [(Fraction(x), Fraction(y), Fraction(0)) for x, y in points]
        cells, in_a, kind = triangles, in_a_2d, "triangle"
    else:
        zs = (0, 1, 2, 3) if padded else (0, 3)
        exact = [(Fraction(x), Fraction(y), Fraction(z)) for z in zs for x, y in points]
        n, cells, in_a, kind = len(points), [], [], "tetrahedron"
        for layer in range(len(zs) - 1):
            in_layer = not padded or layer == 1
            for t, a in zip(triangles, in_a_2d):
                i, j, k = (v + layer * n for v in sorted(t))
                for tet in ([i, j, k, k + n], [i, j, j + n, k + n], [i, i + n, j + n, k + n]):
                    cells.append(tet)
                    in_a.append(a if in_layer else 0)
    for c in cells:
        if _orientation([exact[v][:dim] for v in c]) < 0:
            c[-2], c[-1] = c[-1], c[-2]
        assert _orientation([exact[v][:dim] for v in c]) > 0
    rows = [r for r, p in enumerate(exact) if any(Fraction(float(x)) != x for x in p)]
    rounded = {
        "V": np.array([[float(x) for x in p] for p in exact]),
        "cells": {kind: {
            "connectivity": np.array(cells, dtype=np.int64),
            "attributes": {"tags": {"values": np.array([[1 - a, a] for a in in_a], dtype=np.uint8),
                                    "labels": ["ambient", "a"]}}}}}
    with_exact = dict(rounded, V_rational={
        "rows": np.array(rows, dtype=np.int64),
        "values": np.array([exact[r] for r in rows], dtype=object)})
    return rounded, with_exact, [exact[r] for r in rows]


def _call(f):
    """f's result and the categories of the warnings it raised."""
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        result = f()
    return result, [w.category for w in caught]


def _replace_tags(mesh, **options):
    return wm.simwild({"operation": "replace_tags", "input": ["m"], "replace_tags_in": ["a"],
                       "replace_tags_out": ["b"], **options}, {"m": mesh})


def _remesh(mesh):
    return wm.simwild({"operation": "remeshing", "input": ["m"]}, {"m": mesh})


def _extract(mesh, **options):
    return wm.manifold_extraction({"input": "m", "tag_selection": "a", **options}, {"m": mesh})


def _offset(mesh, **options):
    return wm.topological_offset({"input": "m", "offsets": [{"selection": "a"}], **options},
                                 {"m": mesh})


def _offset_construction(mesh, **options):
    return _offset(mesh, optimize_offset=False, **options)


def _all_positive(mesh, dim):
    """Every cell positively oriented with V's coordinates, exactly."""
    kind = "triangle" if dim == 2 else "tetrahedron"
    V = mesh["V"]
    return all(_orientation([[Fraction(float(x)) for x in V[v][:dim]] for v in c]) > 0
               for c in mesh["cells"][kind]["connectivity"])


def _to_double(x):
    """x as V holds it: GMP's mpq_get_d (Rational::to_double()), which truncates toward zero,
    where float() rounds to nearest."""
    f = float(x)
    return math.nextafter(f, 0.0) if abs(Fraction(f)) > abs(x) else f


def _check_exact(mesh, positions, among=False):
    """mesh's V_rational is `positions` (among: holds them, and others), each on the row of V that
    is its rounding."""
    exact = mesh["V_rational"]
    assert exact["rows"].dtype == np.int64 and exact["values"].dtype == object
    values = sorted(tuple(v) for v in exact["values"])
    if among:
        assert all(p in values for p in positions)
    else:
        assert values == sorted(positions)
    for r, v in zip(exact["rows"], exact["values"]):
        assert all(isinstance(x, Fraction) for x in v)
        assert np.array_equal(mesh["V"][r], [_to_double(x) for x in v])


@pytest.mark.parametrize("dim", [2, 3])
def test_the_rounding_alone_is_refused(dim):
    rounded, _, _ = _mesh(dim)
    with pytest.raises(RuntimeError):
        _remesh(rounded)


@pytest.mark.parametrize("dim", [2, 3])
def test_the_offset_refuses_the_rounding_alone(dim):
    rounded, _, _ = _mesh(dim, padded=True)
    with pytest.raises(RuntimeError, match="different orientations in the input"):
        _offset(rounded)


@pytest.mark.parametrize("dim", [2, 3])
def test_a_tag_operation_hands_the_exact_positions_on_to_remeshing(dim):
    _, with_exact, positions = _mesh(dim)
    (outputs, report), caught = _call(lambda: _replace_tags(with_exact))
    assert caught == [wm.UnroundedVerticesWarning]
    assert not report["all_rounded"] and report["#unrounded"] == len(positions)
    _check_exact(outputs["mesh"], positions)
    (outputs, report), caught = _call(lambda: _remesh(outputs["mesh"]))
    assert caught == []
    assert report["all_rounded"] and report["#unrounded"] == 0
    assert "V_rational" not in outputs["mesh"]


@pytest.mark.parametrize("dim", [2, 3])
def test_manifold_extraction_hands_the_exact_positions_on(dim):
    _, with_exact, positions = _mesh(dim)
    (outputs, report), caught = _call(
        lambda: wm.manifold_extraction({"input": "m", "tag_selection": "a"}, {"m": with_exact}))
    assert caught == [wm.UnroundedVerticesWarning]
    assert not report["all_rounded"] and report["#unrounded"] == len(positions)
    _check_exact(outputs["mesh"], positions)
    (outputs, report), _ = _call(lambda: _remesh(outputs["mesh"]))
    assert report["all_rounded"] and "V_rational" not in outputs["mesh"]


@pytest.mark.parametrize("dim", [2, 3])
def test_the_offset_construction_hands_the_exact_positions_on(dim):
    _, with_exact, positions = _mesh(dim, padded=True)
    (outputs, report), caught = _call(lambda: _offset_construction(with_exact))
    assert caught == [wm.UnroundedVerticesWarning]
    exact = outputs["mesh"]["V_rational"]
    assert not report["all_rounded"] and report["#unrounded"] == len(exact["rows"])
    # P, and the vertices the march placed at the exact point of their edge
    _check_exact(outputs["mesh"], positions, among=True)
    (outputs, report), caught = _call(lambda: _remesh(outputs["mesh"]))
    assert caught == []
    assert report["all_rounded"] and "V_rational" not in outputs["mesh"]


@pytest.mark.parametrize("dim", [2, 3])
def test_the_offset_optimization_rounds_every_vertex(dim):
    _, with_exact, _ = _mesh(dim, padded=True)
    (outputs, report), caught = _call(lambda: _offset(with_exact, max_rounds=2))
    assert caught == []
    assert report["all_rounded"] and report["#unrounded"] == 0
    assert "V_rational" not in outputs["mesh"]
    assert _all_positive(outputs["mesh"], dim)


@pytest.mark.parametrize("run, padded", [(_replace_tags, False), (_extract, False),
                                         (_offset_construction, True)],
                         ids=["simwild", "manifold_extraction", "topological_offset"])
def test_throw_on_fail_throws_on_unrounded_output(run, padded):
    _, with_exact, _ = _mesh(3, padded=padded)
    with pytest.raises(RuntimeError, match="Not all vertices rounded"):
        run(with_exact, throw_on_fail=True)


def test_write_mesh_warns_that_the_exact_positions_are_lost(tmp_path):
    _, with_exact, _ = _mesh(2)
    _, caught = _call(lambda: wm.write_mesh(os.path.join(tmp_path, "m.msh"), with_exact))
    assert caught == [wm.UnroundedVerticesWarning]


def test_values_may_be_integers_or_strings():
    _, with_exact, positions = _mesh(2)
    with_exact["V_rational"]["values"] = np.array(
        [[str(x) for x in p] for p in positions], dtype=object)
    (outputs, _), _ = _call(lambda: _replace_tags(with_exact))
    _check_exact(outputs["mesh"], positions)


@pytest.mark.parametrize("bad", [
    {"rows": np.array([17]), "values": np.array([[1, 1, 0]], dtype=object)},
    {"rows": np.array([5, 5]), "values": np.array([[1, 1, 0], [1, 1, 0]], dtype=object)},
    {"rows": np.array([5]), "values": np.array([[1, 1]], dtype=object)},
    {"rows": np.array([5])},
])
def test_invalid_v_rational_is_refused(bad):
    rounded, _, _ = _mesh(2)
    with pytest.raises((RuntimeError, ValueError)):
        _remesh(dict(rounded, V_rational=bad))


# Exact positions pass only between simwild, topological_offset and manifold_extraction, on the
# tagged mesh each reads; every other component, and every other input of those three, refuses
# them rather than drop them (io::takes_exact_positions(), io::refuse_exact_positions()).

def _with_rational(mesh):
    """`mesh` with its first vertex's exact position given (its own V row, exactly)."""
    return dict(mesh, V_rational={
        "rows": np.array([0], dtype=np.int64),
        "values": np.array([[Fraction(float(x)) for x in mesh["V"][0]]], dtype=object)})


def _tetrahedron_surface():
    """The boundary of the unit corner tet, outward oriented."""
    return {"V": np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=np.float64),
            "cells": {"triangle": {"connectivity": np.array(
                [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]], dtype=np.int64)}}}


def _curve(points):
    """A polyline through `points`, closed."""
    V = np.array(points, dtype=np.float64)
    n = len(V)
    return {"V": V, "cells": {"edge": {"connectivity": np.array(
        [[i, (i + 1) % n] for i in range(n)], dtype=np.int64)}}}


OTHER_COMPONENTS = [("shortest_edge_collapse", "input"), ("isotropic_remeshing", "input"),
                    ("qslim", "input"), ("tetwild", "input"), ("triwild", "input"),
                    ("c1_simplification", "surface_mesh"), ("prismatic_mesh", "input"),
                    ("tracking", "input")]


@pytest.mark.parametrize("component, slot", OTHER_COMPONENTS, ids=[c for c, _ in OTHER_COMPONENTS])
def test_other_components_refuse_exact_positions(component, slot):
    _, with_exact, _ = _mesh(2)
    with pytest.raises(RuntimeError,
                       match=f"{component}'s input mesh 'm' has exact vertex positions"):
        getattr(wm, component)({slot: "m"}, {"m": with_exact})


def test_other_components_refuse_exact_positions_on_any_mesh_of_the_call():
    # tetwild's input is clean; its sizing mesh carries them
    _, with_exact, _ = _mesh(2)
    with pytest.raises(RuntimeError, match="tetwild's input mesh 'sz' has exact vertex positions"):
        wm.tetwild({"input": ["s"], "sizing_mesh": "sz"},
                   {"s": _tetrahedron_surface(), "sz": with_exact})


def test_volume_tracking_ignores_exact_positions_with_a_warning(capfd):
    # Its input_mesh is typically simwild's history_input, the embedding before optimization,
    # which has exact vertices wherever the input surfaces cross: read, with a warning.
    tets, report = wm.tetwild(
        {"input": "s", "filter": "input", "max_iterations": 1, "write_vtu": False,
         "history_output": "x", "volume_history_output": "y"},
        {"s": _tetrahedron_surface()})
    t = wm.VolumeTracking(report["history"], report["volume_history"],
                          _with_rational(tets["history_input"]), tets["history_output"])
    assert t.regions
    captured = capfd.readouterr()
    assert ("VolumeTracking's input_mesh: its exact vertex positions (V_rational, 1 vertices) are "
            "not read") in captured.out + captured.err


@pytest.mark.parametrize("kind, options, meshes", [
    ("surface", {"input": ["s"]}, {"s": _with_rational(_tetrahedron_surface())}),
    ("curve", {"input": ["c"]},  # 2D: a curve network to insert
     {"c": _with_rational(_curve([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)]))}),
    ("curve", {"input": ["s", "c"]},  # 3D: a feature curve
     {"s": _tetrahedron_surface(),
      "c": _with_rational(_curve([(0.1, 0.1, 0.1), (0.2, 0.1, 0.1), (0.1, 0.2, 0.1)]))}),
    ("point", {"input": ["s", "c"]},
     {"s": _tetrahedron_surface(),
      "c": _with_rational({"V": np.array([[0.1, 0.1, 0.1]]),
                           "cells": {"point": {"connectivity": np.array([[0]], dtype=np.int64)}}})}),
], ids=["surface", "curve_network_2d", "feature_curve_3d", "points"])
def test_simwild_refuses_exact_positions_on_inputs_it_inserts(kind, options, meshes):
    name = options["input"][-1]
    with pytest.raises(RuntimeError,
                       match=f"simwild's {kind} input '{name}' has exact vertex positions"):
        wm.simwild(options, meshes)


@pytest.mark.parametrize("component", ["simwild", "topological_offset", "manifold_extraction"])
def test_an_envelope_with_exact_positions_is_refused(component):
    _, with_exact, _ = _mesh(2)
    envelope = _with_rational(_curve([(0, 0, 0), (3, 0, 0), (3, 3, 0), (0, 3, 0)]))
    options = {"simwild": {"operation": "remeshing", "input": ["m"]},
               "topological_offset": {"input": "m", "offsets": [{"selection": "a"}]},
               "manifold_extraction": {"input": "m", "tag_selection": "a"}}[component]
    with pytest.raises(RuntimeError,
                       match=f"{component}'s envelope 'e' has exact vertex positions"):
        getattr(wm, component)({**options, "envelope": "e"}, {"m": with_exact, "e": envelope})


def test_simwild_ignores_a_sizing_meshs_exact_positions_with_a_warning(capfd):
    _, with_exact, _ = _mesh(2)
    sizing = {"V": with_exact["V"],
              "cells": {"triangle": {"connectivity":
                                     with_exact["cells"]["triangle"]["connectivity"]}},
              "vertex_attributes": {"target_length": np.full((len(with_exact["V"]), 1), 0.5)},
              "V_rational": with_exact["V_rational"]}
    (outputs, report), _ = _call(lambda: wm.simwild(
        {"operation": "remeshing", "input": ["m"], "sizing_mesh": "sz"},
        {"m": with_exact, "sz": sizing}))
    assert "mesh" in outputs
    captured = capfd.readouterr()
    assert "sizing_mesh 'sz': its exact vertex positions (V_rational, 1 vertices) are not read" \
        in captured.out + captured.err
