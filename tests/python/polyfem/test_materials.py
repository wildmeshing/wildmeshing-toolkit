"""The NeoHookean materials of minimum separation and laplacian smoothing:
polyfem_utils.reduced_mesh's classes, defaults and `materials` entries, build_polyfem_json's
normalization, and each component's defaults. The tests of problem() and _inputs() need a wildmeshing built with
WMTK_WITH_POLYFEM (the mesh group's schema version comes from it)."""
import warnings

import numpy as np
import pytest

from wildmeshing.polyfem_ops import laplacian_smoothing as ls
from wildmeshing.polyfem_ops import minimum_separation as ms
from wildmeshing.polyfem_ops import spec
from wildmeshing.polyfem_ops.laplacian_smoothing import _write_reduced_msh
from wildmeshing.polyfem_ops.mesh_core import TaggedMesh
from wildmeshing.polyfem_ops.polyfem_utils import (_reduce_prims, build_polyfem_json,
                                                   get_mesh_info, reduced_mesh)

from conftest import needs_in_process

DEFAULTS = {"body": {"E": 1.0, "nu": 0.4}, "ambient": {"E": 1e-6, "nu": 0.0}}


def _strip():
    """6 x 2 unit squares, two triangles each (area 0.5): columns 0-1 the body a, 2-3 the body
    b, 4-5 the background; the overlay box over columns 1-4. Body cells: 16, area 8; background
    cells: 8, area 4; box: a's column 1, b's columns 2-3 (12 body cells), column 4 (4 background
    cells)."""
    nx, ny = 6, 2
    labels = ["ambient", "a", "b", "box"]
    V = np.array([(i, j) for j in range(ny + 1) for i in range(nx + 1)], dtype=float)

    def nid(i, j):
        return i + j * (nx + 1)

    C, T = [], []
    for j in range(ny):
        for i in range(nx):
            tags = {"a"} if i < 2 else {"b"} if i < 4 else {"ambient"}
            if 1 <= i <= 4:
                tags.add("box")
            a, b, c, d = nid(i, j), nid(i + 1, j), nid(i, j + 1), nid(i + 1, j + 1)
            C += [(a, b, d), (a, d, c)]
            T += [[int(name in tags) for name in labels]] * 2
    return {"V": V, "vertex_attributes": {}, "cells": {"triangle": {
        "connectivity": np.array(C, dtype=np.int64),
        "attributes": {"tags": {"values": np.array(T, dtype=np.uint8), "labels": labels,
                                "overlays": ["box"]}}}}}


def _cells_of(group, tagged, tag_test):
    """The body ids, in the group, of the cells whose tags pass tag_test."""
    rows = {tuple(c): b for c, b in zip(group["cells"].tolist(), group["body_ids"].tolist())}
    return sorted({rows[tuple(tagged.prim_nodes[k])]
                   for k, tags in tagged.prim_tags.items() if tag_test(tags)})


def _materials(materials):
    return [(m["id"], m["ambient"], m["E"], m["nu"]) for m in materials]


def test_without_entries_the_two_materials_of_before():
    tagged = TaggedMesh.from_mesh(_strip())
    group, materials, matched = reduced_mesh(tagged, DEFAULTS)
    assert materials == [{"id": 1, "ambient": True, "E": 1e-6, "nu": 0.0, "volume": 4.0},
                         {"id": 2, "ambient": False, "E": 1.0, "nu": 0.4, "volume": 8.0}]
    assert matched == []
    # the layout the file route writes: the background's cells, body 1, then the bodies', body 2
    ambient, body = _reduce_prims(tagged.prim_tags, tagged.prim_nodes)
    np.testing.assert_array_equal(group["cells"], np.array(ambient + body))
    np.testing.assert_array_equal(group["body_ids"], [1] * 8 + [2] * 16)


def test_an_entry_sets_its_cells_and_divides_by_its_class_volume(tmp_path):
    tagged = TaggedMesh.from_mesh(_strip())
    group, materials, matched = reduced_mesh(tagged, DEFAULTS,
                                             [{"selection": "a", "E": 100, "nu": 0.3}])
    assert materials[2] == {"id": 3, "ambient": False, "E": 100.0, "nu": 0.3, "volume": 8.0}
    assert matched == [{"ambient": 0, "body": 8}]
    assert _cells_of(group, tagged, lambda t: "a" in t) == [3]
    assert _cells_of(group, tagged, lambda t: "b" in t) == [2]
    # every material is NeoHookean, its E over all of its class's volume (8 for a body, not a's
    # own 4) in solver units, its nu as given
    cfg = {"scale": 0.5, "useLaplacian": False, "contact_enabled": False}
    j = build_polyfem_json(cfg, tmp_path / "reduced.msh", tmp_path, materials, 2,
                           tmp_path / "solution.txt")
    assert {m["type"] for m in j["materials"]} == {"NeoHookean"}
    assert {m["id"]: m["E"] for m in j["materials"]} == pytest.approx(
        {1: 1e-6 / (4 * 0.25), 2: 1.0 / (8 * 0.25), 3: 100.0 / (8 * 0.25)}, rel=1e-15)
    assert {m["id"]: m["nu"] for m in j["materials"]} == {1: 0.0, 2: 0.4, 3: 0.3}
    assert "constraints" not in j   # no Laplacian, and never a fitting term


def test_the_laplacian_is_the_only_soft_term_at_weight_1(tmp_path):
    _, materials, _ = reduced_mesh(TaggedMesh.from_mesh(_strip()), DEFAULTS)
    j = build_polyfem_json({"scale": 1.0, "contact_enabled": False}, tmp_path / "reduced.msh",
                           tmp_path, materials, 2, tmp_path / "solution.txt")
    assert j["constraints"]["soft"] == [
        {"data": str(tmp_path / "interface_constraint_laplacian.hdf5"), "weight": 1.0}]


def test_overlapping_entries_take_the_highest_E_with_a_warning():
    """box (E 10) and a (E 100) share a's column 1: it takes a's E and nu, and only those 4 cells
    warn. box's entry reaches its background cells too, a material of the background's."""
    tagged = TaggedMesh.from_mesh(_strip())
    entries = [{"selection": "box", "E": 10, "nu": 0.45}, {"selection": "a", "E": 100, "nu": 0.2}]
    with pytest.warns(UserWarning) as record:
        group, materials, matched = reduced_mesh(tagged, DEFAULTS, entries)
    assert [str(w.message) for w in record] == [
        "materials: 4 cells are in 'box' (E 10, nu 0.45), 'a' (E 100, nu 0.2); they take the "
        "highest E, 100 (nu 0.2)"]
    assert _materials(materials) == [
        (1, True, 1e-6, 0.0), (2, False, 1.0, 0.4), (3, True, 10.0, 0.45), (4, False, 10.0, 0.45),
        (5, False, 100.0, 0.2)]
    assert [m["volume"] for m in materials] == [4.0, 8.0, 4.0, 8.0, 8.0]
    assert matched == [{"ambient": 4, "body": 12}, {"ambient": 0, "body": 8}]
    assert _cells_of(group, tagged, lambda t: "a" in t) == [5]
    assert _cells_of(group, tagged, lambda t: "b" in t) == [4]
    assert _cells_of(group, tagged, lambda t: t == {"ambient", "box"}) == [3]
    assert _cells_of(group, tagged, lambda t: t == {"ambient"}) == [1]
    assert list(group["body_ids"]) == sorted(group["body_ids"])   # the cells in material order


def test_at_equal_E_the_higher_nu_wins_with_a_warning():
    with pytest.warns(UserWarning, match=r"they take the highest E, 10 \(nu 0.45\)"):
        group, materials, _ = reduced_mesh(TaggedMesh.from_mesh(_strip()), DEFAULTS,
                                           [{"selection": "box", "E": 10, "nu": 0.45},
                                            {"selection": "a", "E": 10, "nu": 0.1}])
    # a's column 0 is only a's (nu 0.1); its column 1, shared with box, takes box's 0.45
    assert _materials(materials) == [
        (1, True, 1e-6, 0.0), (2, False, 1.0, 0.4), (3, True, 10.0, 0.45), (4, False, 10.0, 0.1),
        (5, False, 10.0, 0.45)]


def test_overlapping_entries_of_one_material_do_not_warn():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        _, materials, _ = reduced_mesh(TaggedMesh.from_mesh(_strip()), DEFAULTS,
                                       [{"selection": "box", "E": 10, "nu": 0.3},
                                        {"selection": "a", "E": 10, "nu": 0.3}])
    assert [(m["E"], m["nu"]) for m in materials] == [(1e-6, 0.0), (1.0, 0.4), (10.0, 0.3),
                                                      (10.0, 0.3)]


@pytest.mark.parametrize("entry, message", [
    ({"selection": "c", "E": 1.0, "nu": 0.3}, r"\['c'\] are not tags of the mesh"),
    ({"selection": "a & b", "E": 1.0, "nu": 0.3}, "holds on no cell"),
    ({"selection": "a", "E": 0.0, "nu": 0.3}, "E 0.0 is not above 0"),
    ({"selection": "a", "E": -1.0, "nu": 0.3}, "is not above 0"),
    ({"selection": "a", "E": 1.0, "nu": 1.0}, r"nu 1.0 is not in \(-1, 1\) in 2D"),
    ({"selection": "a", "E": 1.0, "nu": -1.0}, r"is not in \(-1, 1\) in 2D"),
    ({"selection": " ", "E": 1.0, "nu": 0.3}, "its selection is empty"),
    ({"selection": "_", "E": 1.0, "nu": 0.3}, "'_' has no meaning here"),
])
def test_entries_refused(entry, message):
    with pytest.raises(ValueError, match=message):
        reduced_mesh(TaggedMesh.from_mesh(_strip()), DEFAULTS, [entry])


def test_nu_in_2d_may_pass_one_half():
    """PolyFEM converts E and nu with plane-stress formulas in 2D, where nu runs up to 1."""
    _, materials, _ = reduced_mesh(TaggedMesh.from_mesh(_strip()), DEFAULTS,
                                   [{"selection": "a", "E": 1.0, "nu": 0.7}])
    assert materials[2]["nu"] == 0.7


@pytest.mark.parametrize("component, required", [
    ("laplacian_smoothing", {"input": "m"}),
    ("minimum_separation", {"input": "m", "sep": 1.0, "collision_pairs": [["a", "b"]]}),
])
def test_materials_replace_amips_fitting_and_the_laplacian_weight(component, required):
    rules = spec.load_spec(component)
    p = spec.validate(rules, dict(required, materials=[{"selection": "a", "E": 2.0, "nu": 0.3}]))
    assert p["materials"] == [{"selection": "a", "E": 2.0, "nu": 0.3}]
    with pytest.raises(ValueError):
        spec.validate(rules, dict(required, materials=[{"selection": "a", "E": 2.0}]))  # no nu
    for gone in [{"amips_weights": [{"selection": "a", "weight": 2.0}]}, {"use_fitting": True},
                 {"weight_fitting": 1.0}, {"weight_laplacian": 1.0}, {"use_nh_body": True},
                 {"nh_youngs": 1.0}, {"nh_poisson": 0.4}, {"ambient_like_tags": ["box"]}]:
        with pytest.raises(ValueError, match="unknown parameter"):
            spec.validate(rules, dict(required, **gone))


def test_the_file_route_writes_one_group_per_material(tmp_path):
    with pytest.warns(UserWarning):
        group, materials, _ = reduced_mesh(TaggedMesh.from_mesh(_strip()), DEFAULTS,
                                           [{"selection": "box", "E": 10, "nu": 0.3},
                                            {"selection": "a", "E": 100, "nu": 0.3}])
    path = tmp_path / "reduced.msh"
    _write_reduced_msh(group, path, 2)
    ids, dim, name_to_tag, count, volume = get_mesh_info(str(path))
    assert ids == [1, 2, 3, 4, 5] and dim == 2
    assert name_to_tag == {"ambient": 1, "body": 2, "material_3": 3, "material_4": 4,
                           "material_5": 5}
    assert count == {i: int((group["body_ids"] == i).sum()) for i in ids}
    assert sum(volume.values()) == pytest.approx(12.0)


SEPARATION = {"input": "m", "scale": 1.0, "sep": 0.5,
              "collision_pairs": [["b & ambient", "b & ambient"]]}


@needs_in_process
def test_each_component_has_its_defaults():
    """Smoothing: body E 5.6e-4 nu 0.4, background E 4e-6 nu 0; separation: body E 5.6 nu 0.4,
    background E 4e-6 nu 0; each E over its class's area (scale 1)."""
    assert ls.MATERIAL_DEFAULTS == {"body": {"E": 5.6e-4, "nu": 0.4},
                                    "ambient": {"E": 4e-6, "nu": 0.0}}
    assert ms.MATERIAL_DEFAULTS == {"body": {"E": 5.6, "nu": 0.4},
                                    "ambient": {"E": 4e-6, "nu": 0.0}}
    mesh = _strip()
    sim_json = ls.problem(ls._validated({"input": "m", "selection": "b & ambient", "scale": 1.0}),
                          mesh)[0]
    assert {m["id"]: (m["type"], m["E"], m["nu"]) for m in sim_json["materials"]} == {
        1: ("NeoHookean", pytest.approx(4e-6 / 4, rel=1e-15), 0.0),
        2: ("NeoHookean", pytest.approx(5.6e-4 / 8, rel=1e-15), 0.4)}
    p = spec.validate(spec.load_spec("minimum_separation"), SEPARATION)
    sep_json = ms._inputs(p, mesh)[1]
    assert {m["id"]: (m["type"], m["E"], m["nu"]) for m in sep_json["materials"]} == {
        1: ("NeoHookean", pytest.approx(4e-6 / 4, rel=1e-15), 0.0),
        2: ("NeoHookean", pytest.approx(5.6 / 8, rel=1e-15), 0.4)}
    assert [s["weight"] for s in sep_json["constraints"]["soft"]] == [1.0]


@needs_in_process
def test_a_separation_entry_reaches_body_and_background_cells():
    mesh = _strip()
    p = spec.validate(spec.load_spec("minimum_separation"),
                      dict(SEPARATION, materials=[{"selection": "box", "E": 5.0, "nu": 0.2}]))
    sep_json = ms._inputs(p, mesh)[1]
    assert [(m["id"], m["type"], m["nu"]) for m in sep_json["materials"]] == [
        (1, "NeoHookean", 0.0), (2, "NeoHookean", 0.4), (3, "NeoHookean", 0.2),
        (4, "NeoHookean", 0.2)]
    assert sep_json["materials"][2]["E"] == pytest.approx(5 / 4, rel=1e-15)   # background's area
    assert sep_json["materials"][3]["E"] == pytest.approx(5 / 8, rel=1e-15)   # the bodies' area
