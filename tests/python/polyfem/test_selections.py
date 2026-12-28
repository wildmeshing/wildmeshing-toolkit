"""Tier 1 — expression grammar, polyfem_sim's region/filter selection plumbing, minimum
separation's collision sides, spec validation."""
import pytest

from wildmeshing.polyfem_ops import minimum_separation as ms
from wildmeshing.polyfem_ops import spec
from wildmeshing.polyfem_ops.mesh_core import (assign_selection_ids, normalize_selection,
                               parse_expression)


def _ev(expr, tags):
    pred, _ = parse_expression(expr)
    return pred(frozenset(tags))


def test_expression_grammar_matches_cpp_cases():
    # Mirrors wildmeshing-toolkit tests/test_expression_parser.cpp
    e = "A & (B | !C)"
    assert _ev(e, {"A"}) and not _ev(e, {"B"}) and not _ev(e, {"C"})
    assert _ev(e, {"A", "B"}) and not _ev(e, {"A", "C"}) and _ev(e, {"A", "B", "C"})
    e = "A & B & C"
    assert not _ev(e, {"A", "B"}) and _ev(e, {"A", "B", "C"})
    # The background is the label ambient here, a tag like any other: the polyfem readers see the
    # column the components write (io::collect_tags). '_', the empty set, is refused.
    assert _ev("ambient", {"ambient"}) and not _ev("ambient", {"A"})
    e = "!(ambient | C)"
    assert _ev(e, {"A"}) and not _ev(e, {"C"}) and not _ev(e, {"ambient"})
    with pytest.raises(ValueError):
        parse_expression("_")
    e = "A | B & C"          # precedence: A | (B & C)
    assert _ev(e, {"A"}) and not _ev(e, {"B"}) and _ev(e, {"B", "C"})


def test_expression_errors():
    for bad in ["a &", "(a", "a b", 5]:
        with pytest.raises(ValueError):
            parse_expression(bad)


def test_normalize_selection():
    assert normalize_selection("tag_0") == ("tag_0", None, None)
    assert normalize_selection(
        {"region": "a", "filter": "b", "id": 3}) == ("a", "b", 3)
    assert normalize_selection({"region": "a"}) == ("a", None, None)
    for bad in [["a", "b"], "  " and {"selection": ["a", "b"]},
                {"region": "a", "bogus": 1}, {"filter": "b"}, 5]:
        with pytest.raises(ValueError):
            normalize_selection(bad)


def test_assign_ids_dedupes_identical_selections():
    unique, ids = assign_selection_ids(
        [{"region": "A", "filter": "amb"},
         "B",
         {"region": "A", "filter": "amb"}])   # duplicate of the first
    assert ids == [1, 2, 1]
    assert len(unique) == 2


def test_assign_ids_reserves_explicit_and_conflicts():
    unique, ids = assign_selection_ids(
        ["A", {"region": "B", "id": 1}, {"region": "C", "id": 1}])
    assert ids == [2, 1, 1]                    # C shares B's body on purpose
    with pytest.raises(ValueError, match="conflicting"):
        assign_selection_ids([{"region": "A", "id": 1},
                              {"region": "A", "id": 2}])
    with pytest.raises(ValueError, match="explicit 'id'"):
        assign_selection_ids(["A"], require_ids=True)


def test_collision_pairs_dedup_and_pairs():
    # The same side reused across pairs is one side, one id: no user bookkeeping needed.
    sides, pairs = ms._normalize_collision_pairs(
        [["A & ambient", "B & ambient"], [" A & ambient ", "C & ambient"]])
    assert pairs == [[1, 2], [1, 3]]
    assert sides == ["A & ambient", "B & ambient", "C & ambient"]
    # a side with itself; a pair given twice, in either order, once
    sides, pairs = ms._normalize_collision_pairs([["A", "A"], ["A", "B"], ["B", "A"]])
    assert sides == ["A", "B"] and pairs == [[1, 1], [1, 2]]


def test_collision_pairs_shape_guard():
    for bad in ["ab", {"region": "A"}, ["only-one"], ["a", ""], ["a", {"region": "b"}]]:
        with pytest.raises(ValueError):
            ms._normalize_collision_pairs([bad])


def test_minimum_separation_spec():
    R = spec.load_spec("minimum_separation")
    p = spec.validate(R, {"input": "m.msh", "sep": 1e-3,
                          "collision_pairs": [["a & ambient", "b & ambient"]]})
    assert p["scale"] == 0.001
    assert not {"use_laplacian", "use_graph_laplacian", "normalize_penalties"} & set(p)
    for bad in [
        {"input": "m.msh", "sep": 1e-3, "collision_pairs": [["a"]]},
        {"input": "m.msh", "sep": "big", "collision_pairs": [["a", "b"]]},
        {"input": "m.msh", "sep": 1e-3,
         "collision_pairs": [["a", {"region": "b", "filter": "ambient"}]]},  # no filter
        {"input": "m.msh", "sep": 1e-3, "collision_pairs": [["a", "b"]],
         "useLaplacian": True},                                   # unknown key
    ]:
        with pytest.raises(ValueError):
            spec.validate(R, bad)


def test_both_name_their_newton_cap_max_nl_iterations():
    # One name for the cap on the Newton iterations of a PolyFEM solve (until 2026-12-15:
    # smoothing's max_iterations, separation's nl_max_iterations); separation's max_iterations
    # caps its outer loop.
    smoothing = spec.load_spec("laplacian_smoothing")
    separation = spec.load_spec("minimum_separation")
    required = {"input": "m.msh", "sep": 1e-3, "collision_pairs": [["a", "b"]]}
    assert spec.validate(smoothing, {"input": "m.msh", "t": 1.0})["max_nl_iterations"] == 1000
    p = spec.validate(separation, required)
    assert (p["max_nl_iterations"], p["max_iterations"], p["throw_on_nonconvergence"]) == (
        1000, 10, False)
    for rules, old in ((smoothing, {"input": "m.msh", "t": 1.0, "max_iterations": 5}),
                       (separation, dict(required, nl_max_iterations=5))):
        with pytest.raises(ValueError, match="unknown parameter"):
            spec.validate(rules, old)


def test_laplacian_smoothing_spec():
    R = spec.load_spec("laplacian_smoothing")
    p = spec.validate(R, {"input": "m.msh", "selection": "tag_0 & tag_1", "t": 1.0})
    assert spec.validate(R, {"input": "m.msh", "t": 1.0})["selection"] == ""  # every interface
    assert p["smooth_dimension"] == "codimension_1"
    assert p["free_selection"] == ""  # frees nothing
    assert p["amips_weight"] == 1e-3 and p["use_rest_pose"] is False  # AMIPS: regular cell
    assert p["smoothing_mode"] == "bilaplacian_c1"   # its two boundary rings pinned
    assert not {"materials", "use_laplacian", "smooth_positions", "output", "save_vtu",
                "continuation_steps", "boundary_enforce_C1"} & set(p)
    assert p["throw_on_nonconvergence"] is False
    with pytest.raises(ValueError):   # interfaces gave way to selection
        spec.validate(R, {"input": "m.msh", "interfaces": ["tag_0"]})
