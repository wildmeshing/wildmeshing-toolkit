"""wildmeshing.gui without a window (polyscope's mock backend): a pipeline built stage by stage
through the GUI's methods, run in its background thread, each stage reaching the viewer; an
edit marking the stage and its readers, and the rerun running only those; every panel widget
drawn, each tree node open, for each kind of option value (number, flag, choice, text, list,
reference)."""
import os
import time

import numpy as np
import pytest

polyscope = pytest.importorskip("polyscope")
import wildmeshing as wm  # noqa: E402
from wildmeshing import checkpoint, gui, pipeline, viewer  # noqa: E402
from wildmeshing.pipeline import Pipeline  # noqa: E402


def box(tmp_path):
    v = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]
    f = [(1, 4, 3), (1, 3, 2), (5, 6, 7), (5, 7, 8), (1, 2, 6), (1, 6, 5),
         (4, 8, 7), (4, 7, 3), (1, 5, 8), (1, 8, 4), (2, 3, 7), (2, 7, 6)]
    (tmp_path / "box.obj").write_text("".join(f"v {a} {b} {c}\n" for a, b, c in v)
                                      + "".join(f"f {a} {b} {c}\n" for a, b, c in f))


def run(b):
    b.start()
    b.thread.join()
    polyscope.show(1)  # one frame: the panel takes in what the run finished


def test_build_run_edit_and_draw(tmp_path, monkeypatch):
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)), str(tmp_path / "p.json"))
    b.add_input("box", "box.obj")
    b.add_stage("remesh", "isotropic_remeshing")
    # The required options; the first stage reads the input.
    assert b.stage("remesh")["options"] == {"input": {"from": "box", "output": "mesh"}}
    for key, value in {"length_rel": 0.3,
                       "eps_rel": 1e-2, "max_iterations": 2, "num_threads": 0,
                       "use_sample_envelope": False, "feature_fields": [],
                       "history_output": "h"}.items():
        b.set_option("remesh", key, value)
    b.add_stage("simplify", "qslim")
    assert b.stage("simplify")["options"]["input"] == {"from": "remesh", "output": "mesh"}
    b.set_option("simplify", "target_rel", 0.6)
    b.set_option("simplify", "eps_rel", {"from": "remesh", "option": "eps_rel"})
    b.add_stage("map", "tracking")
    assert "input" not in b.stage("map")["options"]  # tracking's is not the stage before
    b.set_option("map", "history", {"from": "remesh", "report": "history"})
    b.set_option("map", "operation", "info")
    with pytest.raises(ValueError):
        b.add_stage("remesh", "qslim")  # names are unique
    b.add_input("box2", "box.obj")
    assert b.names()[:2] == ["box", "box2"]  # the inputs come before the stages
    b.remove("box2")

    drawn = set()
    value = b._value
    monkeypatch.setattr(b, "_value", lambda name, label, v, pointer, rules, unset=None: (
        drawn.add((name, pointer)), value(name, label, v, pointer, rules, unset))[1])
    gui.run_window(b, "mock")  # three frames, nothing run yet
    assert drawn >= {("remesh", p) for p in ["/input", "/length_rel", "/max_iterations",
                                             "/use_sample_envelope", "/history_output"]} \
        | {("map", "/history"), ("map", "/operation"), ("simplify", "/eps_rel")}
    run(b)
    assert b.status == {"box": "file", "remesh": "run", "simplify": "run", "map": "run"}
    assert [s["name"] for s in b.viewer.stages] == ["box", "remesh", "simplify", "map"]
    # The last stage with a mesh is shown alone; the tracking run after it has none to show.
    assert [s["shown"] for s in b.viewer.stages] == [False, False, True, True]
    assert [s["folder"] for s in b.viewer.stages] == ["inputs", None, None, None]
    remesh = b.viewer.stages[1]
    (entry,) = remesh["correspondences"]  # the history's, its input found through the reference
    b.viewer._build(remesh, entry)
    # A stage added now reads simplify: the tracking run after it returned no mesh, and simplify
    # no envelope.
    assert b._chained("topological_offset") == {"input": {"from": "simplify", "output": "mesh"}}
    assert entry["built"] and entry["error"] is None
    b.log_stage = "remesh"
    assert b._log_lines()

    b.set_option("simplify", "target_rel", 0.8)
    assert b.status["simplify"] == "edited" and b.status["map"] == "run"
    with pytest.raises(ValueError):
        b.remove("remesh")  # read by simplify and map
    polyscope.show(1)  # the panel with an edited stage, the references' keys now known
    run(b)
    assert b.status == {"box": "memory", "remesh": "memory", "simplify": "run", "map": "memory"}

    # A rename: every reference follows, the readers rerun (the mesh name is in their keys), the
    # input itself stays where it is, in the pipeline and in the view.
    b.rename("box", "cube")
    assert b.stage("remesh")["options"]["input"] == {"from": "cube", "output": "mesh"}
    assert b.viewer.stages[0]["name"] == "cube"
    run(b)
    assert b.status == {"cube": "memory", "remesh": "run", "simplify": "run", "map": "run"}
    with pytest.raises(ValueError):
        b.rename("cube", "remesh")

    b.save(str(tmp_path / "p.json"))
    assert Pipeline.load(str(tmp_path / "p.json")).stages == b.pipeline.stages
    b.remove("map")
    assert [s["name"] for s in b.viewer.stages] == ["cube", "remesh", "simplify"]


def test_label_options_and_the_inputs_table(tmp_path, monkeypatch):
    """A label option names the labels of the mesh the stage reads, marked once that mesh is
    made; a stage naming its inputs lists their names and marks nothing; its per-input lists
    are one table with `input`, a row added or removed in all of them."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_input("wire", "box.obj")
    b.add_stage("mesh", "simwild")
    b.set_option("mesh", "input_type", ["volume"])  # shorter than input: a "+" in its column
    assert b.labels("mesh") == (["box", "wire"], False)  # its inputs' names, never all known
    priority = b.spec("simwild")[0]["/tag_priority/*"]
    assert priority["labels"] == "existing"  # the C++ spec's key, through wm.spec
    assert b.label_problem("mesh", priority, "zz") is None
    b.add_stage("offset", "topological_offset")
    rules = b.spec("topological_offset")[0]
    selection, protected = rules["/offsets/*/selection"], rules["/protected_tags"]
    assert b.labels("offset") == ([], False)  # mesh has not run
    assert b.label_problem("offset", selection, "zz") is None
    # mesh made: a tet tagged box, a curve tagged wire.
    b.pipeline.results["mesh"] = {"key": "k", "report": {}, "outputs": {"mesh": {"cells": {
        "tetrahedron": {"attributes": {"tags": {"values": [[1, 0]], "labels": ["box", "ambient"]}}},
        "edge": {"attributes": {"tags": {"values": [[1]], "labels": ["wire"]}}}}}}}
    assert b.labels("offset") == (["box", "ambient", "wire"], True)
    assert b.label_problem("offset", selection, "box | !wire") is None
    assert b.label_problem("offset", selection, "box | zz") == "unknown label"
    assert b.label_problem("offset", selection, "box |").startswith("not a tag expression")
    assert b.label_problem("offset", protected, "zz") == "unknown label"
    b.set_option("offset", "offsets", [{"selection": "box | zz"}])
    b.set_option("offset", "protected_tags", "wire | zz")

    drawn, red = set(), set()
    value = b._value
    monkeypatch.setattr(b, "_value", lambda name, label, v, pointer, rules, unset=None: (
        drawn.add((name, pointer)), value(name, label, v, pointer, rules, unset))[1])
    imgui = pytest.importorskip("polyscope.imgui")
    coloured = imgui.TextColored
    monkeypatch.setattr(imgui, "TextColored", lambda c, text: (red.add(text), coloured(c, text)))
    gui.run_window(b, "mock")
    assert drawn >= {("mesh", "/input/*"), ("mesh", "/input_names/*"), ("mesh", "/input_type/*"),
                     ("offset", "/offsets"), ("offset", "/protected_tags")}
    assert ("mesh", "/input") not in drawn  # the table draws its entries
    assert red == {"unknown label: the stage can name box, ambient, wire"}
    # Typed in, a label's text is not checked: each keystroke is a new text, which the parser
    # would read and log ("Tag name teeth_mandibl does not exist!" for each prefix of a name).
    red.clear()
    parsed, active, problem = [], imgui.IsItemActive, gui._expression_problem
    monkeypatch.setattr(imgui, "IsItemActive", lambda: True)
    monkeypatch.setattr(gui, "_expression_problem", lambda expr, labels: parsed.append(expr))
    gui.run_window(b, "mock")
    assert not parsed and not red
    monkeypatch.setattr(imgui, "IsItemActive", active)
    monkeypatch.setattr(gui, "_expression_problem", problem)

    b.append_stage_input("mesh")
    options = b.stage("mesh")["options"]
    assert options["input"][2] == {"from": "wire", "output": "mesh"}
    assert options["input_names"] == ["box", "wire", ""] and options["input_type"] == ["volume"]
    b.remove_stage_input("mesh", 0)
    assert [r["from"] for r in options["input"]] == ["wire", "wire"]
    assert options["input_names"] == ["wire", ""] and options["input_type"] == []


def test_nested_values_follow_the_spec(tmp_path, monkeypatch):
    """A value the spec types below its top -- pairs, objects, rows of a matrix -- is drawn item
    by item, each as its rule types it, a label item with its dropdown of labels; a new item is
    one its rule takes; "x" and "+" keep a list within its min and max."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("mesh", "simwild")
    b.add_stage("fix", "simwild")
    rules = b.spec("simwild")[0]
    assert gui._new(rules, "/resolve_overlaps_tags/*") == ["", ""]  # min 2
    assert gui._new(rules, "/quality_field/*") == {"tags": "", "quality": 0.0}  # its required
    b.set_option("mesh", "input_transform", [[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]])
    b.set_option("fix", "input", [{"from": "mesh", "output": "mesh"}])
    b.set_option("fix", "resolve_overlaps_tags", [["box", "zz"]])
    b.set_option("fix", "quality_field", [{"tags": "box", "quality": 2.0}])
    b.set_option("fix", "sizing_field", [{"tags": "box", "length_rel": 0.1}])
    b.pipeline.results["mesh"] = {"key": "k", "report": {}, "outputs": {"mesh": {"cells": {
        "tetrahedron": {"attributes": {"tags": {"values": [[1, 0]],
                                                "labels": ["box", "ambient"]}}}}}}}

    drawn, buttons, dropdowns = set(), [], {}
    value = b._value
    monkeypatch.setattr(b, "_value", lambda name, label, v, pointer, rules, unset=None: (
        drawn.add((name, pointer)), value(name, label, v, pointer, rules, unset))[1])
    imgui = pytest.importorskip("polyscope.imgui")
    small, combo = imgui.SmallButton, imgui.Combo
    clicks = {"fix/quality_field/append", "fix/sizing_field/0/add"}  # once each

    def clicked(label):
        hit = next((c for c in clicks if label.endswith(c)), None)
        clicks.discard(hit)
        return hit is not None

    monkeypatch.setattr(imgui, "SmallButton", lambda label: (
        buttons.append(label), small(label))[1] or clicked(label))
    monkeypatch.setattr(imgui, "Combo", lambda label, i, items: (
        dropdowns.__setitem__(label, list(items)),
        (True, 0) if clicked(label) else combo(label, i, items))[1])
    gui.run_window(b, "mock")
    assert drawn >= {("fix", "/resolve_overlaps_tags/*/*"), ("fix", "/quality_field/*/tags"),
                     ("fix", "/quality_field/*/quality"), ("fix", "/sizing_field/*/length_rel"),
                     ("mesh", "/input_transform/*/*/*")}
    # Both items of the pair have the labels of the mesh fix reads.
    pair = [k for k in dropdowns if k.startswith("##labels") and "resolve_overlaps_tags/0/" in k]
    assert len(pair) == 2 and all(dropdowns[k] == ["box", "ambient"] for k in pair)
    # A pair has neither "x" nor "+" of its own (min = max = 2); the list of pairs has both.
    assert not [x for x in buttons if "resolve_overlaps_tags/0/" in x]
    assert any(x.endswith("fix/resolve_overlaps_tags/append") for x in buttons)
    # A matrix: every field at once, no row with an "x" or a "+" of its own.
    assert not [x for x in buttons if "mesh/input_transform/0/" in x]
    options = b.stage("fix")["options"]
    assert options["quality_field"] == [{"tags": "box", "quality": 2.0},
                                        {"tags": "", "quality": 0.0}]
    assert options["sizing_field"] == [{"tags": "box", "length_rel": 0.1, "length": -1.0}]
    assert not clicks


def test_the_widgets_of_a_list_entry_have_ids_of_their_own(tmp_path, monkeypatch):
    """Every widget drawn for a list's entries -- here sizing_field's: an item's label option, its
    dropdown of labels, its "x", the item's "+" -- has an ImGui ID of its own. Dear ImGui hashes
    only what follows the last "###" of a label, and until 2026-12-01 an entry's label began with
    "##", which every label built on it after its own "##" turned into "####": a field's text box,
    its dropdown and its "x" hashed alike, and ImGui reported conflicting IDs."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("mesh", "simwild")
    b.add_stage("fix", "simwild")
    b.set_option("fix", "input", [{"from": "mesh", "output": "mesh"}])
    b.set_option("fix", "sizing_field", [{"tags": "box", "length_rel": 0.1}])
    b.pipeline.results["mesh"] = {"key": "k", "report": {}, "outputs": {"mesh": {"cells": {
        "tetrahedron": {"attributes": {"tags": {"values": [[1, 0]],
                                                "labels": ["box", "ambient"]}}}}}}}

    labels = set()
    imgui = pytest.importorskip("polyscope.imgui")
    for widget in ["InputText", "Combo", "SmallButton", "Checkbox", "InputInt", "InputDouble"]:
        draw = getattr(imgui, widget)
        monkeypatch.setattr(imgui, widget, lambda label, *a, draw=draw, **k: (
            labels.add(label), draw(label, *a, **k))[1])
    gui.run_window(b, "mock")

    def imgui_id(label):  # the text Dear ImGui hashes into the widget's ID
        return label[label.rfind("###"):] if "###" in label else label

    entry = {label for label in labels if "sizing_field/0" in label}
    # The entry's tags: its text box and its dropdown of labels; length_rel and its "x".
    assert any(label.startswith("##labels") for label in entry) and len(entry) >= 4
    assert len({imgui_id(label) for label in entry}) == len(entry)


def test_the_view_numbers_a_stage_as_the_pipeline_does(tmp_path, monkeypatch):
    """A stage's row in the view shows its number in the pipeline, whatever its place in the
    view, and an input's row no number. Until 2026-12-01 the view numbered its rows by their place
    in its own list, the inputs' included: the first stage after three inputs showed as "4."."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    for name in ["a", "b", "c"]:
        b.add_input(name, "box.obj")
    b.add_stage("mesh", "simwild")
    b.add_stage("fix", "simwild")
    gui.run_window(b, "mock")
    mesh = pipeline.read_input(str(tmp_path / "box.obj"))
    for name in ["a", "b", "c", "fix", "mesh"]:  # "fix" shown first, as if it had run alone
        b.viewer.set_stage(name, {"mesh": mesh}, {}, folder=b._folder(name))

    rows = []
    node = viewer._node
    monkeypatch.setattr(viewer, "_node", lambda psim, label: (rows.append(label),
                                                              node(psim, label))[1])
    polyscope.show(1)
    # The view's rows: "##stage" ids; the pipeline panel's are "###stage" ids.
    assert {row.split("##")[0] for row in rows if "##stage" in row and "###" not in row} == {
        "a", "b", "c", "1. mesh", "2. fix"}


def test_the_polyfem_operations_are_stages_drawn_as_their_spec_types_them(tmp_path, monkeypatch):
    """With PolyFEM built in, "new stage" lists the PolyFEM operations; a selection is a label
    expression with its dropdown of labels, smoothing's and separation's collision sides alike; a
    section PolyFEM checks (an object of any keys) is one JSON box."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("mesh", "simwild")
    b.add_stage("smooth", "laplacian_smoothing")
    b.add_stage("push", "minimum_separation")
    b.add_stage("sim", "polyfem_sim")
    assert b.stage("smooth")["options"]["input"] == {"from": "mesh", "output": "mesh"}
    assert b.stage("sim")["options"]["bodies"] == [""]  # min 1
    rules = b.spec("minimum_separation")[0]
    assert gui._new(rules, "/collision_pairs/*/*") == ""  # a string
    b.set_option("smooth", "selection", "box & ambient")
    b.set_option("push", "collision_pairs", [["box & ambient", "box"]])
    b.set_option("sim", "materials", {"box": {"type": "NeoHookean", "E": 1e6}})
    for name in ("push", "sim"):  # labels known: mesh ran
        b.set_option(name, "input", {"from": "mesh", "output": "mesh"})
    b.pipeline.results["mesh"] = {"key": "k", "report": {}, "outputs": {"mesh": {"cells": {
        "tetrahedron": {"attributes": {"tags": {"values": [[1, 0]],
                                                "labels": ["box", "ambient"]}}}}}}}

    drawn, dropdowns, boxes = set(), {}, []
    value = b._value
    monkeypatch.setattr(b, "_value", lambda name, label, v, pointer, rules, unset=None: (
        drawn.add((name, pointer)), value(name, label, v, pointer, rules, unset))[1])
    json_box = b._json
    monkeypatch.setattr(b, "_json", lambda key, label, v: (
        boxes.append(key), json_box(key, label, v))[1])
    imgui = pytest.importorskip("polyscope.imgui")
    combo = imgui.Combo
    monkeypatch.setattr(imgui, "Combo", lambda label, i, items: (
        dropdowns.__setitem__(label, list(items)), combo(label, i, items))[1])
    gui.run_window(b, "mock")
    assert {"laplacian_smoothing", "minimum_separation", "polyfem_sim"} <= set(
        dropdowns["new stage"])
    assert drawn >= {("smooth", "/selection"), ("push", "/collision_pairs/*/*"),
                     ("sim", "/materials"), ("sim", "/bodies/*")}
    assert ("sim", "/materials/box") not in drawn and any(k.endswith("materials") for k in boxes)
    for path in ["smooth/selection", "collision_pairs/0/0", "collision_pairs/0/1", "bodies/0"]:
        found = [k for k in dropdowns if k.startswith("##labels") and path in k]
        assert found and all(dropdowns[k] == ["box", "ambient"] for k in found), path


def test_a_frozen_region_takes_axes_in_the_window(tmp_path, monkeypatch):
    """A selection drawn as its text (a string its rule also takes as an object of one required
    field) has "+", a dropdown of that object's optional fields: one chosen makes the text the
    object's region, beside it the field chosen at its new value."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("mesh", "simwild")
    b.add_stage("push", "minimum_separation")
    rules = b.spec("minimum_separation")[0]
    assert gui._widens(rules["/frozen_regions/*"]) == ["axes"]
    assert gui._widens(rules["/collision_pairs/*/*"]) == []  # a string alone
    assert gui._widens(rules["/materials/*/selection"]) == []  # a string alone
    assert gui._widens(b.spec("polyfem_sim")[0]["/boundary_conditions"]) == []  # JSON
    b.set_option("push", "frozen_regions", ["box", {"region": "box", "axes": "z"}])

    imgui = pytest.importorskip("polyscope.imgui")
    combo, dropdowns, picked = imgui.Combo, {}, []

    def pick(label, i, items):  # "axes" in the first region's "+", once
        dropdowns[label] = list(items)
        if "frozen_regions" in label and label.endswith("/0/widen") and not picked:
            picked.append(label)
            return True, list(items).index("axes")
        return combo(label, i, items)
    monkeypatch.setattr(imgui, "Combo", pick)
    gui.run_window(b, "mock")
    assert len(picked) == 1
    assert b.stage("push")["options"]["frozen_regions"] == [
        {"region": "box", "axes": ""}, {"region": "box", "axes": "z"}]
    widened = {k: v for k, v in dropdowns.items() if k.endswith("/widen")}
    # one "+": on the first region, a string; none on the second, already an object
    assert [v for k, v in widened.items() if "frozen_regions" in k] == [["axes"]]
    polyscope.clear_user_callback()


def test_a_window_error_is_shown_and_the_window_stays(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("remesh", "isotropic_remeshing")

    def broken(stage):
        raise RuntimeError("drawn wrong")
    monkeypatch.setattr(b, "_options", broken)
    gui.run_window(b, "mock")  # three frames, each failing inside the stage's tree node
    assert b.message == "window error: RuntimeError: drawn wrong"
    assert capsys.readouterr().err.count("RuntimeError: drawn wrong") == 1  # once, repeated


def test_save_asks_before_overwriting_a_file_changed_since_it_was_read(tmp_path, monkeypatch):
    path = str(tmp_path / "p.json")
    b = gui.Gui(Pipeline([], str(tmp_path)), path)
    b.save(path)
    b.save(path)  # the file as this window wrote it
    other = gui.Gui(Pipeline.load(path), path)  # a second window on the same file
    other.add_input("box", "box.obj")
    other.save(path)
    with pytest.raises(ValueError, match="changed on disk"):
        b.save(path)
    assert Pipeline.load(path).inputs == {"box": "box.obj"}  # the other window's save kept
    (tmp_path / "q.json").write_text("{}")
    with pytest.raises(ValueError, match="has not read"):
        b.save(str(tmp_path / "q.json"))
    assert (tmp_path / "q.json").read_text() == "{}"
    b.save(str(tmp_path / "q.json"), overwrite=True)
    assert Pipeline.load(str(tmp_path / "q.json")).inputs == {}
    b.save(str(tmp_path / "r.json"))  # a new file
    b.save(str(tmp_path / "r.json"))
    # A window opened on no file has read none: not the pipeline.json in the current folder.
    monkeypatch.chdir(tmp_path)
    (tmp_path / "pipeline.json").write_text("{}")
    with pytest.raises(ValueError, match="has not read"):
        gui.Gui(Pipeline([], str(tmp_path))).save("pipeline.json")

    # In the window: "save" over r.json, changed since, asks; "cancel" keeps the file as it is,
    # "overwrite" writes it.
    path = b.path
    other = gui.Gui(Pipeline.load(path), path)
    other.add_input("box", "box.obj")
    other.save(path)
    imgui = pytest.importorskip("polyscope.imgui")
    button = imgui.Button
    clicks, seen = ["save", "cancel", "save", "overwrite"], []

    def click(label):
        pressed = button(label)
        if clicks and label == clicks[0]:
            seen.append((clicks.pop(0), b.asking, b.message, Pipeline.load(path).inputs))
            return True
        return pressed
    monkeypatch.setattr(imgui, "Button", click)
    gui.run_window(b, "mock")
    assert not clicks
    assert seen[1][1] == "changed on disk since this window read or saved it"
    assert seen[2][2:] == ("not saved", {"box": "box.obj"})
    assert b.message == f"saved {path}" and Pipeline.load(path).inputs == {}


def test_a_stage_line_has_its_buttons_folded_or_not(tmp_path, monkeypatch):
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("a", "isotropic_remeshing")
    b.add_stage("b", "isotropic_remeshing")
    imgui = pytest.importorskip("polyscope.imgui")
    small, buttons = imgui.SmallButton, []
    monkeypatch.setattr(imgui, "SmallButton", lambda label: (
        buttons.append(label), small(label))[1] or label in ("x##removeb", "log##loga"))
    collapse, folds = imgui.SetNextWindowCollapsed, []
    monkeypatch.setattr(imgui, "SetNextWindowCollapsed", lambda *a: (
        folds.append(a[0]), collapse(*a))[1])
    gui.run_window(b, "mock")  # every stage folded
    assert {"run##runa", "log##loga", "x##removea"} <= set(buttons)
    assert [s["name"] for s in b.pipeline.stages] == ["a"]
    assert b.log_stage == "a" and False in folds  # "log" unfolds the log window
    # Unfolded, a stage removed from its line draws nothing more.
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    b.add_stage("b", "isotropic_remeshing")
    gui.run_window(b, "mock")
    assert [s["name"] for s in b.pipeline.stages] == ["a"]
    assert not b.message.startswith("window error")


def test_while_a_run_goes_on_the_stages_browse_but_do_not_edit(tmp_path, monkeypatch):
    """A run reads the stages as it goes: while it does, every edit is off -- an option's value,
    "+" for another, a stage's "run", "^", "x" and save field, the inputs, a new stage -- and the
    rest stays on: a stage's fold, "other options" and its filter, "log", "save checkpoint", the
    pipeline file's "save", "stop". With no run, the edits are on again."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    for name in ["a", "b", "c"]:
        b.add_stage(name, "isotropic_remeshing")
    b.set_option("c", "length_rel", 0.3)
    b.pipeline.results["c"] = {"key": "k", "report": {}, "outputs": {}, "log": None}
    imgui = pytest.importorskip("polyscope.imgui")
    off, drawn = [], {}  # the BeginDisabled stack; each widget's label: whether drawn disabled
    begin, end = imgui.BeginDisabled, imgui.EndDisabled
    monkeypatch.setattr(imgui, "BeginDisabled", lambda disabled=True: (
        off.append(disabled), begin(disabled))[1])
    monkeypatch.setattr(imgui, "EndDisabled", lambda: (off.pop(), end())[1])
    for widget in ["TreeNode", "SmallButton", "Button", "InputText", "InputTextWithHint",
                   "InputDouble", "Combo"]:
        draw = getattr(imgui, widget)
        monkeypatch.setattr(imgui, widget, lambda label, *a, draw=draw, **k: (
            drawn.__setitem__(label, any(off)), draw(label, *a, **k))[1])
    edits = ["run##runc", "^##upc", "x##removec", "length_rel##c/length_rel", "##savec",
             "##namebox", "new stage"]
    browsing = ["###stagec", "log##logc", "##otherc", "filter##filterc",
                "save checkpoint##checkpointc", "save"]

    def disabled(label):  # the first widget drawn whose label ends so
        return next(was for drawn_label, was in drawn.items() if drawn_label.endswith(label))
    b.running = lambda: True
    gui.run_window(b, "mock")
    assert not b.message.startswith("window error") and not off
    added = next(label for label in drawn if label.startswith("+##addc/"))
    assert all(disabled(label) for label in edits + [added])
    assert not any(disabled(label) for label in browsing + ["stop"])
    drawn.clear()
    b.running = lambda: False
    polyscope.show(1)
    assert not any(disabled(label) for label in edits + browsing + [added])


def test_a_stage_goes_in_between_and_moves_along_its_chain(tmp_path, monkeypatch):
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("mesh", "simwild")
    b.add_stage("fix", "simwild")
    b.add_stage("offset", "topological_offset")
    eps = {"from": "mesh", "option": "eps"}
    b.set_option("offset", "envelope_size", eps)  # not the chain: it stays

    def order():
        return [s["name"] for s in b.pipeline.stages]

    def reads(name):
        """The stage its input's mesh and its envelope come from."""
        options = b.stage(name)["options"]
        mesh = options["input"][0] if isinstance(options["input"], list) else options["input"]
        return mesh["from"], options.get("envelope", {}).get("from")
    assert reads("fix") == ("mesh", "mesh") and reads("offset") == ("fix", "fix")

    # In between: after fix, before offset, which reads it instead.
    b.add_stage("seal", "simwild", after="fix")
    assert order() == ["mesh", "fix", "seal", "offset"]
    assert reads("seal") == ("fix", "fix") and reads("offset") == ("seal", "seal")

    # One place up: the two swap places in the chain.
    b.status = {"fix": "run", "seal": "run", "offset": "run"}
    b.move_stage("offset", up=True)
    assert order() == ["mesh", "fix", "offset", "seal"]
    assert reads("offset") == ("fix", "fix") and reads("seal") == ("offset", "offset")
    assert b.stage("offset")["options"]["envelope_size"] == eps
    assert b.status == {"fix": "run", "seal": "edited", "offset": "edited"}
    b.move_stage("offset", up=False)
    assert order() == ["mesh", "fix", "seal", "offset"]
    assert reads("seal") == ("fix", "fix") and reads("offset") == ("seal", "seal")

    # A reference that is not the stage before it stays; each of input and envelope apart.
    b.set_option("seal", "input", [{"from": "mesh", "output": "mesh"}])
    b.move_stage("seal", up=True)
    assert order() == ["mesh", "seal", "fix", "offset"]
    assert reads("seal") == ("mesh", "mesh")  # its envelope read fix, the stage before it
    assert reads("fix") == ("seal", "seal") and reads("offset") == ("fix", "fix")

    # The first stage stays first; a move leaving a reference to a stage below is refused.
    with pytest.raises(ValueError, match="reads the inputs"):
        b.move_stage("seal", up=True)
    with pytest.raises(ValueError, match="reads the inputs"):
        b.move_stage("mesh", up=False)
    with pytest.raises(ValueError, match="last"):
        b.move_stage("offset", up=False)
    b.set_option("offset", "envelope_size", {"from": "fix", "option": "eps"})
    stages = [dict(s, options=dict(s["options"])) for s in b.pipeline.stages]
    with pytest.raises(ValueError, match="offset reads fix, which would be below it"):
        b.move_stage("offset", up=True)
    assert b.pipeline.stages == stages

    # The window: "^" on a stage's line; "add stage" after the stage chosen, then after the one
    # just added.
    imgui = pytest.importorskip("polyscope.imgui")
    small, button, combo = imgui.SmallButton, imgui.Button, imgui.Combo
    clicks = {"^##upfix", "add stage"}
    monkeypatch.setattr(imgui, "SmallButton", lambda label: (
        small(label), label in clicks and not clicks.discard(label))[1])
    monkeypatch.setattr(imgui, "Button", lambda label: (
        button(label), label in clicks and not clicks.discard(label))[1])
    chosen = ["seal"]  # once: then the window keeps what it has
    monkeypatch.setattr(imgui, "Combo", lambda label, k, items: (
        (True, items.index(chosen.pop())) if label == "after##new" and chosen
        else combo(label, k, items)))
    b.new.update(name="smooth", kind=pipeline.components().index("simwild"))
    gui.run_window(b, "mock")
    assert order() == ["mesh", "fix", "seal", "smooth", "offset"]
    # seal read mesh, the stage before it: it reads fix now
    assert reads("fix") == ("mesh", "mesh") and reads("seal") == ("fix", "fix")
    assert reads("smooth") == ("seal", "seal") and reads("offset") == ("smooth", "smooth")
    assert b.new["after"] == "smooth"  # the next one goes after it

    # Removed from the chain: the stage after it reads what it read. One another reference
    # reads, and the first stage while anything reads it, stay.
    b.remove("smooth")
    assert order() == ["mesh", "fix", "seal", "offset"] and reads("offset") == ("seal", "seal")
    with pytest.raises(ValueError, match="offset reads fix$"):
        b.remove("fix")  # offset's envelope_size
    with pytest.raises(ValueError, match="mesh is read by"):
        b.remove("mesh")
    assert order() == ["mesh", "fix", "seal", "offset"]


def typed_and_clicked(monkeypatch, shown):
    """The panel's path fields and buttons driven by hand: text typed into a field (typing:
    label -> text) lets go of it in the frame it is typed; a button whose label leads `clicks` is
    clicked, once. Each path field's (hint, value) as drawn is appended to shown[label]."""
    imgui = pytest.importorskip("polyscope.imgui")
    field, let_go, button = imgui.InputTextWithHint, imgui.IsItemDeactivatedAfterEdit, \
        imgui.Button
    typing, clicks, released = {}, [], []

    def text(label, hint, value):
        shown.setdefault(label, []).append((hint, value))
        if label in typing:
            released.append(True)
            return True, typing.pop(label)
        return field(label, hint, value)

    def click(label):
        pressed = button(label)
        if clicks and label == clicks[0]:
            clicks.pop(0)
            return True
        return pressed
    monkeypatch.setattr(imgui, "InputTextWithHint", text)
    monkeypatch.setattr(imgui, "IsItemDeactivatedAfterEdit",
                        lambda: bool(released and released.pop()) or let_go())
    monkeypatch.setattr(imgui, "Button", click)
    return typing, clicks


def test_save_checkpoint_writes_the_shown_result_and_keeps_its_path(tmp_path, monkeypatch):
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)), str(tmp_path / "p.json"))
    b.add_input("box", "box.obj")
    b.add_stage("remesh", "isotropic_remeshing")
    for key, value in {"length_rel": 0.3, "eps_rel": 1e-2, "max_iterations": 2,
                       "num_threads": 0}.items():
        b.set_option("remesh", key, value)
    with pytest.raises(ValueError, match="run it first"):
        b.save_checkpoint("remesh", "remesh.msh")
    gui.run_window(b, "mock")  # the panel takes in what the run finishes
    run(b)
    result = b.pipeline.results["remesh"]
    b.save_checkpoint("remesh", "out/remesh.msh")
    stem = str(tmp_path / "out" / "remesh")
    record = checkpoint.verified(stem)
    assert record["key"] == result["key"] and record["component"] == "isotropic_remeshing"
    assert np.array_equal(checkpoint.load(stem)["mesh"]["V"],
                          result["outputs"]["mesh"]["V"])
    assert os.path.exists(f"{stem}.log")
    # The path is the stage's save, which the pipeline file keeps once saved; not an edit.
    assert b.stage("remesh")["save"] == "out/remesh" and not (tmp_path / "p.json").exists()
    assert b.status["remesh"] == "run"
    b.save_checkpoint("remesh", "out/remesh")  # with or without .msh; it holds this result
    checkpoint.save(result["outputs"], str(tmp_path / "other"), key="another result")
    with pytest.raises(ValueError, match="already there"):
        b.save_checkpoint("remesh", "other.msh")
    b.save_checkpoint("remesh", "other", overwrite=True)
    assert checkpoint.verified(str(tmp_path / "other"))["key"] == result["key"]
    b.save(str(tmp_path / "p.json"))
    assert Pipeline.load(str(tmp_path / "p.json")).stages[0]["save"] == "other"
    b.set_save("remesh", "")
    assert "save" not in b.stage("remesh")

    # In the window: none set, the field shows the stage's name as its hint, and "save
    # checkpoint" writes there and sets it. Typed, the field sets the save once it lets go; over a
    # file holding another result, "save checkpoint" asks, and "overwrite" writes.
    shown = {}
    typing, clicks = typed_and_clicked(monkeypatch, shown)
    polyscope.show(1)
    assert shown["##saveremesh"][-1] == ("remesh.msh", "")
    clicks.append("save checkpoint##checkpointremesh")
    polyscope.show(1)
    assert b.message == "saved remesh.msh" and b.stage("remesh")["save"] == "remesh"
    assert checkpoint.verified(str(tmp_path / "remesh"))["key"] == result["key"]
    checkpoint.save(result["outputs"], str(tmp_path / "foreign"), key="another result")
    typing["##saveremesh"] = "foreign.msh"
    polyscope.show(2)
    assert b.stage("remesh")["save"] == "foreign"
    assert shown["##saveremesh"][-1] == ("remesh.msh", "foreign.msh")
    # It asks: "overwrite" is the popup's (opened and answered in one show(): the mock closes a
    # popup between two).
    clicks += ["save checkpoint##checkpointremesh", "overwrite"]
    polyscope.show(2)
    assert not clicks and b.message == "saved foreign.msh"
    assert checkpoint.verified(str(tmp_path / "foreign"))["key"] == result["key"]
    typing["##saveremesh"] = ""
    polyscope.show(1)
    assert "save" not in b.stage("remesh")


def test_a_simulation_stage_has_a_frames_field_that_sets_save_frames(tmp_path, monkeypatch):
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)), str(tmp_path / "p.json"))
    b.add_input("box", "box.obj")
    b.add_stage("remesh", "isotropic_remeshing")
    b.add_stage("sim", "polyfem_sim")
    with pytest.raises(ValueError, match="only a simulation"):
        b.set_frames("remesh", "f")
    with pytest.raises(ValueError, match="run it first"):
        b.save_frames("sim", "f")
    # The simulation's result, without PolyFEM: a tet, and its one frame moved up by 0.5.
    tet = {"V": np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float),
           "vertex_attributes": {"displacement_1": np.tile([0.0, 0.0, 0.5], (4, 1))},
           "cells": {"tetrahedron": {"connectivity": np.array([[0, 1, 2, 3]]),
                                     "attributes": {}}}}
    b.pipeline.results["sim"] = {"outputs": {"mesh": tet}, "report": {"time": [0.1]},
                                 "key": "result key", "source": "run", "log": None}

    # Only the simulation has the field. None set, "write frames" writes into the hint's
    # folder and sets it; typed, the field sets the folder; over frames the stage did not
    # write, "write frames" asks; emptied, none.
    shown = {}
    typing, clicks = typed_and_clicked(monkeypatch, shown)
    gui.run_window(b, "mock")
    assert shown["##save_framessim"][-1] == ("sim_frames", "")
    assert "##save_framesremesh" not in shown and "##saveremesh" in shown
    clicks.append("write frames##framessim")
    polyscope.show(1)
    assert b.message == "saved sim_frames" and b.stage("sim")["save_frames"] == "sim_frames"
    assert sorted(os.listdir(tmp_path / "sim_frames")) == ["sim.pvd", "sim_1.vtu",
                                                           "sim_frames.json"]
    typing["##save_framessim"] = "out/f"
    polyscope.show(2)
    assert b.stage("sim")["save_frames"] == "out/f"
    assert shown["##save_framessim"][-1] == ("sim_frames", "out/f")
    (tmp_path / "out" / "f").mkdir(parents=True)
    (tmp_path / "out" / "f" / "sim.pvd").write_text("not this stage's")
    clicks += ["write frames##framessim", "overwrite"]  # it asks, as the checkpoint's does
    polyscope.show(2)
    assert not clicks and b.message == "saved out/f"
    assert 'file="sim_1.vtu"' in (tmp_path / "out" / "f" / "sim.pvd").read_text()
    b.save(str(tmp_path / "p.json"))
    assert Pipeline.load(str(tmp_path / "p.json")).stages[1]["save_frames"] == "out/f"
    typing["##save_framessim"] = ""
    polyscope.show(1)
    assert "save_frames" not in b.stage("sim")


def slow(b, name):
    """A remeshing of the box that runs for seconds: one to stop, or to end, while it runs."""
    b.add_stage(name, "isotropic_remeshing")
    for key, value in {"length_rel": 0.01, "eps_rel": 1e-2, "max_iterations": 10,
                       "num_threads": 0}.items():
        b.set_option(name, key, value)


def started(b):
    """The run's component process, once it is up."""
    while b.pipeline.child is None or not b.pipeline.child.is_alive():
        assert b.running()
        time.sleep(0.01)
    return b.pipeline.child


def test_stop_ends_the_running_stage_and_the_run(tmp_path):
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    slow(b, "slow")
    b.add_stage("simplify", "qslim")
    gui.run_window(b, "mock")
    b.start()
    child = started(b)
    b.pipeline.stop()
    b.thread.join()
    polyscope.show(1)
    assert not child.is_alive()
    assert b.status == {"box": "file", "slow": "stopped"} and b.message == "stopped at slow"
    with open(b.logs["slow"]) as f:
        assert f.read().endswith("stopped\n")
    assert [f for f in os.listdir(b.pipeline.cache) if not f.endswith(".log")] == []


def test_a_crash_fails_only_its_stage(tmp_path):
    # A process ending without a result -- here killed, as an abort in C++ ends it.
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    slow(b, "slow")
    gui.run_window(b, "mock")
    b.start()
    started(b).kill()
    b.thread.join()
    polyscope.show(1)
    assert b.status["slow"] == "failed" and b.log_stage == "slow"
    with open(b.logs["slow"]) as f:
        assert "without a result" in f.read()


def test_the_log_window_colours_clears_and_follows(tmp_path, monkeypatch):
    # The spdlog level's colour; else the ANSI colour; else none, the theme's.
    assert gui._colored("[12:16:05.031] [wmtk] [warning] w") == (
        "[12:16:05.031] [wmtk] [warning] w", gui.LEVELS["warning"])
    assert gui._colored("[12:16:05.031] [wmtk] [info] i")[1] is None
    assert gui._colored("[t] [wmtk] [\x1b[31merror\x1b[m] e") == ("[t] [wmtk] [error] e",
                                                                   gui.LEVELS["error"])
    assert gui._colored("\x1b[1;32mgreen\x1b[0m") == ("green", gui.SGR[32])
    assert gui._colored("========it 0========") == ("========it 0========", None)

    log = tmp_path / "s.log"
    log.write_text("one\n[t] [wmtk] [error] two\n")
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.logs["s"], b.log_stage, b.unfold_log = str(log), "s", True
    imgui = pytest.importorskip("polyscope.imgui")
    scroll, colored, button = imgui.SetScrollHereY, imgui.TextColored, imgui.Button
    scrolls, red, clicks = [], [], set()
    monkeypatch.setattr(imgui, "SetScrollHereY", lambda r: (scrolls.append(r), scroll(r))[1])
    monkeypatch.setattr(imgui, "TextColored", lambda c, t: (red.append(t), colored(c, t))[1])
    monkeypatch.setattr(imgui, "Button", lambda label: (
        button(label), label in clicks and not clicks.discard(label))[1])

    def frame():  # a show() after run_window's starts the log window folded again
        b.unfold_log = True
        polyscope.show(1)

    def grow(line):
        with open(log, "a") as f:
            f.write(line + "\n")
        frame()
    gui.run_window(b, "mock")
    assert [t for t, _ in b._log_lines()] == ["one", "[t] [wmtk] [error] two"]
    assert red[-1] == "[t] [wmtk] [error] two"
    assert len(scrolls) == 1  # to the end once it was read, not every frame
    grow("three")
    assert len(scrolls) == 2  # it grew
    b.autoscroll = False
    grow("four")
    assert len(scrolls) == 2
    clicks.add("clear")
    frame()
    assert b._log_lines() == []  # the file keeps its lines
    grow("five")
    assert [t for t, _ in b._log_lines()] == ["five"]
    log.write_text("new\n")  # written again, shorter than where "clear" left it
    assert [t for t, _ in b._log_lines()] == ["new"]


def test_the_log_plot_reads_each_operation_of_a_simwild_log(tmp_path, monkeypatch):
    p = "[2026-11-23 13:43:25.567] [wmtk] [info] "
    lines = [
        p + "Quality by tag (10 cells, 5 above target, max rel = 3, avg rel = 1):",  # no operation
        "========it 0========",
        p + "==splitting 0==",
        p + "#V = 9, #T = 20 after split",
        p + "Quality by tag (20 cells, 4 above target, max rel = 2.5e+01, avg rel = 1):",
        p + "Quality by tag (20 cells, 4 above target, max rel = 2.5e+01, avg rel = 1):",  # again
        p + "==smoothing 0==",
        p + "Quality by tag (20 cells, 0 above target, max rel = 0.9, avg rel = 0.5):",
        p + ">>>>stuck-refine (maxE 54.2826 stalled)...",
        "========it 1========",
        "\x1b[32m" + p + "==collapsing 1==\x1b[0m",
        p + "Quality by tag (15 cells, 0 above target, max rel = 0.8, avg rel = 0.4):"]
    assert gui._operations(lines) == {
        "ops": [("splitting", 20, 4, 25.0), ("smoothing", 20, 0, 0.9), ("collapsing", 15, 0, 0.8)],
        "iterations": [0, 2], "refines": [2]}

    log = tmp_path / "s.log"
    log.write_text("\n".join(lines) + "\n")
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.logs["s"], b.log_stage, b.unfold_log, b.log_tab = str(log), "s", True, "plot"
    implot = pytest.importorskip("polyscope.implot")
    line, setup = implot.PlotLine, implot.SetupAxes
    drawn, fits = {}, []
    monkeypatch.setattr(implot, "PlotLine", lambda label, xs, ys: (
        drawn.__setitem__(label, list(ys)), line(label, xs, ys))[1])
    monkeypatch.setattr(implot, "SetupAxes", lambda x, y, x_flags, y_flags: (
        fits.append(y_flags), setup(x, y, x_flags, y_flags))[1])
    gui.run_window(b, "mock")
    assert drawn == {"##cells": [20, 20, 15], "##cells above target": [4, 0, 0],
                     "##max relative quality": [25, 0.9, 0.8]}
    # Fit to the data on the frame it was read, then left as zoomed.
    assert fits[:3] == [implot.ImPlotAxisFlags_AutoFit] * 3 and set(fits[3:]) == {0}


def test_the_log_plot_reads_the_energy_of_an_offset_log(tmp_path, monkeypatch):
    p = "[2026-12-02 16:49:15.712] [wmtk] [info] "
    lines = [
        p + "\t[energy step] turn 0 start: E 30 | AMIPS term 40 | band term -10",  # construction
        "========it 0========",
        p + "==splitting 0==",
        p + "==smoothing 0==",
        p + "\t[energy step] turn 0 tetwild: E -9 | AMIPS term 1 | band term -10",
        p + "\t[energy step] turn 1 start: E -9 | AMIPS term 1 | band term -10",  # measured again
        p + "==collapsing 0==",
        p + "==smoothing 0==",
        p + "\t[exact_swept] front moves: 3 solves, accepted at full step 3",
        p + "\t[energy step] turn 1 ops: E -9.5 | AMIPS term 0.75 | band term -10.25",
        p + "\t[energy step] turn 2 start: E -9.4 | AMIPS term 0.8 | band term -10.2",  # moved
        p + "==smoothing 0==",
        p + "\t[energy step] turn 2 ops: E -9.6 | AMIPS term 0.7 | band term -10.3"]
    steps = [(-0.5, 0, "start", 30.0, 40.0, -10.0), (1.5, 0, "tetwild", -9.0, 1.0, -10.0),
             (1.5, 1, "start", -9.0, 1.0, -10.0), (3.5, 1, "ops", -9.5, 0.75, -10.25),
             (3.5, 2, "start", -9.4, 0.8, -10.2), (4.5, 2, "ops", -9.6, 0.7, -10.3)]
    # Each between the operations it came after and before; an iteration starts at "it 0" and
    # at each turn's first line.
    assert gui._energy(lines) == {"steps": steps, "iterations": [0, 2, 4], "swept": True}
    assert gui._passes(steps) == steps[:2] + steps[3:]  # turn 1's start repeats the line before
    assert gui._operations(lines)["ops"] == []  # no simwild operations

    log = tmp_path / "s.log"
    log.write_text("\n".join(lines) + "\n")
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.logs["s"], b.log_stage, b.unfold_log, b.log_tab = str(log), "s", True, "plot"
    implot = pytest.importorskip("polyscope.implot")
    line = implot.PlotLine
    drawn = {}
    monkeypatch.setattr(implot, "PlotLine", lambda label, xs, ys: (
        drawn.__setitem__(label, (list(xs), list(ys))), line(label, xs, ys))[1])
    gui.run_window(b, "mock")
    bound = " (upper bound: exact_swept)"
    x = [-0.5, 1.5, 1.5, 3.5, 3.5, 4.5]
    assert drawn == {f"##E{bound}": (x, [30, -9, -9, -9.5, -9.4, -9.6]),
                     "##AMIPS term": (x, [40, 1, 1, 0.75, 0.8, 0.7]),
                     f"##band term{bound}": (x, [-10, -10, -10, -10.25, -10.2, -10.3])}
    b.by_pass, b.unfold_log = True, True  # a show() after run_window's starts the log folded
    polyscope.show(1)
    assert drawn[f"##E{bound}"] == ([0, 1, 2, 3, 4], [30, -9, -9.5, -9.4, -9.6])


def test_stats_count_each_body_and_read_amips_as_the_engine():
    h, z = np.sqrt(3), np.sqrt(2 / 3)
    V = np.array([(0, 0, 0), (1, 0, 0), (0.5, h / 2, 0), (0.5, h / 6, z), (0.5, h / 6, -z),
                  (0.5, h / 6, 2 * z)])
    # The regular tet, it stretched to twice its height (J = diag(1, 1, 2): AMIPS 6 / 2^(2/3)),
    # its mirror image below the base (regular), and that one turned inside out.
    tets = np.array([(0, 1, 2, 3), (0, 1, 2, 5), (0, 2, 1, 4), (0, 1, 2, 4)])
    tags = np.array([(1, 0), (1, 1), (0, 1), (0, 0)], np.uint8)  # an overlay on a, untagged
    mesh = {"V": V, "cells": {"tetrahedron": {"connectivity": tets, "attributes": {
        "tags": {"values": tags, "labels": ["a", "b"]}}}}}
    stretched = 6 / 2 ** (2 / 3)
    stats = gui._stats(mesh)
    assert stats["cell"] == "T"
    assert stats["whole"] == pytest.approx((6, 4, 3, np.inf))
    assert [b[0] for b in stats["bodies"]] == ["a", "b", viewer.UNTAGGED]
    assert [b[1:] for b in stats["bodies"]] == [pytest.approx((5, 2, 3, stretched)),
                                                pytest.approx((5, 2, 3, stretched)),
                                                pytest.approx((4, 1, np.inf, np.inf))]
    # A 2D mesh's triangle turned clockwise is inverted; a surface's has no side to turn.
    tris = np.array([(0, 1, 2), (0, 2, 1)])
    assert list(gui._amips(V[:3], tris)) == pytest.approx([2, np.inf])
    surface = np.array([(0, 1, 2), (0, 2, 1), (0, 1, 3)])
    assert list(gui._amips(V[:4], surface)[:2]) == pytest.approx([2, 2])


def test_the_run_column_reads_what_an_offset_run_did_from_its_report():
    assert gui._run_notes({"#unrounded": 0}) == ""  # not an offset's loop
    assert gui._run_notes({"loop_turns": 9, "converged": True}) == "9 turns, converged"
    assert gui._run_notes({
        "loop_turns": 4, "converged": False, "remesh_pass_before_growth": False,
        "remesh_pass_after_growth": True}) == (
        "4 turns, not converged | remesh passes: after growth")
    assert gui._run_notes({"loop_turns": 2, "remesh_pass_after_growth": False}) == (
        "2 turns | remesh passes: none")


def test_the_stats_table_shows_each_stage_and_the_time_its_run_took(tmp_path, monkeypatch):
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)), str(tmp_path / "p.json"))
    b.add_input("box", "box.obj")
    b.add_stage("remesh", "isotropic_remeshing")
    for key, value in {"length_rel": 0.3, "eps_rel": 1e-2, "max_iterations": 2,
                       "num_threads": 0, "use_sample_envelope": False}.items():
        b.set_option("remesh", key, value)
    b.add_stage("simplify", "qslim")
    b.set_option("simplify", "target_rel", 0.6)
    b.set_option("simplify", "eps_rel", 1e-2)
    imgui = pytest.importorskip("polyscope.imgui")
    text = imgui.TextUnformatted
    shown = []
    monkeypatch.setattr(imgui, "TextUnformatted", lambda t: (shown.append(t), text(t))[1])
    b.log_tab, b.unfold_log = "stats", True
    gui.run_window(b, "mock")
    assert shown.count("not run") >= 2  # each frame, both stages
    b.start(until="remesh")
    b.thread.join()

    def row(g):
        """The texts of the remesh row as the window shows them: vertices, cells, min and max
        AMIPS, time."""
        shown.clear()
        g.unfold_log = True  # a show() after run_window's starts the log window folded again
        polyscope.show(1)
        v, f, lo, hi = g._stage_stats("remesh")["whole"]
        want = [f"{v:,}", f"{f:,} F", f"{lo:.4g}", f"{hi:.4g}"]
        k = next(k for k in range(len(shown)) if shown[k:k + 4] == want)
        return shown[k:k + 5]  # the "run" column is empty: not an offset
    mesh = b.pipeline.results["remesh"]["outputs"]["mesh"]
    first = row(b)
    faces = len(mesh["cells"]["triangle"]["connectivity"])
    assert first[:2] == [f"{len(mesh['V']):,}", f"{faces:,} F"]
    assert first[4].endswith(" s") and "not run" in shown  # remesh ran; simplify did not
    b.save(str(tmp_path / "p.json"))
    again = gui.Gui(Pipeline.load(str(tmp_path / "p.json")), str(tmp_path / "p.json"))
    again.log_tab = "stats"
    gui.run_window(again, "mock")
    again.start(until="remesh")
    again.thread.join()
    assert row(again) == first  # the same mesh, and its run's time from the cache


def test_move_places_an_input_in_input_transform_of_its_simwild_readers(tmp_path):
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    gui.run_window(b, "mock")
    with pytest.raises(ValueError, match="no simwild stage reads it"):
        b.place("box")
    b.add_stage("s", "simwild")
    assert b.placers("box") == [("s", 0)]
    b.place("box")  # read and shown: no run has read it
    layers = b.viewer.layers("box")
    T0 = np.array(layers[0].get_transform())
    k = b.viewer.transform[1]  # the view's scale
    move = np.eye(4)
    move[:3, 3] = (0.1, 0.2, 0.3)
    layers[0].set_transform(move @ T0)  # the gizmo dragged
    polyscope.show(1)  # let go: the mock's mouse is up
    expected = np.eye(4)
    expected[:3, 3] = np.array([0.1, 0.2, 0.3]) / k  # in the input's frame
    assert np.allclose(b.stage("s")["options"]["input_transform"], [expected], atol=1e-5)
    assert all(np.allclose(s.get_transform(), move @ T0, atol=1e-6) for s in layers)
    # Placed again, the gizmo starts where the placement is.
    b.place("box", False)
    b.place("box")
    assert np.allclose(b.viewer.layers("box")[0].get_transform(), move @ T0, atol=1e-6)


def test_a_2d_input_is_placed_in_its_plane(tmp_path):
    (tmp_path / "ring.txt").write_text("# ring outer\n0 0\n1 0\n1 1\n0 1\n")
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("ring", "ring.txt")
    b.add_stage("s", "simwild")
    gui.run_window(b, "mock")
    b.place("ring")
    layer = b.viewer.layers("ring")[0]
    T0 = np.array(layer.get_transform())
    k = b.viewer.transform[1]
    move = np.eye(4)
    move[:3, 3] = (0.1, 0.0, 0.5)  # off the plane too
    layer.set_transform(move @ T0)
    polyscope.show(1)
    (M,) = b.stage("s")["options"]["input_transform"]
    assert np.allclose(M, [[1, 0, 0.1 / k], [0, 1, 0], [0, 0, 1]], atol=1e-5)  # a 3x3
    in_plane = np.eye(4)
    in_plane[0, 3] = 0.1
    assert np.allclose(layer.get_transform(), in_plane @ T0, atol=1e-6)  # shown as written


def ring(tmp_path, name):
    (tmp_path / f"{name}.txt").write_text("# ring outer\n0 0\n1 0\n1 1\n0 1\n")


def test_input_transform_comes_as_the_identities_simwild_takes(tmp_path):
    """input_transform added ("+" among the other options) holds an identity per input, every
    field there at once: 4x4 for a surface, 3x3 for a curve of a 2D run, none ([]) for what
    simwild does not transform, a 3D run's feature curve. "+ input" and a cell's "+" add theirs
    alike; "+" for a feature curve says why it gets none."""
    box(tmp_path)
    ring(tmp_path, "ring")
    ring(tmp_path, "ring_2")
    b = gui.Gui(Pipeline([], str(tmp_path)))
    for name, file in [("box", "box.obj"), ("ring", "ring.txt"), ("ring_2", "ring_2.txt")]:
        b.add_input(name, file)
    b.add_stage("flat", "simwild")
    b.add_stage("mixed", "simwild")
    b.set_option("flat", "input", [{"from": "ring", "output": "mesh"}])
    b.set_option("mixed", "input", [{"from": "box", "output": "mesh"},
                                    {"from": "ring", "output": "mesh"}])
    I3, I4 = np.eye(3).tolist(), np.eye(4).tolist()
    b.add_option("flat", "input_transform")
    assert b.stage("flat")["options"]["input_transform"] == [I3]
    b.append_stage_input("flat")  # ring_2, the last input above it
    assert b.stage("flat")["options"]["input_transform"] == [I3, I3]
    b.add_option("mixed", "input_transform")
    assert b.stage("mixed")["options"]["input_transform"] == [I4, []]
    with pytest.raises(ValueError, match="feature curve"):
        b.add_entry("mixed", "input_transform", 1)
    b.set_option("mixed", "input_transform", [])
    b.add_entry("mixed", "input_transform", 0)  # the "+" of a row the list lacks
    assert b.stage("mixed")["options"]["input_transform"] == [I4]


def test_a_matrix_shows_every_field_at_once(tmp_path, monkeypatch):
    """An input_transform matrix is drawn whole, a field per entry, each with an ImGui ID of its
    own, "move" above it; an entry [] (none) is a "+"."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("a", "box.obj")
    b.add_input("b", "box.obj")
    b.add_stage("s", "simwild")
    b.set_option("s", "input_transform", [np.eye(4).tolist(), []])
    labels = []
    imgui = pytest.importorskip("polyscope.imgui")
    for widget in ["InputDouble", "Checkbox", "SmallButton"]:
        draw = getattr(imgui, widget)
        monkeypatch.setattr(imgui, widget, lambda label, *a, draw=draw, **k: (
            labels.append(label), draw(label, *a, **k))[1])
    gui.run_window(b, "mock")
    fields = {label for label in labels if "s/input_transform/0/" in label}
    assert len(fields) == 16 and all(label.startswith("##") for label in fields)
    assert "move##moves/0" in labels and "+##s/input_transform/1" in labels
    assert "move##moves/1" not in labels


def test_move_above_a_matrix_writes_that_matrix_alone(tmp_path):
    """"move" above one matrix puts a gizmo on its input that moves, turns and scales it, along
    each axis too; let go, it writes that matrix alone, the other simwild stage's left as it
    was."""
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("a", "simwild")
    b.add_stage("b", "simwild")
    b.set_option("b", "input", [{"from": "box", "output": "mesh"}])
    for name in ["a", "b"]:
        b.add_option(name, "input_transform")
    gui.run_window(b, "mock")
    with pytest.raises(ValueError, match="does not read it"):
        b.place("box", True, ("b", 1))
    b.place("box", True, ("b", 0))
    layers = b.viewer.layers("box")
    gizmo = layers[0].get_transformation_gizmo()
    assert gizmo.get_allow_scaling() and gizmo.get_allow_nonuniform_scaling()
    D = np.diag([2.0, 3.0, 1.0, 1.0])
    layers[0].set_transform(np.array(layers[0].get_transform()) @ D)  # scaled about its centre
    polyscope.show(1)  # let go
    expected = D.copy()
    expected[:3, 3] = 0.5 - np.diag(D)[:3] * 0.5  # about the box's centre, (0.5, 0.5, 0.5)
    assert np.allclose(b.stage("b")["options"]["input_transform"], [expected], atol=1e-5)
    assert b.stage("a")["options"]["input_transform"] == [np.eye(4).tolist()]
    assert b.placing["box"]["target"] == ("b", 0)


def test_reset_sets_a_matrix_back_to_the_identity_and_the_gizmo_follows(tmp_path, monkeypatch):
    """"reset" above a matrix sets it back to the identity of its size; a gizmo on its input,
    and a matrix typed in while it is on, start it again from the matrix as edited, so that the
    next move does not write over the edit."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("s", "simwild")
    M = np.eye(4)
    M[:3, 3] = (1.0, 2.0, 3.0)
    b.set_option("s", "input_transform", [M.tolist()])
    gui.run_window(b, "mock")
    b.place("box", True, ("s", 0))
    mesh = pipeline.read_input(str(tmp_path / "box.obj"))
    centre = viewer._placed(mesh, b.viewer.transform)[1]
    k = b.viewer.transform[1]

    def drawn_at(t):  # every layer of the input moved by t (in its own frame) from its file's
        T = np.eye(4)
        T[:3, 3] = centre + k * np.asarray(t)
        return all(np.allclose(s.get_transform(), T, atol=1e-6) for s in b.viewer.layers("box"))
    assert drawn_at(M[:3, 3])
    typed = np.eye(4)
    typed[0, 3] = 0.5
    b.set_option("s", "input_transform", [typed.tolist()])  # typed in, the gizmo on
    polyscope.show(1)
    assert drawn_at((0.5, 0.0, 0.0))

    imgui = pytest.importorskip("polyscope.imgui")
    small, clicks = imgui.SmallButton, {"reset##resets/0"}

    def clicked(label):
        if label in clicks:
            clicks.discard(label)
            return True
        return small(label)
    monkeypatch.setattr(imgui, "SmallButton", clicked)
    polyscope.show(1)  # "reset", applied after the table
    assert not clicks and b.stage("s")["options"]["input_transform"] == [np.eye(4).tolist()]
    polyscope.show(1)  # the gizmo starts again from it
    assert drawn_at((0.0, 0.0, 0.0)) and b.placing["box"]["target"] == ("s", 0)
    b.set_option("s", "input_transform", [np.eye(3).tolist()])
    b.reset_entry("s", 0)  # of its size
    assert b.stage("s")["options"]["input_transform"] == [np.eye(3).tolist()]


def test_the_view_draws_an_input_transformed_or_not(tmp_path, monkeypatch):
    """An input's row in the view has a "transformed" box, ticked at first: the input drawn where
    input_transform puts it; unticked, where its file has it. An input without a transform is
    drawn alike either way; a stage's row has no box."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("moved", "box.obj")
    b.add_input("still", "box.obj")
    b.add_stage("s", "simwild")
    M = np.eye(4)
    M[:3, 3] = (1.0, 2.0, 3.0)
    b.set_option("s", "input_transform", [M.tolist(), []])
    gui.run_window(b, "mock")
    mesh = pipeline.read_input(str(tmp_path / "box.obj"))
    for name in ["moved", "still", "s"]:
        b.viewer.set_stage(name, {"mesh": mesh}, {}, folder=b._folder(name))

    boxes, untick = [], set()
    imgui = pytest.importorskip("polyscope.imgui")
    checkbox = imgui.Checkbox

    def clicked(label, value):
        boxes.append(label)
        if label in untick:
            untick.discard(label)
            return True, False
        return checkbox(label, value)
    monkeypatch.setattr(imgui, "Checkbox", clicked)
    polyscope.show(1)
    assert {x for x in boxes if x.startswith("transformed##")} == {
        "transformed##placedmoved", "transformed##placedstill"}
    k = b.viewer.transform[1]
    centre = viewer._placed(mesh, b.viewer.transform)[1]
    at_file, placed = np.eye(4), np.eye(4)
    at_file[:3, 3] = centre
    placed[:3, 3] = centre + k * M[:3, 3]

    def drawn(name):
        return [np.array(s.get_transform()) for s in b.viewer.layers(name)]
    assert all(np.allclose(T, placed, atol=1e-6) for T in drawn("moved"))
    assert all(np.allclose(T, at_file, atol=1e-6) for T in drawn("still"))
    untick.update({"transformed##placedmoved", "transformed##placedstill"})
    polyscope.show(1)
    assert all(np.allclose(T, at_file, atol=1e-6) for T in drawn("moved") + drawn("still"))


def test_a_primitive_is_an_overlay_until_unticked(tmp_path):
    """"+ box" adds an overlay: the simwild stage chained onto the inputs lists its tag in
    overlay_tags, a file input's not; "overlay" on its row takes it out and puts it back."""
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("body", "box.obj")
    b.add_primitive("box")  # box.obj taken: box_2
    assert not b.is_overlay("box_2")  # no simwild stage reads it yet
    b.add_stage("m1", "simwild")
    options = b.stage("m1")["options"]
    assert options["input_names"] == ["body", "box_2"] and options["overlay_tags"] == ["box_2"]
    assert b.is_overlay("box_2") and not b.is_overlay("body")
    b.set_overlay("box_2", False)
    assert b.stage("m1")["options"]["overlay_tags"] == [] and not b.is_overlay("box_2")
    b.set_overlay("box_2", True)
    assert b.is_overlay("box_2")


def test_a_primitive_is_written_next_to_the_pipeline_and_added(tmp_path):
    box(tmp_path)  # box.obj taken
    b = gui.Gui(Pipeline([], str(tmp_path)))
    for kind in ["box", "circle", "cube"]:
        b.add_primitive(kind)
    assert b.pipeline.inputs == {"box_2": "box_2.obj", "circle": "circle.obj", "cube": "cube.obj"}
    square = wm.read_mesh(str(tmp_path / "box_2.obj"))
    assert square["V"].tolist() == [[-0.5, -0.5, 0], [0.5, -0.5, 0], [0.5, 0.5, 0],
                                    [-0.5, 0.5, 0]]
    assert square["cells"]["edge"]["connectivity"].tolist() == [[0, 1], [1, 2], [2, 3], [3, 0]]
    circle = wm.read_mesh(str(tmp_path / "circle.obj"))
    assert len(circle["V"]) == 64 and np.allclose(np.linalg.norm(circle["V"], axis=1), 0.5)
    cube = wm.read_mesh(str(tmp_path / "cube.obj"))
    V, F = cube["V"], cube["cells"]["triangle"]["connectivity"]
    assert len(F) == 12
    volume = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6
    assert np.isclose(volume, 1.0)  # closed, its faces out
    assert gui._dim(square) == 2 and gui._dim(cube) == 3


def test_a_failed_stage_is_marked_and_its_log_chosen(tmp_path, monkeypatch):
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("remesh", "isotropic_remeshing")
    b.set_option("remesh", "max_iterations", "two")  # the spec refuses a string
    gui.run_window(b, "mock")
    run(b)
    assert b.status["remesh"] == "failed" and b.log_stage == "remesh"


def test_a_picked_file_and_the_default_names(tmp_path, monkeypatch):
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    gui.run_window(b, "mock")
    assert b.new_input["name"] == ""  # no file yet
    picked = type("Done", (), {"stdout": str(tmp_path / "box.obj") + "\n"})
    monkeypatch.setattr(gui.subprocess, "run", lambda *a, **k: picked)
    b.pick_file("new").join()
    polyscope.show(1)
    assert b.new_input == {"name": "box", "file": "box.obj", "default": "box"}  # relative, stem
    b.add_input(b.new_input["name"], b.new_input["file"])
    b.new["kind"] = wm.components().index("qslim")
    polyscope.show(1)
    assert b.new["name"] == "1_qslim"
    b.add_stage(b.new["name"], "qslim")
    polyscope.show(1)
    assert b.new["name"] == "2_qslim"


def test_a_tracking_stage_reads_the_last_history(tmp_path):
    # Its history is the last one recorded above it, of a stage with history_output set; with
    # none recorded, the option's default.
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("simplify", "qslim")
    b.add_stage("map", "tracking")
    assert b.stage("map")["options"]["history"] == ""
    b.set_option("simplify", "history_output", "h")
    b.add_stage("remesh", "isotropic_remeshing")
    b.set_option("remesh", "history_output", "h")
    b.add_stage("collapse", "shortest_edge_collapse")
    b.add_stage("map_again", "tracking")
    assert b.stage("map_again")["options"]["history"] == {"from": "remesh", "report": "history"}


def test_a_running_simulation_shows_its_frames_so_far(tmp_path, monkeypatch):
    """The frames a simulation sends while it runs (Pipeline.run's on_frame, through the queue):
    the first shows the stage alone, at rest, then each goes on its slider; the result then
    replaces that view, on the frame shown. A frame of another run starts the view again. While
    it runs, the top of the view counts the frame drawn out of the last step."""
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)), str(tmp_path / "p.json"))
    b.add_input("box", "box.obj")
    b.add_stage("sim", "polyfem_sim")
    b.set_option("sim", "time", {"tend": 0.2, "dt": 0.1})  # steps 0, 1, 2
    imgui = pytest.importorskip("polyscope.imgui")
    text = imgui.TextUnformatted
    shown = []
    monkeypatch.setattr(imgui, "TextUnformatted", lambda t: (shown.append(t), text(t))[1])

    def counted():
        found = [t for t in shown if t.startswith("frame ")]
        shown.clear()
        return found
    gui.run_window(b, "mock")
    assert counted() == []
    b.viewer.set_stage("box", {"mesh": pipeline.read_input(str(tmp_path / "box.obj"))})
    rest = {"V": np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float),
            "cells": {"tetrahedron": {"connectivity": np.array([[0, 1, 2, 3]]),
                                      "attributes": {}}}}
    U = [np.tile([0.0, 0.0, 0.5 * k], (4, 1)) for k in range(3)]
    for k in range(2):
        b.queue.put(("frame", "sim", (rest, k, 0.1 * k, U[k])))
    polyscope.show(1)
    sim = next(s for s in b.viewer.stages if s["name"] == "sim")
    assert [s["shown"] for s in b.viewer.stages if s["name"] != "sim"] == [False]
    assert sim["shown"] and sim["frames"]["steps"] == [0, 1] and sim["frames"]["frame"] == 1
    assert counted() == ["frame 1/2"]
    b.viewer._frame(sim, 0)  # the slider moved back: the count follows the frame drawn
    polyscope.show(1)
    assert counted() == ["frame 0/2"]
    b.queue.put(("frame", "sim", (rest, 2, 0.2, U[2])))
    polyscope.show(1)
    assert sim["frames"]["steps"] == [0, 1, 2] and sim["frames"]["frame"] == 0
    assert counted() == ["frame 0/2"]
    b.viewer._frame(sim, 2)
    polyscope.show(1)
    assert counted() == ["frame 2/2"]

    done = dict(rest, vertex_attributes={f"displacement_{k}": u for k, u in enumerate(U)})
    b.queue.put(("done", "sim", {"outputs": {"mesh": done}, "report": {"time": [0, 0.1, 0.2]},
                                 "key": "k", "source": "run", "log": None}))
    polyscope.show(1)
    sim = next(s for s in b.viewer.stages if s["name"] == "sim")
    assert b.viewed["sim"] == "k" and "sim" not in b.live
    assert sim["frames"]["steps"] == [0, 1, 2] and sim["frames"]["frame"] == 2
    assert counted() == []  # done: no count

    again = dict(rest)  # a new run: its own mesh at rest
    b.queue.put(("frame", "sim", (again, 0, 0.0, U[0])))
    polyscope.show(1)
    sim = next(s for s in b.viewer.stages if s["name"] == "sim")
    assert sim["frames"]["steps"] == [0] and "sim" not in b.viewed
    polyscope.clear_user_callback()


# A PolyFEM operation's log, as PolyFEM and the operations write it (gui._polyfem).
DEBUG = "[2026-12-15 16:53:01.573] [polyfem] [debug] "
INFO = "[2026-12-15 16:53:01.574] [polyfem] [info] "
CALL = INFO + "Using variational formulation: NonlinearElasticTransient"


def _newton(k, gradient, change="nan"):
    return (DEBUG + f"[SparseNewton][RobustArmijo] iters={k} Δf={change} ‖∇f‖={gradient} "
            "‖∇f‖_rel=nan ‖Δx‖=0.02 (stopping criteria: iters=1000 Δf=0 ‖∇f‖=1e-06)")


def _starting(f0):
    return (DEBUG + f"Starting SparseNewton with RobustArmijo solve f₀={f0} (stopping criteria: "
            "iters=1000 Δf=0 ‖∇f‖=1e-06 ‖∇f‖_rel=1e-08)")


def _finished(reason, iterations, gradient):
    return (INFO + f"\x1b[32m[SparseNewton][RobustArmijo] Finished: {reason} took 0.85s "
            f"(iters={iterations} Δf=3e-13 ‖∇f‖={gradient} ‖∇f‖_rel=1e-09)\x1b[0m")


def _distance(active, dhat):
    return DEBUG + f"Minimum distance during solve: {active}, active distance: {active}, dhat: {dhat}"


# minimum separation, strategy stiffness: its first solve done, its second running.
SEPARATING = [
    "  collision side 1 ('a & ambient'): 4 faces",
    "[minimum_separation] strategy stiffness, sep 2.000000e-03, max_iterations 10, "
    "max_nl_iterations 1000",
    CALL, _distance(7.9e-05, 0.00202), _newton(0, 9365.64), _newton(1, 8684.14),
    _finished("Relative gradient vector too small", 2, 1.1e-05),
    "Current active distance: 1.777508e-03  (kappa=1.000000e+00)",
    "Deficit 2.424917e-04 (tolerance 2.000000e-05, exponent -0.500); raising barrier stiffness "
    "x100 to 1.000000e+02",
    CALL, _distance(1.968e-03, 0.00202), _newton(0, 448.2)]
SEPARATED = SEPARATING + [
    _finished("Gradient vector norm too small", 1, 3.3e-09),
    "Current active distance: 2.010157e-03  (kappa=1.000000e+02)",
    "Desired separation achieved (active distance 2.010157e-03 >= 2.000000e-03, bounded above by "
    "dhat=2.020000e-03). Stopping."]
# laplacian smoothing: its one solve running.
SMOOTHING = ["[laplacian_smoothing] max_nl_iterations 1000", CALL, _newton(0, 0.025),
             _newton(1, 0.00031)]


def test_a_separation_log_tells_its_solves():
    p = gui._polyfem(SEPARATING)
    assert (p["strategy"], p["sep"], p["solve_cap"], p["newton_cap"], p["ended"]) == (
        "stiffness", 2e-3, 10, 1000, None)
    first, second = p["solves"]
    assert first == {"newton": [(0, 9365.64), (1, 8684.14)], "f0": None, "energy": [None, None],
                     "finished": ("Relative gradient vector too small", 2, 1.1e-05),
                     "active": 7.9e-05, "dhat": 0.00202, "gap": 1.777508e-03, "kappa": 1.0,
                     "probe": False, "overshot": False}
    assert second["newton"] == [(0, 448.2)] and second["finished"] is None
    assert (second["active"], second["gap"], second["kappa"]) == (1.968e-03, None, None)
    columns = gui._solve_columns("minimum_separation", p)
    assert columns == ["solve", "kappa", "Newton iterations", "gradient", "stopped", "gap"]
    assert gui._solve_row(1, first, columns, False) == [
        "1", "1", "2", "1.1e-05", "Relative gradient vector too small", "1.7775e-03"]
    assert gui._solve_row(2, second, columns, True) == [
        "2", "", "1 so far", "448", "solving", "1.9680e-03 (solving)"]
    assert gui._solve_row(2, second, columns, False)[4:] == ["unfinished", ""]  # a log cut short
    assert gui._counter_text("minimum_separation", p) == \
        "solve 2, Newton 1/1000, gap 1.968e-03 / 2.000e-03"
    assert gui._progress_title("minimum_separation", p, True) == (
        "minimum separation, strategy stiffness, target sep 2.0000e-03, at most 1000 Newton "
        "iterations a solve: running")

    p = gui._polyfem(SEPARATED)
    assert p["ended"] == "reached" and p["solves"][1]["kappa"] == 100.0
    assert gui._progress_title("minimum_separation", p, False).endswith(": reached the target sep")
    assert gui._counter_text("minimum_separation", p) == \
        "solve 2, Newton 1/1000, gap 2.010e-03 / 2.000e-03"


def test_a_dhat_ramp_log_tells_its_probe_and_overshoot():
    lines = [
        "[minimum_separation] strategy dhat, sep 1.500000e-03, max_iterations 2, "
        "max_nl_iterations 500",
        CALL, _distance(1e-03, 0.0015), _finished("Gradient vector norm too small", 0, 0.0),
        "Probe: initial gap 1.000000e-03", "Starting dhat ramp at 1.900000e-03",
        CALL, _distance(1.6e-03, 0.0019), _newton(0, 10.0),
        _finished("Gradient vector norm too small", 1, 1e-09),
        "Current active distance: 1.600000e-03",
        "Overshot target separation. Reverting to previous state. Reducing line search alpha to "
        "0.500000", "Updated dhat to 1.450000e-03 for next iteration",
        CALL, _distance(1.4e-03, 0.00145), _newton(0, 5.0),
        _finished("Gradient vector norm too small", 1, 1e-09),
        "Current active distance: 1.400000e-03",
        "Reached maximum iterations (2) without achieving desired separation. Final active "
        "distance: 1.400000e-03"]
    p = gui._polyfem(lines)
    assert p["ended"] == "max_iterations" and p["newton_cap"] == 500
    columns = gui._solve_columns("minimum_separation", p)
    assert columns[1] == "dhat"
    assert [gui._solve_row(i, s, columns, False) for i, s in enumerate(p["solves"], 1)] == [
        ["1 (probe)", "0.0015", "0", "0", "Gradient vector norm too small", "1.0000e-03"],
        ["2", "0.0019", "1", "1e-09", "Gradient vector norm too small",
         "1.6000e-03, overshot: discarded"],
        ["3", "0.00145", "1", "1e-09", "Gradient vector norm too small", "1.4000e-03"]]
    assert gui._progress_title("minimum_separation", p, False).endswith(
        ": stopped at max_iterations, short of the target sep")
    already = ["[minimum_separation] strategy dhat, sep 1.0e-03, max_iterations 2, "
               "nl_max_iterations 500", CALL, _finished("Gradient vector norm too small", 0, 0.0),
               "Probe: initial gap 2.000000e-03 >= sep 1.000000e-03 — already separated. Stopping."]
    p = gui._polyfem(already)
    assert p["ended"] == "already separated" and p["solves"][0]["gap"] == 2e-3


def test_each_newton_iteration_has_its_energy():
    """The energy at each Newton iterate: the solve's f₀, then the last iterate's minus the |Δf|
    its Newton line logs; each solve from its own f₀; None in a log without f₀. The plot's
    series run one solve after another, nan where the log does not tell."""
    lines = [CALL, _starting(1.0), _newton(0, 10.0), _newton(1, 5.0, 0.25),
             _newton(2, 1.0, 0.125), _finished("Gradient vector norm too small", 3, 1e-09),
             CALL, _starting("0.5"), _newton(0, 2.0), _newton(1, 1.0, 0.5),
             CALL, _newton(0, 3.0), _newton(1, 2.0, 0.1)]
    p = gui._polyfem(lines)
    first, second, third = p["solves"]
    assert (first["f0"], first["energy"]) == (1.0, [1.0, 0.75, 0.625])
    assert first["newton"] == [(0, 10.0), (1, 5.0), (2, 1.0)]
    assert (second["f0"], second["energy"]) == (0.5, [0.5, 0.0])
    assert (third["f0"], third["energy"]) == (None, [None, None])
    gradients, energies, starts = gui._newton_series(p)
    np.testing.assert_array_equal(gradients, [10.0, 5.0, 1.0, 2.0, 1.0, 3.0, 2.0])
    np.testing.assert_array_equal(energies, [1.0, 0.75, 0.625, 0.5, 0.0, np.nan, np.nan])
    assert starts == [0, 3, 5]


def test_a_solve_through_regularized_newton_keeps_every_iteration():
    """PolyFEM's regularized Newton names itself with its weight, "[SparseRegularizedNewton
    (reg_weight=10)]": its iterations and its "Finished:" line count as plain Newton's do."""
    regularized = "[SparseRegularizedNewton (reg_weight=10)][RobustArmijo] "
    lines = [CALL, _newton(0, 471.0), _newton(1, 276.0),
             DEBUG + regularized + "iters=2 Δf=1e-3 ‖∇f‖=2.5 ‖∇f‖_rel=0.005",
             DEBUG + "[SparseRegularizedNewton (reg_weight=1e+07)][RobustArmijo] iters=3 "
             "Δf=1e-4 ‖∇f‖=0.5 ‖∇f‖_rel=0.001",
             INFO + regularized + "Finished: Iteration limit reached took 922.186s (iters=4 "
             "Δf=1.68551e-06 ‖∇f‖=2.70491e+06 ‖∇f‖_rel=1)"]
    solve, = gui._polyfem(lines)["solves"]
    assert solve["newton"] == [(0, 471.0), (1, 276.0), (2, 2.5), (3, 0.5)]
    assert solve["finished"] == ("Iteration limit reached", 4, 2.70491e+06)


def test_a_smoothing_log_tells_its_newton_iterations():
    p = gui._polyfem(SMOOTHING)
    assert p["newton_cap"] == 1000 and len(p["solves"]) == 1 and p["ended"] is None
    assert gui._counter_text("laplacian_smoothing", p) == "Newton 2/1000, gradient 0.00031"
    p = gui._polyfem(SMOOTHING + [_finished("Gradient vector norm too small", 3, 9.3e-09)])
    assert gui._counter_text("laplacian_smoothing", p) == "Newton 3/1000, gradient 9.3e-09"
    columns = gui._solve_columns("laplacian_smoothing", p)
    assert columns == ["solve", "Newton iterations", "gradient", "stopped"]
    assert gui._solve_row(1, p["solves"][0], columns, False) == [
        "1", "3", "9.3e-09", "Gradient vector norm too small"]
    assert gui._progress_title("laplacian_smoothing", p, False) == \
        "laplacian smoothing, at most 1000 Newton iterations a solve"
    assert gui._polyfem(["[laplacian_smoothing] max_nl_iterations 1000"])["solves"] == []
    # the names a log from before 2026-12-15 gives the caps
    assert gui._polyfem(["[laplacian_smoothing] max_iterations 700"])["newton_cap"] == 700
    old = gui._polyfem(["[minimum_separation] strategy dhat, sep 1.0e-03, max_iterations 2, "
                        "nl_max_iterations 600"])
    assert (old["solve_cap"], old["newton_cap"]) == (2, 600)


def _polyfem_gui(tmp_path, monkeypatch):
    """A window on a separation stage, sep, and a smoothing stage, smooth."""
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    box(tmp_path)
    b = gui.Gui(Pipeline([], str(tmp_path)))
    b.add_input("box", "box.obj")
    b.add_stage("mesh", "simwild")
    b.add_stage("sep", "minimum_separation")
    b.add_stage("smooth", "laplacian_smoothing")
    return b


def test_the_progress_tab_shows_each_solve(tmp_path, monkeypatch):
    b = _polyfem_gui(tmp_path, monkeypatch)
    log = tmp_path / "sep.log"
    log.write_text("\n".join(SEPARATED) + "\n", encoding="utf-8")
    b.logs["sep"], b.log_stage, b.unfold_log, b.log_tab = str(log), "sep", True, "progress"
    imgui = pytest.importorskip("polyscope.imgui")
    text = imgui.TextUnformatted
    shown = []
    monkeypatch.setattr(imgui, "TextUnformatted", lambda t: (shown.append(t), text(t))[1])
    gui.run_window(b, "mock")
    assert ("minimum separation, strategy stiffness, target sep 2.0000e-03, at most 1000 Newton "
            "iterations a solve: reached the target sep") in shown
    start = shown.index("Relative gradient vector too small") - 4
    assert shown[start:start + 12] == [
        "1", "1", "2", "1.1e-05", "Relative gradient vector too small", "1.7775e-03",
        "2", "100", "1", "3.3e-09", "Gradient vector norm too small", "2.0102e-03"]
    shown.clear()
    b.logs["smooth"], b.log_stage, b.unfold_log = str(log), "mesh", True  # simwild: no solves
    polyscope.show(1)
    assert "no smoothing or separation solve in this log" in shown
    polyscope.clear_user_callback()


def test_a_running_smoothing_or_separation_counts_its_solves(tmp_path, monkeypatch):
    b = _polyfem_gui(tmp_path, monkeypatch)
    sep, smooth = tmp_path / "sep.log", tmp_path / "smooth.log"
    sep.write_text("\n".join(SEPARATING) + "\n", encoding="utf-8")
    smooth.write_text("\n".join(SMOOTHING) + "\n", encoding="utf-8")
    imgui = pytest.importorskip("polyscope.imgui")
    text = imgui.TextUnformatted
    shown = []
    monkeypatch.setattr(imgui, "TextUnformatted", lambda t: (shown.append(t), text(t))[1])
    gui.run_window(b, "mock")
    assert not [t for t in shown if t.startswith(("solve ", "Newton "))]  # nothing runs
    b.pipeline.running = ("sep", str(sep))
    polyscope.show(1)
    assert "solve 2, Newton 1/1000, gap 1.968e-03 / 2.000e-03" in shown
    with open(sep, "a", encoding="utf-8") as f:  # the log grows: the count follows
        f.write(_newton(1, 97.0) + "\n")
    shown.clear()
    polyscope.show(1)
    assert "solve 2, Newton 2/1000, gap 1.968e-03 / 2.000e-03" in shown
    b.pipeline.running = ("smooth", str(smooth))
    shown.clear()
    polyscope.show(1)
    assert "Newton 2/1000, gradient 0.00031" in shown
    b.pipeline.running = None
    shown.clear()
    polyscope.show(1)
    assert not [t for t in shown if t.startswith(("solve ", "Newton "))]
    polyscope.clear_user_callback()


def test_a_running_separation_shows_each_solve_without_a_frame_count(tmp_path, monkeypatch):
    """A separation's frames, one per solve, go on its slider as a simulation's do, the newest
    shown; the top of the view counts no frames for it (its solve counter is there)."""
    b = _polyfem_gui(tmp_path, monkeypatch)
    imgui = pytest.importorskip("polyscope.imgui")
    text = imgui.TextUnformatted
    shown = []
    monkeypatch.setattr(imgui, "TextUnformatted", lambda t: (shown.append(t), text(t))[1])
    gui.run_window(b, "mock")
    rest = {"V": np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float),
            "cells": {"tetrahedron": {"connectivity": np.array([[0, 1, 2, 3]]),
                                      "attributes": {}}}}
    for k in (1, 2):
        b.queue.put(("frame", "sep", (rest, k, float(k), np.full((4, 3), 0.1 * k))))
    shown.clear()
    polyscope.show(1)
    sep = next(s for s in b.viewer.stages if s["name"] == "sep")
    assert sep["shown"] and sep["frames"]["steps"] == [1, 2] and sep["frames"]["frame"] == 1
    assert b.last_step["sep"] is None
    assert not [t for t in shown if t.startswith("frame ")]
    polyscope.clear_user_callback()


def test_the_plot_tab_shows_newton_iterations_and_the_gap(tmp_path, monkeypatch):
    b = _polyfem_gui(tmp_path, monkeypatch)
    log = tmp_path / "sep.log"
    log.write_text("\n".join(SEPARATED) + "\n", encoding="utf-8")
    b.logs["sep"], b.log_stage, b.unfold_log, b.log_tab = str(log), "sep", True, "plot"
    implot = pytest.importorskip("polyscope.implot")
    line, inf = implot.PlotLine, implot.PlotInfLines
    drawn, infinite = {}, []
    monkeypatch.setattr(implot, "PlotLine", lambda label, xs, ys: (
        drawn.__setitem__(label, (list(xs), list(ys))), line(label, xs, ys))[1])
    monkeypatch.setattr(implot, "PlotInfLines", lambda label, values, flags=0: (
        infinite.append((label, list(values), flags)), inf(label, values, flags))[1])
    gui.run_window(b, "mock")
    assert drawn == {
        "##gradient norm per Newton iteration": ([0, 1, 2], [9365.64, 8684.14, 448.2]),
        "##gap after each solve": ([1, 2], [1.777508e-03, 2.010157e-03])}
    assert ("solve", [1.5], 0) in infinite
    assert ("target sep", [2e-3], implot.ImPlotInfLinesFlags_Horizontal) in infinite
    polyscope.clear_user_callback()
