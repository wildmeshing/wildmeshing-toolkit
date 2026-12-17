"""wildmeshing.pipeline on a unit box: a remeshing recording its history, two simplifications of its
result side by side, and a tracking run on its history.

- An unchanged pipeline runs no component again: from memory in the same Pipeline, from the
  cache in a new one, with the same arrays and history bytes.
- Editing a stage reruns it and the stages below that read it, nothing else.
- A save is used only for the key it was saved for and while its files hash as saved.
- A checkpoint without a record loads as before; a stage's log holds the C++ log lines.
- A headless run (python -m wildmeshing.gui --headless, which needs no polyscope) runs the file
  once, then takes it from the cache; --no-sim leaves out the simulation and what reads it.
- A simulation's save_frames is a ParaView series, written once per result.

Needs the wildmeshing bindings; no external data. Each run takes milliseconds."""
import base64
import collections
import json
import os
import re
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import pytest

import wildmeshing as wm
from wildmeshing import checkpoint, gui, pipeline
from wildmeshing.pipeline import Pipeline, StageFailed, read_input

COMPONENTS = ["isotropic_remeshing", "qslim", "tracking"]


def ref(stage, output="mesh"):
    return {"from": stage, "output": output}


def stages(max_iterations=2, target_a=0.6):
    return [
        {"name": "remesh", "component": "isotropic_remeshing", "save": "out/remesh",
         "options": {"input": ref("box"), "length_rel": 0.3, "eps_rel": 1e-2,
                     "max_iterations": max_iterations, "num_threads": 0,
                     "history_output": "h"}},
        {"name": "simplify_a", "component": "qslim",
         "options": {"input": ref("remesh"), "eps_rel": 1e-2, "target_rel": target_a}},
        {"name": "simplify_b", "component": "qslim",
         "options": {"input": ref("remesh"), "eps_rel": 1e-2, "target_rel": 0.9}},
        {"name": "map", "component": "tracking",
         "options": {"operation": "info", "history": {"from": "remesh", "report": "history"}}}]


def write(tmp_path, stage_list):
    """The unit box as box.obj, the input box, and the pipeline as p.json, in tmp_path."""
    v = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]
    f = [(1, 4, 3), (1, 3, 2), (5, 6, 7), (5, 7, 8), (1, 2, 6), (1, 6, 5),
         (4, 8, 7), (4, 7, 3), (1, 5, 8), (1, 8, 4), (2, 3, 7), (2, 7, 6)]
    (tmp_path / "box.obj").write_text("".join(f"v {a} {b} {c}\n" for a, b, c in v)
                                      + "".join(f"f {a} {b} {c}\n" for a, b, c in f))
    path = tmp_path / "p.json"
    path.write_text(json.dumps({"inputs": {"box": "box.obj"}, "stages": stage_list}))
    return str(path)


@pytest.fixture
def calls(monkeypatch):
    """Calls per component, counted through the module attribute the pipeline calls."""
    count = collections.Counter()
    for name in COMPONENTS:
        def counted(*args, _f=getattr(wm, name), _name=name):
            count[_name] += 1
            return _f(*args)
        monkeypatch.setattr(wm, name, counted)
    return count


def flat(d, prefix=""):
    for k, v in d.items():
        if isinstance(v, dict):
            yield from flat(v, f"{prefix}{k}/")
        else:
            yield prefix + k, np.asarray(v)


def same(a, b):
    """Same keys, dtypes, shapes and bytes."""
    fa, fb = dict(flat(a)), dict(flat(b))
    return fa.keys() == fb.keys() and all(
        fa[k].dtype == fb[k].dtype and fa[k].shape == fb[k].shape
        and fa[k].tobytes() == fb[k].tobytes() for k in fa)


def sources(results):
    return {name: r["source"] for name, r in results.items()}


def test_an_unchanged_pipeline_runs_no_component_again(tmp_path, calls):
    path = write(tmp_path, stages())
    p = Pipeline.load(path)
    first = p.run()
    assert calls == {"isotropic_remeshing": 1, "qslim": 2, "tracking": 1}
    assert set(sources(first).values()) == {"file", "run"}
    calls.clear()
    assert set(sources(p.run()).values()) == {"memory"}
    again = Pipeline.load(path).run()
    assert not calls
    assert sources(again) == {"box": "file", "remesh": "cache", "simplify_a": "cache",
                              "simplify_b": "cache", "map": "cache"}
    for name in ["remesh", "simplify_a", "simplify_b"]:
        assert same(first[name]["outputs"], again[name]["outputs"]), name
    assert again["remesh"]["report"]["history"] == first["remesh"]["report"]["history"]


def test_a_stage_has_the_seconds_its_run_took_from_memory_cache_or_save(tmp_path):
    path = write(tmp_path, stages())
    p = Pipeline.load(path)
    first = p.run()
    took = {n: first[n]["seconds"] for n in ["remesh", "simplify_a", "simplify_b", "map"]}
    assert all(s > 0 for s in took.values())
    assert "seconds" not in first["box"]  # an input is read, not run
    assert {n: p.run()[n]["seconds"] for n in took} == took  # from memory
    again = Pipeline.load(path).run()
    assert {n: again[n]["seconds"] for n in took} == took  # from the cache: in its record
    assert checkpoint.record(str(tmp_path / "out" / "remesh"))["seconds"] == took["remesh"]
    # A checkpoint saved before the time was recorded has none.
    stem = os.path.join(Pipeline.load(path).cache, first["simplify_a"]["key"])
    with open(f"{stem}.json") as f:
        rec = json.load(f)
    del rec["seconds"]
    with open(f"{stem}.json", "w") as f:
        json.dump(rec, f)
    assert "seconds" not in Pipeline.load(path).run()["simplify_a"]


def test_an_edit_reruns_the_stage_and_the_stages_reading_it(tmp_path, calls):
    p = Pipeline.load(write(tmp_path, stages()))
    first = p.run()
    calls.clear()
    p.stages[1]["options"]["target_rel"] = 0.5
    r = p.run()
    assert calls == {"qslim": 1}
    assert sources(r)["simplify_a"] == "run" and sources(r)["simplify_b"] == "memory"
    calls.clear()
    p.stages[0]["options"]["max_iterations"] = 3
    r = p.run()
    assert calls == {"isotropic_remeshing": 1, "qslim": 2, "tracking": 1}
    assert all(r[n]["key"] != first[n]["key"] for n in ["remesh", "simplify_b", "map"])


def test_two_stages_read_one_result(tmp_path):
    r = Pipeline.load(write(tmp_path, stages())).run()
    a, b = (r[n]["outputs"]["mesh"]["V"] for n in ["simplify_a", "simplify_b"])
    assert len(a) < len(b) <= len(r["remesh"]["outputs"]["mesh"]["V"])


def test_a_report_value_reaches_the_next_stage(tmp_path):
    p = Pipeline.load(write(tmp_path, stages()))
    r = p.run()
    history = r["remesh"]["report"]["history"]
    direct = wm.tracking({"operation": "info", "history": history}, {})[1]
    assert r["map"]["report"]["edits"] == direct["edits"] > 0
    # The record names the history by the file of the stage it came from.
    shown = checkpoint.record(os.path.join(p.cache, r["map"]["key"]))["options"]["history"]
    assert shown == f"{r['remesh']['key']}_history.history"
    assert os.path.exists(os.path.join(p.cache, shown))


def test_a_history_round_trips_through_the_checkpoint(tmp_path):
    p = Pipeline.load(write(tmp_path, stages()))
    r = p.run()["remesh"]
    for stem in [os.path.join(p.cache, r["key"]), str(tmp_path / "out" / "remesh")]:
        assert checkpoint.load_report(stem)["history"] == r["report"]["history"]
        assert same(checkpoint.load(stem), r["outputs"])
        assert checkpoint.load_report(stem)["#v"] == r["report"]["#v"]


def test_a_save_for_another_key_is_not_used(tmp_path, calls):
    Pipeline.load(write(tmp_path, stages(max_iterations=2))).run()
    shutil.rmtree(tmp_path / "p_cache")
    calls.clear()
    # out/remesh holds the result of 2 iterations: not the stage's with 3.
    r = Pipeline.load(write(tmp_path, stages(max_iterations=3))).run()
    assert sources(r)["remesh"] == "run" and calls["isotropic_remeshing"] == 1
    shutil.rmtree(tmp_path / "p_cache")
    calls.clear()
    # Now it does.
    r = Pipeline.load(write(tmp_path, stages(max_iterations=3))).run()
    assert sources(r)["remesh"] == "save" and calls["isotropic_remeshing"] == 0


def test_an_edited_save_is_refused_and_the_stage_reruns(tmp_path, calls):
    Pipeline.load(write(tmp_path, stages())).run()
    shutil.rmtree(tmp_path / "p_cache")
    stem = str(tmp_path / "out" / "remesh")
    mesh = wm.read_mesh(f"{stem}.msh")
    mesh["V"] = mesh["V"] + 1e-3
    wm.write_mesh(f"{stem}.msh", mesh)
    with pytest.raises(ValueError, match="changed since it was saved"):
        checkpoint.load(stem)
    calls.clear()
    r = Pipeline.load(write(tmp_path, stages())).run()
    assert sources(r)["remesh"] == "run" and calls["isotropic_remeshing"] == 1
    assert not same(checkpoint.load(stem), {"mesh": mesh})


def test_a_save_set_after_the_run_is_written_by_the_next(tmp_path, calls):
    # A result in memory is taken while its save stem holds it: one set since is written from
    # the cache, the component not run again, the stages reading it unchanged.
    plain = stages()
    del plain[0]["save"]
    p = Pipeline.load(write(tmp_path, plain))
    first = p.run()
    calls.clear()
    p.stages[0]["save"] = "out/later"
    r = p.run()
    assert not calls
    assert sources(r)["remesh"] == "cache" and sources(r)["simplify_a"] == "memory"
    stem = str(tmp_path / "out" / "later")
    assert checkpoint.record(stem)["key"] == first["remesh"]["key"]
    assert same(checkpoint.load(stem), first["remesh"]["outputs"])
    assert sources(p.run())["remesh"] == "memory"


def test_a_checkpoint_without_a_record_is_refused(tmp_path):
    write(tmp_path, [])
    stem = str(tmp_path / "old")
    wm.save({"mesh": wm.read_mesh(str(tmp_path / "box.obj"))}, stem)
    os.remove(f"{stem}.json")
    for read in [wm.load, checkpoint.load_report]:
        with pytest.raises(FileNotFoundError, match="no checkpoint record"):
            read(stem)


def test_the_log_holds_the_component_log(tmp_path):
    r = Pipeline.load(write(tmp_path, stages())).run()
    with open(r["remesh"]["log"]) as f:
        log = f.read()
    assert "[wmtk] [info] remeshing on box" in log  # the mesh passed under its stage's name
    assert r["box"]["log"] is None


def test_a_failed_stage_stops_the_run_and_keeps_its_log(tmp_path, calls):
    bad = {"name": "bad", "component": "tracking", "options": {"operation": "bogus"}}
    p = Pipeline.load(write(tmp_path, [bad, stages()[0]]))
    with pytest.raises(StageFailed) as failed:
        p.run()
    assert failed.value.stage == "bad"
    with open(failed.value.log) as f:
        assert '"bogus"' in f.read()
    assert calls["isotropic_remeshing"] == 0 and "remesh" not in p.results


def test_each_component_in_a_process_of_its_own(tmp_path):
    # The same results as in this process; the log and a failure the same.
    plain = stages()
    del plain[0]["save"]  # each run its own
    here = Pipeline.load(write(tmp_path, plain)).run()
    p = Pipeline(plain, str(tmp_path), "apart", {"box": "box.obj"})
    p.process = True
    apart = p.run()
    assert set(sources(apart).values()) == {"file", "run"}
    for name in ["remesh", "simplify_a", "simplify_b"]:
        assert same(here[name]["outputs"], apart[name]["outputs"]), name
    assert apart["remesh"]["report"]["history"] == here["remesh"]["report"]["history"]
    assert apart["map"]["report"]["edits"] == here["map"]["report"]["edits"]
    with open(apart["remesh"]["log"]) as f:
        assert "[wmtk] [info] remeshing on box" in f.read()
    bad = {"name": "bad", "component": "tracking", "options": {"operation": "bogus"}}
    p = Pipeline([bad], str(tmp_path), "apart_bad", {"box": "box.obj"})
    p.process = True
    with pytest.raises(StageFailed) as failed:
        p.run()
    with open(failed.value.log) as f:
        assert '"bogus"' in f.read()


def test_a_stage_refers_only_to_the_inputs_and_the_stages_above_it(tmp_path):
    s = stages()
    with pytest.raises(ValueError, match="not an input or a stage above it"):
        Pipeline.load(write(tmp_path, [s[1], s[0]]))
    with pytest.raises(ValueError, match="a file is an input"):
        Pipeline.load(write(tmp_path, [{"name": "box2", "file": "box.obj"}]))
    with pytest.raises(ValueError, match="stage remesh: unknown key save_dir; a stage has name, "
                                         "component, options, save, save_frames"):
        Pipeline.load(write(tmp_path, [{**s[0], "save_dir": "out"}]))
    for name in ["a.b", "a b", "box"]:  # a label a tag expression cannot read; one taken
        with pytest.raises(ValueError, match="letters, digits"):
            Pipeline([{"name": name, "component": "qslim", "options": {}}], str(tmp_path),
                     inputs={"box": "box.obj"})


def test_an_option_reference_takes_the_value_or_the_default(tmp_path, calls):
    s = stages()
    s[2]["options"]["target_rel"] = {"from": "simplify_a", "option": "target_rel"}
    s[2]["options"]["num_threads"] = {"from": "simplify_a", "option": "num_threads"}  # unset
    p = Pipeline.load(write(tmp_path, s))
    resolved = p._resolved(p.stages[2])
    assert resolved["target_rel"] == 0.6
    assert resolved["num_threads"] == next(r["default"] for r in wm.spec("qslim")
                                           if r["pointer"] == "/num_threads")
    first = p.run()
    assert sources(first)["simplify_b"] == "run"
    calls.clear()
    p.stages[1]["options"]["target_rel"] = 0.5  # the option it refers to: both rerun
    r = p.run()
    assert calls == {"qslim": 2} and r["simplify_b"]["key"] != first["simplify_b"]["key"]


def test_the_prismatic_input_is_rebuilt_from_the_regions_and_the_correspondence():
    from wildmeshing.pipeline import _prismatic_input
    # Two tets: the volume's and the band's; vertex 4, on the band, came from vertex 1.
    mesh = {"V": np.eye(5, 3), "vertex_attributes": {"vid": {"values": np.arange(5)},
                                                     "corr_input_vid": {"values": [-1] * 4 + [1]}},
            "cells": {"tetrahedron": {"connectivity": np.array([[0, 1, 2, 3], [1, 2, 3, 4]]),
                                      "attributes": {"tags": {"values": [[1, 0, 0], [0, 1, 0]],
                                                              "labels": ["cube", "b", "ambient"]}}}}}
    for offset in ["b", "b | ambient", "!cube"]:  # tag expressions, as the components read them
        m = _prismatic_input(mesh, "cube", offset)
        tags = m["cells"]["tetrahedron"]["attributes"]["tags"]
        assert tags["labels"] == ["tag_0", "offset", "ambient"]
        assert tags["values"].tolist() == [[1, 0, 0], [0, 1, 0]]
        assert m["vertex_attributes"]["labels"]["values"].tolist() == [1, 1, 1, 1, 2]
    with pytest.raises(ValueError, match="names a region"):
        _prismatic_input(mesh, "cube", "c")
    with pytest.raises(ValueError, match="both"):
        _prismatic_input(mesh, "cube", "")


def test_prismatic_adapter_preserves_original_curves_faces_and_layer_links():
    from wildmeshing.pipeline import _prismatic_input
    mesh = {"V": np.eye(6, 3),
            "vertex_attributes": {"vid": {"values": np.arange(6)},
                                  "corr_input_vid": {"values": [-1,-1,-1,-1,0,4]}},
            "cells": {
                "edge": {"connectivity": np.array([[0,1]]), "attributes": {}},
                "triangle": {"connectivity": np.array([[1,2,4]]), "attributes": {}},
                "tetrahedron": {"connectivity": np.array([[0,1,2,3],[0,1,4,5]]),
                    "attributes": {"tags": {"values": [[1,0],[0,1]], "labels": ["cube","b"]}}}}}
    converted = _prismatic_input(mesh, "cube", "b")
    assert set(converted['cells']) == {'edge','triangle','tetrahedron'}
    assert np.array_equal(converted['cells']['edge']['connectivity'], [[0,1]])
    assert np.array_equal(converted['cells']['triangle']['connectivity'], [[1,2,4]])
    # The adapter leaves the two layer links intact for C++ junction handling.
    assert converted['vertex_attributes']['corr_input_vid']['values'].tolist() == [-1,-1,-1,-1,0,4]
    assert converted['vertex_attributes']['labels']['values'][4] == 2


def test_a_polyline_txt_input_is_read_as_its_curves(tmp_path):
    # image-simulation's png_to_polylines: each "# ring" a closed loop, "x y" per line.
    (tmp_path / "rings.txt").write_text("# bin: gray in [140, 220]\n# ring outer\n0 0\n1 0\n"
                                        "1 1\n# ring hole\n0.2 0.2\n0.4 0.2\n0.4 0.4\n")
    mesh = read_input(str(tmp_path / "rings.txt"))
    assert mesh["V"].tolist() == [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0.2, 0.2, 0], [0.4, 0.2, 0],
                                  [0.4, 0.4, 0]]
    assert mesh["cells"]["edge"]["connectivity"].tolist() == [[0, 1], [1, 2], [2, 0], [3, 4],
                                                               [4, 5], [5, 3]]
    # As read_mesh reads an OBJ's 'l' records.
    obj = tmp_path / "rings.obj"
    obj.write_text("".join(f"v {x} {y} {z}\n" for x, y, z in mesh["V"])
                   + "".join(f"l {a + 1} {b + 1}\n" for a, b in
                             mesh["cells"]["edge"]["connectivity"]))
    assert same(read_input(str(obj)), mesh)
    r = Pipeline([], str(tmp_path), inputs={"rings": "rings.txt"}).run()["rings"]
    assert r["source"] == "file" and same(r["outputs"]["mesh"], mesh)


@pytest.mark.parametrize("built_in", [False, True])
def test_the_polyfem_operations_are_components_only_with_polyfem_built_in(monkeypatch, built_in):
    """laplacian_smoothing, minimum_separation and polyfem_sim are components while the module runs
    PolyFEM in process; a stage naming one, on a module built without, says so."""
    monkeypatch.setattr(pipeline, "_in_process", lambda: built_in)
    listed = {"laplacian_smoothing", "minimum_separation", "polyfem_sim"} & set(
        pipeline.components())
    assert listed == ({"laplacian_smoothing", "minimum_separation", "polyfem_sim"}
                      if built_in else set())
    sim = [{"name": "sim", "component": "polyfem_sim",
            "options": {"input": {"from": "m", "output": "mesh"}, "bodies": ["tag_0"]}}]
    if built_in:
        Pipeline(sim, inputs={"m": "m.msh"})
    else:
        with pytest.raises(ValueError, match="sim: polyfem_sim needs a wildmeshing built with "
                                             "WMTK_WITH_POLYFEM"):
            Pipeline(sim, inputs={"m": "m.msh"})


def test_a_polyfem_stage_has_no_file_options_and_its_key_holds_the_ops_sources(monkeypatch):
    """A stage has no file route: smoothing's and separation's output and save_vtu are not its
    options, polyfem_sim's output (PolyFEM's own section) is. The polyfem_ops sources are in a
    PolyFEM stage's key, not in another stage's."""
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    for component in ["laplacian_smoothing", "minimum_separation"]:
        rules = pipeline.spec(component)
        root = next(r for r in rules if r["pointer"] == "/")
        assert not {"output", "save_vtu"} & set(root["optional"] + root["required"])
        assert not [r for r in rules if r["pointer"].split("/")[1] in ("output", "save_vtu")]
    assert "output" in next(r for r in pipeline.spec("polyfem_sim") if r["pointer"] == "/")[
        "optional"]

    smooth = {"name": "s", "component": "laplacian_smoothing",
              "options": {"input": {"from": "m", "output": "mesh"}}}
    remesh = {"name": "r", "component": "isotropic_remeshing",
              "options": {"input": {"from": "m", "output": "mesh"}}}
    p = Pipeline([smooth, remesh], inputs={"m": "m.msh"})
    keys = {"m": "input key"}
    before = p._key(smooth, keys), p._key(remesh, keys)
    monkeypatch.setattr(pipeline, "_polyfem_ops_hash", "other sources")
    assert p._key(smooth, keys) != before[0] and p._key(remesh, keys) == before[1]


def test_headless_runs_the_file_once_then_takes_it_from_the_cache(tmp_path, capsys):
    # Each component in a process of its own, as the window runs it; a stage's log path printed
    # as it starts.
    path = write(tmp_path, stages()[:2])
    assert gui.main([path, "--headless"]) == 0
    out = capsys.readouterr().out
    log = re.search(r"^1\. remesh \(isotropic_remeshing\): running, log (\S+)$", out, re.M)[1]
    assert os.path.dirname(log) == str(tmp_path / "p_cache") and os.path.exists(log)
    assert re.search(r"^2\. simplify_a \(qslim\): done in \S+ s$", out, re.M)
    assert out.endswith("done: 2 run\n")
    assert checkpoint.verified(str(tmp_path / "out" / "remesh"))  # its save, as the window's

    assert gui.main([path, "--headless"]) == 0
    out = capsys.readouterr().out
    assert "running" not in out and out.endswith("done: 2 from the cache\n")
    assert f"1. remesh (isotropic_remeshing): from the cache, log {log}\n" in out


def test_headless_names_a_failed_stage_its_cause_and_its_log(tmp_path, capsys):
    bad = {"name": "bad", "component": "tracking", "options": {"operation": "bogus"}}
    assert gui.main([write(tmp_path, [stages()[0], bad]), "--headless"]) == 1
    out = capsys.readouterr().out
    assert re.search(r"^2\. bad \(tracking\): FAILED: \w+: ", out, re.M)
    with open(re.search(r"^2\. bad \(tracking\): log (\S+)$", out, re.M)[1]) as f:
        assert '"bogus"' in f.read()
    assert "done:" not in out
    assert gui.main([str(tmp_path / "none.json"), "--headless"]) == 1
    assert "FileNotFoundError" in capsys.readouterr().out


def test_no_sim_runs_only_headless(tmp_path, capsys):
    for argv in ([write(tmp_path, stages()), "--no-sim"], ["--headless"]):
        with pytest.raises(SystemExit) as stopped:
            gui.main(argv)
        assert stopped.value.code == 2
    err = capsys.readouterr().err
    assert "--no-sim runs only with --headless" in err and "--headless needs a pipeline" in err


def sim_stages():
    """The remeshing, a simulation of it, a stage reading the simulation, and one reading the
    remeshing below them."""
    remesh = stages()[0]
    del remesh["save"]
    return [remesh,
            {"name": "sim", "component": "polyfem_sim", "save_frames": "frames",
             "options": {"input": ref("remesh"), "bodies": ["tag_0"]}},
            {"name": "after", "component": "qslim",
             "options": {"input": ref("sim"), "eps_rel": 1e-2, "target_rel": 0.9}},
            {"name": "side", "component": "qslim",
             "options": {"input": ref("remesh"), "eps_rel": 1e-2, "target_rel": 0.9}}]


def test_no_sim_leaves_out_the_simulation_and_what_reads_it(tmp_path, capsys, monkeypatch):
    # On a module without PolyFEM: refused as it is, its meshing run with --no-sim.
    path = write(tmp_path, sim_stages())
    monkeypatch.setattr(pipeline, "_in_process", lambda: False)
    assert gui.main([path, "--headless"]) == 1
    assert "sim: polyfem_sim needs a wildmeshing built with WMTK_WITH_POLYFEM" in \
        capsys.readouterr().out
    assert gui.main([path, "--headless", "--no-sim"]) == 0
    out = capsys.readouterr().out
    assert "2. sim (polyfem_sim): skipped (--no-sim)\n3. after (qslim): skipped (--no-sim)\n" in out
    assert re.search(r"^4\. side \(qslim\): done in ", out, re.M)
    assert out.endswith("done: 2 run, 2 skipped\n")
    assert not (tmp_path / "frames").exists()

    # The stages kept have the keys they have in the whole pipeline: its run takes them from the
    # cache.
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    whole = Pipeline.load(path)
    with open(tmp_path / "box.obj", "rb") as f:
        keys = {"box": pipeline.hashlib.sha256(f.read()).hexdigest()}
    for stage in whole.stages:
        keys[stage["name"]] = whole._key(stage, keys)
    for name in ["remesh", "side"]:
        assert checkpoint.verified(os.path.join(whole.cache, keys[name]))["key"] == keys[name]
    skipped = Pipeline.load(path, skip=pipeline.SIMULATIONS)
    assert [s["name"] for s in skipped.stages] == ["remesh", "side"]
    assert skipped.skipped == ["sim", "after"] and whole.skipped == []


# A simulation's result without PolyFEM: two tets of the bodies a and b, at rest, and a frame per
# step kept, the vertices moved 0.1 * step along x; the steps' times 0.1 * step.
TETS = {"V": np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1]], dtype=float),
        "cells": {"tetrahedron": {
            "connectivity": np.array([[0, 1, 2, 3], [1, 2, 3, 4]], dtype=np.int64),
            "attributes": {"tags": {"values": np.array([[1, 0], [0, 1]], dtype=np.uint8),
                                    "labels": ["a", "b"]}}}}}


def simulated(steps):
    frames = {f"displacement_{k}": np.tile([0.1 * k, 0.0, 0.0], (5, 1)) for k in steps}
    return ({"mesh": {**TETS, "vertex_attributes": frames}},
            {"steps": list(steps), "time": [0.1 * k for k in steps], "max_displacement": 0.1})


@pytest.fixture
def simulations(monkeypatch):
    """polyfem_sim a component, its runs counted, each giving simulated(options["kept"]), its
    frames first to on_frame when given, as polyfem_sim.simulation gives them."""
    count = collections.Counter()
    invoke = pipeline._invoke

    def fake(component, options, meshes, on_frame=None):
        if component != "polyfem_sim":
            return invoke(component, options, meshes, on_frame)
        count["polyfem_sim"] += 1
        outputs, report = simulated(options["kept"])
        rest = {k: v for k, v in outputs["mesh"].items() if k != "vertex_attributes"}
        for step, t in zip(report["steps"], report["time"]) if on_frame else []:
            on_frame(rest, step, t, outputs["mesh"]["vertex_attributes"][f"displacement_{step}"])
        return outputs, report
    monkeypatch.setattr(pipeline, "_in_process", lambda: True)
    monkeypatch.setattr(pipeline, "_invoke", fake)
    return count


def vtu_array(path, name):
    """An array of a VTU paraviewo wrote (base64: a UInt64 byte count, then the values): its points
    for "Points", else its field `name`; a row per point or cell."""
    piece = ET.parse(path).getroot().find("UnstructuredGrid/Piece")
    array = piece.find("Points/DataArray") if name == "Points" else next(
        a for a in piece.iter("DataArray") if a.get("Name") == name)
    raw = base64.b64decode(array.text.strip())
    values = np.frombuffer(raw[8:], {"Float64": np.float64}[array.get("type")])
    return values.reshape(-1, int(array.get("NumberOfComponents", 1)))


def test_save_frames_writes_a_paraview_series_once_per_result(tmp_path, simulations):
    sim = {"name": "sim", "component": "polyfem_sim", "save_frames": "out/frames",
           "options": {"input": ref("box"), "bodies": ["a", "b"], "kept": [0, 2]}}
    path = write(tmp_path, [sim])
    p = Pipeline.load(path)
    folder = tmp_path / "out" / "frames"
    assert p.run()["sim"]["frames"] == (str(folder), True)
    assert sorted(os.listdir(folder)) == ["sim.pvd", "sim_0.vtu", "sim_2.vtu", "sim_frames.json"]
    assert re.findall(r'timestep="([^"]+)" group="" part="0" file="([^"]+)"',
                      (folder / "sim.pvd").read_text()) == [("0.0", "sim_0.vtu"),
                                                            ("0.2", "sim_2.vtu")]
    moved = np.tile([0.2, 0.0, 0.0], (5, 1))
    assert np.allclose(vtu_array(folder / "sim_2.vtu", "Points"), TETS["V"] + moved)
    assert np.allclose(vtu_array(folder / "sim_2.vtu", "displacement"), moved)
    assert vtu_array(folder / "sim_2.vtu", "a").ravel().tolist() == [1, 0]  # a field per body
    assert vtu_array(folder / "sim_2.vtu", "b").ravel().tolist() == [0, 1]

    # Again, from memory, and in a new Pipeline from the cache: the frames are there, not
    # written again.
    stamps = {f: os.stat(folder / f).st_mtime_ns for f in os.listdir(folder)}
    again = p.run()["sim"]
    assert again["source"] == "memory" and again["frames"] == (str(folder), False)
    fresh = Pipeline.load(path).run()["sim"]
    assert fresh["source"] == "cache" and fresh["frames"] == (str(folder), False)
    assert {f: os.stat(folder / f).st_mtime_ns for f in os.listdir(folder)} == stamps
    assert simulations["polyfem_sim"] == 1

    # Another result replaces them, the frames it does not have removed.
    p.stages[0]["options"]["kept"] = [0, 1]
    assert p.run()["sim"]["frames"] == (str(folder), True)
    assert sorted(os.listdir(folder)) == ["sim.pvd", "sim_0.vtu", "sim_1.vtu", "sim_frames.json"]


def test_on_frame_gets_a_simulation_s_frames_while_it_runs(tmp_path, simulations):
    """A simulation stage that runs passes each frame to on_frame, with its name and the mesh at
    rest: the frames its result then holds. Other stages, and a result from memory or the cache,
    pass none."""
    sim = {"name": "sim", "component": "polyfem_sim",
           "options": {"input": ref("box"), "bodies": ["a", "b"], "kept": [0, 2, 4]}}
    path = write(tmp_path, [stages()[0], sim])
    got = []
    r = Pipeline.load(path).run(on_frame=lambda *frame: got.append(frame))["sim"]
    assert [(name, step, t) for name, _, step, t, _ in got] == [
        ("sim", 0, 0.0), ("sim", 2, 0.2), ("sim", 4, 0.4)]
    mesh = r["outputs"]["mesh"]
    for _, rest, step, _, displacement in got:
        assert rest is got[0][1]  # one mesh at rest
        np.testing.assert_array_equal(rest["V"], mesh["V"])
        np.testing.assert_array_equal(displacement,
                                      mesh["vertex_attributes"][f"displacement_{step}"])
    got.clear()
    assert Pipeline.load(path).run(on_frame=lambda *frame: got.append(frame))["sim"][
        "source"] == "cache"
    assert got == [] and simulations["polyfem_sim"] == 1


def test_save_frames_set_after_the_run_is_written_by_the_next(tmp_path, simulations):
    sim = {"name": "sim", "component": "polyfem_sim",
           "options": {"input": ref("box"), "bodies": ["a"], "kept": [3]}}
    p = Pipeline.load(write(tmp_path, [sim]))
    assert "frames" not in p.run()["sim"]
    p.stages[0]["save_frames"] = "later"
    r = p.run()["sim"]
    assert r["source"] == "memory" and r["frames"] == (str(tmp_path / "later"), True)
    assert simulations["polyfem_sim"] == 1 and (tmp_path / "later" / "sim_3.vtu").exists()


def test_save_frames_is_for_a_simulation_and_a_2d_one_is_written_in_its_plane(tmp_path):
    with pytest.raises(ValueError, match="save_frames writes a simulation's frames, and "
                                         "isotropic_remeshing is not one"):
        Pipeline.load(write(tmp_path, [{**stages()[0], "save_frames": "f"}]))
    # A 2D run's triangles, its displacement two columns: three in the file, z 0.
    square = {"V": np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], dtype=float),
              "vertex_attributes": {"displacement_1": np.tile([0.5, -0.5], (4, 1))},
              "cells": {"triangle": {"connectivity": np.array([[0, 1, 2], [0, 2, 3]]),
                                     "attributes": {}}}}
    pvd = pipeline.write_frames(square, {"time": [0.25]}, str(tmp_path / "f2"), "flat")
    assert 'timestep="0.25"' in open(pvd).read()
    vtu = tmp_path / "f2" / "flat_1.vtu"
    assert np.allclose(vtu_array(vtu, "displacement"), np.tile([0.5, -0.5, 0.0], (4, 1)))
    assert np.allclose(vtu_array(vtu, "Points")[:, 2], 0.0)


def test_a_stage_log_takes_each_python_line_as_it_is_printed(tmp_path):
    """While a component writes its log (pipeline._captured), Python's prints land in the file
    line by line, as on a terminal, also in a process whose stdout is no terminal: the window
    reads the file as it grows. Afterwards, sys.stdout buffers as it did before."""
    import subprocess
    import sys
    code = (
        "import sys\n"
        "from wildmeshing.pipeline import _captured\n"
        "before = sys.stdout.line_buffering\n"
        "with _captured(sys.argv[1]):\n"
        "    print('first')\n"
        "    seen = open(sys.argv[1]).read()\n"
        "sys.stderr.write(repr((seen, before, sys.stdout.line_buffering)))\n")
    log = tmp_path / "s.log"
    r = subprocess.run([sys.executable, "-c", code, str(log)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert r.stderr.strip().splitlines()[-1] == repr(("first\n", False, False))
    assert log.read_text() == "first\n"

