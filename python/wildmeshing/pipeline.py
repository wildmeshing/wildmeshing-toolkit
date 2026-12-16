"""A pipeline of components: its inputs, named mesh files, and a JSON list of stages, each calling
one component, whose option values may refer to an input or to an earlier stage's output mesh,
report value or option.

    {"cache": "<folder>", "inputs": {"box": "box.obj"}, "stages": [
        {"name": "remesh", "component": "isotropic_remeshing", "save": "out/remesh",
         "options": {"input": {"from": "box", "output": "mesh"}, "history_output": "h"}},
        {"name": "map", "component": "tracking",
         "options": {"history": {"from": "remesh", "report": "history"}}}]}

    from wildmeshing.pipeline import Pipeline
    results = Pipeline.load("pipeline.json").run()

A reference {"from": S, "output": O} passes the mesh O of stage S under the mesh name S (O is
"mesh") or S.O -- an input S has one output, its mesh; {"from": S, "report": K} passes report[K]
of S as it is; {"from": S, "option": K} passes S's option K -- as S sets it, else its spec
default -- known before anything runs. A stage refers only to the inputs and the stages above it,
so the list order is a run order. Names -- of inputs and stages, one set -- are letters, digits,
'_' and '-', as a tag expression reads a label. Paths are relative to the pipeline file; the
cache defaults to <pipeline stem>_cache next to it. An input file is read by read_input(): a 2D
polyline .txt as its curves, any other file by wildmeshing.read_mesh.

An input's key is the sha256 of its file's bytes; a stage's key is the sha256 of its component,
its options with each option reference resolved and each other reference replaced by (key of S,
kind, O or K, and for an output the mesh name it is passed under), and the sha256 of the
installed compiled module -- not the version string, which a hand-copied install leaves stale.
A component is one of the compiled module's or, when the module runs PolyFEM in this process
(built with WMTK_WITH_POLYFEM), a PolyFEM operation (POLYFEM: laplacian_smoothing,
minimum_separation, polyfem_sim), whose key also holds the sha256 of the polyfem_ops sources.
A stage takes, in order, the result in memory with its key while its `save` stem holds it, a
checkpoint
(wildmeshing.checkpoint: the cache entry <cache>/<key>, or the stage's `save` stem) whose record
holds its key and whose files still hash as saved, else it runs; the cache entry and the `save`
stem then hold its checkpoint. A file used for a stage was so written for that stage's key and
has not changed since. A rerun need not give the same bits: with num_threads > 1 the scheduler's
order varies; the cache keeps one valid run.

A simulation stage (SIMULATIONS) may name a folder, "save_frames": its result's frames go there as
a ParaView series (write_frames) once per result, whether the stage ran or came from memory, the
cache or its save; a stage of another component naming one is refused. A stage has only the keys
STAGE_KEYS (name, component, options, save, save_frames): any other is refused. Neither `save` nor
`save_frames` is in a key: setting one reruns nothing. While a simulation or separation stage
runs (LIVE_FRAMES), run()'s on_frame gets each frame it keeps -- a simulation's time steps, a
separation's solves -- as soon as it is solved, in its process of its own too, in memory: a window
shows the frames so far. Pipeline.load(path, skip) leaves out the
stages calling a component of `skip`, and the stages reading them, before anything is checked: with
skip=SIMULATIONS, a module built without PolyFEM runs a pipeline's meshing.

While a component runs, the process's stdout and stderr -- where the C++ log goes -- are
redirected into <cache>/<key>.log. A failed stage raises StageFailed, keeps its log, and the
stages after it do not run. With `process` set, each component runs in a process of its own, the
meshes and its result over a pipe: a crash fails only its stage, and stop() ends the running one
(StageStopped).
"""
import contextlib
import copy
import ctypes
import hashlib
import importlib
import json
import multiprocessing
import os
import re
import sys
import time

import numpy as np

import wildmeshing

from . import checkpoint

# prismatic_mesh reads fixed names: the regions tag_0 (the input volume) and offset (the band), and
# vertex labels 1 input / 2 offset / 0 background. Until it takes its regions by label, a pipeline
# selects them with two tag expressions its C++ spec does not have yet, and the input is rebuilt
# here: tag_0 and offset the tets each expression selects, the labels from the offsets'
# correspondence (corr_input_vid, by vid). The JSON stays as it is once the C++ side reads these
# options.
OPTIONS = {"prismatic_mesh": [
    {"pointer": "/input_tags", "type": "string", "labels": "expression", "default": "",
     "doc": "The input volume (tag_0), a tag expression. Read by wildmeshing.pipeline for now."},
    {"pointer": "/offset_tags", "type": "string", "labels": "expression", "default": "",
     "doc": "The band (offset), a tag expression. Read by wildmeshing.pipeline for now."}]}

# The PolyFEM operations, components written in Python: {component: (its package in polyfem_ops,
# the memory interface a stage calls, its options a stage does not have)}. A stage has no file
# route: `output` names the file one writes, and save_vtu writes PolyFEM's. They are components
# only while the module runs PolyFEM in this process (built with WMTK_WITH_POLYFEM).
POLYFEM = {"laplacian_smoothing": ("laplacian_smoothing", "smooth", {"output", "save_vtu"}),
           "minimum_separation": ("minimum_separation", "separate", {"output", "save_vtu"}),
           "polyfem_sim": ("polyfem_sim", "simulation", set())}
POLYFEM_OPS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "polyfem_ops")
# The components that simulate, not mesh: what a headless run's --no-sim leaves out, and the only
# stages that have frames (save_frames).
SIMULATIONS = ("polyfem_sim",)
# The components that send frames while they run (run()'s on_frame), in memory: a simulation its
# time steps, a separation each solve's result. Only a simulation's are written (save_frames).
LIVE_FRAMES = SIMULATIONS + ("minimum_separation",)
# The keys a stage may have: any other is refused, so that a misspelt one (a save_dir for
# save_frames) does not go unnoticed.
STAGE_KEYS = ("name", "component", "options", "save", "save_frames")
FRAME = re.compile(r"displacement_(\d+)")  # a simulation's frame (polyfem_sim): its step


def _in_process():
    return hasattr(wildmeshing._core, "polyfem_simulate")


def components():
    """The components a stage may call: the compiled module's, then the PolyFEM operations when
    it runs PolyFEM in this process."""
    return wildmeshing.components() + (list(POLYFEM) if _in_process() else [])


def spec(component):
    """The component's option rules: the compiled module's spec, or a PolyFEM operation's
    spec.json without the options a stage does not have."""
    if component not in POLYFEM:
        return wildmeshing.spec(component)
    package, _, dropped = POLYFEM[component]
    with open(os.path.join(POLYFEM_OPS, package, "spec.json")) as f:
        rules = json.load(f)
    out = []
    for rule in rules:
        if rule["pointer"] == "/":
            rule = dict(rule, optional=[k for k in rule.get("optional", []) if k not in dropped])
        elif rule["pointer"].split("/")[1] in dropped:
            continue
        out.append(rule)
    return out


_polyfem_ops_hash = None


def _polyfem_ops_sha256():
    """The sha256 of the polyfem_ops sources, which turn a PolyFEM stage's options into what
    PolyFEM runs: part of its key, as the compiled module is."""
    global _polyfem_ops_hash
    if _polyfem_ops_hash is None:
        h = hashlib.sha256()
        for folder, dirs, files in sorted(os.walk(POLYFEM_OPS)):
            dirs[:] = sorted(d for d in dirs if d != "__pycache__")
            for name in sorted(files):
                if name.endswith((".py", ".json")):
                    path = os.path.join(folder, name)
                    h.update(os.path.relpath(path, POLYFEM_OPS).encode() + b"\0")
                    with open(path, "rb") as f:
                        h.update(hashlib.sha256(f.read()).digest())
        _polyfem_ops_hash = h.hexdigest()
    return _polyfem_ops_hash


def _prismatic_input(mesh, input_tags, offset_tags):
    """The mesh as prismatic_mesh reads it: regions tag_0, offset and ambient, and vertex labels 1
    on the input volume and on every correspondence target, 2 on every vertex with one.
    Keep original lower-dimensional simplices and raw layer links: C++ resolves shared
    roles as protected junctions without moving the original source geometry."""
    if not input_tags or not offset_tags:
        raise ValueError("prismatic_mesh: give both input_tags and offset_tags")
    attributes = mesh.get("vertex_attributes", {})
    if "corr_input_vid" not in attributes:
        raise ValueError("prismatic_mesh: the input has no corr_input_vid (run the offsets with"
                         " save_offset_correspondence)")
    tets = mesh["cells"]["tetrahedron"]
    tags = tets["attributes"]["tags"]
    values, labels = np.asarray(tags["values"]), list(tags["labels"])

    def selected(expr):
        # simwild's parser, as every component reads an expression; one evaluation per distinct
        # set of regions a tet is in.
        e = wildmeshing.Expression(expr, labels)
        if e.has_unknown_names():
            raise ValueError(f"prismatic_mesh: {expr!r} names a region the input does not have"
                             f" (it has {', '.join(labels)})")
        rows, inverse = np.unique(values == 1, axis=0, return_inverse=True)
        chosen = [e.eval({n for n, x in zip(labels, row) if x}) for row in rows]
        return np.array(chosen, bool)[inverse.ravel()]
    tag_0, band = selected(input_tags), selected(offset_tags)
    vid = np.asarray(attributes["vid"]["values"]).ravel()
    corr = np.asarray(attributes["corr_input_vid"]["values"]).ravel()
    row = {v: k for k, v in enumerate(vid)}
    vertex = np.zeros(len(vid), np.int64)
    vertex[np.unique(tets["connectivity"][tag_0])] = 1
    vertex[[row[c] for c in corr[corr >= 0]]] = 1
    vertex[corr >= 0] = 2
    cells = {kind: block for kind, block in mesh["cells"].items() if kind in ("edge", "triangle")}
    cells["tetrahedron"] = {"connectivity": tets["connectivity"], "attributes": {
        "tags": {"values": np.stack([tag_0, band, ~(tag_0 | band)], 1).astype(np.uint8),
                 "labels": ["tag_0", "offset", "ambient"]}}}
    return {"V": mesh["V"],
            "vertex_attributes": {"vid": {"values": vid}, "corr_input_vid": {"values": corr},
                                  "labels": {"values": vertex}},
            "cells": cells}

_module_hash = None


def _module_sha256():
    global _module_hash
    if _module_hash is None:
        with open(wildmeshing._core.__file__, "rb") as f:
            _module_hash = hashlib.sha256(f.read()).hexdigest()
    return _module_hash


class StageFailed(RuntimeError):
    """A stage's component raised, or its process ended without a result; `log` is the path of
    its log."""

    def __init__(self, stage, log):
        super().__init__(f"stage {stage} failed, log: {log}")
        self.stage, self.log = stage, log


class StageStopped(RuntimeError):
    """The run was stopped (Pipeline.stop) at the stage `stage`; `log` is the path of its log, None
    when it had not started."""

    def __init__(self, stage, log=None):
        super().__init__(f"stopped at stage {stage}")
        self.stage, self.log = stage, log


def _invoke(component, options, meshes, on_frame=None):
    """The component on `options` and `meshes`, prismatic_mesh's input rebuilt first (OPTIONS); a
    component of LIVE_FRAMES given on_frame(mesh at rest, step, time, displacements), its frames
    as it solves them."""
    if component == "prismatic_mesh" and ("input_tags" in options or "offset_tags" in options):
        meshes[options["input"]] = _prismatic_input(
            meshes[options["input"]], options.pop("input_tags", []), options.pop("offset_tags", []))
    if component in POLYFEM:
        package, function, _ = POLYFEM[component]
        module = importlib.import_module(f"{__package__}.polyfem_ops.{package}")
        if on_frame is not None and component in LIVE_FRAMES:
            return getattr(module, function)(options, meshes, on_frame)
        return getattr(module, function)(options, meshes)
    return getattr(wildmeshing, component)(options, meshes)


def _child(component, options, meshes, log, conn, frames=False):
    """A stage's process: _invoke, its stdout and stderr into the file `log`; sends ("done",
    (outputs, report)), or ("error", the exception). With `frames`, the frames of a component of
    LIVE_FRAMES before that, as it solves them: ("mesh", the mesh at rest) once, then ("frame",
    (step, time, displacements)) for each."""
    rest = []

    def on_frame(mesh, step, t, displacement):
        if not rest:
            rest.append(mesh)
            conn.send(("mesh", mesh))
        conn.send(("frame", (step, t, displacement)))
    try:
        with _captured(log):
            message = "done", _invoke(component, options, meshes, on_frame if frames else None)
    except Exception as e:
        message = "error", e
    try:
        conn.send(message)
    except Exception as e:  # a result or an exception that does not pickle
        conn.send(("error", RuntimeError(f"{type(e).__name__}: {e}")))


def _is_ref(value):
    return isinstance(value, dict) and set(value) in (
        {"from", "output"}, {"from", "report"}, {"from", "option"})


def _refs(value):
    """Every reference in an option value, lists and objects included."""
    if _is_ref(value):
        yield value
    elif isinstance(value, dict):
        for v in value.values():
            yield from _refs(v)
    elif isinstance(value, list):
        for v in value:
            yield from _refs(v)


def _without(stages, components):
    """`stages` without those calling one of `components` and those reading one of those,
    directly or through others, by any reference (a mesh, a report value, an option): (the stages
    kept, the names left out, in order)."""
    out = []
    for s in stages:
        if s.get("component") in components or any(
                r["from"] in out for r in _refs(s.get("options", {}))):
            out.append(s["name"])
    return [s for s in stages if s["name"] not in out], out


def _replace(value, f):
    """`value` with every reference r replaced by f(r)."""
    if _is_ref(value):
        return f(value)
    if isinstance(value, dict):
        return {k: _replace(v, f) for k, v in value.items()}
    if isinstance(value, list):
        return [_replace(v, f) for v in value]
    return value


def read_input(path):
    """An input file as a mesh: a 2D polyline .txt (image-simulation's png_to_polylines: "x y"
    lines, each "# ring" section one closed loop) as its curves at z = 0, as read_mesh reads an
    OBJ's 'l' records; any other file through wildmeshing.read_mesh."""
    if not path.endswith(".txt"):
        return wildmeshing.read_mesh(path)
    V, E, start = [], [], 0

    def close():
        if len(V) - start >= 3:  # a loop: two points would give the one segment twice
            E.append((len(V) - 1, start))
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith("# ring"):
                close()
                start = len(V)
            elif line and not line.startswith("#"):
                x, y = line.split()[:2]
                if len(V) > start:
                    E.append((len(V) - 1, len(V)))
                V.append((float(x), float(y), 0.0))
    close()
    return {"V": np.array(V, dtype=float).reshape(-1, 3), "vertex_attributes": {},
            "cells": {"edge": {"connectivity": np.array(E, dtype=np.int64).reshape(-1, 2),
                               "attributes": {}}}}


def _values(attribute):
    """An attribute's values: a mesh dictionary's {"values": ...}, or the array itself, as
    polyfem_sim returns its frames."""
    return np.asarray(attribute["values"] if isinstance(attribute, dict) else attribute)


def _frames_record(folder, name):
    """The record write_frames() left in `folder` for the frames named `name`; None without one."""
    try:
        with open(os.path.join(folder, f"{name}_frames.json")) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def frames_hold(folder, name, key):
    """Whether `folder` holds the frames write_frames() wrote there as `name` for the result
    `key`: its record names that key, and each file the record lists is there, of the size
    written."""
    rec = _frames_record(folder, name)
    if rec is None or rec.get("key") != key:
        return False
    for file, size in rec.get("files", {}).items():
        path = os.path.join(folder, file)
        if not os.path.isfile(path) or os.path.getsize(path) != size:
            return False
    return True


def write_frames(mesh, report, folder, name, key=None):
    """A simulation's frames -- polyfem_sim's mesh at rest, a vertex attribute displacement_<step>
    per step kept -- as a ParaView series in `folder`, made if missing: <name>_<step>.vtu per step,
    its cells (tets, else the triangles of a 2D run) at the step's positions, with the point field
    "displacement" (three columns) and a 0/1 cell field per label of the cells' tags (a body),
    written by wildmeshing.write_mesh; <name>.pvd, each step at its time (report["time"], one per
    step), else at its step. Then the record <name>_frames.json, `key` and each file's size, which
    frames_hold() reads; the files the record it replaces listed and this one does not are removed.
    Returns the .pvd's path."""
    attributes = mesh.get("vertex_attributes") or {}
    steps = sorted((int(m.group(1)), a) for a in attributes if (m := FRAME.fullmatch(a)))
    if not steps:
        raise ValueError(f"{name}: no frames to write (no vertex attribute displacement_<step>)")
    cells = mesh["cells"]
    kind = "tetrahedron" if len(cells.get("tetrahedron", {}).get("connectivity", [])) \
        else "triangle"
    block = cells[kind]
    # The VTU writer takes no labels: a field per body, 1 on its cells.
    tags = block.get("attributes", {}).get("tags")
    fields = {}
    if tags is not None:
        member = np.asarray(tags["values"]) != 0
        fields = {label: {"values": member[:, j].astype(np.int64)}
                  for j, label in enumerate(tags["labels"])}
    V = np.asarray(mesh["V"], dtype=float)
    rest = np.zeros((len(V), 3))
    rest[:, :V.shape[1]] = V
    time = (report or {}).get("time")
    if time is None or len(time) != len(steps):
        time = [step for step, _ in steps]
    os.makedirs(folder, exist_ok=True)
    written = []
    for (step, attribute), t in zip(steps, time):
        U = _values(attributes[attribute]).astype(float).reshape(len(V), -1)
        D = np.zeros((len(V), 3))  # the VTU writer refuses a two-column field: a 2D run's
        D[:, :U.shape[1]] = U
        file = f"{name}_{step}.vtu"
        wildmeshing.write_mesh(os.path.join(folder, file), {
            "V": rest + D, "vertex_attributes": {"displacement": {"values": D}},
            "cells": {kind: {"connectivity": block["connectivity"], "attributes": fields}}})
        written.append((float(t), file))
    pvd = f"{name}.pvd"
    with open(os.path.join(folder, pvd), "w") as f:
        f.write('<?xml version="1.0"?>\n'
                '<VTKFile type="Collection" version="0.1" byte_order="LittleEndian">\n'
                '  <Collection>\n')
        for t, file in written:
            f.write(f'    <DataSet timestep="{t!r}" group="" part="0" file="{file}"/>\n')
        f.write("  </Collection>\n</VTKFile>\n")
    files = [pvd] + [file for _, file in written]
    old = _frames_record(folder, name) or {}
    # The record last, replaced in one step, as a checkpoint's.
    record = os.path.join(folder, f"{name}_frames.json")
    with open(f"{record}.tmp", "w") as f:
        json.dump({"key": key, "files": {file: os.path.getsize(os.path.join(folder, file))
                                         for file in files}}, f, indent=1)
    os.replace(f"{record}.tmp", record)
    for file in sorted(set(old.get("files", {})) - set(files)):
        path = os.path.join(folder, file)
        if os.path.basename(file) == file and os.path.isfile(path):  # only what it wrote there
            os.remove(path)
    return os.path.join(folder, pvd)


def _holds(stem, key):
    """Whether the checkpoint <stem> is one saved for `key`, its files as saved."""
    return (checkpoint.verified(stem) or {}).get("key") == key


def _mesh_name(ref):
    return ref["from"] if ref["output"] == "mesh" else f"{ref['from']}.{ref['output']}"


@contextlib.contextmanager
def _captured(path):
    """fds 1 and 2 into the file `path`, restored on the way out, exceptions included; Python's
    sys.stdout and sys.stderr write each line as it is printed meanwhile, as they do on a
    terminal, so that the file -- which the window reads as it grows -- has the module's lines
    as they come, in their order among the C++ log's (spdlog writes each of its lines at once)."""
    # The C library's buffers, flushed on the way out, so that what the module wrote lands in
    # `path`; Windows has no ctypes.CDLL(None) to reach them by.
    libc = ctypes.CDLL(None) if os.name != "nt" else None
    sys.stdout.flush()
    sys.stderr.flush()
    saved = os.dup(1), os.dup(2)
    streams = [(s, s.line_buffering) for s in (sys.stdout, sys.stderr)
               if hasattr(s, "reconfigure") and hasattr(s, "line_buffering")]
    with open(path, "wb") as f:
        try:
            os.dup2(f.fileno(), 1)
            os.dup2(f.fileno(), 2)
            for stream, _ in streams:
                stream.reconfigure(line_buffering=True)
            yield
        finally:
            sys.stdout.flush()
            sys.stderr.flush()
            for stream, line_buffering in streams:
                stream.reconfigure(line_buffering=line_buffering)
            if libc is not None:
                libc.fflush(None)
            os.dup2(saved[0], 1)
            os.dup2(saved[1], 2)
            os.close(saved[0])
            os.close(saved[1])


NAME = re.compile(r"[A-Za-z0-9_-]+")


def check_name(name, taken):
    """Refuse a name already taken, or one a tag expression could not read as a label."""
    if not NAME.fullmatch(name or "") or name in taken:
        raise ValueError(f"name {name!r}: names are unique, of letters, digits, '_' and '-'")


class Pipeline:
    """Inputs, stages and their results in memory, kept across run() calls; edit `inputs` and
    `stages` in place and run again, and only the stages whose keys changed rerun."""

    def __init__(self, stages, root=".", cache=None, inputs=None):
        self.stages, self.root, self.inputs = stages, root, dict(inputs or {})
        self.cache = os.path.join(root, cache or "pipeline_cache")
        self.results = {}
        self.running = None  # (stage, log path) while a component runs, for a live log
        # Each component in a process of its own: a crash fails only its stage, stop() ends it.
        self.process = False
        self.child = None  # that process, while it runs
        self.stopping = False
        self.skipped = []  # the stages load() left out (its `skip`), in order
        names = set()
        for name in self.inputs:
            check_name(name, names)
            names.add(name)
        for stage in stages:
            name = stage["name"]
            check_name(name, names)
            if "component" not in stage:
                raise ValueError(f"stage {name}: a stage calls a component; a file is an input")
            if stage["component"] not in components():
                if stage["component"] in POLYFEM:
                    raise ValueError(f"stage {name}: {stage['component']} needs a wildmeshing "
                                     "built with WMTK_WITH_POLYFEM")
                raise ValueError(f"stage {name}: unknown component {stage['component']}")
            unknown = [k for k in stage if k not in STAGE_KEYS]
            if unknown:
                raise ValueError(f"stage {name}: unknown key{'s' if len(unknown) > 1 else ''} "
                                 f"{', '.join(unknown)}; a stage has {', '.join(STAGE_KEYS)}")
            if "save_frames" in stage and stage["component"] not in SIMULATIONS:
                raise ValueError(f"stage {name}: save_frames writes a simulation's frames, and "
                                 f"{stage['component']} is not one ({', '.join(SIMULATIONS)})")
            for ref in _refs(stage.get("options", {})):
                if ref["from"] not in names:
                    raise ValueError(f"stage {name}: {ref['from']} is not an input or a stage"
                                     " above it")
            names.add(name)

    @classmethod
    def load(cls, path, skip=()):
        """The pipeline in the file `path`, without the stages calling a component of `skip` and
        the stages reading them (_without): left out before anything is checked, so that a module
        without one of those components runs the rest; their names are in `skipped`."""
        with open(path) as f:
            spec = json.load(f)
        root = os.path.dirname(os.path.abspath(path))
        stem = os.path.splitext(os.path.basename(path))[0]
        stages, skipped = _without(spec["stages"], skip)
        pipeline = cls(stages, root, spec.get("cache", f"{stem}_cache"), spec.get("inputs"))
        pipeline.skipped = skipped
        return pipeline

    def _resolved(self, stage):
        """The stage's options with each option reference replaced by the value it names: that
        stage's option as written (its own option references resolved), else the option's spec
        default. Known before anything runs."""
        def value(ref):
            if ref["from"] in self.inputs:
                raise ValueError(f"stage {stage['name']}: {ref['from']} is an input, no options")
            source = next(s for s in self.stages if s["name"] == ref["from"])
            options = self._resolved(source)
            if ref["option"] in options:
                return options[ref["option"]]
            rule = next((r for r in spec(source["component"])
                         if r["pointer"] == "/" + ref["option"]), {})
            if "default" not in rule or rule["default"] == "skip":  # "skip": set at run time
                raise ValueError(f"stage {stage['name']}: {ref['from']} sets no {ref['option']}"
                                 " and it has no default")
            return copy.deepcopy(rule["default"])
        return _replace(stage["options"], lambda r: value(r) if "option" in r else r)

    def _key(self, stage, keys):
        def hashed(r):
            # An output goes in under its mesh name, which a component may take as a label: the
            # name is in the key, so that renaming a stage reruns the stages that read it.
            if "output" in r:
                return [keys[r["from"]], "output", r["output"], _mesh_name(r)]
            return [keys[r["from"]], "report", r["report"]]
        options = _replace(self._resolved(stage), hashed)
        parts = [stage["component"], options, _module_sha256()]
        if stage["component"] in POLYFEM:
            parts.append(_polyfem_ops_sha256())
        text = json.dumps(parts, sort_keys=True)
        return hashlib.sha256(text.encode()).hexdigest()

    def _call(self, stage, key, on_start=None, on_frame=None):
        """Run the stage's component on its references, its log into <cache>/<key>.log, and save
        its checkpoint in the cache; on_start(name, log path) first, and for a component of
        LIVE_FRAMES on_frame(name, mesh at rest, step, time, displacements) for each frame as it
        is solved.
        Returns its outputs, its report and the seconds the run took (wall time; with `process`,
        starting its process and passing the meshes included)."""
        meshes = {}
        frames = None
        if on_frame is not None and stage["component"] in LIVE_FRAMES:
            frames = lambda *frame: on_frame(stage["name"], *frame)  # noqa: E731

        def resolve(ref):
            source = self.results[ref["from"]]
            kind = "output" if "output" in ref else "report"
            found = source["outputs" if kind == "output" else "report"]
            if ref[kind] not in found:
                raise ValueError(f"stage {stage['name']}: {ref['from']} has no {kind} {ref[kind]}")
            if kind == "report":
                return found[ref["report"]]
            meshes[_mesh_name(ref)] = found[ref["output"]]
            return _mesh_name(ref)

        def shown(ref):
            # A history as the cache file of the stage it came from.
            value = resolve(ref)
            if isinstance(value, bytes):
                return f"{self.results[ref['from']]['key']}_{ref['report']}.history"
            return value

        resolved = self._resolved(stage)
        options = _replace(resolved, resolve)
        os.makedirs(self.cache, exist_ok=True)
        log = os.path.join(self.cache, f"{key}.log")
        if on_start is not None:
            on_start(stage["name"], log)
        self.running = stage["name"], log
        start = time.monotonic()
        try:
            if self.process:
                outputs, report = self._in_child(stage, options, meshes, log, frames)
            else:
                with _captured(log):
                    outputs, report = _invoke(stage["component"], options, meshes, frames)
        except StageStopped:
            raise
        except Exception as e:
            with open(log, "a") as f:  # the error, which the C++ log need not hold
                f.write(f"\n{type(e).__name__}: {e}\n")
            raise StageFailed(stage["name"], log) from e
        finally:
            self.running = None
        seconds = time.monotonic() - start
        checkpoint.save(outputs, os.path.join(self.cache, key), report, key=key,
                        component=stage["component"], options=_replace(resolved, shown),
                        seconds=seconds)
        return outputs, report, seconds

    def _in_child(self, stage, options, meshes, log, on_frame=None):
        """_invoke in a process of its own, the meshes and the result over a pipe, as
        image-simulation's pipeline window ran its stages; with on_frame, a simulation's frames
        too, as they come (_child)."""
        ctx = multiprocessing.get_context("spawn")
        receive, send = ctx.Pipe(duplex=False)
        self.child = ctx.Process(target=_child, daemon=True,
                                 args=(stage["component"], options, meshes, log, send,
                                       on_frame is not None))
        self.child.start()
        send.close()
        message, rest = None, None
        try:
            # Read as it comes: the child cannot end before its result is read.
            while message is None and (self.child.is_alive() or receive.poll()):
                if receive.poll(0.1):
                    kind, value = receive.recv()
                    if kind == "mesh":
                        rest = value
                    elif kind == "frame":
                        on_frame(rest, *value)
                    else:
                        message = kind, value
        except EOFError:  # it ended without sending one
            pass
        self.child.join()
        code, self.child = self.child.exitcode, None
        receive.close()
        if self.stopping:
            with open(log, "a") as f:
                f.write("\nstopped\n")
            raise StageStopped(stage["name"], log)
        if message is None:
            raise RuntimeError(f"its process ended with exit code {code}, without a result")
        if message[0] == "error":
            raise message[1]
        return message[1]

    def stop(self):
        """Stop the run: the running component's process, when there is one, ends now; else the
        run stops before its next stage."""
        self.stopping = True
        child = self.child
        if child is not None:
            child.kill()

    def _component(self, stage, key, on_start=None, on_frame=None):
        """The result of a component stage: from the first of its cache entry and its save stem
        saved for `key` whose files hash as saved, else from running it (_call, which calls
        on_start and on_frame); both then hold it."""
        stems = {"cache": os.path.join(self.cache, key)}
        if "save" in stage:
            stems["save"] = os.path.join(self.root, stage["save"])
        fresh = lambda stem: _holds(stem, key)
        result = None
        for source, stem in stems.items():
            if fresh(stem):
                try:
                    result = {"outputs": checkpoint.load(stem),
                              "report": checkpoint.load_report(stem)}
                except (ValueError, OSError):  # changed since it was verified
                    continue
                origin = stem
                result.update(key=key, source=source, log=f"{stem}.log")
                break
        if result is None:
            outputs, report, seconds = self._call(stage, key, on_start, on_frame)
            origin = stems["cache"]
            result = {"outputs": outputs, "report": report, "key": key, "source": "run",
                      "log": f"{origin}.log", "seconds": seconds}
        rec = checkpoint.record(origin)
        # The run's time travels with its checkpoint; one saved before it was recorded has none.
        timed = {"seconds": rec["seconds"]} if "seconds" in rec else {}
        result.update(timed)
        for stem in stems.values():
            if stem != origin and not fresh(stem):
                log = None
                if os.path.exists(result["log"]):
                    with open(result["log"]) as f:
                        log = f.read()
                checkpoint.save(result["outputs"], stem, result["report"], log, key=key,
                                component=rec["component"], options=rec["options"], **timed)
        return result

    def _frames(self, stage, result):
        """The frames of a simulation stage's result in its save_frames folder (write_frames),
        unless the folder holds them (frames_hold); result["frames"] is (the folder, whether they
        were written now)."""
        folder = os.path.join(self.root, stage["save_frames"])
        wrote = not frames_hold(folder, stage["name"], result["key"])
        if wrote:
            try:
                write_frames(result["outputs"]["mesh"], result["report"], folder, stage["name"],
                             result["key"])
            except Exception as e:
                raise RuntimeError(f"stage {stage['name']}: frames not written to {folder}: "
                                   f"{type(e).__name__}: {e}") from e
        result["frames"] = folder, wrote

    def run(self, until=None, on_stage=None, on_start=None, on_frame=None):
        """Read the inputs, then run the stages in order, through the stage named `until` (all
        without), and return {name: {"outputs", "report", "key", "source", "log"}} for each input
        and stage: source is memory, file, cache, save or run, log the path of the stage's log
        (None for an input); a stage also has "seconds", the wall time its run took (_call),
        kept in its checkpoint record -- except one read from a checkpoint saved before the time
        was recorded -- and a stage with save_frames "frames" (_frames), its frames written once
        its result is kept. on_start(name, log path) is called when a stage's component starts,
        on_stage(name, result) after each input and stage, and on_frame(name, mesh at rest, step,
        time, displacements) for each frame a simulation stage keeps, as it is solved, while the
        stage runs: the frames so far, which its result then holds."""
        keys = {}
        self.stopping = False

        def done(name, key, fresh, saved=lambda: True, after=None):
            # The result in memory while its key is unchanged and its save stem holds it (one
            # set since it was made does not), else fresh(); then after(result).
            old = self.results.get(name)
            result = {**old, "source": "memory"} \
                if old is not None and old["key"] == key and saved() else fresh()
            result.pop("frames", None)  # of this run only
            self.results[name] = result
            if after is not None:
                after(result)
            if on_stage:
                on_stage(name, result)

        for name, file in self.inputs.items():
            path = os.path.join(self.root, file)
            with open(path, "rb") as f:
                key = keys[name] = hashlib.sha256(f.read()).hexdigest()
            done(name, key, lambda: {"outputs": {"mesh": read_input(path)},
                                     "report": {}, "key": key, "source": "file", "log": None})
        for stage in self.stages:
            name = stage["name"]
            if self.stopping:
                raise StageStopped(name)
            key = keys[name] = self._key(stage, keys)
            done(name, key, lambda: self._component(stage, key, on_start, on_frame),
                 lambda: "save" not in stage or _holds(os.path.join(self.root, stage["save"]), key),
                 (lambda r: self._frames(stage, r)) if "save_frames" in stage else None)
            if name == until:
                break
        return {name: self.results[name] for name in keys}
