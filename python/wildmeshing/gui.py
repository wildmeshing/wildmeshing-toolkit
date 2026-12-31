"""A pipeline window: stack components as stages, edit their options, run, read each stage's log
and view each stage's result, in one polyscope window -- over wildmeshing.pipeline (the pipeline
file, its stage keys and cache) and wildmeshing.viewer (the view of each stage).

    python -m wildmeshing.gui [<pipeline.json>]
    python -m wildmeshing.gui <pipeline.json> --headless [--no-sim]

With --headless there is no window, and polyscope is not imported: the pipeline file runs once,
start to finish, as "run all" runs it -- each component in a process of its own, each stage from
the cache while it holds the stage's key, so a stage the window ran is not run again, and the
window takes what a headless run ran from the cache -- printing each stage's log path as it
starts (run_headless); the exit status is 0 once every stage succeeded. --no-sim, with
--headless only, leaves out the simulation stages (polyfem_sim) and the stages that read them.

The "specification" window has two titled sections: "Meshes", the inputs, and "Intent
specification", the stages. The inputs are a table: name (editable; every reference follows a
rename), file path ("..." for the system's file dialog; a 2D polyline .txt is read as its
curves), "move", "overlay", "x"; its last row adds one, and "+ box", "+ circle" (2D curves) and
"+ cube" (a surface) write a unit primitive next to the pipeline file and add it, an overlay by
default. "move" puts a gizmo on the input in the view, which moves, turns and scales it; let go,
the placement is written into input_transform of the simwild stages that read it, the only option
that places an input (a 2D input's 3x3, in its plane). "overlay" puts its tag in overlay_tags of
those stages: laid over what is there, the background or a body, instead of displacing it. An
input_transform matrix shows every field at once, from the identity simwild takes for its input
(4x4 for a surface, 3x3 for a curve of a 2D run, none for points and a 3D run's feature curves),
with a "move" of its own above it that writes that matrix alone. In the view, an input's row has
a "transformed" box: drawn where input_transform puts it, or where its file has it. Then the
stages in run order, each with where its last result came from (memory, cache, save, run),
"edited" once it or a stage it reads has changed since, or "failed". A new stage is named
<n>_<component> until typed over, and reads the stage before it: its input that stage's mesh, its
envelope that stage's envelope; the first stage reads the inputs. A tracking stage reads the last
history recorded: of the last stage with history_output set. A new stage goes last, or "after" a
stage chosen: between it and the next, which then reads the new one. "^" and "v" on a stage's
line move it one place: a stage that read the one before it -- its input, its envelope -- reads
the one before it where it lands, so in a chain the two swap places in it; other references
stay, and a move that would leave one reading a stage below is refused. "x" takes a stage
out the same way: the one after it, if it read it, reads what it read; one any other reference
reads is refused. The first stage reads the inputs: it stays first, and nothing goes above it;
it is removed only when nothing reads it. A component stage calls one
component -- the compiled module's, and the PolyFEM operations (laplacian_smoothing,
minimum_separation, polyfem_sim) when it is built with WMTK_WITH_POLYFEM -- on options edited as
the component's spec types them (pipeline.spec: the spec the compiled module holds, so the fields
follow the installed build, or the PolyFEM operation's spec.json): checkboxes, numbers, choices,
text, lists item by item and objects field by field as deep as the spec types them (a list it
bounds, of scalars (a pair) on one line, a matrix of numbers whole; "x" and "+" within its min and
max; a value of a rule that lists types, as the type it has), JSON for what it does not type and
for an object whose rule names no fields. A string its rule also takes as an object of one
required field (a selection of the PolyFEM operations: "tag_0" or {"region": "tag_0", "filter":
"ambient"}) has "+" under it, a dropdown of that object's optional fields: one chosen makes the
string that object, its region, so that a filter can be set. An option naming labels (its
rule's "labels") has a dropdown of the labels the stage can name (Gui.labels), and a red note
when its value names one the stage's input does not have; a stage naming its inputs (simwild,
tetwild, triwild) shows `input` and its per-input lists (their rules' "per_input") as one table,
a row per input. Only
the options set are written to the pipeline; "other
options", folded, lists the others -- a filter, each with its default, its doc as its tooltip,
"+" to set it; EXPERIMENTAL_ and DEBUG_ ones in a group of their own. "ref" turns a value into a
reference to an earlier stage's output mesh, report value or option. Below a stage's options,
its checkpoint: its "save" (wildmeshing.pipeline), a .msh relative to the pipeline file that each
run writes the stage's result to -- set once typed (Enter, or a click elsewhere), none once
emptied, the stage's name its hint -- and "save checkpoint", which writes the result shown there
then and there (to the hint's path when none is set, which it then sets), asking before it
overwrites a file holding another result. A simulation stage (polyfem_sim) has its frames below
it, alike: its "save_frames", a folder that each run writes the result's frames to as a ParaView
series (pipeline.write_frames), and "write frames". Neither reruns anything: no key holds
them. "run", "log", "^",
"v" and "x" (remove) sit on a stage's line, folded or not. "run" runs the pipeline through that
stage in a background
thread -- the stages above it from memory or the cache unless they changed; the bindings release
the GIL, so the window keeps drawing -- and each stage it runs appears in the "view" window,
shown alone; a simulation as soon as it starts, its slider gaining each frame as it is solved
(following the newest while on the last), its result replacing the frames so far when it is done;
while it runs, the top of the view shows the frame drawn and the last step, "frame 57/400".
Each component runs in a process of its own: a crash fails only its stage, and
"stop" ends the running one, the stages after it not run. The "log" window holds a stage's log,
live while it runs, each line in its spdlog level's colour (else its ANSI colour); "clear" hides
the lines so far, "autoscroll" keeps the newest in view; "plot" shows a simwild log's cells,
cells above target and max relative quality after each operation, and an offset log's energy E,
its AMIPS term and its band term, each where it is measured -- at a group's start and after each
smoothing pass -- on the operation axis, or one after another ("smoothing pass"); "stats" is a
table of the stages' results: vertices, cells, min and max AMIPS, whole and per body, and the
time its run took (kept with its checkpoint; one saved before the time was recorded has none),
and for an offset its turns and the remesh passes that ran, from its report. Editing is off
while a run goes on, the run reading the stages as it goes; the rest stays on: a stage and its
"other options" fold and unfold, the filter filters, "log", an option's doc, "save checkpoint" and
"write frames".
"save" writes the pipeline file, asking first over a file this window has not read, or one
changed since it read or wrote it; its paths stay relative to the folder the pipeline was loaded
from (the current folder for a new one). An exception drawing the window shows as its message,
and the window stays.

Needs polyscope (pip install -e ".[viewer]").
"""
import argparse
import collections
import copy
import functools
import hashlib
import json
import os
import queue
import re
import subprocess
import sys
import textwrap
import threading
import traceback

import numpy as np

import wildmeshing as wm

from . import checkpoint
from . import viewer as _viewer
from .pipeline import (OPTIONS, SIMULATIONS, Pipeline, StageFailed, StageStopped, _holds, _is_ref,
                       _refs, _replace, check_name, components, frames_hold, read_input, spec,
                       write_frames)

ZERO = {"bool": False, "int": 0, "float": 0.0, "string": "", "list": [], "object": {}}
SCALARS = ("bool", "int", "float", "string")
RED = (0.9, 0.3, 0.3, 1.0)
MARGIN = 10  # between windows, as polyscope's own
LOG_LINES = 400  # the log window shows the last ones
# A log line's colour (_colored): its spdlog level's, else its ANSI foreground colour's (the
# xterm codes), else the theme's text colour.
LEVELS = {"critical": (1.0, 0.3, 0.3, 1.0), "error": (1.0, 0.42, 0.42, 1.0),
          "warning": (1.0, 0.85, 0.35, 1.0), "debug": (0.55, 0.55, 0.6, 1.0),
          "trace": (0.55, 0.55, 0.6, 1.0)}
SGR = {30: (0.55, 0.55, 0.55, 1.0), 31: (0.95, 0.4, 0.4, 1.0), 32: (0.45, 0.85, 0.5, 1.0),
       33: (0.95, 0.8, 0.35, 1.0), 34: (0.5, 0.65, 1.0, 1.0), 35: (0.9, 0.5, 0.9, 1.0),
       36: (0.4, 0.85, 0.9, 1.0), 37: (0.85, 0.85, 0.85, 1.0), 90: (0.55, 0.55, 0.58, 1.0),
       91: (1.0, 0.45, 0.45, 1.0), 92: (0.5, 0.9, 0.55, 1.0), 93: (1.0, 0.88, 0.4, 1.0),
       94: (0.55, 0.7, 1.0, 1.0), 95: (1.0, 0.55, 1.0, 1.0), 96: (0.45, 0.9, 1.0, 1.0),
       97: (1.0, 1.0, 1.0, 1.0)}
ANSI = re.compile(r"\x1b\[([0-9;]*)m")
SPDLOG = re.compile(r"^\[[^\]]*\] \[[^\]]*\] \[(\w+)\]")  # [time] [logger] [level]
# A simwild log's lines the plot reads (_operations), each without its spdlog prefix.
OPERATION = re.compile(r"^==(splitting|collapsing|swapping|smoothing) *\d*==$")
ITERATION = re.compile(r"^=+it \w+=+$")
QUALITY = re.compile(r"^Quality by tag \((\d+) cells, (\d+) above target, max rel = ([^,]+),")
REFINE = re.compile(r"^>+stuck-refine \(maxE")
# An offset log's lines the plot reads (_energy), each without its spdlog prefix.
ENERGY = re.compile(r"^\[energy step\] turn (\d+) (\S+): E (\S+) \| AMIPS term (\S+) \| "
                    r"band term (\S+)$")
SWEPT = "[exact_swept]"  # begins lines a smoothing pass logs under the exact_swept rule alone
MARKERS = {"splitting": "Up", "collapsing": "Down", "swapping": "Square", "smoothing": "Circle"}
# A PolyFEM operation's log (laplacian smoothing, minimum separation): the lines its progress
# reads (_polyfem), each without its spdlog prefix -- PolyFEM's own, and the operation's.
POLYFEM_OPS = ("laplacian_smoothing", "minimum_separation")
SOLVE = re.compile(r"^Using variational formulation:")  # each PolyFEM call's
# The solver's name may hold spaces: "[SparseRegularizedNewton (reg_weight=1000)]". A Newton
# line: its iteration, the change of the energy since the last iterate |Δf| (nan at the first),
# the gradient norm; a solve's "Starting" line: the energy where it starts, f₀.
NEWTON = re.compile(r"^\[[^\]]+\]\[\w+\] iters=(\d+) (?:Δf=(\S+) )?.*?‖∇f‖=(\S+)")
STARTING = re.compile(r"^Starting .*? solve f₀=(\S+)")
FINISHED = re.compile(r"^\[[^\]]+\]\[\w+\] Finished: (.+?) took [^(]*\(iters=(\d+)"
                      r"(?: .*?‖∇f‖=(\S+))?")
DISTANCE = re.compile(r"^Minimum distance during solve: [^,]+, active distance: ([^,\s]+)"
                      r"(?:, dhat: (\S+))?")
# (Their Newton caps were nl_max_iterations and max_iterations until 2026-12-15.)
SEPARATION = re.compile(r"^\[minimum_separation\] strategy (\w+), sep (\S+), max_iterations "
                        r"(\d+), (?:max_nl|nl_max)_iterations (\d+)")
SMOOTHING = re.compile(r"^\[laplacian_smoothing\] max(?:_nl)?_iterations (\d+)")
GAP = re.compile(r"^Current active distance: (\S+)(?:\s+\(kappa=([^)\s]+)\))?")
PROBE = re.compile(r"^Probe: initial gap ([-+.0-9eE]+|inf)\b")
ENDS = {"Desired separation achieved": "reached", "Reached maximum iterations": "max_iterations",
        "No active distance found": "no contact", "Active distance is infinite": "no contact"}
# The regular tet's and the equilateral triangle's edges from their first vertex, as columns,
# edge length 1: AMIPS measures a cell's map from them (_amips).
REGULAR = {4: np.array([[1.0, 0.5, 0.5], [0.0, np.sqrt(3) / 2, np.sqrt(3) / 6],
                        [0.0, 0.0, np.sqrt(2 / 3)]]),
           3: np.array([[1.0, 0.5], [0.0, np.sqrt(3) / 2]])}
LEFT = 305  # the width of polyscope's own windows, at ui scale 1
# The system's file dialog, in a process of its own: tkinter in this one would share macOS's one
# application object with polyscope's window.
PICK_FILE = """
import sys, tkinter, tkinter.filedialog
root = tkinter.Tk()
root.withdraw()
root.attributes("-topmost", True)
print(tkinter.filedialog.askopenfilename(parent=root, title="mesh file", initialdir=sys.argv[1]))
"""
RIGHT = 520  # the right column's width at start: "specification" and "view"


def _new(rules, pointer):
    """A new value for the option or item at `pointer`: its spec default; else, one its rule
    takes: an object with its required fields, a list with its fewest items, each new in turn;
    else its type's zero."""
    rule = rules.get(pointer, {})
    # "skip": no fixed default, the component sets the option itself.
    if "default" in rule and rule["default"] != "skip":
        return copy.deepcopy(rule["default"])
    kind = _kind(rule)
    if kind == "object":
        return {k: _new(rules, f"{pointer}/{k}") for k in rule.get("required", [])}
    if kind == "list":
        return [_new(rules, pointer + "/*") for _ in range(rule.get("min", 0))]
    return ZERO.get(kind, "")


HAS_TYPE = {"bool": lambda v: isinstance(v, bool),
            "int": lambda v: isinstance(v, int) and not isinstance(v, bool),
            "float": lambda v: isinstance(v, (int, float)) and not isinstance(v, bool),
            "string": lambda v: isinstance(v, str), "list": lambda v: isinstance(v, list),
            "object": lambda v: isinstance(v, dict)}


def _kind(rule, value=None):
    """The rule's type; of the types a rule lists, the one `value` has, else the first."""
    kind = rule.get("type")
    if not isinstance(kind, list):
        return kind
    return next((k for k in kind if value is not None and HAS_TYPE[k](value)), kind[0])


def _widens(rule):
    """The fields a string value of `rule` can gain by taking its object form: the object's
    optional fields, for a rule typing both a string and an object whose one required field
    the string is (a selection: "tag_0" is {"region": "tag_0"}, which can take a filter); []
    for any other rule."""
    kind = rule.get("type")
    if not (isinstance(kind, list) and "string" in kind and "object" in kind) \
            or len(rule.get("required", [])) != 1:
        return []
    return list(rule.get("optional", []))


def _one_line(rules, pointer):
    """Whether the value at `pointer` is drawn on one line: a list of scalars its rule bounds (a
    "max": a pair, a row of a matrix)."""
    rule = rules.get(pointer, {})
    return rule.get("type") == "list" and "max" in rule \
        and rules.get(pointer + "/*", {}).get("type") in SCALARS


def _id(label):
    """`label` as the part of another widget's label after its "##": its own "##" made "/". Dear
    ImGui hashes only what follows the last "###" of a label, and a list entry's label begins
    with "##" (no text shown), so "##" + it would read "####": until 2026-12-01 a field of an entry,
    its dropdown of labels and its "x" hashed alike, and ImGui reported conflicting IDs."""
    return label.replace("##", "/")


def _colored(raw):
    """A log line without its ANSI codes, and its colour (LEVELS, SGR; None: the theme's)."""
    text = ANSI.sub("", raw)
    level = SPDLOG.match(text)
    if level:
        return text, LEVELS.get(level.group(1))
    colour = None
    for m in ANSI.finditer(raw):
        for code in m.group(1).split(";"):
            if code.isdigit() and int(code) in SGR:
                colour = SGR[int(code)]
    return text, colour


def _primitive(kind):
    """The OBJ text of a unit primitive about the origin (image-simulation's scene_setup): "box"
    a square and "circle" 64 segments, 2D curves; "cube" a 3D surface, its faces out."""
    if kind == "cube":
        V = [(x, y, z) for z in (-0.5, 0.5) for y in (-0.5, 0.5) for x in (-0.5, 0.5)]
        V = [V[i] for i in (0, 1, 3, 2, 4, 5, 7, 6)]
        F = [(1, 4, 3), (1, 3, 2), (5, 6, 7), (5, 7, 8), (1, 2, 6), (1, 6, 5), (4, 8, 7),
             (4, 7, 3), (1, 5, 8), (1, 8, 4), (2, 3, 7), (2, 7, 6)]
        return "".join(f"v {x} {y} {z}\n" for x, y, z in V) + \
            "".join(f"f {a} {b} {c}\n" for a, b, c in F)
    if kind == "box":
        V = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]
    else:
        a = np.linspace(0.0, 2.0 * np.pi, 64, endpoint=False)
        V = list(zip(0.5 * np.cos(a), 0.5 * np.sin(a)))
    return "".join(f"v {float(x)!r} {float(y)!r} 0\n" for x, y in V) + \
        "".join(f"l {i + 1} {(i + 1) % len(V) + 1}\n" for i in range(len(V)))


def _dim(mesh):
    """2 for curves alone (simwild's reading: no surface, a curve), else 3."""
    kinds = {k for k, b in mesh.get("cells", {}).items() if len(b["connectivity"])}
    return 2 if kinds == {"edge"} else 3


def _input_kind(mesh):
    """What simwild reads an input mesh as (ComponentIO::input_kind): "surface" with triangles,
    else "curve" with segments, else "points"."""
    kinds = {k for k, b in mesh.get("cells", {}).items() if len(b["connectivity"])}
    return "surface" if "triangle" in kinds else "curve" if "edge" in kinds else "points"


XY = np.ix_([0, 1, 3], [0, 1, 3])  # a 2D placement's rows and columns in a 4x4 one


def _identity(dim):
    """The identity placement of a `dim`-dimensional input, as input_transform takes it: 4x4,
    a 2D one 3x3 (its x, y and homogeneous rows and columns)."""
    return np.eye(4 if dim == 3 else 3).tolist()


def _grid(value):
    """Whether `value` is a matrix of numbers: one row or more, all of one length, of numbers."""
    return isinstance(value, list) and bool(value) and all(
        isinstance(row, list) and row and len(row) == len(value[0])
        and all(HAS_TYPE["float"](x) for x in row) for row in value)


def _as_4x4(m):
    """An input_transform matrix as a 4x4: a 2D one's 3x3 in the x, y and homogeneous rows and
    columns, a 3D one's 4x4 as given; identity for anything else (none given, [], or a size
    simwild refuses)."""
    M = np.eye(4)
    if _grid(m) and np.shape(m) == (3, 3):
        M[XY] = m
    elif _grid(m) and np.shape(m) == (4, 4):
        M = np.array(m, dtype=float)
    return M


def _is_matrix(rules, pointer):
    """Whether the value at `pointer` is a matrix: a list whose rule bounds it (a "max") of
    rows of numbers (simwild's input_transform entries)."""
    rule, row = rules.get(pointer, {}), rules.get(pointer + "/*", {})
    return rule.get("type") == "list" and "max" in rule and row.get("type") == "list" \
        and rules.get(pointer + "/*/*", {}).get("type") in ("float", "int")


def _operations(lines):
    """The plot's data from a simwild log: each operation (a split, collapse, swap or smoothing
    pass), in order, as (kind, cells, cells above target, max relative quality) after it -- the
    first "Quality by tag" line after its header; and the operations each iteration and each
    stuck-refine came before."""
    ops, iterations, refines, kind = [], [], [], None
    for raw in lines:
        line = SPDLOG.sub("", ANSI.sub("", raw)).strip()
        quality = QUALITY.match(line)
        if ITERATION.match(line):
            iterations.append(len(ops))
        elif REFINE.match(line):
            refines.append(len(ops))
        elif OPERATION.match(line):
            kind = OPERATION.match(line).group(1)
        elif kind and quality:
            ops.append((kind, int(quality[1]), int(quality[2]), float(quality[3])))
            kind = None
    return {"ops": ops, "iterations": iterations, "refines": refines}


def _energy(lines):
    """The plot's data from an offset log: each "[energy step]" line, in order, as (x, turn,
    step, E, AMIPS term, band term) -- x its place on the operation axis, k - 0.5 after k
    operation headers: E is measured between operations, at a group's start and after each
    smoothing pass; the operations each iteration starts before, a loop turn (which prints no
    iteration header) at its first line; and whether the band rule is exact_swept, under which
    the logged band term, and so E, is an upper bound -- per-cell value() is loose on rule-(a)
    parts, so it can rise while the true energy falls."""
    steps, iterations, ops, turn, swept = [], [], 0, 0, False
    for raw in lines:
        line = SPDLOG.sub("", ANSI.sub("", raw)).strip()
        energy = ENERGY.match(line)
        if ITERATION.match(line):
            iterations.append(ops)
        elif OPERATION.match(line):
            ops += 1
        elif energy:
            if int(energy[1]) > turn:
                turn = int(energy[1])
                iterations.append(ops)
            steps.append((ops - 0.5, int(energy[1]), energy[2], float(energy[3]),
                          float(energy[4]), float(energy[5])))
        elif line.startswith(SWEPT):
            swept = True
    return {"steps": steps, "iterations": iterations, "swept": swept}


def _passes(steps):
    """_energy()'s steps one after another: each, but a group's "start" equal to the step before
    it -- the same mesh measured again, a turn starting where the pass before it ended."""
    out = []
    for s in steps:
        if not (out and s[2] == "start" and s[3:] == out[-1][3:]):
            out.append(s)
    return out


def _number(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def _polyfem(lines):
    """The progress a PolyFEM operation's log tells (laplacian smoothing, minimum separation):
    its solves -- a PolyFEM call each, from its "Using variational formulation" line -- each
    {"newton": its Newton iterations so far as (iteration, gradient norm), "f0": the energy it
    starts from (its "Starting" line), "energy": the energy at each of those iterations
    (_energy_at; None where the log does not tell), "finished": why and
    after how many iterations it stopped and its last gradient norm (its "Finished:" line;
    None while it runs), "active", "dhat": the active distance and dhat PolyFEM measured last in
    it, and what minimum separation printed after it: "gap" (its "Current active distance", or
    the probe's initial gap), "kappa", "probe", "overshot" (discarded)}; "sep", "strategy",
    "solve_cap" and "newton_cap": the operation's settings, from its first line; and "ended":
    how the separation ended ("reached", "max_iterations", "already separated", "no contact";
    None while it runs, and for smoothing)."""
    out = {"solves": [], "sep": None, "strategy": None, "solve_cap": None, "newton_cap": None,
           "ended": None}
    for raw in lines:
        line = SPDLOG.sub("", ANSI.sub("", raw)).strip()
        if SOLVE.match(line):
            out["solves"].append({"newton": [], "f0": None, "energy": [], "finished": None,
                                  "active": None, "dhat": None, "gap": None, "kappa": None,
                                  "probe": False, "overshot": False})
            continue
        if m := SEPARATION.match(line):
            out.update(strategy=m[1], sep=_number(m[2]), solve_cap=int(m[3]),
                       newton_cap=int(m[4]))
            continue
        if m := SMOOTHING.match(line):
            out["newton_cap"] = int(m[1])
            continue
        if "already separated" in line:
            out["ended"] = "already separated"
        for start, ended in ENDS.items():
            if line.startswith(start):
                out["ended"] = ended
        if not out["solves"]:
            continue
        solve = out["solves"][-1]
        if m := NEWTON.match(line):
            solve["energy"].append(_energy_at(solve, int(m[1]), _number(m[2])))
            solve["newton"].append((int(m[1]), _number(m[3])))
        elif m := STARTING.match(line):
            solve["f0"] = _number(m[1])
        elif m := FINISHED.match(line):
            solve["finished"] = (m[1].strip(), int(m[2]), _number(m[3]))
        elif m := DISTANCE.match(line):
            solve["active"] = _number(m[1])
            solve["dhat"] = _number(m[2]) if m[2] is not None else solve["dhat"]
        elif m := GAP.match(line):
            solve["gap"], solve["kappa"] = _number(m[1]), _number(m[2])
        elif m := PROBE.match(line):
            solve["probe"], solve["gap"] = True, _number(m[1])
        elif line.startswith("Overshot target separation"):
            solve["overshot"] = True
    return out


def _energy_at(solve, k, change):
    """The energy at Newton iterate k of a solve whose energies up to k - 1 are in
    solve["energy"]: its f₀ at the first iterate (k = 0, where PolyFEM logs the change as nan),
    else the last iterate's minus `change`, the |Δf| PolyFEM logged -- its line search accepts
    only steps that lower the energy. None where that is not known (no f₀ in the log)."""
    if k == 0 or change is None or not np.isfinite(change):
        return solve["f0"]
    last = solve["energy"][-1] if solve["energy"] else None
    return None if last is None else last - change


def _newton_series(progress):
    """A PolyFEM operation's Newton iterations one solve after another: (their gradient norms,
    their energies, nan where a log does not tell, and the index where each solve starts)."""
    gradients, energies, starts = [], [], []
    for solve in progress["solves"]:
        starts.append(len(gradients))
        gradients += [np.nan if g is None else g for _, g in solve["newton"]]
        energies += [np.nan if e is None else e for e in solve["energy"]]
    return np.array(gradients, dtype=float), np.array(energies, dtype=float), starts


def _progress_title(component, progress, running):
    """The progress tab's first line: the operation, its settings and how it ended."""
    if component == "minimum_separation":
        text = "minimum separation"
        if progress["strategy"]:
            text += f", strategy {progress['strategy']}"
        if progress["sep"] is not None:
            text += f", target sep {progress['sep']:.4e}"
    else:
        text = "laplacian smoothing"
    if progress["newton_cap"]:
        text += f", at most {progress['newton_cap']} Newton iterations a solve"
    end = {"reached": "reached the target sep",
           "max_iterations": "stopped at max_iterations, short of the target sep",
           "already separated": "already separated", "no contact": "stopped: no contact"}
    if running:
        return text + ": running"
    return text + (f": {end[progress['ended']]}" if progress["ended"] in end else "")


def _solve_columns(component, progress):
    """The progress table's columns: the separation's step parameter -- kappa under the stiffness
    strategy, else dhat -- and its gap only for a separation."""
    if component != "minimum_separation":
        return ["solve", "Newton iterations", "gradient", "stopped"]
    step = "kappa" if progress["strategy"] == "stiffness" else "dhat"
    return ["solve", step, "Newton iterations", "gradient", "stopped", "gap"]


def _solve_row(index, solve, columns, running):
    """A solve's row of the progress table (_polyfem()), under `columns` (_solve_columns()):
    "solving" for the one running, "unfinished" for one a log ends in without its end."""
    finished, newton = solve["finished"], solve["newton"]
    gradient = finished[2] if finished and finished[2] is not None else (
        newton[-1][1] if newton else None)
    cells = {"solve": f"{index}" + (" (probe)" if solve["probe"] else ""),
             "Newton iterations": (str(finished[1]) if finished
                                   else f"{len(newton)} so far" if newton else ""),
             "gradient": "" if gradient is None else f"{gradient:.3g}",
             "stopped": finished[0] if finished else ("solving" if running else "unfinished")}
    for step in ("kappa", "dhat"):
        cells[step] = "" if solve[step] is None else f"{solve[step]:.4g}"
    if solve["gap"] is not None:
        cells["gap"] = f"{solve['gap']:.4e}" + (", overshot: discarded" if solve["overshot"]
                                                  else "")
    elif not finished and running and solve["active"] is not None:
        cells["gap"] = f"{solve['active']:.4e} (solving)"
    else:
        cells["gap"] = ""
    return [cells[c] for c in columns]


def _counter_text(component, progress):
    """Where a running smoothing or separation is, for the top of the view: "solve 2, Newton
    37/1000, gap 1.968e-03 / 2.000e-03" (a separation), "Newton 37/1000, gradient 1.2e-04" (a
    smoothing); None before its first solve."""
    if not progress["solves"]:
        return None
    solve = progress["solves"][-1]
    done = solve["finished"][1] if solve["finished"] else len(solve["newton"])
    newton = f"Newton {done}" + (f"/{progress['newton_cap']}" if progress["newton_cap"] else "")
    if component == "minimum_separation":
        parts = [f"solve {len(progress['solves'])}" + (" (probe)" if solve["probe"] else ""),
                 newton]
        gap = solve["gap"] if solve["gap"] is not None else solve["active"]
        if gap is not None:
            parts.append(f"gap {gap:.3e}" + (f" / {progress['sep']:.3e}"
                                             if progress["sep"] is not None else ""))
        return ", ".join(parts)
    finished = solve["finished"]
    gradient = finished[2] if finished and finished[2] is not None else (
        solve["newton"][-1][1] if solve["newton"] else None)
    return newton + (f", gradient {gradient:.3g}" if gradient is not None else "")


def _amips(V, cells):
    """Each cell's AMIPS, the engine's quality -- the energy its log reports and stop_energy
    bounds: tr(J^T J) / det(J)^(2/3) of a tet (3 at the regular one; the cube root of
    TetOptimizerMesh's quality), tr(J^T J) / det(J) of a triangle (2 at the equilateral one;
    AMIPS2D), J the map from the regular element (REGULAR); inf for an inverted or flat cell, as
    the engine's MAX_ENERGY. A triangle of a 2D mesh (every vertex at one z, as the viewer reads a
    2D chain) is inverted when it turns clockwise; a surface triangle has no side in its plane,
    det(J) its area over the equilateral one's, and is inf only when flat."""
    V = np.asarray(V, float)
    cells = np.asarray(cells, np.int64)
    if cells.shape[1] == 3 and (V.shape[1] == 2 or np.ptp(V[:, 2]) == 0):
        V = V[:, :2]
    edges = np.swapaxes(V[cells[:, 1:]] - V[cells[:, :1]], 1, 2)  # as columns
    J = edges @ np.linalg.inv(REGULAR[cells.shape[1]])
    frobenius = np.einsum("nij,nij->n", J, J)
    if J.shape[1] == J.shape[2]:
        det = np.linalg.det(J)
    else:
        det = np.sqrt(np.linalg.det(np.swapaxes(J, 1, 2) @ J))
    with np.errstate(divide="ignore", invalid="ignore"):
        amips = frobenius / (np.cbrt(det) ** 2 if cells.shape[1] == 4 else det)
    amips[~(det > 0)] = np.inf
    return amips


def _stats(mesh):
    """A mesh's counts and AMIPS range: {"cell": "T", "F" or None, "whole": (vertices, cells,
    min AMIPS, max AMIPS), "bodies": [(label, ...the same)]} -- of its tets, else its triangles;
    a body per label of their tags (_viewer._label_rows: "ambient" one, untagged cells one), a
    cell in each it carries. The whole's vertices are the mesh's; a body's, its cells'."""
    cells = mesh.get("cells", {})
    kind = next((k for k in ("tetrahedron", "triangle") if len(cells.get(k, {}).get(
        "connectivity", []))), None)
    if kind is None:
        return {"cell": None, "whole": (len(mesh["V"]), 0, np.nan, np.nan), "bodies": []}
    block = cells[kind]
    C = np.asarray(block["connectivity"], np.int64)
    amips = _amips(mesh["V"], C)

    def part(rows):
        a = amips[rows]
        return (len(np.unique(C[rows])), len(a), a.min() if len(a) else np.nan,
                a.max() if len(a) else np.nan)
    return {"cell": "T" if kind == "tetrahedron" else "F",
            "whole": (len(mesh["V"]),) + part(np.ones(len(C), bool))[1:],
            "bodies": [(label,) + part(rows) for label, rows in _viewer._label_rows(block).items()]}


def _duration(seconds):
    """A run's time as the stats table shows it: 0.823 s, 12.3 s, 4 min 05 s, 1 h 02 min."""
    if seconds < 60:
        return f"{seconds:.3g} s"
    minutes, s = divmod(round(seconds), 60)
    if minutes < 60:
        return f"{minutes} min {s:02d} s"
    return f"{minutes // 60} h {minutes % 60:02d} min"


# The remesh passes an offset run reports (each true when it ran), in the order they run.
REMESH_PASSES = ("remesh_pass_before_growth", "remesh_pass_after_growth")


def _run_notes(report):
    """What an offset run did, as the stats table's "run" column shows it, from its report;
    "" for a report without "loop_turns" (another component, or an offset without its loop).
    Its loop's turns and whether it converged; the remesh passes that ran, of those it
    reports."""
    if "loop_turns" not in report:
        return ""
    out = [f"{report['loop_turns']} turns"
           + {True: ", converged", False: ", not converged"}.get(report.get("converged"), "")]
    reported = [k for k in REMESH_PASSES if k in report]
    if reported:
        ran = [k[len("remesh_pass_"):].replace("_", " ") for k in reported if report[k]]
        out.append("remesh passes: " + (", ".join(ran) or "none"))
    return " | ".join(out)


def _stamp(path):
    """The file at `path` as found now: its real path and the sha256 of its bytes; None without
    one."""
    try:
        with open(path, "rb") as f:
            return os.path.realpath(path), hashlib.sha256(f.read()).hexdigest()
    except OSError:
        return None


def _parses(text):
    try:
        json.loads(text)
        return True
    except ValueError:
        return False


def _mesh_labels(mesh):
    """The labels of a mesh's tagged blocks -- cells, faces, curves, points -- each once."""
    out = []
    for block in mesh.get("cells", {}).values():
        tags = block.get("attributes", {}).get("tags", {})
        out += [label for label in tags.get("labels", []) if label not in out]
    return out


@functools.lru_cache(maxsize=256)
def _expression_problem(expr, labels):
    """Why the tag expression `expr` selects nothing of `labels`: a syntax error, or a name they
    do not have; None when it parses on them. Cached: the parser logs each problem it meets, and
    the panel asks every frame -- for a text no longer typed in (Gui._label)."""
    try:
        unknown = wm.Expression(expr, list(labels)).has_unknown_names()
    except RuntimeError as e:
        return f"not a tag expression: {e}"
    return "unknown label" if unknown else None


class Gui:
    """The pipeline being built, its runs and its windows. The methods that change the pipeline
    are the panel's buttons, callable without a window."""

    def __init__(self, pipeline, path=None):
        """`path`: the file `pipeline` was read from, or a new one to save it to."""
        self.pipeline, self.path = pipeline, path or "pipeline.json"
        pipeline.process = True  # a stage's crash fails only that stage; "stop" ends it
        # The pipeline file as this window last read or wrote it.
        self.disk = _stamp(path) if path else None
        self.error = ""  # the traceback of the last exception drawing the window
        self.asking = None  # why "save" asks before it overwrites the pipeline file
        self.status = {}  # stage -> its last result's source, "edited" or "failed"
        self.logs = {}  # stage -> its log's path
        self.viewed = {}  # stage -> the key of the result the viewer shows
        # simulation stage -> the mesh at rest of its run whose frames so far the viewer shows
        self.live = {}
        self.last_step = {}  # simulation stage -> the last step its run solves (_last_step)
        self.queue = queue.Queue()
        self.thread = None
        self.message = ""
        self.log_stage = None
        # stage -> the text its checkpoint field holds while typed in; its frames field's
        self.checkpoints, self.frame_folders = {}, {}
        # input -> its gizmo's state (place()): "layers" moved with it, "T" their transform as
        # last set, "S" the view's world from the input's frame, "C" the layers' own placement
        # about their centre, "dim", "moved" since written, "target" the one input_transform
        # entry (stage, j) it writes, None for every simwild reader's, "M" the placement it
        # started from
        self.placing = {}
        self.kinds = {}  # an input file's _stamp() -> what simwild reads it as (_input_kind)
        self.unfold_log = False  # "log" clicked: the log window opens on the next frame
        self.log = {"read": None, "lines": []}  # the shown log as last read: (path, size, start)
        self.cleared = {}  # log path -> the size it had at "clear": shown from there on
        self.autoscroll = True
        self.scrolled = None  # the read the log window last scrolled to the end of
        self.log_tab = "text"  # what the log window shows: "text", "progress", "plot" or "stats"
        # _operations() of the shown log as last read: (path, size), and its "energy" (_energy())
        self.counts = {"read": None}
        self.refit = False  # the plot fits its axes to the data again: the log grew
        self.by_pass = False  # the energy plots one step after another, not on the operations
        self.stats = {}  # stage -> (its result's key, _stats() of its mesh)
        self.new = {"kind": 0, "name": ""}  # the stage being added
        self.new_input = {"name": "", "file": ""}
        self.text = {}  # the JSON text of a field being edited
        self.specs = {}
        self.filters = {}  # stage -> the filter of its other options
        self.renaming = {}  # input -> the name being typed over it
        # The inputs "+ box", "+ circle", "+ cube" added this session: overlays by default, in a
        # simwild stage chained onto the inputs (_chained) or reading them when added
        self.primitives = set()
        self.column = RIGHT  # the right column's width, as the specification window is dragged
        self.viewer = self.ps = self.psim = None  # set by run_window()

    def spec(self, component):
        """The component's option rules by pointer, its required and its optional options; the
        application name aside, which the memory route does not need."""
        if component not in self.specs:
            extra = OPTIONS.get(component, [])  # the options the pipeline reads for C++, for now
            rules = {r["pointer"]: r for r in spec(component) + extra}
            root = rules.get("/", {})
            self.specs[component] = (rules,
                                     [k for k in root.get("required", []) if k != "application"],
                                     [k for k in root.get("optional", []) if k != "application"]
                                     + [r["pointer"][1:] for r in extra if "*" not in r["pointer"]])
        return self.specs[component]

    def stage(self, name):
        return next(s for s in self.pipeline.stages if s["name"] == name)

    def number(self, name):
        """The stage `name`'s number in the pipeline panel (the first stage's 1), which its row in
        the view shows too; None for an input, which has none. Until 2026-12-01 the view numbered
        its rows by their place in its own list, the inputs' rows included."""
        return next((i + 1 for i, s in enumerate(self.pipeline.stages) if s["name"] == name),
                    None)

    def names(self):
        """The inputs' and the stages' names: one set, each a name a reference can give."""
        return list(self.pipeline.inputs) + [s["name"] for s in self.pipeline.stages]

    def above(self, name):
        """What `name` can read: the inputs, then the stages above it."""
        names = self.names()
        return names[:names.index(name)]

    def readers(self, name):
        """The stages that read `name`, directly or through others."""
        out = {name}
        for s in self.pipeline.stages:
            if any(r["from"] in out for r in _refs(s.get("options", {}))):
                out.add(s["name"])
        return out - {name}

    def _edited(self, name):
        for n in {name} | self.readers(name):
            if n in self.status:
                self.status[n] = "edited"

    def rename(self, old, new):
        """Rename an input or a stage, and every reference to it. The stages that read it rerun:
        an output goes in under its name, which is in their keys."""
        if new == old:
            return
        check_name(new, self.names())
        inputs = self.pipeline.inputs
        if old in inputs:
            self.pipeline.inputs = {new if k == old else k: v for k, v in inputs.items()}
            if old in self.primitives:
                self.primitives = {new if k == old else k for k in self.primitives}
        else:
            self.stage(old)["name"] = new
        for s in self.pipeline.stages:
            s["options"] = _replace(s["options"],
                                    lambda r: {**r, "from": new} if r["from"] == old else r)
        for d in (self.pipeline.results, self.status, self.logs):
            if old in d:
                d[new] = d.pop(old)
        for n in self.readers(new):
            if n in self.status:
                self.status[n] = "edited"
        self.viewed.pop(old, None)
        result = self.pipeline.results.get(new)
        if self.viewer is not None and result is not None:
            shown = any(s["name"] == old and s["shown"] for s in self.viewer.stages)
            self.viewer.set_stage(new, result["outputs"], result["report"], self._input(new),
                                  shown=shown, replace=old, folder=self._folder(new))
            self.viewed[new] = result["key"]

    def add_input(self, name, file):
        check_name(name, self.names())
        self.pipeline.inputs[name] = file

    def add_stage(self, name, component, after=None):
        """Add a stage calling `component`: its required options at their defaults, then its
        references to what it most likely reads (_chained). Appended; or right after the stage
        `after`, between it and the stage that followed it, which reads the new one instead
        (_reorder)."""
        check_name(name, self.names())
        stages = self.pipeline.stages
        at = len(stages) if after is None else \
            next(i for i, s in enumerate(stages) if s["name"] == after) + 1
        rules, required, _ = self.spec(component)
        options = {k: _new(rules, f"/{k}") for k in required}
        options.update(self._chained(component, stages[:at]))
        stage = {"name": name, "component": component, "options": options}
        self._reorder(lambda new: new.insert(at, stage))

    def move_stage(self, name, up):
        """Move the stage `name` one place up or down, past its neighbour; in a chain the two
        swap places in it (_reorder). The first stage reads the inputs: it stays first, and
        nothing goes above it."""
        stages = self.pipeline.stages
        i = next(k for k, s in enumerate(stages) if s["name"] == name)
        j = i - 1 if up else i + 1
        if min(i, j) == 0:
            raise ValueError(f"{stages[0]['name']} reads the inputs: it stays first")
        if j == len(stages):
            raise ValueError(f"{name} is the last stage")
        self._reorder(lambda new: new.insert(j, new.pop(i)))

    def _reorder(self, change):
        """Apply `change` to a copy of the stage list, then rechain: a stage that read the stage
        before it -- its `input` and `envelope`, each, what _chained() gave where it was --
        reads the stage before it where it is now (what _chained() gives there). Other
        references stay. Refused (ValueError), the stages left as they were, when a reference
        would then read a stage below its reader, or one removed. A rechained stage and its
        readers are edited."""
        stages = self.pipeline.stages
        was = {s["name"]: self._chained(s["component"], stages[:i]) for i, s in enumerate(stages)}
        new = list(stages)
        change(new)
        rechained = []
        for i, s in enumerate(new):
            if s["name"] not in was:  # the stage added, chained where it is
                continue
            now = self._chained(s["component"], new[:i])
            keys = [k for k in ("input", "envelope")
                    if s["options"].get(k) == was[s["name"]].get(k) != now.get(k)]
            if keys:
                options = {k: v for k, v in s["options"].items() if k not in keys}
                options.update({k: now[k] for k in keys if k in now})
                new[i] = {**s, "options": options}
                rechained.append(s["name"])
        above, kept = set(self.pipeline.inputs), {s["name"] for s in new}
        for s in new:
            below = [r["from"] for r in _refs(s["options"]) if r["from"] not in above]
            if below:
                raise ValueError(f"{s['name']} reads {below[0]}" + (
                    ", which would be below it" if below[0] in kept else ""))
            above.add(s["name"])
        stages[:] = new
        for name in rechained:
            self._edited(name)

    def _chained(self, component, above=None):
        """A new stage reads the stage before it -- the last one that returns a mesh, or has not
        run yet: a tracking run returns none -- its `input` that stage's mesh, its `envelope`
        that stage's envelope (unless it ran and returned none). With no stage before it, its
        `input` is the inputs -- all of them for a list, named by `input_names` when it has one;
        the last one otherwise. Only a required `input` is chained: an optional one means
        something else (tracking's: the surface a history starts from). A required `history`
        (tracking's) is the history of the last stage that records one, its history_output set;
        with none, add_stage() leaves it at its default. `above`: the stages before it, all of
        them by default."""
        rules, required, _ = self.spec(component)
        results = self.pipeline.results
        above = self.pipeline.stages if above is None else above
        before = next((s["name"] for s in reversed(above) if s["name"] not in
                       results or "mesh" in results[s["name"]]["outputs"]), None)
        inputs = list(self.pipeline.inputs)
        out = {}
        if "input" in required and (before or inputs):
            listed = rules["/input"].get("type") == "list"
            if before:
                out["input"] = [{"from": before, "output": "mesh"}] if listed else \
                    {"from": before, "output": "mesh"}
            elif listed:
                out["input"] = [{"from": n, "output": "mesh"} for n in inputs]
                if "/input_names" in rules:
                    out["input_names"] = list(inputs)
                overlays = [n for n in inputs if n in self.primitives]
                if "/overlay_tags" in rules and "/input_names" in rules and overlays:
                    out["overlay_tags"] = overlays
            else:
                out["input"] = {"from": inputs[-1], "output": "mesh"}
        result = results.get(before)
        if "/envelope" in rules and before and (result is None or "envelope" in result["outputs"]):
            out["envelope"] = {"from": before, "output": "envelope"}
        recorder = next((s["name"] for s in reversed(above)
                         if s.get("options", {}).get("history_output")), None)
        if "history" in required and recorder:
            out["history"] = {"from": recorder, "report": "history"}
        return out

    def remove(self, name):
        """Remove an input or the first stage when nothing reads it; any other stage when
        nothing reads it but the stage after it, through its input or its envelope -- which then
        reads what the removed one read (_reorder)."""
        readers = self.readers(name)
        stages = self.pipeline.stages
        if name in self.pipeline.inputs or name == stages[0]["name"]:
            if readers:
                raise ValueError(f"{name} is read by {', '.join(sorted(readers))}")
            if name in self.pipeline.inputs:
                del self.pipeline.inputs[name]
            else:
                stages.pop(0)
        else:
            stage = self.stage(name)
            self._reorder(lambda new: new.remove(stage))
        for d in (self.pipeline.results, self.status, self.logs, self.viewed, self.stats):
            d.pop(name, None)
        if self.viewer is not None:
            self.viewer.remove_stage(name)

    def set_file(self, name, file):
        self.pipeline.inputs[name] = file
        self._edited(name)

    def set_option(self, name, key, value):
        self.stage(name)["options"][key] = value
        self._edited(name)

    def unset_option(self, name, key):
        del self.stage(name)["options"][key]
        self._edited(name)

    def _stem(self, path):
        stem = os.path.join(self.pipeline.root, path)
        return stem[:-len(".msh")] if stem.endswith(".msh") else stem

    def taken(self, path, name=None):
        """Whether save_checkpoint(name, `path`) would overwrite a checkpoint or a mesh: one there
        that does not hold the stage `name`'s result as shown (as a run writes its `save`)."""
        result = self.pipeline.results.get(name)
        if result is not None and _holds(self._stem(path), result["key"]):
            return False
        return any(os.path.exists(self._stem(path) + s) for s in (".msh", ".json"))

    def set_save(self, name, path):
        """Set the stage's `save` (wildmeshing.pipeline), the checkpoint each run writes its result
        to: `path`, a .msh relative to the pipeline's folder, as its stem; "" for none. Not an
        edit: no key holds it, so nothing reruns."""
        path = path.strip()
        stage = self.stage(name)
        if path:
            stage["save"] = path[:-len(".msh")] if path.endswith(".msh") else path
        else:
            stage.pop("save", None)

    def save_checkpoint(self, name, path, overwrite=False):
        """Write the stage's result, the one shown, as the checkpoint at `path` -- a .msh
        relative to the pipeline's folder, and the files wildmeshing.checkpoint writes beside
        it -- with the record of its cache entry; then make `path` the stage's `save` (set_save),
        which the pipeline file keeps once saved and each run writes. ValueError without a result,
        or where taken() unless `overwrite`."""
        result = self.pipeline.results.get(name)
        if result is None:
            raise ValueError(f"{name} has no result yet: run it first")
        if not overwrite and self.taken(path, name):
            raise ValueError(f"{path} is already there: not saved")
        rec = checkpoint.record(os.path.join(self.pipeline.cache, result["key"]))
        log = None
        if result["log"] and os.path.exists(result["log"]):
            with open(result["log"]) as f:
                log = f.read()
        checkpoint.save(result["outputs"], self._stem(path), result["report"], log,
                        key=result["key"], component=rec["component"], options=rec["options"])
        self.set_save(name, path)

    def set_frames(self, name, folder):
        """Set the simulation stage's save_frames: `folder`, relative to the pipeline's folder,
        where each run writes its result's frames as a ParaView series (pipeline.write_frames);
        "" for none. Not an edit: no key holds it. ValueError for a stage that does not
        simulate."""
        stage = self.stage(name)
        if stage["component"] not in SIMULATIONS:
            raise ValueError(f"{name}: only a simulation ({', '.join(SIMULATIONS)}) has frames")
        folder = folder.strip()
        if folder:
            stage["save_frames"] = folder
        else:
            stage.pop("save_frames", None)

    def frames_taken(self, name, folder):
        """Whether save_frames(name, `folder`) would overwrite frames this stage did not write
        there: its .pvd without the record write_frames() leaves beside it."""
        path = os.path.join(self.pipeline.root, folder)
        return os.path.exists(os.path.join(path, f"{name}.pvd")) \
            and not os.path.exists(os.path.join(path, f"{name}_frames.json"))

    def save_frames(self, name, folder, overwrite=False):
        """Write the frames of the simulation stage's result, the one shown, into `folder`
        (relative to the pipeline's folder) as a ParaView series, unless they are there
        (pipeline.write_frames, frames_hold); then make `folder` its save_frames (set_frames).
        ValueError without a result, or where frames_taken() unless `overwrite`."""
        if self.stage(name)["component"] not in SIMULATIONS:
            raise ValueError(f"{name}: only a simulation ({', '.join(SIMULATIONS)}) has frames")
        result = self.pipeline.results.get(name)
        if result is None:
            raise ValueError(f"{name} has no result yet: run it first")
        if not overwrite and self.frames_taken(name, folder):
            raise ValueError(f"{folder} has frames of {name} this stage did not write: not saved")
        path = os.path.join(self.pipeline.root, folder)
        if not frames_hold(path, name, result["key"]):
            write_frames(result["outputs"]["mesh"], result["report"], path, name, result["key"])
        self.set_frames(name, folder)

    def _per_input(self, name):
        """The per-input options the stage sets as lists (not references), in its order."""
        stage = self.stage(name)
        rules, _, _ = self.spec(stage["component"])
        return [k for k, v in stage["options"].items()
                if rules.get(f"/{k}", {}).get("per_input") and isinstance(v, list)]

    def _ref_kind(self, ref):
        """What simwild reads the mesh a reference names as (_input_kind); None when not known
        yet (a stage not run, a file missing or unreadable). An input's file is read once per
        its contents."""
        if not _is_ref(ref) or "output" not in ref:
            return None
        name = ref["from"]
        if name in self.pipeline.inputs and ref["output"] == "mesh":
            stamp = _stamp(os.path.join(self.pipeline.root, self.pipeline.inputs[name]))
            if stamp is not None and stamp not in self.kinds:
                try:
                    self.kinds[stamp] = _input_kind(read_input(stamp[0]))
                except (OSError, RuntimeError, ValueError):
                    self.kinds[stamp] = None
            return self.kinds.get(stamp)
        result = self.pipeline.results.get(name)
        mesh = result["outputs"].get(ref["output"]) if result else None
        return _input_kind(mesh) if mesh is not None else None

    def _transform_entries(self, refs):
        """A new input_transform entry for each input of `refs` (a simwild stage's `input`
        list), as simwild takes one: the identity, 4x4 for a surface, 3x3 for a curve of a 2D
        run (one with no surface among its inputs); [] (none) for what simwild does not
        transform -- points, the feature curves of a 3D run -- and for an input not known yet."""
        kinds = [self._ref_kind(ref) for ref in refs]
        return [_identity(3) if kind == "surface" else
                _identity(2) if kind == "curve" and "surface" not in kinds else []
                for kind in kinds]

    def add_option(self, name, key):
        """Set an option the stage leaves unset, at its new value (_new); input_transform, whose
        default is none, at an entry per input (_transform_entries): every matrix's fields shown
        at once."""
        stage = self.stage(name)
        rules, _, _ = self.spec(stage["component"])
        refs = stage["options"].get("input")
        if key == "input_transform" and isinstance(refs, list):
            self.set_option(name, key, self._transform_entries(refs))
        else:
            self.set_option(name, key, _new(rules, f"/{key}"))

    def add_entry(self, name, key, j):
        """Give the per-input list `key` of the stage `name` its entry for input j, and one for
        each input before it that it lacks: each new (_new; input_transform's from
        _transform_entries); an input_transform entry [] (none) is replaced. ValueError where
        simwild takes no transform for input j."""
        stage = self.stage(name)
        rules, _, _ = self.spec(stage["component"])
        options = stage["options"]
        given = list(options[key])
        if key == "input_transform":
            refs = options["input"] if isinstance(options["input"], list) else []
            new = self._transform_entries(refs) + [[]] * (j + 1 - len(refs))
            if new[j] == []:
                kind = self._ref_kind(refs[j]) if j < len(refs) else None
                raise ValueError(f"input {j} of {name}: simwild transforms no " + (
                    "points" if kind == "points" else
                    "feature curve: a curve beside a surface, in a 3D run" if kind == "curve"
                    else "input not known yet: run what it reads first"))
        else:
            new = [_new(rules, f"/{key}/*") for _ in range(j + 1)]
        given = given[:j] + [new[j]] + given[j + 1:] if j < len(given) \
            else given + new[len(given):j + 1]
        self.set_option(name, key, given)

    def append_stage_input(self, name):
        """Append an input to a stage's `input` list, a reference to the mesh of what it can read
        last, and its entry to each per-input list as long as `input` was: the item default, or
        input_transform's (_transform_entries)."""
        stage = self.stage(name)
        rules, _, _ = self.spec(stage["component"])
        options = stage["options"]
        n = len(options["input"])
        ref = {"from": self.above(name)[-1], "output": "mesh"}
        for key in self._per_input(name):
            if len(options[key]) == n:
                entry = self._transform_entries(options["input"] + [ref])[n] \
                    if key == "input_transform" else _new(rules, f"/{key}/*")
                self.set_option(name, key, options[key] + [entry])
        self.set_option(name, "input", options["input"] + [ref])

    def remove_stage_input(self, name, j):
        """Remove a stage's input `j` and its entry in each per-input list that has one."""
        options = self.stage(name)["options"]
        for key in ["input"] + self._per_input(name):
            if j < len(options[key]):
                self.set_option(name, key, options[key][:j] + options[key][j + 1:])

    def conflict(self, path):
        """Why writing `path` would overwrite a file this window has not seen as it is now:
        another file, or the one it last read or wrote, saved since by another window or an
        editor. None when there is no such file."""
        found = _stamp(path)
        if found is None or found == self.disk:
            return None
        return "changed on disk since this window read or saved it" \
            if self.disk is not None and found[0] == self.disk[0] else \
            "is a file this window has not read"

    def save(self, path, overwrite=False):
        """Write the pipeline file `path`. Over a file in conflict(), only with `overwrite`:
        ValueError without, the file left as it is (the window asks first)."""
        why = None if overwrite else self.conflict(path)
        if why:
            raise ValueError(f"{path} {why}: not saved")
        cache = os.path.relpath(self.pipeline.cache, self.pipeline.root)
        with open(path, "w") as f:
            json.dump({"cache": cache, "inputs": self.pipeline.inputs,
                       "stages": self.pipeline.stages}, f, indent=2)
            f.write("\n")
        self.path, self.disk = path, _stamp(path)

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, until=None):
        """Run the pipeline through the stage `until` (all without) in a background thread; what
        it finishes, and a simulation's frames as they are solved, reach the window through
        poll()."""
        def work():
            try:
                self.pipeline.run(until, on_stage=lambda n, r: self.queue.put(("done", n, r)),
                                  on_frame=lambda n, *f: self.queue.put(("frame", n, f)))
            except StageFailed as e:
                self.queue.put(("failed", e.stage, e.log))
            except StageStopped as e:
                self.queue.put(("stopped", e.stage, e.log))
            except Exception as e:  # a bad pipeline (a missing file, a reference to nothing)
                self.queue.put(("error", None, f"{type(e).__name__}: {e}"))
        self.message = ""
        self.thread = threading.Thread(target=work, daemon=True)
        self.thread.start()

    def pick_file(self, target):
        """The system's file dialog, the window drawing on meanwhile; the path chosen reaches
        `target` -- "new", the input being added, or an input's name -- through poll()."""
        def work():
            chosen = subprocess.run([sys.executable, "-c", PICK_FILE, self.pipeline.root],
                                    capture_output=True, text=True).stdout.strip()
            if chosen:
                self.queue.put(("picked", target, chosen))
        thread = threading.Thread(target=work, daemon=True)
        thread.start()
        return thread

    def _relative(self, path):
        """`path` relative to the pipeline's folder when inside it, else absolute."""
        rel = os.path.relpath(path, self.pipeline.root)
        return path if rel.startswith("..") else rel

    def _default_name(self, component):
        """A new stage's name until one is typed: <n>_<component>, n its number."""
        n = 1 + len(self.pipeline.stages)
        while f"{n}_{component}" in self.names():
            n += 1
        return f"{n}_{component}"

    def _input(self, name):
        """The mesh the stage's `input` option refers to, for a history's correspondence."""
        if name in self.pipeline.inputs:
            return None
        ref = self.stage(name)["options"].get("input")
        if _is_ref(ref) and "output" in ref and ref["from"] in self.pipeline.results:
            return self.pipeline.results[ref["from"]]["outputs"].get(ref["output"])
        return None

    def labels(self, name):
        """The labels a stage's label options can name, and whether they are all of them (a name
        outside them is then marked). They are the labels of the meshes its `input` refers to,
        known once those have been made, and the names it gives its inputs (`input_names`: a
        per-input list of new labels). A stage that names its inputs never knows all of them: C++
        labels an unnamed input tag_<i>, and adds ambient; copying that rule here could drift."""
        stage = self.stage(name)
        rules, _, _ = self.spec(stage["component"])
        refs = stage["options"].get("input")
        out, known = [], True
        for ref in refs if isinstance(refs, list) else [refs]:
            result = self.pipeline.results.get(ref["from"]) \
                if _is_ref(ref) and "output" in ref else None
            mesh = result["outputs"].get(ref["output"]) if result else None
            if mesh is None:
                known = False
            else:
                out += [label for label in _mesh_labels(mesh) if label not in out]
        for pointer, rule in rules.items():
            if rule.get("per_input") and rules.get(pointer + "/*", {}).get("labels") == "new":
                known = False
                names = stage["options"].get(pointer[1:], [])
                out += [n for n in names if isinstance(n, str) and n and n not in out] \
                    if isinstance(names, list) else []
        return out, known

    def label_problem(self, name, rule, value):
        """Why a label option's value names a label the stage cannot name (see labels): "unknown
        label", or a tag expression's syntax error; None when it does not, or when the labels are
        not all known."""
        labels, known = self.labels(name)
        if not known or not isinstance(value, str) or not value.strip():
            return None
        if rule.get("labels") == "existing":
            return None if value in labels else "unknown label"
        if rule.get("labels") == "expression":
            return _expression_problem(value, tuple(labels))
        return None

    def _folder(self, name):
        """The inputs share one folder in the view."""
        return "inputs" if name in self.pipeline.inputs else None

    def poll(self):
        """Take in what the run finished, on the main thread, where polyscope's calls go."""
        while True:
            try:
                kind, name, value = self.queue.get_nowait()
            except queue.Empty:
                return
            if kind in ("done", "failed", "stopped"):
                self.live.pop(name, None)
            if kind == "frame":
                self._live_frame(name, *value)
            elif kind == "done":
                self.status[name], self.logs[name] = value["source"], value["log"]
                if value.get("frames", (None, False))[1]:
                    self.message = f"{name}: frames written to {value['frames'][0]}"
                if self.viewer is not None and self.viewed.get(name) != value["key"]:
                    # A stage run anew is shown alone, if it has a mesh to show (a tracking run
                    # has none); one unchanged keeps its view.
                    for other in self.viewer.stages if value["outputs"] else []:
                        other["shown"] = False
                    self.viewer.set_stage(name, value["outputs"], value["report"],
                                          self._input(name), folder=self._folder(name))
                    self.viewed[name] = value["key"]
            elif kind == "picked":
                if name == "new":
                    self.new_input["file"] = self._relative(value)
                elif name in self.pipeline.inputs:
                    self.set_file(name, self._relative(value))
            elif kind == "failed":
                self.status[name], self.logs[name] = "failed", value
                self.log_stage, self.message = name, f"{name} failed: its log is in the log window"
            elif kind == "stopped":
                self.status[name] = "stopped"
                if value:
                    self.logs[name] = value
                self.message = f"stopped at {name}"
            else:
                self.message = value

    def _live_frame(self, name, mesh, step, time, displacement):
        """A frame of the simulation or separation stage `name` while it runs (a separation's:
        each solve's result). The first of its run shows the
        stage alone, at rest, in place of what the viewer showed for it; each frame then goes on
        its slider (viewer.add_frame). The result replaces this view when the stage is done;
        stopped or failed, the frames so far stay."""
        if self.viewer is None:
            return
        if self.live.get(name) is not mesh:
            for other in self.viewer.stages:
                other["shown"] = False
            self.viewer.set_stage(name, {"mesh": mesh}, {}, self._input(name),
                                  folder=self._folder(name))
            self.live[name] = mesh
            self.last_step[name] = self._last_step(name)
            self.viewed.pop(name, None)  # so that the result replaces this view
        self.viewer.add_frame(name, step, time, displacement)

    def _last_step(self, name):
        """The last step the simulation stage `name` solves (polyfem_sim.time_steps of its
        options); None when not known, as for a separation's solves."""
        try:
            if self.stage(name)["component"] not in SIMULATIONS:
                return None
            from .polyfem_ops.polyfem_sim import time_steps
            return time_steps(self.pipeline._resolved(self.stage(name)))
        except (ImportError, ValueError, StopIteration):
            return None

    def _frame_counter(self, left, right):
        """While a simulation runs: the frame of it the view draws and its last step,
        "frame 57/400", at the top of the view between the two columns. Not for a separation's
        frames: its solve counter is there (_solve_counter)."""
        psim = self.psim
        # Text alone: no title bar, sized to it, and clicks go through to the view.
        flags = (psim.ImGuiWindowFlags_NoDecoration | psim.ImGuiWindowFlags_AlwaysAutoResize
                 | psim.ImGuiWindowFlags_NoInputs | psim.ImGuiWindowFlags_NoMove
                 | psim.ImGuiWindowFlags_NoSavedSettings | psim.ImGuiWindowFlags_NoNav
                 | psim.ImGuiWindowFlags_NoFocusOnAppearing)
        for name in self.live:
            if next((s["component"] for s in self.pipeline.stages if s["name"] == name),
                    None) not in SIMULATIONS:
                continue
            stage = next((s for s in self.viewer.stages if s["name"] == name), None)
            frames = stage["frames"] if stage else None
            if not frames:
                continue
            last = self.last_step.get(name)
            psim.SetNextWindowPos(((left + right) / 2, MARGIN), psim.ImGuiCond_Always, (0.5, 0.0))
            psim.Begin(f"##frame{name}", True, flags)
            psim.TextUnformatted(f"frame {frames['steps'][frames['frame']]}"
                                 + (f"/{last}" if last is not None else ""))
            psim.End()

    def _log_path(self):
        running = self.pipeline.running
        return running[1] if running else self.logs.get(self.log_stage)

    def _counts(self):
        """_operations(), _energy() and _polyfem() of the shown log, all of it, read again when
        it grows."""
        path = self._log_path()
        if not path or not os.path.exists(path):
            return None
        read = (path, os.path.getsize(path))
        if read != self.counts["read"]:
            with open(path, encoding="utf-8", errors="replace") as f:
                lines = f.read().splitlines()
            self.counts = {"read": read, **_operations(lines), "energy": _energy(lines),
                           "polyfem": _polyfem(lines)}
            self.refit = True
        return self.counts

    def _shown_component(self):
        """The component of the stage whose log the window shows: the running one's, else the
        chosen one's; None for none."""
        running = self.pipeline.running
        name = running[0] if running else self.log_stage
        stage = next((s for s in self.pipeline.stages if s["name"] == name), None)
        return stage["component"] if stage else None

    def _shown_progress(self):
        """(component, _polyfem() of the shown log) when it is a smoothing's or a separation's
        and has a solve; else (component, None)."""
        component = self._shown_component()
        counts = self._counts() if component in POLYFEM_OPS else None
        progress = counts["polyfem"] if counts else None
        return component, progress if progress and progress["solves"] else None

    def _solve_counter(self, left, right):
        """While a smoothing or a separation runs: where it is (_counter_text()), "solve 2,
        Newton 37/1000, gap 1.968e-03 / 2.000e-03", at the top of the view between the two
        columns, as a simulation counts its frames."""
        if not self.pipeline.running:
            return
        component, progress = self._shown_progress()
        text = _counter_text(component, progress) if progress else None
        if not text:
            return
        psim = self.psim
        flags = (psim.ImGuiWindowFlags_NoDecoration | psim.ImGuiWindowFlags_AlwaysAutoResize
                 | psim.ImGuiWindowFlags_NoInputs | psim.ImGuiWindowFlags_NoMove
                 | psim.ImGuiWindowFlags_NoSavedSettings | psim.ImGuiWindowFlags_NoNav
                 | psim.ImGuiWindowFlags_NoFocusOnAppearing)
        psim.SetNextWindowPos(((left + right) / 2, MARGIN), psim.ImGuiCond_Always, (0.5, 0.0))
        psim.Begin("##solves", True, flags)
        psim.TextUnformatted(text)
        psim.End()

    def _progress(self):
        """The shown log's solves, a smoothing's or a separation's (_polyfem()), a row each:
        Newton iterations, the last gradient norm, why it stopped, and for a separation its kappa
        or dhat and the gap after it; above them the operation, its settings and its end."""
        psim = self.psim
        component, progress = self._shown_progress()
        if not progress:
            psim.TextUnformatted("no smoothing or separation solve in this log")
            return
        running = bool(self.pipeline.running)
        psim.TextUnformatted(_progress_title(component, progress, running))
        columns = _solve_columns(component, progress)
        if not psim.BeginTable("progress", len(columns), psim.ImGuiTableFlags_RowBg
                               | psim.ImGuiTableFlags_BordersInnerV
                               | psim.ImGuiTableFlags_ScrollY
                               | psim.ImGuiTableFlags_SizingFixedFit):
            return
        psim.TableSetupScrollFreeze(0, 1)
        for title in columns:
            psim.TableSetupColumn(title)
        psim.TableHeadersRow()
        last = len(progress["solves"])
        for i, solve in enumerate(progress["solves"], start=1):
            psim.TableNextRow()
            for text in _solve_row(i, solve, columns, running and i == last):
                psim.TableNextColumn()
                psim.TextUnformatted(text)
        psim.EndTable()

    def _plot(self):
        """The shown log as plots, one under another: a simwild log's operations -- cells, cells
        above target, max relative quality -- a marker per kind of operation, a line where each
        iteration starts and where each stuck-refine came; an offset log's energy -- E, its
        AMIPS term, its band term ("upper bound" under exact_swept, _energy()) -- a point where
        each is measured, on the operation axis with a line where each iteration starts, or with
        by_pass one after another (_passes()) with a line where each turn starts; a smoothing's
        or a separation's gradient norm and energy per Newton iteration (_newton_series), a line
        where each solve starts, and a separation's gap after each solve. One x axis for
        all while they share it. A log axis for a series all above 0 that spans a factor of 20
        (tools/plot_stage_log.py's rule). Fit to the data again when the log grows."""
        psim, implot = self.psim, self.implot
        counts = self._counts()
        ops = counts["ops"] if counts else []
        energy = counts["energy"] if counts else {"steps": []}
        _, progress = self._shown_progress()
        newton = progress and any(s["newton"] for s in progress["solves"])
        if not ops and not energy["steps"] and not newton:
            psim.TextUnformatted("no simwild operations, offset energy steps or smoothing and "
                                 "separation solves in this log to plot")
            return
        fit = implot.ImPlotAxisFlags_AutoFit if self.refit else 0
        self.refit = False
        plots = []  # (title, x, y, the kind of operation of each point or None, lines)
        if ops:
            x = np.arange(len(ops), dtype=float)
            kinds = np.array([op[0] for op in ops])
            lines = {name: np.array(at, dtype=float) - 0.5
                     for name, at in (("iteration", counts["iterations"]),
                                      ("stuck-refine", counts["refines"])) if at}
            for j, title in enumerate(("cells", "cells above target", "max relative quality")):
                plots.append((title, x, np.array([op[j + 1] for op in ops], dtype=float), kinds,
                              lines))
        if energy["steps"]:
            steps = _passes(energy["steps"]) if self.by_pass else energy["steps"]
            if self.by_pass:
                x = np.arange(len(steps), dtype=float)
                at = [k for k in range(1, len(steps)) if steps[k][1] != steps[k - 1][1]]
                lines = {"turn": np.array(at, dtype=float) - 0.5} if at else {}
            else:
                x = np.array([s[0] for s in steps])
                at = energy["iterations"]
                lines = {"iteration": np.array(at, dtype=float) - 0.5} if at else {}
            bound = " (upper bound: exact_swept)" if energy["swept"] else ""
            for j, title in enumerate(("E" + bound, "AMIPS term", "band term" + bound)):
                plots.append((title, x, np.array([s[j + 3] for s in steps], dtype=float), None,
                              lines))
        targets = {}  # title -> {name: y}, a horizontal line each
        if newton:
            # Each Newton iteration's gradient norm and energy, one solve after another, a line
            # where each starts; and a separation's gap after each solve, against its target sep.
            gradients, energies, starts = _newton_series(progress)
            lines = {"solve": np.array(starts[1:], dtype=float) - 0.5} if len(starts) > 1 else {}
            x = np.arange(len(gradients), dtype=float)
            plots.append(("gradient norm per Newton iteration", x, gradients, None, lines))
            if np.isfinite(energies).any():
                plots.append(("energy per Newton iteration", x, energies, None, lines))
            gaps = [(i, s["gap"]) for i, s in enumerate(progress["solves"], start=1)
                    if s["gap"] is not None]
            if gaps:
                plots.append(("gap after each solve", np.array([i for i, _ in gaps], dtype=float),
                              np.array([g for _, g in gaps], dtype=float), None, {}))
                if progress["sep"] is not None:
                    targets["gap after each solve"] = {"target sep": progress["sep"]}
        # The plots share their x axis unless the energy steps follow passes or Newton
        # iterations and solves are on it.
        shared = not (self.by_pass and ops and energy["steps"]) and not newton
        if not implot.BeginSubplots("##operations", len(plots), 1, (-1, -1),
                                    implot.ImPlotSubplotFlags_LinkAllX if shared else 0):
            return
        for title, x, ys, kinds, lines in plots:
            if not implot.BeginPlot(title):
                continue
            implot.SetupAxes("", "", fit, fit)
            finite = ys[np.isfinite(ys)]
            if len(finite) and finite.min() > 0 and finite.max() / finite.min() >= 20:
                implot.SetupAxisScale(implot.ImAxis_Y1, implot.ImPlotScale_Log10)
            if kinds is None:
                implot.SetNextMarkerStyle(implot.ImPlotMarker_Circle)
            implot.PlotLine(f"##{title}", x, ys)
            if kinds is not None:
                for kind, marker in MARKERS.items():
                    at = kinds == kind
                    if at.any():
                        implot.SetNextMarkerStyle(getattr(implot, f"ImPlotMarker_{marker}"))
                        implot.PlotScatter(kind, x[at], ys[at])
            for name, xs in lines.items():
                implot.PlotInfLines(name, xs)
            for name, y in targets.get(title, {}).items():
                implot.PlotInfLines(name, np.array([y], dtype=float),
                                    implot.ImPlotInfLinesFlags_Horizontal)
            implot.EndPlot()
        implot.EndSubplots()

    def _stage_stats(self, name):
        """_stats() of the mesh of the stage's result, made once per result; None without one."""
        result = self.pipeline.results.get(name)
        mesh = result["outputs"].get("mesh") if result else None
        if mesh is None:
            return None
        if self.stats.get(name, (None,))[0] != result["key"]:
            self.stats[name] = (result["key"], _stats(mesh))
        return self.stats[name][1]

    def _stats_table(self):
        """The stages' results, a row each: vertices, cells, min and max AMIPS of its mesh
        (_stats()), the time its run took -- "running", "not run", or where a result whose
        checkpoint has no time came from -- and what an offset run did (_run_notes()); unfolded,
        a row per body."""
        psim = self.psim
        running = self.pipeline.running
        if not psim.BeginTable("stats", 7, psim.ImGuiTableFlags_RowBg
                               | psim.ImGuiTableFlags_BordersInnerV
                               | psim.ImGuiTableFlags_ScrollY
                               | psim.ImGuiTableFlags_SizingFixedFit):
            return
        psim.TableSetupScrollFreeze(0, 1)
        for title in ("stage", "vertices", "cells", "min AMIPS", "max AMIPS", "time", "run"):
            psim.TableSetupColumn(title)
        psim.TableHeadersRow()

        def cells(row, cell, time, notes=""):
            for text in ((f"{row[0]:,}", f"{row[1]:,} {cell or ''}",
                          *("" if np.isnan(a) else f"{a:.4g}" for a in row[2:]))
                         if row else ("",) * 4) + (time, notes):
                psim.TableNextColumn()
                psim.TextUnformatted(text)
        for i, stage in enumerate(list(self.pipeline.stages)):
            name = stage["name"]
            stats, result = self._stage_stats(name), self.pipeline.results.get(name)
            if running and running[0] == name:
                time = "running"
            elif result is None:
                time = "not run"
            else:
                time = _duration(result["seconds"]) if "seconds" in result \
                    else f"({result['source']})"
            leaf = not (stats and stats["bodies"])
            psim.TableNextRow()
            psim.TableNextColumn()
            unfolded = psim.TreeNodeEx(
                f"{i + 1} {name}##stats", psim.ImGuiTreeNodeFlags_SpanAllColumns
                | (psim.ImGuiTreeNodeFlags_Leaf | psim.ImGuiTreeNodeFlags_NoTreePushOnOpen
                   if leaf else 0))
            cells(stats["whole"] if stats else None, stats and stats["cell"], time,
                  _run_notes(result["report"]) if result else "")
            if unfolded and not leaf:
                for label, *row in stats["bodies"]:
                    psim.TableNextRow()
                    psim.TableNextColumn()
                    psim.TextUnformatted(label)
                    cells(row, stats["cell"], "")
                psim.TreePop()
        psim.EndTable()

    def _log_lines(self):
        """The shown log -- the running stage's, else the chosen one's -- from where "clear" left
        it: its last LOG_LINES lines, each (text, colour), read again when it grows."""
        path = self._log_path()
        if not path or not os.path.exists(path):
            return []
        size = os.path.getsize(path)
        start = self.cleared.get(path, 0)
        if start > size:  # written again since
            start = 0
        if (path, size, start) != self.log["read"]:
            with open(path, "rb") as f:
                f.seek(start)
                text = f.read(size - start).decode(errors="replace")
            self.log = {"read": (path, size, start),
                        "lines": [_colored(line) for line in text.splitlines()[-LOG_LINES:]]}
        return self.log["lines"]

    # The window.

    def _tooltip(self, rule):
        if rule.get("doc") and self.psim.IsItemHovered(
                self.psim.ImGuiHoveredFlags_AllowWhenDisabled):  # also while a run goes on
            self.psim.SetTooltip(textwrap.fill(rule["doc"], 90))

    def _json(self, field, label, value):
        """A value as JSON text: (changed, value), the text kept while it does not parse."""
        psim = self.psim
        text = self.text.get(field)
        if text is None or (_parses(text) and json.loads(text) != value):
            text = json.dumps(value)
        changed, text = psim.InputText(label, text)
        self.text[field] = text
        if not _parses(text):
            psim.TextColored(RED, "not JSON")
            return False, value
        return changed, json.loads(text) if changed else value

    def _ref(self, name, label, ref):
        """A reference's widgets: the stage, output, report or option, and which one."""
        psim = self.psim
        above = self.above(name)
        kinds = ["output", "report", "option"]
        kind = next(k for k in kinds if k in ref)
        psim.PushItemWidth(110)
        c_from, k = psim.Combo(f"##from{_id(label)}", above.index(ref["from"]), above)
        source = above[k]
        if source in self.pipeline.inputs:  # one output, its mesh: nothing to choose
            psim.PopItemWidth()
            psim.SameLine()
            psim.TextUnformatted(label.split("##")[0])
            return c_from, {"from": source, "output": "mesh"}
        psim.SameLine()
        c_kind, j = psim.Combo(f"##kind{_id(label)}", kinds.index(kind), kinds)
        kind = kinds[j]
        psim.SameLine()
        if kind == "option":  # known without a run: the options it sets first, then the rest
            _, required, optional = self.spec(self.stage(source)["component"])
            known = list(self.stage(source)["options"])
            known += [k for k in required + optional if k not in known]
        else:
            result = self.pipeline.results.get(source)
            known = sorted(result["outputs" if kind == "output" else "report"]) if result else []
        first = {"output": "mesh", "report": "", "option": (known or [""])[0]}
        current = ref.get(kind, first[kind])
        if known:
            c_key, i = psim.Combo(label, known.index(current) if current in known else -1, known)
            current = known[i] if c_key else current
        else:  # the stage has not run: its outputs and report keys are not known yet
            c_key, current = psim.InputText(label, current)
        psim.PopItemWidth()
        return c_from or c_kind or c_key, {"from": source, kind: current}

    def _label(self, name, label, value, rule):
        """A label option: its text, beside it a dropdown of the labels the stage can name -- one
        chosen replaces an existing label, and joins an expression with |; in red, why the value
        names one it cannot (label_problem), once the text is no longer typed in. The text and the
        dropdown, an arrow, share one item's width, as an item of a row (_row) has."""
        psim = self.psim
        labels, _ = self.labels(name)
        arrow = psim.GetFrameHeight()
        if labels:
            psim.PushItemWidth(max(psim.CalcItemWidth() - arrow - psim.GetStyle().ItemSpacing[0],
                                   arrow))
        changed, value = psim.InputText(label, value)
        # Checked once the box is left, not while typed in: each keystroke makes a new text, which
        # the parser reads once (_expression_problem's cache), logging every unknown prefix of a
        # name ("Tag name teeth_mandibl does not exist!") and every half-typed operator.
        typing = psim.IsItemActive()
        if labels:
            psim.PopItemWidth()
            psim.SameLine()
            psim.PushItemWidth(arrow)
            chosen, k = psim.Combo(f"##labels{_id(label)}", -1, labels)
            psim.PopItemWidth()
            if chosen:
                join = rule["labels"] == "expression" and value.strip()
                value, changed = f"{value} | {labels[k]}" if join else labels[k], True
        problem = None if typing else self.label_problem(name, rule, value)
        if problem == "unknown label":
            psim.TextColored(RED, f"unknown label: the stage can name {', '.join(labels)}")
        elif problem:
            psim.TextColored(RED, problem)
        return changed, value

    def _inputs_table(self, stage, keys, rules, required):
        """`input` and the per-input options set (`keys`) as one table, a row per entry. "+" in a
        cell lengthens a list shorter than `input` to that row (add_entry), or gives an
        input_transform entry [] (none) its matrix; "x" ends a row (the input and its entries),
        or, on an optional column's title, unsets that option; "+ input" appends one. An
        input_transform matrix has "move" and "reset" above it (_transform_buttons). The edits
        apply after the table is drawn."""
        psim = self.psim
        name, options = stage["name"], stage["options"]
        rows = max(len(options[k]) for k in ["input"] + keys)
        edits = []
        if psim.BeginTable(f"inputs##{name}", len(keys) + 2,
                           psim.ImGuiTableFlags_SizingStretchProp):
            psim.TableNextRow()
            for c, key in enumerate(["input"] + keys):
                psim.TableSetColumnIndex(c)
                psim.TextUnformatted(key)
                self._tooltip(rules.get(f"/{key}", {}))
                if c and key not in required:
                    psim.SameLine()
                    if psim.SmallButton(f"x##unset{name}/{key}"):
                        edits.append(lambda key=key: self.unset_option(name, key))
            for j in range(rows):
                psim.TableNextRow()
                for c, key in enumerate(["input"] + keys):
                    psim.TableSetColumnIndex(c)
                    entries = options[key]
                    transform = key == "input_transform"
                    if j < len(entries) and not (transform and entries[j] == []):
                        if transform and _grid(entries[j]):
                            self._transform_buttons(name, j, edits)
                        psim.PushItemWidth(-1)
                        changed, value = self._value(name, f"##{name}/{key}/{j}", entries[j],
                                                     f"/{key}/*", rules)
                        psim.PopItemWidth()
                        if changed:
                            edits.append(lambda key=key, j=j, value=value: self.set_option(
                                name, key, options[key][:j] + [value] + options[key][j + 1:]))
                    elif key == "input":
                        psim.TextDisabled("no input")
                    else:
                        if psim.SmallButton(f"+##{name}/{key}/{j}"):
                            edits.append(lambda key=key, j=j: self._try(self.add_entry, name,
                                                                        key, j))
                        if transform and psim.IsItemHovered():
                            psim.SetTooltip("No transform. \"+\": the identity, every field of "
                                            "the matrix shown,\nto type in or set with "
                                            "\"move\".")
                psim.TableSetColumnIndex(len(keys) + 1)
                if psim.SmallButton(f"x##{name}/remove_input{j}"):
                    edits.append(lambda j=j: self.remove_stage_input(name, j))
            psim.EndTable()
        if self.above(name) and psim.SmallButton(f"+ input##{name}"):
            edits.append(lambda: self.append_stage_input(name))
        for edit in edits:
            edit()

    def _transform_buttons(self, name, j, edits):
        """"move" and "reset" above input_transform's entry j of the stage `name`. "move": a
        gizmo on the input it places, which moves, turns and scales it in the view and, let go,
        writes this entry alone (place() with target (name, j)); only for an input of the
        pipeline. "reset": the entry back to the identity (reset_entry), applied with the
        table's `edits`."""
        psim = self.psim
        refs = self.stage(name)["options"]["input"]
        ref = refs[j] if isinstance(refs, list) and j < len(refs) else None
        source = ref["from"] if _is_ref(ref) else None
        movable = source in self.pipeline.inputs and (name, j) in self.placers(source)
        on = movable and self.placing.get(source, {}).get("target") == (name, j)
        psim.BeginDisabled(not movable)
        c, on = psim.Checkbox(f"move##move{name}/{j}", on)
        if c:
            self._try(self.place, source, on, (name, j))
        if psim.IsItemHovered(psim.ImGuiHoveredFlags_AllowWhenDisabled):
            psim.SetTooltip("Move, turn and scale this input in the view with a gizmo; let go "
                            "to write\nthis matrix. Only this entry changes: \"move\" in the "
                            "inputs table writes\nevery simwild stage reading the input."
                            if movable else "Only an input of the pipeline (the inputs table) "
                            "moves here.")
        psim.EndDisabled()
        psim.SameLine()
        if psim.SmallButton(f"reset##reset{name}/{j}"):
            edits.append(lambda: self.reset_entry(name, j))
        if psim.IsItemHovered():
            psim.SetTooltip("Set this matrix back to the identity.")

    def reset_entry(self, name, j):
        """Set input_transform's entry j of the stage `name` back to the identity, of its size;
        a gizmo on its input starts again from it (_follow)."""
        given = list(self.stage(name)["options"]["input_transform"])
        given[j] = np.eye(*np.shape(given[j])).tolist()
        self.set_option(name, "input_transform", given)

    def _list(self, name, label, value, pointer, rules, unset=None):
        """A list its rule types the items of, an item per row, each as its rule types it, with
        "x" to remove it; "+" appends a new item, "+ ref" (scalar items) a reference to the stage
        just above; "x" and "+" only while the list stays within its rule's min and max. `unset`
        (an optional option): an "x" on the title line removes the whole option."""
        psim = self.psim
        rule, item = rules.get(pointer, {}), rules.get(pointer + "/*", {})
        if self._title(label, rule, unset):
            return False, value
        changed, out = False, list(value)
        removable = len(value) > rule.get("min", 0)
        # An item drawn on one line has its "x" after it, one of several lines a line of its own.
        inline = item.get("type") in SCALARS or _one_line(rules, pointer + "/*")
        psim.Indent()
        for j, entry in enumerate(value):
            if not inline:
                psim.TextDisabled(str(j))
                if removable:
                    psim.SameLine()
                    if psim.SmallButton(f"x##{_id(label)}/remove{j}"):
                        del out[j]
                        changed = True
                        break
                psim.Indent()
            # A row and its "x" share one item's width, as a scalar item's does not need.
            narrowed = inline and removable and item.get("type") not in SCALARS
            if narrowed:
                psim.PushItemWidth(psim.CalcItemWidth() - self._button_width("x"))
            c, out[j] = self._value(name, f"##{_id(label)}/{j}", entry, pointer + "/*", rules)
            if narrowed:
                psim.PopItemWidth()
            changed |= c
            if not inline:
                psim.Unindent()
            elif removable:
                psim.SameLine()
                if psim.SmallButton(f"x##{_id(label)}/remove{j}"):
                    del out[j]
                    changed = True
                    break
        if len(value) < rule.get("max", float("inf")):
            if psim.SmallButton(f"+##{_id(label)}/append"):
                out.append(_new(rules, pointer + "/*"))
                changed = True
            above = self.above(name)
            if above and item.get("type") in SCALARS:
                psim.SameLine()
                if psim.SmallButton(f"+ ref##{_id(label)}/append_ref"):
                    out.append({"from": above[-1], "output": "mesh"})
                    changed = True
        psim.Unindent()
        return changed, out

    def _button_width(self, text):
        """A small button's width and the spacing before it."""
        style = self.psim.GetStyle()
        return self.psim.CalcTextSize(text)[0] + 2 * style.FramePadding[0] + style.ItemSpacing[0]

    def _title(self, label, rule, unset):
        """A list's or an object's title line, its doc as its tooltip, and `unset`'s "x" on it;
        none for an item. Whether "x" was clicked."""
        psim = self.psim
        title = label.split("##")[0]
        if not title:
            return False
        psim.TextUnformatted(title)
        self._tooltip(rule)
        if unset is None:
            return False
        psim.SameLine()
        if psim.SmallButton(f"x##unset{_id(label)}"):
            unset()
            return True
        return False

    def _row(self, name, label, value, pointer, rules, unset=None):
        """A list of scalars its rule bounds (_one_line): its title, then one item's width holding
        its items in equal widths and its buttons, "x" removing the last and "+" appending one
        while within its rule's min and max."""
        psim = self.psim
        rule = rules.get(pointer, {})
        title = label.split("##")[0]
        if title:
            psim.TextUnformatted(title)
            self._tooltip(rule)
            psim.SameLine()
        buttons = ["x"] * (len(value) > rule.get("min", 0)) + ["+"] * (len(value) < rule["max"]) \
            + ["x"] * (unset is not None)
        spacing = psim.GetStyle().ItemSpacing[0]
        n = max(len(value), 1)
        width = max((psim.CalcItemWidth() - sum(map(self._button_width, buttons))
                     - (n - 1) * spacing) / n, psim.GetFrameHeight())
        changed, out = False, list(value)
        for j, entry in enumerate(value):
            if j:
                psim.SameLine()
            psim.PushItemWidth(width)
            c, out[j] = self._value(name, f"##{_id(label)}/{j}", entry, pointer + "/*", rules)
            psim.PopItemWidth()
            changed |= c
        if len(value) > rule.get("min", 0):
            psim.SameLine()
            if psim.SmallButton(f"x##{_id(label)}/remove"):
                out.pop()
                changed = True
        if len(value) < rule["max"]:
            if value:
                psim.SameLine()
            if psim.SmallButton(f"+##{_id(label)}/append"):
                out.append(_new(rules, pointer + "/*"))
                changed = True
        if unset is not None:
            psim.SameLine()
            if psim.SmallButton(f"x##unset{_id(label)}"):
                unset()
                return False, value
        return changed, out

    def _matrix(self, name, label, value, pointer, rules, unset=None):
        """A matrix of numbers (_is_matrix, _grid): its title, then every field at once, a line
        per row, each field as its rule types it, all of one width within one item's width. Its
        size stays as given: a new matrix comes whole (_transform_entries)."""
        psim = self.psim
        title = label.split("##")[0]
        if self._title(label, rules.get(pointer, {}), unset):
            return False, value
        if title:
            psim.Indent()
        n = len(value[0])
        spacing = psim.GetStyle().ItemSpacing[0]
        width = max((psim.CalcItemWidth() - (n - 1) * spacing) / n, psim.GetFrameHeight())
        changed, out = False, [list(row) for row in value]
        for i, row in enumerate(value):
            for k, entry in enumerate(row):
                if k:
                    psim.SameLine()
                psim.PushItemWidth(width)
                c, out[i][k] = self._value(name, f"##{_id(label)}/{i}/{k}", entry,
                                           pointer + "/*/*", rules)
                psim.PopItemWidth()
                changed |= c
        if title:
            psim.Unindent()
        return changed, out

    def _object(self, name, label, value, pointer, rules, unset=None):
        """An object its rule types: its title, then each field it sets, as that field's rule
        types it, "x" on an optional one; "+", a dropdown of the fields it does not set, adds one
        at its new value."""
        psim = self.psim
        rule = rules.get(pointer, {})
        if self._title(label, rule, unset):
            return False, value
        required = rule.get("required", [])
        changed, out, removed = False, dict(value), []
        psim.Indent()
        for key in value:
            drop = None if key in required else lambda key=key: removed.append(key)
            c, v = self._value(name, f"{key}##{_id(label)}/{key}", value[key], f"{pointer}/{key}",
                               rules, drop)
            if c:
                out[key], changed = v, True
        for key in removed:
            del out[key]
            changed = True
        missing = [k for k in required + rule.get("optional", []) if k not in value]
        if missing:
            psim.PushItemWidth(110)
            chosen, k = psim.Combo(f"+##{_id(label)}/add", -1, missing)
            psim.PopItemWidth()
            if chosen:
                out[missing[k]] = _new(rules, f"{pointer}/{missing[k]}")
                changed = True
        psim.Unindent()
        return changed, out

    def _value(self, name, label, value, pointer, rules, unset=None):
        """One value's widget, as its spec rule types it, or a reference's; (changed, value).
        `unset`, for an option the stage need not set: an "x" that removes it."""
        psim = self.psim
        rule = rules.get(pointer, {})
        kind = _kind(rule, value)
        if _is_matrix(rules, pointer) and _grid(value):
            return self._matrix(name, label, value, pointer, rules, unset)
        if isinstance(value, list) and _one_line(rules, pointer):
            return self._row(name, label, value, pointer, rules, unset)
        if kind == "list" and isinstance(value, list) and "type" in rules.get(pointer + "/*", {}):
            return self._list(name, label, value, pointer, rules, unset)
        if kind == "object" and isinstance(value, dict) and not _is_ref(value) \
                and ("required" in rule or "optional" in rule):  # else any key: JSON, below
            return self._object(name, label, value, pointer, rules, unset)
        if _is_ref(value):
            changed, value = self._ref(name, label, value)
        elif kind == "bool" and isinstance(value, bool):
            changed, value = psim.Checkbox(label, value)
        elif kind == "int" and isinstance(value, int) and not isinstance(value, bool):
            changed, value = psim.InputInt(label, value)
        elif kind == "float" and isinstance(value, (int, float)) and not isinstance(value, bool):
            changed, value = psim.InputDouble(label, float(value), format="%.6g")
        elif kind == "string" and value in rule.get("options", []):
            changed, k = psim.Combo(label, rule["options"].index(value), rule["options"])
            value = rule["options"][k]
        elif kind == "string" and isinstance(value, str) \
                and rule.get("labels") in ("existing", "expression"):
            changed, value = self._label(name, label, value, rule)
        elif kind == "string" and isinstance(value, str):
            changed, value = psim.InputText(label, value)
        else:  # values their rule does not type, or of another type than their rule's
            changed, value = self._json(f"{name}/{label}", label, value)
        self._tooltip(rule)
        above = self.above(name)
        if kind in SCALARS and above and not pointer.endswith("/*"):  # a list item: see _list
            psim.SameLine()
            if psim.SmallButton(f"{'value' if _is_ref(value) else 'ref'}##toggle{_id(label)}"):
                value = _new(rules, pointer) if _is_ref(value) else \
                    {"from": above[-1], "output": "mesh"}
                changed = True
        if unset is not None:
            psim.SameLine()
            if psim.SmallButton(f"x##unset{_id(label)}"):
                unset()
                return False, value
        # A string its rule also takes as an object (_widens): "+", a dropdown of that object's
        # optional fields, as an object's own; one chosen makes the string the object's required
        # field, beside the chosen one at its new value.
        widen = _widens(rule) if kind == "string" and isinstance(value, str) else []
        if widen:
            psim.PushItemWidth(110)
            chosen, k = psim.Combo(f"+##{_id(label)}/widen", -1, widen)
            psim.PopItemWidth()
            if chosen:
                value = {rule["required"][0]: value,
                         widen[k]: _new(rules, f"{pointer}/{widen[k]}")}
                changed = True
        return changed, value

    def _options(self, stage):
        psim = self.psim
        name = stage["name"]
        rules, required, optional = self.spec(stage["component"])
        # A stage naming its inputs: `input` and its per-input lists in one table.
        table = isinstance(stage["options"].get("input"), list) \
            and any(r.get("per_input") for r in rules.values())
        keys = self._per_input(name) if table else []
        busy = self.running()  # the run reads the options as it goes
        psim.BeginDisabled(busy)
        if table:
            self._inputs_table(stage, keys, rules, required)
        for key in list(stage["options"]):
            if table and (key == "input" or key in keys):
                continue
            unset = None if key in required else lambda key=key: self.unset_option(name, key)
            c, value = self._value(name, f"{key}##{name}/{key}", stage["options"][key], f"/{key}",
                                   rules, unset)
            if c:
                self.set_option(name, key, value)
        psim.EndDisabled()
        unset = [k for k in required + optional if k not in stage["options"]]
        if not unset or not _viewer._node(psim, f"other options ({len(unset)})##other{name}"):
            return
        _, self.filters[name] = psim.InputText(f"filter##filter{name}", self.filters.get(name, ""))
        keys = [k for k in unset if self.filters[name].lower() in k.lower()]
        special = [k for k in keys if k.startswith(("EXPERIMENTAL_", "DEBUG_"))]
        for group, group_keys in [(None, [k for k in keys if k not in special]),
                                  ("EXPERIMENTAL_ and DEBUG_", special)]:
            if not group_keys or group and not _viewer._node(
                    psim, f"{group} ({len(group_keys)})##special{name}"):
                continue
            for key in group_keys:
                rule = rules.get(f"/{key}", {})
                psim.BeginDisabled(busy)
                if psim.SmallButton(f"+##add{name}/{key}"):
                    self.add_option(name, key)
                psim.EndDisabled()
                psim.SameLine()
                psim.TextUnformatted(key)
                self._tooltip(rule)
                psim.SameLine()
                if rule.get("default") == "skip":
                    default = "set by the component"
                elif "default" in rule:
                    default = json.dumps(rule["default"])
                else:
                    default = "no default"
                psim.TextDisabled(default if len(default) <= 40 else default[:37] + "...")
            if group:
                psim.TreePop()
        psim.TreePop()

    def overlay_tags(self, name):
        """The input `name`'s tag in each simwild stage reading it: [(stage, tag)], tag its
        input_names entry, else simwild's own tag_<j>."""
        found = []
        for stage, j in self.placers(name):
            names = self.stage(stage)["options"].get("input_names", [])
            found.append((stage, names[j] if j < len(names) and names[j] else f"tag_{j}"))
        return found

    def is_overlay(self, name):
        """Whether the input `name` is an overlay: its tag in overlay_tags of its first simwild
        reader (set_overlay() writes them all)."""
        for stage, tag in self.overlay_tags(name)[:1]:
            return tag in self.stage(stage)["options"].get("overlay_tags", [])
        return False

    def set_overlay(self, name, on):
        """Put the input `name`'s tag in, or take it out of, overlay_tags of every simwild stage
        reading it: an overlay lies over what is there, the background or a body, instead of
        displacing it. ValueError where overlay_tags is a reference."""
        for stage, tag in self.overlay_tags(name):
            given = self.stage(stage)["options"].get("overlay_tags", [])
            if not isinstance(given, list):
                raise ValueError(f"{stage}: overlay_tags is a reference: not changed")
            given = [t for t in given if t != tag] + ([tag] if on else [])
            self.set_option(stage, "overlay_tags", given)

    def placers(self, name):
        """The simwild stages that read the input `name`: [(stage, j)], j the index of their
        `input` entry naming it."""
        found = []
        for stage in self.pipeline.stages:
            entries = stage["options"].get("input") if stage["component"] == "simwild" else None
            for j, ref in enumerate(entries if isinstance(entries, list) else [entries]):
                if _is_ref(ref) and ref.get("from") == name and ref.get("output") == "mesh":
                    found.append((stage["name"], j))
        return found

    def placement(self, name, target=None):
        """The input's placement, a 4x4 (_as_4x4): the input_transform its first simwild reader
        gives it, or the stage and entry `target` (stage, j) does; else identity."""
        for stage, j in [target] if target else self.placers(name)[:1]:
            given = self.stage(stage)["options"].get("input_transform", [])
            return _as_4x4(given[j] if isinstance(given, list) and j < len(given) else [])
        return np.eye(4)

    def set_placement(self, name, M, dim, target=None):
        """Write the placement M (4x4) into input_transform of every simwild stage reading the
        input `name`, at its entry, or of the stage and entry `target` (stage, j) alone: for a 2D
        input (`dim`), the 3x3 of M's x, y and homogeneous rows and columns. ValueError where
        input_transform is a reference."""
        value = (M[XY] if dim == 2 else M).tolist()
        for stage, j in [target] if target else self.placers(name):
            given = self.stage(stage)["options"].get("input_transform", [])
            if not isinstance(given, list):
                raise ValueError(f"{stage}: input_transform is a reference: not placed")
            given = copy.deepcopy(given) + [[] for _ in range(j + 1 - len(given))]
            given[j] = value
            self.set_option(stage, "input_transform", given)

    def place(self, name, on=True, target=None):
        """Put a gizmo on the input `name` in the view, the input shown where placement() puts it
        -- read and shown first when no run has shown it -- or take the gizmo off. Moved (moved,
        turned or scaled) and let go, the placement is written (set_placement; _follow()): into
        every simwild stage reading the input, or only into the stage and entry `target` (stage,
        j), which starts the gizmo from its own matrix (the "move" beside that matrix). ValueError
        when no simwild stage reads the input, only simwild's input_transform placing one, or
        when `target` is not one that reads it."""
        if not on:
            self.placing.pop(name, None)
            self.viewer.placing.discard(name)
            self.viewer.apply()
            return
        if not self.placers(name):
            raise ValueError(f"{name}: no simwild stage reads it, and only simwild's "
                             "input_transform places an input")
        if target is not None and tuple(target) not in self.placers(name):
            raise ValueError(f"{name}: entry {target[1]} of {target[0]} does not read it")
        result = self.pipeline.results.get(name)
        path = os.path.join(self.pipeline.root, self.pipeline.inputs[name])
        mesh = result["outputs"]["mesh"] if result else read_input(path)
        if not self.viewer.layers(name):
            self.viewer.set_stage(name, {"mesh": mesh}, {}, folder=self._folder(name))
            with open(path, "rb") as f:
                self.viewed[name] = hashlib.sha256(f.read()).hexdigest()
        stage = next(s for s in self.viewer.stages if s["name"] == name)
        if not stage["shown"]:
            self.viewer._show(stage, True)
        # Shown with its placement, also once the gizmo is off (the view's "transformed" box).
        stage["placed"] = True
        S = _viewer._world_matrix(self.viewer.transform)
        centre = _viewer._placed(mesh, self.viewer.transform)[1]
        C = _viewer._layer_transform(self.viewer.transform, centre)
        layers = self.viewer.layers(name)
        M = self.placement(name, target)
        T = _viewer._layer_transform(self.viewer.transform, centre, M)
        for s in layers:
            s.set_transform(T)
        # The gizmo (on the first layer, Viewer.apply()) moves, turns and scales, along each axis
        # too; polyscope's scales nothing by default.
        gizmo = layers[0].get_transformation_gizmo()
        gizmo.set_allow_scaling(True)
        gizmo.set_allow_nonuniform_scaling(True)
        self.placing[name] = {"layers": layers, "T": np.array(layers[0].get_transform()),
                              "S": S, "C": C, "dim": _dim(mesh), "moved": False,
                              "target": tuple(target) if target is not None else None, "M": M}
        self.viewer.placing.add(name)
        self.viewer.apply()

    def view_placement(self, name):
        """The view's placement of the stage `name` (Viewer's `placement`): an input's, as
        placement() gives it; None for a stage, which input_transform does not place."""
        return self.placement(name) if name in self.pipeline.inputs else None

    def _follow(self):
        """Each input being placed: its layers moved as its gizmo moved; once the mouse lets go
        and no run goes on, the placement written and the input shown as written (a 2D one in
        its plane). An input shown anew (a run read it again), or whose placement was edited
        meanwhile (typed, "reset"), is placed again, the gizmo starting from it; one gone, or
        whose `target` entry no longer reads it, is not."""
        for name, p in list(self.placing.items()):
            layers = self.viewer.layers(name)
            if not layers:
                del self.placing[name]
                continue
            if p["target"] is not None and p["target"] not in self.placers(name):
                self.place(name, False)
                continue
            if any(a is not b for a, b in zip(layers, p["layers"])) or \
                    len(layers) != len(p["layers"]) or \
                    not p["moved"] and not np.array_equal(self.placement(name, p["target"]),
                                                          p["M"]):
                if not self._try(self.place, name, True, p["target"]):
                    self.place(name, False)
                continue
            moved = next((T for T in (np.array(s.get_transform()) for s in layers)
                          if not np.array_equal(T, p["T"])), None)
            if moved is not None:
                for s in layers:
                    s.set_transform(moved)
                p["T"], p["moved"] = np.array(layers[0].get_transform()), True
            if p["moved"] and not self.psim.IsMouseDown(0) and not self.running():
                S, C = p["S"], p["C"]
                M = np.linalg.inv(S) @ p["T"] @ np.linalg.inv(C) @ S
                if p["dim"] == 2:  # in its plane
                    flat = np.eye(4)
                    flat[XY] = M[XY]
                    M = flat
                if not (self._try(self.set_placement, name, M, p["dim"], p["target"])
                        and self._try(self.place, name, True, p["target"])):  # shown as written
                    self.place(name, False)

    def add_primitive(self, kind):
        """Write the unit primitive `kind` (_primitive) as <kind>.obj next to the pipeline file --
        <kind>_2.obj, ... where that is taken, as a file or a name -- and add it as an input
        named after it."""
        n, stem = 1, kind
        while os.path.exists(os.path.join(self.pipeline.root, f"{stem}.obj")) \
                or stem in self.names():
            n += 1
            stem = f"{kind}_{n}"
        with open(os.path.join(self.pipeline.root, f"{stem}.obj"), "x") as f:
            f.write(_primitive(kind))
        self.add_input(stem, f"{stem}.obj")
        # An overlay by default: laid over what is there, the background or a body (simwild's
        # overlay_tags), until its row's "overlay" is unticked.
        self.primitives.add(stem)
        if self.placers(stem):
            self.set_overlay(stem, True)

    def _write(self, save, path, overwrite):
        """save(path, overwrite); the message says it saved `path`, or why not."""
        try:
            save(path, overwrite)
            self.message = f"saved {path}"
        except (OSError, ValueError, RuntimeError) as e:  # RuntimeError: a mesh writer's
            self.message = str(e)

    def _overwrite(self, popup, text):
        """The modal `popup` (OpenPopup opens it) asking to overwrite what `text` names: whether
        "overwrite" was clicked; "cancel" leaves the message "not saved"."""
        psim = self.psim
        yes = False
        if psim.BeginPopupModal(popup, psim.ImGuiWindowFlags_AlwaysAutoResize):
            psim.TextUnformatted(text)
            if psim.Button("overwrite"):
                yes = True
                psim.CloseCurrentPopup()
            psim.SameLine()
            if psim.Button("cancel"):
                self.message = "not saved"
                psim.CloseCurrentPopup()
            psim.EndPopup()
        return yes

    def _try(self, edit, *args):
        """Apply an edit; one it refuses (ValueError) becomes the message. Whether it applied."""
        try:
            edit(*args)
            return True
        except ValueError as e:
            self.message = str(e)
            return False

    def _input_row(self, name, file):
        """An input as a row of the inputs table: its name (editable; every reference to it
        follows), its path with "..." for the system's file dialog, "x" to remove it."""
        psim = self.psim
        psim.TableNextRow()
        psim.TableSetColumnIndex(0)
        psim.PushItemWidth(-1)
        _, self.renaming[name] = psim.InputText(f"##name{name}", self.renaming.get(name, name))
        psim.PopItemWidth()
        if psim.IsItemDeactivatedAfterEdit():  # Enter, or a click elsewhere
            self._try(self.rename, name, self.renaming.pop(name))
        psim.TableSetColumnIndex(1)
        missing = not os.path.exists(os.path.join(self.pipeline.root, file))
        psim.PushItemWidth(-100 if missing else -30)
        c, file = psim.InputText(f"##file{name}", file)
        psim.PopItemWidth()
        if c:
            self.set_file(name, file)
        psim.SameLine()
        if psim.SmallButton(f"...##pick{name}"):
            self.pick_file(name)
        if missing:
            psim.SameLine()
            psim.TextColored(RED, "missing")
        psim.TableSetColumnIndex(2)
        readers = self.placers(name)
        psim.BeginDisabled(not readers)
        # Ticked while its gizmo writes every reader; "move" above one matrix writes that one.
        c, on = psim.Checkbox(f"##move{name}", self.placing.get(name, {"target": 0})["target"]
                              is None)
        if c:
            self._try(self.place, name, on)
        if psim.IsItemHovered(psim.ImGuiHoveredFlags_AllowWhenDisabled):
            psim.SetTooltip("Move, turn and scale this input with a gizmo in the view; let go to\n"
                            "write the placement into input_transform of the simwild stages\n"
                            "reading it." if readers else "No simwild stage reads this input: "
                            "only simwild's\ninput_transform places one.")
        psim.EndDisabled()
        psim.TableSetColumnIndex(3)
        psim.BeginDisabled(not readers)
        c, on = psim.Checkbox(f"##overlay{name}", self.is_overlay(name))
        if c:
            self._try(self.set_overlay, name, on)
        if psim.IsItemHovered(psim.ImGuiHoveredFlags_AllowWhenDisabled):
            psim.SetTooltip("An overlay: laid over what is there (the background or a body)\n"
                            "instead of displacing it; overlay_tags of the simwild stages\n"
                            "reading it." if readers else "No simwild stage reads this input.")
        psim.EndDisabled()
        psim.TableSetColumnIndex(4)
        if psim.SmallButton(f"x##remove{name}"):
            self._try(self.remove, name)

    def _new_input_row(self):
        """The inputs table's last row: an input to add, named after its file until a name is
        typed."""
        psim = self.psim
        new = self.new_input
        default = os.path.splitext(os.path.basename(new["file"]))[0]
        if new["name"] in ("", new.get("default")):
            new["name"] = default
        new["default"] = default
        psim.TableNextRow()
        psim.TableSetColumnIndex(0)
        psim.PushItemWidth(-1)
        _, new["name"] = psim.InputText("##newname", new["name"])
        psim.PopItemWidth()
        psim.TableSetColumnIndex(1)
        psim.PushItemWidth(-30)
        _, new["file"] = psim.InputText("##newfile", new["file"])
        psim.PopItemWidth()
        psim.SameLine()
        if psim.SmallButton("...##picknew"):
            self.pick_file("new")
        psim.TableSetColumnIndex(4)
        if psim.SmallButton("+##addinput"):
            if self._try(self.add_input, new["name"], new["file"]):
                self.new_input = {"name": "", "file": ""}

    def _stage(self, i, stage):
        psim = self.psim
        name = stage["name"]
        running = self.pipeline.running
        status = "running" if running and running[0] == name else self.status.get(name, "not run")
        # The buttons on the stage's line, folded or not; the node takes no clicks under them.
        psim.SetNextItemAllowOverlap()
        expanded = _viewer._node(psim, f"{i + 1}. {name}: {stage['component']} [{status}]"
                                       f"###stage{name}")
        busy = self.running()  # one run at a time, and it reads the stages as it goes
        psim.SameLine()
        psim.BeginDisabled(busy)
        if psim.SmallButton(f"run##run{name}"):
            self.start(name)
        if psim.IsItemHovered():
            psim.SetTooltip("Run this stage. The stages above it run only if they changed; the\n"
                            "others come from memory or the cache. The stages below wait.")
        psim.EndDisabled()
        psim.SameLine()
        if psim.SmallButton(f"log##log{name}"):
            self.log_stage, self.unfold_log = name, True
        if psim.IsItemHovered():
            psim.SetTooltip("Show this stage's log in the log window.")
        last = len(self.pipeline.stages) - 1
        for label, up, stuck in (("^", True, i <= 1), ("v", False, i in (0, last))):
            psim.SameLine()
            psim.BeginDisabled(stuck or busy)
            if psim.SmallButton(f"{label}##{'up' if up else 'down'}{name}"):
                self._try(self.move_stage, name, up)
            if psim.IsItemHovered(psim.ImGuiHoveredFlags_AllowWhenDisabled):
                psim.SetTooltip(f"Move this stage {'up' if up else 'down'} one place: in a chain"
                                " it swaps places\nwith its neighbour. The first stage reads the"
                                " inputs and stays first.")
            psim.EndDisabled()
        psim.SameLine()
        psim.BeginDisabled(busy)
        removed = psim.SmallButton(f"x##remove{name}") and self._try(self.remove, name)
        psim.EndDisabled()
        if not expanded:
            return
        if not removed:
            self._options(stage)
            self._save_row(stage)
            if stage["component"] in SIMULATIONS:
                self._frames_row(stage)
        psim.TreePop()

    def _path_row(self, stage, field, typed, hint, tip):
        """A field holding the stage's path `field` ("save", "save_frames"): what is typed, kept
        in `typed` while typed in; the stage's own value otherwise, `hint` greyed while it has
        none. Returns what is typed once the field lets go of it (Enter, or a click elsewhere),
        else None."""
        psim = self.psim
        name = stage["name"]
        own = stage.get(field, "")
        if field == "save" and own:
            own += ".msh"
        psim.BeginDisabled(self.running())  # the run reads the stage's paths as it goes
        _, typed[name] = psim.InputTextWithHint(f"##{field}{name}", hint, typed.get(name, own))
        psim.EndDisabled()
        done = typed.pop(name) if psim.IsItemDeactivatedAfterEdit() else None
        if not psim.IsItemActive():
            typed.pop(name, None)  # the stage's own value again
        if psim.IsItemHovered():
            psim.SetTooltip(tip)
        return done

    def _save_row(self, stage):
        """The stage's checkpoint: its `save` as a .msh path (set_save once typed; emptied, none),
        the stage's name as the hint; beside it "save checkpoint", which writes the result shown
        to it now (save_checkpoint) -- to the hint's path when none is set, which it then sets --
        asking before it overwrites a file that holds another result (taken)."""
        psim = self.psim
        name = stage["name"]
        hint = f"{name}.msh"
        psim.PushItemWidth(max(psim.CalcItemWidth() - self._button_width("save checkpoint"),
                               psim.GetFrameHeight()))
        typed = self._path_row(
            stage, "save", self.checkpoints, hint,
            "This stage's checkpoint (its \"save\" in the pipeline file): each run writes the\n"
            "stage's result to this .msh, relative to the pipeline file. Empty: none.")
        psim.PopItemWidth()
        if typed is not None:
            self.set_save(name, typed)
        path = stage["save"] + ".msh" if "save" in stage else hint
        save = functools.partial(self.save_checkpoint, name)
        psim.SameLine()
        psim.BeginDisabled(name not in self.pipeline.results)
        if psim.Button(f"save checkpoint##checkpoint{name}"):
            if self.taken(path, name):
                psim.OpenPopup("overwrite?##checkpoint")
            else:
                self._write(save, path, False)
        if psim.IsItemHovered(psim.ImGuiHoveredFlags_AllowWhenDisabled):
            psim.SetTooltip("Write the result this stage shows to this .msh now, and beside it\n"
                            "its record (.json), its other meshes and its log; the field keeps\n"
                            "the path, and each run writes the stage's result there.")
        psim.EndDisabled()
        if self._overwrite("overwrite?##checkpoint", f"{path} is already there."):
            self._write(save, path, True)

    def _frames_row(self, stage):
        """A simulation stage's frames: its save_frames folder (set_frames once typed; emptied,
        none), <name>_frames as the hint; beside it "write frames", which writes the frames of the
        result shown there now (save_frames) -- into the hint's folder when none is set, which it
        then sets -- asking before it overwrites frames the stage did not write (frames_taken)."""
        psim = self.psim
        name = stage["name"]
        hint = f"{name}_frames"
        psim.PushItemWidth(max(psim.CalcItemWidth() - self._button_width("write frames"),
                               psim.GetFrameHeight()))
        typed = self._path_row(
            stage, "save_frames", self.frame_folders, hint,
            "This simulation's ParaView frames (its \"save_frames\" in the pipeline file): each\n"
            "run writes the result's frames to this folder, relative to the pipeline file, as\n"
            f"{name}.pvd and a {name}_<step>.vtu per step. Empty: none.")
        psim.PopItemWidth()
        if typed is not None:
            self._try(self.set_frames, name, typed)
        folder = stage.get("save_frames", hint)
        save = functools.partial(self.save_frames, name)
        psim.SameLine()
        psim.BeginDisabled(name not in self.pipeline.results)
        if psim.Button(f"write frames##frames{name}"):
            if self.frames_taken(name, folder):
                psim.OpenPopup("overwrite?##frames")
            else:
                self._write(save, folder, False)
        if psim.IsItemHovered(psim.ImGuiHoveredFlags_AllowWhenDisabled):
            psim.SetTooltip("Write the frames of the result this stage shows to this folder now,\n"
                            "as a ParaView series; the field keeps the folder, and each run\n"
                            "writes the stage's frames there.")
        psim.EndDisabled()
        if self._overwrite("overwrite?##frames", f"{folder} has frames of {name} this stage did "
                                                 "not write."):
            self._write(save, folder, True)

    def _add(self):
        """The row adding a stage: its component, its name (<n>_<component> until typed over),
        the stage it goes after -- the last one, until another is chosen; then the one just
        added, so that stages added one after another follow each other."""
        psim = self.psim
        kinds = components()
        _, self.new["kind"] = psim.Combo("new stage", self.new["kind"], kinds)
        default = self._default_name(kinds[self.new["kind"]])
        if self.new["name"] in ("", self.new.get("default")):  # not typed over: follow the kind
            self.new["name"] = default
        self.new["default"] = default
        _, self.new["name"] = psim.InputText("name##new", self.new["name"])
        names = [s["name"] for s in self.pipeline.stages]
        after = None
        if names:
            k = names.index(self.new["after"]) if self.new.get("after") in names \
                else len(names) - 1
            _, k = psim.Combo("after##new", k, names)
            after = names[k] if k < len(names) - 1 else None  # the last: appended
            self.new["after"] = after
        if psim.Button("add stage") and self._try(self.add_stage, self.new["name"],
                                                  kinds[self.new["kind"]], after):
            self.new["after"] = self.new["name"] if after else None

    def panel(self):
        """Every frame: the windows (_panel). An exception drawing them becomes the message, its
        traceback on stderr once while it repeats, and the window stays open: ImGui closes what
        the frame left open."""
        try:
            self._panel()
        except Exception as e:
            self.message = f"window error: {type(e).__name__}: {e}"
            text = traceback.format_exc()
            if text != self.error:
                self.error = text
                sys.stderr.write(text)

    def _section(self, text):
        """A section's title in a window, a rule after it to the right edge."""
        psim = self.psim
        psim.Spacing()
        psim.PushStyleVar(psim.ImGuiStyleVar_SeparatorTextPadding, (0.0, 4.0))
        psim.PushStyleVar(psim.ImGuiStyleVar_SeparatorTextBorderSize, 2.0)
        psim.PushStyleColor(psim.ImGuiCol_Separator, (1.0, 1.0, 1.0, 0.5))
        psim.SeparatorText(text)
        psim.PopStyleColor()
        psim.PopStyleVar(2)

    def _panel(self):
        """What the run finished, then the windows. polyscope's own on the left,
        folded at start; on the right "specification" and "view" (the stages' panel) below it, which
        takes the height the specification leaves; "log" along the bottom between the two columns,
        folded at start and unrolling upwards."""
        psim = self.psim
        self.poll()
        self._follow()
        busy = self.running()
        _viewer.polyscope_panels(self.ps, psim)
        width, height = psim.GetIO().DisplaySize
        left = 2 * MARGIN + LEFT * self.ps.get_ui_scale()
        # The right column keeps to the right edge at the width the specification window is
        # dragged to (by its left edge), from RIGHT at start.
        psim.SetNextWindowPos((width - self.column - MARGIN, MARGIN), psim.ImGuiCond_Always)
        psim.SetNextWindowSize((self.column, 0.6 * height), psim.ImGuiCond_Once)
        psim.SetNextWindowSizeConstraints((300, 60), (max(width - left - MARGIN, 300),
                                                      height - 2 * MARGIN))
        psim.Begin("specification", True, psim.ImGuiWindowFlags_HorizontalScrollbar)
        _, self.path = psim.InputText("pipeline file", self.path)
        if psim.Button("save"):
            self.asking = self.conflict(self.path)
            if self.asking:
                psim.OpenPopup("overwrite?")
            else:
                self._write(self.save, self.path, False)
        if self._overwrite("overwrite?", f"{self.path} {self.asking}."):
            self._write(self.save, self.path, True)
        psim.SameLine()
        if psim.Button("run all") and not busy:
            self.start()
        if busy:
            psim.SameLine()
            if psim.Button("stop"):
                self.pipeline.stop()
            if psim.IsItemHovered():
                psim.SetTooltip("End the running stage now; the stages after it do not run.")
            psim.SameLine()
            running = self.pipeline.running
            psim.TextUnformatted(f"running {running[0]}" if running else "running")
        if self.message:
            psim.TextWrapped(self.message)
        self._section("Meshes")
        psim.BeginDisabled(busy)
        if psim.BeginTable("inputs", 5):
            psim.TableSetupColumn("input name", psim.ImGuiTableColumnFlags_WidthFixed, 90)
            psim.TableSetupColumn("file path", psim.ImGuiTableColumnFlags_WidthStretch)
            psim.TableSetupColumn("move", psim.ImGuiTableColumnFlags_WidthFixed, 36)
            psim.TableSetupColumn("overlay", psim.ImGuiTableColumnFlags_WidthFixed, 48)
            psim.TableSetupColumn("", psim.ImGuiTableColumnFlags_WidthFixed, 20)
            psim.TableHeadersRow()
            for name, file in list(self.pipeline.inputs.items()):
                self._input_row(name, file)
            self._new_input_row()
            psim.EndTable()
        for kind, what in (("box", "a unit square, a 2D curve"), ("circle", "a unit circle, a 2D "
                           "curve of 64 segments"), ("cube", "a unit cube, a 3D surface")):
            if psim.SmallButton(f"+ {kind}"):
                self._try(self.add_primitive, kind)
            if psim.IsItemHovered():
                psim.SetTooltip(f"Write {what} about the origin, as {kind}.obj next to the\n"
                                "pipeline file, and add it as an input; place it with \"move\".")
            psim.SameLine()
        psim.NewLine()
        psim.EndDisabled()
        self._section("Intent specification")
        for i, stage in enumerate(list(self.pipeline.stages)):
            self._stage(i, stage)  # editing off while busy, browsing on
        psim.Separator()
        psim.BeginDisabled(busy)
        self._add()
        psim.EndDisabled()
        specification_height = psim.GetWindowHeight()  # its title bar only, when folded
        self.column = psim.GetWindowWidth()
        psim.End()

        right = width - self.column - MARGIN
        top = 2 * MARGIN + specification_height
        psim.SetNextWindowPos((right, top), psim.ImGuiCond_Always)
        psim.SetNextWindowSize((self.column, max(height - top - MARGIN, 60)),
                               psim.ImGuiCond_Always)
        psim.Begin("view", True, psim.ImGuiWindowFlags_HorizontalScrollbar)
        self.viewer.panel()
        psim.End()
        self._frame_counter(left, right)
        self._solve_counter(left, right)

        # The log spans the gap between the columns; its height is the one thing to drag.
        span = max(right - MARGIN - left, 200)
        psim.SetNextWindowPos((left, height - MARGIN), psim.ImGuiCond_Always, (0.0, 1.0))
        psim.SetNextWindowSize((span, 0.35 * height), psim.ImGuiCond_Once)
        psim.SetNextWindowSizeConstraints((span, 60), (span, height - 2 * MARGIN))
        psim.SetNextWindowCollapsed(True, psim.ImGuiCond_Once)
        if self.unfold_log:
            psim.SetNextWindowCollapsed(False)
            self.unfold_log = False
        running = self.pipeline.running
        shown = running[0] if running else self.log_stage
        # The title says whose log it is: folded, the title bar is all there is.
        title = f"log: {shown}{' (running)' if running else ''}" if shown else "log"
        expanded, _ = psim.Begin(f"{title}###log", True)
        if expanded:
            if not shown:
                psim.TextUnformatted("no log chosen: a stage's \"log\" button")
            for tab, tip in (("text", None),
                             ("progress", "A smoothing's or a separation's solves, a row each:\n"
                                          "Newton iterations, the last gradient norm, why it\n"
                                          "stopped, and a separation's kappa or dhat and gap."),
                             ("plot", "simwild's cells, cells above target and max relative\n"
                                      "quality after each operation; the offset's energy E, its\n"
                                      "AMIPS term and its band term; a smoothing's or a\n"
                                      "separation's gradient norm and energy per Newton\n"
                                      "iteration, and a separation's gap after each solve\n"
                                      "against its target."),
                             ("stats", "Each stage's result: vertices, cells, min and max AMIPS,\n"
                                       "whole and per body, and the time its run took.")):
                if tab != "text":
                    psim.SameLine()
                if psim.RadioButton(tab, self.log_tab == tab):
                    self.log_tab = tab
                if tip and psim.IsItemHovered():
                    psim.SetTooltip(tip)
            if self.log_tab == "plot" and (self._counts() or {}).get("energy", {}).get("steps"):
                psim.SameLine()
                psim.TextUnformatted("   x:")
                for label, by_pass in (("operation", False), ("smoothing pass", True)):
                    psim.SameLine()
                    if psim.RadioButton(label, self.by_pass == by_pass) \
                            and self.by_pass != by_pass:
                        self.by_pass, self.refit = by_pass, True
                if psim.IsItemHovered():
                    psim.SetTooltip("The energy steps one after another: one per smoothing pass,\n"
                                    "and a group's start where it differs from the pass before.")
            if self.log_tab == "plot":
                self._plot()
            elif self.log_tab == "progress":
                self._progress()
            elif self.log_tab == "stats":
                self._stats_table()
            else:
                psim.SameLine()
                path = self._log_path()
                if psim.Button("clear") and path and os.path.exists(path):
                    self.cleared[path] = os.path.getsize(path)
                if psim.IsItemHovered():
                    psim.SetTooltip("Hide the lines so far; the log file keeps them.")
                psim.SameLine()
                _, self.autoscroll = psim.Checkbox("autoscroll", self.autoscroll)
                if psim.IsItemHovered():
                    psim.SetTooltip("Keep the newest line in view as the log grows.")
                psim.BeginChild("log text")
                for text, colour in self._log_lines():
                    if colour:
                        psim.TextColored(colour, text)
                    else:
                        psim.TextUnformatted(text)
                if self.autoscroll and self.log["read"] != self.scrolled:
                    psim.SetScrollHereY(1.0)
                self.scrolled = self.log["read"]
                psim.EndChild()
        psim.End()


def run_window(gui, screenshots=None):
    """Open `gui`'s window; `screenshots` "mock" (or WM_VIEWER_SCREENSHOTS) draws three frames
    without one, as a self-test."""
    import polyscope as ps
    import polyscope.imgui as psim
    import polyscope.implot as implot

    mode = _viewer.start(ps, screenshots)
    ps.set_open_imgui_window_for_user_callback(False)  # the GUI places its own windows
    gui.ps, gui.psim, gui.implot = ps, psim, implot
    if gui.viewer is None:
        gui.viewer = _viewer.Viewer(ps, psim, number=gui.number, placement=gui.view_placement)
    ps.set_user_callback(gui.panel)
    ps.show(3 if mode == "mock" else None)


def run_headless(path, no_sim=False):
    """Run the pipeline file `path` once, start to finish, as the window's "run all" does -- each
    component in a process of its own, a stage from the cache while its key is there -- without a
    window; polyscope is not imported. `no_sim`: without the simulation stages (SIMULATIONS) and
    the stages reading them (Pipeline.load's skip). Prints the stages left out; a stage's log
    path when its component starts, then how long it took; for a stage taken from a checkpoint,
    the source and its log path; the folder a simulation's frames went to (save_frames); a
    failure, its cause and its log. Returns the exit status: 0 once every stage it ran
    succeeded, 1 otherwise, 130 when interrupted."""
    def say(text):
        print(text, flush=True)
    try:
        p = Pipeline.load(path, skip=SIMULATIONS if no_sim else ())
        with open(path) as f:
            listed = json.load(f)["stages"]
    except Exception as e:  # a missing file, a bad pipeline
        say(f"{path}: {type(e).__name__}: {e}")
        return 1
    p.process = True  # as the window: a crash fails only its stage
    number = {s["name"]: i + 1 for i, s in enumerate(listed)}
    component = {s["name"]: s["component"] for s in listed}

    def label(name):
        return f"{number[name]}. {name} ({component[name]})"
    say(f"pipeline {os.path.abspath(path)}, cache {p.cache}")
    for name in p.skipped:
        say(f"{label(name)}: skipped (--no-sim)")
    sources = collections.Counter()

    def started(name, log):
        say(f"{label(name)}: running, log {log}")

    def finished(name, result):
        if name in p.inputs:
            return
        sources[result["source"]] += 1
        if result["source"] == "run":
            say(f"{label(name)}: done in {_duration(result['seconds'])}")
        else:
            say(f"{label(name)}: from the {result['source']}, log {result['log']}")
        if "frames" in result:
            folder, wrote = result["frames"]
            say(f"{label(name)}: frames {'written to' if wrote else 'already in'} {folder}")
    try:
        p.run(on_stage=finished, on_start=started)
    except StageFailed as e:
        cause = f": {type(e.__cause__).__name__}: {e.__cause__}" if e.__cause__ else ""
        say(f"{label(e.stage)}: FAILED{cause}")
        say(f"{label(e.stage)}: log {e.log}")
        return 1
    except KeyboardInterrupt:
        p.stop()  # its component's process too
        say("interrupted")
        return 130
    except Exception as e:  # an input missing, a reference to nothing, frames not written
        say(f"{type(e).__name__}: {e}")
        return 1
    counts = [f"{sources[s]} {what}" for s, what in (("run", "run"), ("cache", "from the cache"),
                                                       ("save", "from their save")) if sources[s]]
    counts += [f"{len(p.skipped)} skipped"] * bool(p.skipped)
    say("done: " + (", ".join(counts) or "no stages"))
    return 0


def main(argv):
    """python -m wildmeshing.gui [<pipeline.json>] [--headless [--no-sim]]: the window on the
    pipeline file -- a new one when there is none -- or, with --headless, its run
    (run_headless). Returns the exit status."""
    parser = argparse.ArgumentParser(
        prog="python -m wildmeshing.gui",
        description="Build, run and view a pipeline in a window; or, with --headless, run it once "
                    "without one.")
    parser.add_argument("pipeline", nargs="?",
                        help="the pipeline file (.json); the window starts a new one when there is "
                             "none")
    parser.add_argument("--headless", action="store_true",
                        help="run the pipeline once, start to finish, without a window, each stage "
                             "from the cache while it holds the stage's key")
    parser.add_argument("--no-sim", action="store_true",
                        help="with --headless: leave out the simulation stages (polyfem_sim) and "
                             "the stages that read them")
    args = parser.parse_args(argv)
    if args.no_sim and not args.headless:
        parser.error("--no-sim runs only with --headless")
    if args.headless:
        if args.pipeline is None:
            parser.error("--headless needs a pipeline file")
        return run_headless(args.pipeline, args.no_sim)
    if args.pipeline and os.path.exists(args.pipeline):
        gui = Gui(Pipeline.load(args.pipeline), args.pipeline)
    else:
        gui = Gui(Pipeline([], os.getcwd()), args.pipeline)
    run_window(gui)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
