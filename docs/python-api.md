# Python API

The `wildmeshing` package: the compiled bindings (`wildmeshing._core`, built from `python/src`)
and a pure-Python part (`python/wildmeshing`). Every function and class has a docstring:
`help(wildmeshing.tetwild)` lists the component's options. [Installation](getting-started/installation.md#the-python-package)
explains how to build it.

```python
import wildmeshing as wm
```

## Components

One function per component, with two calls:

`wm.<component>(options)`
:   On files, as `wmtk_app` runs the same options. Returns `None`.

`wm.<component>(options, meshes) -> (outputs, report)`
:   In memory. `meshes` maps names to mesh dictionaries, and the options name their inputs;
    `outputs` maps names to mesh dictionaries (`outputs["mesh"]` is the result) and `report` is a
    dictionary. Nothing is written.

| Function | Tutorial | Reference |
|---|---|---|
| `wm.shortest_edge_collapse` | [tutorial](tutorials/shortest_edge_collapse.md) | [options](reference/shortest_edge_collapse.md) |
| `wm.qslim` | [tutorial](tutorials/qslim.md) | [options](reference/qslim.md) |
| `wm.isotropic_remeshing` | [tutorial](tutorials/isotropic_remeshing.md) | [options](reference/isotropic_remeshing.md) |
| `wm.tetwild` | [tutorial](tutorials/tetwild.md) | [options](reference/tetwild.md) |
| `wm.triwild` | [tutorial](tutorials/triwild.md) | [options](reference/triwild.md) |
| `wm.simwild` | — | [options](reference/simwild.md) |
| `wm.topological_offset` | [tutorial](tutorials/topological_offset.md) | [options](reference/topological_offset.md) |
| `wm.manifold_extraction` | [tutorial](tutorials/manifold_extraction.md) | [options](reference/manifold_extraction.md) |
| `wm.tracking` | [tutorial](tutorials/tracking.md) | [options](reference/tracking.md) |
| `wm.prismatic_mesh` | work in progress | [options](reference/prismatic_mesh.md) |
| `wm.c1_simplification` | work in progress | [options](reference/c1_simplification.md) |

`wm.wildmeshing(options[, meshes])`
:   The same, with the component named by `options["application"]`, as in a `wmtk_app` file.

`wm.components() -> list[str]`
:   The components' names.

`wm.spec(name) -> list[dict]`
:   A component's spec: the rules of its options (pointer, type, default, doc, ...), from which
    its [reference](reference/index.md) is generated.

An option a component does not have logs a warning, and has no effect (except in
`topological_offset`, which refuses it).

## Meshes and files

Mesh dictionaries are described in [Calling components](getting-started/calling-components.md#mesh-data).

`wm.read_mesh(path) -> dict`
:   Reads `.msh` (Gmsh 4.1), `.obj`, and libigl's surface formats (`.stl`, `.off`, `.ply`, ...).

`wm.write_mesh(path, mesh)`
:   Writes `.msh` or `.vtu`.

`wm.save(outputs, stem)`, `wm.load(stem) -> dict`
:   A checkpoint of a memory result: `<stem>.msh` for the output `mesh`, `<stem>_<name>.msh` for
    every other output (`<stem>_envelope.msh`), and the record `<stem>.json`, each file's sha256.
    Given a report, `save` also writes its histories (`<stem>_<key>.history`) and its other values
    in the record. `load` reads only the files the record lists, refuses one changed since, and
    returns exactly the arrays `save` wrote, in the same order, so a pipeline resumed from a
    checkpoint continues as it would have without one.

`wm.read_history(path) -> bytes`, `wm.write_history(path, history)`
:   A history file (`history_output`, `volume_history_output`) as the bytes a memory call returns
    in its report, and back.

## Maps

Built from the history an application recorded; see the [tracking tutorial](tutorials/tracking.md).

`wm.Tracking(history)`, `wm.Tracking.load(path)`
:   The map between a surface application's input and its output.
    `to_output(ids, bary)` and `to_input(ids, bary)` map points given as faces (int64, `(n,)`)
    and barycentric coordinates (float64, `(n, 3)`), and return them on the other side, `-1` for
    a point with no image. `input_faces`, `input_triangles` and `output_triangles` name the faces
    of each side; `build_warnings` counts where the map is not a bijection.

`wm.CurveTracking(history)`, `wm.CurveTracking.load(path)`
:   The same for curves (TriWild): points on segments, with `feature_points`.

`wm.VolumeTracking(...)`, `wm.VolumeTracking.load(...)`
:   The map of a tet mesh's volume, region by region, from the surface and volume histories that
    TetWild and SimWild record with `volume_history_output`.

## Regions

`wm.Expression(expr, known_names)`
:   A parsed tag expression (names, `&`, `|`, `!`, parentheses, `ambient` for the background; see
    [Concepts: regions](concepts/regions.md)). `eval(tags)` evaluates it on a set of tag names;
    `has_unknown_names()` is true when it names a tag outside `known_names`.

## Local mesh passes

Passes on a tet mesh given as NumPy arrays (`points` float64 `(nv, 3)`, `cells` int64 `(nt, 4)`,
positively oriented), for callers that keep some vertices fixed and an embedded surface exactly
as it is. Each returns new arrays and leaves its inputs unchanged; `help()` gives every
argument.

`wm.tetwild_local_passes(points, cells, triangles, labels, target_lengths, tags, iterations=3, *, log_level=None) -> (points, cells, labels, tags)`
:   TetWild's split, collapse, swap and smoothing passes, `iterations` rounds, with no insertion,
    projection or envelope. A vertex with a nonzero tag stays where it is; the triangles (whose
    vertices carry distinct positive tags) are kept, and so are the regions of `labels` (one
    value per tet). The tags carry over to the result, so they map the fixed vertices to their
    new ids. Logs through the wmtk logger, at `log_level` for the call if given (`"off"` for
    none).

`wm.amips_smooth(points, cells, fixed, max_sweeps=20, tolerance=1e-5) -> (points, sweeps)`
:   Newton smoothing of the vertices that are not `fixed` (uint8 or bool, one per vertex), each
    step lowering both the sum and the maximum of the AMIPS energies around its vertex.

`wm.amips_swap_pass(points, cells, locked, labels) -> (cells, parents, counts)`
:   One batch of disjoint 2-3, 3-2 and 4-4 swaps that lower the AMIPS energy. No edge between
    two `locked` vertices is removed or made, nor a face of three; a swap only joins tets of the
    same label. `parents` gives each new cell's input tet, `counts` the number of each swap.

`wm.amips_insert_pass(points, cells, locked, labels, quality, targets, budget) -> (added, cells, parents)`
:   One batch of point insertions into star-shaped cavities around the `targets` (tet ids, worst
    first), at most `budget`, with the same constraints. `quality` is each tet's AMIPS energy;
    the new points are vertices `nv`, `nv + 1`, ...

## PolyFEM operations

`wildmeshing.polyfem_ops` runs PolyFEM-based operations on `.msh` files (install with
`pip install "wildmeshing[polyfem]"`, and set `POLYFEM_BIN`): see
[python/README.md](https://github.com/wildmeshing/wildmeshing-toolkit/blob/main/python/README.md#polyfem-operations).
