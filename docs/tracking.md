# Tracking: recording, mapping, extending

Notes on the tracking framework added for BijectiveRemesh (arXiv 2605.30744): how it works, how
to use it, how to bring it to another application, and how to check that it is right, for
surfaces and for curves (triwild's, and tetwild's and simwild's feature curves). File paths are relative to the repository root; the memory
interface is in `docs/in-memory-io.md`.

## What it is for

An application that remeshes a surface -- or a tet mesh whose tracked faces are a surface --
can record every change it makes to that surface. From the record (a *history*, saved as a
*tracking file*) the `tracking` component rebuilds a map between the input surface and the
output surface, both ways. Users map their own points, and through them their own attributes:
labels, texture coordinates, any per-vertex or per-face data.

The map is built as BijectiveRemesh builds it: one local map per operation, between the
patch the operation replaced and the patch it left, composed in order. Where every local map
is a bijection, so is the whole map.

The same holds one dimension down. triwild tracks curves -- the input's segments, inserted as
edges of its triangle mesh -- and records every change to them; the map then takes the input
curves onto the output's tracked edges, and the input's feature points (curve ends, junctions,
input points) onto the output vertices they became. See *Curves* below. tetwild and simwild track
their feature curves (their curve inputs, inserted as edges of the tet mesh) the same way, in a curve
history of their own: see *Recording tracked curves on a TetMesh*.

## Quick start

Turn tracking on with `history_output` -- the same option in every application that has it:
`isotropic_remeshing`, `qslim`, `shortest_edge_collapse`, `tetwild`, `simwild` (surfaces) and
`triwild` (curves).

```json
{"application": "tetwild", "input": ["model.obj"], "output": "out", "history_output": "out.wmtkhist"}
```

On the memory route (`name(options, meshes)`, see `docs/in-memory-io.md`) no file is written:
any non-empty `history_output` records the history, and the report returns it as `history`, the
bytes of the file the file route writes (bytes in Python). `history::write_history` /
`wm.write_history` save them as that file. simwild also returns the mesh its history starts from
as the output mesh `history_input`. tetwild and simwild can track the volume around the surface
too, with `volume_history_output`: see *Volumes*; and their feature curves, with
`curve_history_output`, a curve history in a file of its own, `curve_history` in the report.

Map points with the `tracking` application of the same `wmtk_app` binary:

```json
{"application": "tracking", "history": "out.wmtkhist", "operation": "map",
 "points": "points.txt", "output_points": "mapped.txt", "direction": "to_output"}
```

`points.txt` holds one point per line; numbers separated by blanks; `#` starts a comment.
- On the input: `face b0 b1 b2`. `face` is a triangle of the input files, counting from 0 over
  all of them in order, as the files hold them. `b` are barycentric coordinates with respect to
  that triangle's corners, in file order.
- On the input of a history that starts at a tet mesh's tracked surface (`simwild` on a
  `.msh`): `v0 v1 v2 b0 b1 b2`, as on a tet output, with the `v` vertices of the tet mesh the
  history starts from (`<output>_history_input.msh`).
- On the output of a surface application (`isotropic_remeshing`): `face b0 b1 b2`, with `face`
  a triangle of the output file.
- On the output of a tet application (`tetwild`, `simwild`): `v0 v1 v2 b0 b1 b2`. The `v` are
  three vertices of the output tet mesh, at the corners of a tracked face. The tracked surface
  is no element of the tet mesh file, so the vertices name the face. They may come in any order;
  the coordinates follow them.

`direction` is `to_output` or `to_input` (the inverse map). A point with no image comes back
with id `-1`.

On curves (triwild's `history_output`, tetwild's and simwild's `curve_history_output`) the file
says it holds curves, and the points are:
- on the input: `segment b0 b1`. `segment` is a segment of the curve inputs, counting from 0
  over all of them in the order of `input` -- a
  polyline `l` line gives its consecutive vertex pairs -- and `b` are barycentric coordinates
  with respect to its ends in file order;
- on the output: `v0 v1 b0 b1`, two vertices of the output mesh (triwild's triangle mesh, the
  tet mesh of tetwild and simwild) at the ends of a tracked edge, in either order, the
  coordinates following them.

`"operation": "features"` writes the input's feature points to `output_points`, one
`input_vertex output_vertex` per line: a vertex of the input files (the curve files' vertices in
order, then the point files') and the output vertex it ended at, `-1` for none; on the memory
route it returns them in the report instead, as `feature_points`.

From C++ (`components/tracking/wmtk/components/tracking/tracking.hpp`, the component's one
public header):

```cpp
const auto t = tracking::Tracking::load("out.wmtkhist");
std::vector<tracking::InputPoint> pts = {{face, {b0, b1, b2}}};
auto on_output = t.to_output(pts);    // OutputPoint: .face, or .vertices for a tet output
auto back = t.to_input(on_output);    // InputPoint: .face, or .vertices (input_by_vertices)
auto triangles = t.output_triangles(); // the output's tracked faces, in its own ids

// Curves: the same, one dimension down.
const auto c = tracking::CurveTracking::load("curves.wmtkhist");
std::vector<tracking::InputCurvePoint> on_input = {{segment, {b0, b1}}};
auto on_curves = c.to_output(on_input);   // OutputCurvePoint: .vertices, two mesh vertices
auto features = c.feature_points();       // {input_vertex, output_vertex} per feature point
```

From Python, the same classes on NumPy arrays (`python/src/tracking_bindings.cpp`),
built from the history's bytes -- a memory call's `report["history"]`, or `wm.read_history` --
or from its file:

```python
outputs, report = wm.isotropic_remeshing({"input": "in", "history_output": "x"}, {"in": mesh})
t = wm.Tracking(report["history"])          # smoothing="flatten", scaffold="box",
                                            # collapse_patch="both_stars",
                                            # anchors="arc_length"; or .load(path)
ids, bary = t.to_output(faces, bary)        # int64 (n,), float64 (n, 3) -> the output's
faces, bary = t.to_input(ids, bary)         # and back
ids, bary, warnings = t.to_output(faces, bary, warnings=True)  # what this call found
ids, bary, lo = t.to_output(faces, bary, with_lo=True)          # and the low parts of bary
faces, bary = t.to_input(ids, bary, bary_lo=lo)                  # a point given to 106 bits

c = wm.CurveTracking(triwild_report["history"])   # tetwild's: report["curve_history"]; or .load(path)
                                            # anchors="nearest" for strokes drawn twice, below
pairs, bary = c.to_output(segments, bary)   # int64 (n,), float64 (n, 2) -> (n, 2) vertex pairs
c.feature_points()                          # int64 (p, 2): input vertex, output vertex
```

- **Ids.** A face (segment) per point, `(n,)`, or a mesh's vertices, `(n, 3)` -- `(n, 2)` on
  curves -- on a side named by vertices (`output_by_vertices`, `input_by_vertices`): tetwild's
  and simwild's output, simwild's input from a tet mesh, triwild's output. `-1` is no face, both
  ways; a point with no image comes back with `-1` and NaN coordinates. Shapes and dtypes are
  checked: `TypeError` for a dtype that is not an integer (ids) or a float (bary), `ValueError`
  for a shape that is not the side's.
- **Warnings.** `warnings=True` returns a third element, the dictionary of what that call found
  (the keys of `info`'s `to_input_warnings`); `build_warnings` is the map's.
- **Low parts.** A point is `bary + bary_lo` in double-double (`InputPoint::lo`,
  `OutputPoint::lo`, `InputCurvePoint::lo`, `OutputCurvePoint::lo`, `TetPoint::lo`; and
  `xyz + xyz_lo` for `VolumeTracking.map_positions`): `bary_lo=` / `xyz_lo=` gives them,
  `with_lo=True` returns the image's after `bary` (or after `region`, before `warnings`). A
  point on a face or segment of an insertion 1e-18 wide is placed there only with them; one
  given as doubles alone comes back at the doubles' nearest point.
- **Properties.** `input_faces`, `input_triangles`, `output_triangles` (surfaces),
  `input_segments`, `output_segments` (curves): owning int64 arrays, in the ids points use.
- **Threads.** Building the map releases the GIL and holds the lock component calls hold, as it
  logs through their logger; mapping releases the GIL and writes nothing, so several threads
  may map through one object. A damaged history raises `RuntimeError`; a curve history given to
  `Tracking` (or the reverse), or a volume history to either, raises `ValueError`, naming the
  other class.

Worked examples, one per application, are unit tests:
- `components/tracking/wmtk/components/tracking/tests/test_tracking.cpp` (isotropic)
- `components/tetwild/wmtk/components/tetwild/tests/test_tetwild_tracking.cpp`
- `components/simwild/wmtk/components/simwild/tests/test_simwild_tracking.cpp`
- `components/qslim/wmtk/components/qslim/tests/test_qslim_tracking.cpp`
- `components/shortest_edge_collapse/wmtk/components/shortest_edge_collapse/tests/test_sec_tracking.cpp`
- `components/triwild/wmtk/components/triwild/tests/test_triwild_tracking.cpp` (curves)
- tetwild's and simwild's feature curves: `test_tetwild_history.cpp` (`tetwild-curve-history-*`)
  and `test_simwild_tracking.cpp` (`tracking-simwild-curves`)

Each one runs the application with tracking on, maps random input points to the output and
back, remaps a per-vertex attribute onto the output's vertices, and does the same from the
command line with a points file.

On the memory route the applications record the same history, from the meshes they are given
as from their files, and return it as bytes, curves as surfaces. `tracking(options, meshes)`
takes the history as bytes: it runs `info` on a surface or a curve history and returns its
report, `transfer` on a surface, and `features` on curves, whose report holds the feature points
(`feature_points`, pairs of an input and an output vertex, `-1` for none), and `volume` on a
volume history's bytes (see *Volumes*); `map` and `map_volume`, whose points are text files,
throw there: `Tracking`, `CurveTracking` and `VolumeTracking` map points in memory. The tests
`tracking-memory-route` (isotropic) and `tracking-memory-route-triwild` (curves) run both.

Remapping attributes:
- **Per face.** Map each output face's centroid `to_input` and take the input face's value.
  The `transfer` operation does this.
- **Per vertex.** Map each output vertex `to_input` as a corner of one of its faces
  (barycentric `(1,0,0)` and its permutations) and interpolate there.
- **Per corner, with discontinuities** (texture coordinates and their seams). The `transfer`
  operation evaluates each corner just inside its face, so that a corner on a seam lands in
  its own chart. This needs the output to conform to the seams (see *Features* below).

## The history

`src/wmtk/history/History.hpp`. `History<N>` records a complex whose faces have N corners:
`SurfaceHistory` (N = 3, triangles) or `CurveHistory` (N = 2, segments; the faces of a curve
history *are* its segments). `history/Fwd.hpp` names them all: `Replay`/`CurveReplay`,
`Recorder`/`CurveRecorder`, `TrackedSurfaceRecorder`/`TrackedCurveRecorder` are aliases of
`BasicReplay<N>`, `BasicRecorder<N>`, `TrackedRecorder<N>`. A history holds:
- **A snapshot** of the complex: vertex and face *slots*, live or not.
- **Features:** cells one dimension down that the edits keep -- feature edges of a surface,
  feature points of curves. See *Features* below.
- **The edits,** in commit order.
- **`metadata`:** free text. The applications store their JSON parameters there, with `route`,
  `file` or `memory` (`ComponentIO::history_metadata`), which is how `tracking` finds an
  application's input files when it is not given them -- and knows that a history recorded on
  the memory route names meshes, not files, and refuses to look for them.
- **`output_vertex_ids`:** for applications whose output numbers vertices its own way.
- **`input_vertex_ids`:** the same for the first state, for a history that starts at a tet
  mesh's tracked surface rather than at input files: the mesh's id of each snapshot vertex
  (`TrackedSurfaceRecorder` fills it). Empty for a history from files.

Edits are described on the complex alone -- vertex and face ids, positions -- never on the
mesh class that did them. A TriMesh and the tracked surface of a TetMesh record in the same
terms.

### Edit kinds

| kind | ids | meaning |
|---|---|---|
| `split_edge` | `v = {v0, v1, new}`; faces in pairs `(f, new_f)` | each face on the edge keeps its `v0` half (`v1` renamed `new` in place); `new_f` is `f` with `v0` renamed `new` |
| `split_face` | `v = {v0, v1, v2, new}`; faces `{f, f1, f2}` | surfaces only. `f`, `f1` and `f2` are the three faces at the new vertex, each the old face with one corner renamed |
| `collapse_edge` | `v = {removed, kept}` | faces with both go; `removed` is renamed `kept` elsewhere; duplicate faces merge into the smallest id; a vertex left without faces is retired |
| `swap_edge` | `v = {v0, v1, a, b}`; faces `{fa, fb}` | surfaces only. Edge `(v0,v1)` becomes `(a,b)`: in `fa` (apex `b`) `v1` becomes `a`, in `fb` (apex `a`) `v0` becomes `b` |
| `move_vertices` | none | only positions change |
| `consolidate` | none | live vertices and faces renumbered by rank |
| `replace_faces` | `v` = corners of added faces; faces = removed, then added | a change no other kind describes; no correspondence; the map cannot follow it |
| `relabel` | `v` = new id per vertex slot; faces = new id per face slot, or empty for rank order | vertices renamed in place (several may become one); faces with a repeated corner go; several faces given one id become one, with the first's corners. The weld, a coordinate change, a reordering. A point keeps its barycentric coordinates |
| `embed` | `v` = corners of the new complex; faces = per new face, its sources (count, then ids), then the features | the complex is replaced by one lying on it (an insertion, an arrangement). A point keeps its place in space |

On curves the rules read the same with segments for faces: a split's face on the edge is the
segment itself, a collapse removes the segment it collapses and merges duplicates.

Every edit carries `moves`: the position, after the edit, of every live vertex it wrote.
Positions that did not change are dropped.

`Replay` (`src/wmtk/history/Replay.hpp`) applies edits with exactly these semantics. After the
k-th edit it holds the recording mesh's surface after its k-th committed operation: the same
ids, corner order and positions. Everything downstream relies on that.

Composition (`History.hpp`):
- **`history::append(h, next)`.** `next` starts exactly where `h` ends. It checks live
  vertices and faces, then appends `next`'s edits.
- **`history::append_embedded(h, next, sources)`.** `next` starts on a complex lying on `h`'s
  last state. It appends an `embed` edit, then `next`'s edits.

### File format

Binary, varints (`History.cpp`). Version 8 is written; version 7, the first released one, is
read too; the earlier ones were development formats and no longer load. A byte after the version
gives N, the corners of a face: 3 for a surface, 2 for curves. Faces carry N ids and features
N - 1. `history::face_size(path)` (or `face_size(bytes)`) reads it, and loading a history as the
other kind throws. When you add to the format, bump `kVersion`, keep loading version 7 and up,
and note in the comment at the top of the file what each version added.

Version 8 adds **low parts** to positions: a position is `pos + lo` in double-double
(`wmtk::dd`, `src/wmtk/utils/dd.hpp`, about 106 bits), the exact position of a vertex the
application has not rounded yet -- tetwild's, simwild's and triwild's after an insertion --
rounded to that precision. `VertexMove::lo`, `History::vertices_lo` for the snapshot; zero, and
not written, for a position that is a double, so a history without them is as large as before.
A split's vertex at the double-double midpoint of its edge is still written as a flag. The
recorders take the low parts from the mesh (`TrackedRecorder::set_low`,
`TetOptimizerMesh::position_low`); a vertex whose low part changes is recorded as moved, as one
whose double changes is. Rounding sweeps outside an operation
(`RationalPositions::round_all_vertices`) record the rounded vertices as a `move_vertices` edit
whose double positions are unchanged, which the maps skip cheaply.

In memory a history is the bytes of its file: `to_bytes()` and `History<N>::from_bytes`, which
the memory route of a component returns and takes. `history::read_history(path)` and
`history::write_history(path, bytes)` move those bytes to and from a file unchanged, as
`io::read_mesh` and `io::write_mesh` do for a mesh; they check only the header, of either kind.
`save` and `load` are the two together.

Loading checks what it reads before using it, so a damaged file throws "is corrupt" instead of
crashing:
- every count is bounded by the bytes left (each item takes at least one);
- the snapshot's faces name live vertices, and its feature edges existing ones;
- each edit's ids name live vertices and faces of the replayed state (`ids_valid`), and the
  ids it creates stay within what the rest of the file could still announce;
- an `embed` has a move for every vertex it brings, corners and feature edge ends alike.

A new edit kind needs its case in `ids_valid`. Tests: `history-load-refuses-damaged-files`,
`history-load-refuses-what-a-map-cannot-follow`, `surface-map-damaged-history`.

### Features

A surface's `features` are its feature edges, curves the map must take onto themselves: label boundaries, UV seams,
tetwild feature curves. They are listed only in the snapshot (or in an `embed`). The edits
carry them by fixed rules, which the recording mesh must follow:
- **Split:** a split feature edge leaves two feature halves.
- **Collapse:** the removed vertex's feature edges go to the survivor; the collapsed edge dies.
- **Swap:** never takes a feature edge.

The map flattens each side of a feature curve separately (`sides_of` in `SurfaceMap.cpp`). A
non-manifold edge -- three or more faces -- separates sides without being declared.

On curves the features are points: the ends and junctions of the input's curves and its input
points (point inputs, and isolated vertices of the curve inputs), and, from the
insertion on, the points the mesh anchors (`TriOptimizerMesh`'s feature point ids). Their rules:
- **Split:** makes none.
- **Collapse:** a removed feature point goes to the survivor.
- **A feature point keeps its vertex alive** with no segment: an input point may lie off every
  curve. A filter that removes its mesh vertex leaves it in the history with no output id.

The map ends its arc-length chains at them (and at every vertex of valence other than two), so
they map onto themselves.

## Recording a TriMesh (surface only)

`src/wmtk/TriMesh.{h,cpp}`. `start_history(position)` snapshots the mesh and returns a
`history::Recorder`. From then on every operation commits an edit at its commit point:
- `split_edge`, `split_face`, `collapse_edge`, `swap_edge`, `smooth_vertex`, and
  `consolidate_mesh`.
- The commit point is just before `release_protect_attributes()`, while the operation still
  holds its locks. Concurrent commits therefore append in a valid serial order (the recorder
  has a mutex).
- The vertices written come from the attribute journal (`append_recorded`); their positions
  come from `position(v)`. It is called inside operations, so it must read through const
  access.

Rules for an application on a TriMesh:
- **Change the surface only through these operations.** Anything else that changes
  connectivity or positions escapes the history.
- **Feature curves:** follow the rules above, and put them in the snapshot's `features`.
  `isotropic_remeshing` does this from `feature_fields`.
- **Number the output file by the history's last state.** Consolidate, then write faces in id
  order with their stored corner order. Then output face ids *are* the history's.

Users: `isotropic_remeshing` (`history_output`, `feature_fields`), `qslim` and
`shortest_edge_collapse` (`history_output`), and the input simplification of tetwild and simwild
(`ShortestEdgeCollapse`).

## Recording a tracked surface on a TetMesh

A tet mesh's tracked surface is a subset of its faces, and faces have no stable ids: a face's
attribute slot is `4 * lowest incident tet + local index`, which moves whenever its tets
change. So the tracked surface gets ids of its own, in
`history::TrackedSurfaceRecorder`, `TrackedRecorder<3>` (`src/wmtk/history/TrackedRecorder.{hpp,cpp}`).

- **Its own ids.** The recorder keeps a surface vertex id per mesh vertex on the surface, and
  surface face ids through its own `Replay`. A mesh renumbering (`consolidate_mesh`) only
  renumbers that table, with no edit.
- **Commits as diffs.** At each commit the mesh reports the tracked faces around the
  operation, before and after, as sorted vertex triples. The recorder takes the difference and
  finds the edit that explains it:
  - **Split:** every face on the edge goes, and its two halves come.
  - **Collapse:** the faces at `removed` are renamed `kept`, faces with both go, and duplicates
    merge. If `kept` was not on the surface, it takes the removed vertex's surface id and the
    edit is a move. If both ends were on the surface and no tracked face held the edge, it is a
    *weld*, which is counted.
  - **Swap:** two faces `(a,b,c)` and `(a,b,d)` become `(a,c,d)` and `(b,c,d)`.
  - **Nothing changed:** a move, if a surface vertex moved.
- **Verified before recorded.** The predicted result must equal the actual faces after.
  Otherwise the change is recorded as it is (`replace_faces`) and counted in `stats().replaced`.
  `stats().unknown` counts faces the recorder had lost track of; it should always be 0.
- **Orientation.** A face keeps the corner order the edits give it. A face only a
  `replace_faces` makes takes `orient_tracked_face`.
- **`resync(faces)`.** Brings the surface in line with the mesh's tracked faces, after a change
  outside the operations, as one `replace_faces`.

`TetMesh` (`src/wmtk/TetMesh.{h,cpp}`) calls the recorder:
- **Start and stop:** `start_surface_history(position)` and `stop_surface_history()`.
- **Capture.** Each operation captures the tracked faces around it once its before-hook and
  screening have passed (`surface_history_before`):
  - split: faces touching `{v1, v2}`;
  - collapse: faces touching `{removed, kept}`;
  - swaps: faces with all three corners among the ring vertices.
- **Commit.** It reports at its commit point (`surface_history_commit`). Hooked:
  `split_edge`, `collapse_edge`, the 3-2 `swap_edge`, the 2-3 `swap_face`, `swap_edge_44`,
  `swap_edge_56`, and `smooth_vertex`.
- **Renumbering and resyncing.** `consolidate_mesh` renumbers the recorder.
  `remove_tets_by_ids` (tetwild's filters) resyncs it.
- **Virtuals for the application:**
  - `is_tracked_face(tid, j)`: which faces are tracked;
  - `orient_tracked_face(f, tets)`: their corner order, given the face's tets. The
    one-argument form looks the tets up; callers that hold only one corner pass them from
    `faces_at_vertex` (see *Locking*);
  - `tracked_feature_edges()`: the curves on the surface.
- **Locking.** An operation holds its seed's one-ring (`{v1, v2} ∪ N(v1) ∪ N(v2)` for an
  edge), and only part of the two-ring: see the note above `try_set_vertex_mutex_two_ring`.
  - Reading the star of a held vertex u is race-free: anything that changes a tet at u must
    hold u.
  - The corners across u's star are two rings out and may not be held. Another thread can be
    rewriting *their* tet lists. So find the star's faces from u's tets alone
    (`TetMesh::faces_at_vertex`: face ids and tets included). Do not use `tuple_from_face`,
    `Tuple::fid` or `tets_of_face`, which read all three corners' lists. The fold check first
    did, and segfaulted now and then at 8 threads.
  - Their positions are safe to read: moving a neighbour of u needs u.
  - Dry runs (screening) return before any hook.

`TetOptimizerMesh` (`src/wmtk/TetOptimizerMesh.{h,cpp}`), the base of tetwild and simwild,
fills these in:
- **`is_tracked_face`:** `m_is_surface_fs`.
- **`orient_tracked_face`:** the input orientation on the face (its id from its lowest tet):
  the sign of the count `m_orientation`, and where the count is 0 -- coincident inputs facing
  opposite ways cancel there -- a tie-break stored with it (`SurfaceTagAttributes::direction()`).
  tetwild sets the tie-break once, after the insertion (`orient_tied_faces()`): a patch of
  count 0 is oriented consistently, then faces as most of the oriented faces at its edges do;
  where two sheets each claim it (the rim of a solid resting on another) it keeps its least
  face's ascending order. The operations carry it as they carry the count, and winding numbers
  do not see it: it is the value -16 of the 5-bit count, which no count reaches, so it takes no
  room. Until 2026-12 a count of 0 meant ascending vertex order, so the faces of such a patch
  faced every which way and flipped again whenever a collapse renamed a corner. That reached the
  history and the fold checks (`tracked_surface_before()`), which counted folds that were not
  there. A mesh that never ran `orient_tied_faces()` (simwild, which orients by its regions)
  still reads ascending order.
- **`tracked_feature_edges`:** tagged feature edges (`m_feature_edge_attribute`) that are edges
  of tracked faces. tetwild's operations keep them by the history's rules: a split halves one,
  a collapse remaps, swaps refuse them.
- **`record_surface_history(metadata)` / `finish_surface_history(input)`.**
  - `finish` resyncs, warning if anything drifted.
  - It checks that the history's feature edges equal the mesh's, warning if not.
  - It fills `output_vertex_ids`, logs the counts, and returns the history, which the
    application saves with `ComponentIO::save_history`.
  - With `input`, it returns the chain from the input files; see the next section.
- **`update_attributes_and_history()`:** `update_attributes()` followed by a resync, so a
  surface re-derived between passes is recorded.

`SimWildMesh` overrides `orient_tracked_face`. Each face points out of the tet whose tag set
comes first, so a sheet between two tag sets is oriented the same way everywhere, from the
tags alone.

## Recording tracked curves on a TriMesh (triwild)

The curve twin of the tet case. A triangle mesh's tracked curves are some of its edges, and
edges have no stable ids either (`3 * lowest incident triangle + local index`), so they get ids
of their own in `history::TrackedCurveRecorder`, `TrackedRecorder<2>`
(`src/wmtk/history/TrackedRecorder.{hpp,cpp}`) -- the same recorder as the tet one: commits as
diffs of the tracked segments around an operation, the edit that explains them found and
verified, a `replace_faces` otherwise.

`TriMesh` (`src/wmtk/TriMesh.{h,cpp}`) calls it, next to its own `commit_history`:
- **Start and stop:** `start_curve_history(position)`, `stop_curve_history()`.
- **Capture and commit:** `curve_history_before(vs)` once an operation's before-hook and dry run
  have passed, `curve_history_commit(kind, v, vs_after)` at its commit point. The tracked edges
  at a vertex are read from that vertex's own triangles (`tracked_edges_around`), which the
  operation holds. Hooked: `split_edge` (`{v1, v2}`, then with the new vertex), `collapse_edge`
  (`{removed, kept}`, then `{kept}`), `swap_edge` (its four vertices; a swap never takes a
  tracked edge), `split_face`, `smooth_vertex`.
- **Renumbering and resyncing.** `consolidate_mesh` renumbers the recorder;
  `remove_tris_by_ids` (the filters) resyncs it. `remove_tris_by_ids` now moves an edge's
  attributes to the surviving triangle's slot when it removes the edge's lowest triangle, as
  `remove_tets_by_ids` does in 3D; before, a tracked edge on the filtered region's boundary read
  whatever that slot last held (`DEBUG_hausdorff` and `write_vtu` read them after the filter).
- **A lone feature point.** A collapse that removes a feature point no segment holds changes no
  segment; the recorder records it all the same, as the collapse or, if the survivor is not on
  the curves, as a move.
- **Virtuals for the application:** `is_tracked_edge(e)` and `tracked_feature_points()`.

`TriOptimizerMesh` (`src/wmtk/TriOptimizerMesh.{h,cpp}`), the base of triwild, fills them in
(`m_is_surface_fs`, and the vertices with a feature point id) and adds
`record_curve_history(metadata, sources)` and `finish_curve_history(input)`, as
`TetOptimizerMesh` does for surfaces: `finish` resyncs, checks the feature points against the
mesh's, fills `output_vertex_ids` (the mesh's vertex ids: after the last consolidation, the
vertex rows of the output mesh, which the file route writes with `io::write_mesh` and the memory
route returns), and returns the chain from the input files, which triwild saves with
`ComponentIO::save_history`: a file on the file route, `report["history"]` on the memory route.

## Recording tracked curves on a TetMesh (tetwild, simwild)

The curve twin of the tracked surface on a TetMesh, and the 3D twin of the TriMesh's curves: the
same recorder, `TrackedCurveRecorder`, fed by the same hooks. A tet edge's attribute slot is
`6 * lowest incident tet + local index`, which moves whenever its tets change, so the tracked
curves get ids of their own there too.

`TetMesh` (`src/wmtk/TetMesh.{h,cpp}`) calls it, next to the surface's:
- **Start and stop:** `start_curve_history(position)`, `stop_curve_history()`; it records beside
  a surface history or alone.
- **Capture and commit:** `curve_history_before(vs)`, `curve_history_commit(kind, v, vs_after)`,
  at the points the surface's are taken. Hooked: `split_edge` (`{v1, v2}`, then with the new
  vertex), `collapse_edge` (`{removed, kept}`, then `{kept}`), the four swaps (the ring's
  vertices; no swap takes a tracked edge, see below) and `smooth_vertex`. `split_face`,
  `split_tet` and `insert_point` have no hooks, and throw while a curve history records, as
  while a surface history does.
- **Locking.** The tracked edges at a vertex v are read from v's own tets alone
  (`tracked_edges_around`): v's fan is sorted, so the first of its tets to hold an edge at v is
  the edge's lowest, whose slot holds its attributes, and `is_tracked_edge(tid, j)` is asked of
  that tet. `Tuple::eid` would read the other end's fan, which another thread may be rewriting
  (`substructure_order_of_vertex` measured that race: 6 runs in 25 threw at 8 threads).
- **Renumbering and resyncing.** `consolidate_mesh` renumbers the recorder;
  `remove_tets_by_ids` (the filters) resyncs it.
- **Virtuals for the application:** `is_tracked_edge(tid, j)` and `tracked_feature_points()`.

`TetOptimizerMesh` fills them in and adds `record_curve_history(metadata)` and
`finish_curve_history(input)`, as `TriOptimizerMesh` does:
- **The tracked curves are the edges tagged `feature`**, the input's feature curves, wherever
  they lie: inside the volume or on the tracked surface. Not the order-2 edges (open boundaries,
  non-manifold edges): they are edges of tracked faces, which the surface history keeps as curves
  (`SurfaceMap` flattens each side of an edge with other than two faces on its own), and their
  tags are re-derived outside the operations (`drop_stale_order2_tags`, simwild's retag). The
  operations keep `feature` tags by the history's rules: a split halves a tagged edge, a collapse
  renames the removed end's and merges duplicates, the swaps refuse to remove one, and a 2-3 swap
  only adds an edge.
- **The feature points** are the anchored vertices that stand for an end or a junction of the
  feature curves (1, or 3 and more, edges tagged `feature`) or for an input point: the vertices
  the input's feature points became (`curves_from_input`'s rule on the files). `anchor_feature_points`
  marks those anchors (`m_curve_feature_point`); an anchor of an order-2 curve alone is not one.
- **Sources** are keyed by position, as the surface's: the mesh is consolidated between the
  insertion and the recording. `set_insertion_curve_sources(placed, position)` inverts the
  insertion's `edge_tiling` (per input segment, the tet edges tiling it) into, per tet edge by
  its ends' positions (`segment_key`), the input segments it tiles; `record_curve_history` finds
  every snapshot segment's sources there (`m_insertion_curve_sources`), and warns about any it
  does not.
- **`finish_curve_history(input)`** refuses a mesh that is not consolidated, resyncs, checks the
  feature points against the mesh's, fills `output_vertex_ids` and returns the chain from the
  input files, which the application saves with `ComponentIO::save_curve_history`: a file on the
  file route, `report["curve_history"]` on the memory route.

tetwild records from the inputs as read, after the first consolidation, beside the surface
history, and finishes after the filter and the last consolidation, as the surface history; its
tagged route starts at the mesh as received. simwild records a 3D surface input's curves the
same way; a `.msh` input, a tagged mesh and a 2D input refuse `curve_history_output`, having no
curve inputs to start from.

**preserve_topology and curves off the surface.** The collapse asks the substructure link
condition only when both ends are on the substructure. Until 2026-11 that gate was
`m_is_on_surface`, set only from tracked faces, so no vertex of a feature curve off the surface
reached the condition, which itself counts feature edges wherever they lie: under
`preserve_topology` two interior curves in each other's tubes welded. The gate now also takes a
vertex with a tagged edge, as 2D takes its curve vertices. On tetwild with a curve 1e-3 off
another (eps 3.5e-3; the `tetwild-curve-history-default-topology` scene, 3 iterations, serial),
under `preserve_topology`: the link condition refused 0 collapses before and 148 after, the
feature curves' Euler characteristics went from [1, 1, 1, 1] to [1, 1, 1] before (two curves
welded into one; with `throw_on_fail` the run threw "Feature-curve topology was not
preserved") and stayed [1, 1, 1, 1] after. Without feature curves off the surface nothing
changes: on `tetwild_features.json` (one interior chain) 0 refusals and 13609 collapses both
ways.

**preserve_topology and input points.** The link condition's points are the anchors: an anchor
is order 3 (`TetOptimizerMesh::substructure_order_of_vertex()`; 2D: order 2, in
`TriOptimizerMesh`), and the gate takes it. So no collapse merges two anchors, or an anchor with
a curve or the surface it is not on. Until 2026-11 an input point off the curves and the surface
was not on the substructure, and a collapse merged it into another input point or a curve's end
in its ball (`input-points-stay-apart-under-preserve-topology`: 4 anchors left 3; 2D
`free-points-stay-apart-under-preserve-topology`). On `tetwild_features.json` and
`triwild_free_points.json` under `preserve_topology` the condition refused 0 collapses before
and after, and the outputs are byte-identical.

**preserve_topology and curve vertices.** A vertex of a curve moves along it only. In 3D
(`TetOptimizerMesh::collapse_leaves_curve()`) the curves are the tagged edges and the order-2
edges of the tracked surface: its boundary, and where three or more of its faces meet, which no
tag need mark. A collapse of a vertex on one goes into a neighbour across a curve edge, or is
refused (`CollapseReject::off_curve`). In 2D (`TriOptimizerMesh::collapse_edge_before()`) the
curves are the tracked edges themselves, and the refusals are counted in `m_off_curve_rejects`.
There the link condition already refused a collapse onto another curve or across a shortcut of
the vertex's own, and a rounded curve vertex never collapsed off every curve: what is new is an
unrounded one doing so.
Into any other vertex the curve would be rerouted through it. The envelope allows that, and so
do the tubes, which only ask that the rerouted edges stay within eps of the curve. But the
history then cannot say where the curve's points went: every sheet at the curve has its own
idea. Until 2026-12 such collapses were made, and the map's sides of the curve disagreed (see
the slide under *The map*). A junction may still collapse along one of its curves. Without
`preserve_topology` nothing changes.

## From the input files: the chain

The tet histories, and isotropic's, start at the input files as read, so that a user's
triangle id is a triangle of their own file. The stages before the mesh go into one history:
- **Read and weld.** `io::read_triangle_mesh(paths, ..., ReadProvenance*)` returns the
  meshes as read, concatenated, and the vertex and face each vertex and face became; the
  cleaning fills it (`clean_triangle_mesh`), so `ComponentIO::triangles` gives the same of the
  meshes a memory call is given. The snapshot is the raw meshes,
  followed by a `relabel` to the welded mesh. isotropic maps its feature edges onto raw
  vertices, and the relabel carries them over.
- **Simplify.** The simplifier is a TriMesh. Record it with `start_history` from the welded
  mesh, then `history::append` (tetwild, simwild's `EmbedSurface::simplify_surface`). Its
  consolidation makes the ids the arrangement's triangle ids.
- **Insert.** `utils::embed_triangles_in_tets` can return, per facet, the input triangles it
  lies on (`EmbedTrianglesProvenance::want_face_triangles`).
  - **Exact sources.** A facet's sources are the triangles of its coplanar group that it
    overlaps with positive area: a separating-axis test in the group's plane, in doubles where
    a margin decides, in rationals otherwise.
  - **Pitfall: coplanar groups are not cut along their internal edges.** A UV sphere's quads
    are two coplanar triangles, and a facet can lie across both. The centroid test alone
    missed this.
  - **Matching facets to tracked faces.** The applications key each facet's sources by its
    corners' positions, sorted (`TetOptimizerMesh::PositionKey`). The tet mesh's `m_posf` is
    the rounding of the same rationals, bit for bit, so `record_surface_history` finds every
    snapshot face's sources there (`m_insertion_sources`), and warns about any it does not.
  - **The saved chain.** `finish_surface_history(&input_history)` appends an `embed` onto
    the tet history's first state, then the tet edits.
- **simwild's surface route.** `EmbedSurface` records per-file read and weld, the transform,
  the split into components and the concatenation as one `relabel` with an explicit face map,
  then the optional simplification, then the embedding. simwild also writes the tet mesh the
  history starts from as `<output>_history_input.msh`.
- **triwild's curves** (`history::curves_from_input`, `src/wmtk/history/InputHistory.hpp`):
  - **Read and weld.** `io::read_edge_mesh(..., ReadProvenance*)` -- the same struct, its cells
    segments, filled by `clean_edge_mesh` -- gives each file's vertices and segments as written
    and where each went, a duplicate segment to the one it duplicates;
    `utils::read_input_curves` concatenates them as it concatenates the network, and triwild
    appends the point files' vertices. The snapshot is the files as read, then a `relabel` with
    an explicit segment map (duplicates onto one).
  - **Simplify.** `utils::simplify_segments` reports its collapses as history edits on the
    welded network's rows, and which vertices survive its compaction. The collapse rule keeps
    the smaller of two duplicate segments where the simplification keeps the one it did not
    move -- the same set, other ids -- so a last `relabel` onto the compacted rows matches
    segments by their vertices.
  - **Insert.** `utils::embed_segments` already gives each arrangement edge the input segments
    it tiles (`E_out_sources`). The mesh's vertices are the arrangement's rows, so triwild keys
    them by vertex pair (`TriOptimizerMesh::CurveSources`); `finish_curve_history` appends the
    `embed`, then the mesh's edits.
- **tetwild's and simwild's feature curves** (`history::curves_from_features`, which calls
  `curves_from_input(..., keep_z = true)`):
  - **Read.** `utils::read_feature_inputs(..., ReadProvenance*)` gives the curve inputs'
    vertices and segments, concatenated in input order, then the point inputs' vertices,
    as triwild appends its points, and where each went: the curves are welded by exact position,
    in one input and across inputs, with no tolerance, as the insertion places them and as the
    anchors' reference (`InputCurves`) merges them. The ends of two curves that touch are then one
    input vertex, which the joined curve passes, as the mesh has it. Until 2026-11 they were two
    input vertices, two feature points on one output vertex, and the input's curves had a
    component more than the output's: tetwild's end-of-run check counted a topology change, and
    under `preserve_topology` with `throw_on_fail` threw. The insertion is unchanged by the weld:
    the same vertices, bit for bit, as `insertion-of-welded-curves-is-the-same` checks.
  - **No simplification.** The history goes from the weld to the insertion's `embed`.
  - **Insert.** The insertion's `edge_tiling`, inverted and keyed by position
    (`TetOptimizerMesh::set_insertion_curve_sources`); `finish_curve_history` appends the
    `embed`, then the mesh's edits.

| application | history starts at | ends at | output point |
|---|---|---|---|
| `isotropic_remeshing`, `qslim`, `shortest_edge_collapse` | the input file as read | the output file | output triangle + barycentrics |
| `tetwild` | the input files as read | the tracked faces of `<output>_final.msh` (after any filter) | three tet vertex ids + barycentrics |
| `simwild`, `.msh` input | the tag interfaces of `<output>_history_input.msh` (input points: three of its vertex ids + barycentrics) | the tag interfaces of `<output>.msh` | three tet vertex ids + barycentrics |
| `simwild`, surface input | the input files as read | the tag interfaces of `<output>.msh` | three tet vertex ids + barycentrics |
| `triwild` | the input curve files (and point files) as read | the tracked edges of `<output>.msh` (after any filter) | two mesh vertex ids + barycentrics |
| `tetwild`, `curve_history_output` | the curve inputs (and point inputs) as read; a tagged mesh input: its feature curves as received | the edges tagged `feature` of `<output>_final.msh` (after any filter) | two tet vertex ids + barycentrics |
| `simwild`, surface input, `curve_history_output` | the curve inputs (and point inputs) as read | the edges tagged `feature` of `<output>.msh` | two tet vertex ids + barycentrics |

## The map: the `tracking` component

`components/tracking/wmtk/components/tracking/`:
- **`SurfaceMap`.** Built from a history alone. It replays the edits and keeps a *step* per
  edit:
  - **Splits:** exact affine maps of the new faces onto the old.
  - **Collapses and swaps:** a joint flattening of the patch before and after on a shared
    outline (Liu et al. 2021).
    - Tutte embeddings on the unit circle start it, the outline spaced by 3D length.
    - SLIM (`slim2d.cpp`, Rabinovich et al. 2017) lowers the distortion of both patches at
      once. They share the outline's vertices as unknowns, so the boundaries match by
      construction. Its line search keeps every triangle positive by exact `orient2d`.
    - A scaffold (Jiang et al. 2017) keeps the outline a simple polygon (`Scaffold`):
      - `box`, the default, as in the paper. The region between the outline and a box three
        times the patch, triangulated anew before every SLIM iteration, each triangle resting
        in its current shape. `box_scaffold` (`scaffold2d.cpp`) is a constrained Delaunay
        triangulation from VolumeRemesher's 2D arrangement (`vr2d::build_arrangement`: Delaunay,
        then the outline's edges forced in by flips). Nothing crosses, so it adds only corners;
        the outside is a flood fill from them that never crosses the outline.
      - `ring`: one band of triangles out to a fixed copy of the outline, resting in its first
        shape. It pulls the outline back and caps how far it stretches; renders of local maps
        made that plain (a long thin patch: distortion 44 with the ring, 4.0 with the box).
      - Measured 2026-10-22, box against ring:
        - the map takes about 2.4 times as long to build (101168: 21.6 against 9.0 s);
        - local maps with energy above 8 (twice an isometry's) drop by more than half;
        - mean drift is 25% lower on 101168;
        - texture symmetric Dirichlet is 8–22% lower.
      - Do not use `utils::embed_segments` for this. It meshes a background grid and computes
        rational coordinates, and was 100 times slower.
    - Feature curves split a patch into sides, each flattened on its own.
    - Curves that end inside a patch are cut into wedges.
    - A patch is oriented before it is flattened. A face facing against its neighbours, across
      an edge the patch keeps whole, is laid out turned over, its corners 0 and 1 swapped in
      `Face::sub`. tetwild left such faces where coincident inputs face opposite ways, until its
      tie-break (see `orient_tracked_face` above); the turn stays for any history that has
      them. Until 2026-12 those patches were not disks: they were
      relabelled, counted in `not_a_disk`, and their points jumped by up to an edge. That gave
      593 warnings on the offsetting pyramid (a tetwild run, relative eps 1e-3,
      `preserve_topology`).
    - Where a vertex is removed on the outline, the after face is split virtually, so both
      sides keep their area.
    - A collapse that also moves its survivor -- to the middle of the edge, as
      `shortest_edge_collapse`, `isotropic_remeshing` and TetWild's simplification do -- is two
      steps when the survivor is on a curve: the move, mapped as a vertex move (`flatten`, below,
      whatever `Smoothing` says), then the collapse onto the survivor where it now is. The
      survivor slides along the curve and the points stay. With `removed_star`, every survivor
      that moves takes the two steps: the patch does not hold all of its faces.
      - Until 2026-12 it was one step. The survivor was the same corner of the outline before and
        after, wherever it went, and the points beside it rode along. A flat plate simplified by
        tetwild (3,500 faces, relative eps 1e-3) drifted by up to 168 eps, half of its points by
        more than 70; now by 3.
      - A survivor on more than one curve, or whose sides are not disks, still moves in one step.
      - It costs 1-2% of the time to build the map.
    - A vertex of one curve collapsed into a vertex off every curve slides along the curve, as
      a moved vertex does. The survivor takes its place on every side of the curve, and each
      side gets a virtual vertex at the two places, measured from the same end. The curve's
      points keep their place along it, the same on every side.
      - Until 2026-12, the sides without the survivor kept their layouts, so their points rode
        with the vertex, up to an edge.
      - On the offsetting pyramid (a vertex where two sheets cross, collapsed into one of them)
        that left 41 output points more than three edge lengths from their preimages.
      - Under `preserve_topology` the applications no longer make such a collapse (see
        *preserve_topology and curve vertices*); the slide is for histories without it.
  - **Vertex moves** (smoothing), by `Smoothing`:
    - `flatten`, the default: the vertex's star before and after, flattened jointly per side,
      so points stay where they were on the surface. A curve vertex slides along the curve by
      arc length.
    - `barycentric`: points keep their face and barycentric coordinates and ride along with
      the vertex. The paper does this.

    Measured 2026-10-22, flatten against barycentric:
    - Barycentric builds the map 1.3–3× faster (101168: 9.0 against 3.4 s; the bunny through
      isotropic remeshing: 5.7 against 2.8 s).
    - Points drift about 3× further: 0.26 against 0.09 edge lengths on the bunny.
    - Transferred textures suffer most. On the remeshed bunny, symmetric Dirichlet 232 against
      10.6 (the input's 4.1) and 266 flipped triangles against 83; through tetwild, 68 against
      5.2.
    - The time saved is at most a few percent of a tetwild run. So flatten stays the default.
    - A tangent-plane projection with a flatten fallback kept flatten's quality at half its
      cost, but saved only 1–8% of a whole tetwild run, and was not worth its complexity.
  - **`relabel`:** a renumbering.
  - **`embed`:** location in space among the sources. Between steps a point's coordinates are
    homogeneous: a split leaves their sum at t0 or t1, and they are scaled to 1 only at the end.
    The embed scales them before placing the point in space. Until 2026-12 it did not, so a
    point landed at that sum times its place, measured from the origin, clamped onto the
    nearest face: 0.4 m off on the offsetting pyramid.
  - **`replace_faces`:** faces with nowhere to go.
- **Warnings.** `build_warnings()`, and the `MapWarnings` a `to_input` / `to_output` call fills
  when given one, say where the map is not a bijection. A call's warnings are its own: mapping
  never writes to the map, so several threads may map through one at once:
  - `not_a_disk`: a patch that cannot be flattened, mapped by relabelling -- or a side a
    collapse removes whole, whose points then have no image;
  - `flat_triangle`;
  - `inverted`: a local map with a non-positive triangle;
  - `merged_faces`: two faces became one;
  - `unlocated`: a point outside every face of its patch;
  - `replaced`: faces of a `replace_faces`.

  `folded_cells()` counts local maps between patches folded over in 3D. They are still
  bijections, but stretched.
- **`Tracking`.** The user-facing wrapper: input points by file triangles or by
  `input_vertex_ids` triplets; output points by triangles or by `output_vertex_ids` triplets.
- **`CurveMap` and `CurveTracking`** (`CurveMap.{hpp,cpp}`, `tracking.hpp`): the same for
  curves, where a joint flattening is exact. Each operation's segments before and after are
  split into chains between *anchors* -- vertices it leaves where they were, junctions, ends,
  feature points -- and each chain before is paired with the chain after between the same two
  anchors (the removed vertex named as the survivor). The local map takes one onto the other
  by normalised arc length: monotone, so a bijection, with constant stretch along the chain.
  Splits, collapses and smoothing (`Smoothing::flatten`; `barycentric` keeps coordinates) are
  all mapped so. Chains with no partner -- the topology changed -- map by relabelling where the
  segment still exists. An `embed` maps each segment before onto the segments after lying on
  it, end to end, as a chain by the same arc length -- on collinear pieces, exactly where a
  point is in space -- and by projection where those pieces do not form a path; a `relabel`
  by renumbering, flipping coordinates for a duplicate given reversed. Warnings
  (`CurveMapWarnings`): `topology` (also a collapse along no segment, a weld), `merged_segments`,
  `overlapping` (input segments that overlap), `unlocated`, `replaced`. `feature_points()`
  follows each input feature point's vertex through collapses, relabels and (by position)
  embeds to the output vertex it became.
  - **A junction, an end or a feature point collapsed onto a plain curve vertex** moves there:
    the survivor ends no chain before the collapse, so the chain the collapsed segment was on
    runs on through it. A junction sliding along a branch, and a curve's end eroding onto its
    neighbour, map as the shortening they are, without a warning; a collapse of two junctions,
    or one along no segment (a weld), is a topology change.
  - **A chain a collapse contracted** has no partner either, and holds the collapsed segment,
    whose corners are one now, the survivor: two anchors collapsed into one shrink the segment
    between them to the survivor, and a loop of three segments closed merges the other two into
    the third. By relabelling the collapsed segment had no image (in triwild's tests at default
    topology, with a curve within the envelope of another, up to one input point in a hundred),
    so the chain maps by arc length onto what it became: the third segment, or the survivor -- a
    chain of no length on a segment there, where every point goes. Forward only: what it became
    maps back as it did.
  - **Segments shorter than a double tells.** The arrangement can set two vertices apart by
    less than their rounding (11502: two such segments grew to 0.09 when a junction collapsed
    there). With the history's low parts their distance is measured in double-double, and a
    chain's starts and total are double-doubles (`Chain::start`, `total`), so such a segment has
    its own stretch of the chain and its points keep their place along it. A segment of no
    length even so -- a history without low parts, or vertices exactly equal -- counts for a
    billionth of its chain's mean segment (all alike if the chain has no length), and the map
    stays one to one at the cost of a billionth of their length. The embed maps a point of a
    segment of the input onto the segment of the arrangement whose projection onto it holds
    the point, the inverse of the map back, which projects onto the input's segment.
  - **An operation that slides a junction, welds or folds a chain** can map by nearest point
    instead, as an option: see "Inputs that lie on themselves" below.
  - **Mapping points** moves, per step, only the points on that step's segments (an index from
    segment to points), so it costs little more than the steps that touch them: 0.37 s for
    19,804 points through 520k edits.
- **`transfer_fields` / `surface_io`.** Fields of a gmsh input carried onto the output.
  - The files are read and written through `io::read_mesh` / `io::write_mesh`, so they are
    what `wm.read_mesh` reads and `wm.write_mesh` writes, and a plain gmsh `$ElementData`
    field is carried too. A field is a triangle attribute of the `MeshData`: per face, or,
    for `uv` and `normal` (`is_corner_field`, the fields `io::read_mesh` reads per corner),
    three values per corner, corner after corner (`uv`: six columns). A face field keeps its
    type and column labels.
  - Faces take their centroid's value; corners are evaluated just inside their face.
  - Every output face also gets `input_face` (Int64), the input face it maps to, -1 for none.
  - `add_surface` / `write_surface_into_msh` write the result onto a copy of a tet mesh
    (`tet_mesh` / `output_tet_mesh`): its vertices are the tet mesh's by `output_vertex_ids`
    (`output_rows`), a tracked face already in the triangle block (a face tag, simwild's or
    tetwild's) takes the fields on its row, and any other is a row added after them.
- **The app** (`app.cpp`, spec `tracking_spec.json`; `tracking.hpp` declares it):
  - `info`: what the map holds, its warnings, the output centroids' round trip -- for curves,
    the output segments' midpoints' -- and how far they lie from their preimages (`drift`):
    the mean, the 99th percentile and the largest, in mean output edge (segment) lengths
    (`lengths`, `mean_length`), in the input's bounding-box diagonal (`diagonals`, `diagonal`)
    and in the recording's envelope (`eps`, `envelope_eps`: `eps`, or `eps_rel` of the
    diagonal, from the parameters the history saved). `large` -- warned about -- when the
    largest is over 10 output lengths and 1% of the diagonal: a local map slides a point within
    the patch it replaced, well under 10 lengths, and a coarse output is not held to its own few
    edges. eps alone is no yardstick: on 219409, whose segments are 60 eps long, points slide
    112 eps and under 2 segment lengths;
  - `transfer` (surfaces): fields onto the output;
  - `map`: user points;
  - `map_curves` (surfaces): user polylines. Every local map is piecewise linear, so a segment's
    image is a polyline: `SurfaceMap::curves_to_output` cuts it at each local map's edges with
    `walk_segment` (`segment_walk.{hpp,cpp}`), first at the pieces of a face a virtual vertex
    split. Ends land as points do, sharing `map()`'s code, so a curve's image agrees with the
    point map. Nothing is straightened: curves grow with the bends of the map, about linearly in
    the edits. A segment with no image breaks the curve into parts
    (`MapWarnings::broken_segments`). Files:
    - `points`: one segment per line, `curve face a0 a1 a2 b0 b1 b2`, a curve's segments in
      order, end to end;
    - `output_points`: `curve part face a0 a1 a2 b0 b1 b2`. The coordinates are homogeneous:
      divide each end by the sum of its three numbers (they are not divided here, as dividing
      would round them);
    - `<file>.tail`, beside either: further terms of segment ends, one line `row end n t...`
      per end that has them, adding n terms of three numbers each to end `end` (0 or 1) of the
      segment on line `row` (from 0). See *Precision* below;
  - `features` (curves): the input's feature points and the output vertices they became.

  The file says whether it holds a surface or curves (`history::face_size`); the app picks.

  Without `input`, `transfer` reads the input files from the history's metadata.

  On the memory route (`tracking(options, meshes)`) `history` is the bytes of a history,
  never a file name; `info`, `transfer`, `features` and `volume` run, `map`, `map_curves` and
  `map_volume` are refused. `transfer` needs `input`, a key of `meshes`, and returns the output
  surface as `mesh` (`mesh_from_surface`), and with `tet_mesh`, another key, that mesh with the
  fields as `tet_mesh` (`add_surface`).

### Precision

Mapping points and curves uses no tolerance that moves a point: no snapping onto edges or
corners, no "small enough to ignore". Only how precisely a value is computed and stored adapts.

- **Three precisions, with error bounds.** Values are carried as doubles, as double-doubles
  (about 106 bits) or exactly (`dyadic.hpp`: a GMP integer times a power of two; nothing here
  divides, so every value is exact this way). A sign -- which side of an edge, where a segment
  leaves a face -- is taken from the cheapest precision whose error bound decides it. A segment
  is traced in double-doubles first and again exactly if one of its signs cannot be told.
- **Homogeneous coordinates.** Curve points are not divided by their coordinate sum; they are
  scaled by powers of two, which is exact. Consumers divide.
- **Further terms.** A point is a sum of doubles (`SurfaceSegment::bary` plus `tail`; `lo` for
  `SurfacePoint`), with as many terms as it needs. Each step keeps a curve point's error below
  2^-20 of the shortest piece it ends and of its distance to the nearest other curve in the face,
  and below 2^-44 absolute, so no piece turns over, vanishes or swaps with a neighbour. Between
  steps a point is carried as a double-double.
- **Certified (`certify`, default on; off for histories with an embed).** Every mapped point,
  and every node of a mapped curve, is mapped back and compared exactly with where it started:
  it must return to within `source_accuracy` (default 2^-50) of the starting mesh's
  bounding-box diagonal. One that does
  not is computed again with a smaller share of the accuracy, for up to six rounds; one still
  off counts as `MapWarnings::imprecise`. The estimate of how precisely to keep a point is right
  on the local maps it went through but not on their neighbours (a curve along an edge has another
  face on its other side, mapped otherwise), which is why it is checked.
  A history with an embed -- every tetwild and simwild history -- is not certified: an embed
  maps through space, a bijection only as far as the faces before and after it are coplanar,
  and the retries through one have not been checked, so there `certify` is ignored and
  `imprecise` is always 0.
- **Across a split edge** a point maps by the edge's parameters alone, exactly, so both faces of
  the edge give it the same terms; a corner is always (1, 0, 0). The parameter of the new vertex
  along the edge is computed in double-double from the positions with their low parts.
- **Positions in double-double.** An insertion's vertices are exact rationals; rounded to
  doubles, a face of the arrangement 1e-18 wide has no area, and the embed could not place a
  point on it: output -> input -> output came back off by up to 2% of the diagonal on a cube
  without `lattice_jitter`. The history holds low parts (see *File format*), and the embed
  places points in double-double: the point in space from its coordinates and the corners with
  their low parts, then its coordinates on the faces lying on it. A candidate is tried in
  double-double in the order the doubles rank it, faces with no area in doubles right after the
  best, and the first that holds the point takes it. Both ways the point is projected along
  the normal of the input's triangle, so the map onto the faces lying on a triangle is the
  exact inverse of the map back even where they are coplanar with it only up to rounding (the
  noisy cube of `tetwild-precision-table`, with its edges as a curve, lost 9 points to that).
  The point leaves the embed with its low part (`SurfacePoint::lo`). Surface curves crossing
  an embed likewise walk in double-double along the input triangle's normal using exact
  double-double `orient2d` predicates (`src/wmtk/utils/predicates.{hpp,cpp}`), preserving 1e-18
  slivers and oppositely-oriented cut faces and carrying low parts in `SurfaceSegment::tail`.
- **What double-double does not change.** The local maps' layouts, Tutte and SLIM, are in
  doubles: a face 1e-18 wide still gets a full share of its layout at the start, and SLIM gives
  it no weight. The map stays a bijection, but stretches by up to 1e8 or more there: on the
  cube without jitter the worst round trip is 1.8e-8 of the diagonal (every other case of the
  table: 3e-16): each way keeps a point to its estimate of the map's conditioning, and such a
  stretch multiplies the error left in the other way (a tetwild history is not certified, see
  *Certified* above). Faces thinner than about 1e-32 of their patch are no better in double-double than
  1e-18 ones are in doubles.

Measured on 42 Thingi10K models and the bunny, isotropic remeshing, both directions (the
`correctness.py` checks of the BijectiveRemesh scripts: every input edge mapped as a curve, plane
sections, random points): no curve images touching where they should not, no joint between
consecutive segments that is not bitwise equal, no change in the order in which plane sections
cross, vertex order around every vertex kept (180,318 stars); point round trips within 1.8e-15 and
curve round trips within 2.7e-15 of the diagonal. Mapping curves costs about 2.2 times what it
costs with the estimate alone (`certify: false`); the estimate alone cost 2.8 times what an
earlier version with snapping did.

## Volumes

A tet mesh's tracked surface splits its volume into regions, and the surface history maps only
the surface. With `volume_history_output` (and `history_output`, which it follows), tetwild and
simwild in 3D also record the volume around it, and the `tracking` component maps each region
onto itself -- a point inside stays inside -- between the tet mesh the history starts from and
the one it ends at.

- **Where it starts and ends.**
  - simwild: regions are the tets with the same tags. From `<output>_history_input.msh` to
    `<output>.msh`; on the memory route the output meshes `history_input` and `mesh`.
  - tetwild: one region, the tracked surface kept on itself. From `<output>_history_input.msh`
    to `<output>_history_output.msh`, the whole mesh before the filter; on the memory route the
    output meshes `history_input` and `history_output`. `<output>_final.msh` (`mesh`) is the
    part the filter keeps: a point of the part dropped has no tet there.
  - Refused: without `history_output`; with `coarsen_pass` and `coarsen_local_smoothing_passes`
    above 0, whose collapses smooth a ball of vertices the history does not see; simwild in 2D.
- **The history** (`history::VolumeHistory`, `src/wmtk/history/VolumeHistory.{hpp,cpp}`). One
  edit per operation that changed the tracked surface -- collapse, the four swaps, smoothing --
  with the tets around it before and after, their regions (sets of tags), their vertices'
  positions and surface vertices, and the range of surface edits it made. Every other operation
  leaves each region where it is in space, and needs no record.
  - **Recording.** `TetMesh::start_volume_history(position)` (`TetOptimizerMesh`'s
    `record_volume_history`) starts a `history::VolumeRecorder` next to the surface's. Each
    operation captures the tets at its vertices before it changes the mesh and at its commit
    point, and commits them with the surface edits its surface commit returned; one that made
    none is dropped. Commits may come from several threads. Vertices get ids of their own,
    which a consolidation does not change, so a position is written again only when it moved,
    and a collapse's tets after are derived from its tets before.
  - **Finishing.** `finish_volume_history(tag_names)` returns the bytes of the file, which
    `ComponentIO::save_volume_history` writes on the file route and returns as
    `report["volume_history"]` on the memory route. simwild names the tags as its mesh files
    label them (`io::collect_tags`), so a tet's groups give its region.
  - **The file.** `"WMTKVOLH"`, version 4 (versions 2 and 3 are read too), in the varints and
    doubles of `BinaryIO.hpp` (the layout is in `VolumeHistory.cpp`), with the key of its
    surface history: its number of edits and a hash of them (`surface_key`), which the map
    checks. `read_history` and `write_history` take it as they take a surface's
    (`is_volume_history`); `to_bytes()` / `from_bytes()`, `save()` / `load()`. A damaged file
    throws: every edit is checked as read.
  - **Exact positions.** tetwild's and simwild's vertices not rounded yet after the insertion
    have exact rational positions, and their tets are positive there, not always at the
    doubles. The recorder keeps a vertex's exact position where it is not its double
    (`VolumeEdit::exact`, and `moved_exact` for a move), written again only when it changes.
    The file stores it in 106 bits -- the double and a low part, 24 bytes more, as a surface
    history's positions are (version 3 has these only) -- wherever that keeps every tet the
    vertex is in turned as its exact position turns it, and as rationals elsewhere
    (`round_exact_to_dd`; one vertex in twelve tetwild runs needed them). A loaded edit also
    has the low parts (`VolumeEdit::positions_lo`, `moved_lo`); an edit put together in memory
    may give low parts alone. The map then locates points in that operation's tets exactly and
    places them at the exact positions, rounded once, so its tets do not overlap there
    (`inverted_ops` counts only what is flat or turned over exactly).
- **The map** (`VolumeMap`, `VolumeMap.{hpp,cpp}`, with `volume_complex` and
  `volume_geometry`). Per operation and region, pairs of patches, before and after, each
  embedded star-shaped -- its real geometry when it is, else a fallback (`spherical`, then a
  convex `bowl` or `convex` realization) -- and a point carried along the ray from one centre
  to the boundary, across by the boundary map (the identity on the faces the operation keeps,
  the surface map's local map, `CollapsePatch::removed_star`, on the tracked faces it changes)
  and back in from the other centre, as far in as it was. Both sides of the surface use the
  same surface map, so they agree on it. The kinds of pair (`op_kinds`):
  - collapses: `small` (a side alone), `single` (both ends' stars), `vanishing side` (a side
    whose tets all hold the survivor), `interior j->i` and `move i` (a surface vertex collapsed
    into one off the surface, mapped the other way round), and through a decomposition where a
    side has a chord (`split`, `refined-a`, `unsplit`: the chord split at a virtual vertex, the
    collapse, the virtual vertex collapsed back) -- with one region all round, the whole
    collapse goes through it;
  - swaps: `swap side`, and `swap split` (a 3-2 flip on the surface as an exact split and a
    collapse);
  - moves: `move`, one embedding for both sides;
  - `volume only`: where no pair keeps the surface -- the boundary of an open sheet, a weld --
    one pair over the whole operation keeps the volume a bijection, and the surface is not kept
    there (`surface_not_kept`); a point may then change region, and is in its new one from then
    on.
  - **Exact where doubles cannot tell.** A patch is embedded on its real geometry at the
    history's exact positions (`StarPatch::make` with them): its tets' orientation and the
    faces its centre sees are decided there, and its centre may be a point no double is (the
    interior apex, or a point off a boundary apex at 2^-200 of the patch; `place_centre`).
    A real patch whose kernel is too thin for the LP is kept, not replaced by a fallback. Two
    real patches take one centre where one sees both (`common_centre`: the LP's, either's, or
    a vertex of the operation -- the survivor of a collapse sees every face of both stars), so
    the map is the identity on the cones over the faces they share and keeps volume there,
    however thin a tet. A pair is evaluated in doubles only where both patches are at doubles,
    their centres are doubles and every tet and cone is at least 2^-20 thick
    (`StarPatch::conditioning`), and the doubles place the point (an exit on a face, a tet that
    holds it); else exactly -- the point at its patch's exact positions, its exit, the crossing
    and the tet it lands in, rounded once (`RadialPair::doubles`, `VolumeMapStats::exact_pairs`).
    A decomposition's virtual vertices and a swap's split point are at their exact midpoints.
    Points go from one operation to the next exactly: placed at the exact positions by their
    coordinates, and located exactly in the next -- in doubles first, where a bound on their
    rounding shows which tet holds the point and its coordinates to 2^-51, then in bounded
    double-double (106 bits, `volume_dd.hpp`, `dd_where` and `dd_step` for points carried past
    doubles: `VolumeMapStats::dd_steps`, `exact_steps`, `exact_locates`), else in rationals.
  - **Points stored to their source** (`VolumeMapOptions::certify`, on; `source_accuracy`,
    2^-50 of the diagonal of the operations' box). Each mapped point is mapped back and must
    return to the point it started as; one that does not is mapped again with exact
    coordinates through every local map -- the radial maps, splits, the atlas, the surface
    map's cells and a decomposition's face renamings in rationals -- rounded to K doubles
    between maps (never in space: the coordinates in the tet, so the point stays in it and in
    its region), and stored with K - 1 further terms (`VolumePoint::tail`), K raised until it
    returns, at most 9. A point given with terms is mapped with all of them, more than 8 too,
    so it comes back the same way. A point carried so that is in a tet of another region of an
    operation (across a face between regions) is in the tet of its own it is out of by no more
    than its representation can be off -- its last placement's rounding, its last term's, or
    half a unit in the last place of its doubles -- and nowhere else: out of all of an
    operation's tets, it is out of the operation; never by a fixed tolerance. A point given as
    doubles that no tet at the exact positions holds is located among the tets at the doubles
    (a point of the mesh as
    its file has it) and taken at the same coordinates in the exact tet.
    On the coarse tetwild run 62 of 3,000 points get one term, and every point comes back to
    1e-15; on simwild's two spheres 231 of 2,000. With `certify` off, each point is mapped
    once, at the precision it is given at, and not mapped back (`tailed` 0); on the unit tests'
    random operations certifying costs 3.3 times mapping once. Both options are the app's
    `certify` and `source_accuracy` for `volume`, `map_volume` and `map_volume_surfaces`, and
    keyword arguments of `wm.VolumeTracking` and its `load`.
  - **The exact collapse atlas** (`VolumeMapOptions::collapse_atlas`: `never`, the default;
    `fallback`, where the radial map on a side's real geometry cannot; `first`).
    `volume_atlas.{hpp,cpp}`: the paper's construction for a collapse -- a common domain from
    a planar layout lifted to 3D -- made exact (Tutte and the lift in rationals, every
    optimization step certified), with the flattened face laid out as the surface map's cell
    lays out the umbrella, so the tracked faces map as the surface map maps them. Its energy is
    AMIPS plus a volume term, r + 1/r - 2 for r a tet's share of the domain's volume over its
    share of the patch's (`Options::volume_weight`), on rest shapes from the exact positions'
    differences, so a sliver gets a thin piece of the domain. On six tetwild histories,
    `fallback` lowers conformal p99 a little on two (1.73 to 1.26, 2.28 to 1.49) and leaves the
    others; `first` maps more distortedly than the real-geometry radial maps (p99 4.5 to 115
    against 1.1 to 25), so neither is the default.
  - **Surfaces** (`VolumeMap::surfaces_to_output` / `surfaces_to_input`, `VolumeTracking`'s
    the same, the app's `map_volume_surfaces`; `VolumeSurfaceMesh`: vertices as `VolumePoint`s
    with their further terms, triangles each of a sheet and a region). Planes, sheets meeting
    along curves, the boundaries of organs or materials go through the volume exactly. Each
    operation's map is piecewise affine -- on its tets; on a radial pair's cones from its centre
    over its faces and over the pieces of the surface map's cells on a face it maps by them (the
    cells' corners taken exactly as summing to one, `canonical_corner`, so the cell maps are
    affine, no division); on a split's pieces (where one of the split simplex's corners has the
    least coordinate); on an atlas pair's tets meeting the preimages of its tets on the other
    side; on the tets after -- and the surfaces are cut, as convex planar polygons, into those
    pieces in exact arithmetic (Sutherland-Hodgman on exact signs, a double filter first; a
    polygon lying in a cutting plane goes to the side one infinitesimal shift of it does, the
    same shift for every plane), and mapped by mapping their corners with the exact point map.
    So every point of the output is the image of the point it came from, as `to_output` takes
    it. Only what moves is cut: where the operation's radial pairs are on the history's own
    positions with one centre (the identity on the cones over the faces they keep), a polygon
    meeting none of the moving cones is left whole. Watertight: vertices of one
    exact point are one vertex (by an exact hash), and a vertex that lands inside an edge of
    another polygon -- a neighbour's cut on a shared edge, a seam between sheets -- goes into
    that edge, exactly, so no polygon has a corner inside another's edge. Cones directly: where
    every pair of an operation is a real radial pair on the history's own exact positions, with
    patches that do not overlap, its map is affine on each cone from the centre over a cell of
    the patch and the identity on the cones over the faces it keeps, whatever the tets inside;
    polygons are then cut against the moving cones only (their union taken as one star-shaped
    region, so no polygon outside is cut by a plane between two cones), not against the tets
    before and after. Merged back: after each operation, neighbouring polygons of one sheet and
    region that are coplanar and whose union is convex are fused, exactly (Hertel-Mehlhorn), and
    a corner on a straight edge that no other polygon holds is dropped. Going to the output only
    polygons of one affine piece are fused -- each polygon carries the piece it lies in
    (`affine_tag`), and keeps it where the operation left all its corners in place -- so every
    output polygon still lies in one piece of every map it went through; going back, coplanar
    neighbours are fused whatever their pieces, which undoes the bends. Bounded: a vertex an
    operation made or moved whose rationals grow past 20 limbs (`kLimbs`) is rounded in its
    tet's barycentric coordinates (in a canonical order: the same in every tet it is in, a zero
    kept zero, so it stays on the faces it is on), never an untouched one. Polygons holding such
    a vertex are first triangulated on the exact points, and a rounding is accepted only into a
    point no other vertex holds, keeping every triangle around it turned as before and moving
    it well below each one's height, and leaving every triangle around it off every triangle
    near it but where they share corners (in doubles relative to the rounded point, then in
    integers on a grid 384 bits finer than the coordinates, `volume_fixed.hpp`, as the corners
    can be 1e-60 of a triangle apart; exactly where those cannot tell); otherwise it is rounded
    to 8, then 12 doubles instead of 4, and failing those the vertex stays exact
    (`capping_candidates`, `capping_rounded`, `capping_refused_meeting`; not warnings). Exact
    predicates and clipping (`volume_clip.inl`, `volume_surfaces.inl`) use a three-tier double / 106-bit
    bounded double-double / GCD-free `mpz` cascade (with direct dyadic bit-alignment on
    double-expansion coordinates and precomputed integer tet/cone planes and affine cone maps
    `QAffineTet`). Regions: a surface vertex
    on an interface between regions (exactly, or within the slack of its representation) is not
    tied to either region by the point map; a surface's regions are its triangles'. Output:
    polygons triangulated on their corners alone (`triangulate_convex`, exact ear clipping in the
    plane the polygon's Newell normal is most along: a corner is cut only if it turns the
    polygon's way and no other corner is in or on its triangle), vertices written as certified
    floating-point expansions (`position` + `tail`) with as many further terms as keep every
    vertex apart, keep every triangle turned its way with residual below its altitude, and
    certify via an exact BVH check that truncation introduces no self-intersections or spurious
    sheet crossings. Two kinds of vertices are written exactly instead (`VolumePoint::exact`,
    rationals; `exact_vertices`). One on a slanted outer face of the mesh, which its terms would
    leave: off it to the outside it would be in no tet, with no way back. These are the vertices
    of a sheet's border there, and of a sheet that lies in the face or touches it; a mesh that
    fills a box has none, its faces being along the axes. And, rarely, one whose next term would
    be below the doubles' range (2^-1074): no sum of doubles keeps it apart from a vertex that
    close, or its triangles turned their way, and the output stays the exact image, no vertex
    welded and no triangle dropped. A map back of a forward map's output can make such
    vertices, cutting a hair off the faces it was cut on (the forward output's further terms
    are its exact points rounded) and near those cuts again in later operations, down past
    2^-1074 within a few. **Certified exact geometry requires
    the tails and exact points** (`with_tail=True, with_exact=True` in Python; `.vsurf` in the
    file route): rounded doubles alone (`V` without `V_tail`, or `.obj`) can collapse sliver
    triangles thinner than 1 ULP to zero area and merge nearby vertices
    (`degenerate_in_doubles`, `duplicate_vertices_in_doubles`; writing `.obj` with tails or
    exact points logs a warning).
    Stage 0 (with `certify`) comes first: every output vertex whose terms leave a residual
    must go back, by the inverse map, to within `source_accuracy` times the diagonal of the
    operations' box of where its exact point goes back (`stage0_checked`). An interval
    double-double pass decides those it can -- its bounds hold the images of the whole box from
    the exact point out to the residual, so a later term keeps the vertex checked -- and the
    rest are checked exactly (`stage0_exact`:
    both points mapped back, at 4 then 9 doubles a step, and compared), given a term more until
    they pass, up to 8 terms. A vertex an operation's map failed for has no image to compare,
    and is unresolved, as is one still off at 8 terms (`stage0_unresolved`); a vertex checked
    exactly that stage 1 or 2 gives more terms is checked again (`stage0_rechecked`). The
    polygons' estimates of how much the maps amplify (`lip_bound`, from the patches'
    conditioning in doubles: not a bound) only order the exact checks. Most output vertices
    lie on the boundary of the pieces they were cut at, where the bounds cannot pick a piece:
    the pass goes by every piece its bounds cannot rule out -- the cones from a patch's centre,
    the cap's pieces, a decomposition's corners, the tets the point may be in -- to the union
    of their images (the maps are continuous there, so the images agree). And it starts each
    step from the point's bounds as a box, carried to first order in the box's coordinates
    (`bounded::Bounded::g`), so the bounds grow by about the map's stretch, not by each
    formula's conditioning (hundreds to thousands of times a step). On a 9-plane arrangement
    (288 triangles) through the Python tests' tetwild run of a sphere it decides all 33,265
    vertices, the mapping 12 s on one thread, where deciding only points strictly inside one
    piece sent 29,601 to the exact check (36 s). `VolumeMapOptions::check_fast_bounds` (for
    tests) checks exactly what the pass decides (`stage0_fast_wrong`).
    **Input sheets must be conforming**: where two sheets cross, they must share the vertices
    and edges along the crossing (an arrangement, cut along its crossings). Sheets that cross
    without sharing vertices go through the map still crossing, each mapped exactly, and
    nothing warns: the output checks only that truncating to doubles adds no crossing, not
    that the input had none.
    **Older histories**: a history of file version 2 (doubles) or 3 (double-doubles) stores
    roundings of the application's positions, at which an operation's tets can be flat or
    turned over. Such an operation has no map to cut by: the surfaces go through it unmapped,
    and it is counted in `skipped_flat_ops` (a warning of its own, apart from `ops_failed`,
    the maps that failed to build). Version 4 stores the exact positions, where the tets are
    positive.
    `VolumeSurfaceStats`: polygons and triangles out, operations touched, pieces mapped,
    operations whose map has no polygon map (`ops_failed`), operations skipped as flat at an
    older history's positions (`skipped_flat_ops`), vertices two pieces placed apart
    (`inconsistent_vertices`), vertices put into edges and the grid cells searched for them
    (`edge_cells`, a cost), vertices written with further terms, vertices due to be rounded,
    rounded, and roundings refused as they would meet a nearby triangle (`capping_candidates`,
    `capping_rounded`, `capping_refused_meeting`), the pairs of triangles checked for that
    (`capping_pairs`, a cost), stage 0's vertices checked,
    checked exactly and checked again (`stage0_checked`, `stage0_exact`, `stage0_rechecked`),
    `degenerate_in_doubles`, `duplicate_vertices_in_doubles`, the vertices written exactly
    (`exact_vertices`, not a warning), and give-up/fallback counters
    (`stage0_unresolved`, `emission_stage1_unresolved`, `emission_stage2_unresolved`,
    `weld_dropped_triangles`, `triangulate_degenerate`, `triangulate_fan_fallback`; in C++,
    with `check_fast_bounds`, `stage0_fast_wrong`). Any nonzero
    warning counter (these, `ops_failed`, `skipped_flat_ops` and `inconsistent_vertices`) logs a
    warning, and throws when `strict=true`. Cost: the output's complexity is the
    image's -- a plane is bent once per affine piece of each operation it crosses that moves
    it. On tetwild's 217019 (3,243 operations, 2,028 touched) and 50738 (3,797 operations,
    2,394 touched), a 9-plane arrangement (288 input triangles, 27 triple points) produces
    514,412 and 772,339 output triangles in 68 s and 116 s forward (846 s and 1,529 s back;
    measured before stage 0 checked every vertex), with zero cracks, T-junctions, non-manifold
    edges, bad seams, or forward self-/spurious intersections.
  - **Lazily, and kept.** An operation's map is built when points first go through it, and
    kept for later calls up to `VolumeMapOptions::cache_bytes` (256 MB; 0 keeps none). The
    points are found in an operation's tets through a grid over the operations' boxes (cell by
    cell, unless its box has more cells than the call has points: then each point's box test).
    On tetwild's 1047980 (about 12,000 operations), 20,000 points take 3.0 s in one call, 4.0 s
    in 20 calls of 1,000, and 0.55 s in 200 calls of one.
  - **Stats** (`VolumeMapStats`, `stats_report()`): maps built and failed, with the reasons,
    pairs on real geometry and on fallbacks, those evaluated exactly (`exact_pairs`) and real
    ones with two centres (`two_centres`), decompositions, `surface_not_kept`, `inverted_ops`
    (see below), points that changed region or went through a failed map, points stored with
    further terms (`tailed`, `most_terms`) and those that still did not return (`uncertified`),
    and the maps kept.
  - **Threads.** The const queries may run on several threads at once: the operations built
    and kept, and the stats, are kept under a mutex, and the maps built outside it. Mapping
    surfaces runs stage 0's exact checks on `num_threads` tasks of the toolkit's pool (the last
    argument of `surfaces_to_output` / `surfaces_to_input`, Python's `num_threads=`, the app's
    `num_threads`); 0, the default as everywhere in the toolkit, runs them on the calling
    thread. Each point is checked on its own and its result kept by index, so the output is
    the same for any number.
  - **No point.** A position that is not a number is passed by, as it is. A point an
    operation's map cannot take -- a pair's coordinates for it that are not numbers or none of
    which is positive, weights summing to zero, a layout value that is not a number -- is
    passed by that operation as it is, as a point is by a map that failed to build
    (`through_failed`); the call's other points are mapped.
  - **Size.** The volume history takes several times the room of the surface history: on
    tetwild's 1017020 33.5 MB, on 101954 3.0 MB.
- **`VolumeTracking`** (`tracking.hpp`), the user-facing wrapper:

  ```cpp
  const auto v = tracking::VolumeTracking::load(
      "out.wmtkhist", "out.wmtkvol", "out_history_input.msh", "out_history_output.msh");
  std::vector<tracking::TetPoint> pts = {{tet, {b0, b1, b2, b3}}};  // a row of the mesh's tets
  auto there = v.to_output(pts);   // a tet of the output mesh of the point's own region; kNoId none
  auto xyz = v.map_positions(positions, true);   // VolumePoint: position, region
  // in memory: VolumeTracking(surface, volume, input_mesh, output_mesh), or (surface, volume)
  // alone, which maps positions only
  ```

  A tet point is a row of the mesh's tets, as `io::read_mesh` (`wm.read_mesh`) and the memory
  route give them, and barycentric coordinates in its corners' order, with further terms
  (`TetPoint::tail`) where the mapped point has them: its coordinates then exactly, in the tet
  of its region that holds it exactly, and a tet point given with terms starts there. A point keeps its region:
  where it lands on a face between two, it is named by a tet of its own. Copies and moves share
  the map and the meshes.
- **Python** (`wm.VolumeTracking`):

  ```python
  v = wm.VolumeTracking(report["history"], report["volume_history"],
                        outputs["history_input"], outputs["history_output"])
  # keywords, here and in load: cache_bytes=256 << 20, certify=True, source_accuracy=2**-50
  tets, bary = v.to_output(tets, bary)  # int64 (n,), float64 (n, 4); -1 and NaN for no tet
  tets, bary = v.to_input(tets, bary)
  xyz, region = v.map_positions(xyz, direction="to_output", regions=None)  # -1: no operation took it
  V_out, F_out, sheets, regions, V_tail, V_exact, st = v.surfaces_to_output(
      V, F, sheets=sheets, with_tail=True, with_exact=True, stats=True, strict=True,
      num_threads=4)  # with_tail, with_exact for certified geometry; num_threads: stage 0's checks
  # V_exact: {vertex: (Fraction, Fraction, Fraction)}, the vertices no expansion says: on slanted
  # outer faces of the mesh, and (rare) closer to another than 2^-1074
  V_back, F_back, sheets, regions = v.surfaces_to_input(
      V_out, F_out, sheets=sheets, regions=regions, V_tail=V_tail, V_exact=V_exact)
  # Without with_tail=True, V_out is rounded doubles only (see st["degenerate_in_doubles"])
  V_out, F_out, sheets, regions = v.surfaces_to_output(V, F, sheets=None, regions=None)
  v.has_meshes, v.regions, v.tag_names, v.stats
  p = wm.VolumeTracking(report["history"], report["volume_history"])   # positions and surfaces only
  f = wm.VolumeTracking.load(surface_path, volume_path, input_mesh_path, output_mesh_path)
  ```

  The conventions are `wm.Tracking`'s: `TypeError` and `ValueError` for dtypes and shapes,
  `ValueError` for a history of the other kind in either place, `RuntimeError` for damaged
  bytes or a volume history recorded with another surface history; arrays converted under the
  GIL, which building and mapping release; one object may be shared by threads. `certify` and
  `source_accuracy` are `VolumeMapOptions`' (above); a `source_accuracy` that is not a positive
  number is a `ValueError`.
- **The app.** `volume` builds the map from `volume_history` and checks it on `samples` points
  near the tracked surface of `tet_mesh`: how far they move, the conformal distortion and
  det J of the map there, whether they end in their region of `output_tet_mesh`, and the round
  trip; the report holds it, on both routes (on the memory route the volume history is bytes
  and the meshes are keys of the call's). Without `tet_mesh` it builds every operation's map.
  `map_volume` (file route only) maps a file of points, `x y z` or `tet b0 b1 b2 b3`.
  `map_volume_surfaces` (file route only) maps surfaces: `points` is a `.vsurf` file -- lines
  `v x y z` followed by any further terms of the point, three numbers each,
  `f a b c sheet [region]` (0-based corners; region -1 or left out for any), and
  `e vertex x y z` for a vertex given exactly, its coordinates rationals `p/q` -- and `direction` is
  `to_output` or `to_input` (optional `"strict": true` throws on any warning counter;
  `num_threads`, 0 by default, the tasks stage 0's exact checks run on). It writes
  `output_points` as `.vsurf` with the certified further terms and exact points, or, for a name
  ending in `.obj`, as an OBJ grouped by sheet (doubles only; warns when tails or exact points
  are dropped), and next to it
  `<output_points>.json`: the `VolumeSurfaceStats` above, the seconds, and the map's stats.
- **Known limitations.**
  - **Round trips on coarse inputs** (resolved). With the positions in doubles, tetwild's and
    simwild's tets around vertices not rounded yet were flat or turned over at the roundings
    (`inverted_ops`); with exact positions they are not, but they can be about 1e-17 of a
    regular tet thick, and maps that ignored volume sent ordinary pieces into them, where
    doubles cannot hold a point: 15 of 3,000 points came back off on an icosahedron split once,
    the worst by 1.7% of the diagonal. With the patches' real geometry kept and evaluated
    exactly, one centre for both patches, and points stored to their source (above), every
    point comes back to 1e-15 (`tetwild-volume-coarse-round-trip`, on the regular lattice and with `lattice_jitter`, and
    simwild's
    `tracking-example-simwild-volume`, 2e-14 for tet points).
  - **Operations with no map.** Over 200 runs of `volume-ops`'s random operations (25,000 to
    31,000 operations in all), 6 to 14 operations have no map, in 1.5 to 3.5% of the runs,
    with the envelope at one cube or two, the sheet's boundary held or not: a 4-4 surface swap no split and collapse makes (about
    half), a collapse whose surface map flattens both stars where no pair over both stars
    embeds and the removed star collapsed is no ball, so no volume-only pair either, and a
    decomposition step with a changed boundary face that is not tracked. Their points keep
    their place (`failed`, `through_failed`). A looser envelope does not change the rate. The
    applications' runs in the tests have none.
  - **det J along intersection curves.** simwild's insertion leaves slivers along the curves
    where surfaces meet, some of them flat or inverted at the recorded positions. A Jacobian
    by finite differences there leaves the sliver at once, and is not positive at a few in a
    thousand to 2% of the points that move (4 of 1,185 on two crossing icospheres, all in
    slivers); the tests check orientation away from slivers.
- **Tests.** `test_volume_map.cpp` (the file and its damage, bytes, pairing, the locator, the
  cache, threads, the memory route's `volume`), `test_volume_ops.cpp` (each kind of pair on a
  jittered grid recorded by hand, deciding on exact shapes so a seed's run is the same on every
  platform), the whole runs in `test_tetwild_tracking.cpp` and `test_simwild_tracking.cpp`
  (Release only), and the `Volume` tests of `tests/python/test_tracking.py`.

## Extending tracking to another application

### On a TriMesh

1. After the mesh is created, `auto rec = mesh.start_history([&](size_t v) { return pos(v); });`
   The position read must be const.
2. Make the application change the surface only through `split_edge`, `split_face`,
   `collapse_edge`, `swap_edge` and `smooth_vertex`. If it has feature curves, enforce the
   feature rules and add them to `rec->history().features`.
3. Start from the input file. Read with `io::read_triangle_mesh(paths, ..., &provenance)`, then
   save `history::from_input(provenance, welded_positions, rec->history())`
   (`src/wmtk/history/InputHistory.hpp`): the file as read, a `relabel` to the mesh, then the
   recorded edits. `qslim.cpp` is the shortest example.
4. At the end, `consolidate_mesh()`, then `stop_history()`. Write the output by the history's
   last state: consolidated, face ids and corner order as stored.
5. Save the history with `metadata` set to `component_io.history_metadata(params)`, through
   `ComponentIO::save_history(h, history_output)`: a file on the file route, the report's
   `history` on the memory route (whose entry point returns `take_result()`).
6. Add `history_output` to the spec with the same name and meaning as in the other
   applications.

### On a TetMesh

1. Derive from `TetOptimizerMesh` if you can: the hooks, `record_surface_history` and
   `finish_surface_history` come with it. Otherwise override `is_tracked_face`,
   `orient_tracked_face` and `tracked_feature_edges` on your `TetMesh`, and call
   `start_surface_history(position)` yourself.
2. Orient tracked faces consistently per sheet. Use the input orientation, the tags (simwild),
   or anything that does not depend on the face's slot.
3. Start recording once the tracked surface exists, after insertion and the first
   consolidation. Edge splits, collapses, swaps and smoothing report to the history;
   `split_face`, `split_tet` and `insert_point` have no hooks and throw while it records.
4. After anything that changes tracked flags outside the operations -- re-deriving them,
   filters, tag edits -- call `resync_surface_history()`. `remove_tets_by_ids` does it itself.
   Each resync is a `replace_faces` and a warning in the map. Avoid them if you can.
5. Save after the last change to the tet mesh, then write the tet mesh numbered as it is then:
   `output_vertex_ids` are the mesh vertex ids at save time.
6. For an insertion stage: collect per-facet sources keyed by position
   (`m_insertion_sources`), and finish with the input history
   (`finish_surface_history(&input)`).
7. For feature curves, the same one dimension down: `record_curve_history` once the edges are
   tagged and consolidated, `set_insertion_curve_sources` from the insertion's tiling, and
   `finish_curve_history(&input)` after the last consolidation, with the input from
   `curves_from_input(..., keep_z = true)`; save it with `ComponentIO::save_curve_history`
   under its own key, `curve_history_output`.

### What breaks bijectivity on curves

- Welds (a collapse joining two curves along no segment), junctions merged, loops closed, and
  the input simplification without the link condition: all of them `topology` warnings. With
  `preserve_topology` there are none of these left.
- Duplicate segments in the input files (`merged_segments`), which the weld makes one.
- **Not a warning, but a distortion: junctions that slide.** triwild anchors only curve ends; a
  junction is free to move, with or without tracking, and does: on 190246 one slid 14 units in a single smoothing step, zipping two curves that run
  side by side inside the envelope. The map still takes the junction to the junction, so one
  branch stretches 12 times and the others shrink as much. Points then drift far along the
  curves (mean 0.97, max 174 segment lengths), and a point that rides the junction loses
  precision through the steps that stretch it (round trip 6.76 there). With junctions anchored
  they stay within eps: round trip 2e-13, drift mean 0.11, max 4.0 segment lengths. Until
  2026-10 `history_output` anchored them (`allow_junction_cleanup` off); it no longer does,
  because recording must not change the meshing, and the option is gone. The freeze junctions
  were freed for in August, a self-intersecting input stuck at MAX_ENERGY by its anchored
  crossings, no longer happens on its example:
  242427 converges either way at default topology, anchored keeping about 2.5 times the
  vertices (stop_energy 100: max energy 99.5 and 3443 vertices free, 99.2 and 8483 anchored,
  17.5 s and 22.3 s with recording; stop_energy 10: 5476 and 14257 vertices). With
  `preserve_topology` it is still at 1e50 either way when stopped after 10 minutes (2.3M
  edges).
- **Not a topology warning, but a drift warning: hairpins removed.** A curve that folds back on
  itself narrower than the envelope can lose the whole fold to one collapse: on 226193 a
  776-unit hairpin went to 1.08. The envelope is one-sided -- the output must stay near the
  input, not the input near the output -- so the input simplification and the collapses may
  cut long strokes that double back. The map squeezes the fold onto what is left by arc
  length, so a point near its tip drifts as far as the fold was long (1,648 units there). On
  segment soups the folds are many: challenging_triwild_189017 (eps_rel 1e-3, 20 iterations,
  4 threads), with `preserve_topology` and junctions anchored, maps with a round trip of
  2.8e-6 and no topology warning, yet its midpoints drift a mean of 1.45 segment lengths, a
  99th percentile of 32.9 (89 eps) and at most 144 (388 eps, 39% of the diagonal); already after
  the embed, the input simplification having cut the folds, it is of that order (a 99th
  percentile of 82 units, at most 220). At
  default topology the largest is 29 segment lengths (32% of the diagonal). `info` warns on
  both (`drift.large`).

Both distortions come from mapping by arc length what no longer runs along the same curve.
`anchors: nearest` maps those operations by projection instead: see the next section.

Measured 2026-10-22 on 24 networks of the 2D dataset (22 KB to 2.6 MB, 4 threads), `info`
on each history:

| triwild settings | junctions | topology warnings | worst round trip | below 1e-8 | drift, median of means | edits | map build |
|---|---|---|---|---|---|---|---|
| default | anchored (`history_output`'s default until 2026-10) | on 22 of 24 (welds) | 2.4e-9 | 24 of 24 | 0.043 segment lengths | 0.5k–51k | at most 0.20 s |
| default | free (the only setting since 2026-10) | on 22 of 24 (welds) | 2.8e-10 | 24 of 24 | 0.044 | 0.5k–49k | at most 0.16 s |
| `preserve_topology` | anchored (`history_output`'s default until 2026-10) | 0 | 3.3e-6 | 18 of 24 | 0.045 | up to 2.0M | up to 9.3 s |
| `preserve_topology` | free (the only setting since 2026-10) | 0 | 6.76 (190246; next 1.5e-4) | 14 of 24 | 0.099 | up to 1.9M | up to 8.7 s |

The other warnings are the input's: duplicate segments (`merged_segments`, up to 4,144 on
202361) and overlapping ones (`overlapping`). No point is lost anywhere; every input feature
point reaches an output vertex but 9 of 584 on 226193 at default topology with junctions free,
where the input simplification without the link condition retires their vertices. Recording
costs 2.6–4.0% instructions at default settings with junctions free (12 models, serial), with
the output `.msh` byte-identical with recording off and on and to the parent commit's.
Recording does not change the output.

### Inputs that lie on themselves: `anchors`

A stroke drawn twice, two sheets that cross at a grazing angle, a thin gap between two solids:
where the input lies on itself within the envelope, the operations may slide a junction (a seam,
in 3D) along the overlap, weld or merge the two, or collapse the tip of a fold. The default,
`anchors: arc_length`, still takes junctions onto junctions and curves onto curves, so the points
are spread along the overlap -- by up to its length, hundreds of eps -- and the points of a face
merged into another sheet's have no image.

`anchors: nearest` (`CurveAnchors::nearest`; `wm.CurveTracking`, `wm.Tracking` and the component
take it) maps each such operation by projection: a point on a segment or face it changes goes to
the nearest point of what they became, and back. The other operations keep their local maps. It
is an option because it is not one to one at those steps, and nothing that stays near where it is
could be: two sheets that became one both map onto it, and it maps back onto one of them.

- **On curves** those operations are the ones that move a junction, an end or a feature point,
  weld two places, or leave a turn of more than 120 degrees.
- **On surfaces** they are the ones that
  - move a curve of the surface -- the boundary, a feature edge, an edge where three or more
    faces meet -- off itself by more than a thousandth of the length of its edges there, or cut
    off a bend of it by as much, or move a vertex where curves meet;
  - merge faces, or have a patch that is not a disk (`not_a_disk`);
  - have a patch that is folded over (`folded_cells`).
- **What a changed segment or face became** includes the one it merged into, though the operation
  left that one as it was. Where a collapse removes all that is left of a piece -- a stroke, or a
  scrap of a sheet cut off between two others -- its points go to the nearest place on the rest.
- **A stroke that recedes along another** (curves, to the output only): where an operation pulls
  a curve back along itself -- the end of a stroke, or the tip of one that runs out and back --
  the points of the stretch it leaves go onto another curve that is closer than what is left of
  their own. Without this they went with the tip, step by step, though the output still has a
  curve where they are: by up to 1,000 eps on a stroke that runs back along a line. The curve
  they go onto maps back as it did, so to the input nothing changes. Pulls shorter than a
  millionth of the drawing are not followed.
- **One other local map changes on surfaces**, still one to one: a patch that is a height field
  over one plane before and after is laid out by projection onto it, not by SLIM.
- **Not covered.**
  - Curves and fields given to a surface map (`map_curves`; `transfer` maps points, so it is
    covered) go through the local maps of `arc_length` at the projected steps: the image of a
    segment has to stay connected. A curve and the points on it part there.
  - `smoothing: barycentric` keeps every point's coordinates, so a smoothing step that slides a
    junction still carries its points along.
  - A surface map with a projected step is not certified (`certify`).
  - The volume map (`VolumeMap`) builds its surface map with the defaults.
- **It is no bound.** What each step moves a point by adds up, and where the output lost a stretch
  of the input -- a hairpin or the tip of a fold cut off -- its points have nowhere near to go.

Measured 2026-12-30, how much further a point maps than the nearest point of the other side, in
eps. Nine drawings of the 2D dataset (`challenging_triwild_*`), input to output, the maximum:

| drawing | `arc_length` | `nearest` |
|---|---|---|
| 184836 | 38.8 | 0.7 |
| 191015 | 54.4 | 0.4 |
| 193105 | 331 | 11.2 |
| 166331 | 169 | 76.9 |
| 196407 | 699 | 5.3 |
| 202302 | 209 | 7.5 |
| 193153 | 458 | 63.7 |
| 189017 | 1126 | 123 |
| 194286 | 2.8 | 2.1 |

What is left there is mostly strokes the output has lost, hairpins cut off. In 3D, a flat sheet of
3,200 triangles and a second one of 792 (or two boxes, or one sheet folded back) in TetWild with
`simplify: false`, the 99th percentile, and the share of input points with no image:

| input | to output, `arc_length` | lost | to output, `nearest` | lost | to input, `arc_length` | to input, `nearest` |
|---|---|---|---|---|---|---|
| one sheet (control) | 0.60 | 0 | 0.29 | 0 | 1.8 | 1.2 |
| two sheets, 0.1 eps apart | 10.6 | 25% | 0.11 | 0 | 4.9 | 1.2 |
| two sheets, 0.5 eps apart | 14.2 | 32% | 0.12 | 0 | 7.6 | 1.2 |
| two sheets, 0.9 eps apart | 23.3 | 30% | 0.48 | 0 | 12.8 | 1.6 |
| two noisy sheets, within 0.8 eps | 29.1 | 60% | 2.5 | 0 | 13.5 | 1.1 |
| two sheets crossing, 5 eps apart at the ends | 12.9 | 8% | 0.46 | 0 | 6.6 | 1.7 |
| two sheets crossing, 0.5 eps apart at the ends | 38.5 | 44% | 8.1 | 0 | 10.0 | 0.71 |
| one sheet folded back, 0.3 eps apart | 36.5 | 52% | 23.1 | 0 | 12.3 | 0.79 |
| two boxes, 0.2 eps apart | 29.5 | 4% | 0.82 | 0 | 28.9 | 1.9 |
| two boxes, 0.2 eps into each other | 14.6 | 9% | 0.71 | 0 | 23.4 | 2.2 |

The fold loses its tip, which nothing replaces. Building the map with `nearest` took less time
than by default on all of them, projection being cheaper than SLIM.

### What breaks bijectivity

Each of these shows up as warnings, never as a refusal to run:
- topology changes: welds of two surface vertices along a non-surface edge, sheets merging,
  collapses without the link condition;
- surface changes outside the operations;
- patches that are not disks.

For a bijective map, run tetwild with `preserve_topology: true`. It holds both the input
simplification and the tet operations to the link condition. (`simplify_use_link_condition`
is gone; tetwild and triwild warn if a config still sets it.)

What is left under `preserve_topology` (101168: 298 warnings, no welds):
- collapses near a non-manifold vertex the input has and keeps, whose star is not a disk;
- collapses where 4 to 12 feature curves meet. The curves cut the patch into one-face sides
  the joint flattening refuses, and each such face is mapped onto itself by barycentric
  coordinates. That is a bijection on the face, though possibly not consistent with its
  neighbours along the curves; not looked into.

Not counted: a curve junction collapsed along one of its curves. The sheets off that curve
keep their layouts, because the junction is a corner of their outline between two curves and
has to map to the junction. Their points ride with it.

## Extending the mapping component

- **A new edit kind:**
  1. Add it to `EditKind` with its semantics.
  2. Implement it in `Replay::apply`.
  3. Write and read it in `History.cpp`, bumping the version.
  4. Give `SurfaceMap`'s constructor a case that builds a `Step`, and teach `map()`'s `visit` to
     move points through it, both directions.
  5. Add the warnings it can raise to `MapWarnings`.
- **A new way of naming output points:** if the application's output numbers vertices its own
  way, set `output_vertex_ids`. `Tracking` then speaks in vertex triplets. Anything else --
  tet ids and local faces, say -- belongs in `Tracking`, converting to and from history face
  ids.
- **A new operation:** add it to `app.cpp` and to `operation`'s options in the spec,
  with every new option documented there.
- **Another curve application.** On a `TriOptimizerMesh`, `record_curve_history` and
  `finish_curve_history` come with it. Otherwise override `is_tracked_edge` and
  `tracked_feature_points` on your `TriMesh` and call `start_curve_history(position)`. Keep the
  feature points by the rules (a collapse renames a removed one to the survivor), and start from
  the input with `history::curves_from_input` if the input is curve files.
- **A curve edit kind** goes through the same steps as above, in `CurveMap` instead of
  `SurfaceMap`. `split_face` and `swap_edge` have no curve meaning, and loading a curve history
  that holds one fails.

## Evaluating correctness

The checks used so far, from cheapest to strongest:
1. **The replay reaches the output.** Replay the history and compare its last state with the
   application's output surface, by sorted corner positions.
   - `test_tetwild_history.cpp`: the exported tracked faces.
   - `test_simwild_history.cpp`: the output's tag interfaces.
   - `test_remeshing_history.cpp`: isotropic.
2. **The recorder recognised everything.** `TrackedSurfaceRecorder::stats()`:
   - `replaced` = 0 and `unknown` = 0;
   - welds = 0 under `preserve_topology`.

   Also: no "feature edges ... are not the mesh's" warning at save.
3. **The map builds without warnings.** `build_warnings().total() == 0`; the `tracking`
   `info` operation prints them, and the first offending edits.
4. **Round trips.** `to_input(to_output(p)) == p`, and the reverse, below 1e-8 in barycentric
   coordinates. A map that is not a bijection misses by far more. So does one that stretches
   a lot. To tell which, trace one point both ways, step by step, and replay the history
   next to the traces, comparing the two in 3D after each edit. Compare in 3D, not by face
   and barycentrics: a point on an edge has two names.
   - The discrepancy should start at rounding (1e-14).
   - A step that multiplies it by the same factor for every point stretches: that is the map.
   - A step that multiplies it by about the square of a triangle's aspect ratio computes
     badly. 101168 under `preserve_topology` had the embed doing that: barycentric
     coordinates solved through the normal equations, on a sliver of aspect 3.5e4.
   - The scaffolding for this was a temporary `trace()` on `SurfaceMap`. It is not in the
     repository; it records `pts[0]` after each step in `map()`.
5. **A check the map does not see:**
   - simwild's tags: an output interface face maps to an input face between the same two tag
     sets;
   - for surface inputs: onto a file whose tag the interface separates;
   - tetwild: two disjoint spheres from two files, each output face mapping onto the file of
     its sphere.
6. **Geometry.** The image of a point lies near it: within about two input edge lengths in the
   examples, or the envelope for tet applications. A linear attribute remapped through the
   inverse map comes back close to itself.
7. **Quality of the map.** `folded_cells()` counts local maps that must stretch. For UVs,
   compare the distortion of the transferred texture with the input's: flipped texture
   triangles, and the conformal distortion of each triangle's 3D-to-UV map.
8. **Curves.** The same checks: the history's last segments, by `output_vertex_ids`, are edges
   of the output mesh at the same positions; the recorder's `replaced` and `unknown` are 0 and
   `finish_curve_history` warns about nothing; the map builds without warnings under
   `preserve_topology`; round trips are at rounding (1e-16 on the examples, arc length being
   exact); input feature points end at output vertices within eps of themselves; a point at a
   curve's end maps onto the end's output vertex. Tests: `test_curve_map.cpp` (exact maps on
   hand-built histories: a straight line is the identity, arc length on a bend, junctions and
   loops, a weld, duplicates and an embed, the file format) and `test_triwild_tracking.cpp`.
9. **Recording changes nothing.** With deterministic (serial) runs, an application with
   recording on, with it off, and current `main` must write byte-identical meshes.
   - Compare instruction counts (`/usr/bin/time -l`) for the cost, not wall time.
   - At 16 threads, runs differ in their iteration counts, which swamps the overhead in wall
     time.

## Folds

Remeshers that do not check normals fold the surface over locally. The map stays bijective
there, but stretches. Two exact checks, both counting folds the same way:
- **`isotropic_remeshing`'s `check_inversions`**, on by default.
- **`TetOptimizerMesh`'s `check_surface_folds`** (tetwild, simwild), off by default.

Both refuse a collapse, swap or smoothing if either of these grows:
- the number of faces not facing the replaced patch's normal, or the new patch's own normal;
- the folds in the stars of the vertices it touches.

Facing is exact: `orient3d` of the triangle and a point below it along the normal
(`utils::predicates::faces_along`).

The tet check (`TetOptimizerMesh::tracked_surface_before/after`, called by `TetMesh`'s
operations through `checks_tracked_surface()`):
- **Before:** the tracked faces around the operation. A collapse takes those at either end;
  a swap, those inside its ring; a smoothing, those at the vertex. It records the patch's
  summed area vector, how many faces do not face along it, and the star folds over the
  patch's vertices. It skips operations with no surface vertex.
- **After**, once the after-hook and invariants have passed: the same counts on the faces
  there. More of either refuses the operation, like a failed after-hook, with a rollback.
- **Splits** are not checked: they halve faces and move nothing.
- **Colored smoothing is off** while the check is on. Colored smoothing moves vertices of a
  class concurrently without locks, and the check reads the stars of a vertex's neighbours,
  which two vertices of one class can share.
- **Stars come from the vertex's own tets;** see *Locking*.

What it does, from `test_surface_folds.cpp` (8 threads, 10 iterations, three runs each).
These are folded star faces after insertion and at the end; insertion already leaves many,
creases sharper than their star's average included:

| model | check off, at the end | check on, at the end | after insertion |
|---|---|---|---|
| bunny | 9–12 | 0–1 | 122–143 |
| crown | 35–77 | 13–31 | 1556–1801 |
| thingi_100036 | 87–117 | 15–25 | 195 |
| 37989_sf | 1851–1902 | 1681–1697 | ~3500 |
| Octocat | 108–117 | 65–73 | 158–199 |

On the octocat without simplification, folded local maps went from 3,456 to 112, for +5%
final max energy. Keep it off by default (the user's decision, 2026-10-21).

Tests:
- `tetwild-surface-folds-refused`: a vertex moved past its star's outline is refused.
- `tetwild-surface-folds-none-made`: a parallel bunny run ends with no more folds than the
  insertion left.
- `[.folds-compare]` (hidden): the table above.

## Costs

Measured on the 15 challenging tetwild models (default parameters, so `preserve_topology`
off), serially, comparing recording on, recording off, and `main` (43d74ecfe0). Scripts:
`exp_challenging/run_eval.py` and `reinfo.py` in the session scratchpad, not in the repository.
- **Recording off costs nothing.** Output meshes are byte-identical to `main`'s on all 15
  models, with the same iteration counts. Instructions retired: -0.07% to +0.06% per model,
  -0.04% in total. The hooks are one pointer test per operation.
- **Recording on:** +0.7% to +8.2% instructions per model, +4.4% in total. Wall time
  +6% in total. Peak memory +1% to +39%; the most is on 46024, whose 320k-face input the
  history keeps as read.
- **History size:** 0.5 to 38 MB; 35 to 80 bytes per edit, plus the input as read.
  - 25.6 MB (750k edits) for the longest run, 1017020;
  - 38 MB for 46024, mostly its input (190 bytes per edit).
- **Building the map:** 0.4 to 31 s, about a second per 25,000 edits.
- **Map quality with `preserve_topology` off:**
  - there are always some not-a-disk and merged-face warnings (welds, sheets merging);
  - 13 of the 15 models round-trip below 1e-3;
  - 1017012 and 1017020 (3,000 and 4,450 welds) lose 5 and 9 output centroids and round-trip
    up to the model's scale.

Check memory by peak footprint (`/usr/bin/time -l`). At 16 threads, wall times vary with the
iteration counts, and other load moves them too. Compare instruction counts.

## Where things are

| what | where |
|---|---|
| history, edit kinds, file format, composition | `src/wmtk/history/History.{hpp,cpp}`, `Fwd.hpp` |
| replay | `src/wmtk/history/Replay.{hpp,cpp}` |
| tracked-surface and tracked-curve recorder | `src/wmtk/history/TrackedRecorder.{hpp,cpp}` |
| input chains | `src/wmtk/history/InputHistory.{hpp,cpp}` (`from_input`, `curves_from_input`) |
| TriMesh hooks | `src/wmtk/TriMesh.{h,cpp}` (`start_history`, `commit_history`; `start_curve_history`, `curve_history_commit`) |
| TriOptimizerMesh side (curves) | `src/wmtk/TriOptimizerMesh.{h,cpp}` |
| curve read provenance, simplification, insertion sources | `src/wmtk/io/read_edge_mesh.{hpp,cpp}`, `src/wmtk/utils/SimplifySegments.{hpp,cpp}`, `src/wmtk/utils/EmbedSegments.{hpp,cpp}` |
| TetMesh hooks | `src/wmtk/TetMesh.{h,cpp}`, `TetMeshEdgeSplittingConn.cpp`, `TetMeshEdgeCollapsingConn.cpp`, `TetMeshSwapMeshConnectivity.cpp` (`start_surface_history`; `start_curve_history`, `curve_history_commit`) |
| TetOptimizerMesh side (curves) | `src/wmtk/TetOptimizerMesh.{h,cpp}` (`record_curve_history`, `set_insertion_curve_sources`); 3D curve read provenance `src/wmtk/utils/FeatureInputs.{hpp,cpp}` |
| TetOptimizerMesh side, fold check | `src/wmtk/TetOptimizerMesh.{h,cpp}`, `OptimizerParameters.h` |
| read provenance | `src/wmtk/io/read_triangle_mesh.{hpp,cpp}` |
| insertion sources | `src/wmtk/utils/EmbedTriangles.{hpp,cpp}` (`facet_triangles`) |
| map, transfer, tracking, app | `components/tracking/wmtk/components/tracking/` |
| curves on a surface map: segment tracing, precision | `components/tracking/.../segment_walk.{hpp,cpp}`, `dyadic.hpp`, `SurfaceMap.cpp` (`map_curves`, `map_raw`) |
| isotropic recording | `components/isotropic_remeshing/.../isotropic_remeshing.cpp` |
| tetwild recording | `components/tetwild/.../tetwild.cpp`, `VolumemesherInsertion.cpp` |
| simwild recording | `components/simwild/.../simwild.cpp`, `EmbedSurface.cpp`, `read_image_msh.cpp`, `SimWildMesh.cpp` |
| triwild recording | `components/triwild/.../triwild.cpp` |
| volume history, recorder, shared binary encoding | `src/wmtk/history/VolumeHistory.{hpp,cpp}`, `BinaryIO.hpp`; TetMesh's `start_volume_history` and captures in `TetMesh.cpp` |
| volume map, its patches, double-double tier, exact atlas, surface tracking, VolumeTracking | `components/tracking/.../VolumeMap.{hpp,cpp}`, `volume_complex.{hpp,cpp}`, `volume_geometry.{hpp,cpp}`, `volume_dd.hpp`, `volume_fixed.hpp`, `volume_atlas.{hpp,cpp}`, `volume_clip.inl`, `volume_surfaces.inl`, `volume_io.{hpp,cpp}`, `tracking.hpp`; the app's `volume_app.cpp` |
| Python classes | `python/src/tracking_bindings.cpp`; tests in `tests/python/test_tracking.py` |
| tests | `tests/test_history.cpp`; `test_surface_map.cpp`, `test_surface_curves.cpp`, `test_curve_map.cpp`, `test_tracking.cpp`, `test_volume_map.cpp`, `test_volume_ops.cpp`, `test_volume_atlas.cpp`, `test_volume_surfaces.cpp`; `test_remeshing_history.cpp`; `test_tetwild_history.cpp`, `test_tetwild_tracking.cpp`; `test_simwild_history.cpp`, `test_simwild_tracking.cpp`; `test_triwild_tracking.cpp`; curves on a TetMesh: `tests/test_tracked_curves.cpp`, tetwild's `test_feature_tags.cpp` |
