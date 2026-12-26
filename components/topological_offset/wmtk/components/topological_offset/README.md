# Topological Offsets
This file describes the basic usage modes of the topological_offsets component.

## Defining input
Each entry of the list ```offsets``` is one offset: ```{"selection": ..., "direction": ..., "output_tags": [...], "target_distance": ...}```. Several entries in one run are independent offsets, each with its own band, output tags and distance, constructed in one march. Two selections may share no cell but may touch on their boundaries (a rod welded to a shell): where two bands meet, each place takes the entry with ```(d - target) / target``` least. Open: the optimization does not settle yet where two touching fronts meet in a crease.
* **Single body:** Provide ```offsets=[{"selection": "tag_0"}]``` (or whatever the desired tag name is). The boundary of that tag is used to create the offset. ```"direction": "out"``` (the default) grows the band outward, ```"in"``` inward, ```"both"``` on both sides. Until 2026-11 the run-wide ```offset_in``` and ```offset_out``` said this.
* **Boolean expression:** Provide a general boolean expression as the selection (ie ```"selection": "(tag_0 | tag_1) & ambient"```). Each simplex carries the tags of the simplices containing it, and the selection is all simplices satisfying the boolean expression, with their faces; the band grows from its boundary, on the side ```direction``` says. A selection with no tets (a sheet, a curve, points) has no inside: ```out``` and ```both``` are the same, and ```in``` drops the offset with a warning. The 'ambient' tag should be specified as ```ambient``` and not ```_```.
* **Open curve / sheet:** The .msh's ```EnvelopeSurface``` group (line elements in 2D, triangles in 3D) is registered as a tag under its own name, so naming it as an entry's ```selection``` makes that curve or sheet the complex and the band grows on both of its sides.

## Offset region tags
Once the offset is created, two parameters control what tags exist in the offset region: an entry's ```output_tags```, and ```protected_tags```. The tags in ```output_tags``` (e.g. ```["tag_0", "tag_3"]```) are assigned to all elements in that entry's offset. All existing tags are overwritten. ```protected_tags``` is a tag expression (e.g. ```"tag_1 | tag_2"```; empty: nothing): the march leaves the cells whose tags satisfy it as they are, neither splitting them nor taking them into its band, and a face the band covers whose own tags satisfy it keeps the tags it names. To write the background, name it: ```"output_tags": ["ambient"]```; a list is never empty, never names ambient beside a body tag, and names no overlay tag: a band cell keeps the overlays it carries, laid over what it takes. The ```'ambient'``` tag itself cannot be protected, it is always overwritten.

## Respected topologies
Once the input simplicial complex is initialized, the offset is initialized around it. The topology of the offset region is *always* respected during offset growth toward the target distance.

## Construction only: `per_edge_target`, `construction_curve_target_distance`
With `optimize_offset: false`. `construction_mode: "per_edge_target"` traces every marched edge
to the target and splits an edge with no root on it at its midpoint, so one short edge does not
shrink the whole offset; the log counts those midpoints. `construction_curve_target_distance`
(3D) gives the curves of one mixed entry their own radius; two touching entries do the same.

## One pipeline, two dimensions
The 2D (```TopoOffsetTriMesh```) and 3D (```TopoOffsetTetMesh```) meshes run the same algorithm one dimension apart, and are kept in lock step file for file: ```TopoOffsetTriMesh.cpp``` / ```TopoOffsetTetMesh.cpp``` (construction and I/O), ```Optimize2d.cpp``` / ```Optimize3d.cpp``` (the optimization loop, criteria and diagnostics), ```FrontSmooth2d.cpp``` / ```FrontSmooth3d.cpp``` (the front placement), with the dimension-specific operation hooks in ```EdgeSplittingTri.cpp``` and ```EdgeSplittingTet.cpp``` / ```Collapse.cpp``` / ```Swap.cpp``` / ```Smooth.cpp```. Unless marked 3D-only, keys in ```topological_offset_spec.json``` mean the same thing in both, and the console logs are the same lines (edges in 2D, faces in 3D). A stage of the run, in order:

1. Construction, on the input mesh AS GIVEN: simplicial embedding, marching (```construction_mode```: sphere tracing to the target, or when the target is not below the maximum marchable distance to half of it / edge midpoints), the band one cell thick. There is no pre-optimization pass -- the input's quality and resolution decide the constructed offset directly, and supplying a mesh good enough for that is the caller's job.
2. The smooth offset potential (or the euclidean distance) over the complex as loaded, one field per connected piece of the complex.
3. The single-phase loop, up to ```max_rounds``` turns of split / collapse / swap, each followed by ```interleaved_smoothing_passes``` smoothing passes in which front vertices are placed by the shared smoother's free solve on AMIPS plus the offset term. One measure and one bar throughout: the RMS relative error of the field over a face's ```stencil_order``` stencil, against ```front_conv```. Faces over it are refined by halving their corners' sizing scalars.
4. A finishing TriWild / TetWild pass with the front frozen if max AMIPS is still over ```stop_energy```.
