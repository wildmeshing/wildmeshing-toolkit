# Rods on a curved surface

This experimental pipeline builds a conforming mixed mesh for a rod embedded in a
triangulated sheet. It marches a band on the sheet, checks the section correspondence,
then constructs the shell and reorients paired shell prisms along the rod. Radius
fitting and optional AMIPS optimization run after the topology stages.

## Build and run

Use the Python interpreter configured for the toolkit, with NumPy and SciPy installed.
From the repository root, build the Python bindings and the five native helpers.
The helpers are disabled in the default build.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWMTK_PYBIND=ON \
  -DWMTK_BUILD_CURVED_ROD=ON -DPython_EXECUTABLE="$(command -v python3)"
cmake --build build --config Release --target wildmeshing wmtk_curved_rod_helpers -j 4
export WMTK_BUILD_DIR="$PWD/build"
export PYTHONPATH="$WMTK_BUILD_DIR/bin"
scripts_dir=scripts/rod_on_curved_surface
python3 "$scripts_dir/make_example.py" --output build/cylinder/input
python3 "$scripts_dir/rod_shell_pipeline.py" \
  --scene build/cylinder/input/scene.json --output build/cylinder/result \
  --radius 0.1 --shell-half-thickness 0.035
```

The generated example contains a cylindrical patch, an axial rod with eight edges,
and a closed box. For a short smoke test, add `--radius-iterations 2 --no-amips`.
With `BUILD_TESTING=ON`, run the unit tests and cylinder example with
`ctest --test-dir build -C Release -R '^wmtk_curved_rod_pipeline$' --output-on-failure`.

## Use another scene

Paths in the JSON are relative to the scene file. Use a closed bounding surface
for the volume, a triangulated sheet, and an edge mesh for the rod. At least one
rod edge must lie on the sheet. The rod radius and shell half-thickness are lengths
in mesh units. The half-thickness must be positive and smaller than the radius.

```json
{
  "inputs": [
    {"name": "box", "file": "box.msh", "type": "volume"},
    {"name": "sheet", "file": "sheet.msh", "type": "surface"},
    {"name": "rod", "file": "rod.msh", "type": "curve"}
  ],
  "rod": "rod",
  "sheet": "sheet"
}
```

Use a separate output directory for each scene. To resume an interrupted run with the
same build, add `--resume`. Each stage checks its recorded inputs, parameters, source
files and outputs before reusing its checkpoint. Use a fresh directory after changing
native libraries or executables.

To start from an existing embedding, replace `--scene scene.json` with
`--input embedding.msh --source-rod rod.msh --source-sheet sheet.msh`.
Use `--prepared-input DIR` to start from a completed surface bijection in another
output directory. See `rod_shell_pipeline.py --help` for all options.

## Inspect the result

- `model_with_bg.msh` contains the full mesh. The `model_no_bg` and `model_bg_only`
  files separate the materials from the background. VTU copies are provided for viewing.
- `pipeline_report.json` records preservation of the source graph, cell quality,
  ambient volume change, and separate convergence flags for degree, radius and quality.
  A completed export can still have unconverged metrics.
- `source_edge_coverage.json` records the method used per input edge. Near joints and
  ends, some edges can retain tetrahedra. The pipeline checks that the rod material
  still contains the original coordinates and edges.
- If a stage fails, inspect `pipeline_failure.json` and the corresponding stage log.
