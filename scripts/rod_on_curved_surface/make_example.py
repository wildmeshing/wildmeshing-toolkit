"""Write a triangulated cylindrical patch and an axial rod inside a closed box."""

import argparse
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm


def cylinder_scene():
    x = np.linspace(-1.5, 1.5, 13)
    arc = np.linspace(-1, 1, 9)
    points = np.array([[a, 2 * np.sin(b / 2), 2 * (1 - np.cos(b / 2))] for b in arc for a in x])
    faces = []
    for j in range(len(arc) - 1):
        for i in range(len(x) - 1):
            a = j * len(x) + i
            b = a + len(x)
            faces.extend([[a, a + 1, b + 1], [a, b + 1, b]])
    sheet = {"V": points, "cells": {"triangle": {"connectivity": np.array(faces, dtype=np.int64)}}}

    # Select the central row so that every rod edge is an exact sheet edge.
    stations = points.reshape(len(arc), len(x), 3)[len(arc) // 2, 2:-2].copy()
    indices = np.arange(len(stations), dtype=np.int64)
    edges = np.column_stack([indices[:-1], indices[1:]])
    rod = {"V": stations, "cells": {"edge": {"connectivity": edges}}}

    corners = np.array(
        [
            [-2, -1.5, -0.8],
            [2, -1.5, -0.8],
            [2, 1.5, -0.8],
            [-2, 1.5, -0.8],
            [-2, -1.5, 0.8],
            [2, -1.5, 0.8],
            [2, 1.5, 0.8],
            [-2, 1.5, 0.8],
        ]
    )
    triangles = np.array(
        [
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ],
        dtype=np.int64,
    )
    box = {"V": corners, "cells": {"triangle": {"connectivity": triangles}}}
    return [("box", "volume", box), ("sheet", "surface", sheet), ("rod", "curve", rod)]


def write_example(output):
    output.mkdir(parents=True, exist_ok=True)
    inputs = []
    for name, kind, mesh in cylinder_scene():
        filename = f"{name}.msh"
        wm.write_mesh(str(output / filename), mesh)
        inputs.append({"name": name, "file": filename, "type": kind})
    scene = output / "scene.json"
    scene.write_text(
        json.dumps({"inputs": inputs, "sheet": "sheet", "rod": "rod"}, indent=2) + "\n"
    )
    return scene


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    print(write_example(parser.parse_args().output))
