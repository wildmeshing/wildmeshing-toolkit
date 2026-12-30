"""Tracking through the bindings: histories of surfaces, of curves and of volumes as bytes on the
memory route, as files on the file route, and wm.read_history / wm.write_history between the two;
and the maps they describe, wm.Tracking, wm.CurveTracking and wm.VolumeTracking, on NumPy arrays
of points.

Also runnable with Python's standard-library unittest runner; NumPy only, synthetic meshes."""

from fractions import Fraction
import os
from pathlib import Path
import struct
import tempfile
import threading
import unittest

import numpy as np
import wildmeshing as wm

# The component that maps through a history.
TRACKING = "tracking"


def sphere(n_lat=8, n_lon=16):
    """A closed latitude-longitude sphere, outward oriented, with poles."""
    V = [[0.0, 0.0, 1.0]]
    for i in range(1, n_lat):
        theta = np.pi * i / n_lat
        for j in range(n_lon):
            phi = 2 * np.pi * j / n_lon
            V.append([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)])
    V.append([0.0, 0.0, -1.0])
    ring = lambda i, j: 1 + (i - 1) * n_lon + j % n_lon
    south = len(V) - 1
    F = [[0, ring(1, j), ring(1, j + 1)] for j in range(n_lon)]
    for i in range(1, n_lat - 1):
        for j in range(n_lon):
            a, b, c, d = ring(i, j), ring(i + 1, j), ring(i + 1, j + 1), ring(i, j + 1)
            F += [[a, b, c], [a, c, d]]
    F += [[south, ring(n_lat - 1, j + 1), ring(n_lat - 1, j)] for j in range(n_lon)]
    return {"V": np.array(V, dtype=np.float64),
            "cells": {"triangle": {"connectivity": np.array(F, dtype=np.int64)}}}


def icosphere(level=2, radius=0.7, center=(0.0, 0.0, 0.0)):
    """An icosphere: the icosahedron's faces split in four `level` times, outward oriented; 162
    vertices and 320 triangles at level 2."""
    t = (1 + 5 ** 0.5) / 2
    V = [np.array(v, dtype=np.float64) for v in
         [[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t],
          [0, -1, -t], [0, 1, -t], [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]]]
    F = [[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4],
         [11, 10, 2], [10, 7, 6], [7, 1, 8], [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8],
         [3, 8, 9], [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]]
    for _ in range(level):
        middle, finer = {}, []

        def midpoint(a, b):
            key = (min(a, b), max(a, b))
            if key not in middle:
                middle[key] = len(V)
                V.append((V[a] + V[b]) / 2)
            return middle[key]

        for a, b, c in F:
            ab, bc, ca = midpoint(a, b), midpoint(b, c), midpoint(c, a)
            finer += [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
        F = finer
    V = np.array([radius * v / np.linalg.norm(v) for v in V]) + np.array(center)
    return {"V": V, "cells": {"triangle": {"connectivity": np.array(F, dtype=np.int64)}}}


def write_obj(path, mesh):
    with open(path, "w") as f:
        for v in mesh["V"]:
            f.write("v {:.17g} {:.17g} {:.17g}\n".format(*v))
        for t in mesh["cells"]["triangle"]["connectivity"]:
            f.write("f {} {} {}\n".format(*(t + 1)))


def curves(n=60, m=30):
    """triwild's curves: a circle and an open wave crossing it twice, as edge meshes."""
    a = 2 * np.pi * np.arange(n) / n
    circle = {"V": np.stack([np.cos(a), np.sin(a), np.zeros(n)], axis=1),
              "cells": {"edge": {"connectivity": np.stack(
                  [np.arange(n), (np.arange(n) + 1) % n], axis=1).astype(np.int64)}}}
    x = -1.6 + 3.2 * np.arange(m + 1) / m
    wave = {"V": np.stack([x, 0.3 * np.sin(6 * x) + 0.1, np.zeros(m + 1)], axis=1),
            "cells": {"edge": {"connectivity": np.stack(
                [np.arange(m), np.arange(1, m + 1)], axis=1).astype(np.int64)}}}
    return {"circle": circle, "wave": wave}


def cube_and_curves():
    """The cube [0,1]^3, a bent chain of four segments inside it, and two vertices with no edge
    -- feature points by the edge-file rule -- for tetwild's and simwild's feature curves."""
    V = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1],
                  [0, 1, 1]], dtype=np.float64)
    F = np.array([[0, 3, 2], [0, 2, 1], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [3, 7, 6],
                  [3, 6, 2], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5]], dtype=np.int64)
    C = np.array([[0.2, 0.5, 0.5], [0.35, 0.5, 0.5], [0.5, 0.5, 0.5], [0.65, 0.65, 0.5],
                  [0.8, 0.8, 0.5], [0.3, 0.3, 0.7], [0.5, 0.2, 0.3]], dtype=np.float64)
    E = np.array([[0, 1], [1, 2], [2, 3], [3, 4]], dtype=np.int64)
    return {"cube": {"V": V, "cells": {"triangle": {"connectivity": F}}},
            "curves": {"V": C, "cells": {"edge": {"connectivity": E}}}}


REMESH = {"length_rel": 0.2, "max_iterations": 2, "num_threads": 1}
# A small tetwild run with a volume history: about a second.
VOLUME = {"max_iterations": 3, "num_threads": 4, "write_vtu": False, "history_output": "x",
          "volume_history_output": "y"}
TRIWILD = {"input": ["circle", "wave"], "preserve_topology": True, "length_rel": 0.05,
           "max_iterations": 3, "num_threads": 1}


class Tracking(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix="wmtk_python_tracking_")
        self.previous_cwd = Path.cwd()
        os.chdir(self.directory.name)

    def tearDown(self):
        os.chdir(self.previous_cwd)
        self.directory.cleanup()

    def assert_history(self, history):
        """Bytes of a surface history file: the magic, version 7, three corners a face."""
        self.assertIsInstance(history, bytes)
        self.assertEqual(history[:8], b"WMTKHIST")
        self.assertEqual(history[8:13], b"\x08\x00\x00\x00\x03")

    def test_memory_route_returns_history_bytes(self):
        # Every producer: the history in the report, and no file anywhere.
        runs = {
            "isotropic_remeshing": dict(REMESH),
            "qslim": {"target_rel": 0.5, "num_threads": 1},
            "shortest_edge_collapse": {"target_rel": 0.5, "num_threads": 1},
            "tetwild": {"simplify": False, "max_iterations": 1, "num_threads": 1},
        }
        for name, options in runs.items():
            with self.subTest(component=name):
                outputs, report = getattr(wm, name)(
                    {**options, "input": "in", "history_output": "recorded.wmtkhist"},
                    {"in": sphere()})
                self.assertIn("mesh", outputs)
                self.assert_history(report["history"])
                self.assertEqual(list(Path.cwd().iterdir()), [])
        # Without history_output nothing is recorded.
        _, report = wm.qslim({"input": "in", "target_rel": 0.5}, {"in": sphere()})
        self.assertNotIn("history", report)

    def test_triwild_returns_a_curve_history(self):
        # A curve history: version 7, two corners a face, in the report and in no file.
        outputs, report = wm.triwild({**TRIWILD, "history_output": "x"}, curves())
        self.assertIn("mesh", outputs)
        history = report["history"]
        self.assertEqual(history[:13], b"WMTKHIST\x08\x00\x00\x00\x02")
        self.assertEqual(list(Path.cwd().iterdir()), [])
        wm.write_history("curves.wmtkhist", history)
        self.assertEqual(wm.read_history("curves.wmtkhist"), history)
        # tracking reports on it in memory: no warning under preserve_topology, the wave's two
        # ends at output vertices, the round trip exact.
        _, info = getattr(wm, TRACKING)({"history": history, "operation": "info"}, {})
        self.assertEqual(info["build_warnings"]["total"], 0)
        self.assertEqual(info["feature_points"], 2)
        self.assertEqual(info["feature_points_at_output_vertex"], 2)
        self.assertEqual(info["round_trip_lost"], 0)
        self.assertLess(info["round_trip_max_displacement"], 1e-8)
        # features: the feature points in the report, an input and an output vertex each, and
        # no file; map is refused.
        _, features = getattr(wm, TRACKING)({"history": history, "operation": "features"}, {})
        pairs = np.array(features["feature_points"], dtype=np.int64)
        self.assertEqual(pairs.shape, (2, 2))
        self.assertTrue((pairs[:, 1] >= 0).all())
        self.assertTrue((pairs[:, 1] < len(outputs["mesh"]["V"])).all())
        self.assertEqual([p.name for p in Path.cwd().iterdir()], ["curves.wmtkhist"])
        with self.assertRaisesRegex(RuntimeError, "only info, transfer, features and volume"):
            getattr(wm, TRACKING)({"history": history, "operation": "map"}, {})

    def test_tetwild_and_simwild_return_a_curve_history(self):
        # The feature curves' own history (curve_history_output): a curve history, version 7,
        # two corners a face, in the report as curve_history, beside no surface history, and in
        # no file. It ends at the output's feature curves, the edge block of its mesh; under
        # preserve_topology the map is a bijection, the chain's two ends and the two points each
        # at an output vertex.
        for app in (wm.tetwild, wm.simwild):
            with self.subTest(app=app.__name__):
                outputs, report = app(
                    {"input": ["cube", "curves"], "preserve_topology": True,
                     "max_iterations": 3, "num_threads": 1, "curve_history_output": "x"},
                    cube_and_curves())
                self.assertNotIn("history", report)
                history = report["curve_history"]
                self.assertEqual(history[:13], b"WMTKHIST\x08\x00\x00\x00\x02")
                self.assertEqual(list(Path.cwd().iterdir()), [])
                _, info = getattr(wm, TRACKING)({"history": history, "operation": "info"}, {})
                self.assertEqual(info["build_warnings"]["total"], 0)
                self.assertEqual(info["feature_points"], 4)
                self.assertEqual(info["feature_points_at_output_vertex"], 4)
                self.assertEqual(info["round_trip_lost"], 0)
                self.assertLess(info["round_trip_max_displacement"], 1e-8)
                t = wm.CurveTracking(history)
                self.assertTrue(t.output_by_vertices)
                self.assertEqual(t.input_segments.shape, (4, 2))
                block = outputs["mesh"]["cells"]["edge"]["connectivity"]
                self.assertEqual({tuple(sorted(e)) for e in t.output_segments.tolist()},
                                 {tuple(sorted(e)) for e in block.tolist()})
                rng, n = np.random.default_rng(5), 300
                ids = rng.integers(0, len(t.input_segments), n)
                bary = random_bary(rng, n, 2)
                out_ids, out_bary = t.to_output(ids, bary)
                back_ids, back_bary = t.to_input(out_ids, out_bary)
                np.testing.assert_array_equal(back_ids, ids)
                np.testing.assert_allclose(back_bary, bary, atol=1e-8)

    def test_write_and_read_history(self):
        _, report = wm.isotropic_remeshing(
            {**REMESH, "input": "in", "history_output": "x"}, {"in": sphere()})
        history = report["history"]
        wm.write_history("h.wmtkhist", history)
        self.assertEqual(Path("h.wmtkhist").read_bytes(), history)
        self.assertEqual(wm.read_history("h.wmtkhist"), history)
        # Bytes that are no history are refused, and nothing is written.
        with self.assertRaises(RuntimeError):
            wm.write_history("bad.wmtkhist", b"not a history at all")
        self.assertFalse(Path("bad.wmtkhist").exists())
        write_obj("mesh.obj", sphere())
        with self.assertRaises(RuntimeError):
            wm.read_history("mesh.obj")
        with self.assertRaises(RuntimeError):
            wm.read_history("missing.wmtkhist")

    def test_file_route_writes_the_history_file(self):
        write_obj("in.obj", sphere())
        wm.isotropic_remeshing({**REMESH, "application": "isotropic_remeshing",
                                "input": str(Path("in.obj").resolve()),
                                "output": str(Path("out.obj").resolve()),
                                "history_output": str(Path("out.wmtkhist").resolve())})
        history = wm.read_history("out.wmtkhist")
        self.assert_history(history)
        self.assertEqual(history, Path("out.wmtkhist").read_bytes())

    def labelled(self):
        """The sphere with a label per face (Int64) and texture coordinates per corner."""
        mesh = sphere()
        F = mesh["cells"]["triangle"]["connectivity"]
        uv = mesh["V"][F][:, :, :2].reshape(len(F), 6)
        mesh["cells"]["triangle"]["attributes"] = {
            "label": {"values": (np.arange(len(F)) % 5).astype(np.int64).reshape(-1, 1)},
            "uv": {"values": uv}}
        return mesh

    def assert_mesh_equal(self, a, b):
        np.testing.assert_array_equal(a["V"], b["V"])
        self.assertEqual(a["cells"].keys(), b["cells"].keys())
        for cell, block in a["cells"].items():
            np.testing.assert_array_equal(block["connectivity"], b["cells"][cell]["connectivity"])
            for name, field in block.get("attributes", {}).items():
                other = b["cells"][cell]["attributes"][name]
                self.assertEqual(field["values"].dtype, other["values"].dtype)
                np.testing.assert_array_equal(field["values"], other["values"])

    def test_tracking_on_the_memory_route(self):
        tracking = getattr(wm, TRACKING)
        remeshed, report = wm.isotropic_remeshing(
            {**REMESH, "input": "in", "history_output": "x"}, {"in": sphere()})
        history = report["history"]

        # info: the report of the map the bytes describe.
        outputs, info = tracking({"history": history, "operation": "info"}, {})
        self.assertEqual(outputs, {})
        self.assertGreater(info["edits"], 0)
        self.assertEqual(info["build_warnings"]["total"], 0)
        self.assertLess(info["round_trip_max_displacement"], 1e-8)

        # transfer: the fields of the mesh given onto the output, returned as a mesh in the
        # conventions of the mesh files -- a label per face, uv six columns -- that write_mesh
        # and read_mesh keep.
        outputs, transferred = tracking(
            {"history": history, "operation": "transfer", "input": "in"}, {"in": self.labelled()})
        out = outputs["mesh"]
        triangles = out["cells"]["triangle"]
        np.testing.assert_array_equal(
            triangles["connectivity"], remeshed["mesh"]["cells"]["triangle"]["connectivity"])
        fields = triangles["attributes"]
        self.assertEqual(fields["uv"]["values"].shape, (len(triangles["connectivity"]), 6))
        self.assertEqual(fields["label"]["values"].dtype, np.dtype("int64"))
        source = fields["input_face"]["values"][:, 0]
        self.assertTrue((source >= 0).all())
        np.testing.assert_array_equal(fields["label"]["values"][:, 0], source % 5)
        self.assertEqual(transferred["to_input_warnings"]["total"], 0)
        wm.write_mesh("transferred.msh", out)
        self.assert_mesh_equal(wm.read_mesh("transferred.msh"), out)
        os.remove("transferred.msh")

        # What the memory route refuses: a file name for the history -- even of a file there --
        # a transfer without its input, map.
        wm.write_history("h.wmtkhist", history)
        with self.assertRaisesRegex(RuntimeError, "not a file name"):
            tracking({"history": "h.wmtkhist", "operation": "info"}, {})
        with self.assertRaisesRegex(RuntimeError, "needs input"):
            tracking({"history": history, "operation": "transfer"}, {"in": self.labelled()})
        with self.assertRaisesRegex(RuntimeError, "only info, transfer, features and volume"):
            tracking({"history": history, "operation": "map"}, {})
        self.assertEqual([p.name for p in Path.cwd().iterdir()], ["h.wmtkhist"])

    def test_damaged_history_raises(self):
        # Damaged bytes raise a Python exception: cut short anywhere, or a byte changed.
        tracking = getattr(wm, TRACKING)
        _, report = wm.qslim({"input": "in", "target_rel": 0.5, "history_output": "x"},
                             {"in": sphere()})
        history = report["history"]
        tracking({"history": history, "operation": "info", "scaffold": "ring",
                  "smoothing": "barycentric"}, {})
        rng = np.random.default_rng(1)
        raised = 0
        for n in sorted(set(rng.integers(0, len(history), 40).tolist())):
            with self.assertRaises(RuntimeError):
                tracking({"history": history[:n], "operation": "info"}, {})
        for _ in range(60):
            damaged = bytearray(history)
            damaged[int(rng.integers(0, len(damaged)))] ^= int(rng.integers(1, 256))
            try:
                tracking({"history": bytes(damaged), "operation": "info", "scaffold": "ring",
                          "smoothing": "barycentric"}, {})
            except RuntimeError:
                raised += 1
        self.assertGreater(raised, 0)
        # One that passed every bound and crashed the map: an embed without the positions of
        # the vertices it brings.
        varint = lambda n: bytes([n])  # below 128, one byte
        point = lambda *p: struct.pack("<3d", *p)
        crafted = (b"WMTKHIST" + struct.pack("<IB", 7, 3)
                   + varint(3) + b"\x01" + point(0, 0, 0) + b"\x01" + point(1, 0, 0)
                   + b"\x01" + point(0, 1, 0)
                   + varint(1) + b"\x01" + bytes([0, 1, 2]) + varint(0)
                   + varint(1) + bytes([9, 1, 5, 6, 7, 1, 0, 0]) + varint(0)
                   + bytes([0, 0, 0]))
        with self.assertRaisesRegex(RuntimeError, "is corrupt"):
            tracking({"history": crafted, "operation": "info"}, {})

    def test_points_stay_where_a_collapse_moves_its_survivor_along_a_curve(self):
        # Two flat sheets that cross, simplified: the vertices of the line they share collapse to
        # the middle of their edges. The points beside it used to ride along with them, by up to
        # 12% of the diagonal, though the sheets stay flat.
        n = 21
        x, y = (c.ravel() for c in np.meshgrid(np.linspace(0, 6, n), np.linspace(0, 6, n),
                                               indexing="ij"))
        a = (np.arange(n - 1)[:, None] * n + np.arange(n - 1)).ravel()
        F = np.r_[np.c_[a, a + n, a + n + 1], np.c_[a, a + n + 1, a + 1]]
        V, first, where = np.unique(
            np.round(np.r_[np.c_[x, y, 0 * x], np.c_[x, 0 * x + 3, y - 3]], 9), axis=0,
            return_index=True, return_inverse=True)
        F = where.reshape(-1)[np.r_[F, F + n * n]].astype(np.int64)
        diagonal = np.linalg.norm(V.max(axis=0) - V.min(axis=0))
        out, report = wm.shortest_edge_collapse(
            {"input": "in", "history_output": "x", "num_threads": 0, "eps_rel": 2e-3,
             "target_edge_length": 0.15 * diagonal},
            {"in": {"V": V, "cells": {"triangle": {"connectivity": F}}}})
        W = next(m for m in out.values() if "V" in m)
        W, G = W["V"], W["cells"]["triangle"]["connectivity"]
        self.assertLess(len(G), len(F) // 4)
        rng = np.random.default_rng(2)
        for patch in ("both_stars", "removed_star"):
            t = wm.Tracking(report["history"], collapse_patch=patch)
            self.assertEqual(t.build_warnings["total"], 0)
            for go, P, X, Q, Y in ((t.to_output, V, F, W, G), (t.to_input, W, G, V, F)):
                faces = np.repeat(np.arange(len(X)), 20)
                bary = random_bary(rng, len(faces), 3)
                f, b = go(faces, bary)
                self.assertTrue((f >= 0).all())
                moved = np.linalg.norm(np.einsum("nk,nkd->nd", b, Q[Y[f]])
                                       - np.einsum("nk,nkd->nd", bary, P[X[faces]]), axis=1)
                self.assertLess(moved.max() / diagonal, 0.04)

    def test_transfer_onto_a_tet_mesh_in_memory(self):
        tracking = getattr(wm, TRACKING)
        meshed, report = wm.tetwild(
            {"input": "in", "simplify": False, "max_iterations": 1, "num_threads": 1,
             "history_output": "x"}, {"in": sphere()})
        outputs, _ = tracking(
            {"history": report["history"], "operation": "transfer", "input": "in",
             "tet_mesh": "tets"},
            {"in": self.labelled(), "tets": meshed["mesh"]})
        tet = outputs["tet_mesh"]
        np.testing.assert_array_equal(tet["V"], meshed["mesh"]["V"])
        np.testing.assert_array_equal(
            tet["cells"]["tetrahedron"]["connectivity"],
            meshed["mesh"]["cells"]["tetrahedron"]["connectivity"])
        # The tracked surface on the tet mesh's own vertices, every face where it came from.
        surface = outputs["mesh"]["cells"]["triangle"]
        triangles = tet["cells"]["triangle"]
        # tetwild writes its tracked faces as its face tags, in its own order: each face of the
        # surface is on the row with its corners, and no row is added, nor left without one.
        corners = lambda V, F: [tuple(sorted(map(tuple, V[f]))) for f in F]
        self.assertEqual(
            len(triangles["connectivity"]),
            len(meshed["mesh"]["cells"]["triangle"]["connectivity"]))
        self.assertEqual(
            sorted(corners(tet["V"], triangles["connectivity"])),
            sorted(corners(outputs["mesh"]["V"], surface["connectivity"])))
        self.assertTrue((triangles["attributes"]["input_face"]["values"] >= 0).all())
        np.testing.assert_array_equal(
            triangles["attributes"]["label"]["values"][:, 0],
            triangles["attributes"]["input_face"]["values"][:, 0] % 5)
        wm.write_mesh("tet.msh", tet)
        self.assert_mesh_equal(wm.read_mesh("tet.msh"), tet)

    def test_tracking_on_the_file_route(self):
        # The same through files: the history the producer wrote, the input written by
        # write_mesh with its fields, the output read back by read_mesh.
        tracking = getattr(wm, TRACKING)
        write_obj("in.obj", sphere())
        wm.isotropic_remeshing({**REMESH, "application": "isotropic_remeshing",
                                "input": str(Path("in.obj").resolve()),
                                "output": str(Path("out.obj").resolve()),
                                "history_output": str(Path("out.wmtkhist").resolve())})
        wm.write_mesh("labelled.msh", self.labelled())
        tracking({"application": TRACKING, "history": str(Path("out.wmtkhist").resolve()),
                  "operation": "transfer", "input": str(Path("labelled.msh").resolve()),
                  "output": str(Path("transferred.msh").resolve())})
        out = wm.read_mesh("transferred.msh")
        fields = out["cells"]["triangle"]["attributes"]
        self.assertEqual(fields["uv"]["values"].shape[1], 6)
        np.testing.assert_array_equal(
            fields["label"]["values"][:, 0], fields["input_face"]["values"][:, 0] % 5)
        # Bytes for the history on the file route are refused: there it names a file.
        with self.assertRaisesRegex(RuntimeError, "history is a file on the file route"):
            tracking({"application": TRACKING, "history": wm.read_history("out.wmtkhist")})

    def test_bytes_in_options_stay_bytes(self):
        # pybind11_json would turn bytes into base64 text; the bindings pass them as binary,
        # which a string option refuses instead of taking as a file name.
        with self.assertRaises(RuntimeError):
            wm.qslim({"input": "in", "target_rel": 0.5, "history_output": b"recorded"},
                     {"in": sphere()})
        self.assertEqual(list(Path.cwd().iterdir()), [])


def random_bary(rng, n, k):
    """n points' barycentric coordinates in a k-corner face, inside it."""
    b = rng.random((n, k)) + 0.05
    return b / b.sum(axis=1, keepdims=True)


class Classes(unittest.TestCase):
    """wm.Tracking and wm.CurveTracking on histories the memory route returns."""

    @classmethod
    def setUpClass(cls):
        cls.surface_out, report = wm.isotropic_remeshing(
            {**REMESH, "input": "in", "history_output": "x"}, {"in": sphere()})
        cls.surface = report["history"]
        cls.tets, report = wm.tetwild(
            {"input": "in", "simplify": False, "max_iterations": 1, "num_threads": 1,
             "history_output": "x"}, {"in": sphere()})
        cls.tet = report["history"]
        cls.curves_out, report = wm.triwild({**TRIWILD, "history_output": "x"}, curves())
        cls.curves = report["history"]

    def setUp(self):
        self.rng = np.random.default_rng(3)

    def test_surface_round_trip_and_info(self):
        t = wm.Tracking(self.surface)
        self.assertFalse(t.output_by_vertices)
        self.assertFalse(t.input_by_vertices)
        np.testing.assert_array_equal(
            t.input_faces, sphere()["cells"]["triangle"]["connectivity"])
        out_F = self.surface_out["mesh"]["cells"]["triangle"]["connectivity"]
        np.testing.assert_array_equal(t.output_triangles, out_F)
        self.assertEqual(t.input_triangles.shape, t.input_faces.shape)
        # Input points to the output, faces of the output mesh, and back where they were.
        n = 500
        ids = self.rng.integers(0, len(t.input_faces), n)
        bary = random_bary(self.rng, n, 3)
        out_ids, out_bary = t.to_output(ids, bary)
        self.assertEqual(out_ids.shape, (n,))
        self.assertEqual(out_ids.dtype, np.int64)
        self.assertEqual(out_bary.shape, (n, 3))
        self.assertTrue(((out_ids >= 0) & (out_ids < len(out_F))).all())
        back_ids, back_bary = t.to_input(out_ids, out_bary)
        np.testing.assert_array_equal(back_ids, ids)
        np.testing.assert_allclose(back_bary, bary, atol=1e-8)
        # What info says of the same map: its warnings, and the output centroids' round trip
        # and drift, here computed through the class.
        _, info = getattr(wm, TRACKING)({"history": self.surface, "operation": "info"}, {})
        self.assertEqual(t.build_warnings, info["build_warnings"])
        k = len(out_F)
        self.assertEqual(info["centroids"], k)
        centroids = np.full((k, 3), 1 / 3)
        in_ids, in_bary = t.to_input(np.arange(k), centroids)
        self.assertEqual(int((in_ids < 0).sum()), info["round_trip_lost"])
        V_in, F_in = sphere()["V"], t.input_faces
        V_out = self.surface_out["mesh"]["V"]
        at_out = V_out[out_F].mean(axis=1)
        at_in = np.einsum("nk,nkd->nd", in_bary, V_in[F_in[in_ids]])
        edges = np.linalg.norm(V_out[out_F] - V_out[np.roll(out_F, -1, axis=1)], axis=2).mean()
        drift = np.linalg.norm(at_out - at_in, axis=1)
        self.assertAlmostEqual(info["drift"]["mean_length"], edges, places=12)
        self.assertAlmostEqual(info["drift"]["lengths"]["mean"], drift.mean() / edges, places=9)
        self.assertAlmostEqual(info["drift"]["lengths"]["max"], drift.max() / edges, places=9)

    def test_tet_output_by_vertices(self):
        # tetwild's output names a point on its tracked surface by three of its vertices.
        t = wm.Tracking(self.tet)
        self.assertTrue(t.output_by_vertices)
        n = 300
        ids = self.rng.integers(0, len(t.input_faces), n)
        bary = random_bary(self.rng, n, 3)
        out_ids, out_bary = t.to_output(ids, bary)
        self.assertEqual(out_ids.shape, (n, 3))
        self.assertTrue(((out_ids >= 0) & (out_ids < len(self.tets["mesh"]["V"]))).all())
        tracked = {tuple(sorted(f)) for f in t.output_triangles.tolist()}
        self.assertTrue(all(tuple(sorted(f)) in tracked for f in out_ids.tolist()))
        # Back, the vertices in another order, the coordinates following them.
        order = [2, 0, 1]
        back_ids, back_bary = t.to_input(out_ids[:, order], out_bary[:, order])
        np.testing.assert_array_equal(back_ids, ids)
        np.testing.assert_allclose(back_bary, bary, atol=1e-8)
        # Faces, not triplets, are refused for this output.
        with self.assertRaisesRegex(ValueError, r"\(n, 3\)"):
            t.to_input(out_ids[:, 0], out_bary)

    def test_low_parts(self):
        # A point given with low parts (bary + bary_lo in double-double) comes back with them;
        # with_lo=True adds the low parts of the image.
        t = wm.Tracking(self.tet)
        n = 200
        ids = self.rng.integers(0, len(t.input_faces), n)
        bary = random_bary(self.rng, n, 3)
        out_ids, out_bary, out_lo = t.to_output(ids, bary, with_lo=True)
        self.assertEqual(out_lo.shape, (n, 3))
        self.assertTrue(np.isfinite(out_lo).all())
        self.assertTrue((np.abs(out_lo) <= np.abs(out_bary) * 2.0**-52 + 1e-300).all())
        back_ids, back_bary, back_lo = t.to_input(
            out_ids, out_bary, bary_lo=out_lo, with_lo=True)
        np.testing.assert_array_equal(back_ids, ids)
        np.testing.assert_allclose(back_bary + back_lo, bary, atol=1e-14)
        # With warnings, the warnings come last.
        result = t.to_output(ids, bary, warnings=True, with_lo=True)
        self.assertEqual(len(result), 4)
        self.assertIsInstance(result[3], dict)
        with self.assertRaisesRegex(ValueError, r"\(n, 3\)"):
            t.to_output(ids, bary, bary_lo=np.zeros((n, 2)))

    def test_curve_round_trip_and_info(self):
        t = wm.CurveTracking(self.curves)
        self.assertTrue(t.output_by_vertices)
        self.assertEqual(t.input_segments.shape, (60 + 30, 2))
        n = 400
        ids = self.rng.integers(0, len(t.input_segments), n)
        bary = random_bary(self.rng, n, 2)
        out_ids, out_bary = t.to_output(ids, bary)
        self.assertEqual(out_ids.shape, (n, 2))
        edges = {tuple(sorted(e)) for e in t.output_segments.tolist()}
        self.assertTrue(all(tuple(sorted(e)) in edges for e in out_ids.tolist()))
        back_ids, back_bary = t.to_input(out_ids[:, ::-1], out_bary[:, ::-1])
        np.testing.assert_array_equal(back_ids, ids)
        np.testing.assert_allclose(back_bary, bary, atol=1e-8)
        # The feature points are those features reports, and info agrees on the map.
        tracking = getattr(wm, TRACKING)
        _, features = tracking({"history": self.curves, "operation": "features"}, {})
        np.testing.assert_array_equal(t.feature_points(), np.array(features["feature_points"]))
        self.assertEqual(t.feature_points().shape, (2, 2))
        _, info = tracking({"history": self.curves, "operation": "info"}, {})
        self.assertEqual(t.build_warnings, info["build_warnings"])
        self.assertEqual(info["midpoints"], len(t.output_segments))

    def test_curve_anchors_on_a_stroke_drawn_twice(self):
        # One drawing: a frame and a line drawn twice, the second stroke from x = 8 back to 3 with
        # other vertex spacing. triwild merges the two strokes where they lie on each other; with
        # anchors="arc_length" points on the merged curve map far along it (hundreds of eps),
        # with "nearest" each maps within the envelope of where it is.
        x, x2 = np.linspace(2, 8, 400), np.linspace(8, 3, 37)
        strokes = [np.array([[0, 0], [10, 0], [10, 6], [0, 6], [0, 0]], float),
                   np.c_[x, np.full(400, 3.0)], np.c_[x2, np.full(37, 3.0)]]
        start = np.cumsum([0] + [len(p) for p in strokes])
        V_in = np.concatenate(strokes)
        E_in = np.concatenate([np.c_[np.arange(len(p) - 1), np.arange(1, len(p))] + o
                               for p, o in zip(strokes, start)]).astype(np.int64)
        drawing = {"curves": {"V": np.c_[V_in, np.zeros(len(V_in))],
                              "cells": {"edge": {"connectivity": E_in}}}}
        options = {"input": ["curves"], "history_output": "x", "eps_rel": 2.5e-4,
                   "eps_simplify_rel": 1.25e-4, "length_rel": 0.05, "num_threads": 1,
                   "skip_winding_number": True}
        out, report = wm.triwild(options, drawing)
        V = out["mesh"]["V"][:, :2]
        E = out["mesh"]["cells"]["edge"]["connectivity"].astype(np.int64)
        t = np.arange(5) / 4
        ids, bary = np.repeat(E, 5, axis=0), np.tile(np.c_[1 - t, t], (len(E), 1))
        P = bary[:, :1] * V[ids[:, 0]] + bary[:, 1:] * V[ids[:, 1]]
        a, d = V_in[E_in[:, 0]], V_in[E_in[:, 1]] - V_in[E_in[:, 0]]
        u = np.clip(((P[:, None] - a) * d).sum(2) / np.maximum((d * d).sum(1), 1e-300), 0, 1)
        nearest = np.linalg.norm(a + u[..., None] * d - P[:, None], axis=2).min(1)

        def offset(anchors):
            seg, b = wm.CurveTracking(report["history"], anchors=anchors).to_input(ids, bary)
            self.assertTrue((seg >= 0).all())
            T = b[:, :1] * V_in[E_in[seg, 0]] + b[:, 1:] * V_in[E_in[seg, 1]]
            return (np.linalg.norm(T - P, axis=1) - nearest).max() / report["eps"]

        self.assertGreater(offset("arc_length"), 100)
        self.assertLess(offset("nearest"), 1)
        with self.assertRaisesRegex(ValueError, "anchors"):
            wm.CurveTracking(report["history"], anchors="both")
        # The component's option builds the same map.
        tracking = getattr(wm, TRACKING)
        steps = {a: tracking({"history": report["history"], "operation": "info", "anchors": a},
                             {})[1]["nearest_steps"] for a in ("arc_length", "nearest")}
        self.assertEqual(steps["arc_length"], 0)
        self.assertGreater(steps["nearest"], 0)

    def test_curve_anchors_on_a_stroke_that_runs_back_along_another(self):
        # A frame, a line from x = 1 to 9, and on it a stroke that runs from 3 out to 7 and back
        # to 4. The line stays, but triwild collapses the tip of the stroke back along it. With
        # anchors="nearest" the points the tip leaves behind map onto the line, where they are;
        # they used to go with the tip, up to 1000 eps away.
        def line(a, b, n):
            return np.c_[np.linspace(a, b, n), np.full(n, 3.0), np.zeros(n)]

        strokes = [np.array([[0, 0, 0], [10, 0, 0], [10, 6, 0], [0, 6, 0], [0, 0, 0]], float),
                   line(1, 9, 400), line(3, 7, 60), line(7, 4, 41)]
        start = np.cumsum([0] + [len(p) for p in strokes])
        V = np.concatenate(strokes)
        E = np.concatenate([np.c_[np.arange(len(p) - 1), np.arange(1, len(p))] + o
                            for p, o in zip(strokes, start)]).astype(np.int64)
        out, report = wm.triwild(
            {"input": ["curves"], "history_output": "x", "eps_rel": 2.5e-4,
             "eps_simplify_rel": 1.25e-4, "length_rel": 0.05, "num_threads": 1,
             "skip_winding_number": True},
            {"curves": {"V": V, "cells": {"edge": {"connectivity": E}}}})
        W = np.pad(out["mesh"]["V"][:, :2], ((0, 0), (0, 1)))
        t = np.arange(5) / 4
        ids, bary = np.repeat(np.arange(len(E)), 5), np.tile(np.c_[1 - t, t], (len(E), 1))
        P = np.einsum("nk,nkd->nd", bary, V[E[ids]])

        def moved(anchors):
            there, b = wm.CurveTracking(report["history"], anchors=anchors).to_output(ids, bary)
            self.assertTrue((there >= 0).all())
            return (np.linalg.norm(np.einsum("nk,nkd->nd", b, W[there]) - P, axis=1).max()
                    / report["eps"])

        self.assertGreater(moved("arc_length"), 100)
        self.assertLess(moved("nearest"), 1)

    def test_surface_anchors_on_two_sheets_that_lie_on_each_other(self):
        # Two sheets half an eps apart, with other vertices and borders: tetwild merges them where
        # it can. By default the points of a face merged into the other sheet's have no image, and
        # others map tens of eps along the sheet; with anchors="nearest" every point maps, near
        # where it is.
        eps_rel = 2e-3
        gap = 0.5 * eps_rel * 6 * 2**0.5

        def sheet(n, seed, size, corner):
            rng, h = np.random.default_rng(seed), size / (n - 1)
            x, y = np.meshgrid(np.linspace(0, size, n), np.linspace(0, size, n), indexing="ij")
            for c in (x, y):
                c[1:-1, 1:-1] += rng.uniform(-0.3 * h, 0.3 * h, (n - 2, n - 2))
            a = (np.arange(n - 1)[:, None] * n + np.arange(n - 1)).ravel()
            return (np.c_[x.ravel(), y.ravel(), np.zeros(n * n)] + corner,
                    np.r_[np.c_[a, a + n, a + n + 1], np.c_[a, a + n + 1, a + 1]])

        (V1, F1), (V2, F2) = sheet(17, 1, 6, [0, 0, 0]), sheet(10, 2, 4.8, [1, 0.5, gap])
        V, F = np.r_[V1, V2], np.r_[F1, F2 + len(V1)].astype(np.int64)
        out, report = wm.tetwild(
            {"input": ["s"], "history_output": "x", "eps_rel": eps_rel, "length_rel": 0.1,
             "num_threads": 1, "skip_winding_number": True, "max_iterations": 10},
            {"s": {"V": V, "cells": {"triangle": {"connectivity": F}}}})
        W, eps = out["mesh"]["V"], report["eps"]
        faces = np.repeat(np.arange(len(F)), 8)
        bary = random_bary(self.rng, len(faces), 3)

        def moved(tracking):
            """How far each input point maps from where it is, in eps, and each output point."""
            ids, b = tracking.to_output(faces, bary)
            ok = (ids >= 0).all(axis=1)
            P = np.einsum("nk,nkd->nd", bary, V[F[faces]])
            there = np.einsum("nk,nkd->nd", b[ok], W[ids[ok]])
            T = np.repeat(tracking.output_triangles, 40, axis=0)
            e = random_bary(self.rng, len(T), 3)
            f, a = tracking.to_input(T, e)
            self.assertTrue((f >= 0).all())
            back = np.einsum("nk,nkd->nd", a, V[F[f]]) - np.einsum("nk,nkd->nd", e, W[T])
            return (np.linalg.norm(there - P[ok], axis=1) / eps, (~ok).mean(),
                    np.linalg.norm(back, axis=1) / eps)

        to_output, lost, _ = moved(wm.Tracking(report["history"]))
        self.assertGreater(lost, 0.1)
        self.assertGreater(np.percentile(to_output, 99), 10)
        to_output, lost, to_input = moved(wm.Tracking(report["history"], anchors="nearest"))
        self.assertEqual(lost, 0)
        self.assertLess(np.percentile(to_output, 99), 3)
        self.assertLess(np.percentile(to_input, 99), 3)
        with self.assertRaisesRegex(ValueError, "anchors"):
            wm.Tracking(report["history"], anchors="both")
        # The component's option builds the same map: its fields and curves go through it too.
        tracking = getattr(wm, TRACKING)
        _, info = tracking(
            {"history": report["history"], "operation": "info", "anchors": "nearest"}, {})
        self.assertGreater(info["nearest_steps"], 0)

    def test_curve_low_parts(self):
        t = wm.CurveTracking(self.curves)
        n = 200
        ids = self.rng.integers(0, len(t.input_segments), n)
        bary = random_bary(self.rng, n, 2)
        out_ids, out_bary, out_lo = t.to_output(ids, bary, with_lo=True)
        self.assertEqual(out_lo.shape, (n, 2))
        self.assertTrue(np.isfinite(out_lo).all())
        back_ids, back_bary, back_lo = t.to_input(
            out_ids[:, ::-1], out_bary[:, ::-1], bary_lo=out_lo[:, ::-1], with_lo=True)
        np.testing.assert_array_equal(back_ids, ids)
        np.testing.assert_allclose(back_bary + back_lo, bary, atol=1e-14)
        res = t.to_output(ids, bary, warnings=True, with_lo=True)
        self.assertEqual(len(res), 4)
        self.assertIsInstance(res[3], dict)
        with self.assertRaisesRegex(ValueError, r"\(n, 2\)"):
            t.to_output(ids, bary, bary_lo=np.zeros((n, 3)))

    def test_unmappable_points(self):
        # -1 for no face, either way; an id beyond the input is no face either, and the
        # warnings of the call count both.
        t = wm.Tracking(self.surface)
        ids = np.array([0, -1, len(t.input_faces) + 5, 1])
        bary = np.full((4, 3), 1 / 3)
        out_ids, out_bary, warnings = t.to_output(ids, bary, warnings=True)
        np.testing.assert_array_equal(out_ids < 0, [False, True, True, False])
        self.assertTrue(np.isnan(out_bary[1]).all() and np.isnan(out_bary[2]).all())
        self.assertEqual(warnings["unlocated"], 2)
        self.assertEqual(warnings["total"], 2)
        self.assertEqual(len(t.to_output(ids, bary)), 2)
        back_ids, _ = t.to_input(out_ids, np.nan_to_num(out_bary))
        np.testing.assert_array_equal(back_ids, [0, -1, -1, 1])
        c = wm.CurveTracking(self.curves)
        out_ids, out_bary, warnings = c.to_output(np.array([-1, 0]), np.full((2, 2), 0.5),
                                                  warnings=True)
        np.testing.assert_array_equal(out_ids[0], [-1, -1])
        self.assertTrue((out_ids[1] >= 0).all())
        self.assertEqual(warnings["unlocated"], 1)
        back_ids, _ = c.to_input(np.array([[-1, -1], [0, 10 ** 6]]), np.full((2, 2), 0.5))
        np.testing.assert_array_equal(back_ids, [-1, -1])

    def test_wrong_shapes_and_dtypes_raise(self):
        t = wm.Tracking(self.surface)
        c = wm.CurveTracking(self.curves)
        ids, bary = np.array([0, 1]), np.full((2, 3), 1 / 3)
        with self.assertRaises(TypeError):
            t.to_output(ids.astype(np.float64), bary)
        with self.assertRaises(TypeError):
            t.to_output([0, 1], bary)
        with self.assertRaises(TypeError):
            t.to_output(ids, bary.astype(np.int64))
        with self.assertRaisesRegex(ValueError, r"\(n,\)"):
            t.to_output(np.zeros((2, 3), dtype=np.int64), bary)
        with self.assertRaisesRegex(ValueError, r"\(n, 3\)"):
            t.to_output(ids, np.full((2, 2), 0.5))
        with self.assertRaisesRegex(ValueError, r"\(n, 3\)"):
            t.to_output(ids, np.full((3, 3), 1 / 3))
        with self.assertRaisesRegex(ValueError, "-1 for none"):
            t.to_output(np.array([0, -2]), bary)
        with self.assertRaisesRegex(ValueError, r"\(n, 2\)"):
            c.to_input(np.array([0, 1]), np.full((2, 2), 0.5))
        with self.assertRaisesRegex(ValueError, r"\(n, 2\)"):
            c.to_output(np.array([0, 1]), bary)
        # Histories: not bytes, the other kind, damaged, or options that do not exist.
        with self.assertRaises(TypeError):
            wm.Tracking("history.wmtkhist")
        with self.assertRaisesRegex(ValueError, "CurveTracking"):
            wm.Tracking(self.curves)
        with self.assertRaisesRegex(ValueError, "with Tracking"):
            wm.CurveTracking(self.surface)
        with self.assertRaisesRegex(RuntimeError, "is corrupt|truncated"):
            wm.Tracking(self.surface[: len(self.surface) // 2])
        with self.assertRaisesRegex(RuntimeError, "is not a history"):
            wm.CurveTracking(b"not a history at all")
        with self.assertRaisesRegex(ValueError, "smoothing"):
            wm.Tracking(self.surface, smoothing="sharpen")
        with self.assertRaisesRegex(ValueError, "scaffold"):
            wm.Tracking(self.surface, scaffold="sphere")
        with self.assertRaisesRegex(ValueError, "collapse_patch"):
            wm.Tracking(self.surface, collapse_patch="one_star")

    def test_collapse_patch(self):
        # removed_star flattens only the removed vertex's star at each collapse: another map of
        # the same history, a bijection too -- points go to the output and come back -- and the
        # one the tracking component's collapse_patch gives.
        both = wm.Tracking(self.surface)
        removed = wm.Tracking(self.surface, collapse_patch="removed_star")
        n = 500
        ids = self.rng.integers(0, len(both.input_faces), n)
        bary = random_bary(self.rng, n, 3)
        out_ids, out_bary = removed.to_output(ids, bary)
        self.assertTrue((out_ids >= 0).all())
        back_ids, back_bary = removed.to_input(out_ids, out_bary)
        np.testing.assert_array_equal(back_ids, ids)
        np.testing.assert_allclose(back_bary, bary, atol=1e-8)
        # Another map: some points land elsewhere.
        both_ids, both_bary = both.to_output(ids, bary)
        self.assertTrue((both_ids != out_ids).any() or np.abs(both_bary - out_bary).max() > 1e-6)
        _, info = getattr(wm, TRACKING)(
            {"history": self.surface, "operation": "info", "collapse_patch": "removed_star"}, {})
        self.assertEqual(removed.build_warnings, info["build_warnings"])
        with tempfile.TemporaryDirectory(prefix="wmtk_python_tracking_patch_") as d:
            path = Path(d) / "surface.wmtkhist"
            wm.write_history(path, self.surface)
            for a, b in zip(wm.Tracking.load(path, collapse_patch="removed_star").to_output(
                    ids, bary), (out_ids, out_bary)):
                np.testing.assert_array_equal(a, b)

    def test_load_and_bytes_interoperate(self):
        # A history file, written by write_history or by the file route, loads as its bytes do,
        # and read_history gives bytes the constructors take.
        with tempfile.TemporaryDirectory(prefix="wmtk_python_tracking_classes_") as d:
            surface, curve = Path(d) / "surface.wmtkhist", Path(d) / "curves.wmtkhist"
            wm.write_history(surface, self.surface)
            wm.write_history(curve, self.curves)
            ids = self.rng.integers(0, 50, 100)
            bary = random_bary(self.rng, 100, 3)
            for t in [wm.Tracking.load(surface), wm.Tracking(wm.read_history(surface)),
                      wm.Tracking.load(str(surface), smoothing="flatten", scaffold="box")]:
                for a, b in zip(t.to_output(ids, bary),
                                wm.Tracking(self.surface).to_output(ids, bary)):
                    np.testing.assert_array_equal(a, b)
            bary2 = random_bary(self.rng, 100, 2)
            for a, b in zip(wm.CurveTracking.load(curve).to_output(ids, bary2),
                            wm.CurveTracking(wm.read_history(curve)).to_output(ids, bary2)):
                np.testing.assert_array_equal(a, b)
            with self.assertRaisesRegex(ValueError, "CurveTracking"):
                wm.Tracking.load(curve)
            with self.assertRaises(RuntimeError):
                wm.Tracking.load(Path(d) / "missing.wmtkhist")

    def test_threads_map_through_one_object(self):
        # Mapping releases the GIL and never writes to the map: two threads mapping through one
        # object get what one call alone gets.
        surface, curves = wm.Tracking(self.surface), wm.CurveTracking(self.curves)
        for t, k, n_ids in [(surface, 3, len(surface.input_faces)),
                            (curves, 2, len(curves.input_segments))]:
            batches = [(self.rng.integers(0, n_ids, 3000), random_bary(self.rng, 3000, k))
                       for _ in range(2)]
            serial = [t.to_output(ids, bary) for ids, bary in batches]
            results = [None, None]

            def work(i):
                for _ in range(5):
                    results[i] = t.to_output(*batches[i])

            threads = [threading.Thread(target=work, args=(i,)) for i in range(2)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            for got, expected in zip(results, serial):
                for a, b in zip(got, expected):
                    np.testing.assert_array_equal(a, b)


def tet_points(rng, mesh, n):
    """n points of a tet mesh: rows of its tets and barycentric coordinates inside them, and
    where they are."""
    T = mesh["cells"]["tetrahedron"]["connectivity"]
    tets = rng.integers(0, len(T), n)
    bary = random_bary(rng, n, 4)
    return tets, bary, at(mesh, tets, bary)


def at(mesh, tets, bary):
    """Where tet points are in a mesh."""
    T = mesh["cells"]["tetrahedron"]["connectivity"]
    return np.einsum("nk,nkd->nd", bary, mesh["V"][T[tets]])


class Volume(unittest.TestCase):
    """wm.VolumeTracking on the volume histories and meshes the memory route returns."""

    @classmethod
    def setUpClass(cls):
        # tetwild: the whole volume, one region, from history_input to history_output, the mesh
        # before the filter; its mesh is the part the filter keeps, inside the sphere.
        cls.tets, report = wm.tetwild({**VOLUME, "input": "in", "filter": "input"},
                                      {"in": icosphere()})
        cls.surface, cls.volume = report["history"], report["volume_history"]
        # simwild: two spheres that cross, four regions -- each sphere's inside, both, neither.
        cls.regions, report = wm.simwild(
            {**VOLUME, "input": ["a", "b"], "max_iterations": 2},
            {"a": icosphere(), "b": icosphere(radius=0.5, center=(0.4, 0, 0))})
        cls.regions_surface, cls.regions_volume = report["history"], report["volume_history"]

    def setUp(self):
        self.rng = np.random.default_rng(5)

    def tracking(self, **options):
        return wm.VolumeTracking(self.surface, self.volume, self.tets["history_input"],
                                 self.tets["history_output"], **options)

    def test_memory_route_returns_what_the_map_needs(self):
        # The volume history's bytes next to the surface history's, and the two meshes it maps
        # between; read_history and write_history move it to a file and back.
        self.assertEqual(self.volume[:8], b"WMTKVOLH")
        for key in ["mesh", "history_input", "history_output"]:
            self.assertIn("tetrahedron", self.tets[key]["cells"])
        self.assertIn("history_input", self.regions)
        with tempfile.TemporaryDirectory(prefix="wmtk_python_volume_") as d:
            wm.write_history(Path(d) / "v.wmtkvol", self.volume)
            self.assertEqual(wm.read_history(Path(d) / "v.wmtkvol"), self.volume)

    def test_round_trip(self):
        t = self.tracking()
        self.assertTrue(t.has_meshes)
        self.assertEqual(t.regions, [[]])
        self.assertEqual(t.tag_names, {})
        start, end = self.tets["history_input"], self.tets["history_output"]
        tets, bary, x = tet_points(self.rng, start, 2000)
        out_tets, out_bary = t.to_output(tets, bary)
        self.assertEqual(out_tets.dtype, np.int64)
        self.assertEqual(out_tets.shape, (2000,))
        self.assertEqual(out_bary.shape, (2000, 4))
        self.assertTrue((out_tets >= 0).all())
        y = at(end, out_tets, out_bary)
        self.assertGreater(int((np.linalg.norm(y - x, axis=1) > 0).sum()), 100)
        back_tets, back_bary = t.to_input(out_tets, out_bary)
        self.assertTrue((back_tets >= 0).all())
        np.testing.assert_allclose(at(start, back_tets, back_bary), x, atol=1e-9)
        # Positions: the same map.
        xyz, region = t.map_positions(x)
        np.testing.assert_allclose(xyz, y, atol=1e-12)
        self.assertTrue(set(region.tolist()) <= {-1, 0})
        back, back_region = t.map_positions(xyz, direction="to_input", regions=region)
        np.testing.assert_allclose(back, x, atol=1e-9)
        np.testing.assert_array_equal(back_region, region)
        stats = t.stats
        self.assertGreater(stats["built"], 0)
        self.assertEqual(stats["failed"], 0)
        self.assertEqual(stats["region_changed"], 0)

    def test_volume_low_parts(self):
        t = self.tracking()
        start, end = self.tets["history_input"], self.tets["history_output"]
        tets, bary, x = tet_points(self.rng, start, 300)
        out_tets, out_bary, out_lo = t.to_output(tets, bary, with_lo=True)
        self.assertEqual(out_lo.shape, (300, 4))
        self.assertTrue(np.isfinite(out_lo).all())
        back_tets, back_bary, back_lo = t.to_input(
            out_tets, out_bary, bary_lo=out_lo, with_lo=True)
        self.assertTrue((back_tets >= 0).all())
        np.testing.assert_allclose(at(start, back_tets, back_bary + back_lo), x, atol=1e-9)
        xyz, region, xyz_lo = t.map_positions(x, with_lo=True)
        self.assertEqual(xyz_lo.shape, (300, 3))
        self.assertTrue(np.isfinite(xyz_lo).all())
        back, back_region, back_xyz_lo = t.map_positions(
            xyz, direction="to_input", regions=region, xyz_lo=xyz_lo, with_lo=True)
        np.testing.assert_allclose(back + back_xyz_lo, x, atol=1e-9)
        np.testing.assert_array_equal(back_region, region)
        with self.assertRaisesRegex(ValueError, r"\(n, 4\)"):
            t.to_output(tets, bary, bary_lo=np.zeros((300, 3)))
        with self.assertRaisesRegex(ValueError, r"\(n, 3\)"):
            t.map_positions(x, xyz_lo=np.zeros((300, 2)))

    def test_regions_kept(self):
        # Each point lands in a tet of its own region -- the same tags -- and comes back.
        start, end = self.regions["history_input"], self.regions["mesh"]
        t = wm.VolumeTracking(self.regions_surface, self.regions_volume, start, end)
        self.assertEqual(sorted(t.regions), [[], [0], [0, 1], [1]])
        labels = start["cells"]["tetrahedron"]["attributes"]["tags"]["labels"]
        self.assertEqual(sorted(t.tag_names.values()), sorted(labels[:2]))
        tets, bary, x = tet_points(self.rng, start, 2000)
        out_tets, out_bary = t.to_output(tets, bary)
        self.assertTrue((out_tets >= 0).all())
        tags = lambda mesh, rows: mesh["cells"]["tetrahedron"]["attributes"]["tags"]["values"][rows]
        np.testing.assert_array_equal(tags(end, out_tets), tags(start, tets))
        back_tets, back_bary = t.to_input(out_tets, out_bary)
        np.testing.assert_array_equal(tags(start, back_tets), tags(start, tets))
        np.testing.assert_allclose(at(start, back_tets, back_bary), x, atol=1e-6)
        self.assertEqual(t.stats["region_changed"], 0)

    def test_no_tet_and_not_a_number(self):
        # -1 for no tet, and NaN coordinates: for no point given, and for a point outside the
        # mesh it is mapped to -- tetwild's filtered mesh, the part inside the sphere.
        t = wm.VolumeTracking(self.surface, self.volume, self.tets["history_input"],
                              self.tets["mesh"])
        start = self.tets["history_input"]
        tets, bary, x = tet_points(self.rng, start, 3000)
        r = np.linalg.norm(x, axis=1)
        out_tets, out_bary = t.to_output(tets, bary)
        self.assertTrue((out_tets[r < 0.6] >= 0).all())
        self.assertTrue((out_tets[r > 0.75] == -1).all())
        self.assertTrue(np.isnan(out_bary[out_tets < 0]).all())
        self.assertFalse(np.isnan(out_bary[out_tets >= 0]).any())
        n_tets = len(start["cells"]["tetrahedron"]["connectivity"])
        given = np.array([-1, n_tets, 0, 0])
        weights = np.full((4, 4), 0.25)
        weights[3, 1] = np.nan
        out_tets, out_bary = self.tracking().to_output(given, weights)
        np.testing.assert_array_equal(out_tets < 0, [True, True, False, True])
        self.assertTrue(np.isnan(out_bary[[0, 1, 3]]).all())
        # A position that is not a number comes back as it is.
        xyz, region = self.tracking().map_positions(np.array([[np.nan, 0, 0], [0.1, 0.2, 0.3]]))
        self.assertTrue(np.isnan(xyz[0, 0]))
        self.assertTrue(np.isfinite(xyz[1]).all())

    def test_positions_without_meshes(self):
        # The histories alone map positions as the map with the meshes does; tet points need
        # the meshes.
        alone = wm.VolumeTracking(self.surface, self.volume)
        self.assertFalse(alone.has_meshes)
        _, _, x = tet_points(self.rng, self.tets["history_input"], 1000)
        for a, b in zip(alone.map_positions(x), self.tracking().map_positions(x)):
            np.testing.assert_array_equal(a, b)
        with self.assertRaisesRegex(ValueError, "without the meshes"):
            alone.to_output(np.array([0]), np.full((1, 4), 0.25))
        # Kept operation maps or none, the same map.
        none = wm.VolumeTracking(self.surface, self.volume, cache_bytes=0)
        for a, b in zip(none.map_positions(x), alone.map_positions(x)):
            np.testing.assert_array_equal(a, b)
        self.assertEqual(none.stats["kept"], 0)

    def test_certify_off(self):
        # certify=False maps each point once, as given, and does not map it back: the same
        # points, to within the accuracy certify checks, and none stored with a further term. A
        # source_accuracy finer than doubles hold has certify store points with one (their low
        # parts), which shows both options reach the map.
        _, _, x = tet_points(self.rng, self.tets["history_input"], 1000)
        diagonal = np.linalg.norm(x.max(axis=0) - x.min(axis=0))
        fine = 2.0**-60
        on = wm.VolumeTracking(self.surface, self.volume, source_accuracy=fine)
        off = wm.VolumeTracking(self.surface, self.volume, certify=False, source_accuracy=fine)
        xyz_on, region_on, lo_on = on.map_positions(x, with_lo=True)
        xyz_off, region_off, lo_off = off.map_positions(x, with_lo=True)
        np.testing.assert_array_equal(region_off, region_on)
        np.testing.assert_allclose(xyz_off, xyz_on + lo_on, rtol=0, atol=2.0**-50 * diagonal)
        self.assertGreater(on.stats["tailed"], 0)
        self.assertTrue((lo_on != 0).any())
        self.assertEqual(off.stats["tailed"], 0)
        self.assertEqual(off.stats["uncertified"], 0)
        np.testing.assert_array_equal(lo_off, 0)
        # Back: with the further terms to about source_accuracy, below what doubles round to;
        # without them to a rounding.
        back, _, back_lo = on.map_positions(xyz_on, direction="to_input", regions=region_on,
                                            xyz_lo=lo_on, with_lo=True)
        np.testing.assert_allclose(back + back_lo, x, rtol=0, atol=2.0**-56 * diagonal)
        back, _ = off.map_positions(xyz_off, direction="to_input", regions=region_off)
        np.testing.assert_allclose(back, x, rtol=0, atol=1e-12)
        for bad in [0.0, -1.0, np.nan, np.inf]:
            with self.assertRaisesRegex(ValueError, "source_accuracy"):
                wm.VolumeTracking(self.surface, self.volume, source_accuracy=bad)

    def test_load_files_as_bytes(self):
        # The file route's files load to the map the bytes and meshes of the same files build.
        with tempfile.TemporaryDirectory(prefix="wmtk_python_volume_files_") as d:
            d = Path(d)
            write_obj(d / "in.obj", icosphere())
            out = d / "out"
            wm.tetwild({**VOLUME, "application": "tetwild", "input": [str(d / "in.obj")],
                        "output": str(out), "history_output": str(out) + ".wmtkhist",
                        "volume_history_output": str(out) + ".wmtkvol"})
            files = [str(out) + ".wmtkhist", str(out) + ".wmtkvol",
                     str(out) + "_history_input.msh", str(out) + "_history_output.msh"]
            loaded = wm.VolumeTracking.load(*files)
            built = wm.VolumeTracking(wm.read_history(files[0]), wm.read_history(files[1]),
                                      wm.read_mesh(files[2]), wm.read_mesh(files[3]))
            tets, bary, _ = tet_points(self.rng, wm.read_mesh(files[2]), 1000)
            for a, b in zip(loaded.to_output(tets, bary), built.to_output(tets, bary)):
                np.testing.assert_array_equal(a, b)
            with self.assertRaisesRegex(ValueError, "volume history first|first, then"):
                wm.VolumeTracking.load(files[1], files[0], files[2], files[3])
            with self.assertRaises(RuntimeError):
                wm.VolumeTracking.load(files[0], str(d / "missing.wmtkvol"), files[2], files[3])

    def test_threads_map_through_one_object(self):
        # Mapping releases the GIL and keeps what it builds under a lock: two threads mapping
        # through one object get what one call alone gets.
        t = self.tracking(cache_bytes=1 << 20)
        batches = [tet_points(self.rng, self.tets["history_input"], 2000)[:2] for _ in range(2)]
        serial = [self.tracking().to_output(*batch) for batch in batches]
        results = [[], []]

        def work(i):
            for _ in range(4):
                results[i].append(t.to_output(*batches[i]))

        threads = [threading.Thread(target=work, args=(i,)) for i in range(2)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        for got, expected in zip(results, serial):
            self.assertEqual(len(got), 4)
            for call in got:
                for a, b in zip(call, expected):
                    np.testing.assert_array_equal(a, b)

    def test_damaged_and_mismatched_histories_raise(self):
        with self.assertRaises(RuntimeError):
            wm.VolumeTracking(self.surface, self.volume[: len(self.volume) // 2])
        with self.assertRaisesRegex(RuntimeError, "not a volume history"):
            wm.VolumeTracking(self.surface, b"not a history at all")
        rng = np.random.default_rng(2)
        raised = 0
        for _ in range(20):
            damaged = bytearray(self.volume)
            damaged[int(rng.integers(12, len(damaged)))] ^= int(rng.integers(1, 256))
            try:
                wm.VolumeTracking(self.surface, bytes(damaged)).map_positions(
                    np.zeros((1, 3)))
            except RuntimeError:
                raised += 1
        self.assertGreater(raised, 0)
        # The other kind, or another run's surface history.
        with self.assertRaisesRegex(ValueError, "first, then"):
            wm.VolumeTracking(self.volume, self.surface)
        with self.assertRaisesRegex(ValueError, "not a volume history"):
            wm.VolumeTracking(self.surface, self.surface)
        with self.assertRaisesRegex(RuntimeError, "surface history"):
            wm.VolumeTracking(self.regions_surface, self.volume)
        with self.assertRaisesRegex(ValueError, "VolumeTracking"):
            wm.Tracking(self.volume)
        with self.assertRaises(TypeError):
            wm.VolumeTracking("history.wmtkhist", self.volume)

    def test_wrong_shapes_and_dtypes_raise(self):
        t = self.tracking()
        tets, bary = np.array([0, 1]), np.full((2, 4), 0.25)
        with self.assertRaises(TypeError):
            t.to_output(tets.astype(np.float64), bary)
        with self.assertRaises(TypeError):
            t.to_output(tets, bary.astype(np.int64))
        with self.assertRaisesRegex(ValueError, r"\(n,\)"):
            t.to_output(np.zeros((2, 4), dtype=np.int64), bary)
        with self.assertRaisesRegex(ValueError, r"\(n, 4\)"):
            t.to_input(tets, np.full((2, 3), 1 / 3))
        with self.assertRaisesRegex(ValueError, "-1 for none"):
            t.to_output(np.array([0, -2]), bary)
        with self.assertRaises(TypeError):
            t.map_positions(np.zeros((2, 3), dtype=np.int64))
        with self.assertRaisesRegex(ValueError, r"\(n, 3\)"):
            t.map_positions(np.zeros((2, 2)))
        with self.assertRaisesRegex(ValueError, "direction"):
            t.map_positions(np.zeros((2, 3)), direction="sideways")
        with self.assertRaisesRegex(ValueError, "regions"):
            t.map_positions(np.zeros((2, 3)), regions=np.array([0, 1]))
        with self.assertRaisesRegex(ValueError, "one per position"):
            t.map_positions(np.zeros((2, 3)), regions=np.array([0]))
        with self.assertRaisesRegex(ValueError, "cache_bytes"):
            self.tracking(cache_bytes=-1)

    def test_tracking_volume_on_the_memory_route(self):
        # The tracking component's volume: on the bytes and the meshes of the call, its report.
        tracking = getattr(wm, TRACKING)
        options = {"history": self.surface, "volume_history": self.volume,
                   "operation": "volume", "samples": 300}
        outputs, report = tracking(
            {**options, "tet_mesh": "start", "output_tet_mesh": "end"},
            {"start": self.tets["history_input"], "end": self.tets["history_output"]})
        self.assertEqual(outputs, {})
        self.assertEqual(report["samples"], 300)
        self.assertEqual(report["located"], 300)
        self.assertEqual(report["regions_kept"], 300)
        self.assertGreater(report["moved"], 0)
        self.assertEqual(report["det_j"]["nonpositive"], 0)
        self.assertLess(report["round_trip"]["max"], 1e-9)
        self.assertEqual(report["stats"]["failed"], 0)
        # Without the meshes, every operation's map is built.
        _, built = tracking(options, {})
        self.assertEqual(built["stats"]["built"], built["operations"])
        # A file name for the volume history is refused, and map_volume altogether.
        with self.assertRaisesRegex(RuntimeError, "not a file name"):
            tracking({**options, "volume_history": "v.wmtkvol"}, {})
        with self.assertRaisesRegex(RuntimeError, "VolumeTracking"):
            tracking({**options, "operation": "map_volume"}, {})

    def test_volume_surfaces_round_trip(self):
        # A conforming cross of two planes mapped through tetwild's volume and back, with
        # sheets, regions, exact expansion tails and stats; works without the tet meshes too.
        t = wm.VolumeTracking(self.surface, self.volume)
        V_in = np.array([
            # Plane 0: z = 0.05 on [-0.6, 0.6]^2, split along x = 0.1
            [-0.6, -0.6, 0.05], [0.1, -0.6, 0.05], [0.6, -0.6, 0.05],
            [-0.6,  0.6, 0.05], [0.1,  0.6, 0.05], [0.6,  0.6, 0.05],
            # Plane 1: x = 0.1 on [-0.6, 0.6]^2, sharing seam vertices 1 and 4
            [0.1, -0.6, -0.6], [0.1, 0.6, -0.6],
            [0.1, -0.6,  0.6], [0.1, 0.6,  0.6],
        ], dtype=np.float64)
        F_in = np.array([
            [0, 1, 4], [0, 4, 3], [1, 2, 5], [1, 5, 4],  # sheet 0 (z = 0.05)
            [6, 1, 4], [6, 4, 7], [1, 8, 9], [1, 9, 4],  # sheet 1 (x = 0.1)
        ], dtype=np.int64)
        sheets_in = np.array([0, 0, 0, 0, 1, 1, 1, 1], dtype=np.int64)
        V_out, F_out, sheets_out, regions_out, tail_out, exact_out, st = t.surfaces_to_output(
            V_in, F_in, sheets=sheets_in, with_tail=True, with_exact=True, stats=True,
            strict=True)
        self.assertEqual(V_out.dtype, np.float64)
        self.assertEqual(F_out.dtype, np.int64)
        self.assertEqual(sheets_out.dtype, np.int64)
        self.assertEqual(regions_out.dtype, np.int64)
        self.assertEqual(tail_out.ndim, 3)
        self.assertEqual(tail_out.shape[0], len(V_out))
        self.assertEqual(tail_out.shape[2], 3)
        self.assertIsInstance(exact_out, dict)
        self.assertEqual(len(exact_out), st["exact_vertices"])
        self.assertEqual(st["ops_failed"], 0)
        self.assertEqual(st["skipped_flat_ops"], 0)
        self.assertEqual(st["inconsistent_vertices"], 0)
        self.assertEqual(st["stage0_unresolved"], 0)
        self.assertLessEqual(st["stage0_exact"], st["stage0_checked"])
        self.assertEqual(st["emission_stage1_unresolved"], 0)
        self.assertEqual(st["emission_stage2_unresolved"], 0)
        self.assertEqual(st["weld_dropped_triangles"], 0)
        self.assertEqual(st["triangulate_degenerate"], 0)
        self.assertEqual(st["triangulate_fan_fallback"], 0)
        self.assertIn("degenerate_in_doubles", st)
        self.assertIn("duplicate_vertices_in_doubles", st)
        self.assertGreater(st["ops_touched"], 0)
        self.assertGreater(len(F_out), len(F_in))
        self.assertEqual(set(sheets_out.tolist()), {0, 1})
        # The checks of the further terms on several threads: the same output, term for term.
        V_par, F_par, S_par, R_par, tail_par = t.surfaces_to_output(
            V_in, F_in, sheets=sheets_in, with_tail=True, num_threads=4)
        np.testing.assert_array_equal(V_par, V_out)
        np.testing.assert_array_equal(F_par, F_out)
        np.testing.assert_array_equal(S_par, sheets_out)
        np.testing.assert_array_equal(R_par, regions_out)
        np.testing.assert_array_equal(tail_par, tail_out)
        with self.assertRaisesRegex(ValueError, "num_threads"):
            t.surfaces_to_output(V_in, F_in, num_threads=-1)
        # Plain 4-tuple return without optional outputs agrees identically.
        V_plain, F_plain, S_plain, R_plain = t.surfaces_to_output(V_in, F_in, sheets=sheets_in)
        np.testing.assert_array_equal(V_plain, V_out)
        np.testing.assert_array_equal(F_plain, F_out)
        np.testing.assert_array_equal(S_plain, sheets_out)
        np.testing.assert_array_equal(R_plain, regions_out)
        # Round-trip back to input planes using exact expansion tails and exact points. The
        # tails are the exact output rounded, so the map back cuts the planes a hair off the
        # pieces' faces they were cut on; on rare histories (tetwild on 4 threads gives a new
        # one each run; about 1 in 150 on Linux) cuts near those cuts leave vertices closer
        # together than any sum of doubles says (2^-1074), and those are written exactly
        # (sb["exact_vertices"]): strict still holds.
        V_back, F_back, sheets_back, regions_back, sb = t.surfaces_to_input(
            V_out, F_out, sheets=sheets_out, regions=regions_out, V_tail=tail_out,
            V_exact=exact_out, stats=True, strict=True)
        self.assertEqual(sb["ops_failed"], 0)
        self.assertEqual(sb["inconsistent_vertices"], 0)
        self.assertEqual(set(sheets_back.tolist()), {0, 1})
        v0 = np.unique(F_back[sheets_back == 0])
        v1 = np.unique(F_back[sheets_back == 1])
        self.assertLess(np.abs(V_back[v0, 2] - 0.05).max(), 1e-13)
        self.assertLess(np.abs(V_back[v1, 0] - 0.1).max(), 1e-13)
        # 2D V_tail (n, 3) also accepted.
        tail_2d = tail_out[:, 0, :] if tail_out.shape[1] > 0 else np.zeros_like(V_out)
        V_b2, _, _, _ = t.surfaces_to_input(V_out, F_out, sheets=sheets_out, V_tail=tail_2d)
        self.assertEqual(V_b2.shape[1], 3)
        # Huge triangle & far 1e300 vertex stay bounded in time and memory.
        V_far = np.array([
            [-20.0, -20.0, 10.0], [20.0, -10.0, 12.0], [0.0, 20.0, 15.0],
            [1e300, -1e300, 1e300],
        ], dtype=np.float64)
        F_far = np.array([[0, 1, 2], [0, 1, 3]], dtype=np.int64)
        _, F_far_out, _, _, st_far = t.surfaces_to_output(V_far, F_far, stats=True, strict=True)
        self.assertEqual(st_far["ops_touched"], 0)
        self.assertEqual(len(F_far_out), 2)
        # Validation checks (including non-finite inputs: must raise ValueError, never SIGFPE).
        with self.assertRaisesRegex(ValueError, "finite"):
            V_nan = V_in.copy()
            V_nan[0, 0] = np.nan
            t.surfaces_to_output(V_nan, F_in)
        with self.assertRaisesRegex(ValueError, "finite"):
            V_inf = np.vstack([V_in, [[np.inf, 0.0, 0.0]]])  # unused non-finite vertex
            t.surfaces_to_output(V_inf, F_in)
        with self.assertRaisesRegex(ValueError, "finite"):
            t_nan = np.zeros_like(V_in)
            t_nan[0, 1] = np.nan
            t.surfaces_to_output(V_in, F_in, V_tail=t_nan)
        with self.assertRaisesRegex(ValueError, "finite"):
            t_inf3 = np.zeros((len(V_in), 2, 3), dtype=np.float64)
            t_inf3[0, 1, 2] = -np.inf
            t.surfaces_to_output(V_in, F_in, V_tail=t_inf3)
        with self.assertRaisesRegex(ValueError, "finite"):
            t.map_positions(np.zeros((2, 3)), xyz_lo=np.array([[np.nan, 0.0, 0.0], [0.0, 0.0, 0.0]]))
        with self.assertRaisesRegex(ValueError, "finite"):
            t.map_positions(np.zeros((2, 3)), xyz_lo=np.array([[np.inf, 0.0, 0.0], [0.0, 0.0, 0.0]]))
        with self.assertRaises(TypeError):
            t.surfaces_to_output(V_in.astype(np.int64), F_in)
        with self.assertRaises(TypeError):
            t.surfaces_to_output(V_in, F_in.astype(np.float64))
        with self.assertRaisesRegex(ValueError, r"\(n, 3\)"):
            t.surfaces_to_output(V_in[:, :2], F_in)
        with self.assertRaisesRegex(ValueError, r"\(m, 3\)"):
            t.surfaces_to_output(V_in, F_in[:, :2])
        with self.assertRaisesRegex(ValueError, "out of range"):
            t.surfaces_to_output(V_in, np.array([[0, 1, 999]], dtype=np.int64))
        with self.assertRaisesRegex(ValueError, "sheets"):
            t.surfaces_to_output(V_in, F_in, sheets=np.array([0], dtype=np.int64))
        with self.assertRaisesRegex(ValueError, "regions"):
            t.surfaces_to_output(V_in, F_in, regions=np.full(len(F_in), 99, dtype=np.int64))
        with self.assertRaisesRegex(ValueError, "V_tail"):
            t.surfaces_to_output(V_in, F_in, V_tail=np.zeros((len(V_in), 2)))

    def test_volume_surfaces_exact_points(self):
        # A vertex no sum of doubles says goes in and comes out exactly (V_exact, with_exact):
        # a small fan on z = 0.05 whose centre is two vertices 2**-1100 apart, the second given
        # only by V_exact. There and back, strictly: they stay apart, no triangle flat or lost.
        t = wm.VolumeTracking(self.surface, self.volume)
        cx, cy, cz, h = 0.3, 0.2, 0.05, 2.0**-20
        V_in = np.array([
            [cx - h, cy - h, cz], [cx + h, cy - h, cz], [cx + h, cy + h, cz],
            [cx - h, cy + h, cz], [cx, cy, cz], [cx, cy, cz],
        ], dtype=np.float64)
        F_in = np.array([
            [0, 1, 4], [1, 2, 5], [2, 3, 5], [3, 0, 4], [1, 5, 4], [3, 4, 5],
        ], dtype=np.int64)
        c2 = (Fraction(cx) + Fraction(1, 2**1100), Fraction(cy), Fraction(cz))
        V_ex = {5: c2}

        def exact_points(V, tail, ex):
            pts = []
            for i in range(len(V)):
                if i in ex:
                    pts.append(tuple(ex[i]))
                else:
                    pts.append(tuple(Fraction(V[i, d]) + sum(Fraction(x) for x in tail[i, :, d])
                                     for d in range(3)))
            return pts

        def check(V, F, tail, ex, n_tris):
            self.assertIsInstance(ex, dict)
            for xyz in ex.values():
                self.assertEqual(len(xyz), 3)
                self.assertTrue(all(isinstance(x, Fraction) for x in xyz))
            pts = exact_points(V, tail, ex)
            self.assertEqual(len(set(pts)), len(pts))  # no two vertices on one point
            self.assertGreaterEqual(len(F), n_tris)  # no triangle lost
            for a, b, c in F:  # none flat
                u = [pts[b][d] - pts[a][d] for d in range(3)]
                w = [pts[c][d] - pts[a][d] for d in range(3)]
                n = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2],
                     u[0] * w[1] - u[1] * w[0])
                self.assertNotEqual(n, (0, 0, 0))

        V_out, F_out, s_out, r_out, tail_out, ex_out, st = t.surfaces_to_output(
            V_in, F_in, V_exact=V_ex, with_tail=True, with_exact=True, stats=True, strict=True)
        self.assertGreaterEqual(st["exact_vertices"], 1)
        self.assertEqual(st["exact_vertices"], len(ex_out))
        check(V_out, F_out, tail_out, ex_out, len(F_in))
        V_b, F_b, s_b, r_b, tail_b, ex_b, sb = t.surfaces_to_input(
            V_out, F_out, sheets=s_out, regions=r_out, V_tail=tail_out, V_exact=ex_out,
            with_tail=True, with_exact=True, stats=True, strict=True)
        check(V_b, F_b, tail_b, ex_b, len(F_in))
        # the two centres back near where they were, apart
        near = [i for i in range(len(V_b)) if np.abs(V_b[i] - [cx, cy, cz]).max() < 1e-12]
        self.assertGreaterEqual(len(near), 2)
        # without with_exact the tuple is as before; V_exact is checked
        self.assertEqual(len(t.surfaces_to_output(V_in, F_in, V_exact=V_ex)), 4)
        with self.assertRaisesRegex(TypeError, "V_exact"):
            t.surfaces_to_output(V_in, F_in, V_exact=[c2])
        with self.assertRaisesRegex(ValueError, "out of range"):
            t.surfaces_to_output(V_in, F_in, V_exact={6: c2})
        with self.assertRaisesRegex(ValueError, "x, y, z"):
            t.surfaces_to_output(V_in, F_in, V_exact={5: c2[:2]})


if __name__ == "__main__":
    unittest.main()
