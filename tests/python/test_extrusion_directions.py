"""TetWild's check_extrusion_directions on the memory route.

The returned surface (outputs["extrusion_directions"]) and its fields, the orientation it keeps,
what an infeasible or non-manifold surface gives, the veto, and the option off. Small inputs, each
run a second or two. Needs NumPy; also runnable with Python's standard-library unittest runner.
"""

import os
import tempfile
import unittest
from pathlib import Path

import numpy as np
import wildmeshing as wm

EPS = 1e-3

# The C1 pipeline's options.
BASE = {
    "application": "tetwild",
    "input": ["s"],
    "filter": "none",
    "preserve_topology": True,
    "simplify": False,
    "check_surface_folds": True,
    "check_extrusion_directions": True,
    "length_rel": 0.1,
    "num_threads": 2,
}


def icosphere(n_sub=2, radius=1.0):
    """Unit icosphere, faces outward."""
    t = (1.0 + 5 ** 0.5) / 2.0
    V = [[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t], [0, -1, -t],
         [0, 1, -t], [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]]
    F = [[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4],
         [11, 10, 2], [10, 7, 6], [7, 1, 8], [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9],
         [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]]
    V = [np.array(v, float) / np.linalg.norm(v) for v in V]
    for _ in range(n_sub):
        cache = {}
        G = []

        def mid(a, b):
            key = (min(a, b), max(a, b))
            if key not in cache:
                m = V[a] + V[b]
                V.append(m / np.linalg.norm(m))
                cache[key] = len(V) - 1
            return cache[key]

        for a, b, c in F:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            G += [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
        F = G
    return np.array(V) * radius, np.array(F, dtype=np.int64)


def box(lo, hi):
    """Closed box [lo, hi], faces outward."""
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    V = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    F = [(1, 4, 3), (1, 3, 2), (5, 6, 7), (5, 7, 8), (1, 2, 6), (1, 6, 5),
         (4, 8, 7), (4, 7, 3), (1, 5, 8), (1, 8, 4), (2, 3, 7), (2, 7, 6)]
    return np.array(V, float), np.array(F, dtype=np.int64) - 1


def touching_spheres():
    """Two spheres, the second the first mirrored, sharing one vertex at the origin, where their
    normals are opposite: no extrusion direction exists there."""
    V, F = icosphere(2)
    # Rotate vertex 0 to the south pole, then lift the sphere onto the origin.
    v0 = V[0]
    z = np.array([0.0, 0.0, -1.0])
    axis = np.cross(v0, z)
    s, c = np.linalg.norm(axis), v0 @ z
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    V = V @ (np.eye(3) + K + K @ K * ((1 - c) / s ** 2)).T
    V[:, 2] += 1.0
    V[0] = 0
    W = V.copy()
    W[:, 2] *= -1
    G = F[:, [0, 2, 1]] + len(V)
    G[G == len(V)] = 0
    return np.vstack([V, W]), np.vstack([F, G])


def run(V, F, **opts):
    params = dict(BASE)
    params.update(opts)
    meshes = {"s": {"V": np.ascontiguousarray(V, dtype=float),
                    "cells": {"triangle": {"connectivity": np.ascontiguousarray(F, dtype=np.int64)}}}}
    return wm.wildmeshing(params, meshes)


def directions(outputs):
    """The returned surface: V, F, and per vertex direction, margin, feasible, tet_vertex_id."""
    e = outputs["extrusion_directions"]
    a = e["vertex_attributes"]
    return (np.asarray(e["V"]), np.asarray(e["cells"]["triangle"]["connectivity"]),
            np.asarray(a["extrusion_direction"]["values"]),
            np.asarray(a["extrusion_margin"]["values"]).ravel(),
            np.asarray(a["extrusion_feasible"]["values"]).ravel(),
            np.asarray(a["tet_vertex_id"]["values"]).ravel())


def margins(V, F, D):
    """Per vertex, the smallest dot product of its direction with its faces' unit normals."""
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.linalg.norm(n, axis=1)[:, None]
    m = np.full(len(V), np.inf)
    for k in range(3):
        np.minimum.at(m, F[:, k], np.einsum("ij,ij->i", n, D[F[:, k]]))
    return m


def infeasible(V, F, eps):
    """The vertices of a closed, consistently oriented surface without a unit d such that
    d . n >= eps for each of their faces' unit normals n. Exact for eps > 0: the best d is then
    the sum of the normals, a normal, the sum of two, or the normal of the plane through three."""
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.linalg.norm(n, axis=1)[:, None]
    bad = []
    for v in np.unique(F):
        N = n[(F == v).any(axis=1)]
        C = [N.sum(0)] + list(N)
        for i in range(len(N)):
            for j in range(i + 1, len(N)):
                C.append(N[i] + N[j])
                for k in range(j + 1, len(N)):
                    c = np.cross(N[j] - N[i], N[k] - N[i])
                    C += [c, -c]
        C = np.array(C)
        L = np.linalg.norm(C, axis=1)
        C = C[L > 0] / L[L > 0, None]
        if (C @ N.T).min(axis=1).max() < eps * (1 - 1e-12):
            bad.append(int(v))
    return bad


def oriented(F):
    """The faces as a set of oriented triangles, each rotated to start at its least vertex."""
    return {tuple(np.roll(f, -int(np.argmin(f)))) for f in np.asarray(F).tolist()}


class ExtrusionDirections(unittest.TestCase):
    def check_surface(self, outputs, report, eps=EPS):
        """What holds on every run: the returned surface is the output mesh's triangle block,
        oriented alike, numbered by tet_vertex_id; margins and flags agree."""
        V, F, D, M, ok, ids = directions(outputs)
        Vt = np.asarray(outputs["mesh"]["V"])
        Ft = np.asarray(outputs["mesh"]["cells"]["triangle"]["connectivity"])
        self.assertEqual(len(np.unique(ids)), len(ids))
        self.assertTrue(np.array_equal(Vt[ids], V))
        self.assertEqual(oriented(ids[F]), oriented(Ft))
        self.assertEqual(report["#extrusion_directions"], len(V))
        self.assertEqual(report["extrusion_direction_failures"], int((ok == 0).sum()))
        # Every failure in exactly one class; success means none at all.
        self.assertEqual(
            report["extrusion_non_manifold_failures"] + report["extrusion_non_orientable_failures"]
            + report["extrusion_degenerate_failures"] + report["extrusion_manifold_failures"],
            report["extrusion_direction_failures"])
        self.assertEqual(report["extrusion_recovery_success"],
                         len(V) > 0 and report["extrusion_direction_failures"] == 0)
        self.assertTrue(np.allclose(np.linalg.norm(D, axis=1), 1))
        self.assertTrue(np.allclose(margins(V, F, D), M))
        self.assertTrue(np.all((M >= eps * (1 - 1e-12)) | (ok == 0)))
        return V, F, D, M, ok

    def test_sphere(self):
        V, F = icosphere()
        outputs, report = run(V, F)
        V, F, D, M, ok = self.check_surface(outputs, report)
        self.assertEqual(report["extrusion_direction_failures"], 0)
        self.assertEqual(report["extrusion_direction_failures_inserted"], 0)
        self.assertTrue(np.all(ok == 1))
        radial = np.einsum("ij,ij->i", D, V / np.linalg.norm(V, axis=1)[:, None])
        self.assertGreater(radial.min(), 0.99)

    def test_inward_sphere(self):
        V, F = icosphere()
        outputs, report = run(V, F[:, [0, 2, 1]])
        V, F, D, M, ok = self.check_surface(outputs, report)
        self.assertEqual(report["extrusion_direction_failures"], 0)
        radial = np.einsum("ij,ij->i", D, V / np.linalg.norm(V, axis=1)[:, None])
        self.assertLess(radial.max(), -0.99)

    def test_hollow_sphere(self):
        # A solid shell: the outer sphere faces out, the cavity's faces point into it. Each keeps
        # its orientation, the cavity's is not turned to face outward.
        Vo, Fo = icosphere(2, 1.0)
        Vi, Fi = icosphere(2, 0.5)
        V = np.vstack([Vo, Vi])
        F = np.vstack([Fo, Fi[:, [0, 2, 1]] + len(Vo)])
        outputs, report = run(V, F)
        V, F, D, M, ok = self.check_surface(outputs, report)
        self.assertEqual(report["extrusion_direction_failures"], 0)
        r = np.linalg.norm(V, axis=1)
        radial = np.einsum("ij,ij->i", D, V / r[:, None])
        self.assertGreater(radial[r > 0.75].min(), 0.99)
        self.assertLess(radial[r < 0.75].max(), -0.99)

    def test_infeasible_vertex(self):
        # Reported and returned, with the vertex flagged; thrown only with throw_on_fail.
        V, F = touching_spheres()
        outputs, report = run(V, F)
        V, F, D, M, ok = self.check_surface(outputs, report)
        self.assertGreaterEqual(report["extrusion_direction_failures"], 1)
        self.assertGreaterEqual(report["extrusion_direction_failures_inserted"], 1)
        # The touching vertex joins two fans.
        self.assertGreaterEqual(report["extrusion_pinched_vertices"], 1)
        self.assertLess(report["#iterations"], 80)
        bad = np.where(ok == 0)[0]
        # It is the touching vertex. tetwild does not pin such a vertex (holds_touching_sheets()):
        # it can slide along the spheres by about 0.035 before a face leaves the envelope. The
        # other input vertices are 0.27 or more from the origin.
        self.assertTrue(np.all(np.linalg.norm(V[bad], axis=1) < 0.05))
        self.assertTrue(np.all(M[bad] < EPS))
        with self.assertRaisesRegex(RuntimeError, "no feasible extrusion direction"):
            run(*touching_spheres(), throw_on_fail=True)

    def test_non_manifold(self):
        # Two boxes sharing an edge: four tracked faces at it. Its vertices fail, with a warning,
        # and nothing throws but throw_on_fail.
        Va, Fa = box((0, 0, 0), (1, 1, 1))
        Vb, Fb = box((1, 1, 0), (2, 2, 1))
        V, F = np.vstack([Va, Vb]), np.vstack([Fa, Fb + len(Va)])
        outputs, report = run(V, F)
        self.assertGreaterEqual(report["extrusion_non_manifold_edges"], 1)
        self.assertGreaterEqual(report["extrusion_direction_failures"], 2)
        Ve, Fe, D, M, ok, ids = directions(outputs)
        self.assertEqual(report["extrusion_direction_failures"], int((ok == 0).sum()))
        # On the shared edge x = y = 1, within the envelope.
        self.assertTrue(np.allclose(Ve[ok == 0][:, :2], 1, rtol=0, atol=1e-2))
        with self.assertRaisesRegex(RuntimeError, "no feasible extrusion direction"):
            run(V, F, throw_on_fail=True)

    def test_recovery_disconnected_fans(self):
        # The two spheres meet only at a vertex. Checking edge degrees alone
        # would make this a recovery target even though its link has two cycles.
        outputs, report = run(*touching_spheres(), force_extrusion_directions=True)
        self.check_surface(outputs, report)
        self.assertEqual(report["extrusion_non_manifold_edges"], 0)
        self.assertGreaterEqual(report["extrusion_pinched_vertices"], 1)
        self.assertGreater(report["extrusion_non_manifold_failures"], 0)
        self.assertEqual(report["extrusion_manifold_failures"], 0)
        self.assertEqual(report["extrusion_recovery_passes"], 0)
        # Not a success: a vertex is left without a direction, one recovery cannot fix.
        self.assertFalse(report["extrusion_recovery_success"])

    def test_recovery_octocat(self):
        # data2, same directory convention as test_integration.py.
        root = Path(__file__).resolve().parents[2]
        data = Path(os.environ.get("WMTK_DATA_DIR", root / "data" / "integration_tests"))
        path = data.parent / "models" / "Octocat.obj"
        if not path.is_file():
            self.skipTest("Octocat.obj unavailable")
        source = wm.read_mesh(str(path))
        # One thread: the same decimated input on every run.
        meshes, _ = wm.qslim(dict(input="s", target_abs=400, num_threads=1), {"s": source})
        V = meshes["mesh"]["V"]
        F = meshes["mesh"]["cells"]["triangle"]["connectivity"]
        opts = dict(force_extrusion_directions=True, check_extrusion_directions=False,
                    num_threads=1, length_rel=0.05)
        for factor in (0.0, 1.0):
            with self.assertRaisesRegex(RuntimeError, "stuck_refine_factor"):
                run(V, F, stuck_refine_factor=factor, **opts)
        outputs, report = run(V, F, extrusion_max_refinement_passes=0, **opts)
        self.check_surface(outputs, report)
        self.assertGreater(report["extrusion_manifold_failures"], 0)
        self.assertFalse(report["extrusion_recovery_success"])
        self.assertEqual(report["extrusion_recovery_passes"], 0)
        outputs, report = run(V, F, **opts)
        self.check_surface(outputs, report)
        self.assertGreater(report["extrusion_manifold_failures_inserted"], 0)
        self.assertGreater(report["extrusion_recovery_passes"], 0)
        self.assertLessEqual(report["extrusion_recovery_passes"], 5)
        self.assertEqual(report["extrusion_direction_failures"], 0)
        self.assertTrue(report["extrusion_recovery_success"])

    def test_veto(self):
        # A wide envelope and a large epsilon: without the check, the optimization (folds
        # checked) leaves vertices of a sphere with no direction; with it, those operations are
        # refused, and every vertex keeps the direction the insertion gave it. One thread: with
        # more, the operations' order changes from run to run, and how many vertices the run
        # without the check spoils with it (1 to 15 at 2 to 8 threads, sometimes none).
        V, F = icosphere()
        opts = {"eps_rel": 0.05, "extrusion_direction_epsilon": 0.8, "num_threads": 1}
        off, _ = run(V, F, check_extrusion_directions=False, **opts)
        self.assertTrue(infeasible(np.asarray(off["mesh"]["V"]),
                                   np.asarray(off["mesh"]["cells"]["triangle"]["connectivity"]), 0.8))
        outputs, report = run(V, F, **opts)
        Ve, Fe, D, M, ok = self.check_surface(outputs, report, 0.8)
        self.assertEqual(report["extrusion_direction_failures_inserted"], 0)
        self.assertEqual(report["extrusion_direction_failures"], 0)
        self.assertGreater(report["extrusion_direction_refusals"], 0)
        self.assertEqual(infeasible(Ve, Fe, 0.8), [])

    def test_files(self):
        # The memory route writes the files when given a path: a .msh, read back, and the text.
        V, F = icosphere()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "dirs.msh")
            outputs, report = run(V, F, extrusion_directions_output=path)
            written = wm.read_mesh(path)
            Ve, Fe, D, M, ok, ids = directions(outputs)
            self.assertTrue(np.array_equal(np.asarray(written["V"]), Ve))
            self.assertTrue(np.array_equal(
                np.asarray(written["vertex_attributes"]["tet_vertex_id"]["values"]).ravel(), ids))
            with open(os.path.join(d, "dirs.txt")) as f:
                self.assertEqual(f.readline().strip(), "# tet_vertex_id dx dy dz feasible")
            rows = np.loadtxt(os.path.join(d, "dirs.txt"))
            self.assertEqual(rows.shape, (len(Ve), 5))
            self.assertTrue(np.array_equal(rows[:, 0], ids))
            self.assertTrue(np.allclose(rows[:, 1:4], D, rtol=0, atol=1e-15))
            self.assertTrue(np.array_equal(rows[:, 4], ok))

    def test_options_refused_before_the_run(self):
        V, F = icosphere(1)
        with self.assertRaisesRegex(RuntimeError, r"\.vtu or \.msh"):
            run(V, F, extrusion_directions_output="dirs.txt")
        with self.assertRaisesRegex(RuntimeError, "extrusion_direction_epsilon"):
            run(V, F, extrusion_direction_epsilon=0.0)

    def test_option_off(self):
        # Off, nothing of the check: no output, no report field; and a serial run gives the mesh
        # a run without the option gives.
        V, F = icosphere()
        outputs, report = run(V, F, check_extrusion_directions=False, num_threads=1)
        self.assertNotIn("extrusion_directions", outputs)
        self.assertFalse([k for k in report if "extrusion" in k])
        params = dict(BASE)
        del params["check_extrusion_directions"]
        params["num_threads"] = 1
        plain, _ = wm.wildmeshing(params, {"s": {"V": V, "cells": {"triangle": {"connectivity": F}}}})
        self.assertTrue(np.array_equal(np.asarray(plain["mesh"]["V"]), np.asarray(outputs["mesh"]["V"])))


if __name__ == "__main__":
    unittest.main()
