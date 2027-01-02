"""Real tet partitions of a two-triangle membrane with an exterior rod cap."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
import wildmeshing as wm

from native import oriented_prism, minimum_jacobian, boundary, from_mesh, to_mesh, audit
from normal_shell_prisms import construct
from sheet_prism_audit import audit_strip


class NormalShellPrismTests(unittest.TestCase):
    def fixture(self, p, protected=False):
        sheet = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]], float)
        points = np.vstack([sheet, sheet + [0, 0, 0.2], sheet - [0, 0, 0.2], [0.5, -0.6, 0]])
        ids = 100 + 17 * np.arange(len(points))
        cells = []
        candidates = []
        faces = [[0, 1, 3], [0, 3, 2]]
        for offset in [4, 8]:
            for face in faces:
                v = oriented_prism(points, face + [x + offset for x in face])
                parents = []
                for t in [
                    [v[0], v[1], v[2], v[5]],
                    [v[0], v[1], v[5], v[4]],
                    [v[0], v[3], v[4], v[5]],
                ]:
                    if minimum_jacobian(points, "tetrahedron", t) < 0:
                        t[0], t[1] = t[1], t[0]
                    parents.append(t)
                    cells.append(dict(kind="tetrahedron", v=t, region=2))
                candidates.append(
                    dict(
                        vertices=ids[v].tolist(),
                        source_tets=[ids[t].tolist() for t in parents],
                        minimum_Jacobian=minimum_jacobian(points, "prism", v),
                        protected_joint=protected and not candidates,
                    )
                )
                if 0 in face and 1 in face:
                    quad = {0, 1, offset, 1 + offset}
                    for f in boundary([dict(kind="tetrahedron", v=t) for t in parents]).values():
                        if not set(f) <= quad:
                            continue
                        t = list(f) + [12]
                        if minimum_jacobian(points, "tetrahedron", t) < 0:
                            t[0], t[1] = t[1], t[0]
                        cells.append(dict(kind="tetrahedron", v=t, region=2))
        labels = np.array([1] * 4 + [2] * 8 + [0])
        corr = np.r_[[-1] * 4, ids[:4], ids[:4], -1]
        mesh = to_mesh(
            points,
            cells,
            dict(
                vid=dict(values=ids), labels=dict(values=labels), corr_input_vid=dict(values=corr)
            ),
        )
        wm.write_mesh(str(p / "native_shell_candidate_tets.msh"), mesh)
        (p / "native_shell_candidates.json").write_text(json.dumps(candidates))
        (p / "native_candidate_report.json").write_text(
            json.dumps(
                dict(
                    open_boundary=dict(throw_open_boundary_elements=True),
                    protected_source_tets=candidates[0]["source_tets"] if protected else [],
                )
            )
        )
        wm.write_mesh(
            str(p / "rod.msh"),
            dict(V=sheet[:2], cells={"edge": dict(connectivity=np.array([[0, 1]]))}),
        )
        seed = dict(
            V=points,
            vertex_attributes={"labels": dict(values=np.array([1, 1, 2, 2] + [0] * 9))},
            cells={
                "triangle": dict(
                    connectivity=np.asarray(faces),
                    attributes={"tags": dict(values=np.ones((2, 1), np.uint8), labels=["sheet"])},
                )
            },
        )
        (p / "seed").mkdir()
        wm.write_mesh(str(p / "seed/surface_rod_seed.msh"), seed)
        return mesh, candidates

    def test_band_cap_does_not_force_valid_normal_columns_to_tets(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            original, _ = self.fixture(p)
            r = construct(p)
            coverage = audit_strip(p)
            self.assertEqual(r["prisms"], 4)
            self.assertEqual(coverage["triangles_with_two_shell_prisms"], 2)
            self.assertEqual(coverage["triangles_without_shell_prisms"], 0)
            self.assertTrue(any(g["material"] == 2 for g in r["transition_regions"]))
            result = wm.read_mesh(str(p / "shell_prisms.msh"))
            q, c = from_mesh(result)
            self.assertTrue(audit(q, c, from_mesh(original)[1])["positive_native_Jacobians"])
            np.testing.assert_array_equal(q[: len(original["V"])], original["V"])

    def test_structural_joint_tets_remain_actual_tets(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            original, candidates = self.fixture(p, True)
            construct(p)
            result = wm.read_mesh(str(p / "shell_prisms.msh"))
            q, c = from_mesh(result)
            ids = np.asarray(result["vertex_attributes"]["vid"]["values"]).reshape(-1)
            actual = {
                tuple(sorted(int(ids[v]) for v in x["v"])) for x in c if x["kind"] == "tetrahedron"
            }
            self.assertTrue({tuple(sorted(t)) for t in candidates[0]["source_tets"]} <= actual)
            self.assertTrue(audit(q, c)["positive_native_Jacobians"])


if __name__ == "__main__":
    unittest.main()
