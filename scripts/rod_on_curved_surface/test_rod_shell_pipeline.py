"""Run from this directory with PYTHONPATH pointing at the built bindings."""

from pathlib import Path
import tempfile
import unittest
import json
import subprocess
from unittest.mock import patch

import numpy as np

from native import amips, to_mesh, from_mesh, cell_faces
from rod_display import annotate
from mixed_tet_quality import optimize
from pipeline_input import shell_seed, free_rod_edges, canonical_tags, verify_source
from fallback_tets import record
from reconstruct import centered_prism_pair, cone_cell
from rod_identity import bind_source_graph
from native import audit
from background import HarmonicBackgroundGraph
from native_helpers import executable
import wildmeshing as wm
from radius import frame_basis
from degree_alignment import sections


class RodShellPipelineTests(unittest.TestCase):
    def test_cylinder_preserves_the_embedded_curve(self):
        from make_example import write_example
        from rod_shell_pipeline import parser, run

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            scene = write_example(root / "input")
            out = root / "output"
            args = parser().parse_args(
                [
                    "--scene",
                    str(scene),
                    "--output",
                    str(out),
                    "--radius",
                    "0.1",
                    "--shell-half-thickness",
                    "0.035",
                    "--radius-iterations",
                    "2",
                    "--no-amips",
                ]
            )
            report = run(args)
            self.assertTrue(report["completed"])
            self.assertNotIn("AMIPS", report["pipeline_order"])
            self.assertGreater(report["longitudinal_surface_rod_prisms"], 0)
            self.assertLess(report["ambient_relative_volume_change"], 1e-9)
            source = wm.read_mesh(str(scene.parent / "rod.msh"))
            model = wm.read_mesh(str(out / "model_with_bg.msh"))
            rows = verify_source(model, source, 2)
            np.testing.assert_array_equal(model["V"][rows], source["V"])

    def test_one_surface_anchor_leaves_a_full_circle_free(self):
        p = np.array([[0, 0, 0], [1, 0, 0]], float)
        frame = dict(center=0, anchors=[1], tangent=[0, 0, 1], normal=[0, 1, 0])
        _, _, u, v, cut = frame_basis(p, frame)
        self.assertAlmostEqual(cut, 2 * np.pi)
        self.assertEqual(len(frame["anchors"]), 1)
        np.testing.assert_allclose(u, [1, 0, 0])
        np.testing.assert_allclose(v, [0, 1, 0])

    def test_one_anchor_section_has_one_closed_arc(self):
        theta = np.arange(8) * np.pi / 4
        ring = np.column_stack([np.cos(theta), np.sin(theta), np.zeros(8)])
        p = np.vstack([[0, 0, 0], ring, [0, 0, 1], ring + [0, 0, 1]])
        cells = [
            dict(kind="prism", region=2, v=[0, 1 + k, 1 + (k + 1) % 8, 9, 10 + k, 10 + (k + 1) % 8])
            for k in range(8)
        ]
        f = dict(center=0, anchors=[1], tangent=[0, 0, 1], normal=[0, 1, 0])
        r = sections(p, cells, {0: f}, {v: 0 for v in range(9)})[0]
        self.assertTrue(r["valid"])
        self.assertEqual(r["degree"], 8)
        self.assertEqual(r["arc_degrees"], [8])
        self.assertEqual(r["arcs"][0][0], r["arcs"][0][-1])

    def test_native_shell_adapter_trims_open_rim_and_keeps_background_cells(self):
        p = np.array(
            [[0, 0, 0], [1, 0, 0], [0, 1, 0], [-0.2, -0.2, 1], [-0.2, -0.2, -1], [-0.4, -0.3, 0.5]],
            float,
        )
        mesh = to_mesh(
            p,
            [dict(kind="tetrahedron", v=t, region=2) for t in [[0, 1, 2, 3], [3, 0, 4, 5]]],
            {
                "vid": dict(values=101 + 17 * np.arange(6)),
                "labels": dict(values=np.array([1, 1, 1, 2, 2, 2])),
                "corr_input_vid": dict(values=np.array([-1, -1, -1, 101, 101, 101])),
            },
        )
        mesh["cells"]["tetrahedron"]["attributes"].update(
            tag_0=dict(values=np.zeros(2, np.int64)), offset_tag=dict(values=np.ones(2, np.int64))
        )
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            wm.write_mesh(str(out / "input.msh"), mesh)
            cfg = dict(
                input=str(out / "input.msh"),
                output=str(out / "result.msh"),
                report=str(out / "report.json"),
                radius=0.1,
                half_thickness=0.035,
            )
            (out / "config.json").write_text(json.dumps(cfg))
            subprocess.run(
                [str(executable("shell_before_surface_rod")), str(out / "config.json")],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                check=True,
            )
            report = json.loads((out / "report.json").read_text())["open_boundary"]
            result = wm.read_mesh(str(out / "result.msh"))
        self.assertTrue(report["throw_open_boundary_elements"])
        self.assertEqual(report["open_boundary_edges"], 3)
        self.assertEqual(report["unmarked_tets"], 1)
        q, c = from_mesh(result)
        ids = np.asarray(result["vertex_attributes"]["vid"]["values"]).reshape(-1)
        self.assertTrue(
            any(
                t["region"] == 3 and {int(ids[v]) for v in t["v"]} == {101, 152, 169, 186}
                for t in c
            )
        )
        self.assertTrue(audit(q, c)["positive_native_Jacobians"])

    def test_background_quality_cache_tracks_geometry_changes(self):
        p = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], float)
        graph = HarmonicBackgroundGraph([dict(kind="tetrahedron", v=[0, 1, 2, 3], region=3)])
        with patch("background.amips", wraps=amips) as energy:
            self.assertEqual(graph.extreme_amips_vertices(p), set())
            self.assertEqual(graph.extreme_amips_vertices(p.copy()), set())
            self.assertEqual(energy.call_count, 1)
            p[3, 2] = 1e-12
            self.assertEqual(graph.extreme_amips_vertices(p), {0, 1, 2, 3})
            self.assertEqual(energy.call_count, 2)

    def test_rod_leaving_a_surface_interior_is_a_joint(self):
        p = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [-1, 0, 0], [0, -1, 0], [0, 0, 1]], float)
        prepared = dict(V=p, vertex_attributes={"vid": dict(values=100 + np.arange(6))})
        rod = dict(V=p[[1, 0, 5]], cells={"edge": dict(connectivity=np.array([[0, 1], [1, 2]]))})
        records = [dict(center=q.tolist(), parent_vid=100 + i) for i, q in enumerate(p)]
        r = bind_source_graph(
            rod, prepared, records, np.array([[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 1]])
        )
        self.assertEqual(r["surface_vertex_roles"]["100"], "regular_surface")
        self.assertEqual(r["surface_to_free_rod_joint_vids"], [100])
        self.assertIn(100, r["joint_vids"])
        self.assertEqual(r["source_edge_on_surface"], [True, False])

    def test_reoriented_pair_keeps_the_original_axis_in_both_prisms(self):
        p = np.array(
            [
                [0, 0, 0],
                [1, 0, 0],
                [0, 1, 0],
                [1, 1, 0],
                [0, 0, 1],
                [1, 0, 1],
                [0, 1, 1],
                [1, 1, 1],
            ],
            float,
        )
        cells = [
            dict(kind="prism", v=v, region=2)
            for v in centered_prism_pair(p, 0, 1, 2, 3, {0: 4, 1: 5, 2: 6, 3: 7})
        ]
        for c in cells:
            self.assertEqual([c["v"][0], c["v"][3]], [0, 1])
        self.assertAlmostEqual(audit(p, cells)["volume"], 1.0)

    def test_frame_pyramid_splits_to_two_tets_without_a_new_center(self):
        p = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0.5, 0.5, 1]]
        old = dict(kind="pyramid", v=[0, 1, 2, 3, 4], region=2)
        children = cone_cell(p, old, {(0, 1, 2, 3): [(0, 3, 2), (0, 2, 1)]}, 0)
        self.assertEqual(len(p), 5)
        self.assertEqual([c["kind"] for c in children], ["tetrahedron"] * 2)
        self.assertLess(audit(p, children, [old])["relative_volume_difference"], 1e-12)

    def test_frame_prism_uses_a_positive_kernel_in_its_own_cavity(self):
        p = (
            np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1]], float)
            + [30, 40, 50]
        ).tolist()
        old = dict(kind="prism", v=list(range(6)), region=2)
        children = cone_cell(p, old, {(0, 1, 3, 4): [(0, 1, 4), (0, 4, 3)]}, 0)
        self.assertEqual(len(p), 7)
        self.assertTrue(np.all(np.asarray(p[-1]) > [30, 40, 50]))
        check = audit(p, children, [old])
        self.assertTrue(check["positive_native_Jacobians"])
        self.assertLess(check["relative_volume_difference"], 1e-12)

    def test_retained_tets_use_actual_material_and_exact_parent_incidence(self):
        mesh = to_mesh(
            np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, -1]], float),
            [
                dict(kind="tetrahedron", v=[0, 1, 2, 3], region=2),
                dict(kind="tetrahedron", v=[0, 2, 1, 4], region=1),
            ],
            {
                "vid": dict(values=np.array([10, 20, 30, 40, 50])),
                "labels": dict(values=np.array([1, 1, 2, 2, 0])),
                "corr_input_vid": dict(values=np.array([-1, -1, 10, 20, -1])),
            },
        )
        with tempfile.TemporaryDirectory() as folder:
            report = record(folder, mesh, dict(source_rod_edges=[[10, 20]], joint_vids=[20]))
        self.assertEqual(report["count"], 1)
        self.assertEqual(report["tets"][0]["vertex_vids"], [10, 20, 30, 40])
        self.assertEqual(report["tets"][0]["incident_source_edges"], [0])
        self.assertTrue(report["tets"][0]["touches_source_joint"])
        np.testing.assert_array_equal(
            mesh["cells"]["tetrahedron"]["attributes"]["rod_fallback_tet"]["values"], [1, 0]
        )

    def test_embedded_and_free_rods_are_classified_by_sheet_cofaces(self):
        mesh = dict(
            V=np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [-1, 0, 0]], float),
            vertex_attributes={"corr_input_vid": dict(values=np.array([-1, 0, -1, -1]))},
            cells={
                "triangle": dict(
                    connectivity=np.array([[0, 1, 2]]),
                    attributes={
                        "tags": dict(values=np.ones((1, 1), np.uint8), labels=["membrane"])
                    },
                ),
                "edge": dict(
                    connectivity=np.array([[0, 1], [3, 0]]),
                    attributes={"tags": dict(values=np.ones((2, 1), np.uint8), labels=["curve"])},
                ),
            },
        )
        canonical = canonical_tags(mesh, "membrane", "curve")
        self.assertEqual([list(e) for e in free_rod_edges(canonical)], [[3, 0]])
        seed = shell_seed(canonical)
        self.assertNotIn("corr_input_vid", seed["vertex_attributes"])
        np.testing.assert_array_equal(
            seed["vertex_attributes"]["surface_rod_parent_vid"]["values"], [-1, 0, -1, -1]
        )
        self.assertIn("corr_input_vid", mesh["vertex_attributes"])
        self.assertEqual(mesh["cells"]["triangle"]["attributes"]["tags"]["labels"], ["membrane"])

    def test_original_source_vertex_cannot_be_replaced_by_a_nearest_point(self):
        mesh = to_mesh(
            np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], float),
            [dict(kind="tetrahedron", v=[0, 1, 2, 3], region=2)],
        )
        source = dict(
            V=np.array([[0, 0, 0], [0.5, 0, 0]], float),
            cells={"edge": dict(connectivity=np.array([[0, 1]]))},
        )
        with self.assertRaisesRegex(ValueError, "original rod coordinate"):
            verify_source(mesh, source, 2)

    @staticmethod
    def mixed_sliver():
        points = np.array(
            [
                [0, 0, 0],
                [1, 0, 0],
                [0, 1, 0],
                [0, 0, 1],
                [1e-5, 0.2, 0.2],
                [3, 0, 0],
                [4, 0, 0],
                [3, 1, 0],
                [3, 0, 1],
                [4, 0, 1],
                [3, 1, 1],
            ],
            float,
        )
        cells = [
            dict(kind="tetrahedron", v=v, region=1)
            for v in [[4, 1, 2, 3], [0, 4, 2, 3], [0, 1, 4, 3], [0, 1, 2, 4]]
        ]
        cells.append(dict(kind="prism", v=[5, 6, 7, 8, 9, 10], region=2))
        ids = 101 + 7 * np.arange(len(points), dtype=np.int64)
        labels = np.ones(len(points), np.int64)
        labels[4] = 0
        mesh = to_mesh(points, cells, {"vid": dict(values=ids), "labels": dict(values=labels)})
        mesh = annotate(
            mesh,
            {
                k: np.full(len(b["connectivity"]), int(k == "prism"), np.int64)
                for k, b in mesh["cells"].items()
            },
            {k: np.zeros(len(b["connectivity"]), np.int64) for k, b in mesh["cells"].items()},
        )
        for k, b in mesh["cells"].items():
            b["attributes"]["axial_rod_prism"] = dict(
                values=np.full(len(b["connectivity"]), int(k == "prism"), np.int64)
            )
        return mesh, ids

    def test_native_AMIPS_repairs_shell_tets_and_preserves_actual_prisms(self):
        mesh, ids = self.mixed_sliver()
        initial = float(
            amips(mesh["V"], "tetrahedron", mesh["cells"]["tetrahedron"]["connectivity"]).max()
        )
        with tempfile.TemporaryDirectory() as folder:
            result, report = optimize(
                mesh, [[int(ids[5]), int(ids[8])]], Path(folder), radius=0.1, time_limit=5.0
            )
        np.testing.assert_array_equal(
            result["cells"]["prism"]["connectivity"], mesh["cells"]["prism"]["connectivity"]
        )
        np.testing.assert_array_equal(result["V"][5:], mesh["V"][5:])
        self.assertLess(report["after"]["1"]["tetrahedron"]["maximum"], 10.0)
        self.assertGreater(initial, 100.0)
        self.assertEqual(set(report["after"]), {"1", "2"})
        self.assertEqual(len(result["V"]), len(mesh["V"]))
        self.assertTrue(report["audit"]["positive_native_Jacobians"])
        self.assertTrue(
            np.all(result["cells"]["prism"]["attributes"]["axial_rod_prism"]["values"] == 1)
        )

    def test_native_AMIPS_cannot_delete_or_move_a_protected_source_edge(self):
        mesh, ids = self.mixed_sliver()
        with tempfile.TemporaryDirectory() as folder:
            result, _ = optimize(
                mesh, [[int(ids[0]), int(ids[4])]], Path(folder), radius=0.1, time_limit=5.0
            )
        np.testing.assert_array_equal(result["V"][[0, 4]], mesh["V"][[0, 4]])
        _, cells = from_mesh(result)
        edges = {
            tuple(sorted((a, b)))
            for c in cells
            for f in cell_faces(c)
            for a, b in zip(f, f[1:] + f[:1])
        }
        self.assertIn((0, 4), edges)


if __name__ == "__main__":
    unittest.main()
