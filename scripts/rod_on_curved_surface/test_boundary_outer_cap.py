"""Mixed cap cavities, auxiliary interior vertices and real BG quad interfaces."""

import unittest
import json
from pathlib import Path
import numpy as np

from boundary_outer_cap import reconstruct_layers, collapse, relaxed_collapse, align_station_caps
from cap_cavity_remesh import flip_tet_star, remove_interior_tet_edge
from native import audit, boundary, from_mesh, minimum_jacobian, oriented_prism, to_mesh


class OuterCapTests(unittest.TestCase):
    def test_coupled_normal_rod_vertices_repair_the_sliver_pyramid_without_changing_shell(self):
        from mixed_rod_quality import optimize_corners
        from native import amips

        fixture = json.loads(
            Path(__file__)
            .with_name("testdata")
            .joinpath("retained_normal_prism_quality.json")
            .read_text()
        )
        mesh = to_mesh(
            fixture["points"],
            fixture["cells"],
            {k: dict(values=np.array(v)) for k, v in fixture["attributes"].items()},
        )
        result, report = optimize_corners(mesh, fixture["controls"], fixture["radius"])
        p, cells = from_mesh(result)
        self.assertTrue(report["operations"])
        self.assertEqual(cells, from_mesh(mesh)[1])
        rod = [c for c in cells if c["region"] == 2 and c["kind"] in ("prism", "pyramid")]
        before = [amips(mesh["V"], c["kind"], np.array([c["v"]]))[0] for c in rod]
        after = [amips(p, c["kind"], np.array([c["v"]]))[0] for c in rod]
        self.assertGreater(max(before), 1000)
        self.assertLess(max(after), 100)
        fixed = {
            v
            for c in cells
            if c["region"] == 1 or (c["kind"] == "prism" and c["part"] == 1)
            for v in c["v"]
        }
        fixed.update(np.flatnonzero(np.asarray(fixture["attributes"]["labels"]) == 1).tolist())
        np.testing.assert_array_equal(p[sorted(fixed)], np.asarray(mesh["V"])[sorted(fixed)])
        self.assertLess(audit(p, cells, fixture["cells"])["relative_volume_difference"], 1e-12)

    def test_closed_tet_star_removes_only_its_internal_diagonal(self):
        angles = np.arange(3) * 2 * np.pi / 3
        points = np.vstack(
            [[0, 0, -1], [0, 0, 1], np.column_stack([np.cos(angles), np.sin(angles), np.zeros(3)])]
        )
        cells = []
        for j in range(3):
            v = [0, 1, 2 + j, 2 + (j + 1) % 3]
            if minimum_jacobian(points, "tetrahedron", v) < 0:
                v[0], v[1] = v[1], v[0]
            cells.append(dict(kind="tetrahedron", v=v, region=2))
        result = remove_interior_tet_edge(points, cells, (0, 1))
        self.assertEqual(len(result), 2)
        self.assertTrue(all(not {0, 1} <= set(c["v"]) for c in result))
        self.assertLess(audit(points, result, cells)["relative_volume_difference"], 1e-12)

    def test_station_quad_splits_its_real_neighbor_instead_of_rejecting_the_rod_layer(self):
        fixture = json.loads(
            Path(__file__)
            .with_name("testdata")
            .joinpath("outer_cap_quad_neighbor.json")
            .read_text()
        )
        mesh = to_mesh(
            fixture["points"],
            fixture["cells"],
            dict(
                vid=dict(values=np.array(fixture["vid"])),
                rod_center_vid=dict(values=np.array(fixture["rod_center_vid"])),
            ),
        )
        result, report = reconstruct_layers(mesh, fixture["controls"])
        p, cells = from_mesh(result)
        self.assertEqual(report["accepted_edges"], 1)
        self.assertGreater(report["patches"][0]["frame_quad_neighbors_split"], 0)
        self.assertEqual(
            sum(c["kind"] == "prism" and c["region"] == 2 and c.get("part") == 1 for c in cells), 8
        )
        np.testing.assert_array_equal(p[: len(fixture["points"])], fixture["points"])
        self.assertLess(audit(p, cells, fixture["cells"])["relative_volume_difference"], 1e-12)

    def test_mixed_amips_improves_an_interior_apex_with_fixed_native_interfaces(self):
        from auxiliary_quality import optimize_apices
        from native import amips

        fixture = json.loads(
            Path(__file__).with_name("testdata").joinpath("outer_cap_apex_quality.json").read_text()
        )
        mesh = to_mesh(
            fixture["points"],
            fixture["cells"],
            dict(
                vid=dict(values=np.array(fixture["vid"])),
                rod_center_vid=dict(values=np.array(fixture["rod_center_vid"])),
            ),
        )
        result, report = optimize_apices(mesh)
        p, cells = from_mesh(result)
        self.assertTrue(report["operations"])
        self.assertEqual(cells, from_mesh(mesh)[1])
        energy = [amips(p, c["kind"], np.array([c["v"]]))[0] for c in cells]
        self.assertLess(max(energy), 100)
        fixed = sorted({v for face in boundary(cells).values() for v in face})
        np.testing.assert_array_equal(p[fixed], np.asarray(mesh["V"])[fixed])
        self.assertLess(audit(p, cells, fixture["cells"])["relative_volume_difference"], 1e-12)

    def test_cap_contraction_relocates_auxiliary_apices_without_moving_source_corners(self):
        fixture = json.loads(
            Path(__file__)
            .with_name("testdata")
            .joinpath("outer_cap_auxiliary_star.json")
            .read_text()
        )
        p = np.asarray(fixture["points"])
        cells = fixture["cells"]
        a, b = fixture["remove"], fixture["keep"]
        aux = set(fixture["movable_aux"])
        with self.assertRaises(ValueError):
            collapse(p, cells, a, b)
        q, after, check = relaxed_collapse(p, cells, a, b, aux)
        self.assertTrue(check["relocated_auxiliary_vertices"])
        fixed = sorted(set(range(len(p))) - aux)
        np.testing.assert_array_equal(q[fixed], p[fixed])
        self.assertFalse(any(a in c["v"] for c in after))
        self.assertTrue(audit(q, after, cells)["positive_native_Jacobians"])

    def test_internal_station_spoke_keeps_actual_rod_material_and_source_edges(self):
        points = np.array(
            [[0, 0, -1], [0, 0, 1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]], float
        )
        cells = []
        for middle in (4, 5):
            for a, b in ((2, middle), (middle, 3)):
                v = [0, 1, a, b]
                if minimum_jacobian(points, "tetrahedron", v) < 0:
                    v[0], v[1] = v[1], v[0]
                cells.append(dict(kind="tetrahedron", v=v, region=2))
        ids = 100 + 11 * np.arange(len(points))
        assignment = ids[[2, 2, 2, 2, 4, 5]]
        mesh = to_mesh(
            points, cells, dict(vid=dict(values=ids), rod_center_vid=dict(values=assignment))
        )
        controls = dict(
            frames={str(ids[k]): dict(center_vid=int(ids[k])) for k in (2, 4, 5)},
            source_rod_edges=ids[[[4, 2], [2, 5]]].tolist(),
            source_vertex_rod_ids={str(ids[k]): 1 for k in (2, 4, 5)},
            joint_vids=[],
        )
        result, report = align_station_caps(mesh, controls)
        q, after = from_mesh(result)
        self.assertEqual(report["swaps"], 1)
        self.assertEqual({c["region"] for c in after}, {2})
        np.testing.assert_array_equal(q, points)
        self.assertTrue(all({2, 3} <= set(c["v"]) for c in after))
        self.assertTrue(any({2, 4} <= set(c["v"]) for c in after))
        self.assertTrue(any({2, 5} <= set(c["v"]) for c in after))
        self.assertLess(audit(q, after, cells)["relative_volume_difference"], 1e-12)

    def test_interface_flip_retriangulates_both_material_stars_without_new_points(self):
        points = np.array(
            [[0, 0, -1], [0, 0, 1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]], float
        )
        cells = []
        children = []
        for region, middle in ((2, 4), (3, 5)):
            part = []
            for a, b in ((2, middle), (middle, 3)):
                v = [0, 1, a, b]
                if minimum_jacobian(points, "tetrahedron", v) < 0:
                    v[0], v[1] = v[1], v[0]
                part.append(dict(kind="tetrahedron", v=v, region=region))
            cells.extend(part)
            children.extend(flip_tet_star(points, part, (0, 1), (2, 3)))
        check = audit(points, children, cells)
        self.assertLess(check["relative_volume_difference"], 1e-12)
        self.assertTrue(all(not {0, 1} <= set(c["v"]) for c in children))
        self.assertTrue(all({2, 3} <= set(c["v"]) for c in children))
        self.assertEqual({v for c in children for v in c["v"]}, set(range(len(points))))

    def test_mixed_cap_with_interior_auxiliary_vertices_becomes_axial_prisms(self):
        p = [[0, 0, 0], [1, 0, 0]]
        for x in (0, 1):
            for y, z in ((1, 0), (-0.5, 0.8660254), (-0.5, -0.8660254)):
                p.append([x, y, z])
        owner = [0, 1] + [0] * 3 + [1] * 3
        cells = []

        def add(kind, vertices, region):
            v = list(vertices)
            if minimum_jacobian(p, kind, v) < 0:
                if kind == "tetrahedron":
                    v[0], v[1] = v[1], v[0]
                elif kind == "pyramid":
                    v = [v[i] for i in (0, 3, 2, 1, 4)]
            self.assertGreater(minimum_jacobian(p, kind, v), 0)
            cells.append(dict(kind=kind, v=v, region=region))

        for j in range(3):
            v = oriented_prism(p, [0, 2 + j, 2 + (j + 1) % 3, 1, 5 + j, 5 + (j + 1) % 3])
            old = []
            if j == 0:
                old = [
                    ("pyramid", [v[i] for i in (1, 2, 5, 4, 0)]),
                    ("tetrahedron", [v[i] for i in (0, 3, 4, 5)]),
                ]
            else:
                for index in ((0, 1, 2, 5), (0, 1, 5, 4), (0, 3, 4, 5)):
                    t = [v[i] for i in index]
                    aux = len(p)
                    p.append(np.asarray(p)[t].mean(0).tolist())
                    owner.append(-1)
                    for omit in range(4):
                        old.append(("tetrahedron", [t[i] for i in range(4) if i != omit] + [aux]))
            start = len(cells)
            for kind, vertices in old:
                add(kind, vertices, 2)
            quad = {v[i] for i in (1, 2, 5, 4)}
            outer = [f for f in boundary(cells[start:]).values() if set(f) <= quad]
            center = np.asarray(p)[list(quad)].mean(0)
            center[1:] *= 1.8
            bg = len(p)
            p.append(center.tolist())
            owner.append(-1)
            for f in outer:
                add("tetrahedron" if len(f) == 3 else "pyramid", list(f) + [bg], 3)
        ids = 100 + 11 * np.arange(len(p))
        own = np.array([int(ids[v]) if v >= 0 else -1 for v in owner])
        mesh = to_mesh(p, cells, dict(vid=dict(values=ids), rod_center_vid=dict(values=own)))
        controls = dict(
            frames={
                str(ids[0]): dict(
                    center_vid=int(ids[0]),
                    anchor_vids=[int(ids[2])],
                    ring_vids=ids[2:5].tolist(),
                    cycle=True,
                ),
                str(ids[1]): dict(
                    center_vid=int(ids[1]),
                    anchor_vids=[int(ids[5])],
                    ring_vids=ids[5:8].tolist(),
                    cycle=True,
                ),
            },
            source_rod_edges=[[int(ids[0]), int(ids[1])]],
            source_vertex_rod_ids={str(ids[0]): 1, str(ids[1]): 1},
            joint_vids=[],
            surface_to_free_rod_joint_vids=[],
        )
        result, report = reconstruct_layers(mesh, controls)
        q, after = from_mesh(result)
        self.assertEqual(report["accepted_edges"], 1)
        self.assertEqual(sum(c["region"] == 2 and c["kind"] == "prism" for c in after), 3)
        self.assertFalse(any(c["region"] == 2 and c["kind"] != "prism" for c in after))
        self.assertTrue(any(c["region"] == 3 and c["kind"] == "pyramid" for c in after))
        np.testing.assert_array_equal(q[: len(p)], p)
        self.assertLess(audit(q, after, cells)["relative_volume_difference"], 1e-12)


if __name__ == "__main__":
    unittest.main()
