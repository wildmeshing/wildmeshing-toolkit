"""Rod preprocessing preserves the graph; the batch runner isolates failures."""

import contextlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np


SCRIPTS = Path(__file__).resolve().parents[2] / "scripts" / "rod_dataset"
sys.path.insert(0, str(SCRIPTS))
try:
    spec = importlib.util.spec_from_file_location("rod_dataset_runner", SCRIPTS / "run.py")
    runner = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runner)
finally:
    sys.path.pop(0)
resample = sys.modules["resample"]


class RodDatasetTests(unittest.TestCase):
    def test_resampling_preserves_branch_coordinates_degrees_and_components(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rod = root / "rod.obj"
            rod.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n"
                           "v 3 0 0\nv 4 0 0\nv 99 99 99\n"
                           "l 1 2\nl 1 3\nl 1 4\nl -3 -2\n")
            report = resample.resample_file(rod, root / "out", target_length=.2)
            points, edges = resample.read_obj(root / "out/rod_uniform.obj")
            degrees = np.bincount(edges.ravel(), minlength=len(points))
            expected = {(0., 0., 0.): 3, (1., 0., 0.): 1, (0., 1., 0.): 1,
                        (0., 0., 1.): 1, (3., 0., 0.): 1, (4., 0., 0.): 1}
            actual = {tuple(p): int(d) for p, d in zip(points, degrees) if d != 2}
            self.assertEqual(actual, expected)
            self.assertEqual(report["before"]["vertices"], 6)  # Ignore unused OBJ vertices.
            self.assertEqual(report["after"]["edges"], 20)
            self.assertEqual(resample.intersections(points, edges), [])
            np.testing.assert_allclose(np.linalg.norm(np.diff(points[edges], axis=1), axis=2), .2)

    def test_target_larger_than_a_closed_loop_does_not_destroy_the_loop(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rod = root / "rod.obj"
            rod.write_text("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nl 1 2 3 4 1\n")
            resample.resample_file(rod, root / "out", target_length=10, corner_angle=150)
            points, edges = resample.read_obj(root / "out/rod_uniform.obj")
            self.assertGreaterEqual(len(edges), 3)
            self.assertEqual(len(edges), len(points))
            self.assertTrue(np.all(np.bincount(edges.ravel()) == 2))
            self.assertEqual(resample.intersections(points, edges), [])

    def test_intersection_check_distinguishes_joint_overlap_and_skew_segments(self):
        edges = np.array([[0, 1], [2, 3]])
        crossing = np.array([[0., 0, 0], [1, 1, 0], [0, 1, 0], [1, 0, 0]])
        self.assertEqual(resample.intersections(crossing, edges), [(0, 1)])
        crossing[2:, 2] = 1e-15
        self.assertEqual(resample.intersections(crossing, edges), [])
        points = np.array([[0., 0, 0], [1, 0, 0], [0, 1, 0], [.5, 0, 0]])
        self.assertEqual(resample.intersections(points, np.array([[0, 1], [0, 2]])), [])
        self.assertEqual(resample.intersections(points, np.array([[0, 1], [0, 3]])), [(0, 1)])

    def test_prepare_only_continues_after_a_missing_case_without_native_bindings(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "rod.obj").write_text("v 0 0 0\nv 1 0 0\nl 1 2\n")
            (root / "box.obj").write_text("v -1 -1 -1\nv 2 2 2\n")
            dataset = root / "dataset.json"
            dataset.write_text(json.dumps({"cases": [
                {"name": "missing", "rod": "absent.obj", "box": "box.obj"},
                {"name": "good", "rod": "rod.obj", "box": "box.obj"}]}))
            output = root / "output"
            argv = ["run.py", "--dataset", str(dataset), "--output", str(output),
                    "--radii", ".01", ".02", "--prepare-only"]
            with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(io.StringIO()), \
                    contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(runner.main(), 1)
            self.assertTrue((output / "missing/case_error.json").is_file())
            for stem, radius in [("radius_0p01", .01), ("radius_0p02", .02)]:
                config = json.loads((output / "good" / (stem + ".json")).read_text())
                offset, prism = [stage["options"] for stage in config["stages"][1:]]
                self.assertEqual(offset["offsets"][0]["target_distance"], radius)
                self.assertEqual(prism["rod_radius"], radius)
                self.assertTrue(Path(config["inputs"]["rod"]).is_file())

    def test_sorted_retry_requires_the_current_prism_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            settings = json.loads((SCRIPTS / "settings.json").read_text())
            case = {"name": "rod", "box": str(root / "box.obj")}
            failure_log = root / "failed.log"
            failure_log.write_text("rod position optimization: nonfinite initial energy")
            error = RuntimeError("failed")
            error.stage, error.log = "prism", str(failure_log)
            for stage, text, attempts in [
                ("prism", "rod position optimization: nonfinite initial energy", 2),
                ("offset", "rod position optimization: nonfinite initial energy", 1),
                ("prism", "another error", 1),
            ]:
                error.stage = stage
                failure_log.write_text(text)
                pipeline = mock.Mock()
                pipeline.load.return_value.inputs = {}
                pipeline.load.return_value.run.side_effect = [error, None]
                with contextlib.redirect_stdout(io.StringIO()):
                    result = runner.run_radius(case, root, settings, .025, None, pipeline)
                self.assertEqual(pipeline.load.call_count, attempts)
                self.assertEqual(result["state"], "complete" if attempts == 2 else "failed")


if __name__ == "__main__":
    unittest.main()
