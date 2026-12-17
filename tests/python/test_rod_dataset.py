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

    def test_short_distinct_paths_between_joints_do_not_become_duplicate_edges(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rod = root/'rod.obj'
            rod.write_text('v 0 0 0\nv 1 0 0\nv .5 .0000001 0\nv .5 -.0000001 0\n'
                           'v -1 0 0\nv 2 0 0\nl 1 3 2\nl 1 4 2\nl 1 5\nl 2 6\n')
            report = resample.resample_file(rod, root/'out', target_length=10, max_deviation=.001)
            v, e = resample.read_obj(root/'out/rod_uniform.obj')
            self.assertEqual(len(e)-len(v)+1, 1)  # Preserve the cycle between the joints.
            self.assertEqual(int((np.bincount(e.ravel()) == 3).sum()), 2)
            self.assertEqual(report['output_self_intersection_pairs'], 0)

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
                self.assertNotIn("offset_field", offset)
                self.assertNotIn("sorted_marching", offset)
                self.assertEqual(offset["EXPERIMENTAL_repulsion_smoothing_passes"], 0)
                self.assertFalse(offset["label_growth"])
                self.assertEqual(prism["rod_radius"], radius)
                self.assertTrue(Path(config["inputs"]["rod"]).is_file())

    def test_failed_stages_keep_their_logs_without_an_unsupported_marching_retry(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            settings = json.loads((SCRIPTS / "settings.json").read_text())
            case = {"name": "rod", "box": str(root / "box.obj")}
            failure_log = root / "failed.log"
            failure_log.write_text("rod position optimization: nonfinite initial energy")
            error = RuntimeError("failed")
            error.stage, error.log = "prism", str(failure_log)
            for stage, text in [
                ("prism", "rod position optimization: nonfinite initial energy"),
                ("offset", "rod position optimization: nonfinite initial energy"),
                ("prism", "another error"),
            ]:
                error.stage = stage
                failure_log.write_text(text)
                pipeline = mock.Mock()
                pipeline.load.return_value.inputs = {}
                pipeline.load.return_value.run.side_effect = error
                with contextlib.redirect_stdout(io.StringIO()):
                    result = runner.run_radius(case, root, settings, .025, None, pipeline)
                self.assertEqual(pipeline.load.call_count, 1)
                self.assertEqual(result["state"], "failed")
                self.assertEqual(len(result["attempts"]), 1)
                self.assertEqual(result["attempts"][0]["failed_stage_log"], str(failure_log))

    def test_contact_merge_runs_before_resampling_and_has_per_radius_embedding_inputs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rod, box = root/'rod.obj', root/'box.obj'
            rod.write_text('v -1 0 0\nv 1 0 0\nv 0 -1 0.006\nv 0 1 0.006\nl 1 2\nl 3 4\n')
            box.write_text('v -2 -2 -2\nv 2 2 2\n')
            settings = json.loads((SCRIPTS/'settings.json').read_text())
            settings['preprocessing']['merge_close_edges'] = True
            settings['preprocessing']['target_length'] = .2
            case = {'name': 'contact', 'rod': str(rod), 'box': str(box)}
            with contextlib.redirect_stdout(io.StringIO()):
                output = runner.prepare_case(case, root/'out', settings)
                small, _ = runner.pipeline_spec(case, output, settings, .005)
                large, _ = runner.pipeline_spec(case, output, settings, .01)
            a, b = json.loads(small.read_text()), json.loads(large.read_text())
            self.assertNotEqual(a['inputs']['rod'], b['inputs']['rod'])
            self.assertNotEqual(a['stages'][0]['save'], b['stages'][0]['save'])
            for config, expected in [(a, 0), (b, 1)]:
                path = Path(config['inputs']['rod'])
                report = json.loads((path.parent/'report.json').read_text())
                self.assertEqual(report['contact_merge']['merges'], expected)
                v, e = resample.read_obj(path)
                self.assertEqual(resample.intersections(v, e), [])
                self.assertEqual(int((np.bincount(e.ravel()) > 2).sum()), expected)
            # Repeated preparation reuses the matching per-radius input.
            path = Path(b['inputs']['rod'])
            timestamp = path.stat().st_mtime_ns
            with contextlib.redirect_stdout(io.StringIO()):
                repeated, _ = runner.pipeline_spec(case, output, settings, .01)
            self.assertEqual(json.loads(repeated.read_text())['inputs']['rod'], str(path))
            self.assertEqual(path.stat().st_mtime_ns, timestamp)
            # A true crossing, which the old resampler rejects, is repaired first.
            rod.write_text(rod.read_text().replace('0.006', '0'))
            with contextlib.redirect_stdout(io.StringIO()):
                output = runner.prepare_case(case, root/'crossing', settings)
                config, _ = runner.pipeline_spec(case, output, settings, .005)
            prepared = Path(json.loads(config.read_text())['inputs']['rod'])
            v, e = resample.read_obj(prepared)
            self.assertEqual(int((np.bincount(e.ravel()) > 2).sum()), 1)


if __name__ == "__main__":
    unittest.main()
