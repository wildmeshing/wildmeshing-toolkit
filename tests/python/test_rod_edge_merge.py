"""Geometric contact welding before the rod embedding stage."""

import importlib.util
from pathlib import Path
import sys
import unittest

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[2] / 'scripts' / 'rod_dataset'
sys.path.insert(0, str(SCRIPTS))
try:
    spec = importlib.util.spec_from_file_location('rod_edge_merge', SCRIPTS / 'merge_close_edges.py')
    merge = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(merge)
finally:
    sys.path.pop(0)


class RodEdgeMergeTests(unittest.TestCase):
    def test_interior_contact_splits_both_segments_into_one_degree_four_joint(self):
        p = np.array([[-1., 0, 0], [1, 0, 0], [0, -1, .006], [0, 1, .006]])
        v, e, report = merge.merge_close_edges(p, [[0, 1], [2, 3]], .01)
        np.testing.assert_array_equal(v[:4], p)
        np.testing.assert_allclose(v[4], [0, 0, .003])
        self.assertEqual(report['merges'], 1)
        self.assertEqual(report['after']['components'], 1)
        self.assertEqual(sorted(np.bincount(e.ravel())), [1, 1, 1, 1, 4])

    def test_near_endpoint_becomes_one_shared_joint_without_a_tiny_fragment(self):
        p = [[-1., 0, 0], [1, 0, 0], [0, 0, 2.8e-12], [0, 1, 2.8e-12]]
        v, e, report = merge.merge_close_edges(p, [[0, 1], [2, 3]], .01)
        self.assertEqual(len(v), 4)
        self.assertEqual(len(e), 3)
        self.assertEqual(report['after']['junctions'], 1)
        self.assertGreater(report['after']['minimum_edge_length'], .99)

    def test_strict_threshold_and_skew_lines_outside_segments(self):
        p = np.array([[-1., 0, 0], [1, 0, 0], [0, -1, .01], [0, 1, .01]])
        v, e, report = merge.merge_close_edges(p, [[0, 1], [2, 3]], .01)
        self.assertEqual(report['merges'], 0)
        np.testing.assert_array_equal(v, p)
        s, t, a, b, distance = merge.closest_points([0, 0, 0], [1, 0, 0], [2, -1, 0], [2, 1, 0])
        self.assertEqual(s, 1)
        self.assertEqual(t, .5)
        self.assertAlmostEqual(distance, 1)

    def test_dense_straight_sampling_and_existing_joint_are_retained(self):
        p = np.array([[i * .001, 0., 0.] for i in range(21)])
        e = np.column_stack((np.arange(20), np.arange(1, 21)))
        v, edges, report = merge.merge_close_edges(p, e, .01)
        self.assertEqual(report['merges'], 0)
        np.testing.assert_array_equal(v, p)
        np.testing.assert_array_equal(edges, e)
        p = np.array([[0., 0, 0], [.001, 0, 0], [.002, 0, 0],
                      [0, .001, 0], [0, .002, 0], [0, 0, .001], [0, 0, .002]])
        e = [[0, 1], [1, 2], [0, 3], [3, 4], [0, 5], [5, 6]]
        v, edges, report = merge.merge_close_edges(p, e, .01)
        self.assertEqual(report['merges'], 0)
        self.assertEqual(report['after']['junctions'], 1)

    def test_parallel_close_rods_and_collinear_overlap_do_not_leave_duplicate_arms(self):
        p = [[0., 0, 0], [1, 0, 0], [0, .005, 0], [1, .005, 0]]
        v, e, report = merge.merge_close_edges(p, [[0, 1], [2, 3]], .01)
        self.assertEqual(report['after']['components'], 1)
        self.assertEqual(len(e), 1)
        self.assertEqual(len(v), 2)
        p = [[0., 0, 0], [1, 0, 0], [2, 0, 0]]
        v, e, report = merge.merge_close_edges(p, [[0, 1], [0, 2]], .01)
        self.assertEqual(len(e), 2)
        self.assertEqual(report['output_self_intersection_pairs'], 0)
        self.assertEqual(report['after']['cycle_rank'], 0)

    def test_true_crossing_is_repaired_even_when_the_graph_path_is_short(self):
        p = [[0., 0, 0], [.001, .001, 0], [0, .001, 0], [.001, 0, 0]]
        v, e, report = merge.merge_close_edges(p, [[0, 1], [1, 2], [2, 3]], .01)
        self.assertGreater(report['merges'], 0)
        self.assertEqual(report['output_self_intersection_pairs'], 0)

    def test_result_is_deterministic_and_idempotent(self):
        p = [[-1., 0, 0], [1, 0, 0], [0, -1, .006], [0, 1, .006]]
        e = [[0, 1], [2, 3]]
        v, edges, _ = merge.merge_close_edges(p, e, .01)
        again, again_edges, report = merge.merge_close_edges(v, edges, .01)
        np.testing.assert_array_equal(v, again)
        np.testing.assert_array_equal(edges, again_edges)
        self.assertEqual(report['merges'], 0)

    def test_duplicate_vertices_edges_and_zero_length_segments_are_cleaned(self):
        p = [[0., 0, 0], [1, 0, 0], [1, 0, 0], [2, 0, 0]]
        v, e, report = merge.merge_close_edges(p, [[0, 1], [1, 0], [1, 2], [2, 3]], .01)
        self.assertEqual(len(v), 3)
        self.assertEqual(len(e), 2)
        self.assertEqual(report['coincident_vertex_welds'], 1)
        self.assertEqual(report['initial_duplicate_or_zero_edges_removed'], 2)


if __name__ == '__main__':
    unittest.main()
