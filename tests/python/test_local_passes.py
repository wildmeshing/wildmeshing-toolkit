"""Local mesh passes with fixed vertices (tetwild_local_passes, amips_smooth, amips_swap_pass,
amips_insert_pass) on small synthetic meshes; also runnable with the unittest runner."""

import unittest

import numpy as np
import wildmeshing as wm


def grid(n, jitter=0.0, seed=0):
    """The unit cube in n^3 cubes of six tets around their main diagonals: for an even n, the
    plane z = 1/2 is a union of faces. Interior vertices off that plane move by up to `jitter`
    cells."""
    ijk = np.stack(np.meshgrid(*[np.arange(n + 1)] * 3, indexing="ij"), -1).reshape(-1, 3)
    points = ijk / n

    def index(c):
        return (c[0] * (n + 1) + c[1]) * (n + 1) + c[2]

    cells = []
    for corner in np.ndindex(n, n, n):
        for order in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):
            c = np.array(corner)
            path = [index(c)]
            for axis in order:
                c[axis] += 1
                path.append(index(c))
            cells.append(path)
    cells = np.array(cells, dtype=np.int64)
    negative = volumes(points, cells) < 0
    cells[negative] = cells[negative][:, [0, 2, 1, 3]]
    free = np.all((ijk > 0) & (ijk < n), axis=1) & (ijk[:, 2] * 2 != n)
    rng = np.random.default_rng(seed)
    points[free] += rng.uniform(-jitter, jitter, (free.sum(), 3)) / n
    assert np.all(volumes(points, cells) > 0)
    return points, cells


def volumes(points, cells):
    p = points[cells]
    return np.linalg.det(p[:, 1:] - p[:, :1]) / 6


def amips(points, cells):
    """The AMIPS energy of each tet, 3 for a regular one."""
    p = points[cells]
    det = np.linalg.det(p[:, 1:] - p[:, :1])
    return 2 * np.sum((p - p.mean(axis=1, keepdims=True)) ** 2, axis=(1, 2)) / np.cbrt(2 * det**2)


def faces(cells):
    """Each tet's four faces, sorted, and the tet of each."""
    f = np.concatenate([np.delete(cells, j, axis=1) for j in range(4)])
    return np.sort(f, axis=1), np.tile(np.arange(len(cells)), 4)


def boundary(cells):
    f, _ = faces(cells)
    unique, counts = np.unique(f, axis=0, return_counts=True)
    return unique[counts == 1]


def edges(cells):
    e = cells[:, [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]]].reshape(-1, 2)
    return np.unique(np.sort(e, axis=1), axis=0)


def interfaces(cells, labels):
    """The faces between tets of different labels, as a set of sorted vertex triples."""
    f, tet = faces(cells)
    order = np.lexsort(f.T[::-1])
    f, tet = f[order], tet[order]
    pair = np.all(f[1:] == f[:-1], axis=1)
    differ = pair & (labels[tet[1:]] != labels[tet[:-1]])
    return set(map(tuple, f[1:][differ]))


def rows(a):
    return set(map(tuple, np.sort(a, axis=1)))


class Case:
    """A jittered grid around the plane z = 1/2: the plane's triangles are kept, the tets below
    it labelled 1 and those above 0."""

    def __init__(self, n=4, jitter=0.35, seed=0):
        self.points, self.cells = grid(n, jitter, seed)
        f, _ = faces(self.cells)
        unique = np.unique(f, axis=0)
        self.triangles = unique[np.all(self.points[unique][:, :, 2] == 0.5, axis=1)]
        self.boundary = boundary(self.cells)
        self.labels = (self.points[self.cells][:, :, 2].mean(axis=1) < 0.5).astype(float)
        self.locked = np.zeros(len(self.points), np.uint8)
        self.locked[np.unique(self.triangles)] = 1
        self.fixed = self.locked.copy()
        self.fixed[np.unique(self.boundary)] = 1


@unittest.skipUnless(hasattr(wm, "tetwild_local_passes"), "built without the tetwild component")
class TetWildLocalPasses(unittest.TestCase):
    def setUp(self):
        self.case = c = Case(4, 0.35)
        ids = np.unique(c.triangles)
        outer = np.unique(c.boundary)
        self.tags = np.zeros(len(c.points), np.int64)
        self.tags[outer] = -1 - outer
        self.tags[ids] = ids + 1
        self.lengths = np.full(len(c.points), 0.2)

    def run_passes(self, iterations=2, **kwargs):
        c = self.case
        return wm.tetwild_local_passes(c.points, c.cells, c.triangles, c.labels, self.lengths,
                                       self.tags, iterations, log_level="off", **kwargs)

    def test_fixed_vertices_surface_and_regions(self):
        c = self.case
        x, t, labels, tags = self.run_passes()
        self.assertEqual((x.dtype, t.dtype, labels.dtype, tags.dtype),
                         (np.float64, np.int64, np.float64, np.int64))
        self.assertEqual((x.shape[1], t.shape[1], len(labels), len(tags)), (3, 4, len(t), len(x)))
        self.assertTrue(np.all(volumes(x, t) > 0))
        self.assertAlmostEqual(volumes(x, t).sum(), 1.0, places=12)
        self.assertNotEqual(len(t), len(c.cells))
        # Every tagged vertex is kept, exactly where it was; split vertices have tag 0.
        kept = np.flatnonzero(tags)
        self.assertEqual(sorted(tags[kept]), sorted(self.tags[self.tags != 0]))
        new_id = np.full(len(c.points), -1)
        new_id[np.abs(tags[kept]) - 1] = kept
        old = np.flatnonzero(self.tags)
        self.assertTrue(np.array_equal(x[new_id[old]], c.points[old]))
        # The kept triangles separate the two labels, and the boundary is unchanged.
        self.assertEqual(set(np.unique(labels)), {0.0, 1.0})
        self.assertEqual(interfaces(t, labels), rows(new_id[c.triangles]))
        self.assertEqual(rows(boundary(t)), rows(new_id[c.boundary]))

    def test_deterministic_and_zero_iterations(self):
        a, b = self.run_passes(), self.run_passes()
        for u, v in zip(a, b):
            self.assertTrue(np.array_equal(u, v))
        x, t, labels, tags = self.run_passes(iterations=0)
        self.assertEqual(rows(t), rows(self.case.cells))
        self.assertTrue(np.array_equal(x, self.case.points))
        self.assertTrue(np.array_equal(tags, self.tags))

    def test_invalid_input(self):
        c = self.case
        with self.assertRaises(ValueError):
            self.run_passes(iterations=-1)
        with self.assertRaises(ValueError):
            wm.tetwild_local_passes(c.points, c.cells, c.triangles, c.labels, self.lengths,
                                    self.tags, 1, log_level="loud")
        with self.assertRaises(ValueError):
            wm.tetwild_local_passes(c.points, c.cells[:, :3], c.triangles, c.labels,
                                    self.lengths, self.tags, 1, log_level="off")
        with self.assertRaises(ValueError):
            wm.tetwild_local_passes(c.points, c.cells + len(c.points), c.triangles, c.labels,
                                    self.lengths, self.tags, 1, log_level="off")
        with self.assertRaises(ValueError):
            wm.tetwild_local_passes(c.points, c.cells, c.triangles, c.labels, 0 * self.lengths,
                                    self.tags, 1, log_level="off")
        inverted = c.cells.copy()
        inverted[0] = inverted[0][[1, 0, 2, 3]]
        with self.assertRaises(ValueError):
            wm.tetwild_local_passes(c.points, inverted, c.triangles, c.labels, self.lengths,
                                    self.tags, 1, log_level="off")


class AmipsSmooth(unittest.TestCase):
    def test_lowers_energy_and_keeps_fixed_vertices(self):
        c = Case(4, 0.35)
        before = c.points.copy()
        x, sweeps = wm.amips_smooth(c.points, c.cells, c.fixed, 20, 1e-5)
        self.assertTrue(np.array_equal(c.points, before))  # the input is not modified
        self.assertTrue(1 <= sweeps <= 20)
        fixed = c.fixed.astype(bool)
        self.assertTrue(np.array_equal(x[fixed], c.points[fixed]))
        self.assertTrue(np.any(x[~fixed] != c.points[~fixed]))
        q, q2 = amips(c.points, c.cells), amips(x, c.cells)
        self.assertLess(q2.sum(), q.sum())
        self.assertLessEqual(q2.max(), q.max())
        # A boolean mask works as well, and the result does not depend on how it is given.
        y, again = wm.amips_smooth(c.points, c.cells, fixed, 20, 1e-5)
        self.assertTrue(np.array_equal(x, y) and sweeps == again)
        # No sweep: the points unchanged.
        z, none = wm.amips_smooth(c.points, c.cells, c.fixed, 0)
        self.assertEqual(none, 0)
        self.assertTrue(np.array_equal(z, c.points))

    def test_invalid_input(self):
        c = Case(3, 0.0)
        inverted = c.cells.copy()
        inverted[:] = inverted[:, [1, 0, 2, 3]]
        with self.assertRaises(ValueError):
            wm.amips_smooth(c.points, inverted, c.fixed)
        with self.assertRaises(ValueError):
            wm.amips_smooth(c.points, c.cells, c.fixed[:-1])
        with self.assertRaises(ValueError):
            wm.amips_smooth(c.points[:, :2], c.cells, c.fixed)


class AmipsSwapPass(unittest.TestCase):
    def test_moves_keep_surface_regions_and_volume(self):
        c = Case(4, 0.35, seed=5)
        q = amips(c.points, c.cells)
        cells, parents, counts = wm.amips_swap_pass(c.points, c.cells, c.locked, c.labels)
        self.assertEqual((cells.dtype, parents.dtype, counts.dtype), (np.int64,) * 3)
        self.assertEqual(counts.shape, (3,))
        self.assertGreater(counts[0], 0)  # 2-3
        self.assertGreater(counts[2], 0)  # 4-4
        self.assertEqual(len(cells), len(c.cells) + counts[0] - counts[1])
        self.assertEqual(len(parents), len(cells))
        self.assertTrue(np.all(volumes(c.points, cells) > 0))
        self.assertAlmostEqual(volumes(c.points, cells).sum(), 1.0, places=12)
        self.assertLess(amips(c.points, cells).max(), q.max())
        labels = c.labels[parents]
        self.assertEqual(interfaces(cells, labels), rows(c.triangles))
        self.assertEqual(rows(boundary(cells)), rows(c.boundary))
        locked = rows(edges(c.cells)[c.locked[edges(c.cells)].all(axis=1)])
        self.assertEqual(rows(edges(cells)[c.locked[edges(cells)].all(axis=1)]), locked)
        # The cells no move changed follow, in their order.
        untouched = np.flatnonzero(np.bincount(parents, minlength=len(c.cells)) == 1)
        tail = cells[len(cells) - len(untouched):]
        self.assertTrue(np.array_equal(tail, c.cells[parents[len(cells) - len(untouched):]]))

    def test_nothing_to_do_on_a_good_mesh(self):
        c = Case(3, 0.0)
        cells, parents, counts = wm.amips_swap_pass(c.points, c.cells, c.locked, c.labels)
        self.assertEqual(counts.tolist(), [0, 0, 0])
        self.assertTrue(np.array_equal(cells, c.cells))
        self.assertTrue(np.array_equal(parents, np.arange(len(c.cells))))

    def test_invalid_input(self):
        c = Case(3, 0.0)
        flat = c.points.copy()
        flat[:, 2] = 0
        with self.assertRaises(ValueError):
            wm.amips_swap_pass(flat, c.cells, c.locked, c.labels)
        with self.assertRaises(ValueError):
            wm.amips_swap_pass(c.points, c.cells, c.locked, c.labels[:-1])
        doubled = np.vstack((c.cells, c.cells[:1]))
        with self.assertRaises(ValueError):
            wm.amips_swap_pass(c.points, doubled, c.locked, np.append(c.labels, 0))


class AmipsInsertPass(unittest.TestCase):
    def test_insertions_keep_surface_regions_and_volume(self):
        c = Case(4, 0.35)
        q = amips(c.points, c.cells)
        targets = np.argsort(-q, kind="stable")[:len(c.cells) // 20]
        added, cells, parents = wm.amips_insert_pass(c.points, c.cells, c.locked, c.labels, q,
                                                     targets, 5)
        self.assertEqual((added.dtype, cells.dtype, parents.dtype),
                         (np.float64, np.int64, np.int64))
        self.assertEqual(added.shape, (5, 3))
        points = np.vstack((c.points, added))
        new = np.arange(len(c.points), len(points))
        self.assertTrue(np.all(np.isin(new, cells)))
        self.assertTrue(np.all(volumes(points, cells) > 0))
        self.assertAlmostEqual(volumes(points, cells).sum(), 1.0, places=12)
        self.assertLess(amips(points, cells).max(), q.max())
        # Each new vertex's tets come from one target, and are better than it.
        star = cells[np.isin(cells, new).any(axis=1)]
        self.assertTrue(np.all(np.isin(parents[np.isin(cells, new).any(axis=1)], targets)))
        self.assertTrue(np.all(amips(points, star) < q[targets].max()))
        labels = c.labels[parents]
        self.assertEqual(interfaces(cells, labels), rows(c.triangles))
        self.assertEqual(rows(boundary(cells)), rows(c.boundary))

    def test_no_budget(self):
        c = Case(3, 0.3)
        q = amips(c.points, c.cells)
        added, cells, parents = wm.amips_insert_pass(c.points, c.cells, c.locked, c.labels, q,
                                                     np.argsort(-q)[:5], 0)
        self.assertEqual(added.shape, (0, 3))
        self.assertTrue(np.array_equal(cells, c.cells))
        self.assertTrue(np.array_equal(parents, np.arange(len(c.cells))))

    def test_invalid_input(self):
        c = Case(3, 0.0)
        q = amips(c.points, c.cells)
        with self.assertRaises(ValueError):
            wm.amips_insert_pass(c.points, c.cells, c.locked, c.labels, q, [len(c.cells)], 1)
        with self.assertRaises(ValueError):
            wm.amips_insert_pass(c.points, c.cells, c.locked, c.labels, q[:-1], [0], 1)
        with self.assertRaises(ValueError):
            wm.amips_insert_pass(c.points, c.cells, c.locked, c.labels, q, [0], -1)


if __name__ == "__main__":
    unittest.main()
