import numpy as np


def triangle_distances(points, triangles):
    """Unsigned point-to-triangle distance, including edges and obtuse corners."""
    triangles = np.asarray(triangles, dtype=float)
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    ab = b - a
    ac = c - a
    normal = np.cross(ab, ac)
    normal2 = np.sum(normal * normal, axis=1)
    points = np.asarray(points)
    candidates = None
    if len(triangles) >= 256 and len(points):
        try:
            from scipy.spatial import cKDTree

            centers = triangles.mean(1)
            radius = np.linalg.norm(triangles - centers[:, None], axis=2).max()
            tree = cKDTree(centers)
            nearest, _ = tree.query(points)
            padding = (
                64
                * np.finfo(float).eps
                * max(1.0, float(np.abs(centers).max()), float(radius + nearest.max()))
            )
            # A triangle with a closer point must have its centroid inside
            # nearest_centroid_distance + maximum_triangle_radius. This is
            # a certified pruning bound, not a nearest-k approximation.
            candidates = tree.query_ball_point(points, nearest + radius + padding)
        except ImportError:
            pass
    data = (a, b, c, ab, ac, normal, normal2)
    answer = []
    for i, p in enumerate(points):
        if candidates is not None:
            a, b, c, ab, ac, normal, normal2 = (v[candidates[i]] for v in data)
        d = p - a
        plane = np.sum(d * normal, axis=1) / np.maximum(normal2, 1e-300)
        q = p - plane[:, None] * normal
        dots = np.column_stack(
            [
                np.sum(np.cross(b - a, q - a) * normal, axis=1),
                np.sum(np.cross(c - b, q - b) * normal, axis=1),
                np.sum(np.cross(a - c, q - c) * normal, axis=1),
            ]
        )
        inside = np.all(dots >= -1e-13 * normal2[:, None], axis=1)
        distance2 = np.where(inside, plane * plane * normal2, np.inf)
        for x, y in [(a, b), (b, c), (c, a)]:
            edge = y - x
            t = np.clip(
                np.sum((p - x) * edge, axis=1) / np.maximum(np.sum(edge * edge, axis=1), 1e-300),
                0,
                1,
            )
            distance2 = np.minimum(distance2, np.sum((p - x - t[:, None] * edge) ** 2, axis=1))
        answer.append(np.sqrt(distance2.min()))
    return np.asarray(answer)
