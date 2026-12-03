"""Resample a rod OBJ while preserving junctions, corners, and curve topology."""

import argparse
from collections import Counter
from fractions import Fraction
from functools import lru_cache
import json
from pathlib import Path

import numpy as np


def read_obj(path):
    points, edges = [], []
    for line in path.read_text().splitlines():
        fields = line.split('#', 1)[0].split()
        if not fields:
            continue
        if fields[0] == 'f':
            raise ValueError('Expected a rod-only OBJ with vertices and lines, without faces')
        if fields[0] == 'v':
            if len(fields) < 4:
                raise ValueError(f'Incomplete vertex in {path}')
            points.append([float(x) for x in fields[1:4]])
        if fields[0] == 'l':
            indices = [int(x.split('/')[0]) for x in fields[1:]]
            if 0 in indices:
                raise ValueError('OBJ vertex indices start at 1')
            indices = [x - 1 if x > 0 else len(points) + x for x in indices]
            edges.extend(zip(indices[:-1], indices[1:]))
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    edges = np.asarray(edges, dtype=np.int64).reshape(-1, 2)
    if not len(edges) or not np.isfinite(points).all():
        raise ValueError('Expected finite vertices and at least one line segment')
    if edges.min() < 0 or edges.max() >= len(points):
        raise ValueError('OBJ line references an undefined vertex')
    # Unreferenced OBJ vertices must not become isolated SimWild point inputs.
    used, indices = np.unique(edges.ravel(), return_inverse=True)
    return points[used], indices.reshape(-1, 2)


def trace_paths(points, edges, corner_angle):
    adjacent = [set() for _ in points]
    canonical = {tuple(sorted(e)) for e in edges}
    if len(canonical) != len(edges) or np.any(edges[:, 0] == edges[:, 1]):
        raise ValueError('Repeated edges or zero-length index edges in input')
    for a, b in sorted(canonical):
        adjacent[a].add(b)
        adjacent[b].add(a)
    fixed = set()
    for i, neighbors in enumerate(adjacent):
        if len(neighbors) != 2:
            fixed.add(i)
            continue
        a, b = points[sorted(neighbors)] - points[i]
        if a @ b > -np.cos(np.deg2rad(corner_angle)) * np.linalg.norm(a) * np.linalg.norm(b):
            fixed.add(i)

    remaining = set(canonical)
    paths = []

    def trace(u, v):
        chain = [u, v]
        remaining.remove(tuple(sorted((u, v))))
        while chain[-1] not in fixed:
            previous, current = chain[-2:]
            following, = adjacent[current] - {previous}
            remaining.remove(tuple(sorted((current, following))))
            chain.append(following)
        paths.append(chain)

    for a in sorted(fixed):
        for b in sorted(adjacent[a]):
            if tuple(sorted((a, b))) in remaining:
                trace(a, b)
    while remaining:
        a, b = min(remaining)
        fixed.add(a)
        trace(a, b)
    return paths, fixed


def resample_path(points, target, tolerance, min_segments=1):
    source_s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    length = source_s[-1]
    divisions = max(1, round(length / target))
    samples = np.unique(np.r_[source_s,
                              np.linspace(0, length, divisions + 1),
                              np.linspace(0, length, int(np.ceil(12 * length / target)) + 1)])
    positions = np.column_stack([np.interp(samples, source_s, axis) for axis in points.T])
    positions[[0, -1]] = points[[0, -1]]
    end = np.searchsorted(samples, samples + 1.5 * target, side='right')
    if min_segments > 1:
        # Distinct paths between the same two junctions must retain an interior
        # vertex instead of both becoming the same edge and deleting a cycle.
        end[0] = min(end[0], len(samples) - 1)
    source_left = np.searchsorted(source_s, samples, side='right')
    source_right = np.searchsorted(source_s, samples, side='left')
    if np.array_equal(points[0], points[-1]):
        # At least three output edges are needed for a closed component, even
        # when its circumference is much shorter than the requested length.
        end = np.minimum(end, np.searchsorted(samples, samples + length / 3, side='right'))
    cost = np.full(len(samples), np.inf)
    parents = np.full(len(samples), -1, dtype=int)
    deviation = np.zeros(len(samples))
    cost[0] = 0.0
    for i in range(len(samples) - 1):
        if not np.isfinite(cost[i]):
            continue
        successors = np.arange(i + 1, end[i])
        relative = positions[successors] - positions[i]
        chord_lengths = np.linalg.norm(relative, axis=1)
        costs = cost[i] + (chord_lengths / target - 1) ** 2
        improving = (chord_lengths > 1e-12) & (costs < cost[successors])
        for j, axis, chord, candidate_cost in zip(
            successors[improving], relative[improving], chord_lengths[improving], costs[improving]
        ):
            between = points[source_left[i]:source_right[j]]
            error = 0.
            if len(between):
                delta = between - positions[i]
                projected = delta @ axis / chord
                # A monotone projection prevents shortcuts over a curve that doubles back.
                if projected[0] < 0 or projected[-1] > chord or np.any(np.diff(projected) < 0):
                    continue
                error = float(np.linalg.norm(delta - (projected / chord)[:, None] * axis, axis=1).max())
                if error > tolerance:
                    continue
            cost[j], parents[j], deviation[j] = candidate_cost, i, error
    assert parents[-1] >= 0, 'No shape-preserving resampling path found'
    chosen = [len(samples) - 1]
    while chosen[-1] != 0:
        chosen.append(parents[chosen[-1]])
    return positions[chosen[::-1]], float(deviation[chosen].max())


def intersections(points, edges):
    """Exact segment intersection on stored coordinates after an AABB filter."""
    position = points[edges]
    lo, hi = position.min(axis=1), position.max(axis=1)

    @lru_cache(maxsize=None)
    def exact(i):
        return tuple(Fraction(float(x)) for x in points[i])

    def subtract(a, b):
        return tuple(x - y for x, y in zip(a, b))

    def dot(a, b):
        return sum(x * y for x, y in zip(a, b))

    def cross(a, b):
        return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])

    pairs = []
    for i, (a, b) in enumerate(edges):
        candidates = np.flatnonzero(np.all((lo[i] <= hi[i+1:]) & (hi[i] >= lo[i+1:]), axis=1)) + i + 1
        for j in candidates:
            c, d = edges[j]
            u = subtract(exact(b), exact(a))
            v = subtract(exact(d), exact(c))
            w = subtract(exact(c), exact(a))
            normal = cross(u, v)
            shared = bool({a, b} & {c, d})
            if any(normal):
                if shared or dot(w, normal) != 0:
                    continue
                denom = dot(normal, normal)
                tup = (dot(cross(w, v), normal), dot(cross(w, u), normal))
                hits = all(0 <= part <= denom for part in tup)
            elif any(cross(w, u)):
                hits = False
            else:
                k = max(range(3), key=lambda index: abs(u[index]))
                left, right = sorted((exact(a)[k], exact(b)[k]))
                other_left, other_right = sorted((exact(c)[k], exact(d)[k]))
                width = min(right, other_right) - max(left, other_left)
                hits = width > 0 if shared else width >= 0
            if hits:
                pairs.append((i, int(j)))
    return pairs


def remesh(points, edges, paths, fixed, target, tolerances):
    fixed_ids = {old: new for new, old in enumerate(fixed)}
    vertices = points[fixed].tolist()
    segments = []
    segment_paths = []
    max_deviation = 0.
    endpoint_pairs = Counter(tuple(sorted((path[0], path[-1]))) for path in paths)
    for number, (path, tolerance) in enumerate(zip(paths, tolerances)):
        minimum = 2 if endpoint_pairs[tuple(sorted((path[0], path[-1])))] > 1 else 1
        positions, deviation = resample_path(points[path], target, tolerance, minimum)
        max_deviation = max(max_deviation, deviation)
        start = len(vertices)
        vertices.extend(positions[1:-1])
        indices = [fixed_ids[path[0]], *range(start, len(vertices)), fixed_ids[path[-1]]]
        segments.extend(zip(indices[:-1], indices[1:]))
        segment_paths.extend([number] * (len(indices) - 1))
    vertices = np.asarray(vertices)
    segments = np.asarray(segments, dtype=np.int64)
    assert len({tuple(sorted(e)) for e in segments}) == len(segments), 'Resampling created duplicate edges'
    assert np.array_equal(vertices[:len(fixed)], points[fixed])
    old_degree = np.bincount(edges.ravel(), minlength=len(points))
    new_degree = np.bincount(segments.ravel(), minlength=len(vertices))
    assert np.array_equal(old_degree[fixed], new_degree[:len(fixed)])
    assert np.all(new_degree[len(fixed):] == 2)
    assert (len(edges) - len(points)) == (len(segments) - len(vertices))
    return vertices, segments, max_deviation, np.asarray(segment_paths)


def statistics(points, edges, target):
    length = np.linalg.norm(points[edges[:, 1]] - points[edges[:, 0]], axis=1)
    return {'vertices': len(points), 'edges': len(edges), 'mean': float(length.mean()),
            'standard_deviation': float(length.std()),
            'min_p05_median_p95_max': np.quantile(length, [0, .05, .5, .95, 1]).tolist(),
            'fraction_within_20_percent': float(np.mean(abs(length-target) <= .2 * target)),
            'edges_below_20_percent_of_target': int((length < .2 * target).sum())}


def resample_file(source, output, target_length=None, max_deviation=0.00031, corner_angle=25.):
    v, e = read_obj(source)
    length = np.linalg.norm(v[e[:, 1]] - v[e[:, 0]], axis=1)
    if not np.isfinite(v).all() or not len(e) or np.any(length <= 0):
        raise ValueError('Expected a nonempty OBJ with finite vertices and positive segment lengths')
    target = float(length.mean()) if target_length is None else target_length
    if not np.isfinite([target, max_deviation, corner_angle]).all():
        raise ValueError('Resampling parameters must be finite')
    if target <= 0 or max_deviation < 0 or not 0 < corner_angle < 180:
        raise ValueError('Require positive target length and nonnegative deviation tolerance')
    source_pairs = intersections(v, e)
    if source_pairs:
        raise ValueError(f'Input already has {len(source_pairs)} intersecting edge pairs')
    paths, fixed = trace_paths(v, e, corner_angle)
    fixed = sorted(fixed)
    tolerances = np.full(len(paths), max_deviation, dtype=float)
    for _ in range(8):
        points, edges, error, owners = remesh(v, e, paths, fixed, target, tolerances)
        output_pairs = intersections(points, edges)
        if not output_pairs:
            break
        # When two nearby paths cross after shortcutting a bend, retain more of
        # their original shape without tightening unrelated paths.
        affected = np.unique(owners[np.asarray(output_pairs)])
        tolerances[affected] *= 0.5
    else:
        raise ValueError(f'Output has {len(output_pairs)} segment intersections: {output_pairs[:8]}')
    output.mkdir(parents=True, exist_ok=True)
    obj_path = output / 'rod_uniform.obj'
    with obj_path.open('w') as stream:
        for p in points:
            stream.write('v ' + ' '.join(format(x, '.17g') for x in p) + '\n')
        for a, b in edges + 1:
            stream.write(f'l {a} {b}\n')
    check_points, check_edges = read_obj(obj_path)
    assert np.array_equal(check_points, points) and np.array_equal(check_edges, edges)
    degree = np.bincount(e.ravel(), minlength=len(v))
    retained = len(set(map(tuple, v)) & set(map(tuple, points)))
    report = {'target_length': target, 'before': statistics(v, e, target), 'after': statistics(points, edges, target),
              'max_curve_deviation_bound': error, 'curve_deviation_tolerance': max_deviation,
              'local_paths_tightened_for_intersections': int((tolerances < max_deviation).sum()),
              'original_vertices_replaced': len(v) - retained, 'new_vertices': len(points) - retained,
              'fixed_vertex_count': len(fixed), 'joint_and_endpoint_count': int((degree != 2).sum()),
              'additional_preserved_corners': int((degree[fixed] == 2).sum()),
              'source_degree_histogram': dict(Counter(map(int, degree))),
              'source_self_intersection_pairs': len(source_pairs), 'output_self_intersection_pairs': len(output_pairs)}
    (output/'report.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--target-length', type=float)
    parser.add_argument('--max-deviation', default=0.00031, type=float)
    parser.add_argument('--corner-angle', default=25., type=float)
    args = parser.parse_args()
    report = resample_file(args.input, args.output, args.target_length,
                           args.max_deviation, args.corner_angle)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
