"""Weld rod segment contacts into shared graph junctions before embedding."""

import argparse
import heapq
import json
from pathlib import Path

import numpy as np

from resample import intersections, read_obj


def closest_points(a, b, c, d):
    """Closest points on closed 3D segments, including parallel/end-point cases."""
    a, b, c, d = [np.asarray(p, dtype=np.longdouble) for p in (a, b, c, d)]
    u, v, w = b - a, d - c, a - c
    aa, bb, cc, dd, ee = u @ u, u @ v, v @ v, u @ w, v @ w
    if aa == 0 or cc == 0:
        raise ValueError('Contact detection requires positive-length segments')
    candidates = [(0., np.clip(ee / cc, 0, 1)),
                  (1., np.clip((ee + bb) / cc, 0, 1)),
                  (np.clip(-dd / aa, 0, 1), 0.),
                  (np.clip((bb - dd) / aa, 0, 1), 1.)]
    # The cross product avoids cancellation in aa*cc-bb*bb for parallel segments.
    normal = np.cross(u, v)
    denominator = normal @ normal
    if denominator > 0:
        s = np.cross(v, w) @ normal / denominator
        t = np.cross(u, w) @ normal / denominator
        if 0 <= s <= 1 and 0 <= t <= 1:
            candidates.append((s, t))
    best = None
    for s, t in candidates:
        p, q = a + s * u, c + t * v
        distance2 = (p - q) @ (p - q)
        if best is None or distance2 < best[0]:
            best = (distance2, s, t, p, q)
    distance2, s, t, p, q = best
    return float(s), float(t), np.asarray(p, float), np.asarray(q, float), float(np.sqrt(distance2))


def _point_segment(p, a, b):
    p, a, b = [np.asarray(x, dtype=np.longdouble) for x in (p, a, b)]
    direction = b - a
    t = np.clip((p - a) @ direction / (direction @ direction), 0, 1)
    q = a + t * direction
    return float(t), np.asarray(q, float), float(np.linalg.norm(p - q))


def _pairs(points, edges, distance):
    """Sweep broad phase; only expanded segment boxes can reach the narrow phase."""
    positions = points[edges]
    lo, hi = positions.min(axis=1), positions.max(axis=1)
    axis = int(np.argmax(np.ptp((lo + hi) / 2, axis=0)))
    order = np.argsort(lo[:, axis], kind='stable')
    left = lo[order, axis]
    for k, i in enumerate(order):
        end = np.searchsorted(left, hi[i, axis] + distance, side='right')
        candidates = order[k + 1:end]
        gaps = np.maximum(0, np.maximum(lo[i] - hi[candidates], lo[candidates] - hi[i]))
        for j in candidates[np.sum(gaps * gaps, axis=1) < distance * distance]:
            yield int(i), int(j)


def _graph(points, edges):
    graph = [[] for _ in points]
    for a, b in edges:
        length = float(np.linalg.norm(points[a] - points[b]))
        graph[a].append((int(b), length))
        graph[b].append((int(a), length))
    return graph


def _local_contact(graph, first, s, second, t, lengths, cutoff):
    """Already connected within the same local curve/joint neighborhood."""
    if cutoff <= 0:
        return False
    distances = {int(first[0]): s * lengths[0], int(first[1]): (1 - s) * lengths[0]}
    remaining = {int(second[0]): t * lengths[1], int(second[1]): (1 - t) * lengths[1]}
    queue = [(d, v) for v, d in distances.items()]
    heapq.heapify(queue)
    while queue:
        d, v = heapq.heappop(queue)
        if d != distances[v] or d > cutoff:
            continue
        if v in remaining and d + remaining[v] <= cutoff:
            return True
        for u, length in graph[v]:
            candidate = d + length
            if candidate <= cutoff and candidate < distances.get(u, float('inf')):
                distances[u] = candidate
                heapq.heappush(queue, (candidate, u))
    return False


def _find_contact(points, edges, distance, local_distance, numeric_tolerance):
    graph = _graph(points, edges)
    best = None
    for i, j in _pairs(points, edges, distance):
        first, second = edges[i], edges[j]
        a, b = points[first]
        c, d = points[second]
        shared = set(first) & set(second)
        if shared:
            # Ignore the common joint itself. Still detect overlap/near coincidence
            # farther along its arms, e.g. two parallel rods welded at one end.
            variants = []
            for endpoint in range(2):
                if first[endpoint] not in shared:
                    t, q, separation = _point_segment(points[first[endpoint]], c, d)
                    variants.append((float(endpoint), t, points[first[endpoint]], q, separation))
                if second[endpoint] not in shared:
                    s, p, separation = _point_segment(points[second[endpoint]], a, b)
                    variants.append((s, float(endpoint), p, points[second[endpoint]], separation))
        else:
            variants = [closest_points(a, b, c, d)]
        for s, t, p, q, separation in variants:
            if separation >= distance:
                continue
            # Exact overlaps and intersections always become conforming shared nodes.
            if separation > numeric_tolerance and _local_contact(
                    graph, first, s, second, t,
                    (np.linalg.norm(b-a), np.linalg.norm(d-c)), local_distance):
                continue
            # A projection onto the existing shared endpoint cannot add a junction.
            if shared and any(np.linalg.norm(p-points[v]) <= numeric_tolerance and
                              np.linalg.norm(q-points[v]) <= numeric_tolerance for v in shared):
                continue
            key = (separation, i, j, s, t)
            if best is None or key < best[0]:
                best = (key, i, j, s, t, p, q, bool(shared))
    return best


def _clean(points, edges, original_map):
    representatives, rename = {}, {}
    for v in sorted({int(v) for edge in edges for v in edge}):
        rename[v] = representatives.setdefault(tuple(points[v]), v)
    for old, new in rename.items():
        if old != new:
            original_map[original_map == old] = new
    result = {tuple(sorted((rename[int(a)], rename[int(b)]))) for a, b in edges
              if rename[int(a)] != rename[int(b)]}
    return np.asarray(sorted(result), dtype=np.int64).reshape(-1, 2)


def graph_statistics(points, edges):
    used = np.unique(edges)
    graph = _graph(points, edges)
    remaining, components = set(map(int, used)), 0
    while remaining:
        components += 1
        queue = [remaining.pop()]
        while queue:
            for v, _ in graph[queue.pop()]:
                if v in remaining:
                    remaining.remove(v)
                    queue.append(v)
    degree = np.bincount(edges.ravel(), minlength=len(points))[used]
    length = np.linalg.norm(points[edges[:, 0]] - points[edges[:, 1]], axis=1)
    return {'vertices': len(used), 'edges': len(edges), 'components': components,
            'cycle_rank': len(edges) - len(used) + components,
            'junctions': int((degree > 2).sum()), 'endpoints': int((degree == 1).sum()),
            'minimum_edge_length': float(length.min()), 'mean_edge_length': float(length.mean())}


def merge_close_edges(points, edges, distance, local_distance_ratio=2., endpoint_snap_ratio=.1,
                      max_merges=10000):
    """Split contacts and weld them; topology changes intentionally at near contacts.

    The threshold is a segment-to-segment distance, not a vertex or midpoint
    distance. Contacts within 2*distance along the existing graph are local
    curve/joint neighbors and are ignored, except actual intersections/overlaps.
    Close endpoint splits snap to the endpoint to avoid tiny new fragments.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3).copy()
    edges = np.asarray(edges, dtype=np.int64).reshape(-1, 2).copy()
    if not len(edges) or not len(points) or not np.isfinite(points).all():
        raise ValueError('Expected finite vertices and a nonempty edge mesh')
    if edges.min() < 0 or edges.max() >= len(points):
        raise ValueError('Edge references an undefined vertex')
    if not np.isfinite([distance, local_distance_ratio, endpoint_snap_ratio]).all() or \
            distance <= 0 or local_distance_ratio < 0 or not 0 <= endpoint_snap_ratio < .5:
        raise ValueError('Require positive distance, nonnegative local ratio and snap ratio in [0,.5)')
    if max_merges <= 0:
        raise ValueError('max_merges must be positive')
    original = points.copy()
    original_map = np.arange(len(points))
    before = graph_statistics(points, edges)
    original_edge_count = len(edges)
    referenced = np.unique(edges)
    coincident_vertices = len(referenced) - len({tuple(points[v]) for v in referenced})
    edges = _clean(points, edges, original_map)
    if not len(edges):
        raise ValueError('Cleaning left no positive-length edges')
    after_cleanup = graph_statistics(points, edges)
    scale = max(float(np.ptp(points, axis=0).max()), float(abs(points).max()), distance)
    tolerance = 128 * np.finfo(float).eps * scale
    events = []
    while True:
        contact = _find_contact(points, edges, distance, local_distance_ratio * distance, tolerance)
        if contact is None:
            break
        if len(events) >= max_merges:
            raise RuntimeError(f'Contact welding exceeded {max_merges} operations')
        key, i, j, s, t, p, q, shared = contact
        selected = [(i, s), (j, t)]
        endpoints = []
        for index, parameter in selected:
            length = np.linalg.norm(points[edges[index, 1]] - points[edges[index, 0]])
            k = 0 if parameter <= .5 else 1
            endpoints.append(int(edges[index, k]) if min(parameter, 1-parameter) * length <=
                             max(tolerance, endpoint_snap_ratio * distance) else None)
        if endpoints[0] is not None and endpoints[0] == endpoints[1]:
            raise RuntimeError('Contact detection selected an existing local joint')
        center = .5 * p + .5 * q
        reused = sorted({v for v in endpoints if v is not None})
        junction = reused[0] if reused else len(points)
        maximum_move = max([np.linalg.norm(center-p), np.linalg.norm(center-q)] +
                           [np.linalg.norm(center-points[v]) for v in reused])
        event = {'distance': key[0], 'first_edge': edges[i].tolist(),
                 'second_edge': edges[j].tolist(), 'parameters': [s, t],
                 'closest_points': [p.tolist(), q.tolist()], 'joint': junction,
                 'position': center.tolist(), 'reused_endpoints': reused,
                 'shared_joint_arm_contact': shared, 'maximum_single_move': float(maximum_move)}
        if not reused:
            points = np.vstack([points, center])
        else:
            points[junction] = center
        replacement = []
        for index, parameter, endpoint in [(i, s, endpoints[0]), (j, t, endpoints[1])]:
            a, b = edges[index]
            replacement.extend([(a, junction), (junction, b)] if endpoint is None else [(a, b)])
        keep = np.ones(len(edges), bool)
        keep[[i, j]] = False
        edges = np.vstack([edges[keep], replacement])
        for v in reused:
            edges[edges == v] = junction
            original_map[original_map == v] = junction
        edges = _clean(points, edges, original_map)
        events.append(event)
        if not len(edges):
            raise ValueError('Contact welding removed every edge')
    used = np.unique(edges)
    numbering = np.full(len(points), -1, dtype=np.int64)
    numbering[used] = np.arange(len(used))
    active_original = numbering[original_map] >= 0
    displacement = np.linalg.norm(points[original_map[active_original]] - original[active_original], axis=1)
    for event in events:
        # A later weld may rename an earlier junction; event IDs describe that operation.
        event['final_joint_if_retained'] = int(numbering[event['joint']])
    output_points, output_edges = points[used], numbering[edges]
    crossing = intersections(output_points, output_edges)
    if crossing:
        raise RuntimeError(f'Contact welding left {len(crossing)} nonconforming intersections')
    report = {'distance': distance, 'local_distance_ratio': local_distance_ratio,
              'endpoint_snap_ratio': endpoint_snap_ratio, 'before': before,
              'after_initial_cleanup': after_cleanup,
              'coincident_vertex_welds': coincident_vertices,
              'initial_duplicate_or_zero_edges_removed': original_edge_count - after_cleanup['edges'],
              'after': graph_statistics(output_points, output_edges), 'merges': len(events),
              'maximum_original_vertex_displacement': float(displacement.max(initial=0)),
              'maximum_single_merge_displacement': max((e['maximum_single_move'] for e in events), default=0.),
              'output_self_intersection_pairs': len(crossing), 'events': events}
    return output_points, output_edges, report


def merge_file(source, output, distance, **options):
    points, edges = read_obj(Path(source))
    points, edges, report = merge_close_edges(points, edges, distance, **options)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    path = output / 'rod_merged.obj'
    with path.open('w') as stream:
        for p in points:
            stream.write('v ' + ' '.join(format(float(x), '.17g') for x in p) + '\n')
        for a, b in edges + 1:
            stream.write(f'l {a} {b}\n')
    v, e = read_obj(path)
    assert np.array_equal(v, points) and np.array_equal(e, edges)
    (output / 'merge_report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    return path, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--distance', required=True, type=float, help='Merge threshold in model units; use rod radius')
    args = parser.parse_args()
    path, report = merge_file(args.input, args.output, args.distance)
    print(json.dumps({'mesh': str(path), **{k: v for k, v in report.items() if k != 'events'}}, indent=2))


if __name__ == '__main__':
    main()
