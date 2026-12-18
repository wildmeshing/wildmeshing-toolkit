"""Intersecting annular shells: preserve_open_boundary off versus on.

Run from the checkout with its freshly built Python extension on PYTHONPATH.
The construction is a conforming regular neighborhood of a structured embedded
solid/sheet complex, not a call to the upstream distance-offset mesher.
"""

import argparse
from collections import Counter, defaultdict
import copy
import hashlib
from itertools import combinations, permutations
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import wildmeshing as wm


ROOT = Path(__file__).resolve().parents[2]


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def field(values):
    return {'values': np.asarray(values).reshape(-1, 1)}


def prepare(output, spacing, thickness, sweeps, quality_target, smoothing_target, geometry):
    if spacing not in (.125, .25):
        raise ValueError('Use grid spacing 0.125 or 0.25 to align all source features')
    axes = [np.arange(-.75, .75 + spacing / 2, spacing),
            np.arange(-.75, .75 + spacing / 2, spacing),
            np.arange(-1., 1. + spacing / 2, spacing)]
    if geometry == 'rings':
        axes = [np.arange(-1.5, 1.5 + spacing / 2, spacing)] * 3
    nx, ny, nz = map(len, axes)
    points = np.array([(x, y, z) for z in axes[2] for y in axes[1] for x in axes[0]])
    def vid(i, j, k):
        return (k * ny + j) * nx + i
    tets = []
    for k in range(nz - 1):
        for j in range(ny - 1):
            for i in range(nx - 1):
                for order in permutations(range(3)):
                    q = [i, j, k]
                    t = [vid(*q)]
                    for d in order:
                        q[d] += 1
                        t.append(vid(*q))
                    tets.append(t)
    tets = np.asarray(tets)
    negative = np.linalg.det(points[tets[:, 1:]] - points[tets[:, :1]]) < 0
    tets[negative, :2] = tets[negative, 1::-1]
    x, y, z = points.T
    solid_points = (abs(x) <= .5) & (abs(y) <= .5) & (z >= -.75) & (z <= 0)
    sheet_points = (abs(x) <= .25) & (y == 0) & (z >= 0) & (z <= .75)
    faces = sorted({tuple(sorted(f)) for t in tets for f in combinations(t, 3)})
    if geometry == 'rings':
        solid_points[:] = False
        radius = np.max(np.abs(points), axis=1)
        annulus = (radius >= .75) & (radius <= 1.)
        sheet_faces = np.asarray([f for f in faces if annulus[list(f)].all()
                                  and np.any(np.all(points[list(f)] == 0, axis=0))])
        sheet_points = np.zeros(len(points), dtype=bool)
        sheet_points[np.unique(sheet_faces)] = True
        # Radial cube-to-sphere mapping keeps all three coordinate planes and
        # their intersections exact. Square contour levels become circle polygons.
        norm = np.linalg.norm(points, axis=1)
        points = points * np.divide(radius, norm, out=np.ones_like(norm), where=norm > 0)[:, None]
        assert np.all(np.linalg.det(points[tets[:, 1:]] - points[tets[:, :1]]) > 0)
    else:
        sheet_faces = np.asarray([f for f in faces if sheet_points[list(f)].all()])
    inside = solid_points | sheet_points
    core = np.all(solid_points[tets], axis=1)
    counts = Counter(tuple(sorted(e)) for f in sheet_faces for e in combinations(f, 2))
    # The bottom edge lies on the solid; only the remaining three sides are free.
    rim = np.asarray([e for e, n in sorted(counts.items()) if n == 1 and
                      (geometry == 'rings' or not np.all(points[list(e), 2] == 0))])
    source = {'V': points, 'cells': {
        'triangle': {'connectivity': sheet_faces},
        'edge': {'connectivity': rim}}}
    if np.any(core):
        source['cells']['tetrahedron'] = {'connectivity': tets[core]}
    wm.write_mesh(str(output / 'input.vtu'), source)

    # Full-star stellar splits of input/noninput edges retain an exact source
    # parent and a conforming ambient tetrahedral partition on both sides.
    p = list(points)
    labels = list(np.where(inside, 1, -1))
    corr = [-1] * len(p)
    live = {i: tuple(t) for i, t in enumerate(tets)}
    source_simplices = {
        size: {tuple(sorted(s)) for t in tets[core] for s in combinations(t, size)}
        for size in (2, 3, 4)}
    for f in sheet_faces:
        for size in (2, 3):
            source_simplices[size].update(tuple(sorted(s)) for s in combinations(f, size))
    embedding_splits = {}
    for size in (4, 3, 2):
        invalid = sorted({tuple(sorted(s)) for t in live.values() if t is not None
                          for s in combinations(t, size)
                          if all(labels[v] == 1 for v in s)} - source_simplices[size])
        embedding_splits[str(size)] = len(invalid)
        for simplex in invalid:
            center = len(p)
            p.append(points[list(simplex)].mean(axis=0))
            labels.append(-1)
            corr.append(-1)
            for ti, t in list(live.items()):
                if t is None or not set(simplex).issubset(t):
                    continue
                live[ti] = None
                for removed in simplex:
                    child = list(t)
                    child[child.index(removed)] = center
                    live[len(live)] = tuple(child)
    stars = defaultdict(set)
    def register(t):
        ti = len(live)
        live[ti] = tuple(t)
        for e in combinations(t, 2):
            stars[tuple(sorted(e))].add(ti)
    for ti, t in live.items():
        if t is None:
            continue
        for e in combinations(t, 2):
            stars[tuple(sorted(e))].add(ti)
    cut = [e for e in sorted(stars) if (labels[e[0]] == 1) != (labels[e[1]] == 1)]
    cut.sort(key=lambda e: (e[0] if labels[e[0]] == 1 else e[1], e))
    for a, b in cut:
        v = len(p)
        p.append((p[a] + p[b]) / 2)
        labels.append(2)
        corr.append(a if labels[a] == 1 else b)
        for ti in sorted(stars[(a, b)]):
            t = live[ti]
            if t is None:
                continue
            for e in combinations(t, 2):
                stars[tuple(sorted(e))].discard(ti)
            live[ti] = None
            first, second = list(t), list(t)
            first[first.index(a)] = v
            second[second.index(b)] = v
            register(first)
            register(second)
    p = np.asarray(p)
    c = np.asarray([t for t in live.values() if t is not None])
    labels = np.asarray(labels)
    core = np.all(labels[c] == 1, axis=1)
    band = np.all(labels[c] > 0, axis=1) & np.any(labels[c] == 1, axis=1) & ~core
    det = np.linalg.det(p[c[:, 1:]] - p[c[:, :1]])
    assert np.all(det > 0)
    expected_volume = np.linalg.det(points[tets[:, 1:]] - points[tets[:, :1]]).sum() / 6
    assert np.isclose(det.sum() / 6, expected_volume, atol=1e-12)
    assert np.isclose(det[core].sum() / 6, .75 if geometry == 'cube' else 0, atol=1e-12)
    owners = Counter(tuple(sorted(f)) for t in c for f in combinations(t, 3))
    assert max(owners.values()) == 2
    original_owners = Counter(tuple(sorted(f)) for t in tets for f in combinations(t, 3))
    exterior = np.array([f for f, n in original_owners.items() if n == 1])
    assert {f for f, n in owners.items() if n == 1} == set(map(tuple, exterior))
    construction = {'V': p, 'vertex_attributes': {
        'labels': field(labels), 'vid': field(np.arange(len(p))),
        'corr_input_vid': field(corr)}, 'cells': {'tetrahedron': {
            'connectivity': c, 'attributes': {
                'tag_0': field(core.astype(int)), 'offset_tag': field(band.astype(int))}}}}
    wm.write_mesh(str(output / 'construction.msh'), construction)
    np.savez_compressed(output / 'reference.npz', points=points, sheet=sheet_faces,
                        rim=rim, solid=tets[np.all(solid_points[tets], axis=1)],
                        solid_vertices=np.flatnonzero(solid_points), exterior_faces=exterior,
                        domain_volume=expected_volume)
    common = {'input': 'construction', 'iterations': 5, 'prism_dominant': True,
              'keep_background_mesh': True, 'shell_target_thickness': thickness,
              'quality_improvement': True, 'quality_improvement_options': {
                  'cycles': 1, 'topology_enabled': False,
                  'mixed_smoothing_sweeps': sweeps, 'time_limit': 300,
                  'quality_target': quality_target, 'smoothing_target': smoothing_target,
                  'thickness_weight': 100, 'thickness_smoothing_weight': 10}}
    for name, enabled in [('off', False), ('on', True)]:
        options = copy.deepcopy(common)
        options['quality_improvement_options']['preserve_open_boundary'] = enabled
        save_json(output / f'{name}.json', options)
    binary = Path(wm._core.__file__) if hasattr(wm, '_core') else None
    save_json(output / 'provenance.json', {
        'geometry_kind': geometry,
        'geometry': ('three orthogonal planar annular sheets, inner radius 0.75 and outer radius 1'
                     if geometry == 'rings' else '1 x 1 x 0.75 solid cube; attached 0.5 x 0.75 upright sheet at y=0'),
        'construction': 'structured embedding and conforming full-star midpoint splits',
        'spacing': spacing, 'single_side_thickness': thickness,
        'construction_vertices': len(p), 'construction_tets': len(c),
        'embedding_stellar_splits_by_simplex_size': embedding_splits,
        'input_volume_tets': int(core.sum()), 'band_tets': int(band.sum()),
        'free_rim_segments': len(rim), 'domain_volume': float(det.sum() / 6),
        'source_sheet_triangles': len(sheet_faces),
        'source_intersection_edges': int(sum(n > 2 for n in counts.values())),
        'runner_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'minimum_construction_tet_volume': float(det.min() / 6),
        'core_binary': str(binary),
        'core_sha256': hashlib.sha256(binary.read_bytes()).hexdigest() if binary else None,
        'construction_sha256': hashlib.sha256((output / 'construction.msh').read_bytes()).hexdigest(),
        'scope': 'preserve_open_boundary only; construction-time open-boundary trimming runs in both cases',
        'topology': 'quality topology operations disabled in both cases to isolate curve fitting and smoothing'})


def run_case(output, name):
    options = json.loads((output / f'{name}.json').read_text())
    outputs, report = wm.prismatic_mesh(options, {
        'construction': wm.read_mesh(str(output / 'construction.msh'))})
    mesh = outputs['mesh']
    wm.write_mesh(str(output / f'{name}.vtu'), mesh)
    wm.write_mesh(str(output / f'{name}.msh'), mesh)
    save_json(output / f'{name}_report.json', report)
    physical = copy.deepcopy(mesh)
    for block in physical['cells'].values():
        mask = np.asarray(block['attributes']['region']['values']).ravel() != 3
        block['connectivity'] = np.asarray(block['connectivity'])[mask]
        for attribute in block['attributes'].values():
            attribute['values'] = np.asarray(attribute['values'])[mask]
    physical['cells'] = {k: v for k, v in physical['cells'].items() if len(v['connectivity'])}
    wm.write_mesh(str(output / f'{name}_solid_shell.vtu'), physical)
    print(name, 'completed', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--spacing', type=float, default=.125)
    parser.add_argument('--geometry', choices=['cube', 'rings'], default='rings')
    parser.add_argument('--thickness', type=float, default=.04)
    parser.add_argument('--sweeps', type=int, default=60)
    parser.add_argument('--quality-target', type=float, default=20)
    parser.add_argument('--smoothing-target', type=float, default=18)
    parser.add_argument('--case', choices=['off', 'on'], help=argparse.SUPPRESS)
    args = parser.parse_args()
    output = (args.output or ROOT / f'mydata/open_boundary_{args.geometry}/20261216').resolve()
    output.mkdir(parents=True, exist_ok=True)
    if args.case:
        run_case(output, args.case)
        return
    if not np.isfinite(args.thickness) or args.thickness <= 0:
        parser.error('Thickness must be positive and finite')
    if args.sweeps <= 0:
        parser.error('Sweeps must be positive')
    if not 3 <= args.smoothing_target < args.quality_target:
        parser.error('Require 3 <= smoothing-target < quality-target')
    prepare(output, args.spacing, args.thickness, args.sweeps,
            args.quality_target, args.smoothing_target, args.geometry)
    for name in ['off', 'on']:
        with (output / f'{name}.log').open('w') as log:
            subprocess.run([sys.executable, str(Path(__file__).resolve()),
                            '--output', str(output), '--case', name], check=True,
                           stdout=log, stderr=subprocess.STDOUT)
        print(name, 'completed', flush=True)
    renderer = 'render_rings.py' if args.geometry == 'rings' else 'render.py'
    subprocess.run([sys.executable, str(Path(__file__).with_name(renderer)),
                    str(output)], check=True)
    print(output, flush=True)


if __name__ == '__main__':
    main()
