"""Run prepared rod/box OBJ cases through resampling, SimWild, offsets and prisms.

Requires NumPy and this checkout's wildmeshing Python bindings. Paths in the
dataset JSON are relative to that JSON. A case has name, rod and box entries.
Use --case to select cases for a scheduler job. Repeating a command resumes
matching native pipeline checkpoints. The radius is in model coordinate units.
"""

import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import time

import numpy as np

from resample import read_obj, resample_file, statistics


HERE = Path(__file__).resolve().parent


def save_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def geometry_scale(rod, box):
    rod_points, _ = read_obj(rod)
    box_points = []
    for line in box.read_text().splitlines():
        fields = line.split()
        if fields and fields[0] == 'v':
            box_points.append([float(x) for x in fields[1:4]])
    if not box_points:
        raise ValueError('The bounding box OBJ must contain vertices')
    points = np.vstack([rod_points, box_points])
    diagonal = float(np.linalg.norm(np.ptp(points, axis=0)))
    if not np.isfinite(points).all() or diagonal <= 0:
        raise ValueError('Expected finite input geometry with a positive bounding box diagonal')
    return diagonal


def prepare_case(case, root, settings):
    output = root / case['name']
    output.mkdir(parents=True, exist_ok=True)
    rod, box = Path(case['rod']), Path(case['box'])
    config = copy.deepcopy(settings['preprocessing'])
    config['max_deviation'] = config.pop('max_deviation_rel') * geometry_scale(rod, box)
    report = resample_file(rod, output/'input', **config)
    save_json(output/'input/provenance.json', {
        'rod': str(rod), 'rod_sha256': sha256(rod),
        'box': str(box), 'box_sha256': sha256(box),
        'preprocessing': config, 'script_sha256': sha256(HERE/'resample.py'),
    })
    print(f"{case['name']}: resampled {report['before']['edges']} -> {report['after']['edges']} edges",
          flush=True)
    return output


def pipeline_spec(case, output, settings, radius, sorted_marching):
    directory = 'radius_' + format(radius, '.12g').replace('.', 'p')
    if sorted_marching:
        directory += '_sorted'
    embedding = copy.deepcopy(settings['embedding'])
    embedding['input'] = [{'from': 'box', 'output': 'mesh'}, {'from': 'rod', 'output': 'mesh'}]
    offset = copy.deepcopy(settings['offset'])
    offset.update(input={'from': 'embedding', 'output': 'mesh'},
                  envelope={'from': 'embedding', 'output': 'envelope'},
                  envelope_size={'from': 'embedding', 'report': 'eps'},
                  sorted_marching=sorted_marching)
    offset['offsets'][0]['target_distance'] = radius
    prism = copy.deepcopy(settings['prism'])
    prism.update(input={'from': 'offset', 'output': 'mesh'}, input_tags='box & !box',
                 offset_tags='rod_band', rod_radius=radius)
    spec = {
        'cache': 'cache',
        'inputs': {'box': case['box'], 'rod': str(output/'input/rod_uniform.obj')},
        'stages': [
            {'name': 'embedding', 'component': 'simwild', 'save': 'embedding/checkpoint', 'options': embedding},
            {'name': 'offset', 'component': 'topological_offset',
             'save': f'{directory}/offset/checkpoint', 'options': offset},
            {'name': 'prism', 'component': 'prismatic_mesh',
             'save': f'{directory}/prism/checkpoint', 'options': prism},
        ],
    }
    path = output / (directory + '.json')
    save_json(path, spec)
    return path, output/directory


def mesh_summary(mesh):
    result = {}
    for kind, block in mesh['cells'].items():
        if kind not in ('tetrahedron', 'prism', 'pyramid'):
            continue
        fields = block.get('attributes', {})
        row = {'count': len(block['connectivity'])}
        quality = fields.get('AMIPS_native', {}).get('values')
        if quality is not None:
            quality = np.asarray(quality).ravel()
            if not np.isfinite(quality).all():
                raise ValueError(f'Nonfinite native AMIPS in {kind}')
            row['AMIPS_native'] = {'maximum': float(quality.max()),
                                   'p95': float(np.quantile(quality, .95)),
                                   'above_100': int((quality > 100).sum())}
        if 'region' in fields:
            regions = np.asarray(fields['region']['values']).ravel()
        elif 'offset_tag' in fields and 'tag_0' in fields:
            regions = np.where(np.asarray(fields['tag_0']['values']).ravel() == 1, 1,
                               np.where(np.asarray(fields['offset_tag']['values']).ravel() == 1, 2, 3))
        else:
            regions = None
        if regions is not None:
            row['region_counts'] = {str(int(i)): int((regions == i).sum()) for i in np.unique(regions)}
        result[kind] = row
    return result


def embedding_statistics(mesh, target):
    block = mesh['cells']['edge']
    tags = block['attributes']['tags']
    edges = block['connectivity'][tags['values'][:, tags['labels'].index('rod')] == 1]
    used, indices = np.unique(edges.ravel(), return_inverse=True)
    return statistics(mesh['V'][used], indices.reshape(-1, 2), target)


def export_mesh(wm, mesh, path):
    wm.write_mesh(str(path.with_suffix('.msh')), mesh)
    viewing = copy.deepcopy(mesh)
    if 'prism' in viewing['cells']:
        block = viewing['cells']['prism']
        block['connectivity'] = block['connectivity'][:, [0, 2, 1, 3, 5, 4]]
    wm.write_mesh(str(path.with_suffix('.vtu')), viewing)


def run_radius(case, output, settings, radius, wm, Pipeline):
    attempts = []
    for sorted_marching in (False, True):
        config, directory = pipeline_spec(case, output, settings, radius, sorted_marching)
        directory.mkdir(parents=True, exist_ok=True)
        status = {'radius': radius, 'sorted_marching': sorted_marching,
                  'config': str(config), 'state': 'running', 'stages': {}}
        start = time.monotonic()
        pipeline = Pipeline.load(str(config))
        pipeline.process = True
        retryable = False

        def completed(name, stage):
            if name in pipeline.inputs:
                return
            status['stages'][name] = {'source': stage['source'], 'log': stage['log']}
            save_json(directory/f'{name}_report.json', stage['report'])
            if name == 'embedding':
                target = json.loads((output/'input/report.json').read_text())['target_length']
                save_json(output/'embedding/curve_statistics.json',
                          embedding_statistics(stage['outputs']['mesh'], target))
            if name == 'prism':
                hybrid = stage['report'].get('hybrid', {})
                quality = hybrid.get('quality_improvement', hybrid)
                native_quality = quality.get('final_quality', hybrid.get('final_native_quality', {}))
                status['native_quality_by_region_and_cell_type'] = native_quality
                construction = quality.get('construction', hybrid)
                status['construction'] = {key: construction[key] for key in (
                    'accepted_layers', 'rejected_layers', 'layer_rejections', 'checks'
                ) if key in construction}
                for key, stem in [('mesh', 'result_with_background'), ('input_and_shell', 'rod_only')]:
                    if key in stage['outputs']:
                        export_mesh(wm, stage['outputs'][key], directory/stem)
                        status[stem] = mesh_summary(stage['outputs'][key])
                rod_counts = {kind: row['count'] for kind, row in status.get('rod_only', {}).items()}
                if sum(rod_counts.values()):
                    status['rod_prism_count_fraction'] = rod_counts.get('prism', 0) / sum(rod_counts.values())
            save_json(directory/'status.json', status)
            print(f"{case['name']} r={radius:g}: {name} {stage['source']}", flush=True)

        save_json(directory/'status.json', status)
        try:
            pipeline.run(on_stage=completed)
            status['state'] = 'complete'
            status['surface_self_intersection_check'] = 'not_run'
        except Exception as error:
            status['state'] = 'failed'
            status['error'] = str(error)
            failure_log = getattr(error, 'log', None)
            if failure_log:
                status['failed_stage_log'] = failure_log
                retryable = (getattr(error, 'stage', None) == 'prism' and
                             'rod position optimization: nonfinite initial energy' in
                             Path(failure_log).read_text(errors='replace'))
        status['seconds'] = time.monotonic() - start
        save_json(directory/'status.json', status)
        attempts.append(status)
        if status['state'] == 'complete':
            return {'radius': radius, 'state': 'complete', 'attempts': attempts}
        # The observed r=.025 failure is in rod position energy initialization.
        # Retry that failure with a different conforming marching split order.
        if sorted_marching or not retryable:
            break
        print(f"{case['name']} r={radius:g}: retrying with sorted_marching=true", flush=True)
    return {'radius': radius, 'state': 'failed', 'attempts': attempts}


def read_cases(path, selected):
    data = json.loads(path.read_text())
    cases = data['cases']
    if not isinstance(cases, list) or not cases:
        raise ValueError('Dataset cases must be a nonempty list')
    names = set()
    for case in cases:
        name = case['name']
        if not isinstance(name, str):
            raise ValueError('Each case name must be a string')
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', name) or name in names:
            raise ValueError(f'Invalid or duplicate case name {name!r}')
        names.add(name)
        for field in ('rod', 'box'):
            case[field] = str((path.parent / case[field]).resolve())
    if selected and set(selected) - names:
        raise ValueError(f'Unknown cases {set(selected) - names}')
    return [case for case in cases if not selected or case['name'] in selected]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True, type=Path,
                        help='JSON with cases [{name, rod, box}]; paths relative to this file')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--settings', type=Path, default=HERE/'settings.json')
    parser.add_argument('--radii', nargs='+', type=float, default=[.010])
    parser.add_argument('--case', action='append', help='Repeat to select cases, e.g. in Slurm')
    parser.add_argument('--prepare-only', action='store_true', help='Write prepared input and pipeline JSONs')
    args = parser.parse_args()
    if not all(math.isfinite(r) and r > 0 for r in args.radii):
        parser.error('--radii must be finite and positive')
    if len(args.radii) != len(set(args.radii)):
        parser.error('--radii contains duplicates')
    settings = json.loads(args.settings.read_text())
    cases = read_cases(args.dataset.resolve(), args.case)
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=True)
    wm = Pipeline = None
    if not args.prepare_only:
        import wildmeshing as wm
        from wildmeshing.pipeline import Pipeline
    provenance = {'settings': settings, 'radii': args.radii,
                  'runner_sha256': sha256(Path(__file__)), 'resampler_sha256': sha256(HERE/'resample.py')}
    if wm:
        provenance['native_module_sha256'] = sha256(Path(wm._core.__file__))
    failed = False
    for case in cases:
        output = root/case['name']
        try:
            output = prepare_case(case, root, settings)
            save_json(output/'run_manifest.json', provenance)
            results = []
            for radius in args.radii:
                if args.prepare_only:
                    pipeline_spec(case, output, settings, radius, False)
                else:
                    results.append(run_radius(case, output, settings, radius, wm, Pipeline))
                    save_json(output/'summary.json', results)
            failed |= any(result['state'] == 'failed' for result in results)
        except Exception as error:
            failed = True
            save_json(output/'case_error.json', {'error': str(error)})
            print(f"{case['name']}: {error}", file=sys.stderr, flush=True)
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
