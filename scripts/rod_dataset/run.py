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
import shutil
import sys
import time

import numpy as np

from resample import read_obj, resample_file, statistics
from merge_close_edges import merge_file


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
    merge_enabled = config.pop('merge_close_edges', False)
    if not isinstance(merge_enabled, bool):
        raise ValueError('preprocessing.merge_close_edges must be a boolean')
    config['max_deviation'] = config.pop('max_deviation_rel') * geometry_scale(rod, box)
    if merge_enabled:
        # Contacts change with radius, so they must precede each radius's own
        # resampling/embedding. Exact source crossings are intentionally repairable.
        points, edges = read_obj(rod)
        length = np.linalg.norm(points[edges[:, 1]] - points[edges[:, 0]], axis=1)
        target = config['target_length']
        target = float(length[length > 0].mean()) if target is None and np.any(length > 0) else target
        if target is None or not np.isfinite(target) or target <= 0:
            raise ValueError('Expected a positive resampling target length')
        source = output/'input/rod_source.obj'
        source.parent.mkdir(parents=True, exist_ok=True)
        if source.resolve() != rod.resolve():
            shutil.copyfile(rod, source)
        report = {'target_length': target, 'before': statistics(points, edges, target),
                  'state': 'merge_and_resample_per_radius'}
        save_json(output/'input/report.json', report)
    else:
        report = resample_file(rod, output/'input', **config)
    save_json(output/'input/provenance.json', {
        'rod': str(rod), 'rod_sha256': sha256(rod),
        'box': str(box), 'box_sha256': sha256(box),
        'preprocessing': {**config, 'merge_close_edges': merge_enabled},
        'script_sha256': sha256(HERE/'resample.py'),
        'edge_merger_sha256': sha256(HERE/'merge_close_edges.py'),
    })
    if merge_enabled:
        print(f"{case['name']}: prepared {report['before']['edges']} source edges for per-radius welding",
              flush=True)
    else:
        print(f"{case['name']}: resampled {report['before']['edges']} -> {report['after']['edges']} edges",
              flush=True)
    return output


def prepare_radius_input(case, output, settings, radius):
    if not settings['preprocessing'].get('merge_close_edges', False):
        return output/'input/rod_uniform.obj'
    directory = output / ('radius_' + format(radius, '.12g').replace('.', 'p')) / 'input'
    source = output/'input/rod_source.obj'
    if not source.exists():
        source = Path(case['rod'])
    config = copy.deepcopy(settings['preprocessing'])
    config.pop('merge_close_edges', None)
    config['max_deviation'] = config.pop('max_deviation_rel') * geometry_scale(source, Path(case['box']))
    if config['target_length'] is None:
        vertices, edges = read_obj(source)
        lengths = np.linalg.norm(vertices[edges[:, 1]] - vertices[edges[:, 0]], axis=1)
        config['target_length'] = float(lengths[lengths > 0].mean())
    provenance = {'source': str(source), 'source_sha256': sha256(source),
                  'distance': radius, 'resampling': config,
                  'runner_sha256': sha256(Path(__file__)),
                  'edge_merger_sha256': sha256(HERE/'merge_close_edges.py'),
                  'resampler_sha256': sha256(HERE/'resample.py')}
    key = hashlib.sha256(json.dumps(provenance, sort_keys=True).encode()).hexdigest()
    record = directory/'preprocessing.json'
    path = directory/'rod_uniform.obj'
    if record.exists() and path.exists() and (directory/'report.json').exists():
        cached = json.loads(record.read_text())
        if cached.get('key') == key and cached.get('output_sha256') == sha256(path):
            return path
    merged, first = merge_file(source, directory/'contacts', radius)
    report = resample_file(merged, directory, **config)
    # Resampling shortcuts may create a new contact. Weld once more as the final
    # geometric step so the actual embedding input has no unresolved contacts.
    final, last = merge_file(path, directory/'final_contacts', radius)
    shutil.copyfile(final, path)
    points, edges = read_obj(path)
    report['after'] = statistics(points, edges, report['target_length'])
    report['contact_merge'] = first
    report['post_resampling_contact_merge'] = last
    save_json(directory/'report.json', report)
    save_json(record, {'key': key, **provenance, 'output_sha256': sha256(path)})
    print(f"{case['name']} r={radius:g}: welded {first['merges']} + {last['merges']} contacts; "
          f"{len(edges)} input edges", flush=True)
    return path


def pipeline_spec(case, output, settings, radius, sorted_marching):
    radius_directory = 'radius_' + format(radius, '.12g').replace('.', 'p')
    directory = radius_directory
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
    rod_input = prepare_radius_input(case, output, settings, radius)
    embedding_save = (f'{radius_directory}/embedding/checkpoint'
                      if settings['preprocessing'].get('merge_close_edges', False)
                      else 'embedding/checkpoint')
    spec = {
        'cache': 'cache',
        'inputs': {'box': case['box'], 'rod': str(rod_input)},
        'stages': [
            {'name': 'embedding', 'component': 'simwild', 'save': embedding_save, 'options': embedding},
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
        spec = json.loads(config.read_text())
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
                input_report = Path(spec['inputs']['rod']).parent/'report.json'
                target = json.loads(input_report.read_text())['target_length']
                save_json(output/Path(spec['stages'][0]['save']).parent/'curve_statistics.json',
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
    parser.add_argument('--merge-close-edges', action='store_true',
                        help='Weld segment contacts closer than rod radius before each embedding')
    args = parser.parse_args()
    if not all(math.isfinite(r) and r > 0 for r in args.radii):
        parser.error('--radii must be finite and positive')
    if len(args.radii) != len(set(args.radii)):
        parser.error('--radii contains duplicates')
    settings = json.loads(args.settings.read_text())
    if args.merge_close_edges:
        settings['preprocessing']['merge_close_edges'] = True
    cases = read_cases(args.dataset.resolve(), args.case)
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=True)
    wm = Pipeline = None
    if not args.prepare_only:
        import wildmeshing as wm
        from wildmeshing.pipeline import Pipeline
    provenance = {'settings': settings, 'radii': args.radii,
                  'runner_sha256': sha256(Path(__file__)), 'resampler_sha256': sha256(HERE/'resample.py'),
                  'edge_merger_sha256': sha256(HERE/'merge_close_edges.py')}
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
