"""Run and verify pure-BG smoothing on the saved ratio-0.1 comparison.

PYTHONPATH=build/bin python scripts/open_boundary_comparison/bg_smoothing.py
Use --finalize-only to verify/export an already completed pair without rerunning it.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shlex
import subprocess

import numpy as np
import wildmeshing as wm

ROOT = Path(__file__).resolve().parents[2]


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            h.update(data)
    return h.hexdigest()


def compile_driver(stem, output):
    flags = (ROOT / 'build/components/prismatic_mesh/wmtk/components/prismatic_mesh/'
             'CMakeFiles/wmtk_prismatic_mesh.dir/flags.make').read_text().splitlines()
    options = []
    for line in flags:
        if line.startswith(('CXX_INCLUDES =', 'CXX_DEFINES =')):
            options.extend(shlex.split(line.split('=', 1)[1]))
    cmd = ['/usr/bin/c++', '-O2', '-std=c++20', '-frounding-math', '-ffp-contract=off',
           *options, str(Path(__file__).with_name(stem + '.cpp')),
           str(ROOT / 'build/libwildmeshing_toolkit.a'),
           str(ROOT / 'build/_deps/mshio-build/libmshio.a'),
           str(ROOT / 'build/_deps/spdlog-build/libspdlog.a'),
           '/opt/homebrew/lib/libgmp.dylib', '-o', str(output)]
    subprocess.run(cmd, check=True)


def verify_and_export(source, destination):
    a, b = wm.read_mesh(str(source)), wm.read_mesh(str(destination))
    p, v = np.asarray(a['V']), np.asarray(b['V'])
    assert p.shape == v.shape and set(a['cells']) == set(b['cells'])
    fixed = np.asarray(a['vertex_attributes']['labels']['values']).ravel() == 1
    # This example's exterior is a box; match the production boundary tolerance.
    fixed |= np.any((abs(p - p.min(axis=0)) < 1e-10) |
                    (abs(p - p.max(axis=0)) < 1e-10), axis=1)
    for kind, block in a['cells'].items():
        other = b['cells'][kind]
        assert np.array_equal(block['connectivity'], other['connectivity'])
        for key, data in block['attributes'].items():
            assert np.array_equal(data['values'], other['attributes'][key]['values'], equal_nan=True)
        attr = block['attributes']
        material = ((np.asarray(attr['offset_tag']['values']).ravel() == 1) |
                    (np.asarray(attr['tag_0']['values']).ravel() == 1))
        fixed[np.unique(np.asarray(block['connectivity'])[material])] = True
    for key, data in a['vertex_attributes'].items():
        assert np.array_equal(data['values'], b['vertex_attributes'][key]['values'], equal_nan=True)
    assert np.array_equal(p[fixed], v[fixed])
    displacement = np.linalg.norm(v - p, axis=1)
    wm.write_mesh(str(destination.with_suffix('.vtu')), b)
    return {'connectivity_and_region_tags_identical': True,
            'original_point_and_cell_attributes_preserved': True,
            'shell_input_and_exterior_coordinates_exactly_preserved': True,
            'moved_vertices': int(np.count_nonzero(displacement)),
            'maximum_displacement': float(displacement.max()),
            'source_sha256': digest(source), 'output_sha256': digest(destination)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results', type=Path,
                        default=ROOT / 'mydata/open_boundary_throw/20261216_ratio0p1')
    parser.add_argument('--finalize-only', action='store_true')
    args = parser.parse_args()
    root = args.results.resolve()
    out = root / 'bg_smoothing'
    out.mkdir(exist_ok=True)
    if not args.finalize_only:
        compile_driver('smooth_bg', out / 'smooth_bg')
        compile_driver('audit_quality', out / 'audit_quality')
        thickness = json.loads((root / 'thickness_settings.json').read_text())
        for name in ('keep', 'throw'):
            print('Running production BG smoothing:', name, flush=True)
            with (out / f'{name}_smoothing.log').open('w') as stream:
                subprocess.run([str(out / 'smooth_bg'), str(root / f'{name}.msh'),
                                str(out / f'{name}.msh'), str(out / f'{name}_smoothing.json'),
                                str(thickness['upstream_offset_target_distance']),
                                str(thickness['input_mean_edge_length'])],
                               stdout=stream, stderr=subprocess.STDOUT, check=True)
            subprocess.run([str(out / 'audit_quality'), str(out / f'{name}.msh'),
                            str(out / f'{name}_native_amips.json')],
                           stdout=subprocess.DEVNULL, check=True)
    summary, rows = {}, []
    for name in ('keep', 'throw'):
        print('Verifying saved mesh and exporting VTU:', name, flush=True)
        report = json.loads((out / f'{name}_smoothing.json').read_text())
        audit = json.loads((out / f'{name}_native_amips.json').read_text())
        baseline = json.loads((root / f'{name}_native_amips.json').read_text())
        assert audit['all_native_jacobians_positive']
        for key, stats in audit['statistics'].items():
            for metric in ('maximum', 'p95', 'mean', 'count'):
                assert np.isclose(stats[metric], report['after'][key][metric], rtol=1e-13, atol=0)
                assert np.isclose(baseline['statistics'][key][metric], report['before'][key][metric],
                                  rtol=1e-13, atol=0)
            if key.startswith('shell_'):
                assert report['before'][key] == report['after'][key]
            if key.startswith('background_'):
                rows.append([name, key, stats['count'],
                             *(report['before'][key][k] for k in ('maximum', 'p95', 'mean', 'over_100')),
                             *(report['after'][key][k] for k in ('maximum', 'p95', 'mean', 'over_100'))])
        verification = verify_and_export(root / f'{name}.msh', out / f'{name}.msh')
        assert verification['moved_vertices'] == report['moved_vertices']
        summary[name] = {'before': report['before'], 'after': report['after'],
                         'verification': verification,
                         'smoothing_seconds': report['relocation']['seconds'],
                         'wall_seconds_including_io': report['wall_seconds_including_io'],
                         'timed_out': report['relocation']['timed_out'],
                         'status': report['relocation']['status']}
    (out / 'comparison.json').write_text(json.dumps(summary, indent=2) + '\n')
    with (out / 'comparison.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['case', 'region_type', 'count', 'before_max', 'before_p95', 'before_mean',
                         'before_over100', 'after_max', 'after_p95', 'after_mean', 'after_over100'])
        writer.writerows(rows)
    lines = ['# BG smoothing only', '',
             'Existing ratio-0.1 construction outputs; production `relocate_background_quality`.',
             'Only pure BG vertex positions may change. No connectivity operations or shell smoothing.',
             'Default threshold 100, AMIPS objective target 18, up to 120 seconds per case.',
             'Single-vertex / volume-feasible joint / one-ring joint gradient phases are enabled.', '',
             '| Case | BG cell type | Max before | Max after | P95 before | P95 after | Mean before | Mean after | >100 before | >100 after |',
             '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for case, kind, _, mx0, p0, mean0, bad0, mx1, p1, mean1, bad1 in rows:
        label = 'Without handling' if case == 'keep' else 'With handling'
        lines.append(f'| {label} | {kind} | {mx0:.6g} | {mx1:.6g} | {p0:.6g} | {p1:.6g} | {mean0:.6g} | {mean1:.6g} | {bad0} | {bad1} |')
    lines.extend(['', 'Saved meshes were re-read and audited for positive native Jacobians.',
                  'Shell/input/exterior coordinates, all cell connectivity and existing attributes were verified unchanged.',
                  'AMIPS values are raw native AMIPS, ideal=3; P95 uses linear interpolation.',
                  'The original meshes, packages and table have been retained.', '',
                  '[Without handling mesh](keep.vtu) · [With handling mesh](throw.vtu) · [Comparison data](comparison.json)', ''])
    (out / 'README.md').write_text('\n'.join(lines))
    provenance = {'driver_sha256': digest(Path(__file__).with_name('smooth_bg.cpp')),
                  'production_background_optimizer_sha256': digest(ROOT /
                      'components/prismatic_mesh/wmtk/components/prismatic_mesh/quality/background_optimizer.hpp'),
                  'production_native_quality_sha256': digest(ROOT /
                      'components/prismatic_mesh/wmtk/components/prismatic_mesh/quality/native_mixed.hpp')}
    (out / 'provenance.json').write_text(json.dumps(provenance, indent=2) + '\n')
    print('\n'.join(lines), flush=True)


if __name__ == '__main__':
    main()
