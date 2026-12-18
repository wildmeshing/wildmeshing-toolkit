"""Append the saved ratio-0.1 ablation to a supplied 21-column LaTeX table.

Requires keep_native_amips.json / throw_native_amips.json from audit_quality.cpp.
Use --bg-smoothed for the independently audited BG-smoothing outputs.
The supplied table and all previous data rows are preserved.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import re


def sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def number(value):
    if value >= 100000:
        mantissa, exponent = f'{value:.2e}'.split('e')
        return rf'${mantissa}\!\times\!10^{{{int(exponent)}}}$'
    return f'{value:.2f}'


def log_span(path):
    stamps = re.findall(r'^\[(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\]',
                        path.read_text(), flags=re.M)
    first, last = (datetime.fromisoformat(stamps[i]) for i in (0, -1))
    return {'first_message': first.isoformat(), 'last_message': last.isoformat(),
            'seconds': (last - first).total_seconds(),
            'definition': 'First-to-last prism-component log span; excludes loading before first message'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('template', type=Path)
    parser.add_argument('--results', type=Path,
                        default=Path('mydata/open_boundary_throw/20261216_ratio0p1'))
    parser.add_argument('--bg-smoothed', action='store_true')
    args = parser.parse_args()
    root = args.results.resolve()
    audit_root = root / 'bg_smoothing' if args.bg_smoothed else root
    source = args.template.read_text()
    assert source.count(r'\bottomrule') == 1
    assert r'll*{19}{r}' in source
    rows, metadata = [], {}
    for name, label, enabled in [('keep', 'Without handling', False),
                                 ('throw', 'With handling', True)]:
        audit_path = audit_root / f'{name}_native_amips.json'
        audit = json.loads(audit_path.read_text())
        stats = audit['statistics']
        assert audit['all_native_jacobians_positive']
        assert not any(k.startswith('input_') for k in stats)
        counts = [stats['shell_' + t]['count'] for t in ('tet', 'prism', 'pyramid')]
        total = sum(counts)
        assert sum(s['count'] for s in stats.values()) == audit['cells']
        timing = log_span(root / name / 'checkpoint.log')
        construction_seconds = timing['seconds']
        smoothing_seconds = 0
        if args.bg_smoothed:
            smoothing = json.loads((audit_root / f'{name}_smoothing.json').read_text())
            assert smoothing['shell_and_input_and_exterior_exactly_fixed']
            assert smoothing['connectivity_and_region_tags_preserved']
            smoothing_seconds = smoothing['relocation']['seconds']
            for key in stats:
                if key.startswith('shell_'):
                    assert smoothing['before'][key] == smoothing['after'][key]
        timing.update({
            'construction_seconds': construction_seconds,
            'background_smoothing_seconds': smoothing_seconds,
            'seconds': construction_seconds + smoothing_seconds,
            'definition': 'Prism construction log span plus measured production BG-relocation time'})
        fields = [label, '0.10', *(f'{100 * n / total:.2f}' for n in counts)]
        for key in ('shell_tet', 'shell_prism', 'shell_pyramid',
                    'background_tet', 'background_pyramid'):
            fields.extend(number(stats[key][q]) if key in stats else '--'
                          for q in ('maximum', 'p95', 'mean'))
        fields.append(f"{timing['seconds']:.1f}")
        assert len(fields) == 21
        rows.append('      ' + ' & '.join(fields) + r' \\')
        metadata[name] = {
            'open_boundary_handling': enabled, 'thickness_ratio': 0.1,
            'quality_improvement': False,
            'background_smoothing': args.bg_smoothed,
            'source_mesh': str(audit_root / f'{name}.msh'),
            'source_sha256': sha256(audit_root / f'{name}.msh'),
            'audit_sha256': sha256(audit_path),
            'native_cells': stats, 'shell_total': total,
            'material_cell_percentages': dict(zip(('tet', 'prism', 'pyramid'),
                                                  (100 * n / total for n in counts))),
            'time': timing}
    section = '\n'.join([
        r'      \midrule',
        r'      \multicolumn{21}{l}{\textit{Open-boundary example: intersecting annular shells}} \\',
        *rows, ''])
    table = source.replace(r'      \bottomrule', section + r'      \bottomrule')
    old_caption = 'Dragon and Torus statistics are taken from independent audits of saved native cells.'
    assert old_caption in table
    table = table.replace(old_caption,
        'Dragon, Torus and open-boundary statistics are taken from independent audits of saved native cells.')
    table = table.replace(
        'Time is the measured prism-stage wall time, including quality improvement\n'
        '  and excluding embedding, offset generation and independent auditing.',
        'Time is the prism-component running time, excluding embedding,\n'
        '  offset generation and independent auditing.')
    old_end = 'from the early shell meshes in the teaser. A dash denotes an absent cell type.}'
    assert old_end in table
    method_note = ('The open-boundary rows report construction followed by BG-only smoothing.'
                   if args.bg_smoothed else
                   'The open-boundary rows report construction outputs without quality improvement.')
    table = table.replace(old_end,
        'from the early shell meshes in the teaser.\n'
        f'  {method_note} A dash denotes an absent cell type.}}')
    # Existing data rows must be byte-for-byte unchanged.
    original_rows = [line for line in source.splitlines()
                     if ' & ' in line and line.rstrip().endswith(r'\\')]
    assert all(line in table.splitlines() for line in original_rows)
    (root / 'mesh_quality_comparison_with_openboundary.tex').write_text(table + '\n')
    (root / 'open_boundary_table_rows.tex').write_text(section)
    report = {'cases': metadata, 'table_template_sha256': sha256(args.template),
              'quality_definition': 'Production native::quality, order=4; native cells, no subdivision',
              'p95': 'Linear interpolation at 0.95*(n-1)',
              'evaluator_source_sha256': sha256(Path(__file__).with_name('audit_quality.cpp')),
              'native_header_sha256': sha256(Path(__file__).resolve().parents[2] /
                  'components/prismatic_mesh/wmtk/components/prismatic_mesh/quality/native_mixed.hpp')}
    (root / 'open_boundary_table_data.json').write_text(json.dumps(report, indent=2) + '\n')
    print(section)
    print('Validated 21 columns; previous rows unchanged; saved full table, row snippet and provenance.')


if __name__ == '__main__':
    main()
