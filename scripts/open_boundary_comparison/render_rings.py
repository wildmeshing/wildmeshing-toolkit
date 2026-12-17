"""Render the intersecting rings and compare matched rim points to immutable curves."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.colors import to_rgb
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import wildmeshing as wm

from render import distances, native_geometry, physical_faces, scalar


def view(ax, points, faces, title, source=False):
    polygons, colors = [], []
    light = np.array([-.4, -.7, .9])
    light /= np.linalg.norm(light)
    palette = ['#b0c6d4', '#b7c6ad', '#d2bba8']
    for f, region, kind in faces:
        xyz = points[list(f)]
        normal = np.cross(xyz[1]-xyz[0], xyz[2]-xyz[0])
        if np.linalg.norm(normal) < 1e-14:
            continue
        normal /= np.linalg.norm(normal)
        color = '#9db9db'
        if source:
            color = palette[int(np.argmin(np.max(np.abs(xyz), axis=0)))]
        elif kind != 'prism':
            color = '#dab99f' if kind == 'pyramid' else '#bf8aa1'
        colors.append(np.asarray(to_rgb(color))*(.72+.28*abs(normal@light)))
        polygons.append(xyz)
    ax.add_collection3d(Poly3DCollection(polygons, facecolors=colors,
                                        edgecolors='#5b718b', linewidths=.25))
    ax.set(xlim=(-1.12, 1.12), ylim=(-1.12, 1.12), zlim=(-1.12, 1.12))
    ax.set_box_aspect((1, 1, 1), zoom=1.23)
    ax.set_proj_type('ortho')
    ax.view_init(elev=23, azim=-55)
    ax.set_axis_off()
    ax.set_title(title, fontsize=15, color='#294454', pad=8)


def render(output):
    ref = np.load(output / 'reference.npz')
    provenance = json.loads((output / 'provenance.json').read_text())
    thickness = provenance['single_side_thickness']
    meshes = {name: wm.read_mesh(str(output / f'{name}.msh')) for name in ['off', 'on']}
    reports = {name: json.loads((output / f'{name}_report.json').read_text())['hybrid']['quality_improvement']
               for name in ['off', 'on']}
    curves = reports['on']['open_boundary_reference_curves']
    assert curves
    side = scalar(meshes['on'], 'open_boundary_side').astype(int)
    rows = np.flatnonzero(side > 1)
    assert len(rows)
    on_ids = scalar(meshes['on'], 'vid').astype(int)
    anchors = np.asarray(meshes['on']['vertex_attributes']['reference_base']['values'])
    errors, metrics = {}, {}
    faces = {name: physical_faces(mesh) for name, mesh in meshes.items()}
    fig = plt.figure(figsize=(7, 7), facecolor='white')
    ax = fig.add_axes([.05, .06, .9, .86], projection='3d')
    view(ax, ref['points'], [(tuple(map(int, f)), 2, 'triangle') for f in ref['sheet']],
         'Three intersecting annular shells', source=True)
    fig.text(.5, .035, 'Pure shell input: three rings, six open rims, conforming intersections',
             ha='center', fontsize=10, color='#405f73')
    fig.savefig(output / 'input_preview.png', dpi=200)
    fig.savefig(output / 'input_preview.svg')
    plt.close(fig)
    for name, mesh in meshes.items():
        ids = scalar(mesh, 'vid').astype(int)
        by_id = {int(v): i for i, v in enumerate(ids)}
        paired = np.array([by_id[int(on_ids[v])] for v in rows])
        p = np.asarray(mesh['V'])[paired]
        error = []
        for j, v in enumerate(rows):
            # Restrict each distance query to the immutable source segments
            # incident on its source anchor, then use the same side in both runs.
            incident = [c for c in curves if distances(anchors[v:v+1], np.array([c['input']]))[0] < 1e-8]
            assert incident
            segments = np.asarray([c['positive' if side[v] == 2 else 'negative'] for c in incident])
            error.append(float(distances(p[j:j+1], segments)[0]))
        error = np.asarray(error)
        errors[name] = error
        counts = {}
        maximum = 0
        shell_maximum = 0
        for kind, block in mesh['cells'].items():
            r = np.asarray(block['attributes']['region']['values']).ravel().astype(int)
            q = np.asarray(block['attributes']['AMIPS_native']['values']).ravel()
            assert np.isfinite(q).all()
            assert np.sum(r == 1) == 0
            counts[kind] = {'shell': int(np.sum(r == 2)), 'background': int(np.sum(r == 3))}
            maximum = max(maximum, float(q.max()))
            if np.any(r == 2):
                shell_maximum = max(shell_maximum, float(q[r == 2].max()))
        metrics[name] = {
            **native_geometry(mesh, ref),
            'matched_skin_rim_vertices': len(rows),
            'independent_rim_distance': {'maximum': float(error.max()), 'mean': float(error.mean()),
                                        'p95': float(np.quantile(error, .95)),
                                        'maximum_relative_to_thickness': float(error.max()/thickness)},
            'maximum_native_AMIPS': maximum, 'maximum_shell_native_AMIPS': shell_maximum,
            'cells_by_region': counts,
            'rolled_back_stages': [s['rolled_back'] for s in reports[name]['stages'] if 'rolled_back' in s],
            'selected_checkpoint': reports[name]['selected_checkpoint'],
            'quality_target_met': reports[name]['quality_target_met'],
            'final_thickness': reports[name]['final_thickness'],
            'final_validation': reports[name]['final_validation'],
            'native_boundary_statistics': reports[name]['final_open_boundary_features']}
    off_options = json.loads((output / 'off.json').read_text())
    on_options = json.loads((output / 'on.json').read_text())
    assert off_options['quality_improvement_options'].pop('preserve_open_boundary') is False
    assert on_options['quality_improvement_options'].pop('preserve_open_boundary') is True
    assert off_options == on_options
    metrics['comparison'] = {
        'only_changed_option': 'quality_improvement_options.preserve_open_boundary',
        'maximum_distance_reduction_percent': 100*(1-errors['on'].max()/errors['off'].max()),
        'matched_vertex_ids': on_ids[rows].tolist(),
        'distance_reference': 'immutable input polylines and normal translations recorded by the enabled run; same incident segments, same side, same vertex IDs in both runs',
        'scope': provenance['scope']}
    (output / 'metrics.json').write_text(json.dumps(metrics, indent=2, allow_nan=False)+'\n')
    mean_reduction = 100*(1-errors['on'].mean()/errors['off'].mean())
    summary = ['# 三个相交圆环的 open boundary 对比', '',
               f'纯 shell：三个互相垂直的平面圆环，内半径 0.75、外半径 1.0，单侧目标厚度 {thickness:g}。', '',
               '![输入](input_preview.png)', '', '![输入／关闭／开启](comparison.png)', '',
               '| 指标 | 关闭 | 开启 |', '| --- | ---: | ---: |']
    for label, values in [
        ('平均参考曲线距离', [errors[n].mean() for n in ['off', 'on']]),
        ('最大参考曲线距离', [errors[n].max() for n in ['off', 'on']]),
        ('最大 shell native AMIPS', [metrics[n]['maximum_shell_native_AMIPS'] for n in ['off', 'on']]),
        ('最大完整网格 native AMIPS', [metrics[n]['maximum_native_AMIPS'] for n in ['off', 'on']])]:
        summary.append(f'| {label} | {values[0]:.8g} | {values[1]:.8g} |')
    summary += ['', f'平均边缘距离减少 {mean_reduction:.1f}%。实际单元正性、全网格定向共形、原外边界及体积检查通过。', '',
                '两组均未达到质量目标 20。开启组仍有交点残差，两个 mixed smoothing 阶段均因 '
                '`input_patch_coverage_changed` 回滚；最终保留通过验证的拟合／背景修复检查点。', '',
                '两组只切换 `quality_improvement_options.preserve_open_boundary`。构建前的 open-boundary '
                '裁剪均开启，质量阶段拓扑操作均关闭。参考曲线来自不可变输入折线及代码定义的法向平移，'
                '距离在同一组顶点 ID 上独立重算；不是到理想解析圆的距离。', '',
                '详见 [完整指标](metrics.json)、[轮廓叠加图](rim_overlay.png)、'
                '[关闭组原始报告](off_report.json)、[开启组原始报告](on_report.json)。', '']
    (output / 'RESULTS.md').write_text('\n'.join(summary))

    fig = plt.figure(figsize=(13.6, 6.3), facecolor='white')
    for col, name in enumerate(['input', 'off', 'on']):
        ax = fig.add_axes([.008+col/3, .15, .32, .73], projection='3d')
        if name == 'input':
            source_faces = [(tuple(map(int, f)), 2, 'triangle') for f in ref['sheet']]
            view(ax, ref['points'], source_faces, 'Input: three intersecting shells', source=True)
            caption = 'Three planar annuli / six free rims / shared intersections'
        else:
            view(ax, np.asarray(meshes[name]['V']), faces[name], f'preserve_open_boundary = {name == "on"}')
            caption = f'Max. rim drift: {errors[name].max():.5f} ({100*errors[name].max()/thickness:.1f}% of thickness)'
        fig.text(.17+col/3, .12, caption, ha='center', fontsize=9, color='#405f73')
    fig.text(.5, .963, 'Open boundary preservation on intersecting ring shells',
             ha='center', fontsize=18, weight='bold', color='#294454')
    fig.text(.5, .064, 'Blue: shell prisms   |   Peach: shell pyramids   |   Rose: shell tetrahedra   |   No solid input',
             ha='center', fontsize=10, color='#526c7b')
    fig.text(.5, .025, 'Same construction, thickness and smoothing. Construction-time boundary trimming is active in both cases. Actual coordinates.',
             ha='center', fontsize=9, color='#627986')
    fig.savefig(output / 'comparison.png', dpi=200)
    fig.savefig(output / 'comparison.svg')
    plt.close(fig)

    # One front skin per original ring, viewed in that ring's own plane.
    source = {tuple(sorted(map(int, f))): int(np.argmin(np.max(np.abs(ref['points'][f]), axis=0)))
              for f in ref['sheet']}
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.5), facecolor='white')
    for plane, ax in enumerate(axes):
        other = [d for d in range(3) if d != plane]
        for name in ['off', 'on']:
            mesh = meshes[name]
            p = np.asarray(mesh['V'])
            corr = scalar(mesh, 'corr_input_vid').astype(int)
            polygons = []
            for f, region, kind in faces[name]:
                if region != 2 or len(f) != 3 or p[list(f), plane].mean() < 0:
                    continue
                if source.get(tuple(sorted(corr[list(f)]))) == plane:
                    polygons.append(p[list(f)][:, other])
            color = '#d88935' if name == 'off' else '#3089a0'
            ax.add_collection(PolyCollection(polygons, facecolors='none', edgecolors=color,
                                              linewidths=.8, alpha=.7))
        rim = ref['points'][ref['rim']]
        rim = rim[np.all(np.abs(rim[:, :, plane]) < 1e-12, axis=1)]
        ax.add_collection(LineCollection(rim[:, :, other], colors='#263e50',
                                          linestyles='dashed', linewidths=1))
        ax.set(xlim=(-1.08, 1.08), ylim=(-1.08, 1.08), aspect='equal')
        ax.set_title(['YZ ring', 'XZ ring', 'XY ring'][plane], fontsize=13, color='#294454')
        ax.set_xlabel('xyz'[other[0]])
        ax.set_ylabel('xyz'[other[1]])
        ax.spines[['top', 'right']].set_visible(False)
        ax.tick_params(labelsize=8)
    fig.suptitle('Rim shape in each ring plane: orange OFF / teal ON / dashed input',
                 fontsize=14, color='#294454')
    fig.text(.5, .02, 'Only identifiable sheet-skin triangles are overlaid; intersection transition cells are omitted in this diagnostic view.',
             ha='center', fontsize=8.5, color='#627986')
    fig.tight_layout(rect=(0, .11, 1, .93))
    fig.savefig(output / 'rim_overlay.png', dpi=200)
    fig.savefig(output / 'rim_overlay.svg')
    plt.close(fig)
    print(json.dumps({name: metrics[name]['independent_rim_distance'] for name in ['off', 'on']}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    render(parser.parse_args().output.resolve())
