"""Render the ablation and audit both meshes against the same immutable rim."""

import argparse
from collections import Counter, defaultdict
import json
from fractions import Fraction
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection, LineCollection
from matplotlib.colors import to_rgb
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection
import numpy as np
import wildmeshing as wm


FACES = {
    'tetrahedron': [(0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3)],
    'prism': [(0, 2, 1), (3, 4, 5), (0, 1, 4, 3), (1, 2, 5, 4), (2, 0, 3, 5)],
    'pyramid': [(0, 3, 2, 1), (0, 1, 4), (1, 2, 4), (2, 3, 4), (3, 0, 4)]}


def scalar(mesh, name):
    return np.asarray(mesh['vertex_attributes'][name]['values']).ravel()


def signed_tet_determinants(v):
    values = np.einsum('ij,ij->i',v[:,1]-v[:,0],np.cross(v[:,2]-v[:,0],v[:,3]-v[:,0]))
    scale = np.max(np.linalg.norm(v[:,1:]-v[:,:1],axis=2),axis=1)
    # Exact binary-coordinate fallback for cancellation in nearly coplanar tets.
    for i in np.flatnonzero(np.abs(values) <= 1e-12*scale**3):
        q = [[Fraction(float(x)) for x in point] for point in v[i]]
        a,b,d = [[q[j][k]-q[0][k] for k in range(3)] for j in (1,2,3)]
        exact = a[0]*(b[1]*d[2]-b[2]*d[1])-a[1]*(b[0]*d[2]-b[2]*d[0])+a[2]*(b[0]*d[1]-b[1]*d[0])
        assert exact > 0
        values[i] = float(exact)
    return values


def physical_faces(mesh):
    faces = defaultdict(list)
    for kind, block in mesh['cells'].items():
        if kind not in FACES:
            continue
        region = np.asarray(block['attributes']['region']['values']).ravel()
        for t, r in zip(block['connectivity'], region):
            if r == 3:
                continue
            for f in FACES[kind]:
                v = tuple(int(t[i]) for i in f)
                faces[tuple(sorted(v))].append((v, int(r), kind))
    assert max(map(len, faces.values())) <= 2
    return [owners[0] for owners in faces.values() if len(owners) == 1]


def skin_faces(mesh, faces, reference):
    original = {tuple(sorted(map(int, f))) for f in reference['sheet']}
    corr = scalar(mesh, 'corr_input_vid').astype(int)
    selected = []
    for f, region, kind in faces:
        if region != 2 or len(f) != 3:
            continue
        parent = tuple(sorted(corr[list(f)]))
        if len(set(parent)) == 3 and parent in original:
            selected.append(f)
    return selected


def distances(points, segments):
    a, b = segments[:, 0], segments[:, 1]
    d = b - a
    t = np.clip(np.einsum('nsi,si->ns', points[:, None] - a, d) /
                np.einsum('si,si->s', d, d), 0, 1)
    foot = a[None] + t[:, :, None] * d[None]
    return np.linalg.norm(points[:, None] - foot, axis=2).min(axis=1)


def native_geometry(mesh, reference):
    """Check polynomial Jacobian minima, volume and whole oriented facets."""
    def determinant(a, b, c):
        return np.einsum('ij,ij->i', a, np.cross(b, c))
    def cycle(f):
        i = f.index(min(f))
        return f[i:] + f[:i]
    p = np.asarray(mesh['V'])
    minima, volumes, faces = {}, [], defaultdict(list)
    for kind, block in mesh['cells'].items():
        c = np.asarray(block['connectivity'])
        v = p[c]
        if kind == 'tetrahedron':
            values = signed_tet_determinants(v)
            volumes.extend(values / 6)
        elif kind == 'prism':
            values = []
            quadrature = []
            for corner in range(3):
                d = v[:, corner + 3] - v[:, corner]
                z = []
                for t in [0, .5, 1]:
                    a = (1-t)*(v[:, 1]-v[:, 0]) + t*(v[:, 4]-v[:, 3])
                    b = (1-t)*(v[:, 2]-v[:, 0]) + t*(v[:, 5]-v[:, 3])
                    z.append(determinant(a, b, d))
                a = 2 * (z[0] + z[2] - 2*z[1])
                b = z[2] - z[0] - a
                mask = (a > 0) & (-b > 0) & (-b < 2*a)
                minimum = np.minimum(z[0], z[2])
                minimum[mask] = np.minimum(minimum[mask], z[0][mask] - b[mask]**2 / (4*a[mask]))
                values.extend(minimum * 2 / np.sqrt(3))
                quadrature.append((z[0] + 4*z[1] + z[2]) / 36)
            volumes.extend(np.sum(quadrature, axis=0))
        elif kind == 'pyramid':
            p1, p2, p3 = (v[:, j]-v[:, 0] for j in (1, 2, 3))
            center = (p1+p2+p3)/4
            u, cross, w = (p1+p2-p3)/4, (-p1+p2-p3)/4, (-p1+p2+p3)/4
            values = [determinant(2*(u+s*cross), 2*(w+r*cross),
                                 np.sqrt(2)*(v[:, 4]-v[:, 0]-center+r*s*cross))
                      for r in [-1, 1] for s in [-1, 1]]
            volumes.extend(determinant(2*u, 2*w, v[:, 4]-v[:, 0]-center) / 3)
        else:
            raise ValueError(f'Unexpected output cell type: {kind}')
        minima[kind] = float(np.min(values))
        assert minima[kind] > 0
        for cell in c:
            for local in FACES[kind]:
                f = tuple(int(cell[i]) for i in local)
                faces[tuple(sorted(f))].append(f)
    ids = scalar(mesh, 'vid').astype(int)
    exterior = set()
    for owners in faces.values():
        assert len(owners) in (1, 2)
        if len(owners) == 2:
            assert cycle(owners[0]) == cycle(tuple(reversed(owners[1])))
        else:
            exterior.add(tuple(sorted(ids[list(owners[0])])))
            assert np.array_equal(p[list(owners[0])], reference['points'][ids[list(owners[0])]])
    assert exterior == {tuple(sorted(f)) for f in reference['exterior_faces']}
    volume = float(np.sum(np.asarray(volumes, dtype=np.longdouble)))
    assert np.isclose(volume, float(reference['domain_volume']), atol=1e-9)
    return {'minimum_native_Jacobian_by_cell_type': minima,
            'all_native_cells_positive': True, 'oriented_conforming_faces': True,
            'exterior_preserved_exactly': True, 'independent_domain_volume': volume}


def audit(mesh, faces, reference, thickness):
    p = np.asarray(mesh['V'])
    skin = skin_faces(mesh, faces, reference)
    corr = scalar(mesh, 'corr_input_vid').astype(int)
    ids = scalar(mesh, 'vid').astype(int)
    rim_ids = np.unique(reference['rim'])
    candidates = np.array(sorted({v for f in skin for v in f if corr[v] in rim_ids}))
    assert len(candidates)
    target = reference['points'][reference['rim']].copy()
    positive, negative = target.copy(), target.copy()
    positive[:, :, 1] += thickness
    negative[:, :, 1] -= thickness
    error = np.where(p[candidates, 1] >= 0, distances(p[candidates], positive),
                     distances(p[candidates], negative))
    # The field is zero when disabled; the independent distances above remain valid.
    cell_counts, maxima = {}, []
    solid_cells = []
    for kind, block in mesh['cells'].items():
        attr = block['attributes']
        region = np.asarray(attr['region']['values']).ravel().astype(int)
        amips = np.asarray(attr['AMIPS_native']['values']).ravel()
        assert np.isfinite(amips).all() and np.all(amips >= 3 - 1e-8)
        maxima.append(float(amips.max()))
        cell_counts[kind] = {str(r): int(np.sum(region == r)) for r in (1, 2, 3)}
        if kind == 'tetrahedron':
            solid_cells.extend(tuple(sorted(ids[t])) for t in block['connectivity'][region == 1])
    expected_solid = Counter(tuple(sorted(map(int, t))) for t in reference['solid'])
    assert Counter(solid_cells) == expected_solid
    by_id = {v: i for i, v in enumerate(ids)}
    solid_rows = [by_id[int(v)] for v in reference['solid_vertices']]
    # Bulk input vertices may slide within the exact retained solid patches.
    source_points = reference['points'][reference['solid_vertices']]
    solid_motion = np.linalg.norm(p[solid_rows] - source_points, axis=1)
    boundary_motion = []
    for source, row in zip(source_points, solid_rows):
        for axis, bounds in enumerate([(-.5, .5), (-.5, .5), (-.75, 0)]):
            for bound in bounds:
                if source[axis] == bound:
                    boundary_motion.append(abs(p[row, axis] - bound))
    assert max(boundary_motion) < 1e-10
    side = scalar(mesh, 'open_boundary_side')
    result = {
        'rim_skin_vertices': len(candidates),
        'rim_vertex_ids': ids[candidates].tolist(),
        'independent_rim_curve_distance': {
            'maximum': float(error.max()), 'mean': float(error.mean()),
            'p95': float(np.quantile(error, .95)),
            'maximum_relative_to_thickness': float(error.max() / thickness)},
        'cell_counts_by_region': cell_counts, 'maximum_native_AMIPS': max(maxima),
        'all_exported_native_AMIPS_finite': True,
        'solid_tet_connectivity_preserved': True,
        'maximum_solid_vertex_motion': float(solid_motion.max()),
        'maximum_solid_patch_plane_error': float(max(boundary_motion)),
        'vertices_with_active_boundary_constraint': int(np.sum(side > 0)),
        **native_geometry(mesh, reference)}
    return result, skin, candidates, error


def draw_3d(ax, points, faces, title, curves=None, source=False):
    colors = []
    polygons = []
    light = np.array([-.4, -.8, .8])
    light /= np.linalg.norm(light)
    for f, region, kind in faces:
        xyz = points[list(f)]
        normal = np.cross(xyz[1] - xyz[0], xyz[2] - xyz[0])
        normal /= np.linalg.norm(normal)
        shade = .73 + .27 * abs(normal @ light)
        color = '#a8b6cb' if source else '#92b0d8'
        if not source and region == 2 and kind != 'prism':
            color = '#dfb7a4' if kind == 'pyramid' else '#c98ea2'
        colors.append(shade * np.asarray(to_rgb(color)))
        polygons.append(xyz)
    ax.add_collection3d(Poly3DCollection(polygons, facecolors=colors,
                        edgecolors='#657a97', linewidths=.26))
    if curves is not None:
        ax.add_collection3d(Line3DCollection(curves, colors='#253b4b',
                            linewidths=.85, linestyles='dashed'))
    ax.set(xlim=(-.65, .65), ylim=(-.65, .65), zlim=(-.82, .84))
    ax.set_box_aspect((1.3, 1.3, 1.66), zoom=1.12)
    ax.view_init(elev=15, azim=-72)
    ax.set_proj_type('ortho')
    ax.set_axis_off()
    ax.set_title(title, fontsize=15, pad=12, color='#263b4b')


def render(output):
    reference = np.load(output / 'reference.npz')
    provenance = json.loads((output / 'provenance.json').read_text())
    thickness = provenance['single_side_thickness']
    metrics, meshes, skins = {}, {}, {}
    for name in ['off', 'on']:
        mesh = wm.read_mesh(str(output / f'{name}.msh'))
        faces = physical_faces(mesh)
        metrics[name], skin, candidates, error = audit(mesh, faces, reference, thickness)
        meshes[name] = (mesh, faces)
        skins[name] = skin
        quality = json.loads((output / f'{name}_report.json').read_text())['hybrid']['quality_improvement']
        metrics[name]['native_report_boundary'] = quality['final_open_boundary_features']
        metrics[name]['final_thickness'] = quality['final_thickness']
        metrics[name]['selected_checkpoint'] = quality['selected_checkpoint']
        metrics[name]['quality_target_met'] = quality['quality_target_met']
        metrics[name]['rolled_back_stages'] = [s['rolled_back'] for s in quality['stages'] if 'rolled_back' in s]
        metrics[name]['final_validation'] = quality['final_validation']
        metrics[name]['final_material_topology'] = quality['final_material_topology']
        metrics[name]['final_domain_volume'] = quality['final_domain_volume']
        assert np.isclose(quality['final_domain_volume'], provenance['domain_volume'], atol=1e-9)
        assert quality['final_validation']['maximum_plane_error'] < 1e-10
        assert quality['final_validation']['maximum_relative_patch_area_error'] < 1e-8
    assert metrics['off']['rim_vertex_ids'] == metrics['on']['rim_vertex_ids']
    off_options = json.loads((output / 'off.json').read_text())
    on_options = json.loads((output / 'on.json').read_text())
    assert off_options['quality_improvement_options'].pop('preserve_open_boundary') is False
    assert on_options['quality_improvement_options'].pop('preserve_open_boundary') is True
    assert off_options == on_options
    metrics['comparison'] = {
        'only_changed_option': 'quality_improvement_options.preserve_open_boundary',
        'same_rim_vertex_ids': True,
        'distance_definition': 'nearest immutable input free-rim segment translated by +/- target thickness in y',
        'scope': provenance['scope'],
        'maximum_distance_reduction_percent': 100 * (1 -
            metrics['on']['independent_rim_curve_distance']['maximum'] /
            metrics['off']['independent_rim_curve_distance']['maximum'])}
    (output / 'metrics.json').write_text(json.dumps(metrics, indent=2, allow_nan=False) + '\n')

    solid_faces = defaultdict(list)
    for t in reference['solid']:
        for local in FACES['tetrahedron']:
            f = tuple(int(t[i]) for i in local)
            solid_faces[tuple(sorted(f))].append(f)
    source_faces = [(v[0], 1, 'tetrahedron') for v in solid_faces.values() if len(v) == 1]
    source_faces += [(tuple(map(int, f)), 2, 'triangle') for f in reference['sheet']]
    target = reference['points'][reference['rim']].copy()
    curves = []
    for sign in [-1, 1]:
        c = target.copy()
        c[:, :, 1] += sign * thickness
        curves.extend(c)
    fig = plt.figure(figsize=(12.8, 6.6), facecolor='white')
    for col, name in enumerate(['input', 'off', 'on']):
        ax = fig.add_axes([.015 + col / 3, .14, .31, .77], projection='3d')
        if name == 'input':
            draw_3d(ax, reference['points'], source_faces, 'Input: solid + open sheet', source=True)
            footer = 'One connected solid / sheet complex'
        else:
            mesh, faces = meshes[name]
            draw_3d(ax, np.asarray(mesh['V']), faces, f'preserve_open_boundary = {name == "on"}',
                    np.asarray(curves))
            d = metrics[name]['independent_rim_curve_distance']['maximum']
            footer = f'Max. free-rim drift: {d:.5f} ({100*d/thickness:.1f}% of thickness)'
        fig.text(.18 + col / 3, .115, footer, ha='center', fontsize=10, color='#354f63')
    fig.text(.5, .965, 'Open boundary preservation: one input, one changed option',
             ha='center', fontsize=17, weight='bold', color='#243b4b')
    fig.text(.5, .055, 'Blue: prisms / solid   |   Peach: shell pyramids   |   Rose: shell tetrahedra   |   Dashed: target rim',
             ha='center', fontsize=10, color='#526c7b')
    fig.text(.5, .022, 'Construction-time boundary trimming is enabled in both runs. All positions are shown at their actual scale.',
             ha='center', fontsize=9, color='#627986')
    fig.savefig(output / 'comparison.png', dpi=200)
    fig.savefig(output / 'comparison.svg')
    plt.close(fig)

    fig, axes = plt.subplots(2, 3, figsize=(12.6, 8.4), facecolor='white',
                             gridspec_kw={'height_ratios': [1.5, 1.]})
    lines = target[:, :, [0, 2]]
    for col, name in enumerate(['off', 'on', 'overlay']):
        for row in range(2):
            ax = axes[row, col]
            cases = ['off', 'on'] if name == 'overlay' else [name]
            for case in cases:
                mesh, _ = meshes[case]
                p = np.asarray(mesh['V'])
                front = [f for f, region, kind in meshes[case][1]
                         if region == 2 and p[list(f), 1].mean() < 0
                         and p[list(f), 2].mean() > 0]
                color = '#d58c43' if case == 'off' else '#39829f'
                polygons = [p[list(f)][:, [0, 2]] for f in front]
                ax.add_collection(PolyCollection(polygons, facecolors='none' if name == 'overlay' else '#e0eaf3',
                                                  edgecolors=color, linewidths=.75, alpha=.85))
            ax.add_collection(LineCollection(lines, colors='#283d4c', linestyles='dashed', linewidths=1.1))
            if row == 0:
                ax.set(xlim=(-.32, .32), ylim=(-.02, .81))
                ax.set_title({'off': 'Constraint OFF', 'on': 'Constraint ON', 'overlay': 'Overlay: orange OFF / teal ON'}[name],
                             fontsize=12, color='#263b4b')
            else:
                ax.set(xlim=(.18, .28), ylim=(.67, .78))
            ax.set_aspect('equal')
            ax.spines[['top', 'right']].set_visible(False)
            ax.tick_params(labelsize=8, colors='#657986')
            ax.set_xlabel('x', fontsize=9)
            if col == 0:
                ax.set_ylabel('z' if row == 0 else 'z (upper-right corner)', fontsize=9)
    fig.suptitle('Free-rim detail on the front skin (actual coordinates)', fontsize=16, color='#263b4b')
    fig.text(.5, .015, 'Dashed: exact input rim translated by the single-side thickness. Insets zoom the same corner without magnifying displacement.',
             ha='center', fontsize=9, color='#526c7b')
    fig.tight_layout(rect=(0, .04, 1, .95))
    fig.savefig(output / 'rim_zoom.png', dpi=200)
    fig.savefig(output / 'rim_zoom.svg')
    plt.close(fig)
    print(json.dumps({k: metrics[k]['independent_rim_curve_distance'] for k in ['off', 'on']}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    render(parser.parse_args().output.resolve())
