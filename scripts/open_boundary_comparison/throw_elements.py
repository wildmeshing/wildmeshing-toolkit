"""Dense isotropically remeshed rings; ablate construction-time rim element removal."""

import argparse
from collections import Counter
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import wildmeshing as wm
from wildmeshing.pipeline import Pipeline
from wildmeshing.pipeline import _prismatic_input

from run import ROOT, save_json


def statistics(mesh):
    p = np.asarray(mesh['V'])
    f = np.asarray(mesh['cells']['triangle']['connectivity'])
    edges, counts = np.unique(np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1),
                              axis=0, return_counts=True)
    length = np.linalg.norm(p[edges[:, 1]]-p[edges[:, 0]], axis=1)
    angles = []
    for j in range(3):
        a, b = p[f[:, (j+1) % 3]]-p[f[:, j]], p[f[:, (j+2) % 3]]-p[f[:, j]]
        angles.append(np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b), axis=1), (a*b).sum(1))))
    return {'vertices': len(p), 'triangles': len(f), 'boundary_edges': int(np.sum(counts == 1)),
            'intersection_edges': int(np.sum(counts > 2)),
            'mean_edge_length': float(length.mean()), 'edge_length_cv': float(length.std()/length.mean()),
            'minimum_angle_degrees': float(np.min(angles)),
            'triangles_with_minimum_angle_below_30_degrees': int(np.sum(np.min(angles, 0) < 30))}


def merge(patches):
    points, faces, index = [], [], {}
    for mesh in patches:
        ids = []
        for p in mesh['V']:
            key = tuple(np.round(p, 12))
            if key not in index:
                index[key] = len(points)
                points.append(key)
            ids.append(index[key])
        faces.extend(np.asarray(ids)[mesh['cells']['triangle']['connectivity']])
    f = np.asarray(faces, dtype=np.int64)
    assert len(np.unique(np.sort(f, 1), axis=0)) == len(f)
    return {'V': np.asarray(points), 'cells': {'triangle': {'connectivity': f}}}


def synchronize_seams(patches):
    # Frozen original boundary points do not prevent independently remeshed
    # patches from splitting a seam differently. Split to their common union.
    axis_points = [set() for _ in range(3)]
    for mesh in patches:
        for p in np.round(mesh['V'], 12):
            for d in range(3):
                if all(p[k] == 0 for k in range(3) if k != d):
                    axis_points[d].add(float(p[d]))
    result, splits = [], 0
    for mesh in patches:
        points = list(np.round(mesh['V'], 12))
        index = {tuple(p): i for i, p in enumerate(points)}
        faces = []
        todo = list(map(tuple, mesh['cells']['triangle']['connectivity']))
        while todo:
            f = todo.pop()
            divided = False
            for j in range(3):
                a, b, c = f[j], f[(j+1) % 3], f[(j+2) % 3]
                for d in range(3):
                    if not all(points[v][k] == 0 for v in [a, b] for k in range(3) if k != d):
                        continue
                    lo, hi = sorted([points[a][d], points[b][d]])
                    cuts = sorted(x for x in axis_points[d] if lo < x < hi)
                    if not cuts:
                        continue
                    if points[a][d] > points[b][d]:
                        cuts.reverse()
                    chain = [a]
                    for x in cuts:
                        p = np.zeros(3)
                        p[d] = x
                        key = tuple(p)
                        if key not in index:
                            index[key] = len(points)
                            points.append(p)
                        chain.append(index[key])
                    chain.append(b)
                    todo.extend((u, v, c) for u, v in zip(chain[:-1], chain[1:]))
                    splits += len(cuts)
                    divided = True
                    break
                if divided:
                    break
            if not divided:
                faces.append(f)
        result.append({'V': np.asarray(points), 'cells': {'triangle': {'connectivity': np.asarray(faces)}}})
    return result, splits


def prepare(output, length, iterations):
    seeds, remeshed, reports = [], [], []
    for plane in range(3):
        for quadrant in range(4):
            nr, nt = 4, 24
            rng = np.random.default_rng(20261216 + 10*plane + quadrant)
            points = []
            for i in range(nr+1):
                r = .75+.25*i/nr
                for j in range(nt+1):
                    a = (quadrant+j/nt)*np.pi/2
                    xy = r*np.array([np.cos(a), np.sin(a)])
                    if 0 < i < nr and 0 < j < nt:
                        xy += rng.uniform(-.006, .006, 2)
                    p = np.insert(xy, plane, 0.)
                    p[np.abs(p) < 1e-12] = 0
                    points.append(p)
            faces = []
            for i in range(nr):
                for j in range(nt):
                    a = i*(nt+1)+j
                    b, c, d = a+1, a+nt+1, a+nt+2
                    faces.extend([(a, b, d), (a, d, c)] if (i+j) % 2 else [(a, b, c), (b, d, c)])
            seed = {'V': np.asarray(points), 'cells': {'triangle': {'connectivity': np.asarray(faces)}}}
            seeds.append(seed)
            edge_count = Counter(tuple(sorted(e)) for t in faces
                                 for e in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])])
            boundary = np.array([e for e, n in edge_count.items() if n == 1])
            corners = np.unique(boundary)
            features = {'V':seed['V'], 'cells':{
                'edge':{'connectivity':boundary, 'attributes':{
                    'edge_id':{'values':np.arange(len(boundary), dtype=np.int64)}}},
                'point':{'connectivity':corners.reshape(-1,1), 'attributes':{
                    'vertex_id':{'values':corners.astype(np.int64)}}}}}
            options = {'input': 'patch', 'length': length, 'max_iterations': iterations,
                       'freeze_boundary': True, 'swap_quality': True, 'num_threads': 0,
                       'check_inversions': True, 'features':'boundary'}
            outputs, report = wm.isotropic_remeshing(options, {'patch': seed, 'boundary':features})
            result = outputs['mesh']
            assert np.max(np.abs(result['V'][:, plane])) < 1e-12
            result['V'][:, plane] = 0
            remeshed.append(result)
            reports.append({'plane': plane, 'quadrant': quadrant, 'options': options, 'report': report})
    remeshed, seam_splits = synchronize_seams(remeshed)
    before, after = merge(seeds), merge(remeshed)
    before_stats, after_stats = statistics(before), statistics(after)
    assert after_stats['intersection_edges'] > 0
    # Check that every original shared radial seam remains shared, without cracks.
    f = after['cells']['triangle']['connectivity']
    edge_counts = Counter(tuple(sorted(e)) for t in f for e in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])])
    for (a, b), n in edge_counts.items():
        p = after['V'][[a, b]]
        if np.sum(np.all(p == 0, axis=0)) == 2:
            assert n == 4, (p, n)
    wm.write_mesh(str(output/'input_before.vtu'), before)
    wm.write_mesh(str(output/'input.vtu'), after)
    wm.write_mesh(str(output/'input.msh'), after)
    save_json(output/'remeshing.json', {'before': before_stats, 'after': after_stats, 'patches': reports,
        'method': 'native isotropic_remeshing on 12 manifold quarter-annuli; frozen rims and shared radial seams; deterministic small interior seed perturbation',
        'target_length': length, 'iterations': iterations,
        'conforming_seam_splits': seam_splits,
        'previous_example_triangles': 672})
    box = {'V': np.array([[-1.5,-1.5,-1.5],[1.5,-1.5,-1.5],[1.5,1.5,-1.5],[-1.5,1.5,-1.5],
                          [-1.5,-1.5,1.5],[1.5,-1.5,1.5],[1.5,1.5,1.5],[-1.5,1.5,1.5]]),
           'cells': {'triangle': {'connectivity': np.array([
               [0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
               [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]])}}}
    wm.write_mesh(str(output/'box.vtu'), box)
    wm.write_mesh(str(output/'box.msh'), box)
    return after


def pipeline_spec(output, thickness, embedding_length_rel=.01, thickness_ratio=None):
    embedding = {'input': [{'from':'box','output':'mesh'}, {'from':'rings','output':'mesh'}],
                 'input_names': ['box', 'rings'], 'input_type': ['volume', 'surface'],
                 'simplify': False, 'split_connected_components': False,
                 'length_rel': embedding_length_rel, 'eps_rel': .0001, 'max_iterations': 8,
                 'stop_energy': 15, 'coarsen_pass': False, 'num_threads': 4, 'preserve_topology': True}
    if (output/'surface_sizing.msh').exists():
        embedding['sizing_mesh'] = {'from':'surface_sizing','output':'mesh'}
        embedding['limit_collapse_length'] = True
    offset = {'input': {'from':'embedding','output':'mesh'},
              'envelope': {'from':'embedding','output':'envelope'},
              'envelope_size': {'from':'embedding','report':'eps'},
              'offsets': [{'selection':'rings','output_tags':['shell_band'], 'target_distance': thickness}],
              'construction_mode': 'per_edge_target',
              'label_growth': False,
              'optimize_offset': False, 'save_offset_correspondence': True,
              'EXPERIMENTAL_repulsion_rounds': 0,
              'EXPERIMENTAL_repulsion_smoothing_passes': 0, 'num_threads': 0}
    common = {'input': {'from':'offset','output':'mesh'}, 'input_tags':'box & !box',
              'offset_tags':'shell_band', 'iterations': 5, 'prism_dominant': True,
              'keep_background_mesh': True, 'export_input_and_shell': True,
              'shell_target_thickness': thickness, 'quality_improvement': False,
              'quality_improvement_options': {'preserve_open_boundary': False},
              'jacobian_smoothing_iterations': 0, 'transition_smoothing_iterations': 0,
              'thickness_smoothing_iterations': 0, 'background_remeshing': False}
    if thickness_ratio is not None:
        common.pop('shell_target_thickness')
        common['thicknessratio'] = thickness_ratio
        # This ablation uses the already embedded input as its immutable geometry.
        # Its inherited embedding envelope is too wide for this thinner offset.
        offset.pop('envelope')
        offset['envelope_size'] = min(1e-7,thickness*.001)
        offset['sphere_trace_target_rel_tol'] = .001
    stages = [{'name':'embedding','component':'simwild','save':'embedding/checkpoint','options':embedding},
              {'name':'offset','component':'topological_offset','save':'offset/checkpoint','options':offset}]
    for name, throw in [('keep', False), ('throw', True)]:
        options = copy.deepcopy(common)
        options['throw_open_boundary_elements'] = throw
        stages.append({'name':name, 'component':'prismatic_mesh','save':f'{name}/checkpoint','options':options})
    inputs = {'box':'box.msh','rings':'input.msh'}
    if (output/'surface_sizing.msh').exists():
        inputs['surface_sizing'] = 'surface_sizing.msh'
    return {'inputs': inputs, 'cache':'cache', 'stages':stages}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'mydata/open_boundary_throw/20261216_dense_surface')
    parser.add_argument('--length', type=float, default=.045)
    parser.add_argument('--remesh-iterations', type=int, default=5)
    parser.add_argument('--thickness', type=float, default=.025)
    parser.add_argument('--thickness-ratio', type=float,
                        help='Use thicknessratio with no absolute shell thickness override')
    parser.add_argument('--embedding-reference', type=Path,
                        help='Embedding used to derive the upstream offset distance from thickness-ratio')
    parser.add_argument('--embedding-length-rel', type=float, default=.01)
    parser.add_argument('--sizing-reference', type=Path,
                        help='Existing coarse embedding to prescribe fine shell sizing with unchanged far-background sizing')
    parser.add_argument('--surface-length', type=float, default=.035)
    parser.add_argument('--minimum-surface-triangles', type=int, default=3000)
    parser.add_argument('--until', choices=['embedding','offset'])
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--construction-only', action='store_true',
                        help='Reuse the saved construction.msh and rerun only the two prism branches')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if not args.resume and not args.construction_only:
        prepare(output, args.length, args.remesh_iterations)
    if args.thickness_ratio is not None:
        if not np.isfinite(args.thickness_ratio) or args.thickness_ratio <= 0:
            parser.error('thickness-ratio must be positive and finite')
        path = (args.embedding_reference or output/'embedding.msh').resolve()
        if not path.exists():
            parser.error('Run --until embedding first, or supply --embedding-reference, to derive the offset distance')
        reference = wm.read_mesh(str(path))
        block = reference['cells']['triangle']
        tags = block['attributes']['tags']
        selected = np.asarray(tags['values'])[:,list(tags['labels']).index('rings')] == 1
        f = np.asarray(block['connectivity'])[selected]
        e = np.unique(np.sort(np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]),axis=1),axis=0)
        mean = float(np.linalg.norm(reference['V'][e[:,1]]-reference['V'][e[:,0]],axis=1).mean())
        args.thickness = args.thickness_ratio*mean
        save_json(output/'thickness_settings.json', {
            'thicknessratio':args.thickness_ratio,'absolute_override_enabled':False,
            'input_mean_edge_length':mean,'upstream_offset_target_distance':args.thickness,
            'embedding_reference':str(path)})
    if args.sizing_reference:
        reference = wm.read_mesh(str(args.sizing_reference.resolve()))
        p = np.asarray(reference['V'])
        d = []
        for axis in range(3):
            radial = np.linalg.norm(np.delete(p,axis,axis=1),axis=1)
            outside = np.maximum(np.maximum(.75-radial,radial-1.),0)
            d.append(np.hypot(p[:,axis],outside))
        distance = np.min(d,axis=0)
        # Keep the previous far-background target, refining only the shell and
        # its conforming adjacent stars. The global fallback is finer as well.
        background_length = .025*np.linalg.norm([3.,3.,3.])
        lengths = args.surface_length + np.clip(distance/.12,0,1)*(background_length-args.surface_length)
        sizing = {'V':p, 'vertex_attributes':{'target_length':{'values':lengths.reshape(-1,1)}},
                  'cells':{'tetrahedron':{'connectivity':reference['cells']['tetrahedron']['connectivity']}}}
        wm.write_mesh(str(output/'surface_sizing.msh'),sizing)
        save_json(output/'surface_sizing.json', {'reference':str(args.sizing_reference.resolve()),
            'shell_target_length':args.surface_length,'far_background_target_length':float(background_length),
            'grading_distance':.12,'global_length_rel':args.embedding_length_rel})
    save_json(output/'pipeline.json', pipeline_spec(output, args.thickness, args.embedding_length_rel, args.thickness_ratio))
    if args.prepare_only:
        print(output, flush=True)
        return
    pipeline = Pipeline.load(str(output/'pipeline.json'))
    pipeline.process = True
    def complete(name, result):
        if name in pipeline.inputs:
            return
        save_json(output/f'{name}_report.json', result['report'])
        wm.write_mesh(str(output/f'{name}.msh'), result['outputs']['mesh'])
        if name == 'embedding':
            mesh = result['outputs']['mesh']
            block = mesh['cells']['triangle']
            tag = block['attributes']['tags']
            selected = np.asarray(tag['values'])[:, list(tag['labels']).index('rings')] == 1
            f = np.asarray(block['connectivity'])[selected]
            save_json(output/'embedded_surface_density.json', {
                'embedding_length_rel':args.embedding_length_rel,
                'triangles':len(f), 'vertices':len(np.unique(f))})
            if len(f) < args.minimum_surface_triangles:
                raise RuntimeError(f'Actual embedded shell has only {len(f)} triangles; '
                                   f'require at least {args.minimum_surface_triangles}. Reduce embedding-length-rel.')
        if name == 'offset':
            construction = _prismatic_input(result['outputs']['mesh'], 'box & !box', 'shell_band')
            wm.write_mesh(str(output/'construction.msh'), construction)
            t = construction['cells']['tetrahedron']['connectivity']
            attr = construction['cells']['tetrahedron']['attributes']['tags']
            band = np.asarray(attr['values'])[:, list(attr['labels']).index('offset')] == 1
            labels = np.asarray(construction['vertex_attributes']['labels']['values']).ravel()
            t = t[band]
            mask = labels[t] == 1
            t, mask = t[np.sum(mask,axis=1) == 3], mask[np.sum(mask,axis=1) == 3]
            f = np.unique(np.sort(t[mask].reshape(-1,3),axis=1),axis=0)
            save_json(output/'construction_surface_density.json', {'triangles':len(f),
                      'vertices':len(np.unique(f)), 'minimum_required':args.minimum_surface_triangles})
            if len(f) < args.minimum_surface_triangles:
                raise RuntimeError(f'Prism construction shell has only {len(f)} triangles; '
                                   f'require at least {args.minimum_surface_triangles}.')
        if name in ['keep', 'throw']:
            for key, stem in [('mesh', name), ('input_and_shell', f'{name}_shell')]:
                viewing = copy.deepcopy(result['outputs'][key])
                wm.write_mesh(str(output/f'{stem}.vtu'), viewing)
        print(name, result['source'], result.get('log'), flush=True)
    if args.construction_only:
        construction = wm.read_mesh(str(output/'construction.msh'))
        spec = pipeline_spec(output, args.thickness, args.embedding_length_rel, args.thickness_ratio)
        for stage in spec['stages'][-2:]:
            options = copy.deepcopy(stage['options'])
            options.pop('input_tags')
            options.pop('offset_tags')
            options['input'] = 'construction'
            name = stage['name']
            save_json(output/f'{name}_options.json', options)
            outputs, report = wm.prismatic_mesh(options, {'construction': construction})
            complete(name, {'outputs':outputs,'report':report,'source':'saved construction','log':None})
    else:
        pipeline.run(until=args.until, on_stage=complete)
        if args.until:
            return
    save_json(output/'provenance.json', {'single_side_thickness':args.thickness,
        'thicknessratio':args.thickness_ratio,
        'absolute_thickness_override_enabled':args.thickness_ratio is None,
        'embedding_length_rel':args.embedding_length_rel,
        'only_changed_prism_option':'throw_open_boundary_elements',
        'core_sha256':hashlib.sha256(Path(wm._core.__file__).read_bytes()).hexdigest(),
        'construction_sha256':hashlib.sha256((output/'construction.msh').read_bytes()).hexdigest(),
        'input_sha256':hashlib.sha256((output/'input.vtu').read_bytes()).hexdigest()})
    from render_throw import render
    render(output)


if __name__ == '__main__':
    main()
