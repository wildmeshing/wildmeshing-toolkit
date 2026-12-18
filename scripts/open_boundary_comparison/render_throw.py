"""Render and independently check the construction-time element-removal ablation."""

import argparse
from collections import Counter
import copy
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import wildmeshing as wm

from render import native_geometry, physical_faces, scalar, signed_tet_determinants
from render_rings import view
from run import field, save_json


def region_mesh(mesh):
    mesh = copy.deepcopy(mesh)
    for block in mesh['cells'].values():
        a = block['attributes']
        volume = np.asarray(a['tag_0']['values']).ravel() == 1
        shell = np.asarray(a['offset_tag']['values']).ravel() == 1
        a['region'] = field(np.where(volume, 1, np.where(shell, 2, 3)))
    return mesh


def alignment_statistics(mesh, thickness):
    p = np.asarray(mesh['V'])
    labels = scalar(mesh,'labels').astype(int)
    ids = scalar(mesh,'vid').astype(int)
    corr = scalar(mesh,'corr_input_vid').astype(int)
    singular = scalar(mesh,'singular_component').astype(int)
    component = scalar(mesh,'component_id').astype(int)
    target = np.asarray(mesh['vertex_attributes']['target_position']['values'])
    normal = np.asarray(mesh['vertex_attributes']['optimal_normal']['values'])
    rows = np.flatnonzero((labels==2)&(singular==0)&(component>=0))
    lookup = {int(i):v for v,i in enumerate(ids)}
    parents = np.array([lookup[int(corr[v])] for v in rows])
    base = p[parents]
    delta = p[rows]-base
    height = np.einsum('ij,ij->i',delta,normal[rows])
    tangent = np.linalg.norm(delta-height[:,None]*normal[rows],axis=1)
    error = np.linalg.norm(p[rows]-target[rows],axis=1)
    radius = np.linalg.norm(base,axis=1)
    interior = (radius>.82)&(radius<.93)&(np.sort(abs(base),axis=1)[:,1]>.1)
    ordinary_rim = ((radius<.78)|(radius>.97))&(np.sort(abs(base),axis=1)[:,1]>.1)
    _,sizes = np.unique(component[(labels==2)&(component>=0)],return_counts=True)
    quantiles = lambda x:dict(zip(['median','p90','p99','maximum'],map(float,np.quantile(x,[.5,.9,.99,1]))))
    return {
        'valid_offset_vertices':len(rows),
        'target_position_distance':quantiles(error),
        'relative_height_error':quantiles(abs(height/thickness-1)),
        'tangential_distance_from_parent_normal':quantiles(tangent),
        'vertices_with_target_error_over_5_percent_thickness':int(np.sum(error>.05*thickness)),
        'single_vertex_component_fraction':float(np.mean(sizes==1)),
        'input_plane_error_maximum':float(np.min(abs(p[labels==1]),axis=1).max()),
        'ordinary_interior':{
            'vertices':int(np.sum(interior)),
            'relative_height_error':quantiles(abs(height[interior]/thickness-1)),
            'relative_target_position_error':quantiles(error[interior]/thickness)},
        'ordinary_rim':{
            'vertices':int(np.sum(ordinary_rim)),
            'relative_height_error':quantiles(abs(height[ordinary_rim]/thickness-1)),
            'relative_target_position_error':quantiles(error[ordinary_rim]/thickness)},
        'measured_target_distance':quantiles(np.linalg.norm(target[rows]-base,axis=1))}


def shell_volumes(mesh):
    p = np.asarray(mesh['V'])
    det = lambda a,b,c:np.einsum('ij,ij->i',a,np.cross(b,c))
    result = {}
    for kind,block in mesh['cells'].items():
        r = np.asarray(block['attributes']['region']['values']).ravel()
        q = p[np.asarray(block['connectivity'])[r==2]]
        if kind=='tetrahedron':
            v = signed_tet_determinants(q)/6
        elif kind=='prism':
            values = []
            for corner in range(3):
                samples = [det((1-t)*(q[:,1]-q[:,0])+t*(q[:,4]-q[:,3]),
                               (1-t)*(q[:,2]-q[:,0])+t*(q[:,5]-q[:,3]),
                               q[:,corner+3]-q[:,corner]) for t in [0,.5,1]]
                values.append((samples[0]+4*samples[1]+samples[2])/36)
            v = np.sum(values,axis=0)
        else:
            a,b,c = [q[:,j]-q[:,0] for j in [1,2,3]]
            v = det((a+b-c)/2,(-a+b+c)/2,q[:,4]-q[:,0]-(a+b+c)/4)/3
        result[kind] = float(np.sum(v,dtype=np.longdouble))
    return result


def construction_reference(mesh):
    p = np.asarray(mesh['V'])
    t = np.asarray(mesh['cells']['tetrahedron']['connectivity'])
    ids = scalar(mesh, 'vid').astype(int)
    labels = scalar(mesh, 'labels').astype(int)
    a = mesh['cells']['tetrahedron']['attributes']['tags']
    band = np.asarray(a['values'])[:, list(a['labels']).index('offset')] == 1
    source_faces = set()
    for cell in t[band]:
        v = cell[labels[cell] == 1]
        if len(v) == 3:
            source_faces.add(tuple(sorted(map(int, v))))
    f = np.asarray(sorted(source_faces))
    owners = Counter(tuple(sorted(face)) for cell in t for face in [
        (cell[1],cell[2],cell[3]),(cell[0],cell[3],cell[2]),
        (cell[0],cell[1],cell[3]),(cell[0],cell[2],cell[1])])
    exterior = np.array([tuple(ids[list(f)]) for f,n in owners.items() if n == 1])
    by_id = np.zeros((int(ids.max())+1, 3))
    by_id[ids] = p
    det = signed_tet_determinants(p[t])
    assert np.all(det > 0)
    return {'points':by_id, 'exterior_faces':exterior, 'domain_volume':det.sum()/6}, f, band


def render(output):
    construction = wm.read_mesh(str(output/'construction.msh'))
    ref, source_faces, band = construction_reference(construction)
    input_points = np.asarray(construction['V'])
    input_edges = np.unique(np.sort(np.concatenate([source_faces[:,[0,1]],source_faces[:,[1,2]],
                                                    source_faces[:,[2,0]]]),axis=1),axis=0)
    input_mean_edge = float(np.linalg.norm(input_points[input_edges[:,1]]-input_points[input_edges[:,0]],axis=1).mean())
    meshes = {n:region_mesh(wm.read_mesh(str(output/f'{n}.msh'))) for n in ['keep','throw']}
    reports = {n:json.loads((output/f'{n}_report.json').read_text()) for n in meshes}
    provenance = json.loads((output/'provenance.json').read_text())
    thickness = provenance['single_side_thickness']
    removal = reports['throw']['open_boundary']
    assert removal and removal['throw_open_boundary_elements']
    assert reports['keep']['open_boundary']['throw_open_boundary_elements'] is False
    removed = np.array(removal['unmarked_construction_tet_ids'], dtype=int)
    assert len(removed) == removal['unmarked_tets'] > 0
    assert np.all(band[removed])
    c = construction['cells']['tetrahedron']['connectivity']
    labels = scalar(construction,'labels').astype(int)
    corr = scalar(construction,'corr_input_vid').astype(int)
    types = Counter()
    for t in c[removed]:
        offset = t[labels[t] == 2]
        types[f'tau{len(offset)}_{len(set(corr[offset]))}'] += 1
    wm.write_mesh(str(output/'removed_boundary_elements.vtu'), {
        'V':construction['V'], 'cells':{'tetrahedron':{'connectivity':c[removed],
            'attributes':{'construction_tet_id':field(removed)}}}})
    physical = {n:physical_faces(mesh) for n,mesh in meshes.items()}
    metrics = {}
    for name,mesh in meshes.items():
        counts = {}
        for kind,block in mesh['cells'].items():
            region = np.asarray(block['attributes']['region']['values']).ravel()
            counts[kind] = {'shell':int(np.sum(region == 2)), 'background':int(np.sum(region == 3))}
            assert not np.any(region == 1)
        checks = reports[name]['hybrid']['checks']
        assert all(checks.values())
        volumes = shell_volumes(mesh)
        metrics[name] = {**native_geometry(mesh,ref), 'cells':counts,
            'shell_prism_cell_fraction':counts.get('prism',{}).get('shell',0)/sum(b['shell'] for b in counts.values()),
            'shell_volumes':volumes,
            'shell_prism_volume_fraction':volumes['prism']/sum(volumes.values()),
            'input_face_side_prism_coverage':counts['prism']['shell']/(2*len(source_faces)),
            'alignment':alignment_statistics(mesh,thickness),
            'construction_checks':checks}
    spec = json.loads((output/'pipeline.json').read_text())
    options = [copy.deepcopy(s['options']) for s in spec['stages'] if s['name'] in ['keep','throw']]
    assert options[0].pop('throw_open_boundary_elements') is False
    assert options[1].pop('throw_open_boundary_elements') is True
    assert options[0] == options[1]
    remesh = json.loads((output/'remeshing.json').read_text())
    metrics['comparison'] = {'only_changed_option':'throw_open_boundary_elements',
        'preserve_open_boundary':False, 'quality_improvement':False,
        'removed_elements':len(removed),'removed_types':dict(types),
        'remeshed_input_triangles':remesh['after']['triangles'],
        'actual_embedded_input_triangles':len(source_faces),
        'actual_embedded_input_vertices':len(np.unique(source_faces)),
        'nominal_single_side_thickness':thickness,
        'input_mean_edge_length':input_mean_edge,
        'effective_thickness_ratio':thickness/input_mean_edge,
        'thicknessratio':provenance.get('thicknessratio'),
        'absolute_thickness_override_enabled':provenance.get('absolute_thickness_override_enabled',True),
        'removal_report':removal}
    save_json(output/'metrics.json',metrics)

    # The input panel shows the actual embedded input used by prism construction.
    # SimWild can retriangulate the isotropically remeshed source during embedding.
    p = np.asarray(construction['V'])
    source = [(tuple(map(int,f)),2,'triangle') for f in source_faces]
    used, inverse = np.unique(source_faces,return_inverse=True)
    wm.write_mesh(str(output/'input_surface.vtu'), {
        'V':p[used], 'cells':{'triangle':{'connectivity':inverse.reshape(-1,3)}}})
    wm.write_mesh(str(output/'input_surface.msh'), {
        'V':p[used], 'cells':{'triangle':{'connectivity':inverse.reshape(-1,3)}}})
    fig = plt.figure(figsize=(13.8,6.6),facecolor='white')
    for i,name in enumerate(['input','keep','throw']):
        ax = fig.add_axes([.006+i/3,.16,.32,.73],projection='3d')
        if name == 'input':
            view(ax,p,source,'Input: isotropically remeshed rings',source=True)
            caption = f'{len(source_faces):,} embedded sheet triangles'
        else:
            title = 'Keep open-boundary elements' if name == 'keep' else 'Throw open-boundary elements'
            view(ax,np.asarray(meshes[name]['V']),physical[name],title)
            m = metrics[name]
            caption = f"{m['cells']['prism']['shell']:,} shell prisms / {100*m['shell_prism_cell_fraction']:.1f}% of shell cells"
        fig.text(.17+i/3,.12,caption,ha='center',fontsize=11,color='#405f73')
    fig.text(.5,.965,'Construction-time open boundary element removal',ha='center',fontsize=18,
             weight='bold',color='#294454')
    fig.text(.5,.064,'Blue: prisms   |   Peach: pyramids   |   Rose: tetrahedra   |   Same construction and thickness',
             ha='center',fontsize=10,color='#526c7b')
    fig.text(.5,.025,f'{len(removed):,} boundary elements reclassified as background in the right panel. Curve preservation and post-build quality optimization disabled in both runs.',
             ha='center',fontsize=9,color='#627986')
    fig.savefig(output/'comparison.png',dpi=200)
    fig.savefig(output/'comparison.svg')
    plt.close(fig)

    fig = plt.figure(figsize=(7,7),facecolor='white')
    ax = fig.add_axes([.05,.06,.9,.86],projection='3d')
    view(ax,p,source,'Actual shell surface used for construction',source=True)
    fig.text(.5,.035,f"{len(source_faces):,} surface triangles; isotropic remeshing followed by SimWild embedding",
             ha='center',fontsize=9,color='#405f73')
    fig.savefig(output/'input_preview.png',dpi=200)
    fig.savefig(output/'input_preview.svg')
    plt.close(fig)
    fig = plt.figure(figsize=(10,4.6),facecolor='white')
    center = np.array([2**-.5,-2**-.5,0.])
    width = max(2*input_mean_edge,8*thickness)
    half = np.array([width,width,max(2.5*thickness,.005)])
    lo,hi = center-half,center+half
    colors = {'prism':'#9db9db','pyramid':'#dab99f','tetrahedron':'#bf8aa1'}
    for i,name in enumerate(['keep','throw']):
        ax = fig.add_axes([.025+i*.5,.07,.45,.78],projection='3d')
        points = np.asarray(meshes[name]['V'])
        polygons,palette = [],[]
        for f,region,kind in physical[name]:
            xyz = points[list(f)]
            if np.all(xyz.max(0) >= lo) and np.all(xyz.min(0) <= hi):
                polygons.append(xyz)
                palette.append(colors[kind])
        ax.add_collection3d(Poly3DCollection(polygons,facecolors=palette,
                                             edgecolors='#526d86',linewidths=.45))
        ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),zlim=(lo[2],hi[2]))
        ax.set_box_aspect(hi-lo,zoom=1.12)
        ax.view_init(elev=25,azim=-55)
        ax.set_proj_type('ortho')
        ax.set_axis_off()
        ax.set_title('Keep boundary elements' if name == 'keep' else 'Throw boundary elements',
                     fontsize=13,color='#294454')
    fig.suptitle('Free-rim detail on the XY ring: same coordinates and camera',fontsize=15,color='#294454')
    fig.savefig(output/'boundary_detail.png',dpi=200)
    fig.savefig(output/'boundary_detail.svg')
    plt.close(fig)
    rows = ['# 丢弃 open-boundary elements 的对比','',
            '![输入／保留／丢弃](comparison.png)','',
            '两组共用同一份 offset construction，仅切换 `throw_open_boundary_elements`。',
            '`preserve_open_boundary`、质量改进和可选后平滑两组均关闭，构建迭代均为 5 次。','',
            f"厚度设置：thicknessratio = {provenance.get('thicknessratio')}，绝对覆盖 = {provenance.get('absolute_thickness_override_enabled',True)}，"
            f"单侧目标厚度 {thickness:.12g}。",'',
            f"原始圆环输入经 5 轮原生 isotropic remeshing 得到 {remesh['after']['triangles']} 个三角形，"
            f"SimWild 嵌入后实际输入包含 {len(source_faces)} 个三角形。主图显示实际用于构建的嵌入输入。",'',
            '| 指标 | 保留 | 丢弃 |','| --- | ---: | ---: |']
    for kind,label in [('prism','Shell prisms'),('pyramid','Shell pyramids'),('tetrahedron','Shell tets')]:
        rows.append(f"| {label} | {metrics['keep']['cells'][kind]['shell']} | {metrics['throw']['cells'][kind]['shell']} |")
    for key,label in [('shell_prism_cell_fraction','Prism 单元数占比'),
                      ('shell_prism_volume_fraction','Prism 体积占比'),
                      ('input_face_side_prism_coverage','Input-face-side prism 覆盖率')]:
        rows.append(f"| {label} | {100*metrics['keep'][key]:.2f}% | {100*metrics['throw'][key]:.2f}% |")
    geometry = metrics['throw']['alignment']
    rows += ['',f"剔除组普通平面内部的目标位置相对误差最大为 {geometry['ordinary_interior']['relative_target_position_error']['maximum']:.6g}。"
             f"边缘仍有切向残差，offset 顶点到目标位置的最大距离为 {geometry['target_position_distance']['maximum']:.8g}；"
             '不能把 prism 占比或组件缩并率当作整体几何完全收敛。']
    rows += ['',f'丢弃组将 {len(removed)} 个边缘构造四面体从 shell band 重分类为 background，完整网格仍保留它们。',
             f'按类型计数：`{dict(types)}`。','',
             '两组实际 native 单元 Jacobian 均为正，全网格面共形且定向相反，外边界和总域体积保持。',
             '本次实验仅验证构建差异，没有运行质量优化，也不声明输出达到某个 AMIPS 目标。','',
             '[实际 shell 输入表面](input_surface.vtu) · [边缘放大图](boundary_detail.png) · [被剔除的构造单元](removed_boundary_elements.vtu) · [全部指标](metrics.json) · '
             '[重网格记录](remeshing.json) · [Pipeline](pipeline.json)','']
    (output/'RESULTS.md').write_text('\n'.join(rows))
    print(json.dumps({name:metrics[name]['cells'] for name in ['keep','throw']},indent=2),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    render(parser.parse_args().output.resolve())
