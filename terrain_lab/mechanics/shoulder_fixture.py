"""Export the four bench roll groups and their inertia with the single printed test shoulder."""
import json
import sys
from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from derive import LEGS, labels, palette, read, ROOT
from shoulder import placement, horn_centres, hole_centres, horn_heads, pa_heads, RIGHT, OUT_RIGHT, PA_Z, PA_Y
from check_shoulder import bolt_axis, union
from body_frame import print_mesh
from fixture import OUT, CHECK
import manifold3d as mf

def generate(ms):
    gram=json.loads((CHECK/'shoulder_layers.json').read_text())['printed_part_g']
    old=json.loads((ROOT/'lab/src/inertia.json').read_text())
    new={};scene=trimesh.Scene()
    hulls={'printed':{},'metal':{}}
    for i,leg in enumerate(LEGS):
        r,h,k,br=leg[:4];T=placement(ms,leg);pivot=sum(ms[r+j].bounds.mean(0) for j in [6,7])/2
        name=labels[i]+'_roll';cols=[];pieces=[]
        def add(mesh,g,color=None):
            pieces.append((mesh,g))
            if color is not None:render(mesh,color)
        def render(mesh,color):
            m=mesh.copy();m.vertices=(m.vertices-pivot)/1000;m.visual.face_colors=[*color,255];cols.append(m)
        for j in range(3):render(ms[r+j],palette['case'])
        housing=trimesh.util.concatenate(ms[r:r+3]).bounding_box_oriented.to_mesh()
        add(housing,55)
        horn=ms[h+6].copy()
        horn.apply_transform(trimesh.transformations.rotation_matrix(np.radians(bolt_axis(horn_centres(ms,leg,T))),T[:3,2],point=T[:3,3]))
        for m in [horn,ms[h+7]]:add(m,abs(m.volume)*.00270,palette['horn'])
        shell=trimesh.load_mesh(OUT/'ST3215_Shoulder.stl');shell.apply_transform(T)
        add(shell,gram,[184,111,57])
        pa=[mf.Manifold.cylinder(6,1,1,24).rotate([0,90,0]).translate([OUT_RIGHT-6,y,PA_Z]) for y in [-PA_Y,PA_Y]]
        m3=[mf.Manifold.cylinder(6,1.5,1.5,32).translate([x,y,-2]) for x,y in hole_centres()]
        bolts=print_mesh(union([*pa,*m3,*pa_heads(),*horn_heads(hole_centres())]));bolts.apply_transform(T)
        # Ground and loose stones interact with the convex outer envelope. Point
        # coordinates are relative to the roll pivot, in the same axes as MuJoCo.
        for kind,m in [('printed',trimesh.util.concatenate([shell,bolts])),('metal',ms[br])]:
            pts=np.asarray(m.vertices)-pivot
            hull=ConvexHull(pts)
            hulls[kind][name]=(pts[hull.vertices]/1000).round(8).tolist()
        # Preserve the same 7 g fastener-and-lead allowance, allocating modelled steel at its actual location.
        steel=bolts.volume*.00785; assert 0<steel<7
        centroid=np.mean([housing.center_mass,horn.center_mass,ms[h+7].center_mass,shell.center_mass],axis=0)
        lump=trimesh.creation.box(extents=[18,20,20]);lump.apply_translation(centroid)
        add(bolts,steel,[148,155,158]);add(lump,7-steel)
        mass=sum(g for _,g in pieces)
        com=sum(g*m.center_mass for m,g in pieces)/mass
        I=np.zeros((3,3))
        for m,g in pieces:
            d=m.center_mass-com
            I+=g*1e-9*(m.moment_inertia/m.volume+(d@d)*np.eye(3)-np.outer(d,d))
        assert np.linalg.eigvalsh(I).min()>0
        new[name]=dict(mass_kg=mass/1000,com_m=((com-pivot)/1000).tolist(),inertia=[*I.diagonal(),I[0,1],I[0,2],I[1,2]])
        old_metal=abs(ms[br].volume)*.00270
        assert abs(1000*old['bodies'][name]['mass_kg']-mass-(old_metal-gram))<.001
        scene.add_geometry(trimesh.util.concatenate(cols),node_name=name,geom_name=name)
    scene.export(ROOT/'mechanics/shoulder_fixture.glb')
    (ROOT/'lab/src/shoulder-hulls.json').write_text(json.dumps(hulls,separators=(',',':'))+'\n')
    model=dict(bodies=new,printed_g=gram,old_bracket_g=round(old_metal,3),estimated_full_kg=old['estimate_kg']+sum(v['mass_kg']-old['bodies'][n]['mass_kg'] for n,v in new.items()))
    (ROOT/'lab/src/shoulder-inertia.json').write_text(json.dumps(model,indent=2)+'\n')
    print({k:v for k,v in model.items() if k!='bodies'})
if __name__=='__main__':generate(read(Path(sys.argv[1])))
