"""Measure free space to extruded bead edges in the saved Bambu toolpaths."""
import re
import json
import hashlib
from xml.etree import ElementTree as ET
from zipfile import ZipFile
import numpy as np
import trimesh
from shapely.geometry import Polygon, box as rect
from robodog import ROOT,HIP_X,HIP_Y,HIP_Z,HOLES,TIES,UPPER,C,POSTS
from prepare_print import KITS

def features(name):
    pts=[]
    def probe(tag,x,y,heights,lo,hi):
        pts.extend((tag,x,y,z,lo,hi) for z in heights)
    if name in ['thigh','shin']:
        for v in TIES:
            for x in [-4.55,4.55]:probe('horn tie slot',x,v,[.2,1.4,2.8],.56,1.6)
        probe('driver hole',0,0,[.2,1.4,3.0],2.55,3.55)
        for v in [4.5,9.5,14]:probe('horn pocket',0,v,[3.4,4.2,4.8],1.6,4.5)
        probe('horn pocket bottom',0,9.5,[2.8,3.0],-.65,.50)
    if name=='thigh':
        for d in HOLES:probe('knee screw pilot',0,UPPER-d,[.2,1.2,2.8,4.6],.45,1.05)
        for u in [-2,4,8]:
            for k in [-8,0,8]:probe('servo side entry',u,UPPER-C+k,[.2,2.,4.6],1.2,15)
        probe('4-wire lead tie',-.3,18.5,[.2,2.,4.6],.54,1.1)
    if name in ['body','corner']:
        ends=[-1] if name=='corner' else [-1,1]
        sides=[1] if name=='corner' else [-1,1]
        for a in ends:
            for side in sides:
                for y in [20.2,22.6]:
                    for d in HOLES:
                        probe('hip horizontal pilot',a*(HIP_X-d),side*y,[10.8,11.,11.2],.35,1.3)
                        probe('pilot roof',a*(HIP_X-d),side*y,[12.2],-.65,.55)
                    for d in [C-8,C,C+8]:probe('hip case bay',a*(HIP_X-d),side*y,[6.,12.0,18.4],1.2,14)
    if name=='body':
        for x,y in POSTS:probe('carrier screw pilot',x,y,[16.2,18,20.8],.45,1.1)
        for a in [-1,1]:probe('bottom sensor pilot',a*48.7,a*3.8,[.2,2.,4.8],.44,1.1)
        for y in [-12,12]:
            for x in [-10.75,10.75]:probe('battery strap slot',x,y,[.2,1.4,2.4],.7,1.45)
        for x in [-13.4,13.4]:
            for y in [-18.1,18.1]:probe('loom slot',x,y,[.2,1.2,2.4],.55,1.35)
    return pts

def xyzpairs(values):
    return [list(map(float,p.split('x'))) for p in values]

def check(kit,names):
    reports=json.loads((ROOT/'checks'/f'{kit}_slice.json').read_text())['sliced_plates'][0]
    byname={o['name']:o for o in reports['objects']}
    project=ROOT/(kit+'.3mf')
    with ZipFile(project) as z:
        model=ET.fromstring(z.read('3D/3dmodel.model'))
        meta=ET.fromstring(z.read('Metadata/model_settings.config'))
        conf=json.loads(z.read('Metadata/project_settings.config'))
    off=np.asarray(xyzpairs(conf['extruder_offset'][:1]))[0]
    build={n.get('objectid'):np.array(n.get('transform').split(),float).reshape(4,3) for n in model.findall('.//{*}build/{*}item')}
    bed=Polygon(xyzpairs(conf['printable_area'])).difference(Polygon(xyzpairs(conf['bed_exclude_area'])))
    probes=[];layout=[]
    for obj in meta.findall('object'):
        fname=obj.find("metadata[@key='name']").get('value')
        T=build[obj.get('id')]; part=fname.rsplit('_',1)[0]
        m=trimesh.load_mesh(ROOT/'stl'/(part+'.stl'))
        verts=np.einsum("ij,jk->ik",np.asarray(m.vertices),T[:3])+T[3]
        low,high=verts.min(0),verts.max(0)
        b=byname[fname]['bbox']
        corners=np.einsum("ij,jk->ik",trimesh.bounds.corners(m.bounds),T[:3])+T[3]
        assert np.allclose(corners.min(0),[b['x'],b['y'],b['z']],atol=.002)
        assert np.allclose(np.ptp(corners,axis=0),[b['width'],b['depth'],b['height']],atol=.002)
        assert abs(low[2])<1e-4 and high[2]<float(conf['printable_height'])
        bounds=rect(*low[:2],*high[:2])
        assert bed.contains(bounds)
        layout.append(dict(object=fname,actual_bounds_mm=[low.round(3).tolist(),high.round(3).tolist()]))
        for tag,x,y,z,lo,hi in features(part):
            xy=([x,y,z]@T[:3]+T[3])[:2]-off
            probes.append((fname,tag,x,y,round(z,2),xy,lo,hi))
    sliced=ROOT/'checks'/(kit+'.gcode.3mf')
    with ZipFile(sliced) as z:gcode=z.read('Metadata/plate_1.gcode').decode()
    wanted={p[4] for p in probes}
    layers={z:[] for z in wanted}
    xy=None; layer=None; active=False; width=.42
    for line in gcode.splitlines():
        if line.startswith('; Z_HEIGHT:'):layer=round(float(line.split()[-1]),2);active=False
        if layer not in wanted:continue
        if line.startswith('; start printing object'):active=True
        if line.startswith('; stop printing object'):active=False
        if line.startswith('; LINE_WIDTH:'):width=float(line.split()[-1])
        if not line.startswith(('G0 ','G1 ','G2 ','G3 ')):continue
        vals={k:float(v) for k,v in re.findall(r'([XYE])([-+]?[\d.]+)',line.partition(';')[0])}
        if 'X' not in vals and 'Y' not in vals:continue
        end=(vals.get('X',xy[0] if xy else 0),vals.get('Y',xy[1] if xy else 0))
        if xy and active and vals.get('E',0)>0:
            assert line.startswith(('G0 ','G1 '))
            if xy!=end:layers[layer].append((*xy,*end,width))
        xy=end
    arrays={z:np.array(segs) for z,segs in layers.items()}
    values=[]
    for fname,tag,x,y,z,p,lo,hi in probes:
        ar=arrays[z];a=ar[:,:2]; d=ar[:,2:4]-a
        t=np.clip(((p-a)*d).sum(1)/(d*d).sum(1),0,1)
        closest=(np.linalg.norm(a+t[:,None]*d-p,axis=1)-ar[:,4]/2).min()
        assert lo<closest<hi,(fname,tag,x,y,z,closest,lo,hi)
        values.append(dict(object=fname,feature=tag,local_xy=[x,y],z=z,bead_edge_clearance_mm=round(closest,3)))
    def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
    rep=dict(project_sha256=digest(project),sliced_sha256=digest(sliced),layout=layout,probe_count=len(values),measurements=values)
    (ROOT/'checks'/f'{kit}_paths.json').write_text(json.dumps(rep,indent=1))
    print(kit,len(values),'probes')
if __name__=='__main__':
    for kit,names in KITS.items():check(kit,names)
