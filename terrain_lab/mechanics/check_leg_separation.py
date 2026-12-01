"""Lower bounds on separation of the four moving legs in chassis coordinates for complete terrain runs."""
import hashlib
import itertools
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
SOURCES=['mechanics/assembly.glb','mechanics/shoulder_fixture.glb','lab/src/geometry.json','lab/src/shoulder-inertia.json',
         'lab/src/shoulder-hulls.json','lab/src/run.mjs','lab/src/world.mjs','lab/bank-stop.wasm','lab/leg-separation-poses.mjs',
         'lab/swing-clearance.wasm','lab/src/arm-start.mjs','lab/src/foot-profile.mjs','checks/swing_clearance.json','checks/edge_swing.json','lab/src/battery.mjs','lab/edge-swing.wasm','lab/crawl.wasm','checks/crawl_routes.json','lab/terrain-auto.wasm','lab/src/crossing.mjs','checks/auto_gait.json','lab/traverse.wasm','checks/traverse.json','lab/descent.wasm','checks/descent.json','lab/bank-stride.wasm','checks/bank_stride.json','mechanics/check_leg_separation.py']
LABELS=['fl','fr','rl','rr']

def occupied(frame,vertices,origin):
    # First try each mesh's local enclosing box. A tighter separating plane is
    # obtained from the exact extrema of its convex hull only at ambiguous samples.
    low=vertices.min(axis=0);high=vertices.max(axis=0)
    center=origin+np.einsum('nij,j->ni',frame,(low+high)/2)
    span=np.einsum('nij,j->ni',np.abs(frame),(high-low)/2)
    return center-span,center+span

def inspect(angles,legs,parts):
    count=len(angles);links=[]
    for i,name in enumerate(LABELS):
        g=legs[i];q=angles[:,3*i:3*i+3]
        roll=Rotation.from_rotvec(q[:,0,None]*[(-1)**i,0,0]).as_matrix()
        hip=roll@Rotation.from_rotvec(q[:,1,None]*g['axis']).as_matrix()
        knee=hip@Rotation.from_rotvec(q[:,2,None]*g['axis']).as_matrix()
        pivot=np.broadcast_to(g['roll'],(count,3))
        hp=pivot+np.einsum('nij,j->ni',roll,g['hip'])
        kp=hp+np.einsum('nij,j->ni',hip,g['knee'])
        for part,frame,origin in [('roll',roll,pivot),('hip',hip,hp),('knee',knee,kp)]:
            label=name+'_'+part;v=parts[label]
            lo,hi=occupied(frame,v,origin)
            links.append((label,v,frame,origin,lo,hi))
    least=1.;which=None;refined=0
    for a,b in itertools.combinations(links,2):
        if a[0][:2]==b[0][:2]:continue
        dx=np.maximum(a[4]-b[5],b[4]-a[5])
        gap=np.linalg.norm(np.maximum(dx,0),axis=1)
        # Tighten every box separation below 15 mm in bounded batches. The
        # true mesh is contained in its convex hull even for branched links.
        near=np.flatnonzero(gap<.015);refined+=len(near)
        for start in range(0,len(near),128):
            idx=near[start:start+128];ext=[]
            for _,v,frame,origin,_,_ in [a,b]:
                points=np.einsum('nij,kj->nki',frame[idx],v)+origin[idx,None,:]
                ext.append((points.min(axis=1),points.max(axis=1)))
            (al,ah),(bl,bh)=ext
            gap[idx]=np.linalg.norm(np.maximum(np.maximum(al-bh,bl-ah),0),axis=1)
        j=int(np.argmin(gap))
        if gap[j]<least:
            least=float(gap[j]);which=dict(a=a[0],b=b[0],frame=j,time_s=round(.002*j,3))
    assert least>.0001,(least,which)
    return dict(minimum_separation_lower_mm=round(least*1000,3),closest_bound=which,
                link_pairs=54,hull_refinements=refined)

def main():
    factory=trimesh.load_scene(ROOT/SOURCES[0]);printed=trimesh.load_scene(ROOT/SOURCES[1])
    legs=json.loads((ROOT/SOURCES[2]).read_text())['legs'];parts={}
    for i,name in enumerate(LABELS):
        for part in ['roll','hip','knee']:
            label=name+'_'+part;v=(printed if part=='roll' else factory).geometry[label].vertices
            if part=='knee':
                # Four shin M3 heads fit inside a disk of r=9.75 mm around the
                # outward knee axis (7 mm bolt circle plus 2.75 mm head radius).
                # Extend the outer face of the complete shin mesh by the 3 mm head height.
                axis=np.asarray(legs[i]['axis']);side=1 if i%2==0 else -1
                outward=-side*axis;outward/=np.linalg.norm(outward)
                high=np.max(np.einsum('ij,j->i',v,outward))+.003
                # Circumscribed square around the circular set is conservative.
                u=np.array([1.,0.,0.]);w=np.cross(outward,u)
                heads=[x*u+y*w+z*outward for x,y,z in itertools.product([-.010,.010],[-.010,.010],[0,high])]
                v=np.vstack((v,heads))
            parts[label]=v[ConvexHull(v).vertices]
    rows=[]
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['node',str(ROOT/'lab/leg-separation-poses.mjs'),tmp],check=True)
        for case in json.loads((Path(tmp)/'cases.json').read_text()):
            raw=(Path(tmp)/case.pop('file')).read_bytes()
            assert hashlib.sha256(raw).hexdigest()==case['sha256']
            q=np.frombuffer(raw,dtype='<f8').reshape(-1,12)
            assert len(q)==case['samples'] and np.isfinite(q).all()
            rows.append({**case,**inspect(q,legs,parts)})
            print(rows[-1]['config']['mode'],case['hz'],rows[-1]['minimum_separation_lower_mm'],flush=True)
    files={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in SOURCES}
    (ROOT/'checks/leg_separation.json').write_text(json.dumps(dict(sources=files,physical_tests=0,cases=rows),indent=2)+'\n')

if __name__=='__main__':main()
