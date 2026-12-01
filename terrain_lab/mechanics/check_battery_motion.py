"""Bound moving-link separation from the installed pack and straps over the full commanded joint box."""
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
LIMITS=np.radians([[-15,25],[-35,50],[-44,38]])


def check():
    files=['mechanics/assembly.glb','mechanics/shoulder_fixture.glb','lab/src/geometry.json',
           'checks/battery_fit.json','controller/include/TerrainController.h','mechanics/check_battery_motion.py']
    factory,printed=[trimesh.load_scene(ROOT/p,process=False) for p in files[:2]]
    geometry=json.loads((ROOT/files[2]).read_bytes())
    fit=json.loads((ROOT/files[3]).read_bytes())
    # One bounding box encloses the largest pack with placement allowance, upper/lower bands
    # and the rigidly seated pad. Free cable slack and protruding strap tails are outside scope.
    centre=np.array(fit['nominal_pack_center_chassis_m'])*1000
    deck_top=centre[2]-23/2-.7
    lo=np.array([centre[0]-33.5,-19.3,deck_top-3.6-1.2])
    hi=np.array([centre[0]+33.5,19.3,deck_top+1+25+2.4])
    report={}
    for i,leg in enumerate(['fl','fr','rl','rr']):
        g=geometry['legs'][i]
        roll_axis=np.array([(-1)**i,0,0])
        axis=np.asarray(g['axis'])
        base,hip,knee=[np.array(g[n])*1000 for n in ['roll','hip','knee']]
        for index,part in enumerate(['roll','hip','knee']):
            name=leg+'_'+part
            # Both supported shoulder assemblies. Remaining links share the same meshes.
            points=factory.geometry[name].vertices*1000
            if part=='roll':points=np.vstack([points,printed.geometry[name].vertices*1000])
            if part=='knee':
                outward=-axis*((-1)**i)
                outer=np.einsum('ij,j->i',points,outward).max()+3.
                sagittal=np.array([1.,0.,0.]);across=np.cross(outward,sagittal)
                corners=[x*sagittal+y*across+z*outward for x,y,z in itertools.product([-10.,10.],[-10.,10.],[0.,outer])]
                points=np.vstack([points,corners])
            hull=points[ConvexHull(points).vertices]
            radius=np.max(np.linalg.norm(hull,axis=1))
            radii=np.full(index+1,radius)
            if index>=1:radii[0]+=np.linalg.norm(hip)
            if index==2:radii[:2]+=np.linalg.norm(knee)
            # Splitting angle boxes proves a bound throughout each interval, including its endpoints.
            pending=[LIMITS[:index+1].copy()]
            cells=0;minimum=float('inf')
            while pending:
                intervals=pending.pop();q=intervals.mean(axis=1)
                rotation=Rotation.from_rotvec(q[0]*roll_axis).as_matrix()
                origin=base.copy()
                for j,offset in enumerate((hip,knee)[:index],start=1):
                    origin+=rotation@offset
                    rotation=rotation@Rotation.from_rotvec(q[j]*axis).as_matrix()
                p=origin+np.einsum('ij,nj->ni',rotation,hull)
                assert np.all(np.isfinite(p))
                delta=np.maximum(p.min(0)-hi,lo-p.max(0))
                centre_gap=np.linalg.norm(np.maximum(delta,0))
                shifts=radii*np.diff(intervals,axis=1).ravel()/2
                lower=centre_gap-sum(shifts)
                cells+=1
                if lower>2:
                    minimum=min(minimum,lower)
                    continue
                j=int(np.argmax(shifts))
                assert shifts[j]>.01 and cells<100000,(name,q,lower)
                for end in (0,1):
                    half=intervals.copy();half[j,end]=q[j];pending.append(half)
            report[name]=dict(cells=cells,lower_bound_mm=round(minimum,3))
    output=dict(joint_limits_deg=np.rint(np.degrees(LIMITS)).astype(int).tolist(),pack_band_box_mm=[lo.tolist(),hi.tolist()],
                upper_strap_overlap_mm=2.4,physical_tests=0,links=report,sha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in files})
    (ROOT/'checks/battery_motion.json').write_text(json.dumps(output,indent=2)+'\n')
    print(min(r['lower_bound_mm'] for r in report.values()),sum(r['cells'] for r in report.values()))


if __name__=='__main__':check()
