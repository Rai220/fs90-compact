"""Sample real CAD motions from the saved 50 Hz run against each new fixed printed component."""
import argparse,tempfile,subprocess,json,hashlib
from pathlib import Path
import numpy as np
import manifold3d as mf
import trimesh
from scipy.spatial.transform import Rotation
from derive import read,LEGS,ROOT
from service_deck import payloads,FRAME,POSTS
from sensor_mounts import hardware,MICO,DIRECT,C as COS35,S as SIN35
from body_frame import frame_meshes,screws_and_nuts
from fixture import shin_mesh,TOE
from thigh import installed

def solid(m):
    obj=mf.Manifold(mf.Mesh(np.asarray(m.vertices,dtype=np.float32),np.asarray(m.faces,dtype=np.uint32)))
    if obj.is_empty():raise ValueError('No closed collision mesh')
    return obj
def fixed_components():
    fixed={name:m for name,m,_ in payloads()+hardware()[0] if name in {'deck','battery','FR4 carrier','ESP32','sensor deck','range carrier','down ToF','preview ToF'}}
    fixed.update({name:m for name,m,_ in frame_meshes()+screws_and_nuts()})
    def cylinder_between(a,b,radius):
        return trimesh.creation.cylinder(radius=radius,segment=[a,b],sections=32)
    def heads(name,points,z,height,radius):
        fixed[name]=trimesh.util.concatenate([cylinder_between([x,y,z],[x,y,z+height],radius) for x,y in points])
    heads('carrier screw heads',POSTS,49.221,1.8,2.1);heads('preview beam heads',[(120,-7),(120,7)],50.621,1.8,2.1)
    heads('flow screw heads',MICO,-3.6,-2,1.9);heads('flow nuts and tips',MICO,1.5,2.9,2.35)
    heads('lower laser heads',DIRECT,-4.62,-1.8,2.1)
    x=174.5+3.3*COS35+1.02*SIN35;z=46.621+12+4.5*SIN35/COS35+3.3*SIN35-1.02*COS35
    fixed['preview laser heads']=trimesh.util.concatenate([cylinder_between([x,y,z],[x+1.8*SIN35,y,z-1.8*COS35],2.1) for y in [-6.4,6.4]])
    return fixed

def check(ms,trace_path=ROOT/'checks/indoor_trace.json',report_path=ROOT/'checks/motion_fit.json'):
    center=lambda j:ms[j].bounds.mean(0)
    shaft=lambda j:(center(j+6)+center(j+7))/2
    fixed=fixed_components()
    def cylinder_between(a,b,radius):
        return trimesh.creation.cylinder(radius=radius,segment=[a,b],sections=32)
    limits={k:(m.bounds,solid(m)) for k,m in fixed.items()}
    trace=trace_path.read_bytes()
    frames=json.loads(trace)['frames']
    gap=10.;tested=0;narrow=0;overlaps={};closest=None
    for i,(r,h,k,br,th,pad,old) in enumerate(LEGS):
        R,H,K=map(shaft,(r,h,k));side=1 if i%2==0 else -1
        outward=center(k+6)-center(k+7);outward/=np.linalg.norm(outward)
        refgeo=json.loads((ROOT/'lab/src/geometry.json').read_text())['legs'][i]
        toe=np.array(refgeo['toe'])*1000
        along=toe-outward*np.dot(toe,outward);along/=np.linalg.norm(along);lat=np.cross(outward,along)
        m=shin_mesh();m.vertices=np.einsum('ij,kj->ik',m.vertices,np.column_stack((along,lat,outward)))+K+np.max(np.einsum('ij,j->i',ms[k+6].vertices-K,outward))*outward
        assert np.isfinite(m.vertices).all()
        face=np.max(np.einsum('ij,j->i',ms[k+6].vertices-K,outward))
        screws=[]
        for x,y in [(7,0),(-7,0),(0,7),(0,-7)]:
            start=K+(face+4)*outward+x*along+y*lat
            screws.append(cylinder_between(start,start+3*outward,2.75))
        # Rubber contact ring on the outer shoulder.
        tread=trimesh.creation.torus(major_radius=6.1,minor_radius=1.0,major_sections=48,minor_sections=16)
        tread.vertices=np.einsum('ij,kj->ik',tread.vertices+[TOE,0,4.86],np.column_stack((along,lat,outward)))+K+face*outward
        items=[]
        for group,origin,meshes in [(0,R,[ms[j] for j in [r,r+1,r+2,br,h+6,h+7]]),
              (1,H,[ms[j] for j in [h,h+1,h+2,k,k+1,k+2]]+[p for _,p,_ in installed(ms,i,LEGS[i])]),(2,K,[m,ms[k+6],ms[k+7],trimesh.util.concatenate(screws),tread])]:
            for index,a in enumerate(meshes):
                shape=solid(a).translate(-origin)
                lo,hi=a.bounds-origin
                corners=np.array([[x,y,z] for x in [lo[0],hi[0]] for y in [lo[1],hi[1]] for z in [lo[2],hi[2]]])
                items.append((group,index,corners,shape))
        # Every second captured sample (40 ms), independent rigid transformations of the three links.
        for f in frames[::2]:
            deg=np.array(f['qpos'][7+3*i:10+3*i])
            A=Rotation.from_rotvec([side*deg[0],0,0]).as_matrix()
            axis=np.asarray(refgeo['axis']);B=A@Rotation.from_rotvec(axis*deg[1]).as_matrix();C=B@Rotation.from_rotvec(axis*deg[2]).as_matrix()
            hPos=R+A@(H-R);kPos=hPos+B@(K-H);poses=[(A,R),(B,hPos),(C,kPos)]
            for group,index,pts,shape in items:
                rot,pos=poses[group];v=np.einsum('ij,kj->ik',pts,rot)+pos;lo,hi=v.min(0),v.max(0)
                for name,(bounds,static) in limits.items():
                    tested+=1
                    # Narrow phase for candidate overlaps. Reporting a lower-bound clearance capped at 1 mm.
                    dist=np.maximum(np.maximum(lo-bounds[1],bounds[0]-hi),0)
                    if np.max(dist)>=1.:continue
                    posed=shape.transform(np.column_stack((rot,pos)));d=posed.min_gap(static,1.);narrow+=1
                    if d<gap:gap=d;closest=[i,group,index,name,f['time']]
                    if d<1e-5:
                        volume=(posed^static).volume()
                        if volume>.01:
                            key=str((i,group,index,name));overlaps[key]=max(volume,overlaps.get(key,0))
    report=dict(trace_sha256=hashlib.sha256(trace).hexdigest(),frames=len(frames[::2]),interval_ms=40,pair_tests=tested,exact_mesh_pairs=narrow,
                clearance_lower_bound_capped_mm=min(gap,1.),closest=closest,intersections_mm3=overlaps,
                coverage='printed centre frame, both caps, frame screws/nuts, fixed mounts and payload vs moving CAD, knee heads and tread on this run; thigh carrier and its PA screws included; shoulder mounting screws, flexible leads and inter-leg collisions excluded')
    assert not overlaps,overlaps
    report_path.write_text(json.dumps(report,indent=2));print(report)
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('meshes',nargs='?',type=Path)
    traces=parser.add_mutually_exclusive_group()
    traces.add_argument('--loaded-bank',action='store_true',help='Check the -15 degree walking trace')
    traces.add_argument('--wide-bank',action='store_true',help='Check the wide stance on the +18 degree bank')
    traces.add_argument('--bank-stop',action='store_true',help='Check the parked legs on the +18 degree bank')
    args=parser.parse_args()
    files=(ROOT/'checks/loaded_bank_trace.json',ROOT/'checks/loaded_bank_fit.json') if args.loaded_bank else ()
    if args.wide_bank:files=(ROOT/'checks/wide_bank_trace.json',ROOT/'checks/wide_bank_fit.json')
    if args.bank_stop:files=(ROOT/'checks/bank_stop_trace.json',ROOT/'checks/bank_stop_fit.json')
    if args.meshes:check(read(args.meshes),*files)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(['node',str(ROOT/'lab/import-step.cjs'),tmp],check=True);check(read(Path(tmp)),*files)
