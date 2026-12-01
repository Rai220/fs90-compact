"""Clearance of a shaped jumper on four installed thighs, in millimetres."""
import argparse
import hashlib
import json
import subprocess
import tempfile
from pathlib import Path

import manifold3d as mf
import numpy as np
from scipy.spatial.transform import Rotation

from check_motion import solid, fixed_components
from check_thigh_fit import moving_parts
from derive import LEGS, ROOT, read
from knee_lead import PROFILES, PORT_OFFSETS, WIRE_RADIUS, centerline, components, jacket, plug
from sensor_mounts import hardware
from service_deck import payloads
from thigh import END, datum, installed

CAP = 24.


def union(shapes):
    return mf.Manifold.batch_boolean(shapes, mf.OpType.Add)


def sweep(obstacle, harness, origin, sign, low, high):
    # The radius of the *harness* bounds relative movement when the other body rotates.
    vertices = harness.to_mesh().vert_properties[:, :3] - origin
    radius = np.linalg.norm(vertices[:, :2], axis=1).max()
    centered = obstacle.translate(-origin)
    angles = np.arange(low, high+0.1, 1.)
    gaps = [harness.min_gap(centered.rotate([0,0,float(a*sign)]).translate(origin), CAP) for a in angles]
    idx = int(np.argmin(gaps))
    return dict(range_deg=[low,high], closest_deg=float(angles[idx]), sampled_mm=round(gaps[idx],3),
                lower_bound_mm=round(gaps[idx]-radius*np.deg2rad(.5),3))


def body_sweep(statics, harness, H, M, R, axis, side):
    # Each joint rotation bounds the translation of every point on the rigid wire.
    # Refine only angle rectangles whose centre pose cannot prove 3 mm of clearance.
    vertices=harness.to_mesh().vert_properties[:, :3]
    hip_radius=np.linalg.norm(vertices,axis=1).max()
    roll_radius=np.linalg.norm(H-R)+hip_radius
    cells=[(-15.,25.,-35.,50.)]
    smallest=CAP
    poses=0
    while cells:
        r0,r1,h0,h1=cells.pop()
        roll,hip=(r0+r1)/2,(h0+h1)/2
        A=Rotation.from_rotvec([side*np.deg2rad(roll),0,0]).as_matrix()
        B=Rotation.from_rotvec(axis*np.deg2rad(hip)).as_matrix()
        posed=harness.transform(np.column_stack([A@B@M,R+A@(H-R)]))
        lo,hi=np.array(posed.bounding_box()).reshape(2,3)
        gap=CAP
        for bounds,component in statics:
            sep=np.maximum(np.maximum(lo-bounds[1],bounds[0]-hi),0)
            if np.linalg.norm(sep)<gap:
                gap=posed.min_gap(component,gap)
        poses+=1
        dr=roll_radius*np.deg2rad(r1-r0)/2
        dh=hip_radius*np.deg2rad(h1-h0)/2
        lower=gap-dr-dh
        if lower>=3. or dr+dh<.2 or gap<=0.:
            smallest=min(smallest,lower)
            if gap<=0.:break
        elif dr>dh:
            cells.extend([(r0,roll,h0,h1),(roll,r1,h0,h1)])
        else:
            cells.extend([(r0,r1,h0,hip),(r0,r1,hip,h1)])
    return dict(roll_range_deg=[-15,25],hip_range_deg=[-35,50],
                checked_poses=poses,lower_bound_mm=round(smallest,3))


def analyze(ms):
    geometry=json.loads((ROOT/'lab/src/geometry.json').read_text())['legs']
    fixed=fixed_components()
    extra=[m for name,m,_ in payloads()+hardware()[0] if name not in fixed]
    all_meshes=list(fixed.values())+extra+[ms[j] for leg in LEGS for j in [leg[0]+6,leg[0]+7]]
    statics=[(m.bounds,solid(m)) for m in all_meshes]
    report={'physical_tests':0, 'units':'mm','max_jacket_diameter':2*WIRE_RADIUS,
            'plug_exterior_mm':[5.2,8.,9.], 'zip_tie_mm':[2.5,.85,4.8],
            'sources':['https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/',
                       'https://docs.waveshare.com/ST3215_Servo/FAQ'],
            'coverage':'Shaped rigid jumper including plugs and tie. Chassis and body fasteners, own shoulder and shin checked. Incoming flexible lead, neighbouring legs, terrain, fatigue and wire deformation excluded.',
            'profiles':{}}
    for profile in PROFILES:
        points=centerline(profile,160)
        ds=np.diff(points,axis=0);ab,bc=ds[:-1],ds[1:]
        cross=np.linalg.norm(np.cross(ab,bc),axis=1)
        use=cross>1e-10
        norm=lambda v:np.linalg.norm(v[use],axis=1)
        radii=norm(ab)*norm(bc)*norm(ab+bc)/(2*cross[use])
        parts=components(profile)
        # Inflate the mesh by 0.06 mm beyond the specified jacket radius for tessellation allowance.
        wire=solid(jacket(centerline(profile),WIRE_RADIUS+.06))
        plugs,tie=[solid(piece) for _,piece,_ in parts[1:]]
        harness=union([wire,plugs,tie])
        result=dict(free_length_mm=round(np.linalg.norm(ds,axis=1).sum(),2),
                    mark_from_hip_plug_mm=round(np.linalg.norm(ds[:len(ds)//2],axis=1).sum(),2),
                    arch_center_from_seats_mm=[round(points[:,2].max()-END[0][2],2),
                                               round(END[1][2]-points[:,2].min(),2)],
                    sampled_min_bend_radius_mm=round(radii.min(),2),legs=[])
        for i,leg in enumerate(LEGS):
            roll,hip,knee,br=leg[:4];H,M=datum(ms,i,leg)
            def local(mesh):
                t=np.eye(4);t[:3,:3]=M.T;t[:3,3]=-M.T@H
                m=mesh.copy();m.apply_transform(t);return m
            mounted=[solid(local(m)) for _,m,_ in installed(ms,i,leg)]
            cases=union([solid(local(ms[b+j])) for b in (hip,knee) for j in range(3)])
            hardware_only=cases+mounted[1]
            attached=hardware_only+mounted[0]
            # With the thigh on the bench the plugs slide into their sockets axially.
            # Test either hip socket while its neighbour is already populated.
            insertion=CAP
            for j,offset in [(0,PORT_OFFSETS[0]),(0,-PORT_OFFSETS[0]),(1,PORT_OFFSETS[1])]:
                p=solid(plug(END[j],offset))
                raised=p.translate([0,0,END[j][3]*26])
                path=mf.Manifold.batch_hull([p,raised])
                beside=attached+solid(plug(END[0],-offset)) if j==0 else attached
                insertion=min(insertion,path.min_gap(beside,CAP))
            hip_group,knee_group,kn=moving_parts(ms,leg,geometry[i],H,M,local)
            # Central head envelopes on both sides of each shaft, including the passive side.
            def caps(motor,origin):
                shapes=[]
                for j in (motor+6,motor+7):
                    horn=local(ms[j]);sg=np.sign(horn.bounds.mean(0)[2]-origin[2])
                    z=horn.bounds[int(sg>0),2]
                    shapes.append(mf.Manifold.cylinder(3.,3.,3.,32).translate([origin[0],origin[1],min(z,z+sg*3.)]))
                return union(shapes)
            g=np.sign(M[:,2]@geometry[i]['axis'])*np.sign(np.linalg.det(M))
            shoulder=sweep(hip_group+caps(hip,np.zeros(3)),harness,np.zeros(3),-g,-35,50)
            knee_clear=sweep(knee_group+caps(knee,kn),harness,kn,g,-44,38)
            # Additional uncertainty allowance for unmapped fasteners on the metal shoulder bracket only.
            bracket=sweep(solid(local(ms[br])),harness,np.zeros(3),-g,-35,50)
            bracket_extra=bracket['lower_bound_mm']-3.
            R=(ms[roll+6].bounds.mean(0)+ms[roll+7].bounds.mean(0))/2
            body=body_sweep(statics,harness,H,M,R,np.array(geometry[i]['axis']),1 if i%2==0 else -1)
            row=dict(leg=i,wire_to_thigh_mm=round(wire.min_gap(attached,2.),3),
                     plugs_to_thigh_mm=round(plugs.min_gap(attached,2.),3),
                     plug_insertion_gap_mm=round(insertion,3),
                     tie_to_servo_and_screws_mm=round(tie.min_gap(hardware_only,CAP),3),
                     tie_carrier_intersection_mm3=round((tie^mounted[0]).volume(),4),
                     shoulder=shoulder,knee=knee_clear,body=body,
                     bracket_gap_with_3mm_extra_mm=round(bracket_extra,3))
            print(profile,i,row,flush=True)
            assert row['wire_to_thigh_mm']>.05 and row['plugs_to_thigh_mm']>.2 and row['tie_carrier_intersection_mm3']<.002,row
            assert insertion>.2
            assert min(shoulder['lower_bound_mm'],knee_clear['lower_bound_mm'],body['lower_bound_mm'],bracket_extra,row['tie_to_servo_and_screws_mm'])>0,row
            result['legs'].append(row)
        report['profiles'][profile]=result
    files=['mechanics/Waveshare_12DOF.step','mechanics/knee_lead.py','mechanics/check_knee_lead.py',
           'mechanics/check_thigh_fit.py','mechanics/check_motion.py','mechanics/thigh.py','lab/src/geometry.json',
           'mechanics/print/ST3215_Thigh_Left.stl','mechanics/print/ST3215_Thigh_Right.stl']
    report['sha256']={file:hashlib.sha256((ROOT/file).read_bytes()).hexdigest() for file in files}
    (ROOT/'checks/knee_lead.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('meshes',nargs='?',type=Path)
    args=parser.parse_args()
    if args.meshes:analyze(read(args.meshes))
    else:
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(['node',str(ROOT/'lab/import-step.cjs'),tmp],check=True)
            analyze(read(Path(tmp)))
