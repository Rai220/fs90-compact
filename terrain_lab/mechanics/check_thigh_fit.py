"""Check the printed thigh with the vendor servo cases and the neighbouring moving joints, in mm."""
import json
import sys
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh
from shapely.geometry import box

from derive import LEGS, ROOT, read
from fixture import CHECK, OUT, shin_mesh, TOE
from thigh import END, THICK, datum, installed, face_frame, print_to_leg
from check_motion import solid
from service_deck import plate


def mesh_hits(mesh, xy):
    """Intersections of a line parallel to local Z with the triangles of a servo cover."""
    a, b, c = mesh.triangles.transpose(1, 0, 2)
    cross = lambda p, q: p[:, 0]*q[:, 1] - p[:, 1]*q[:, 0]
    p, q, v = (b-a)[:, :2], (c-a)[:, :2], xy-a[:, :2]
    det = cross(p, q)
    valid = abs(det) > 1e-8
    u = cross(v[valid], q[valid])/det[valid]
    w = cross(p[valid], v[valid])/det[valid]
    inside = (u >= -1e-7) & (w >= -1e-7) & (u+w <= 1.0000001)
    return (a[valid, 2] + u*(b-a)[valid, 2] + w*(c-a)[valid, 2])[inside]


def moving_parts(ms, leg, geo, H, M, local):
    roll, hip, knee, shoulder = leg[:4]
    union = lambda parts: mf.Manifold.batch_boolean(parts, mf.OpType.Add)
    K = sum(ms[knee+j].bounds.mean(0) for j in [6,7])/2
    kn = M.T@(K-H)
    face = (local(ms[knee+6]).vertices[:,2]-kn[2]).max()
    direction = np.array(geo['toe'])@M
    direction[2]=0
    direction/=np.linalg.norm(direction)
    basis=np.column_stack([direction,np.cross([0,0,1],direction),[0,0,1]])
    at_shin=np.column_stack([basis,kn+[0,0,face]])
    heads=[mf.Manifold.cylinder(3,2.75,2.75,32).translate([x,y,4]) for x,y in [(7,0),(-7,0),(0,7),(0,-7)]]
    rubber=trimesh.creation.torus(major_radius=6.1,minor_radius=1,major_sections=48,minor_sections=16)
    moving_shin=union([solid(shin_mesh()),solid(rubber).translate([TOE,0,4.86]),*heads]).transform(at_shin)
    moving_hip=union([solid(local(ms[j])) for j in [roll,roll+1,roll+2,shoulder,hip+6,hip+7]])
    moving_knee=union([moving_shin,solid(local(ms[knee+6])),solid(local(ms[knee+7]))])
    return moving_hip, moving_knee, kn


def check(ms):
    geo = json.loads((ROOT/'lab/src/geometry.json').read_text())['legs']
    rows = []
    for i, leg in enumerate(LEGS):
        roll, hip, knee, shoulder, _, _, _ = leg
        H, M = datum(ms, i, leg)
        xform = np.eye(4)
        xform[:3, :3] = M.T
        xform[:3, 3] = -M.T@H
        def local(mesh):
            result = mesh.copy()
            result.apply_transform(xform)
            return result
        def union(meshes):
            return mf.Manifold.batch_boolean(meshes, mf.OpType.Add)
        carrier, screws = [solid(local(m)) for _,m,_ in installed(ms,i,leg)]
        hand = 1 if i%2==0 else -1
        printed = trimesh.load_mesh(OUT/('ST3215_Thigh_Left.stl' if hand==1 else 'ST3215_Thigh_Right.stl'))
        printed.apply_transform(print_to_leg(hand))
        from_file = solid(printed)
        mismatch = (from_file-carrier).volume()+(carrier-from_file).volume()
        assert abs(mismatch)<.1,mismatch
        assembly = carrier+screws
        moving_hip, moving_knee, kn = moving_parts(ms, leg, geo[i], H, M, local)
        # A distance bound between samples uses the maximum radius of the rotating object.
        def sweep(shape,origin,low,high):
            shift=shape.translate(-origin)
            v=shift.to_mesh().vert_properties[:,:2]
            radius=float(np.linalg.norm(v,axis=1).max())
            tested=[(shift.rotate([0,0,float(a)]).translate(origin)).min_gap(assembly,5.)
                    for a in np.arange(low,high+.01,.25)]
            worst=min(tested)
            return dict(sampled_mm=round(worst,3),continuous_lower_bound_mm=round(worst-radius*np.deg2rad(.125),3),
                        closest_deg=low+.25*int(np.argmin(tested)))
        # Determine sign in local coordinates for the knee relative to the thigh, and for the shoulder relative to the thigh.
        g_sign=np.sign(M[:,2]@np.array(geo[i]['axis']))*np.sign(np.linalg.det(M))
        angles=lambda a,b,sgn:sorted([int(a*sgn),int(b*sgn)])
        hip_gap=sweep(moving_hip,np.zeros(3),*angles(-35,50,-g_sign))
        knee_gap=sweep(moving_knee,kn,*angles(-44,38,g_sign))
        result=dict(leg=i,stl_difference_mm3=round(mismatch,4),hip=hip_gap,knee=knee_gap,mounts=[])
        cases={j:union([solid(local(ms[j+offset])) for offset in range(3)]) for j in [hip,knee]}
        for motor, other, e in zip([hip,knee],[knee,hip],END):
            put, points = face_frame(e)
            seat, sign = e[2:]
            cover=local(ms[motor+2])
            case=cases[motor]
            for x,t in points:
                xy=np.array([x,t])
                depth=lambda v:float(seat*sign-max(mesh_hits(cover,xy+v)*sign))
                assert all(abs(depth(v)-3)<.03 for v in ([0,0],[.68,0],[-.68,0],[0,.68],[0,-.68]))
                assert all(abs(depth(v))<.04 for v in ([1.25,0],[-1.25,0],[0,1.25],[0,-1.25])),[(v,depth(v)) for v in ([1.25,0],[-1.25,0],[0,1.25],[0,-1.25])]
                # Driver shaft follows the PA head from the accessible side, before attaching the shoulder and shin.
                driver=mf.Manifold.cylinder(35,2.2,2.2,32).translate([x,t,min(seat+sign*(THICK+1.45),seat+sign*(THICK+36.45))])
                assert driver.min_gap(carrier,1.)>.9 and driver.min_gap(case,1.)>.9 and driver.min_gap(cases[other],1.)>.9
            # Sweep the entire extruded carrier across the stationary case along its insertion direction.
            # First contact at the seating pads is intended; at 0.05 mm from the seated pose there must be clearance.
            case_path=case.minkowski_sum(mf.Manifold.cube([.002,.002,42]).translate([-.001,-.001,-42.05 if sign>0 else .05]))
            assert (case_path^carrier).volume()<.005 and case_path.min_gap(cases[other],1.)>.9
            assert (case^carrier).volume()<.01
            plug=put(box(3.,-9.4,11.,9.4))
            plug_sweep=plate(plug,min(seat,seat+sign*26),26.)
            plug_gap=assembly.min_gap(plug_sweep,1.)
            assert plug_gap>.4,plug_gap
            result['mounts'].append(dict(pilots=4,blind_depth_mm=3.,purchase_mm=6-THICK,tip_margin_mm=round(3-(6-THICK),2),
                                          case_insertion_mm=42,assumed_connector_path_clearance_mm=round(plug_gap,3)))
        rows.append(result)
        print(result,flush=True)
    for r in rows:
        assert min(r[k]['continuous_lower_bound_mm'] for k in ['hip','knee'])>0,r
    (CHECK/'thigh_fit.json').write_text(json.dumps(rows,indent=2))


if __name__=='__main__':
    check(read(Path(sys.argv[1])))
