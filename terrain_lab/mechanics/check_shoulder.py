"""Check one printed shoulder in every real assembly frame, with screws and tools.
Usage: check_shoulder.py STEP_mesh_directory (produced by lab/import-step.cjs)."""
import hashlib
import json
import math
import sys
from pathlib import Path
import manifold3d as mf
import numpy as np
import trimesh

from derive import read, LEGS, ROOT, labels
from check_motion import fixed_components, solid
from check_thigh_fit import mesh_hits
from knee_lead import components
from thigh import datum, installed
from fixture import CHECK, OUT
from body_frame import block, frame_meshes
from shoulder import (BRIDGE, RIGHT, OUT_RIGHT, PA_Z, PA_Y, placement, horn_centres,
                      hole_centres, horn_heads, pa_heads)

def union(parts):
    return mf.Manifold.batch_boolean(parts,mf.OpType.Add)

def swept(shape,vector):
    # Convex segment enlarged 0.1 micron transversely to give a valid solid.
    lo=np.minimum(vector,0)-.0001
    hi=np.maximum(vector,0)+.0001
    return shape.minkowski_sum(block(lo,hi))

def bolt_axis(centres):
    angle=math.degrees(math.atan2(centres[0][1],centres[0][0]))
    shift=(45-angle+45)%90-45
    return shift

def insertion_gap(shape,obstacle,vector):
    delta=np.array(vector)/110
    gaps=[shape.translate(i*delta).min_gap(obstacle,2.) for i in range(111)]
    lower=min(gaps)-np.linalg.norm(delta)/2
    assert lower>.05,lower
    return round(lower,3)

def rotated_gap(shape,obstacle,axis,pivot,low,high):
    shape=shape.translate(-pivot);obstacle=obstacle.translate(-pivot)
    radial=[j for j in range(3) if j!=axis]
    radius=np.linalg.norm(shape.to_mesh().vert_properties[:,radial],axis=1).max()
    gaps=[]
    for deg in np.arange(low,high+.01,.5):
        euler=[0.,0.,0.];euler[axis]=deg
        gaps.append(shape.rotate(euler).min_gap(obstacle,4))
    gap=min(gaps)-2*radius*math.sin(math.radians(.25)/2)
    assert gap>.10,(axis,gap)
    return round(float(gap),3)

def check(ms):
    printed=trimesh.load_mesh(OUT/'ST3215_Shoulder.stl')
    saddle=solid(printed)
    heads=union(horn_heads(hole_centres()))
    mounted=saddle+heads+union(pa_heads())
    fixed=fixed_components()
    static=union([solid(m) for m in fixed.values()])
    rails,caps=frame_meshes()[0],frame_meshes()[1:]
    rows=[]
    for i,leg in enumerate(LEGS):
        r,h,k=leg[:3];T=placement(ms,leg);inv=np.linalg.inv(T)
        def local(m):
            m=m.copy();m.apply_transform(inv);return m
        roll=union([solid(local(ms[r+j])) for j in range(6)])
        cover=local(ms[r+2]);cover.vertices=cover.vertices[:,[1,2,0]]
        pa_tools=[]
        for y in [-PA_Y,PA_Y]:
            c=np.array([y,PA_Z])
            for delta in [[0,0],[.65,0],[0,-.65],[-.65,0]]:
                assert abs(max(mesh_hits(cover,c+delta))-(RIGHT-3))<.005
            for delta in [[1.15,0],[-1.15,0],[0,1.15],[0,-1.15]]:
                assert abs(max(mesh_hits(cover,c+delta))-RIGHT)<.005
            # Start each PA from the outside after inserting the case.
            driver=mf.Manifold.cylinder(36,2.2,2.2,40).rotate([0,90,0]).translate([OUT_RIGHT+1.55,y,PA_Z])
            pa_tools.append(driver)
            assert driver.min_gap(saddle,1)>.99 and driver.min_gap(roll,1)>.99
        # Two 5264 plug paths from the case mouth out through the cheek.
        cable_path=block([RIGHT-.05,-9.4,12.6],[OUT_RIGHT+30,9.4,24.])
        port=mounted.min_gap(cable_path,2)
        assert port>.4,port
        # Guides enclose the bare case. Fit the hip disc first, leaving the Allen key entry open.
        for x,y in hole_centres():
            key=mf.Manifold.cylinder(45,1.25,1.25,32).translate([x,y,BRIDGE+.1])
            head_entry=mf.Manifold.cylinder(43,2.85,2.85,40).translate([x,y,BRIDGE+.04])
            assert key.min_gap(saddle,1)>.09 and head_entry.min_gap(saddle,1)>.035
        access=mf.Manifold.cylinder(45,2.75,2.75,48)
        assert access.min_gap(saddle,1)>.70
        assert all(access.min_gap(hd,1)>.9 for hd in horn_heads(hole_centres()))
        assert all(saddle.min_gap(mf.Manifold.cylinder(3.98,1.50,1.50,40).translate([x,y,.01]),1)>.24 for x,y in hole_centres())
        approach=swept(roll,[0,0,55])
        overlap=(approach^(saddle+heads)).volume()
        assert overlap<.005,overlap
        gap=roll.min_gap(heads,2)
        assert gap>.5
        centres=horn_centres(ms,leg,T);index=bolt_axis(centres)
        A=trimesh.transformations.rotation_matrix(math.radians(index),[0,0,1])[:2,:2]
        err=max(min(np.linalg.norm(A@c-p) for p in hole_centres()) for c in centres)
        assert abs(abs(index)-5)<.03 and err<.01
        horn=solid(local(ms[h+6])).rotate([0,0,index])
        assert (saddle^horn).volume()<.002
        # Verify the disk thickness at a thread root and the axial stack at both ends.
        disc=local(ms[h+6]);c=centres[0]
        metal=mesh_hits(disc,c+c/np.linalg.norm(c)*1.7)
        assert abs(metal.max())<.005 and abs(metal.min()+2.5)<.005
        assert 6-BRIDGE==2 and abs(6-(OUT_RIGHT-RIGHT)-2.4)<1e-6
        # Sweep the shoulder and fastener heads about the roll axis relative to the installed chassis.
        origin=sum((ms[r+q].bounds.mean(0) for q in [6,7]))/2
        side=1 if i%2==0 else -1
        world=mounted.transform(T[:3])
        roll_gap=rotated_gap(world,static,0,origin,*sorted((-15*side,25*side)))
        # Chassis is bare when mating the whole leg. Slide from outside in X; add the cap last.
        end=1 if i<2 else -1
        chassis_approach=insertion_gap(world,solid(rails[1]),[end*55,0,0])
        cap=solid(caps[0 if i<2 else 1][1])
        cap_approach=insertion_gap(cap,world,[end*55,0,0])
        thigh_mesh=[m for _,m,_ in installed(ms,i,leg)]+[ms[j+b] for j in [h,k] for b in range(6)]
        H,B=datum(ms,i,leg)
        for _,m,_ in components():
            F=np.eye(4);F[:3,:3]=B;F[:3,3]=H;m.apply_transform(F);thigh_mesh.append(m)
        thigh_body=union([solid(local(m)) for m in thigh_mesh])
        assert all(driver.min_gap(thigh_body,1.)>.99 for driver in pa_tools)
        # Sweep the small shoulder against the complete rigid thigh through a conservative ±50 degrees.
        hip_gap=rotated_gap(mounted,thigh_body,2,np.zeros(3),-50,50)
        rows.append(dict(leg=labels[i],horn_clock_adjustment_deg=round(index,3),horn_registration_error_mm=round(err,4),
                         plug_gauge_clearance_mm=round(port,3),head_to_case_mm=round(gap,3),roll_insertion_overlap_mm3=round(overlap,5),
                         chassis_approach_lower_mm=chassis_approach,cap_approach_lower_mm=cap_approach,chassis_roll_continuous_gap_mm=roll_gap,hip_thigh_continuous_gap_mm=hip_gap))
        print(rows[-1],flush=True)
    report=dict(stl_sha256=hashlib.sha256((OUT/'ST3215_Shoulder.stl').read_bytes()).hexdigest(),legs=rows,
                pa_pilot_depth_mm=3,pa_purchase_mm=2.4,pa_tip_margin_mm=.6,disc_purchase_mm=2,disc_tip_margin_mm=.5,
                spacing_deg=.5,physical_tests=0)
    (CHECK/'shoulder_fit.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':
    check(read(Path(sys.argv[1])))
