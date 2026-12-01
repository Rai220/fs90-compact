"""Fit the new frame to the supplier's horn faces, key access, nut loading and the roll-axis sweep."""
import json
import math
from pathlib import Path
import sys
import tempfile
import subprocess

import numpy as np
from shapely.geometry import Polygon
from shapely.affinity import translate
from body_frame import (AXLE_Z,FRAME,FRONT,REAR,HEIGHT,IDLE_FRONT,IDLE_REAR,PASSIVE_THICK,
                        SHOULDER,WALL,frame_meshes,frame_solid,spindle_holes,plate,screws_and_nuts)
from check_motion import solid
from derive import LEGS,ROOT,read
from fixture import CHECK
import manifold3d as mf

def axis_rod(x1,x2,y,z,r):
    return mf.Manifold.cylinder(abs(x2-x1),r,r,40).rotate([0,90,0]).translate([min(x1,x2),y,z])

def clear(a,b,reason):
    volume=(a^b).volume()
    assert volume<.006,(reason,volume)

def check(ms):
    chassis=frame_solid()
    mounts={name:solid(m) for name,m,_ in frame_meshes()}
    bolts={name:solid(m) for name,m,_ in screws_and_nuts()}
    # Correctly oriented nominal 5 x 2 mm nut swept in laterally, ending at its centreline.
    for x,y in FRAME:
        poly=Polygon([(x+5/math.sqrt(3)*math.sin(i*math.pi/3),y+5/math.sqrt(3)*math.cos(i*math.pi/3)) for i in range(6)])
        path=poly.union(translate(poly,yoff=math.copysign(15,y))).convex_hull
        for z in [SHOULDER+.20,HEIGHT-SHOULDER-2.20]:
            clear(plate(path,z,2),chassis,('nut insertion',x,y,z))
    clear(bolts['deck nuts'],chassis,'tightened nuts')
    clear(bolts['deck screws'],chassis,'installed M2.5 screws')
    assert 8-3.6-SHOULDER-2>.55 and 7.3-(8-3.6)>2.8
    assert 5/math.cos(math.pi/6)>5.25 and 7.4-(SHOULDER+2.4)>3
    # Lower the screw and hex key in the unobstructed top opening, then slide axially toward the horn.
    accesses=0
    for face,side in [(FRONT,1),(REAR,-1)]:
        seat=face-side*WALL
        for y,z,r in spindle_holes():
            if r>2:continue
            head_sweep=axis_rod(seat-side*34,seat,y,z,2.85)
            shank_sweep=axis_rod(seat-side*60,seat-side*1.65,y,z,1.24)
            clear(head_sweep,chassis,('screw path',face,y,z));clear(shank_sweep,chassis,'key shank')
            for dz in range(0,45):
                loose=axis_rod(seat-side*35.65,seat-side*34,y,z+dz,2.85)
                loose+=axis_rod(seat-side*34,seat-side*26,y,z+dz,1.50)
                loose+=axis_rod(seat-side*58,seat-side*35.65,y,z+dz,1.24)
                clear(loose,chassis,'top loading')
            # Ordinary 2 mm Allen key: long arm horizontal, 16 mm short arm turns inward by 60 degrees.
            for a in range(0,61):
                handle=mf.Manifold.cylinder(16,1.24,1.24,24).rotate([math.copysign(a,y),0,0]).translate([seat-side*50,y,z])
                clear(handle,chassis,'key handle rotation')
            accesses+=1
    clear(bolts['roll screws'],chassis,'drive screws');clear(bolts['roll screws'],mounts['front cap']+mounts['rear cap'],'cap screws')
    max_error=0.;min_axial=100.;cap_gap=100.;paired_edge=[[],[]]
    for leg,(r,h,k,br,th,pad,shin) in enumerate(LEGS):
        side=1 if leg<2 else -1; y0=16 if leg%2==0 else -16
        drive=FRONT if side==1 else REAR;idle=IDLE_FRONT if side==1 else IDLE_REAR
        cap=mounts['front cap' if side==1 else 'rear cap']
        for j,face,dx,metal,thick in [(r+6,drive,side,2.5,WALL),(r+7,idle,-side,2.2,PASSIVE_THICK)]:
            cut=ms[j].section(plane_normal=[1,0,0],plane_origin=[face+dx,0,0])
            centers=[]
            for contour in cut.discrete:
                coords=contour[:,1:]
                if np.allclose(np.ptp(coords,axis=0),[2.5,2.5],atol=.06):centers.append((coords.min(0)+coords.max(0))/2)
            assert len(centers)==4
            for y,z,rad in spindle_holes():
                if rad>2 or abs(y-y0)>8:continue
                max_error=max(max_error,min(np.linalg.norm(c-[y,z]) for c in centers))
            assert 8-thick>=1.79 and metal-(8-thick)>.39
        origin=np.array([0,y0,AXLE_Z])
        edge=0 if leg%2==0 else 1
        for j in [r,r+1,r+2,br,h+6,h+7]:
            m=ms[j];v=m.vertices
            # The chassis faces point outward. Axial separation survives roll and inserting from outside.
            axial=min(side*(v[:,0]-drive));min_axial=min(min_axial,axial);assert axial>.90,(leg,j,axial)
            bound=np.max(np.linalg.norm(v[:,1:]-origin[1:],axis=1))*math.radians(.5)
            closest=99.;local=solid(m).translate(-origin)
            for angle in range(-15,26):
                a=math.radians(angle*(1 if not edge else -1))
                yy=y0+(v[:,1]-y0)*math.cos(a)-(v[:,2]-AXLE_Z)*math.sin(a)
                paired_edge[edge].append(float(min(yy)-bound if edge==0 else max(yy)+bound))
                if side*idle-np.max(side*v[:,0])>=2.0:continue
                posed=local.rotate([math.degrees(a),0,0]).translate(origin)
                closest=min(closest,posed.min_gap(cap,2.0))
                # Screw tips are 0.4 mm or more behind the outer face of their metal disc.
                clear(posed,bolts['roll screws'],('screw sweep',leg,j,angle))
            if closest!=99.:cap_gap=min(cap_gap,closest-bound)
            for dx in np.arange(0,2.01,.2):clear(solid(m),cap.translate([dx*side,0,0]),'cap approach')
    pair_gap=min(paired_edge[0])-max(paired_edge[1])
    assert max_error<.15 and cap_gap>.35 and pair_gap>0,(max_error,cap_gap,pair_gap)
    result=dict(maximum_hole_centre_error_mm=round(max_error,3),drive_thread_mm=2,idler_thread_mm=1.8,
        drive_tip_reserve_mm=.5,idler_tip_reserve_mm=.4,deck_full_nut_engagement_mm=2,deck_nominal_protrusion_mm=.6,
        roll_interval_deg=[-15,25],pose_spacing_deg=1,cap_sweep_gap_lower_bound_mm=round(cap_gap,3),
        roll_to_frame_axial_min_mm=round(min_axial,3),opposed_roll_assemblies_gap_lower_bound_mm=round(pair_gap,3),
        drive_key_paths=accesses,nut_insertion_paths=16,static_tangential_force_per_M3_N=25,
        force_basis='0.70 Nm divided equally among four screws at a 7 mm radius; no credit for clamp friction',
        physical_fit=False)
    (CHECK/'frame_fit.json').write_text(json.dumps(result,indent=2));print(result)
if __name__=='__main__':
    if len(sys.argv)>1:check(read(Path(sys.argv[1])))
    else:
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(['node',str(ROOT/'lab/import-step.cjs'),tmp],check=True);check(read(Path(tmp)))
