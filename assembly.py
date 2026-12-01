"""Kinematic mock-up for fit checks and an assembly preview. Dimensions in mm."""
from functools import lru_cache
import math
import sys
import json
from pathlib import Path
import numpy as np
from robodog import *
from equipment import equipment, leg_lead

thigh=lru_cache(None)(thigh)
shin=lru_cache(None)(shin)

def axis2(angle):
    a=math.radians(angle)
    return np.array([math.cos(a),0,math.sin(a)]),np.array([math.sin(a),0,-math.cos(a)])

def cylinder(r,z0,z1,x=0,y=0):
    return plate(disk(x,y,r),z0,z1)

@lru_cache(None)
def servo():
    ear=plate(box(-5.9,C-16.3,5.9,C+16.3),0,TAB)
    for v in HOLES:
        ear=ear-cylinder(1.05,-.1,TAB+.1,0,v)
    case=block(-WIDTH/2,WIDTH/2,-OFFSET,LENGTH-OFFSET,-16.4,6.6)
    tower=cylinder(5.8,6.6,10.9)+cylinder(2.9,6.6,9.8,0,6.1)
    return add(ear,case,tower)

@lru_cache(None)
def spindle():
    # Rotating purchased spline shown by its cylindrical envelope, mated to its own horn.
    return cylinder(2.4,10.9,14.3)-cylinder(1.,10.7,14.5)

@lru_cache(None)
def screws():
    # Pilot diameter models the threaded core; major diameter is checked
    # separately, since self-tapping threads deliberately engage the polymer.
    result=[]
    for v in HOLES:
        result.extend([cylinder(PILOT/2,TAB-6,0,0,v),
                       cylinder(.98,0,TAB,0,v),
                       cylinder(1.85,TAB,TAB+1.45,0,v)])
    return add(*result)

@lru_cache(None)
def horn():
    arm=plate(hull(disk(0,0,3.45),disk(0,14.4,2.05)),FLOOR,FLOOR+1.65)
    hub=cylinder(3.45,FLOOR,FLOOR+3.8)
    return (arm+hub)-cylinder(1.05,0,8)-cylinder(2.43,FLOOR+.85,FLOOR+4)

@lru_cache(None)
def center_screw():
    return cylinder(1.95,FLOOR-1.4,FLOOR)+cylinder(.95,FLOOR,FLOOR+5.8)

@lru_cache(None)
def straps():
    # Strap heads on outer face, away from the gear casing.
    pieces=[]
    for v in TIES:
        w=1.20; inside=FLOOR+1.65
        pieces.extend([block(-4.55,4.55,v-w,v+w,inside,inside+.95),
                       block(-4.55,4.55,v-w,v+w,-.95,0),
                       block(4.1,5,v-w,v+w,-.90,inside+.95),
                       block(-5,-4.1,v-w,v+w,-.90,inside+.95),
                       block(2.45,6.5,v-1.7,v+1.7,-2.75,-.55)])
    return add(*pieces)

def leg(a=1,s=1,hip=-20,knee=40):
    # Angles measured from vertically down towards +X. Mirror gait at rear.
    tang,rad=axis2(a*hip)
    kt,kr=axis2(a*(hip+knee))
    out=np.array([0,s,0])
    base=np.array([a*HIP_X,s*HIP_Y,HIP_Z])
    outer=base+out*(HORN_FACE+FLOOR)
    kbase=outer+UPPER*rad
    distal=kbase+out*(HORN_FACE+FLOOR)
    sm=[(0,0,-a*s),(-a,0,0),out]
    tm=[-s*tang,rad,-out]; km=[-s*tang,-rad,out]; lm=[-s*kt,kr,-out]
    for axes in [sm,tm,km,lm]:
        assert np.isclose(np.linalg.det(axes),1), "Parts must be installable by rotation alone"
    return {
        'hip_servo': mx(servo(),sm,base),'hip_spindle':mx(spindle(),sm,base),'hip_mount_screws':mx(screws(),sm,base),
        'thigh':mx(thigh(),tm,outer),'hip_horn':mx(horn(),tm,outer),
        'hip_center':mx(center_screw(),tm,outer),'hip_ties':mx(straps(),tm,outer),
        'knee_servo':mx(servo(),km,kbase),'knee_spindle':mx(spindle(),km,kbase),'knee_mount_screws':mx(screws(),km,kbase),
        'shin':mx(shin(),lm,distal),'knee_horn':mx(horn(),lm,distal),
        'knee_center':mx(center_screw(),lm,distal),'knee_ties':mx(straps(),lm,distal)
    }

def render_inputs(dest):
    dest.mkdir(parents=True,exist_ok=True)
    mesh(body()).export(dest/'body.stl')
    for key,p in equipment().items():mesh(p).export(dest/(key+'.stl'))
    for a in [-1,1]:
        for s in [-1,1]:
            mesh(leg_lead(a,s)).export(dest/f'{a}_{s}_leg_lead.stl')
            for key,sld in leg(a,s).items():
                mesh(sld).export(dest/f'{a}_{s}_{key}.stl')

def export_scene():
    scene=trimesh.Scene()
    palette={'body':[228,152,61],'servo':[53,91,134],'ties':[39,44,49],
             'pcb':[35,114,104],'power_pack':[68,82,95],'regulator':[62,70,76],'cans':[186,193,197],
             'pins':[174,151,88],'shield':[187,191,194],'usb':[185,189,193],'washer':[162,168,175],
             'band':[44,55,62],'header':[49,52,58],'chip':[49,52,58],'faces':[65,70,75],'antenna':[50,89,65],
             'terminal':[72,123,81],'lead':[160,82,62],'horn':[237,233,207],'screws':[154,161,166],'center':[154,161,166]}
    def insert(key,solid):
        m=mesh(solid)
        color=next((v for k,v in palette.items() if k in key),palette['body'])
        m.visual.face_colors=color+[255]
        # GLB uses metres and a vertical Y axis. The floor passes through the feet.
        v=np.asarray(m.vertices)/1000
        m.vertices=np.column_stack([v[:,0],v[:,2]+floor_height/1000,-v[:,1]])
        scene.add_geometry(m,node_name=key,geom_name=key)
    groups={f'{a}_{s}_{key}':solid for a in [-1,1] for s in [-1,1] for key,solid in leg(a,s).items()}
    groups.update(equipment())
    for a in [-1,1]:
        for s in [-1,1]:groups[f'{a}_{s}_leg_lead']=leg_lead(a,s)
    floor_height=-min(p.bounding_box()[2] for p in groups.values())
    insert('body',body())
    for key,p in groups.items():insert(key,p)
    path=ROOT/'FS90_assembly.glb'
    scene.export(path)
    assert len(trimesh.load_scene(path).geometry)==len(groups)+1

if __name__=='__main__':
    export_scene()
    if len(sys.argv)>1:render_inputs(Path(sys.argv[1]))
