"""One printed thigh carries both servos by the four accessory pilots on each connector-side cover."""
import json

import manifold3d as mf
import numpy as np
import trimesh
from shapely.geometry import box
from shapely.ops import unary_union
from shapely.affinity import affine_transform

from service_deck import circle, plate
from body_frame import print_mesh, upright_hole
from fixture import OUT, CHECK, slice_part

# Coordinates in the common leg plane: x hip-to-knee, t across the link, n toward the knee drive horn.
# Each row gives the midpoints of the near and far 20.5 mm pilot pairs on the *connector* side.
END=[((8.183,-1.5315),(32.204,-6.090),16.2696,1),
     ((93.971,-2.753),(70.889,-10.816),-15.7304,-1)]
BASE=-24.6; TOP=4.; BRIDGE=(43.,57.)
THICK=3.6; RELIEF=1.0; HOLE=1.20

def face_frame(end):
    near,far,_,_=end;origin=np.array(near);u=np.array(far)-origin;length=np.linalg.norm(u);u/=length
    v=np.array([-u[1],u[0]])
    def put(poly):
        return affine_transform(poly,[u[0],v[0],u[1],v[1],*origin])
    points=[origin+d*u+s*10.25*v for d in [0,length] for s in [-1,1]]
    return put,points

def bridge_plan():
    # Print-plane cross section (x,-n). The through opening is vertical throughout the print.
    a,b=BRIDGE
    return box(a,-18.1,b,17.6).difference(box(a+3.2,-13.8,b-3.2,13.3).buffer(-1).buffer(1))

def print_to_leg(side):
    return np.array([[side,0,0,0],[0,0,1,BASE],[0,-1,0,0],[0,0,0,1.]],float)

def leg_to_print(s,side):
    T=np.linalg.inv(print_to_leg(side))
    return s.transform(T[:3])

def design():
    body=plate(bridge_plan(),0,TOP-BASE).transform(print_to_leg(1)[:3])
    for idx,end in enumerate(END):
        seat,sign=end[2:];put,points=face_frame(end)
        # Both screw rows, plus a supported shoulder around the unused passive shaft.
        outline=put(box(-3.5,-14.7,29.,14.7).buffer(-2).buffer(2))
        # Flat feet below the two servo covers join the centre tube directly on the print bed.
        x0,x1=((1.,57.) if idx==0 else (43.,101.))
        base=box(x0,BASE,x1,BASE+4.0)
        shaft_x=0 if idx==0 else 101.83
        guard=circle(shaft_x,0,16.8)
        face=unary_union([outline,base,guard,box(BRIDGE[0],BASE,BRIDGE[1],TOP)]).convex_hull.intersection(box(-30,BASE,130,30))
        face=face.difference(upright_hole(shaft_x,0,11.9))
        # Extend access through the two 5264-3P headers along the servo connector normal.
        window=put(box(2.35,-10.15,22.35,10.15))
        face=face.difference(window)
        # The relieved surface sits 1 mm above the four molded seats; pads alone touch the housing.
        z=min(seat+sign*RELIEF,seat+sign*THICK)
        sidewall=plate(face,z,THICK-RELIEF)
        for x,t in points:
            sidewall+=plate(circle(x,t,2.45),min(seat,seat+sign*(RELIEF+.05)),RELIEF+.05)
            cut=upright_hole(x,t,HOLE)
            sidewall-=plate(cut,min(seat,seat+sign*THICK)-.05,THICK+.1)
        body+=sidewall
    return body

def datum(ms,i,leg):
    r,h,k,br,th,_,_=leg
    center=lambda j:ms[j].bounds.mean(0)
    H=(center(h+6)+center(h+7))/2;K=(center(k+6)+center(k+7))/2
    cheek=ms[th[0]];z=cheek.face_normals[np.argmax(cheek.area_faces)].copy()
    if np.dot(z,center(k+6)-center(k+7))<0:z=-z
    x=K-H-z*np.dot(K-H,z);x/=np.linalg.norm(x)
    y=np.cross(z,x)*(1 if i%2==0 else -1)
    return H,np.column_stack([x,y,z])

def installed(ms,i,leg):
    H,M=datum(ms,i,leg)
    thigh=print_mesh(design());screws=[]
    for e in END:
        _,points=face_frame(e);seat,sign=e[2:]
        for x,t in points:
            top=seat+sign*THICK
            head=mf.Manifold.cylinder(1.45,1.95,1.95,32)
            shank=mf.Manifold.cylinder(5.45,.95,.95,24).translate([0,0,-5.45])
            point=mf.Manifold.cylinder(.55,.12,.95,24).translate([0,0,-6])
            screw=print_mesh(head+shank+point)
            T=np.diag([1.,1.,float(sign),1.]);T[:3,3]=[x,t,top];screw.apply_transform(T)
            screws.append(screw)
    bolts=trimesh.util.concatenate(screws)
    T=np.eye(4);T[:3,:3]=M;T[:3,3]=H
    thigh.apply_transform(T);bolts.apply_transform(T)
    return [('thigh carrier',thigh,[193,148,83]),('thigh screws',bolts,[143,149,147])]

def release():
    s=design();reports=[]
    for side,name in [(1,'Thigh_Left'),(-1,'Thigh_Right')]:
        file=OUT/f'ST3215_{name}.stl';m=print_mesh(leg_to_print(s,side));m.export(file)
        m=trimesh.load_mesh(file)
        assert m.is_volume and m.is_winding_consistent and m.nondegenerate_faces(height=1e-7).all()
        assert len(m.split(only_watertight=False))==1 and abs(m.bounds[0,2])<1e-5
        mid=sum(BRIDGE)/2*side
        # Narrowest part of the central opening (along print X) is 7.6 mm.
        report=slice_part(file,f'ST3215_{name}_P1S',{z:[(mid,0,3.8)] for z in [.2,1.8,10.,20.,28.4]},support=True)
        report.update(name=name,side=side,size_mm=m.extents.tolist(),physically_fitted=False)
        reports.append(report)
    (CHECK/'thigh.json').write_text(json.dumps(reports,indent=2))

if __name__=='__main__':release()
