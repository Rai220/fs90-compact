"""Single-leg test shoulder for the ST3215. Print axes: X across the roll case,
Y across its narrow sides, Z from the hip horn into the roll case, in mm."""
import json
import math
import manifold3d as mf
import numpy as np
import trimesh
from shapely.geometry import box
from shapely.ops import unary_union

from fixture import OUT, CHECK, slice_part
from service_deck import circle, plate
from body_frame import block, print_mesh, upright_hole, yz

BRIDGE = 4.
LEFT, RIGHT = -17.10, 16.26
OUT_LEFT, OUT_RIGHT = LEFT-3.1, RIGHT+3.6
PA_Z = 8.8193
PA_Y = 10.25
PA_RADIUS = 1.25
CASE_HALF = 12.75
OUT_HALF = 15.75
BOLT_RADIUS = 7.
HORN_RADIUS = 1.75


def horn_holes():
    return unary_union([circle(0,0,3.5),*[circle(x,y,HORN_RADIUS) for x,y in hole_centres()]])


def hole_centres():
    offset=BOLT_RADIUS/math.sqrt(2)
    return [(x*offset,y*offset) for x in [-1,1] for y in [-1,1]]


def design():
    footprint = box(OUT_LEFT,-OUT_HALF,OUT_RIGHT,OUT_HALF).buffer(-1.4).buffer(1.4)
    bridge = plate(footprint.difference(horn_holes()),0,BRIDGE)
    # Leave both plug sockets and their insertion corridor exposed. The two broad
    # walls act as bearing surfaces after the nominal 0.39 mm running clearance.
    rim = footprint.difference(box(LEFT,-CASE_HALF,RIGHT+.5,CASE_HALF))
    # Only the two relieved pads on the connector-side cheek approach its moulded bosses.
    body = bridge+plate(rim,BRIDGE,12.)
    for y in [-PA_Y,PA_Y]:
        body += block([RIGHT,y-2.4,BRIDGE],[RIGHT+.6,y+2.4,12.0])
        body -= yz(upright_hole(y,PA_Z,PA_RADIUS),RIGHT-.2,5.)
    # Side access opens to the top, above the seats.
    body -= block([RIGHT-.2,-9.65,10.85], [OUT_RIGHT+1,9.65,17.])
    body -= block([RIGHT-.2,-OUT_HALF-1,11.95], [OUT_RIGHT+1,OUT_HALF+1,17.])
    return body


def placement(ms, leg):
    r,h=leg[:2]
    def axis(j):
        disc=ms[j+6]
        n=disc.face_normals[disc.area_faces.argmax()].copy()
        sense=ms[j+7].bounds.mean(0)-disc.bounds.mean(0)
        return n if n@sense>0 else -n
    x=axis(r);z=-axis(h);z-=x*(x@z);z/=np.linalg.norm(z)
    y=np.cross(z,x)
    b=np.column_stack([x,y,z])
    v=np.einsum('ij,jk->ik',ms[h+6].vertices,b)
    face=v[:,2].max()
    edge=v[v[:,2]>face-.003]
    origin=(edge.max(0)+edge.min(0))/2;origin[2]=face
    T=np.eye(4);T[:3,:3]=b;T[:3,3]=b@origin
    return T


def pa_heads():
    return [mf.Manifold.cylinder(1.55,2.2,2.2,36).rotate([0,90,0]).translate([OUT_RIGHT,y,PA_Z])
            for y in [-PA_Y, PA_Y]]


def horn_centres(ms,leg,T):
    disc=ms[leg[1]+6].copy();disc.apply_transform(np.linalg.inv(T))
    rings=disc.section(plane_normal=[0,0,1],plane_origin=[0,0,-1]).discrete
    centres=[]
    for ring in rings:
        pts=ring[:,:2]
        if np.max(abs(np.ptp(pts,axis=0)-2.5))<.07:centres.append((pts.min(0)+pts.max(0))/2)
    assert len(centres)==4
    return centres


def horn_heads(centres):
    return [mf.Manifold.cylinder(1.65,2.85,2.85,48).translate([x,y,BRIDGE]) for x,y in centres]


def release():
    part=OUT/'ST3215_Shoulder.stl'
    print_mesh(design()).export(part)
    m=trimesh.load_mesh(part)
    assert m.is_volume and m.is_winding_consistent and m.nondegenerate_faces(height=1e-7).all()
    assert len(m.split(only_watertight=False))==1 and abs(m.bounds[0,2])<1e-5
    # Circular M3 bores keep their full bearing shoulder.
    probes=[(0,0,3.5)]+[(BOLT_RADIUS*math.cos(a),BOLT_RADIUS*math.sin(a),HORN_RADIUS) for a in np.deg2rad([45,135,225,315])]
    rep=slice_part(part,'ST3215_Shoulder_P1S',{z:probes for z in [.2,1.,2.,3.,3.8]})
    rep.update(name='single-leg test shoulder',size_mm=m.extents.tolist(),shells=1,physically_fitted=False)
    (CHECK/'shoulder.json').write_text(json.dumps(rep,indent=2))


if __name__=='__main__':
    release()
