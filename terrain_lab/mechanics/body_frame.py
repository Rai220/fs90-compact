"""Printable centre frame and two identical passive-horn end plates, in Waveshare assembly millimetres."""
import json
import math

import manifold3d as mf
import numpy as np
import trimesh
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

from fixture import CHECK, OUT, slice_part
from service_deck import FRAME, circle, mesh, plate

# Outer faces of the four drive horns and two pairs of idle horns in the supplier STEP.
REAR, FRONT = -85.458, 127.458
IDLE_REAR, IDLE_FRONT = -122.708, 164.708
HEIGHT, AXLE_Z = 37.021, 18.5105
WALL, OUTER, INNER = 6., 32., 28.
PASSIVE_THICK = 6.2
NUT_FLATS, NUT_SLOT, SHOULDER = 5.25, 2.4, 1.8

def block(lo, hi):
    return mf.Manifold.cube(np.subtract(hi,lo)).translate(lo)

def yz(profile, start, length):
    # Local planar coordinates (y,z), extruded in the positive CAD X direction.
    return plate(profile,0,length).transform([[0,0,1,start],[1,0,0,0],[0,1,0,0]])

def spindle_holes(centre_radius=3.45):
    for side in [-16.,16.]:
        yield (side, AXLE_Z, centre_radius)
        for j in range(4):
            a=math.radians(-math.copysign(8.,side)+90*j)
            yield (side+7*math.cos(a), AXLE_Z+7*math.sin(a), 1.75)

def upright_hole(y,z,r):
    # Upper flanks run at 45 degrees. The entire circular screw or tool fits below them.
    return unary_union([circle(y,z,r),Polygon([(y-r/math.sqrt(2),z+r/math.sqrt(2)),
           (y,z+r*math.sqrt(2)),(y+r/math.sqrt(2),z+r/math.sqrt(2))])])

def frame_solid():
    solids=[]
    for x in [REAR,FRONT-WALL]:
        face=box(-OUTER,0,OUTER,HEIGHT).difference(box(-6.5,27,6.5,HEIGHT+1))
        for y,z,r in spindle_holes():
            face=face.difference(upright_hole(y,z,r))
        solids.append(yz(face,x,WALL))
    for side in [-1,1]:
        # Continuous side beams. Keep the middle open for the hex key and the cable loom.
        lo,hi=sorted((side*INNER,side*OUTER))
        solids.append(block([REAR,lo,0],[FRONT,hi,HEIGHT]))
    for x,y in FRAME:
        side=np.sign(y)
        # Top and bottom deck seats meet the uninterrupted outer web with printable 45-degree haunches.
        low=[(18.6,0),(31.,0),(31.,16.8),(28.,16.8),(18.6,7.4)]
        high=[(v,HEIGHT-h) for v,h in low]
        profile=unary_union([Polygon([(side*v,h) for v,h in poly]) for poly in [low,high]])
        # Upper and lower supports are disconnected before union with the side rail.
        for part in profile.geoms:solids.append(yz(part,x-3.9,7.8))
    frame=mf.Manifold.batch_boolean(solids,mf.OpType.Add)
    # ISO 4032 M2.5 nuts, inserted along Y; parallel X walls capture opposing flats.
    for x,y in FRAME:
        ya,yb=sorted([y,math.copysign(OUTER+1,y)])
        circum=NUT_FLATS/math.sqrt(3)
        hexagon=Polygon([(x+circum*math.sin(math.pi*j/3),y+circum*math.cos(math.pi*j/3)) for j in range(6)])
        slot=hexagon.union(box(x-NUT_FLATS/2,ya,x+NUT_FLATS/2,yb))
        for z in [SHOULDER,HEIGHT-SHOULDER-NUT_SLOT]:
            frame-=plate(slot,z,NUT_SLOT)
        for z in [-.2,HEIGHT-7.3]:frame-=plate(circle(x,y,1.42),z,7.5)
    return frame

def cap_solid():
    # Flat on both faces so the identical physical part fits the front and rear disc pairs.
    ends=[circle(y,AXLE_Z,12.55) for y in [-16,16]]
    plan=ends[0].union(ends[1]).convex_hull
    for y,z,r in spindle_holes(4.10):plan=plan.difference(circle(y,z,r))
    return plate(plan,0,PASSIVE_THICK)

def frame_meshes():
    result=[('centre frame',print_mesh(frame_solid()),[176,136,84])]
    for name,x in [('front cap',IDLE_FRONT),('rear cap',IDLE_REAR-PASSIVE_THICK)]:
        m=print_mesh(cap_solid())
        # End caps retain the same hole clocking viewed in the single assembly coordinate system.
        t=np.array([[0,0,1,x],[1,0,0,0],[0,1,0,0],[0,0,0,1]],float)
        m.apply_transform(t)
        result.append((name,m,[185,145,90]))
    return result

def screws_and_nuts():
    """Volumes and positions of the fasteners. Head and thread envelopes conservatively bound the steel mass."""
    def screw(origin,axis,radius,head_r,head_h,length):
        shaft=mf.Manifold.cylinder(length,radius,radius,32)
        head=mf.Manifold.cylinder(head_h,head_r,head_r,40).translate([0,0,-head_h])
        m=mesh(shaft+head)
        m.apply_transform(trimesh.geometry.align_vectors([0,0,1],axis))
        m.apply_translation(origin)
        return m
    roll=[];lids=[];nuts=[]
    for side,drive,idle in [(-1,REAR,IDLE_REAR),(1,FRONT,IDLE_FRONT)]:
        for y,z,r in spindle_holes():
            if r>2:continue
            roll.append(screw([drive-side*WALL,y,z],[side,0,0],1.5,2.85,1.65,8))
            roll.append(screw([idle+side*PASSIVE_THICK,y,z],[-side,0,0],1.5,2.85,1.65,8))
    for x,y in FRAME:
        hexagon=Polygon([(x+5/math.sqrt(3)*math.sin(j*math.pi/3),y+5/math.sqrt(3)*math.cos(j*math.pi/3)) for j in range(6)])
        nut=hexagon.difference(circle(x,y,1.05))
        for z in [SHOULDER,HEIGHT-SHOULDER-2]:nuts.append(mesh(plate(nut,z,2)))
        lids.append(screw([x,y,-3.6],[0,0,1],1.25,2.25,2.5,8))
        lids.append(screw([x,y,HEIGHT+3.6],[0,0,-1],1.25,2.25,2.5,8))
    return [(name,trimesh.util.concatenate(parts),[145,150,148]) for name,parts in
            [('roll screws',roll),('deck screws',lids),('deck nuts',nuts)]]

def sample_solid(s):
    corner=s^block([FRONT-23.5,1.,-.2],[FRONT+.2,OUTER+.2,HEIGHT+.2])
    # The cut-off strip duplicates the actual deck thickness and both holes of this corner.
    coupon=box(81.5,20.,100.5,30.)
    for x in [86.,96.]:coupon=coupon.difference(circle(x,25.,1.41))
    tab=block([100.3,28.5,0],[FRONT-23.2,29.7,.6])
    return corner+plate(coupon,0,3.6)+tab

def print_mesh(solid):
    # Co-planar unions can leave triangles with coincident vertices after conversion to STL float32.
    m=mesh(solid.simplify(.0001))
    m.update_faces(m.nondegenerate_faces(height=1e-7))
    m.remove_unreferenced_vertices()
    assert m.is_volume
    return m

def release():
    frame=frame_solid()
    parts=[('Centre_Frame',frame),('Idler_Cap',cap_solid()),('Frame_Test',sample_solid(frame))]
    reports=[]
    for name,solid in parts:
        f=OUT/f'ST3215_{name}.stl';print_mesh(solid).export(f);m=trimesh.load_mesh(f)
        assert m.is_volume and m.is_winding_consistent and m.nondegenerate_faces(height=1e-7).all()
        assert len(m.split(only_watertight=False))==1 and abs(m.bounds[0,2])<1e-5
        if name=='Idler_Cap':
            probes={z:list(spindle_holes(4.10)) for z in [.2,2.2,4.4,5.,6.]}
        else:
            points=[(x,y,1.42) for x,y in FRAME if name=='Centre_Frame' or (x>FRONT-23.5 and y>0)]
            # Two solid lips on either side of the hex slot, at both mounting surfaces.
            probes={z:points for z in [.2,1.6,4.8,6.6,30.4,32.2,35.6,36.8]}
            if name=='Frame_Test':
                for z in [.2,1.6,3.4]:probes[z]=probes.get(z,[])+[(86.,25.,1.41),(96.,25.,1.41)]
        rep=slice_part(f,f'ST3215_{name}_P1S',probes)
        rep.update(name=name,size_mm=m.extents.tolist(),shells=1,physically_fitted=False)
        reports.append(rep)
    (CHECK/'body_frame.json').write_text(json.dumps(reports,indent=2))

if __name__=='__main__':release()
