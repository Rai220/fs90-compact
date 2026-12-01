"""Belly deck and inclined laser carrier. CAD coordinates in mm, +X towards the nose."""
import json
import math
import numpy as np
import trimesh
from shapely.geometry import box,Polygon
from service_deck import circle,plate,mesh,FRAME
from fixture import OUT,CHECK,slice_part
BELLY=3.6
MTF=(-9.,0.);MICO=[(MTF[0]+x,y) for x in [-12.15,12.15] for y in [-6.,6.]]
DOWN=(21.,0.)
DIRECT=[(DOWN[0]+3.3,y) for y in [-6.4,6.4]]
# The nose module is a side-printed beam that mounts above the upper plate on two posts.
NOSE_HOLES=[(120.,-7.),(120.,7.)]
C=math.cos(math.radians(35));S=math.sin(math.radians(35))
def belly():
    p=box(-87,-27,129,27).buffer(-2).buffer(2)
    for x,y in FRAME:p=p.difference(circle(x,y,1.41))
    window=box(MTF[0]-15,-9,MTF[0]+15,9)
    for x,y in MICO:window=window.difference(circle(x,y,3.25))
    p=p.difference(window)
    for x,y in MICO:p=p.difference(circle(x,y,1.15))
    p=p.difference(box(13.4,-9.3,17.7,9.3))
    for x in [-48.,52.,82.]:
        for y in [-19.,19.]:p=p.difference(box(x-2,y-1,x+2,y+1))
    s=plate(p,0,BELLY)
    for x,y in DIRECT:
        s+=plate(circle(x,y,3),BELLY,3)
        s-=plate(circle(x,y,.83),-.1,5.65)
    return mesh(s)
def nose():
    # Print coords u=CAD X, v=height above the post seats, w=CAD left + 12.
    # The flat left/right side is used as the build face and the threaded insert pilots run horizontally.
    profile=Polygon([(112,0),(129,0),(162,4),(167,12-3*S/C),(182,12+12*S/C),(178,26),(161,15),(126,4),(112,4)])
    s=plate(profile,0,24)
    # Form the optical PCB support face parallel to (cos35, sin35) in the X/height section.
    # The polygon edge through (170,12) has outward normal (+sin35,-cos35).
    ux,uz=174.5,12+(174.5-170)*S/C
    # Coordinates for the two mounting screws measured on the Pololu drawing from the sensor centre.
    sx,sz=ux+3.3*C,uz+3.3*S
    import manifold3d as mf
    def bore(start,axis,r,length):
        z=np.asarray(axis,float);z/=np.linalg.norm(z);a=np.array([0.,0.,1.]) if abs(z[2])<.5 else np.array([1.,0.,0.])
        x=np.cross(a,z);x/=np.linalg.norm(x);y=np.cross(z,x)
        return mf.Manifold.cylinder(length,r,r,48).transform(np.column_stack((x,y,z,start)))
    for w in [5.,19.]:
        s-=bore([120,-.1,w],[0,1,0],1.15,4.3)
    for w in [5.6,18.4]:
        s-=bore([sx+.15*S,sz-.15*C,w],[-S,C,0],.83,4.65)
    return mesh(s)
def hardware():
    out=[]
    # The belly top meets the lower frame at CAD Z=0.
    bottom=belly();bottom.apply_translation([0,0,-BELLY]);out.append(('sensor deck',bottom,[146,123,87]))
    part=nose()
    postsZ=37.021+3.6+6
    # Mapping u,v,w -> x,y,z; print frame's normal becomes CAD +Y.
    part.vertices=np.column_stack((part.vertices[:,0],part.vertices[:,2]-12,postsZ+part.vertices[:,1]))
    part.invert();out.append(('range carrier',part,[193,149,84]))
    def board(label,dx,dy,dz,origin,tilt,color):
        m=trimesh.creation.box(extents=[dx,dy,dz])
        m.apply_transform(trimesh.transformations.rotation_matrix(-tilt,[0,1,0]));m.apply_translation(origin);out.append((label,m,color))
    # Planes of the sensing faces; the lens cover adds 1.2 mm on top of the 1.02 mm carrier.
    board('down ToF',12.7,17.8,1.02,[20.45,0,-4.11],0,[59,106,83])
    board('flow PCB',29.3,17,1.5,[-9,0,.75],0,[54,85,76])
    for x in [-14.4,-3.6]:
        m=trimesh.creation.cylinder(4.4,12,32);m.apply_translation([x,0,-6]);out.append(('flow optics',m,[72,69,61]))
    xx=174.5;zz=postsZ+12+(xx-170)*S/C
    board('preview ToF',12.7,17.8,1.02,[xx-.55*C+.51*S,0,zz-.55*S-.51*C],math.radians(35),[61,111,84])
    # Body origin from the STEP. Both laser beams lie in the sagittal plane.
    return out,dict(front_cad_mm=[xx+2.22*S,0,zz-2.22*C],down_cad_mm=[21.,0,-5.82])
def release():
    base=belly();part=nose();reports=[]
    for name,m in [('Sensor_Deck',base),('Range_Carrier',part)]:
        f=OUT/('ST3215_'+name+'.stl');m.export(f);v=trimesh.load_mesh(f)
        assert v.is_watertight and v.is_winding_consistent and v.volume>0 and len(v.split(only_watertight=False))==1
        assert v.nondegenerate_faces(height=1e-7).all() and abs(v.bounds[0,2])<1e-4
        if name=='Sensor_Deck':
            test=[(x,y,1.41) for x,y in FRAME]+[(x,y,1.15) for x,y in MICO]+[(x,y,.83) for x,y in DIRECT]+[(15.55,0,2.15)]
            levels={z:test for z in [.2,1.6,3.4]};levels[5.0]=[(x,y,.83) for x,y in DIRECT]
        else:
            # Horizontal bores, three slices through each axis. Radius in 2D decreases off centre.
            levels={}
            for w in [5.,19.]:
                for dz in [-.4,0,.4]:levels[round(w+dz,1)]=[(120.,2.,math.sqrt(1.15**2-dz**2))]
            for w in [5.6,18.4]:
                for dz in [-.2,0,.2]:
                    x=174.5+3.3*C-1.8*S;z=12+4.5*S/C+3.3*S+1.8*C
                    levels.setdefault(round(w+dz,1),[]).append((x,z,math.sqrt(.83**2-dz**2)))
        rep=slice_part(f,'ST3215_'+name+'_P1S',levels)
        rep.update(size_mm=v.extents.tolist(),watertight=True,physical_fit_verified=False)
        reports.append(rep)
    (CHECK/'sensor_mounts.json').write_text(json.dumps(reports,indent=2))
if __name__=='__main__':release()
