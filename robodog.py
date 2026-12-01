"""FS90-FB compact quadruped. CAD coordinates and STL units are millimetres."""
from pathlib import Path
import json
from geometry import *
ROOT=Path(__file__).resolve().parent
LENGTH,WIDTH,OFFSET=23.2,12.5,6.05
C=LENGTH/2-OFFSET
PITCH=27.; TAB=2.4; THICK=4.8; PILOT=1.55
HIP_X,HIP_Y,HIP_Z=42.,24.,11.
UPPER,LOWER=40.,35.
HORN_FACE=15.2
POCKET=1.8; FLOOR=THICK-POCKET
TIES=(7.,12.); HOLES=(C-PITCH/2,C+PITCH/2)
POSTS=[(-17.78,-14.),(17.78,-14.),(-27.94,2.4),(27.94,2.4)]
BOARD_Z=21.0
BAT_X,BAT_Y=45.,17.
def cut_horn(m):
    seat=hull(disk(0,0,4.35),disk(0,15,2.7))
    m=m-plate(seat,FLOOR,THICK+1)-plate(disk(0,0,2.95),-1,THICK+1)
    for v in TIES:
        m=m-block(-5.45,5.45,v-1.52,v+1.52,FLOOR,THICK+1)
        for x in [-4.55,4.55]:
            m=m-block(x-.85,x+.85,v-1.52,v+1.52,-1,THICK+1)
    return m

def thigh():
    v=UPPER-C
    frame=box(-10.9,v-17.7,9.4,v+17.7).buffer(-2.5).buffer(2.5)
    arm=hull(disk(0,0,7.3),disk(0,15,7.35),box(-5.8,17,4.7,20))
    p=frame.union(arm).difference(box(-WIDTH/2-.45,v-LENGTH/2-.45,13,v+LENGTH/2+.45))
    for h in HOLES:p=p.difference(disk(0,UPPER-h,PILOT/2))
    # Both thin straps for the horn are independent of the knee servo bay.
    p=p.difference(box(-2,17.7,1.4,19.3))
    return cut_horn(plate(p,0,THICK))

def shin():
    shoe=hull(disk(-3.5,LOWER,4.4),disk(3.5,LOWER,4.4))
    link=hull(disk(0,0,7.3),disk(0,14.,7.1),disk(0,LOWER,3.8))
    return cut_horn(plate(link.union(shoe),0,THICK)+plate(shoe,THICK,7.6))

def body():
    # Open top-entry servo rails and one floor. The removable battery slides in from +Y.
    p=box(-53,-24,53,24).buffer(-3).buffer(3)
    p=p.union(box(-9.15,-28.3,9.15,28.3).buffer(-1.3).buffer(1.3))
    for x in (-35,35):
        for y in (-13,13):
            p=p.difference(box(x-6,y-4,x+6,y+4).buffer(-1).buffer(1))
    for y in (-12.,12.):
        for x in (-10.75,10.75):p=p.difference(box(x-1.0,y-3.5,x+1.0,y+3.5))
    # Two exposed tie pairs per side for four-conductor harnesses.
    for x in (-13.4,13.4):
        for y in (-18.1,18.1):p=p.difference(box(x-1.65,y-.85,x+1.65,y+.85))
    for y in [-16.]:
        p=p.difference(box(-7,y-1.5,7,y+1.5))
    deck=plate(p,0,2.4)
    # Low end and side lips position the 2S pouch, straps take the tensile load.
    for y in [-27.9,27.9]:
        deck+=block(-5,5,y-.7,y+.7,2.25,4.4)
    for x in [-9.65,9.65]:
        deck+=block(x-.65,x+.65,-6,6,2.25,4.4)
    rail=box(-53,0,53,20).buffer(-1.6).buffer(1.6)
    rail=rail.difference(box(-21.5,4.0,21.5,24)).difference(box(-9.05,2.35,9.05,24))
    for a in [-1,1]:
        center=a*(HIP_X-C)
        rail=rail.difference(box(center-LENGTH/2-.45,HIP_Z-WIDTH/2-.45,center+LENGTH/2+.45,24))
        for h in HOLES:rail=rail.difference(disk(a*(HIP_X-h),HIP_Z,PILOT/2))
    for s in [-1,1]:
        deck+=mx(plate(rail,HIP_Y-THICK,HIP_Y),[(1,0,0),(0,0,1),(0,s,0)])
    for x,y in POSTS:
        # Conical foot improves bending resistance, top fastens perfboard.
        deck+=mf.Manifold.cylinder(4,4.05,2.65,36).translate((x,y,2.15))
        deck+=plate(disk(x,y,2.9),5.9,BOARD_Z)-plate(disk(x,y,PILOT/2),BOARD_Z-5.7,BOARD_Z+1)
    # Single corner fixing for each downward ToF; an insulating foam pad stops rotation.
    for a in [-1,1]:
        x=a*48.7;y=3.8*a
        deck+=plate(disk(x,y,3.1),2.2,6)
        deck-=plate(disk(x,y,PILOT/2),-1,5.25)
        deck-=block(a*39-2,a*39+2,-3,3,-1,2.7)
    return deck

def parts():
    b=body()
    return {'body':b,'thigh':thigh(),'shin':shin(),'corner':b^block(-54,-20,8,25,-1,21)}

def export():
    for name,solid in parts().items():
        f=ROOT/'stl'/f'{name}.stl';mesh(solid).export(f)
        m=trimesh.load_mesh(f)
        assert m.is_watertight and m.is_winding_consistent and m.body_count==1 and m.volume>0
        assert m.nondegenerate_faces(height=1e-7).all() and abs(m.bounds[0,2])<1e-5
        rep=dict(size_mm=m.extents.round(2).tolist(),solid_cm3=m.volume/1000,triangles=len(m.faces),
                 shells=m.body_count,watertight=True,consistent_normals=True,min_z_mm=float(m.bounds[0,2]))
        (ROOT/'checks'/f'{name}_mesh.json').write_text(json.dumps(rep,indent=2))
if __name__=='__main__':export()
