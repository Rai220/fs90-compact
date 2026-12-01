"""Replacement upper cover, battery guides and a plug-in controller carrier. Coordinates match Waveshare STEP, mm."""
from pathlib import Path
import json
import numpy as np
import trimesh
import manifold3d as mf
from shapely.geometry import Point,box,Polygon
from shapely.geometry.polygon import orient
from fixture import OUT,CHECK,slice_part
THICK=3.6
DECK_Z=37.021
PACK_X=-34.
PACK_MAX=(65.,32.,25.)
POCKET=(67.,34.)
FRAME=[(x,y) for x in [-80.,-70.,112.,122.] for y in [-22.5,22.5]]
BANDS=[(x,y) for x in [-52.,-16.] for y in [-18.7,18.7]]
LOOM=[(x,y) for x in [-58.,2.,84.] for y in [-22.5,22.5]]
POSTS=[(x,y) for x in [18.,74.] for y in [-17.,17.]]
def circle(x,y,r):return Point(x,y).buffer(r,quad_segs=24)
def plate(poly,z,h):
    p=orient(poly,1);return mf.CrossSection([np.asarray(r.coords)[:-1] for r in [p.exterior,*p.interiors]]).extrude(h).translate((0,0,z))
def mesh(s):
    assert s.status()==mf.Error.NoError
    r=s.to_mesh();return trimesh.Trimesh(r.vert_properties[:,:3],r.tri_verts)
def make():
    p=box(-88.5,-27,130.5,27).buffer(-2).buffer(2)
    for x,y in FRAME:p=p.difference(circle(x,y,1.41))
    for x,y in BANDS:p=p.difference(box(x-5.8,y-1.5,x+5.8,y+1.5))
    for x,y in LOOM:p=p.difference(box(x-2.3,y-.95,x+2.3,y+.95))
    for x,r in [(98.7,6),(115,4)]:p=p.difference(circle(x,0,r))
    s=plate(p,0,THICK)
    # Rounded uprights leave the centre of each end open for the leads.
    for x,y,w,h,height in guides():
        outline=box(x-w/2,y-h/2,x+w/2,y+h/2).buffer(-.55,join_style='mitre').buffer(.55)
        s+=plate(outline,THICK,height)
    for x,y in POSTS:
        s+=plate(circle(x,y,3.6),THICK,7)
        s-=plate(circle(x,y,.83),THICK+.2,7.5)
    for y in [-7.,7.]:
        s+=plate(circle(120,y,3.3),THICK,6)
        s-=plate(circle(120,y,.83),THICK+.4,6.0)
    return mesh(s)
def guides():
    for side in (-1,1):
        for y in (-10.,10.):
            yield PACK_X+side*(POCKET[0]/2+1.2),y,2.4,8.,5.
        yield PACK_X,side*(POCKET[1]/2+1.1),16.,2.2,4.
def payloads():
    out=[]
    def rect(name,lo,hi,color):
        m=trimesh.creation.box(extents=np.subtract(hi,lo));m.apply_translation(np.add(hi,lo)/2);out.append((name,m,color))
    z=DECK_Z
    d=make();d.apply_translation([0,0,z]);out.append(('deck',d,[199,153,86]))
    rect('battery',[-64,-15,z+THICK+.7],[-4,15,z+THICK+23.7],[73,92,85])
    for x in [-52,-16]:
        rect('battery strap',[x-5,-15.5,z+THICK+23.7],[x+5,15.5,z+THICK+24.7],[44,49,46])
        for y in [-15.5,15.]:rect('battery strap side',[x-5,y,z+THICK],[x+5,y+.5,z+THICK+23.7],[44,49,46])
    pcb=z+THICK+7
    p=box(14,-20,78,20)
    for x,y in POSTS:p=p.difference(circle(x,y,1.15))
    out.append(('FR4 carrier',mesh(plate(p,pcb,1.6)),[53,104,85]))
    rect('ESP32', [22,-13.97,pcb+10],[70.26,13.97,pcb+11.6],[43,85,72])
    rect('ESP shield',[26,-8,pcb+11.6],[44,8,pcb+14.2],[165,173,170])
    for y in [-12.7,12.7]:rect('socket',[22.3,y-1.3,pcb+1.6],[69.8,y+1.3,pcb+10],[44,49,46])
    return out
def release():
    OUT.mkdir(exist_ok=True);file=OUT/'ST3215_Service_Deck.stl';make().export(file)
    m=trimesh.load_mesh(file)
    assert m.is_watertight and m.is_winding_consistent and m.volume>0 and m.nondegenerate_faces(height=1e-7).all()
    assert len(m.split(only_watertight=False))==1 and np.allclose(m.extents,[219,54,10.6],atol=.01)
    assert abs(m.bounds[0,2])<1e-5
    # M2.5x8 crosses the cover, 1.8 mm shoulder and captive 2 mm nut of the printed frame.
    assert abs(8-THICK-1.8-2-.6)<1e-6
    # PT 2.0x8 lens head (under-head length), 1.6 mm FR4 then 6.4 mm pilot. 0.4 mm clearance remains beneath the point.
    pilot=7-.2;engagement=8-1.6
    assert pilot-engagement>.35
    for x,y in FRAME:
        assert all(Point(x,y).distance(Point(px,py))>9 for px,py in POSTS)
    probes=[(x,y,1.41) for x,y in FRAME]+[(x,y,1.5) for x,y in BANDS]+[(x,y,.95) for x,y in LOOM]+[(98.7,0,6),(115,0,4)]
    levels={.2:probes,1.8:probes,3.4:probes,5.0:[(x,y,.83) for x,y in POSTS],8.0:[(x,y,.83) for x,y in POSTS],10.4:[(x,y,.83) for x,y in POSTS]}
    for z in [5.0,8.0]:levels[z].extend([(120.,y,.83) for y in [-7.,7.]])
    report=slice_part(file,'ST3215_Service_Deck_P1S',levels)
    report.update(shells=1,size_mm=m.extents.tolist(),nominal_battery_space_mm=POCKET,max_pack_mm=PACK_MAX,motor_frame_holes=FRAME,physical_fit_verified=False)
    (CHECK/'service_deck.json').write_text(json.dumps(report,indent=2))
if __name__=='__main__':release()
