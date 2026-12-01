"""Measure occupied extrusion swaths across the transverse screw bores and the side-loaded nut tracks."""
import json
import math
import re
from zipfile import ZipFile
import xml.etree.ElementTree as ET
import numpy as np
from shapely.geometry import LineString, Polygon, Point
from shapely.ops import unary_union
from shapely.affinity import translate
from shapely.strtree import STRtree
from body_frame import REAR,FRONT,FRAME,HEIGHT,SHOULDER,spindle_holes
from fixture import OUT,CHECK

def inspect(name):
    with ZipFile(OUT/f'ST3215_{name}_P1S.3mf') as z:
        it,=ET.fromstring(z.read('3D/3dmodel.model')).findall('.//{*}build/{*}item')
        T=np.array(it.get('transform').split(),float).reshape(4,3)
        assert np.allclose(T[:2,2],0) and np.isclose(T[2,2],1)
        conf=json.loads(z.read('Metadata/project_settings.config'));offset=np.array(conf['extruder_offset'][0].split('x'),float)
    with ZipFile(OUT/f'ST3215_{name}_P1S.gcode.3mf') as z:
        lines=z.read('Metadata/plate_1.gcode').decode().splitlines()
    # Bambu's adopted model transformation may translate Z when the source mesh min Z is not its local origin.
    inverse=np.linalg.inv(T[:2,:2]);width=.42;prev=np.zeros(2);active=False;zpos=None;layer={}
    word=re.compile(r'([XYE])([-+\d.]+)')
    for ln in lines:
        if ln.startswith('; Z_HEIGHT:'):zpos=round(float(ln.split()[-1]),3);active=True
        if ln.startswith('; start printing object'):active=True
        if ln.startswith('; stop printing object'):active=False
        if ln.startswith('; LINE_WIDTH:'):width=float(ln.split()[-1])
        if not ln.startswith(('G0 ','G1 ')):continue
        v={k:float(a) for k,a in word.findall(ln.split(';')[0])}
        end=np.array([v.get('X',prev[0]),v.get('Y',prev[1])])
        if active and zpos is not None and v.get('E',0)>0 and np.linalg.norm(end-prev)>1e-6:
            ends=(np.vstack((prev,end))+offset-T[3,:2])@inverse
            layer.setdefault(zpos,[]).append((LineString(ends),width*.5))
        prev=end
    small=name=='Frame_Test';holes=list(spindle_holes())
    probes=0;nut_samples=0;min_tube=5.;min_nut=5.;roof_hits=0;shoulder_fill=[]
    for zpos,rows in layer.items():
        bearing_layer=zpos in [.4,1.,1.6,35.6,36.2,36.8]
        if not (bearing_layer or 1.7<=zpos<=4.6 or HEIGHT-4.6<=zpos<=HEIGHT-1.4 or 7.7<=zpos<=30.):continue
        paths,radii=zip(*rows);tree=STRtree(paths)
        def clearance(probe):
            idx=tree.query(probe.buffer(1.3))
            return min((paths[j].distance(probe)-radii[j] for j in idx),default=1.)
        for face,side in ([(FRONT,1)] if small else [(REAR,-1),(FRONT,1)]):
            for cy,cz,r in holes:
                if small and cy<0:continue
                # Half-width of a cylindrical gauge at the centre of the layer, nominal M3 or 6 mm centre access.
                gauge=1.5 if r<2 else 3.0;dz=abs(zpos-.1-cz)
                if dz>=gauge:continue
                dy=math.sqrt(gauge*gauge-dz*dz)
                x0,x1=sorted([face+.10*side,face-6.10*side])
                probe=Polygon([(x0,cy-dy),(x1,cy-dy),(x1,cy+dy),(x0,cy+dy)])
                gap=clearance(probe);min_tube=min(min_tube,gap);probes+=1
                assert gap>=-.04,(name,'screw',zpos,cy,cz,gap)
        for x,y in FRAME:
            if small and (x<FRONT-23.5 or y<0):continue
            poly=Polygon([(x+5/math.sqrt(3)*math.sin(i*math.pi/3),y+5/math.sqrt(3)*math.cos(i*math.pi/3)) for i in range(6)])
            if bearing_layer:
                bearing=poly.buffer(-.12).difference(Point(x,y).buffer(1.55))
                idx=tree.query(bearing.buffer(.5))
                material=unary_union([paths[j].buffer(radii[j],quad_segs=8) for j in idx])
                fraction=material.intersection(bearing).area/bearing.area
                assert fraction>.90,(name,'nut shoulder',zpos,x,y,fraction)
                shoulder_fill.append(fraction)
            path=poly.union(translate(poly,yoff=math.copysign(13,y))).convex_hull
            if (2.05<zpos<4.05 or HEIGHT-4.05<zpos<HEIGHT-2.05):
                gap=clearance(path);min_nut=min(min_nut,gap);nut_samples+=1
                assert gap>=-.065,(name,'nut track',zpos,x,y,gap)
            if abs(zpos-4.4)<.01 or abs(zpos-(HEIGHT-SHOULDER+.18))<.05:
                # Next layer closes the slot inside solid material away from the central screw bore.
                probe=LineString([(x,y+math.copysign(4.0,y)),(x,y+math.copysign(6.,y))])
                roof_hits+=int(clearance(probe)<.1)
    assert probes>80 and nut_samples>=32 and roof_hits==(4 if small else 16),(name,probes,nut_samples,roof_hits)
    return dict(name=name,gauge_sections=probes,minimum_screw_gauge_margin_mm=round(min_tube,3),nut_track_sections=nut_samples,
                minimum_nut_track_margin_mm=round(min_nut,3),pocket_roof_sections=roof_hits,
                nut_shoulder_sections=len(shoulder_fill),minimum_modeled_bearing_fill_pct=round(100*min(shoulder_fill),1),
                scope='extrusion centreline and commanded width at sampled layers; excludes real bridge sag and polymer shrinkage')
if __name__=='__main__':
    reports=[inspect(n) for n in ['Frame_Test','Centre_Frame']]
    (CHECK/'frame_layers.json').write_text(json.dumps(reports,indent=2));print(reports)
