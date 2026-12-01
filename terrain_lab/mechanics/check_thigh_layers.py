"""Probe the eight transverse PA screw gauges and the connector windows in both sliced prints."""
import json
import math
import re
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
from shapely.geometry import box, LineString
from shapely.strtree import STRtree

from fixture import CHECK, OUT
from thigh import BASE, END, THICK, face_frame


def extrusion_layers(name):
    path = OUT/f'ST3215_{name}_P1S.3mf'
    with ZipFile(path) as f:
        it, = ET.fromstring(f.read('3D/3dmodel.model')).findall('.//{*}build/{*}item')
        transform = np.array(it.get('transform').split(),float).reshape(4,3)
        conf = json.loads(f.read('Metadata/project_settings.config'))
        off = np.array(conf['extruder_offset'][0].split('x'),float)
    with ZipFile(path.with_suffix('.gcode.3mf')) as f:
        lines = f.read('Metadata/plate_1.gcode').decode().splitlines()
    word = re.compile(r'([XYE])([-+\d.]+)')
    previous = np.zeros(2)
    matrix = np.linalg.inv(transform[:2,:2])
    role, z = '', None
    layers = {}
    support_e = part_e = 0.
    width = .42
    for ln in lines:
        if ln.startswith('; Z_HEIGHT:'):
            z = float(ln.split()[-1])
        if ln.startswith('; FEATURE:'):
            role = ln.split(': ',1)[1]
        if ln.startswith('; LINE_WIDTH:'):
            width = float(ln.split()[-1])
        if not ln.startswith(('G0 ','G1 ')):
            continue
        args = dict((k,float(q)) for k,q in word.findall(ln.partition(';')[0]))
        end = np.array([args.get('X',previous[0]),args.get('Y',previous[1])])
        if z is not None and role and role!='Custom' and args.get('E',0)>0 and np.linalg.norm(end-previous)>1e-6:
            ends = (np.vstack((previous,end))+off-transform[3,:2])@matrix
            support = role.startswith('Support')
            layers.setdefault(z,[]).append((LineString(ends),width/2,support))
            if support: support_e+=args['E']
            else: part_e+=args['E']
        previous=end
    factor = math.pi*(float(conf['filament_diameter'][0])/2)**2*float(conf['filament_density'][0])/1000
    total = json.loads((CHECK/(path.stem+'_slice.json')).read_text())['sliced_plates'][0]['filaments'][0]['main_used_g']
    assert abs(total-(support_e+part_e)*factor)<.12
    return layers, part_e*factor, support_e*factor


def inspect(name, hand):
    layers,part_mass,support_mass=extrusion_layers(name)
    windows = holes = 0
    support_hits = dict(screw=0,connector=0,tie=0)
    tie_layers=0
    min_gap = 2.
    for z, rows in layers.items():
        paths, widths, supports = zip(*rows)
        tree=STRtree(paths)
        t=BASE+z-.1
        # Straight insertion of a 2.5 x 0.85 mm zip-tie tail through the centre bridge.
        if BASE<t<4.:
            x=hand*51.5
            gauge=box(x-.425,-1.25,x+.425,1.25)
            for j in tree.query(gauge.buffer(.8)):
                clearance=paths[j].distance(gauge)-widths[j]
                if supports[j] and clearance<0:support_hits['tie']+=1
                if not supports[j]:assert clearance>0,(name,z,'tie tail',clearance)
            tie_layers+=1
        for e in END:
            put, points=face_frame(e)
            n,sign=e[2:]
            ends=sorted([-n,-(n+sign*THICK)])
            def probe(x1,x2,kind):
                nonlocal min_gap
                q=box(min(hand*x1,hand*x2),ends[0],max(hand*x1,hand*x2),ends[1])
                margin=1.
                for j in tree.query(q.buffer(.8)):
                    d=paths[j].distance(q)-widths[j]
                    if supports[j]:
                        if d<0:support_hits[kind]+=1
                    else:margin=min(margin,d)
                min_gap=min(min_gap,margin)
                assert margin>=-.06,(name,z,x1,x2,margin)
            for x,cy in points:
                if abs(t-cy)>=1: continue
                dx=math.sqrt(1-(t-cy)**2)
                probe(x-dx,x+dx,'screw')
                holes+=1
            slot=put(box(3.,-9.4,11.,9.4)).intersection(LineString([(-100,t),(200,t)]))
            if not slot.is_empty:
                probe(slot.bounds[0],slot.bounds[2],'connector')
                windows+=1
    assert holes>=77 and windows>170 and support_mass>0 and tie_layers>=142
    return dict(name=name,screw_sections=holes,connector_sections=windows,minimum_gcode_gauge_margin_mm=round(min_gap,3),
                support_segments_touching_gauges=support_hits,tie_insertion_layers=tie_layers,
                printed_part_g=round(part_mass,3),sacrificial_support_g=round(support_mass,3))


if __name__=='__main__':
    rows=[inspect('Thigh_Left',1),inspect('Thigh_Right',-1)]
    print(rows)
    (CHECK/'thigh_layers.json').write_text(json.dumps(rows,indent=2))
