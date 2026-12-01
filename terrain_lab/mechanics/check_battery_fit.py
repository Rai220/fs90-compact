"""Check the removable 3S pack, strap path and final deck extrusion in assembled coordinates (mm)."""
import hashlib
import json
import math
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from shapely.geometry import box
from shapely.strtree import STRtree

from check_motion import fixed_components, solid
from check_thigh_layers import extrusion_layers
from fixture import CHECK, OUT
from service_deck import BANDS, DECK_Z, PACK_MAX, PACK_X, POCKET, THICK, payloads

ROOT = Path(__file__).resolve().parents[1]


def block(x0, y0, z0, x1, y1, z1):
    return mf.Manifold.cube([x1-x0, y1-y0, z1-z0]).translate([x0, y0, z0])


def check():
    length, width, height = PACK_MAX
    # A box containing the pack for every yaw in ±0.5° and in-plane offset in ±0.4 mm.
    yaw = math.radians(.5)
    hx = (length + width*math.sin(yaw))/2+.4
    hy = (width + length*math.sin(yaw))/2+.4
    footprint = box(PACK_X-hx, -hy, PACK_X+hx, hy)
    base = DECK_Z+THICK
    sweep = block(PACK_X-hx, -hy, base+.7, PACK_X+hx, hy, base+1+height+100)
    # Replace the generated cover with the delivered STL. Use installed equipment/heads as well.
    installed = fixed_components()
    installed.pop('battery')
    deck = trimesh.load_mesh(OUT/'ST3215_Service_Deck.stl')
    deck.apply_translation([0, 0, DECK_Z])
    installed['deck'] = deck
    for name, part, _ in payloads():
        if name in ('socket', 'ESP shield'):
            installed[name+str(part.bounds[0,1])] = part
    # Check against the actual meshes of the four legs in CAD neutral, including the printed shoulders.
    scene = trimesh.load_scene(ROOT/'mechanics/assembly.glb', process=False)
    shoulders = trimesh.load_scene(ROOT/'mechanics/shoulder_fixture.glb', process=False)
    chassis = scene.geometry['chassis']
    battery_vertices = chassis.vertices[(chassis.visual.vertex_colors[:,:3] == [73,92,85]).all(1)]
    cad_battery_center = np.array([PACK_X, 0, base+.7+23/2])
    battery_center = (battery_vertices.min(0)+battery_vertices.max(0))/2
    origin = cad_battery_center-1000*battery_center
    assert np.allclose(np.ptp(battery_vertices,axis=0)*1000, [60,30,23], atol=.001)
    rendered_deck = chassis.vertices[(chassis.visual.vertex_colors[:,:3] == [199,153,86]).all(1)]*1000+origin
    deck_error = max(cKDTree(deck.vertices).query(rendered_deck)[0].max(),
                     cKDTree(rendered_deck).query(deck.vertices)[0].max())
    assert deck_error < .002
    chassis_transform = scene.graph['chassis'][0]
    for label in scene.geometry:
        if label == 'chassis':
            continue
        part = (shoulders if label.endswith('_roll') else scene).geometry[label].copy()
        part.apply_transform(np.linalg.inv(chassis_transform) @ scene.graph[label][0])
        part.vertices = part.vertices*1000+origin
        # The enclosing box bounds all the disconnected shells, including wiring and screw heads.
        installed[label] = part.bounding_box.to_mesh()
    # Separate harness gauge, 8 x 5 mm, exits above the deck between rear stops.
    lead = block(-79, -4, base+.7, PACK_X-length/2, 4, base+5.7)
    strap_x = sorted(set(x for x, _ in BANDS))
    band_y = max(y for _, y in BANDS)
    straps = []
    for x in strap_x:
        straps.append(block(x-5,-band_y-.6,DECK_Z-1.2,x+5,band_y+.6,DECK_Z))
        for sign in (-1,1):
            y = sign*band_y
            straps.append(block(x-5,y-.6,DECK_Z-1.2,x+5,y+.6,base+4))
    strap = mf.Manifold.batch_boolean(straps, mf.OpType.Add)
    for name, part in installed.items():
        target = solid(part)
        for label, gauge in [('pack',sweep),('lead',lead),('band',strap)]:
            assert (target ^ gauge).volume() < .0001, (name,label)

    # Check every printed cross section including the slots' first layer.
    layers, part_g, support_g = extrusion_layers('Service_Deck')
    assert support_g == 0
    slots = [box(x-5,y-.6,x+5,y+.6) for x,y in BANDS]
    pocket_layers = slot_layers = 0
    pocket_gap = slot_gap = float('inf')
    for z, rows in layers.items():
        paths, radii, _ = zip(*rows)
        tree = STRtree(paths)
        def gap(gauge):
            close = tree.query(gauge.buffer(2))
            return min((paths[j].distance(gauge)-radii[j] for j in close), default=2.)
        if z <= THICK+.001:
            slot_gap = min(slot_gap, *(gap(s) for s in slots))
            slot_layers += 1
        else:
            pocket_gap = min(pocket_gap, gap(footprint))
            pocket_layers += 1
            assert gap(box(-79,-4,PACK_X-length/2,4)) > .2
    assert pocket_layers >= 35 and slot_layers == 18
    assert pocket_gap > .15 and slot_gap > .45, (pocket_gap,slot_gap)
    files = ['mechanics/print/ST3215_Service_Deck'+s for s in ('.stl','_P1S.3mf','_P1S.gcode.3mf')]
    files += ['mechanics/assembly.glb','mechanics/shoulder_fixture.glb','checks/cad_inertia.json',
              'mechanics/service_deck.py','mechanics/check_battery_fit.py','mechanics/check_thigh_layers.py']
    report = dict(pack_max_mm=PACK_MAX,pocket_mm=POCKET,centred_clearance_per_side_mm=(np.subtract(POCKET,PACK_MAX[:2])/2).tolist(),
                  checked_xy_offset_mm=.4,checked_yaw_deg=.5,vertical_removal_mm=100,rigid_parts_checked=len(installed),
                  pack_and_strap_intersections=False,strap_mm=[10,1.2],guide_exit_gauge_mm=[8,5],
                  cad_carrier_gap_centered_mm=round(installed['FR4 carrier'].bounds[0,0]-(PACK_X+length/2),3),
                  glb_to_printed_deck_error_mm=float(deck_error),nominal_pack_center_chassis_m=battery_center.tolist(),
                  slot_layers=slot_layers,pocket_layers=pocket_layers,minimum_slot_gcode_gap_mm=round(slot_gap,3),
                  minimum_pocket_gcode_gap_mm=round(pocket_gap,3),extruded_part_g=round(part_g,2),
                  physical_tests=0,sha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in files})
    (CHECK/'battery_fit.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='sha256'},indent=2))


if __name__=='__main__':
    check()
