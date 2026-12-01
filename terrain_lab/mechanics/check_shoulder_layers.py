"""Measure the side-bore gauges, sleeve and screw seats in the actual sliced shoulder."""
import json
import math
from shapely.geometry import box, Point
from shapely.ops import unary_union
from shapely.strtree import STRtree
from check_thigh_layers import extrusion_layers
from fixture import CHECK
from shoulder import PA_Z, PA_Y, RIGHT, OUT_RIGHT, hole_centres

def check():
    layers,mass,support=extrusion_layers('Shoulder')
    sides=0;min_margin=1.;bearing=[];case_layers=0;support_hits=dict(bore=0,sleeve=0)
    for level,rows in layers.items():
        z=level-.1;paths,widths,supports=zip(*rows);tree=STRtree(paths)
        def clear(gauge,kind):
            nonlocal min_margin,support_hits
            for idx in tree.query(gauge.buffer(.5)):
                clearance=paths[idx].distance(gauge)-widths[idx]
                if supports[idx]:
                    support_hits[kind]+=int(clearance<0)
                else:
                    min_margin=min(min_margin,clearance)
                    assert clearance>-.03,(level,clearance,gauge.bounds)
        if abs(z-PA_Z)<1:
            half=math.sqrt(1-(z-PA_Z)**2)
            for y in [-PA_Y,PA_Y]:
                clear(box(RIGHT,y-half,OUT_RIGHT,y+half),'bore');sides+=1
        if 6.5<z<16:
            clear(box(-14,-12.35,15,12.35),'sleeve');case_layers+=1
        if level in [.4,1.0,2.0,3.0,3.8]:
            for x,y in hole_centres():
                p=Point(x,y);seat=p.buffer(2.82).difference(p.buffer(1.84))
                fill=unary_union([paths[j].buffer(widths[j]) for j in tree.query(seat.buffer(.5)) if not supports[j]])
                bearing.append(seat.intersection(fill).area/seat.area)
    assert support==0 and not any(support_hits.values())
    assert sides>=18 and case_layers>=46 and min(bearing)>.87
    r=dict(printed_part_g=round(mass,3),sacrificial_support_g=round(support,3),pa_sections=sides,
           sleeve_sections=case_layers,min_part_clearance_to_gauge_mm=round(min_margin,3),
           support_segments_in_gauges=support_hits,minimum_M3_bearing_fill_pct=round(100*min(bearing),1))
    print(r);(CHECK/'shoulder_layers.json').write_text(json.dumps(r,indent=2)+'\n')

if __name__=='__main__':check()
