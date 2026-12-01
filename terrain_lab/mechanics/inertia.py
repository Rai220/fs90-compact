"""Mass-weighted rigid-body estimates, computed in the assembled STEP frame. All optional hardware masses are explicit."""
import json
import numpy as np
import trimesh
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def derive_inertia(meshes,groups,pivots,legs,printed_shins,inline,thighs):
    bodies={};budget={}
    def box(center,extent):
        m=trimesh.creation.box(extents=extent);m.apply_translation(center);return m
    def sliced(name):return json.loads((ROOT/'checks'/('ST3215_'+name+'_P1S_slice.json')).read_text())['sliced_plates'][0]['filaments'][0]['main_used_g']
    thigh_mass={r['name']:r['printed_part_g'] for r in json.loads((ROOT/'checks/thigh_layers.json').read_text())}
    servoStarts={n for leg in legs for n in leg[:3]}
    excluded={*range(19),51,120,121,122,123,124,125}
    for name,assigned in groups.items():
        objects=[]
        def add(m,grams,category):
            assert grams>0
            budget[category]=budget.get(category,0)+grams
            objects.append((m,grams/1000))
        for j,color in assigned:
            if j in excluded:continue
            if color=='case':
                if j not in servoStarts:continue
                # Oriented bounding box of the closed outer housing including ears.
                housing=trimesh.util.concatenate([meshes[j+i] for i in range(3)]).bounding_box_oriented.to_mesh()
                add(housing,55,'servos');continue
            add(meshes[j],abs(meshes[j].volume)*.00270,'aluminium_horns' if color=='horn' else 'aluminium_frame')
        if name in thighs:
            (_,carrier,_),(_,bolts,_)=thighs[name]
            add(carrier,thigh_mass['Thigh_Left' if name[1]=='l' else 'Thigh_Right'],'printed')
            add(bolts,bolts.volume*.00785,'thigh_fasteners')
        if name in printed_shins:
            arm,ring=printed_shins[name]
            add(arm[0],sliced('Load_Arm'),'printed');add(ring[0],.25,'rubber')
        if name=='chassis':
            masses={'deck':(sliced('Service_Deck'),'printed'),'sensor deck':(sliced('Sensor_Deck'),'printed'),
            'range carrier':(sliced('Range_Carrier'),'printed'),'battery':(80,'battery'),'battery strap':(.8,'straps'),
            'battery strap side':(.3,'straps'),'FR4 carrier':(7,'electronics'),'ESP32':(8,'electronics'),
            'ESP shield':(1,'electronics'),'socket':(1.5,'electronics'),'down ToF':(1.1,'electronics'),
            'preview ToF':(1.1,'electronics'),'flow PCB':(2.5,'electronics'),'flow optics':(1,'electronics')}
            masses['centre frame']=(sliced('Centre_Frame'),'printed')
            masses['front cap']=masses['rear cap']=(sliced('Idler_Cap'),'printed')
            for label,m,_ in inline:
                if label in {'roll screws','deck screws','deck nuts'}:add(m,m.volume*.00785,'frame_fasteners')
                else:add(m,*masses[label])
            for center,ext,grams,k in [([48,0,13],[40,22,10],24,'power_bus_and_imu'),([21,0,25],[170,35,16],40,'loom'),
                                        ([21,0,21],[190,40,24],4,'electronics_fasteners')]:add(box(center,ext),grams,k)
        else:
            # Screws, leads and local inserts absent from the source CAD.
            extras={'roll':7,'hip':7,'knee':3};key=name.split('_')[-1]
            center=np.mean([m.center_mass for m,_ in objects],axis=0)
            add(box(center,[18,20,20]),extras[key],'fasteners_and_leads')
        total=sum(w for _,w in objects);c=sum(w*m.center_mass for m,w in objects)/total
        inertia=np.zeros((3,3))
        for m,w in objects:
            d=m.center_mass-c;inertia+=w*(m.moment_inertia/m.volume+np.dot(d,d)*np.eye(3)-np.outer(d,d))*1e-6
        assert np.linalg.eigvalsh(inertia).min()>0
        bodies[name]=dict(mass_kg=total,com_m=((c-pivots[name])/1000).tolist(),
                          inertia=[inertia[0,0],inertia[1,1],inertia[2,2],inertia[0,1],inertia[0,2],inertia[1,2]])
    result=dict(bodies=bodies,estimate_kg=sum(v['mass_kg'] for v in bodies.values()),budget_g=budget)
    # The offline controller comparisons share a versioned nominal dynamics model.
    # Keep the independently calculated, current CAD/print estimate beside its evidence.
    (ROOT/'checks/cad_inertia.json').write_text(json.dumps(result,indent=2)+'\n')
