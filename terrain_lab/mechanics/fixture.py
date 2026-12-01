"""Generate the printed ST3215 load arm in mm, measure the mounted screw stack, verify saved P1S toolpaths."""
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import manifold3d as mf
import numpy as np
import trimesh
from shapely.geometry import Point, Polygon, box
from shapely.geometry.polygon import orient

HERE=Path(__file__).resolve().parent
OUT=HERE/'print'; CHECK=HERE.parent/'checks'
APP=Path('/Applications/BambuStudio.app/Contents')
LIB=APP/'Resources/profiles/BBL'; MACHINE='Bambu Lab P1S 0.4 nozzle'
NAME='ST3215_Load_Arm_P1S'; THICK=4.; PCD=14.; ARM=100.
def circle(x,y,r):return Point(x,y).buffer(r,quad_segs=36)
holes=[(0,0,3.35),(ARM,0,2.2)]
holes.extend([(7,0,1.7),(-7,0,1.7),(0,7,1.7),(0,-7,1.7)])
TOE=110.772734
def shin_mesh():
    shape=circle(0,0,13).union(box(0,-7,98,7)).union(circle(98,0,7).union(circle(TOE,0,5.65)).convex_hull)
    for x,y,r in holes:shape=shape.difference(circle(x,y,r))
    shape=orient(shape,1)
    cs=mf.CrossSection([np.array(r.coords)[:-1] for r in [shape.exterior,*shape.interiors]])
    solid=cs.extrude(THICK)
    # 10 x 2 mm O-ring runs in a groove on an integral toe. The inboard lip ends at z=3.84 mm.
    tip=mf.Manifold.cube((25,25,3)).translate((TOE-6,-12.5,3.84))
    solid-=tip
    profile=[(0,3.5),(5.1,3.5),(5.1,5.88),(5.65,6.48),(5.65,6.80),(0,6.80)]
    solid+=mf.CrossSection([profile]).revolve(96).translate((TOE,0,0))
    raw=solid.to_mesh()
    mesh=trimesh.Trimesh(raw.vert_properties[:,:3],raw.tri_verts)
    return mesh
def make():
    mesh=shin_mesh();file=OUT/'ST3215_Load_Arm.stl';mesh.export(file)
    m=trimesh.load_mesh(file);assert m.is_watertight and m.is_winding_consistent and m.volume>0
    assert len(m.split(only_watertight=False))==1 and m.nondegenerate_faces(height=1e-7).all()
    assert np.allclose(m.extents,[TOE+5.65+13,26,6.8],atol=.002) and abs(m.bounds[0,2])<1e-7
    # Horn fixed first, printed arm inserted axially; four ISO 4762 M3x6 have unobstructed tool paths.
    engaged=6-THICK;back=2.5-engaged
    assert engaged>=2 and back>=.45
    assert PCD/2-3.35-2.75>.75 and PCD/math.sqrt(2)>5.5+.5
    assert 13-PCD/2-1.7>4
    return file,dict(size_mm=m.extents.tolist(),solid_cm3=round(m.volume/1000,3),watertight=True,shells=1,
                     screw='4 x M3x6 socket head, no washer',thread_engagement_mm=engaged,horn_rear_margin_mm=back,
                     horn_D14_pitch_diameter_mm=PCD,eye_lever_mm=ARM,eye_diameter_mm=4.4,knee_to_toe_in_plane_mm=TOE,rubber='10 x 2 mm O-ring',tool_access='from outer flat side',
                     force_for_0_70_Nm_N=7.,physical_test=False)
def preset(kind,name,chain=()):
    assert name not in chain
    f,=(LIB/kind).rglob(name+'.json')
    node=json.loads(f.read_text());result={}
    for parent in ([node['inherits']] if node.get('inherits') else [])+node.get('include',[]):
        result.update(preset(kind,parent,chain+(name,)))
    result.update(node);result.pop('include',None);result['inherits']='';return result
def run_cli(temp,args):
    p=subprocess.run([str(APP/'MacOS/BambuStudio'),*map(str,args)],cwd=temp,capture_output=True)
    name=str(args[args.index('--export-3mf')+1]).split('.')[0]
    stage='slice' if '--slice' in args else 'export'
    output=(p.stdout+p.stderr).decode(errors='replace')
    warnings=[ln for ln in output.splitlines() if any(t in ln.lower() for t in ('warning','[warn','[error','[fatal'))]
    (CHECK/f'{name}_{stage}_messages.json').write_text(json.dumps(warnings,ensure_ascii=False,indent=2))
    report=json.loads((temp/'result.json').read_text()) if (temp/'result.json').exists() else {}
    if p.returncode or report.get('return_code')!=0:raise RuntimeError((p.stdout+p.stderr)[-4500:])
    return report
def slice_part(stl,name=NAME,levels=None,support=False):
    if levels is None:levels={h:holes for h in [.2,1.,2.,3.,3.8]}
    with tempfile.TemporaryDirectory(dir=OUT) as directory:
        t=Path(directory);machine=preset('machine',MACHINE);machine.update(printer_settings_id=MACHINE,curr_bed_type='Textured PEI Plate')
        proc=preset('process','0.20mm Standard @BBL X1C')
        proc.update(name=name,print_settings_id=name,wall_loops='5',sparse_infill_pattern='gyroid',sparse_infill_density='30%',
                    bottom_shell_layers='5',top_shell_layers='5',enable_support='1' if support else '0',enable_arc_fitting='0',brim_type='no_brim',curr_bed_type='Textured PEI Plate')
        proc['from']='user'
        filament=preset('filament','Generic PLA');filament['filament_settings_id']=['Generic PLA']
        for n,v in [('machine',machine),('process',proc),('filament',filament)]: (t/(n+'.json')).write_text(json.dumps(v))
        run_cli(t,['--load-settings',f'{t}/machine.json;{t}/process.json','--load-filaments',t/'filament.json','--orient',0,'--arrange',1,'--outputdir',t,'--export-3mf',name+'.3mf',stl])
        project=OUT/(name+'.3mf');shutil.move(t/project.name,project)
        with ZipFile(project) as z:
            assert z.testzip() is None
            conf=json.loads(z.read('Metadata/project_settings.config'))
            assert (conf['printer_model'],conf['printer_settings_id'],conf['nozzle_diameter'],conf['filament_type'],conf['filament_settings_id'],conf['curr_bed_type'])==('Bambu Lab P1S',MACHINE,['0.4'],['PLA'],['Generic PLA'],'Textured PEI Plate')
            assert conf['enable_support']==('1' if support else '0') and conf['wall_loops']=='5'
            build=ET.fromstring(z.read('3D/3dmodel.model')).findall('.//{*}build/{*}item');assert len(build)==1
            assert len(ET.fromstring(z.read('Metadata/model_settings.config')).findall('.//plate/model_instance'))==1
            T=np.array(build[0].get('transform').split(),float).reshape(4,3)
        result=run_cli(t,['--orient',0,'--arrange',0,'--slice',0,'--outputdir',t,'--export-3mf',name+'.gcode.3mf',project])
        plate,=result['sliced_plates'];obj,=plate['objects'];assert not plate['warning_message'],plate['warning_message']
        CHECK.joinpath(name+'_slice.json').write_text(json.dumps(result,indent=2))
        sliced=OUT/(name+'.gcode.3mf');shutil.move(t/sliced.name,sliced)
        with ZipFile(sliced) as z:
            assert z.testzip() is None
            g=z.read('Metadata/plate_1.gcode').decode();assert len(g)>20000
        def xy(v):return [list(map(float,s.split('x'))) for s in v]
        off=np.array(xy(conf['extruder_offset'][:1]))[0]
        floor=Polygon(xy(conf['printable_area'])).difference(Polygon(xy(conf['bed_exclude_area'])))
        b=obj['bbox'];assert floor.contains(box(b['x'],b['y'],b['x']+b['width'],b['y']+b['depth'])) and abs(b['z'])<.0003
        import re
        
        layers={h:[] for h in levels};layer=None;active=False;pos=np.zeros(2);width=.42
        for ln in g.splitlines():
            if ln.startswith('; Z_HEIGHT:'):layer=round(float(ln.split()[-1]),2);active=True
            if ln.startswith('; start printing object'):active=True
            if ln.startswith('; stop printing object'):active=False
            if ln.startswith('; LINE_WIDTH:'):width=float(ln.split()[-1])
            if not ln.startswith(('G0 ','G1 ','G2 ','G3 ')):continue
            v={k:float(a) for k,a in re.findall(r'([XYE])([-+\d.]+)',ln.split(';')[0])}
            end=np.array([v.get('X',pos[0]),v.get('Y',pos[1])]);delta=end-pos
            if layer in layers and active and v.get('E',0)>0 and np.linalg.norm(delta)>1e-6:
                assert ln.startswith(('G0 ','G1 '));layers[layer].append([*pos,*end,width])
            pos=end
        clearances={}
        for h,segments in layers.items():
            a=np.array(segments);d=a[:,2:4]-a[:,:2];values=[]
            for x,y,nominal in levels[h]:
                p=(np.array([x,y,0])@T[:3]+T[3])[:2]-off
                t=np.clip(((p-a[:,:2])*d).sum(1)/(d*d).sum(1),0,1)
                radius=float((np.linalg.norm(a[:,:2]+d*t[:,None]-p,axis=1)-a[:,4]/2).min())
                assert nominal-.35<radius<nominal+.5,(h,x,y,radius,nominal)
                values.append(round(radius,3))
            clearances[h]=values
        return dict(gcode_hole_edge_radii_mm=clearances,print_estimate_s=plate['total_predication'],filaments=plate['filaments'],
                    bbox=b,model_warnings=plate['warning_message'],project_sha256=hashlib.sha256(project.read_bytes()).hexdigest())
if __name__=='__main__':
    OUT.mkdir(exist_ok=True);CHECK.mkdir(exist_ok=True);stl,report=make();report.update(slice_part(stl))
    (CHECK/'load_arm.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
