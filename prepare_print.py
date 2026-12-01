"""Build both Bambu projects and independently reload and slice each saved project."""
from pathlib import Path
import json
import shutil
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZipFile
from xml.etree import ElementTree as ET
from robodog import ROOT

APP=Path('/Applications/BambuStudio.app/Contents')
CLI=APP/'MacOS/BambuStudio'
LIB=APP/'Resources/profiles/BBL'
MACHINE='Bambu Lab P1S 0.4 nozzle'
PROCESS='0.20mm Standard @BBL X1C'
FILAMENT='Generic PLA'
KITS={'FS90_Compact_P1S':['body']+['thigh']*4+['shin']*4,
      'FS90_Leg_Test_P1S':['corner','thigh','shin']}

def resolve(kind,name,parents=()):
    assert name not in parents
    (p,)=(LIB/kind).rglob(name+'.json')
    node=json.loads(p.read_text())
    result={}
    for parent in ([node['inherits']] if node.get('inherits') else [])+node.get('include',[]):
        result.update(resolve(kind,parent,parents+(name,)))
    result.update(node)
    result.pop('include',None)
    result['inherits']=''
    return result

def prepare():
    with TemporaryDirectory(dir=ROOT) as temp:
        t=Path(temp)
        machine=resolve('machine',MACHINE)
        machine.update(printer_settings_id=MACHINE,curr_bed_type='Textured PEI Plate')
        process=resolve('process',PROCESS)
        process.update(name='FS90 Compact 0.20 P1S',print_settings_id='FS90 Compact 0.20 P1S',
                       wall_loops='4',bottom_shell_layers='4',top_shell_layers='4',
                       sparse_infill_density='15%',sparse_infill_pattern='gyroid',
                       enable_support='0',wall_generator='classic',detect_narrow_internal_solid_infill='0',enable_arc_fitting='0',brim_type='no_brim',curr_bed_type='Textured PEI Plate',
                       elefant_foot_compensation='0.15',print_sequence='by layer')
        process['from']='user'
        filament=resolve('filament',FILAMENT)
        filament.update(filament_settings_id=[FILAMENT],filament_colour=['#D58F38'])
        for key,data in [('p1s',machine),('process',process),('pla',filament)]:
            (t/(key+'.json')).write_text(json.dumps(data))
        for name,parts in KITS.items():
            targets=[]
            for i,part in enumerate(parts):
                target=t/f'{part}_{i+1:02d}.stl'
                shutil.copyfile(ROOT/'stl'/(part+'.stl'),target)
                targets.append(str(target))
            def run(action,arguments):
                result=subprocess.run([str(CLI),*map(str,arguments)],cwd=t,capture_output=True)
                (ROOT/'checks'/f'{name}_{action}.log').write_bytes(result.stdout+result.stderr)
                result.check_returncode()
                report=json.loads((t/'result.json').read_text())
                assert report['return_code']==0
                return report
            run('export',['--load-settings',f'{t}/p1s.json;{t}/process.json','--load-filaments',t/'pla.json',
                          '--orient','0','--arrange','1','--outputdir',t,'--export-3mf',name+'.3mf',*targets])
            project=ROOT/(name+'.3mf')
            shutil.move(t/project.name,project)
            with ZipFile(project) as z:
                assert z.testzip() is None
                conf=json.loads(z.read('Metadata/project_settings.config'))
                model=ET.fromstring(z.read('3D/3dmodel.model'))
                instances=ET.fromstring(z.read('Metadata/model_settings.config')).findall('.//plate/model_instance')
                assert len(instances)==len(model.findall('.//{*}build/{*}item'))==len(parts)
                assert conf['printer_settings_id']==MACHINE and conf['printer_model']=='Bambu Lab P1S'
                assert conf['filament_settings_id']==[FILAMENT] and conf['filament_type']==['PLA']
                assert conf['nozzle_diameter']==['0.4'] and conf['curr_bed_type']=='Textured PEI Plate'
                assert conf['enable_support']=='0' and conf['wall_loops']=='4'
            r=run('slice',['--orient','0','--arrange','0','--slice','0','--outputdir',t,'--export-3mf',
                           name+'.gcode.3mf',project])
            (ROOT/'checks'/f'{name}_slice.json').write_text(json.dumps(r,indent=2))
            (plate,)=r['sliced_plates']
            assert len(plate['objects'])==len(parts) and not plate['warning_message']
            dst=ROOT/'checks'/(name+'.gcode.3mf')
            shutil.move(t/dst.name,dst)
            with ZipFile(dst) as z:
                assert z.testzip() is None and z.getinfo('Metadata/plate_1.gcode').file_size>5000
            print(name,plate['total_predication'],plate['filaments'],flush=True)
if __name__=='__main__':
    prepare()
