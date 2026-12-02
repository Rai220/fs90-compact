"""Verify file provenance across the offline page, binary, print projects and trial reports; package the deliverables."""
import argparse,base64,gzip,hashlib,io,json,math,re,subprocess
from pathlib import Path
from urllib.parse import urlsplit
from zipfile import ZipFile,ZIP_DEFLATED
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
from PIL import Image
ROOT=Path(__file__).resolve().parents[1]
digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()

def verify_cad_inputs(base, hashes):
    step = ROOT/'mechanics/Waveshare_12DOF.step'
    source = json.loads((ROOT/'lab/src/geometry.json').read_text())['source_sha256']
    for name, expected in hashes.items():
        path = (base/name).resolve()
        if path == step and not step.exists():
            # The manufacturer distributes the STEP separately. Check the input
            # identity recorded by the CAD/route reports, even in an offline kit.
            assert expected == source, name
        else:
            assert digest(path) == expected, name

def verify_battery(printed_grams,html):
    fit=json.loads((ROOT/'checks/battery_fit.json').read_text())
    deck=json.loads((ROOT/'checks/service_deck.json').read_text())
    runs=json.loads((ROOT/'checks/battery_routes.json').read_text())
    cad=json.loads((ROOT/'checks/cad_inertia.json').read_text())
    ref=json.loads((ROOT/'lab/src/inertia.json').read_text())
    shoulders=json.loads((ROOT/'lab/src/shoulder-inertia.json').read_text())
    for name,h in fit['sha256'].items():assert digest(ROOT/name)==h,name
    for name,h in runs['hashes'].items():assert digest(ROOT/'lab'/name)==h,name
    assert 'id="packGrams" min="60" max="100" step="any" value="80"' in html
    assert fit['pocket_mm']==deck['nominal_battery_space_mm']==[67,34] and fit['pack_max_mm']==deck['max_pack_mm']==[65,32,25]
    assert fit['slot_layers']==18 and fit['pocket_layers']>=35 and fit['rigid_parts_checked']>=30
    assert fit['minimum_slot_gcode_gap_mm']>.45 and fit['minimum_pocket_gcode_gap_mm']>.15
    assert fit['vertical_removal_mm']>=100 and fit['glb_to_printed_deck_error_mm']<.002
    motion=json.loads((ROOT/'checks/battery_motion.json').read_bytes())
    assert motion['joint_limits_deg']==[[-15,25],[-35,50],[-44,38]] and motion['upper_strap_overlap_mm']==2.4
    assert set(motion['links'])=={leg+'_'+part for leg in ['fl','fr','rl','rr'] for part in ['roll','hip','knee']}
    assert not motion['physical_tests'] and min(row['lower_bound_mm'] for row in motion['links'].values())>2
    for path,h in motion['sha256'].items():assert digest(ROOT/path)==h,path
    assert not fit['pack_and_strap_intersections'] and not fit['physical_tests'] and not runs['physical_tests']
    assert abs(cad['budget_g']['printed']-printed_grams)<.001 and abs(sum(cad['budget_g'].values())-1000*cad['estimate_kg'])<.001
    assert abs(cad['estimate_kg']-ref['estimate_kg'])<.00002
    for name,link in cad['bodies'].items():
        if name!='chassis':assert link==ref['bodies'][name],name
    centre=np.array(cad['bodies']['chassis']['com_m'])
    pack=np.array(fit['nominal_pack_center_chassis_m'])
    base_mass=cad['bodies']['chassis']['mass_kg']
    total=shoulders['estimated_full_kg']+cad['estimate_kg']-ref['estimate_kg']
    assert runs['engine']==json.loads((ROOT/'checks/routes.json').read_text())['engine']
    assert len(runs['rows'])==14
    for mode in ['home','yard']:
        rows=[r for r in runs['rows'] if r['config']['mode']==mode]
        assert len(rows)==7 and len(set(r['config']['seed'] for r in rows))==7
        assert sum(r['series']=='fresh' for r in rows)==6
        for row in rows:
            cases=row['runs'];assert set(cases)=={'60','80','100','reference'}
            assert len({v['terrain_sha256'] for v in cases.values()})==1
            high=row['heavy_high_step']
            assert high['start_sha256']==cases['100']['start_sha256'] and high['terrain_sha256']==cases['100']['terrain_sha256']
            assert high['mass_kg']==cases['100']['mass_kg'] and high['passed']==(not high['issues'])
            for grams in [60,80,100]:
                dm=(grams-80)/1000;v=cases[str(grams)]
                assert abs(v['mass_kg']-(total+dm))<1e-8 and abs(v['chassis_mass_kg']-base_mass-dm)<1e-7
                expected=(base_mass*centre+dm*pack)/(base_mass+dm)
                assert np.allclose(expected*1000,v['chassis_center_mm'],atol=1e-4)
                assert v['passed']==(not v['issues'])
        assert [sum(r['runs'][w]['passed'] for r in rows) for w in ['60','80','100','reference']]==[7,7,5 if mode=='home' else 7,6]

def verify_power(cycle):
    report=json.loads((ROOT/'checks/power.json').read_text())
    assert report['physical_tests']==0 and report['engine']==json.loads((ROOT/'checks/routes.json').read_text())['engine']
    for name,expected in report['hashes'].items():assert digest(ROOT/'lab'/name)==expected,name
    by_terrain={}
    for row in report['cases']:
        cfg=row['config']
        assert abs(cfg['mass']-1.349)<.001 and cfg['shoulder']=='printed' and cfg['revision']=='bank-stop-v1'
        for interval in ('power_2ms','power_20ms'):
            p=row[interval]
            assert math.isclose(p['positive_j'],row['seconds']*p['positive_mean_w'])
            assert p['positive_peak_w']>=p['positive_mean_w']>0 and p['negative_j']>=0
        if not row['stationary']:
            by_terrain.setdefault((cfg['mode'],cfg['footProfile']),[]).append(row)
    assert len(report['cases'])==19 and len(by_terrain)==6
    for rows in by_terrain.values():
        assert [r['config']['voltage'] for r in rows]==[10.5,11.1,11.7] and len({r['start_sha256'] for r in rows})==1
    home=by_terrain['home','ring'];yard=by_terrain['yard','sphere']
    assert [r['passed'] for r in home]==[False,True,True] and [r['passed'] for r in yard]==[True,False,True]
    assert (home[0]['cutout']['joint'],yard[1]['cutout']['joint'])==(2,5)
    assert yard[1]['power_2ms']['positive_mean_w']>yard[1]['power_20ms']['positive_mean_w']*2
    fixture=json.loads((ROOT/'checks/supply_example.json').read_text())
    assert len(fixture['frames'])==45 and fixture['capture_warnings'] and all('shaft' not in f for f in fixture['frames'])
    assert report['cutoff']=={'id':1,'v':9.5,'t':.901007} and report['meter_fixture']['gaps']==1
    cases=cycle['cases']
    for k,msg in [('single_voltage','rail_id=1 rail_dV=95'),('group_voltage','rail_id=7 rail_dV=99'),
                  ('group_overvoltage','rail_id=7 rail_dV=130')]:
        assert msg+' sample_us=' in cases[k]['messages'][-1]
    assert cases['single_voltage']['messages'][-1]=='OFF '+fixture['capture_end'] and 'rail_id' not in cases['group_checksum']['messages'][-1]

def verify_contact_loads():
    loads=json.loads((ROOT/'checks/contact_loads.json').read_text())
    profiles=json.loads((ROOT/'checks/foot_profiles.json').read_text())
    tread=json.loads((ROOT/'checks/contact_tread.json').read_text())
    assert set(tread['leg_shapes'])=={'fl','fr','rl','rr'}
    for path,expected in tread['sha256'].items():assert digest(ROOT/path)==expected,path
    for report in [loads,profiles]:
        for path,expected in report['hashes'].items():assert digest(ROOT/'lab'/path)==expected,path
        assert report['engine']==json.loads((ROOT/'checks/routes.json').read_text())['engine']
    assert all(r['physical_tests']==0 for r in (loads,profiles,tread))
    assert sum(r['steps']*r['joints'] for r in loads['checks'])==16200
    assert all(r['max_reconstruction_error_nm']<1e-7 for r in loads['checks'])
    assert {r['config']['seed'] for r in loads['failures']}=={52237,67111,67157}
    for run in loads['failures']:
        assert run['joint']==5 and len(run['window'])==21
        control=run['control'];samples=control['contact']
        assert set(samples['part_contact_points'])=={'pad_fr'}
        assert samples['samples']==190 and samples['saturated']>=189
        assert samples['min_joint_margin_deg']>2 and samples['max_reconstruction_error_nm']<1e-7
        fit=next(x for x in tread['trials'] if x['seed']==run['config']['seed'])
        assert len(samples['ring_directions'])==fit['directions'] and fit['maximum_cad_tessellation_error_mm']<.025
        assert all(v['branch']==control['branch'] for v in run['variants'])
        for sample in run['window']:
            assert abs(sum(c['moment_nm'] for c in sample['contacts'])-sample['reference_nm'])<1e-7
            for c in sample['contacts']:
                assert abs(c['force_norm_n']*c['lever_mm']/1000-c['moment_nm'])<1e-7
    assert {p:sum(v['passed'] for r in loads['failures'] for v in r['variants'] if v['scale']==p)
            for p in (.9,1.1,1.2)}=={.9:0,1.1:1,1.2:2}
    assert all(len(rows)==4 and all(r['tested_directions']==720 and r['max_support_error_mm']<.12 for r in rows)
               for rows in profiles['compiled'].values())
    assert len(profiles['rows'])==27 and sum(c['n'] for c in profiles['counts'].values())==27
    for key,expected in [('tracking_yard',(0,3,2)),('new_home',(8,8,7)),('new_yard',(8,8,8)),('new_incline',(8,8,8))]:
        cases=[r for r in profiles['rows'] if r['series']+'_'+r['config']['mode']==key]
        for i,kind in enumerate(('sphere','mesh-sphere','ring')):
            assert sum(r['runs'][kind]['passed'] for r in cases)==expected[i]==profiles['counts'][key][kind]
        for r in cases:assert len({v['terrain_sha256'] for v in r['runs'].values()})==1

def verify_swing(cycle):
    report=json.loads((ROOT/'checks/swing_clearance.json').read_text())
    for path,expected in report['hashes'].items():assert digest(ROOT/'lab'/path)==expected,path
    assert report['physical_tests']==0 and report['engine']==json.loads((ROOT/'checks/routes.json').read_text())['engine']
    assert len(report['rows'])==79
    expected={'development':(5,0,5),'low_grip':(2,0,0),
              'validation_home_ring':(12,12,10),'validation_home_sphere':(12,12,10),
              'validation_yard_ring':(12,11,10),'validation_yard_sphere':(12,9,11),
              'validation_incline_ring':(12,12,12),'validation_incline_sphere':(12,12,12)}
    for key,(n,baseline,modified) in expected.items():
        group=[r for r in report['rows'] if (r['series']+'_'+r['config']['mode']+'_'+r['config']['footProfile']
               if r['series']=='validation' else r['series'])==key]
        assert len(group)==report['counts'][key]['pairs']==n
        for label,count in [('original',baseline),('clearance',modified)]:
            assert sum(r[label]['passed'] for r in group)==report['counts'][key][label]==count
        if key.startswith('validation'):assert len({r['config']['seed'] for r in group})==n
    for r in report['rows']:
        assert len(r['initial_state_sha256'])==64 and r['identical_sensors_through_frame']>=0
        if r['config']['mode']=='home':
            for outcome in ['original','clearance']:
                w=r[outcome]['sill_witness']
                assert {s['leg'] for s in w}=={'fl','fr','rl','rr'} and len(w)==4
                if r[outcome]['passed']:assert all(s['first_crossing'] for s in w) and r[outcome]['sill_cleared_s'] is not None
    demo=next(r for r in report['rows'] if r['config']['seed']==73127)
    a,b=demo['original'],demo['clearance']
    assert (a['forward_mm'],b['forward_mm'])==(1248,2272) and a['cutout']['joint']==2 and b['sill_cleared_s']==22.78
    assert a['sill_witness'][0]['peak_front_normal_n']>3 and b['sill_witness'][0]['front_contact_s'] is None
    assert all(s['top_contact_s'] is not None for s in b['sill_witness'])
    capture=json.loads((ROOT/'checks/swing_example.json').read_text())
    assert capture['config']['revision']=='swing-clearance-v1' and capture['capture_warnings']
    assert len(capture['frames'])==cycle['cases']['clearance_gait']['frames'] and capture['frames'][-1]['cutout']['joint']==5

def verify_edge(cycle):
    report=json.loads((ROOT/'checks/edge_swing.json').read_text())
    assert report['physical_tests']==0 and report['engine']==json.loads((ROOT/'checks/routes.json').read_text())['engine']
    for path,expected in report['hashes'].items():assert digest(ROOT/'lab'/path)==expected,path
    rows=report['rows']
    assert len(rows)==46
    for r in rows:
        a=r['runs']['auto']
        assert list(r['runs'])==['park','high','auto'] and len({x['start'] for x in r['runs'].values()})==1
        if not a['active_frames']:assert a['sensor_target_sha256']==r['runs']['park']['sensor_target_sha256']
        assert a['passed']==(not a['issues']) and all(x['delayed']==(i%2==0) for i,x in enumerate(a['switches']))
        for switch in a['switches']:
            if switch['delayed']:
                assert switch['valid']==7 and switch['state']==2 and switch['rise_mm']>=8 and switch['forward_mm_s']>8
    groups={k:[r for r in rows if r['series']==k] for k in {r['series'] for r in rows}}
    for k,(n,park,high,auto) in {'validation':(24,23,20,23),'development':(3,1,2,3),'range_bias':(6,5,5,5),
                                'approach':(6,6,6,6),'bank':(4,4,4,4),'fault':(3,1,2,1)}.items():
        assert len(groups[k])==n and [sum(r['runs'][alg]['passed'] for r in groups[k]) for alg in ('park','high','auto')]==[park,high,auto]
    known={r['config']['seed'] for r in groups['development']}
    for mode,passed in [('home',12),('yard',11)]:
        val=[r for r in groups['validation'] if r['config']['mode']==mode]
        assert len({r['config']['seed'] for r in val})==12 and all(r['config']['seed'] not in known for r in val)
        assert sum(r['runs']['auto']['passed'] for r in val)==passed
    assert all(r['shift']==.38 for r in groups['approach']) and any(r['runs']['auto']['active_frames'] for r in groups['approach'])
    assert {r['config']['fault'] for r in groups['fault']}=={'imu','range','flow'}
    assert {r['config']['seed'] for r in groups['range_bias'] if r['runs']['auto']['passed']!=r['runs']['park']['passed']}=={91153,91163}
    dev={r['config']['seed']:r['runs']['auto'] for r in groups['development']}
    assert dev[82021]['switches'][0]['time_s']==13.82 and dev[82021]['sill_s']==22.02
    assert dev[52237]['active_frames']==0 and dev[52237]['forward_mm']==2363
    native=json.loads((ROOT/'checks/edge_example.json').read_text())
    case=cycle['cases']['edge_gait']
    assert native['config']['revision']=='edge-swing-v1' and native['capture_warnings'] and len(native['frames'])==case['frames']
    assert case['delayed_frames_inclusive'][1]==161 and native['frames'][-1]['cutout']['joint']==5
    subprocess.run(['node',str(ROOT/'checks/check_edge_inputs.mjs')],check=True)

def verify_knee_cadence(cycle):
    run=cycle['cases']['knee_cadence']
    sample=json.loads((ROOT/'checks/knee_example.json').read_text())
    frames=sample['frames']
    assert not cycle['board_connected'] and sample['capture_warnings'] and sample['config']['kneeCadence']
    assert len(frames)==run['frames']==174 and frames[-1]['cycle']['outcome']==6
    assert frames[78]['kneeCadence']['legs']==1 and frames[88]['command']['hz']==.75
    report=json.loads((ROOT/'checks/knee_cadence.json').read_text())
    assert report['physical_tests']==0 and report['engine']==json.loads((ROOT/'checks/routes.json').read_text())['engine']
    for path,expected in report['hashes'].items():
        assert digest(ROOT/'lab'/path)==expected,path
    groups={'previous_home':12,'previous_yard':12,'fresh_home':16,'fresh_yard':16,'fresh_incline':16,
            'larger_obstacles_home':12,'larger_obstacles_yard':12,'slick_home':2}
    assert len(report['rows'])==sum(groups.values())==98 and set(report['counts'])==set(groups)
    for group,n in groups.items():
        rows=[r for r in report['rows'] if r['series']+'_'+r['config']['mode']==group]
        assert len(rows)==len({r['config']['seed'] for r in rows})==n
        results=report['counts'][group]
        assert results==dict(trials=n,slope=sum(r['slope']['passed'] for r in rows),knee=sum(r['knee']['passed'] for r in rows),
                             gains=sum(r['knee']['passed'] and not r['slope']['passed'] for r in rows),
                             losses=sum(r['slope']['passed'] and not r['knee']['passed'] for r in rows),
                             triggered=sum(bool(r['knee']['events']) for r in rows))
        for r in rows:
            for key in ('first_pose_sha256','first_sensors_sha256'):
                assert r['knee'][key]==r['slope'][key]
            for result in (r['slope'],r['knee']):
                assert result['passed']==(not result['issues']) and len(result['at_limit_pct'])==12
    prior=next(c for c in report['rows'] if c['config']['seed']==52237 and c['config']['mode']=='yard')
    assert prior['slope']['cutout']['joint']==5 and not prior['slope']['passed'] and prior['knee']['passed']
    assert prior['knee']['events'][0]['joints']==[3] and prior['knee']['events'][1]['joints']==[6]
    seeds={series:{r['config']['seed'] for r in report['rows'] if r['series']==series}
           for series in ('previous','fresh','larger_obstacles','slick')}
    assert sum(map(len,seeds.values()))==len(set.union(*seeds.values()))
    for key,baseline,active in [('fresh_home',16,16),('fresh_yard',16,16),('fresh_incline',13,13),
                                ('larger_obstacles_home',12,11),('larger_obstacles_yard',12,10),('slick_home',0,0)]:
        assert (report['counts'][key]['slope'],report['counts'][key]['knee'])==(baseline,active),key

def verify_arm_start(cycle):
    cases=cycle['cases']
    for case in ['rotate','lowg','inverted','nodata','rocking','cancel','cancel_off','slow_bus','bad_joint','final_missing']:
        result=cases['arm_'+case]
        assert result['frames']==0 and 'ARMED' not in result['messages'],case
    for case,frames in [('roll',2),('interrupted',2),('fall',6)]:
        result=cases['arm_'+case]
        assert 'ARMED' in result['messages'] and result['frames']==frames and result['last_cycle']['outcome']==13,case
    assert abs(math.degrees(cases['arm_roll']['arm_pose'][0])-12)<.1
    report=json.loads((ROOT/'checks/arm_start.json').read_text())
    assert report['physical_trials']==0 and report['engine']==json.loads((ROOT/'checks/routes.json').read_text())['engine']
    assert report['host_replay_max_error_deg']<.003
    for path,sha in report['hashes'].items():
        assert digest(ROOT/'lab'/path)==sha,path
    cases=report['cases']
    assert len(cases)==len({json.dumps(c['config'],sort_keys=True) for c in cases})==32
    for c in cases:
        checked,first=c['checked'],c['first']
        for k in ('first_observation_sha256','released_qpos_sha256','prearm','pad_loads_n','pose_rad'):
            assert checked[k]==first[k],k
        assert checked['motor_peak_nm']==first['motor_peak_nm']==0
        samples=checked['prearm']
        assert [s['count'] for s in samples[-6:]]==list(range(1,7))
        assert all(15000<=b['us']-a['us']<=30000 for a,b in zip(samples[-6:],samples[-5:]))
        assert len(checked['pad_loads_n'])==4
        if c['config']['armSupport']=='feet':
            assert min(checked['pad_loads_n'])>.1
        else:
            assert max(checked['pad_loads_n'])<.01
        for r in (checked,first):
            assert r['passed']==(not r['issues']) and not (r['passed'] and r['cutout'])
    validation=report['validation']
    assert len(validation)==24
    for mode in ('home','yard'):
        seeds={c['config']['seed'] for c in validation if c['config']['mode']==mode}
        assert len(seeds)==12 and seeds.isdisjoint(c['config']['seed'] for c in cases)
    for c in validation:
        for run in (c['ground_start'],c['checked']):
            assert run['passed']==(not run['issues']) and not (run['passed'] and run['cutout'])
    for mode,passed in [('home',12),('yard',11)]:
        routes=[c for c in validation if c['config']['mode']==mode]
        assert sum(r['checked']['passed'] for r in routes)==passed
        assert all(r['ground_start']['passed'] for r in routes)
    failed=next(c for c in validation if not c['checked']['passed'])
    cutoff=failed['checked']['cutout']
    assert failed['config']['seed']==52237 and cutoff['reason']=='tracking' and cutoff['joint']==5
    assert 10.12<cutoff['time_s']<10.14 and 40<cutoff['error_deg']<41
    abrupt=[c for c in cases if c['config']['armRelease']=='sudden']
    assert len(abrupt)==16 and sum(c['checked']['first_walk_s'] is not None for c in abrupt)==13
    assert all(c['first']['first_walk_s'] is None for c in abrupt)
    moves={m['name']:m for m in report['maneuvers']}
    assert len(report['maneuvers'])==len(moves)==6 and all(m['seconds']==6 for m in moves.values())
    for pos,neg,key,limit in [('forward','reverse','forward_mm',50),('left','right','lateral_mm',50),('turnLeft','turnRight','yaw_deg',35)]:
        assert moves[pos][key]>limit and moves[neg][key]<-limit

def verify_auto_gait(cycle,html):
    report=json.loads((ROOT/'checks/auto_gait.json').read_text())
    assert report['physical_tests']==0
    for name,expected in report['hashes'].items():
        assert digest(ROOT/'lab'/name)==expected,name
    rows=report['rows']
    validation=[r for r in rows if r['series']=='validation']
    development=[r for r in rows if r['series']=='development']
    assert len(rows)==64 and len(development)==16 and len(validation)==48
    assert {r['config']['seed'] for r in development}.isdisjoint(r['config']['seed'] for r in validation)
    profiles=('crawl','edge','auto')
    for row in rows:
        runs=row['runs']
        assert set(runs)==set(profiles) and len({r['start'] for r in runs.values()})==1
        for run in runs.values():
            assert len(run['peak_nm'])==len(run['at_limit_pct'])==12
            assert run['max_slew_deg']<3.201
    for mode,expected in [('home',(12,10,12)),('yard',(12,11,12)),('incline',(10,10,10)),('crossing',(6,4,7))]:
        group=[r for r in validation if r['config']['mode']==mode]
        assert len(group)==len({r['config']['seed'] for r in group})==12
        assert tuple(sum(r['runs'][p]['passed'] for r in group) for p in profiles)==expected
    crossings={r['config']['height']:r['runs']['auto'] for r in validation if r['config']['mode']=='crossing'}
    assert set(crossings)=={-18,-15,-12,-10,-8,-6,6,8,10,12,15,18}
    assert {angle for angle,r in crossings.items() if r['passed']}=={-10,-8,-6,6,8,10,12}
    demo=next(r['runs']['auto'] for r in development if r['config']['mode']=='crossing' and r['config']['height']==12)
    assert demo['passed'] and all(demo['plateau_contacts']) and 59<demo['exit_s']<60
    assert [(v['mode'],round(v['time_s'],2)) for v in demo['switches']]==[(0,0),(1,15.26),(0,49.70)]
    native=cycle['cases']['auto_gait']
    assert native['frames']==601 and native['switch_frames']==[0,138,486] and native['last_cycle']['outcome']==13
    assert all(f'id="{key}"' in html for key in ['autoBank','autoPlane','autoDecision'])
    for script in ('check_auto_replay.mjs','check_crossing_geometry.mjs'):
        subprocess.run(['node',str(ROOT/'checks'/script)],check=True)

def verify_traverse(cycle,html):
    report=json.loads((ROOT/'checks/traverse.json').read_bytes())
    assert report['physical_tests']==0
    for name,expected in report['hashes'].items():
        assert digest(ROOT/'lab'/name)==expected,name
    rows=report['rows']
    previous=[r for r in rows if r['series']=='previous']
    fresh=[r for r in rows if r['series']=='new']
    assert len(previous)==18 and len(fresh)==48 and len(rows)==66
    assert {r['config']['seed'] for r in previous}.isdisjoint(r['config']['seed'] for r in fresh)
    for row in rows:
        a,b=row['runs']['auto'],row['runs']['traverse']
        assert a['start']==b['start'] and max(a['max_slew_deg'],b['max_slew_deg'])<3.201
        assert all(len(run['peak_nm'])==len(run['at_limit_pct'])==12 for run in (a,b))
    for mode,total,old,new in [('home',12,12,12),('yard',12,12,12),('crossing',24,10,17)]:
        group=[r for r in fresh if r['config']['mode']==mode]
        assert len(group)==total and len({r['config']['seed'] for r in group})==12
        assert [sum(r['runs'][p]['passed'] for r in group) for p in ('auto','traverse')]==[old,new]
    banks=[r for r in fresh if r['config']['mode']=='crossing']
    for angle,passed in [(6,4),(10,4),(12,4),(14,2),(15,3),(18,0)]:
        group=[r for r in banks if abs(r['config']['height'])==angle]
        assert len(group)==4 and len({r['config']['seed'] for r in group})==2
        for seed in {r['config']['seed'] for r in group}:
            configs=[r['config'] for r in group if r['config']['seed']==seed]
            assert {c['height'] for c in configs}=={-angle,angle}
            assert {k:v for k,v in configs[0].items() if k!='height'}=={k:v for k,v in configs[1].items() if k!='height'}
        assert sum(r['runs']['traverse']['passed'] for r in group)==passed
    demo=next(r['runs'] for r in previous if r['config']['seed']==134087)
    assert demo['auto']['cutout']['joint']==5 and not demo['auto']['passed']
    assert demo['traverse']['passed'] and 55<demo['traverse']['exit_s']<56
    assert [demo[k]['max_lateral_mm'] for k in ('auto','traverse')]==[344,143]
    assert cycle['cases']['traverse_gait']['frames']==601 and 'id="bankCourse"' in html
    subprocess.run(['node',str(ROOT/'checks/check_traverse_replay.mjs')],check=True)

def verify_descent(html,firm):
    import tempfile
    report=json.loads((ROOT/'checks/descent.json').read_bytes())
    browser=json.loads((ROOT/'checks/descent_browser.json').read_bytes())
    assert not report['physical_tests'] and not browser['physical_tests']
    assert browser['demonstrations']==2 and browser['arbitrary_home']
    assert all(digest(ROOT/k)==h for k,h in browser['hashes'].items())
    assert all(digest(ROOT/'lab'/k)==h for k,h in report['hashes'].items())
    assert 'id="descentDemo"' in html and 'id="descentLoss"' in html and b'TRACE READY descent-v1' not in firm.read_bytes()
    rows=report['rows']
    assert len(rows)==49 and len({(r['config']['mode'],r['config']['height'],r['config']['seed']) for r in rows})==49
    fresh=[r for r in rows if r['group']=='fresh']
    assert not {r['config']['seed'] for r in fresh} & {r['config']['seed'] for r in rows if r['group']=='development'}
    for r in rows:
        a,b=r['runs']['traverse'],r['runs']['descent']
        assert a['start']==b['start'] and len(a['start'])==64
        assert a['passed']==(not a['issues']) and b['passed']==(not b['issues'])
        assert 0<=b['max_shift_mm']<=14 and a['max_shift_mm']==0
        assert a['max_slew_deg']<3.201 and b['max_slew_deg']<3.201
        if b['first_shift']:
            first=b['first_shift']
            assert first['fore']<-.035 and first['pitch']<-.035*180/math.pi and max(first['knee_lag_deg'])>10
    for mode,n,passed in [('home',6,6),('yard',6,6),('crossing',30,20)]:
        cases=[r for r in fresh if r['config']['mode']==mode]
        assert len(cases)==n and all(sum(r['runs'][k]['passed'] for r in cases)==passed for k in ('traverse','descent'))
        if mode=='crossing':
            assert all({r['config']['height'] for r in cases if r['config']['seed']==seed} in
                       [{-v,v} for v in (10,12,14,15,18)] for seed in {r['config']['seed'] for r in cases})
            assert [sum(bool(r['runs'][k]['cutout']) for r in cases) for k in ('traverse','descent')]==[3,5]
            assert sum(r['runs']['traverse']['passed']!=r['runs']['descent']['passed'] for r in cases)==4
    with tempfile.TemporaryDirectory() as tmp:
        exe=Path(tmp)/'check_descent'
        subprocess.run(['c++','-std=c++17','-O2',str(ROOT/'checks/check_descent.cpp'),'-o',str(exe)],check=True)
        subprocess.run([exe],check=True)

def verify_bank_stride(cycle,html,firm):
    report=json.loads((ROOT/'checks/bank_stride.json').read_bytes())
    ui=json.loads((ROOT/'checks/stride_browser.json').read_bytes())
    for r,base in [(report,ROOT/'lab'),(ui,ROOT)]:
        assert r['physical_tests']==0
        for p,h in r['hashes'].items():assert digest(base/p)==h,p
    assert ui['sim_frames']==4000 and ui['hardware_fixture_frames']==601 and ui['max_fixture_delta_deg']<.01
    assert 'id="strideDemo"' in html and b'TRACE READY bank-stride-v1' in firm.read_bytes()
    assert cycle['cases']['stride_gait']['frames']==601
    fresh=[r for r in report['rows'] if r['series']=='fresh']
    dev=[r for r in report['rows'] if r['series']=='development']
    assert len(fresh)==52 and len(dev)==4 and {r['config']['seed'] for r in dev}.isdisjoint(r['config']['seed'] for r in fresh)
    for row in report['rows']:
        a,b=row['runs'].values()
        assert a['start']==b['start'] and max(a['peak_slew_deg'],b['peak_slew_deg'])<3.201
        for v in (a,b):assert v['passed']==(not v['issues']) and len(v['peak_torque_nm'])==12
    for mode in ('home','yard'):
        v=[r for r in fresh if r['config']['mode']==mode]
        assert len(v)==8 and all(all(x['passed'] for x in r['runs'].values()) for r in v)
    banks=[r for r in fresh if r['config']['mode']=='crossing' and abs(r['config']['height'])==18]
    assert len(banks)==24
    for seed in {r['config']['seed'] for r in banks}:
        assert {r['config']['height'] for r in banks if r['config']['seed']==seed}=={-18,18}
    for gait,ok,off,cuts in [('traverse-v1',8,7,13),('bank-stride-v1',19,0,5)]:
        vs=[r['runs'][gait] for r in banks]
        assert sum(v['passed'] for v in vs)==ok and sum(v['cutout'] is not None for v in vs)==cuts
        assert sum(v['first_foot_off_edge_s'] is not None for v in vs)==off and all(v['weighted_slip_mm_s']>0 for v in vs)
    assert all(r['config']['voltage']==10.5 for r in banks if not r['runs']['bank-stride-v1']['passed'])
    sweep=json.loads((ROOT/'checks/bank_stride_voltage.json').read_bytes())
    assert sweep['physical_tests']==0 and len(sweep['rows'])==8
    for path,h in sweep['hashes'].items():assert digest(ROOT/'lab'/path)==h,path
    for row in sweep['rows']:
        reference=next(r for r in banks if r['config']['seed']==row['config']['seed'] and r['config']['height']==row['config']['height'])
        cases=row['results']
        assert [v['voltage'] for v in cases]==[10.5,11.1,11.7]
        assert all(v['start']==reference['runs']['bank-stride-v1']['start'] for v in cases)
        assert cases[0]['forward_mm']==reference['runs']['bank-stride-v1']['forward_mm']
        for v in cases:
            stop=v['tracking_stop']
            if stop:assert stop['window_frames']==20 and stop['min_error_deg']>23
    assert [sum(row['results'][i]['passed'] for row in sweep['rows']) for i in range(3)]==[3,6,8]
    subprocess.run(['node',str(ROOT/'checks/check_pad_slip.mjs')],check=True)
    subprocess.run(['node',str(ROOT/'checks/check_traverse_replay.mjs'),'stride'],check=True)


def verify_video():
    report=json.loads((ROOT/'checks/video_tracking.json').read_text())
    ui=json.loads((ROOT/'checks/video_browser.json').read_text())
    for r in [report,ui]:
        assert r['physical_tests']==0
        for path,expected in r['hashes'].items():assert digest(ROOT/path)==expected,path
    track=json.loads((ROOT/'checks/video_example.json').read_text())
    assert track['trace_sha256']==digest(ROOT/'checks/video_example_trace.json')
    assert report['visible_accepted']+report['occluded_rejected']+report['other_rejected']==len(track['samples'])
    assert report['occluded_rejected']>=12 and report['position_p95_mm']<4
    assert ui['transports']==['usb','wifi'] and ui['rejected_wrong_run']
    assert abs(ui['synthetic_math']['auto_shift_s']+1.32)<.05 and ui['synthetic_math']['gap_segments']==3


def validate(check_only=False):
    verify_video()
    html=(ROOT/'Terrain_Lab.html').read_text()
    shared = [
        'index.html', 'BUDGET_RU.md', 'media/fs90-terrain-preview.webp', 'media/st3215-terrain-preview.webp',
        'simulator/FS90_Lab.html', 'simulator/model-switch.mjs', 'simulator/course-links.mjs', 'simulator/project.css',
        'simulator/camera-follow.mjs',
        'checks/check_model_switch.py', 'checks/check_courses.py', 'checks/check_camera.py', 'checks/front_terrain.json',
    ]
    shared.extend('simulator/src/'+n for n in ['physics.mjs', 'loads.mjs', 'threshold.mjs', 'gait.json'])
    for name in shared:
        assert (ROOT.parent/name).is_file(), name
    assert 'href="../simulator/FS90_Lab.html#adaptive"' in html
    compact = (ROOT.parent/'simulator/FS90_Lab.html').read_text()
    assert 'href="../terrain_lab/Terrain_Lab.html"' in compact
    assert 'href="../index.html?model=terrain"' in html and 'href="../index.html?model=compact"' in compact
    launcher = (ROOT.parent/'index.html').read_text()
    theme = (ROOT.parent/'simulator/project.css').read_text()
    assert '<link rel="stylesheet" href="simulator/project.css">' in launcher
    for page in (html, compact):
        assert '<style id="project-theme">' + theme + '</style>' in page
    turn = json.loads((ROOT/'checks/shoulder_turns.json').read_text())
    assert turn['physical_trials'] == 0 and turn['duration_s'] == 6
    assert turn['after_html_sha256'] == digest(ROOT/'Terrain_Lab.html')
    assert turn['policy_sha256'] == digest(ROOT/'lab/arm-start.wasm')
    assert set(turn['after']) == {'stand','forward','left','right'}
    assert 'http-equiv="refresh"' not in launcher.lower()
    assert set(re.findall(r'<img\b[^>]*\bsrc="([^"]+)"', launcher)) == {
        'media/fs90-terrain-preview.webp', 'media/st3215-terrain-preview.webp',
    }
    for tag,file in [('mj','lab/node_modules/@mujoco/mujoco/mujoco.wasm'),('policy','lab/policy.wasm'),('bankStance','lab/bank-stance.wasm'),('bankStop','lab/bank-stop.wasm'),('armStartWasm','lab/arm-start.wasm'),('swingWasm','lab/swing-clearance.wasm'),('edgeWasm','lab/edge-swing.wasm'),('crawlWasm','lab/crawl.wasm'),('autoWasm','lab/terrain-auto.wasm'),('traverseWasm','lab/traverse.wasm'),('descentWasm','lab/descent.wasm'),('strideWasm','lab/bank-stride.wasm'),('radioWasm','lab/radio.wasm'),('legPolicy','lab/leg-test.wasm'),('before','checks/fixtures/before_clearance.wasm'),('rangeOld','checks/fixtures/before_range_reference.wasm'),('stepOld','checks/fixtures/before_support_step.wasm'),('balanceOld','checks/fixtures/before_support_balance.wasm'),('cad','mechanics/assembly.glb'),('shoulderCad','mechanics/shoulder_fixture.glb')]:
        s=re.search(f'id="{tag}">([^<]+)</script>',html).group(1)
        assert gzip.decompress(base64.b64decode(s))==(ROOT/file).read_bytes(),tag
    assert all(x not in html for x in ['@@JS@@','@@MJ@@','@@POLICY@@','@@CAD@@'])
    reports={}
    for file in ['load_arm','service_deck','sensor_mounts','body_frame','thigh','shoulder']:
        v=json.loads((ROOT/f'checks/{file}.json').read_text())
        for r in v if isinstance(v,list) else [v]:reports[r['project_sha256']]=r
    projects=list((ROOT/'mechanics/print').glob('*_P1S.3mf'));assert len(projects)==len(reports)==10
    for path in projects:
        rep=reports[digest(path)];name=path.name.split('_P1S.')[0]
        mesh=trimesh.load_mesh(path.with_name(name+'.stl'))
        assert mesh.is_volume and mesh.is_winding_consistent and mesh.nondegenerate_faces(height=1e-7).all() and len(mesh.split(only_watertight=False))==1
        model=json.loads((ROOT/'checks'/(path.stem+'_slice.json')).read_text())
        assert len(model['sliced_plates'])==1 and model['return_code']==0 and not model['sliced_plates'][0]['warning_message']
        with ZipFile(path) as z:
            assert z.testzip() is None and len(ET.fromstring(z.read('Metadata/model_settings.config')).findall('.//plate/model_instance'))==1
        with ZipFile(path.with_name(path.stem+'.gcode.3mf')) as z:
            assert z.testzip() is None and z.getinfo('Metadata/plate_1.gcode').file_size>20000
    firm=ROOT/'controller/Terrain_ESP32_4MB.bin'
    full=firm.read_bytes()
    assert b'TRACE READY support-step-v2' in full
    assert b'TRACE READY bank-stop-v1' in full
    assert b'ARMPOSE' in full and b'ERR ARM motion or stale IMU' in full
    assert b'TRACE READY bank-stance-v1' in full and b'ERR GAIT requires torque off' in full
    assert all(s in full for s in [b'LEGTEST ',b'LEGPRESS ',b'%s READY %s %d %d',b'leg USB heartbeat'])
    assert b'GAIT STRIDE' in full and b'TRACE READY bank-stride-v1' in full
    assert b'GAIT TRAVERSE' in full and b'TRACE READY traverse-v1' in full
    assert b'GAIT AUTO' in full and b'TRACE READY terrain-auto-v1' in full
    assert b'GAIT CRAWL' in full and b'TRACE READY crawl-v1' in full
    assert b'GAIT EDGE' in full and b'TRACE READY edge-swing-v1' in full
    assert b'GAIT CLEARANCE' in full and b'TRACE READY swing-clearance-v1' in full
    assert b'BTEST %d' in full and b'btest feedback' in full
    recorded_image = json.loads((ROOT/'checks/leg_press.json').read_text())['sha256']
    assert digest(firm) == recorded_image['controller/Terrain_ESP32_4MB.bin']
    local_build = ROOT/'controller/.pio/build/esp32dev'
    if local_build.is_dir():
        for offset,rel in [(0x1000,'bootloader.bin'),(0x8000,'partitions.bin'),(0x10000,'firmware.bin')]:
            part=(local_build/rel).read_bytes()
            if rel=='bootloader.bin':assert full[offset]==0xe9 and full[offset+32:offset+96]==part[32:96]
            else:assert full[offset:offset+len(part)]==part
    assert len(json.loads((ROOT/'checks/routes.json').read_text())['runs'])==42
    assert len(json.loads((ROOT/'checks/sensitivity.json').read_text()))==36
    assert len(json.loads((ROOT/'checks/acceptance.json').read_text())['combined_routes'])==24
    paired=json.loads((ROOT/'checks/clearance_trials.json').read_text())
    assert paired['sha256']=={'before':digest(ROOT/'checks/fixtures/before_clearance.wasm'),'current':digest(ROOT/'checks/fixtures/before_support_step.wasm')}
    assert len(paired['previous_frame_regression'])==2
    for case in paired['previous_frame_regression']:
        assert not case['before']['passed']
        for rev in ['before','current']:
            result=case[rev]
            assert result['passed']==(not result['issues']) and (not result['cutout'] or not result['passed'])
    assert len(paired['runs'])==50
    assert len({(r['config']['mode'],r['config']['seed']) for r in paired['runs'] if r['config']['varied']})==48
    validation=json.loads((ROOT/'checks/terrain_validation.json').read_text())
    for key,f in [('policy_sha256','checks/fixtures/before_support_step.wasm'),('inertia_sha256','lab/src/inertia.json'),('geometry_sha256','lab/src/geometry.json')]:
        assert validation[key]==digest(ROOT/f)
    assert len(validation['runs'])==24
    for mode in ['home','yard']:
        fresh={r['settings']['seed'] for r in validation['runs'] if r['settings']['mode']==mode}
        old={r['config']['seed'] for r in paired['runs'] if r['config']['mode']==mode}
        assert len(fresh)==12 and not (old & fresh)
    differential=json.loads((ROOT/'checks/range_reference.json').read_text())
    assert differential['hashes']=={'prior':digest(ROOT/'checks/fixtures/before_range_reference.wasm'),'current':digest(ROOT/'checks/fixtures/before_support_step.wasm')}
    assert differential['geometry_sha256']==digest(ROOT/'lab/src/geometry.json') and differential['inertia_sha256']==digest(ROOT/'lab/src/inertia.json')
    cases=differential['pairs']
    assert [sum(p['group']==g for p in cases) for g in ['known','new','flat','bank_exit','holdout']]==[6,16,12,1,24]
    regression=next(p for p in cases if p['group']=='known' and p['config']['seed']==269)
    assert not regression['prior']['passed'] and regression['current']['passed'] and regression['current']['diagnostic']['first_high_step']['reason']==8
    assert all(p['current']['passed'] for p in cases if p['group']=='flat')
    support=json.loads((ROOT/'checks/support_trials.json').read_text())
    assert support['hashes']=={'before':digest(ROOT/'checks/fixtures/before_support_balance.wasm'),'current':digest(ROOT/'checks/fixtures/before_support_step.wasm')}
    for key,path in [('geometry','geometry'),('inertia','inertia')]:
        assert support[key+'_sha256']==digest(ROOT/('lab/src/'+path+'.json'))
    cases=support['pairs']
    groups=['sill','bank','holdout_slope','holdout_course','final_slope','final_course']
    assert [sum(r['group']==g for r in cases) for g in groups]==[1,16,24,24,24,24]
    assert len({(r['group'],r['config']['mode'],r['config']['height'],r['config']['seed']) for r in cases})==len(cases)
    assert not {r['config']['seed'] for r in cases if r['group'].startswith('final_')} & {r['config']['seed'] for r in cases if not r['group'].startswith('final_')}
    for case in cases:
        for rev in ['before','current']:
            v=case[rev]
            assert v['passed']==(not v['issues']) and not (v['passed'] and v['cutout'])
            if v['passed'] and case['config']['mode']=='incline':
                assert v['seconds']==18 and v['forward_mm']>=600 and v['max_lateral_mm']<=230 and not v['off_face'] and v['loaded_foot_samples']>0
                if rev=='current':assert v['estimated_samples']>0 and v['ground_angle_abs_error_deg']['median']<4
    assert not cases[0]['before']['passed'] and cases[0]['current']['passed']
    bank=next(r for r in cases if r['group']=='bank' and r['config']['seed']==12 and r['config']['height']==12)
    assert bank['before']['cutout']['joint']==5 and bank['current']['passed']
    observer=json.loads((ROOT/'checks/feedback.json').read_text())['support_observer']
    assert observer['imu_loss_invalidated'] and observer['disagreement_expired']
    replay=json.loads((ROOT/'checks/native_replay.json').read_text())
    assert replay['frames']==1800 and replay['relative_edge_frames']>0 and replay['decision_differences']==0 and replay['max_reference_difference_mm']<.02
    assert replay['surface_frames']>0 and max(replay['max_surface_difference_deg'],replay['max_heading_difference_deg'])<.01
    guard=json.loads((ROOT/'checks/drive_guard.json').read_text())
    assert guard['mismatches']==0 and guard['recorded_frames']==replay['frames']
    cycle=json.loads((ROOT/'checks/control_cycle.json').read_text())
    verify_arm_start(cycle)
    verify_knee_cadence(cycle)
    verify_contact_loads()
    verify_swing(cycle)
    verify_edge(cycle)
    verify_auto_gait(cycle,html)
    verify_traverse(cycle,html)
    verify_descent(html,firm)
    verify_bank_stride(cycle,html,firm)
    report=json.loads((ROOT/'checks/crawl_routes.json').read_text())
    assert not report['physical_tests'] and all(digest(ROOT/'lab'/p)==h for p,h in report['hashes'].items())
    rows=report['rows']
    assert len(rows)==37 and all(r['runs']['edge']['start']==r['runs']['crawl']['start'] for r in rows)
    moves=report['maneuvers']
    assert {(m['axis'],m['sign']) for m in moves}=={(axis,sign) for axis in ['forward','side','yaw'] for sign in [-1,1]}
    assert all(m['seconds']==8 and m['sign']*m[{'forward':'forward_mm','side':'side_mm','yaw':'yaw_deg'}[m['axis']]]>40 for m in moves)
    for mode in ['home','yard']:
        holdout=[r for r in rows if r['series']=='validation' and r['config']['mode']==mode]
        assert len({r['config']['seed'] for r in holdout})==12 and all(r['runs']['crawl']['passed'] for r in holdout)
    assert all(r['runs']['crawl']['max_planned_swing']==1 for r in rows)
    steep=[r for r in rows if r['series']=='bank' and abs(r['config']['height'])==18]
    assert len(steep)==2 and all(r['runs']['edge']['passed'] and r['runs']['crawl']['cutout']['reason']=='tracking' for r in steep)
    detail=next(r for r in rows if 'near_failure' in r)
    assert detail['runs']['edge']['cutout']['joint']==5 and detail['runs']['crawl']['passed']
    assert detail['near_failure']['edge']['at_positive_limit']==20 and detail['near_failure']['crawl']['at_positive_limit']==0
    assert cycle['cases']['crawl_gait']['last_cycle']['outcome']==6
    subprocess.run(['node',str(ROOT/'checks/check_crawl_replay.mjs')],check=True)
    assert (ROOT/'controller/data/phone.html').read_bytes() in full and b'ARMED PHONE' in full
    assert all(key in cycle['cases'] for key in ('phone_loss','phone_recover','phone_fault','phone_usb'))
    phone=json.loads((ROOT/'checks/radio_control.json').read_bytes())
    wireless=json.loads((ROOT/'checks/radio_phone_run.json').read_bytes())
    assert wireless['stride_frames']>10 and wireless['stride_max_angle_error_deg']<.01
    assert all(digest(ROOT/key)==h for r in [phone,wireless] for key,h in r['sha256'].items())
    assert phone['physical_tests']==wireless['physical_trials']==0 and phone['ring_frames']==128
    assert [c['mode'] for c in phone['captures']]==['phone_capture','phone_capture_knee']
    assert all(c['fields_equal_usb'] and c['frames']>50 for c in phone['captures'])
    assert wireless['loss_end']=='radio heartbeat' and wireless['loss_frames']>=50
    assert 0<wireless['partial_frames']<wireless['partial_total']-128 and wireless['normal_frames']>10
    assert not wireless['state_differences'] and wireless['max_target_error_deg']<.01 and wireless['crawl_max_angle_error_deg']<.01
    assert wireless['traverse_frames']>10 and wireless['traverse_max_angle_error_deg']<.01
    assert wireless['auto_frames']>10 and wireless['auto_max_angle_error_deg']<.01
    assert 'id="phonePanel"' in html
    verify_power(cycle)
    assert b'rail_id=%d rail_dV=%d sample_us=%lu' in full and 'id="powerPanel"' in html
    assert cycle['board_connected'] is False and cycle['period_us']==20000 and cycle['serial_line_bytes']==544
    assert all(digest(ROOT/path)==sha for path,sha in cycle['sha256'].items())
    assert cycle['cases']['nominal']['frames']==cycle['cases']['wrap']['frames']==25
    assert cycle['cases']['knee_lag']['frames']==35 and cycle['cases']['knee_lag']['last_cycle']['outcome']==3
    assert cycle['cases']['btest_ack']['messages']==['OFF bench target failed'] and cycle['cases']['btest_limit_ack']['messages']==['ERR PWM limit']
    assert cycle['cases']['bank_gait']['frames']==10
    wide=json.loads((ROOT/'checks/bank_stance.json').read_text())
    assert all(digest(ROOT/'lab'/p)==h for p,h in wide['hashes'].items())
    assert wide['physical_tests']==0 and wide['native_replay']['decision_differences']==0 and wide['native_replay']['frames']==64800
    assert wide['native_replay']['max_target_error_deg']<.01
    for group,n in [('development',8),('new_steep',16),('new_mild',16),('new_home',8),('new_yard',8)]:
        cases=[r for r in wide['pairs'] if r['group']==group]
        assert len(cases)==n and wide['summary'][group]=={'n':n,**{k:sum(r['profiles'][k]['passed'] for r in cases) for k in ('normal','bank')}}
    assert wide['summary']['new_steep']==dict(n=16,normal=0,bank=13)
    assert {(r['action'],r['config']['height']) for r in wide['maneuvers']}=={(a,h) for a in ('stand','turn','resume') for h in (-18,18)}
    for r in wide['maneuvers']:assert [k['time_s'] for k in r['poses']]==[5,6,8,9,18]
    assert not {r['config']['seed'] for r in wide['pairs'] if r['group']=='development'} & {r['config']['seed'] for r in wide['pairs'] if r['group']!='development'}
    press=json.loads((ROOT/'checks/leg_press.json').read_text())
    assert press['physical_tests']==0 and all(digest(ROOT/k)==v for k,v in press['sha256'].items())
    assert press['usb']['samples']==201 and press['usb']['maximum_gap_s']<.35
    assert {(v['leg'],v['shoulder']) for v in press['runs']}=={(l,h) for l in ('FL','FR','RL','RR') for h in ('printed','metal')}
    assert all(3<v['hold_n']<6 and v['max_force_difference_n']<.002 for v in press['runs'])
    route=json.loads((ROOT/'checks/press_route.json').read_text())
    assert all(digest(ROOT/'lab'/k)==v for k,v in route['hashes'].items())
    assert route['physical_tests']==0 and len(route['rows'])==5 and all(len(r['force_z_n'])==20 for r in route['rows'])
    leg_io=json.loads((ROOT/'checks/leg_test.json').read_text())
    leg_scene=json.loads((ROOT/'checks/leg_fixture.json').read_text())
    assert all(not data['physical_tests'] and all(digest(ROOT/k)==h for k,h in data['sha256'].items()) for data in (leg_io,leg_scene))
    assert leg_io['cli']['samples']==201 and leg_io['cli']['maximum_gap_s']<.35
    assert all(leg_io['cases'][k]['samples']==201 for k in ['FL','FR','RL','RR'])
    assert len(leg_scene['runs'])==32 and len({(r['leg'],r['condition'],r['shoulder']) for r in leg_scene['runs']})==32
    teach=json.loads((ROOT/'checks/teach.json').read_text())
    teach_ui=json.loads((ROOT/'checks/teach_browser.json').read_text())
    neutral=json.loads((ROOT/'checks/neutral_template.json').read_text())
    for data in (teach,teach_ui,neutral):
        assert data['physical_tests']==0 and all(digest(ROOT/k)==h for k,h in data['hashes'].items())
    assert b'TEACH READY %s' in firm.read_bytes() and 'id="legTeach"' in html and 'id="teachPanel"' in html
    assert teach['servo_target_writes']==teach['torque_enables']==0
    assert len({tuple(c['signs']) for c in teach['cases']})==8 and len({c['leg'] for c in teach['cases']})==4
    assert teach_ui['guide_poses']==56 and teach_ui['recorded_poses']==7 and teach_ui['max_foot_error_mm']<.4
    assert [p['leg'] for p in neutral['pages']]==['FL','FR','RL','RR']
    assert all(abs(p['horizontal_scale_mm']-50)<=.21 and abs(p['vertical_scale_mm']-20)<=.21
               and p['max_landmark_error_mm']<.02 for p in neutral['pages'])
    shell_fit=json.loads((ROOT/'checks/shoulder_fit.json').read_text())
    shell_layers=json.loads((ROOT/'checks/shoulder_layers.json').read_text())
    shoulder=json.loads((ROOT/'lab/src/shoulder-inertia.json').read_text())
    assert shell_fit['stl_sha256']==digest(ROOT/'mechanics/print/ST3215_Shoulder.stl') and shell_fit['physical_tests']==0
    assert len(shell_fit['legs'])==4 and all(r['chassis_roll_continuous_gap_mm']>.1 and r['hip_thigh_continuous_gap_mm']>.1 for r in shell_fit['legs'])
    assert shoulder['printed_g']==shell_layers['printed_part_g'] and not shell_layers['sacrificial_support_g']
    assert shoulder['estimated_full_kg']>1.34 and not any(shell_layers['support_segments_in_gauges'].values())
    assert len(trimesh.load_scene(ROOT/'mechanics/shoulder_fixture.glb').geometry)==4
    route_file=ROOT/'checks/shoulder_routes.json'
    shell_routes=json.loads(route_file.read_text())
    assert shell_routes['physical_trials']==0 and shell_routes['mass_kg']['printed']==shoulder['estimated_full_kg']
    verify_cad_inputs(ROOT/'lab', shell_routes['hashes'])
    assert set(shell_routes['models'])=={'metal','printed'}
    for checks in shell_routes['models'].values():
        assert len(checks)==4 and all(c['probe_contact'] and c['max_world_error_mm']<.001 and c['max_inertia_error_kg_m2']<1e-10 for c in checks)
    cases=shell_routes['cases']
    assert len({(c['config']['mode'],c['config']['seed']) for c in cases})==len(cases)==26
    for c in cases:
        assert set(c['runs'])=={'printed','metal','metal_equal_mass'} and len({r['terrain_sha256'] for r in c['runs'].values()})==1
        for r in c['runs'].values():
            assert r['passed']==(not r['issues']) and len(r['at_limit_pct'])==len(r['peak_Nm'])==12
    cadence=json.loads((ROOT/'checks/shoulder_cadence.json').read_text())
    assert cadence['routes_sha256']==digest(route_file) and cadence['supervisor_sha256']==digest(ROOT/'lab/src/cadence.mjs')
    assert cadence['candidate_hz']==.75 and len(cadence['choice'])==2
    clearances=json.loads((ROOT/'checks/leg_separation.json').read_text())
    assert not clearances['physical_tests'] and all(digest(ROOT/k)==v for k,v in clearances['sources'].items())
    selection={(c['config']['mode'],c['config']['seed']):c['samples'] for c in cadence['choice']}
    park=[c for c in clearances['cases'] if c['config']['revision']=='bank-stop-v1']
    swing=[c for c in clearances['cases'] if c['config']['revision']=='swing-clearance-v1']
    edge=[c for c in clearances['cases'] if c['config']['revision']=='edge-swing-v1']
    crawl=[c for c in clearances['cases'] if c['config']['revision']=='crawl-v1']
    auto=[c for c in clearances['cases'] if c['config']['revision']=='terrain-auto-v1']
    assert len(park)==4 and len(swing)==2 and len(edge)==4 and len(clearances['cases'])==26
    traverse=[c for c in clearances['cases'] if c['config']['revision']=='traverse-v1']
    descent=[c for c in clearances['cases'] if c['config']['revision']=='descent-v1']
    stride=[c for c in clearances['cases'] if c['config']['revision']=='bank-stride-v1']
    assert len(stride)==3 and all(c['minimum_separation_lower_mm']>0 for c in stride)
    assert all(c['passed']==(c['config']['seed']!=324241) for c in stride)
    assert len(descent)==3 and {c['config']['seed'] for c in descent}=={193478,247803,248308}
    assert all(c['minimum_separation_lower_mm']>0 and c['passed']==(c['config']['seed']!=247803) for c in descent)
    assert len(traverse)==3 and {(c['config']['height'],c['config']['seed']) for c in traverse}=={(15,134087),(-18,102139),(-18,193950)}
    assert all(c['minimum_separation_lower_mm']>0 and c['passed']==(c['config']['seed']!=193950) for c in traverse)
    assert len(auto)==3 and {(c['config']['height'],c['config']['seed']) for c in auto}=={(-12,102139),(12,102161),(18,134093)}
    for case in auto:
        assert case['samples']==40001 and case['minimum_separation_lower_mm']>0
        assert case['passed']==(abs(case['config']['height'])==12)
    assert len(crawl)==4 and {c['config']['seed'] for c in crawl}=={82009,82021,52237,91139}
    assert all(c['passed'] and c['samples']==18001 and c['minimum_separation_lower_mm']>0 for c in crawl)
    assert {c['config']['seed'] for c in edge}=={82009,82021,52237,91153}
    assert all(c['minimum_separation_lower_mm']>0 and c['passed']==(c['config']['seed']!=91153) for c in edge)
    assert {(c['config']['mode'],c['config']['seed'],c['hz']) for c in park}=={
        (mode,seed,hz) for mode,seed in selection for hz in [0,.75]}
    assert {c['config']['seed'] for c in swing}=={52237,73127}
    for c in park:
        sample=selection[c['config']['mode'],c['config']['seed']][str(c['hz'])]
        assert c['passed']==sample['passed'] and c['minimum_separation_lower_mm']>8
    for c in clearances['cases']:
        assert c['timestep_s']==.002 and c['samples']>5000 and c['link_pairs']==54
    assert all(c['passed'] and c['samples']==18001 and c['minimum_separation_lower_mm']>0 for c in swing)
    assert all(not c['samples']['0']['passed'] and c['samples']['0.75']['passed'] for c in cadence['choice'])
    assert len(cadence['cases'])==48 and not cadence['physical_tests']
    known={c['config']['seed'] for c in cases}
    assert all(c['config']['seed'] not in known for c in cadence['cases'] if c['series']=='fresh')
    for series in ['previous_other','fresh']:
        for mode in ['home','yard']:
            rows=[x for x in cadence['cases'] if x['series']==series and x['config']['mode']==mode]
            assert len(rows)==12
            counts=cadence['counts'][series+'_'+mode]
            assert all(counts[k]==sum(c[k]['passed'] for c in rows) for k in ['auto','fixed'])
    grip=json.loads((ROOT/'checks/foot_grip.json').read_text())
    assert grip['physical_trials']==0 and all(digest(ROOT/'lab'/k)==v for k,v in grip['hashes'].items())
    assert len(grip['pulls'])==24 and len(grip['cases'])==11
    assert {s['material'] for c in grip['cases'] for s in c['profile']['samples']}=={'tile','rug','sill','soil','stone','slope','seam','slick','base'}
    for pull in grip['pulls']:
        ratio=math.sqrt(.5) if pull['cone']=='pyramidal' and pull['angle_deg']==45 else 1
        assert abs(pull['effective_mu']-pull['mu']*ratio)<.01 and abs(pull['mean_speed_m_s']-.03)<.0005
    for case in grip['cases']:
        runs=case['runs']
        assert set(runs)=={'stock','matched','measured','matched_elliptic','measured_elliptic'}
        assert len({r['course_sha256'] for r in runs.values()})==1 and runs['stock']['pairs']==0
        assert len({r['pairs'] for k,r in runs.items() if k!='stock'})==1 and runs['measured']['pairs']>=4
        for sample in case['profile']['samples']:
            values=sorted(f/sample['normal_g'] for f in sample['pull_gf'])
            for k in ['measured','measured_elliptic']:
                observed=runs[k]['observed'].get(sample['material'])
                if k=='measured':assert observed and observed['contacts']>0
                if observed:assert abs(observed['min']-values[1])<1e-8 and abs(observed['max']-values[1])<1e-8
    for r in leg_scene['runs']:
        axis=['free','roll','hip','knee'].index(r['condition'])
        if axis:
            servo=3*['FL','FR','RL','RR'].index(r['leg'])+axis
            assert r['end']=='leg tracking id='+str(servo) and r['samples']<201
        else:assert r['samples']==201 and r['end']=='leg complete' and r['peak_foot_error_mm']<3
        assert r['cad_encoder_error_mm']<.5 and r['firmware_setpoint_error_deg']<.006
    stance=json.loads((ROOT/'checks/stance.json').read_text())
    assert len(stance['cases'])==12 and all(digest(ROOT/'lab'/p)==h for p,h in stance['provenance'].items())
    fit=json.loads((ROOT/'checks/render_fit.json').read_text())
    verify_cad_inputs(ROOT, fit['sha256'])
    assert len(fit['legs'])==4
    assert all(max(row.values())<.002 for row in fit['legs'].values())
    wire=json.loads((ROOT/'checks/knee_lead.json').read_text())
    assert wire['physical_tests']==0
    verify_cad_inputs(ROOT, wire['sha256'])
    assert set(wire['profiles'])=={'short','standard'}
    template=ROOT/'mechanics/knee_lead_template.pdf'
    for page,profile in enumerate(['standard','short'],1):
        run=wire['profiles'][profile]
        assert run['sampled_min_bend_radius_mm']>8. and len(run['legs'])==4
        for row in run['legs']:
            assert row['knee']['lower_bound_mm']>.98 and row['shoulder']['lower_bound_mm']>.99
            assert row['body']['lower_bound_mm']>=3. and row['plug_insertion_gap_mm']>.4
        args=['-f',str(page),'-l',str(page)]
        text=subprocess.check_output(['pdftotext',*args,'-layout',template,'-']).decode()
        for key in ['free_length_mm','mark_from_hip_plug_mm']:
            assert f"{run[key]:.1f}".replace('.',',') in text
        assert 'Контрольные 50 мм' in text
        pixels=np.asarray(Image.open(io.BytesIO(subprocess.check_output(
            ['pdftoppm',*args,'-r','127','-singlefile','-gray',template]))))
        # 127 dpi gives five pixels per millimetre. Measure the physical calibration line on each A4 page.
        assert np.max(np.abs(np.array(pixels.shape)-[1485,1050]))<=1
        ink=np.flatnonzero((pixels[1373:1377,:375]<150).any(axis=0))
        assert 249<=ink[-1]-ink[0]<=252 and len(ink)>248
    wide_file=ROOT/'checks/wide_bank_trace.json'
    wide_fit=json.loads((ROOT/'checks/wide_bank_fit.json').read_text())
    assert wide_fit['trace_sha256']==digest(wide_file) and wide_fit['frames']==450 and not wide_fit['intersections_mm3']
    wide_trace=json.loads(wide_file.read_text())
    assert wide_trace['config']['revision']=='bank-stance-v1' and len(wide_trace['frames'])==900 and all(len(f['support'])==4 for f in wide_trace['frames'])
    assert cycle['cases']['park_stop']['frames']==15
    brakes=json.loads((ROOT/'checks/braking.json').read_text())
    assert all(digest(ROOT/'lab'/p)==h for p,h in brakes['hashes'].items())
    assert brakes['physical_tests']==0 and brakes['replay']['frames']>50000 and brakes['replay']['decision_differences']==0 and brakes['replay']['max_angle_error_deg']<.01
    assert len(brakes['cases'])==28 and len(brakes['maneuvers'])==10 and len(brakes['block'])==6
    fresh=[c for c in brakes['cases'] if c['group']=='fresh']
    assert len(fresh)==16 and not {c['config']['seed'] for c in fresh} & {c['config']['seed'] for c in brakes['cases'] if c['group']=='development'}
    for branch in ['0','2']:
        early={p:[] for p in ['bank-stop','bank-stance']}
        for c in fresh:
            for p in early:
                r=c['profiles'][p][branch]
                assert not r['cutout'] and not r['fallen'] and r['score']['duration_s']>12.99
                assert r['four_feet_frames']==r['late_frames'] and r['late_frames']>=499
                early[p].append(r['score']['segments'][0]['distance_mm'])
        assert sum(early['bank-stop'])<sum(early['bank-stance'])*.6
    stop_trace=ROOT/'checks/bank_stop_trace.json'
    stop=json.loads(stop_trace.read_text())
    assert stop['config']['revision']=='bank-stop-v1' and len(stop['frames'])==901 and stop['frames'][250]['command']['forward']==0
    brake_fit=json.loads((ROOT/'checks/bank_stop_fit.json').read_text())
    assert brake_fit['trace_sha256']==digest(stop_trace) and brake_fit['frames']==451 and not brake_fit['intersections_mm3']
    check=json.loads((ROOT/'checks/bank_stop_acceptance.json').read_text())
    assert len(check['combined_routes'])==24 and all(r['settings']['revision']=='bank-stop-v1' for r in check['combined_routes'])
    assert check['faults']['restrained']['state']==3 and check['faults']['imu']['state']==5
    bench_sample=json.loads((ROOT/'checks/bench_example.json').read_text())
    bench=json.loads((ROOT/'checks/bench.json').read_text())
    assert bench['physical_tests']==0 and bench_sample['source']=='synthetic' and bench_sample['end']=='btest complete'
    assert bench_sample['pwm_limit']==270 and len(bench_sample['samples'])==len(cycle['cases']['btest_lift']['messages'])-2
    assert all(digest(ROOT/'lab'/name)==value for name,value in bench['digest'].items())
    assert not bench['budget']['reasons'] and .43<bench['budget']['torqueNm']<.44 and 50<bench['budget']['speedDps']<52
    assert len(bench['runs'])==4 and all(r['profiles']['example']['peak_nm']<=bench['budget']['torqueNm']+1e-6 for r in bench['runs'])
    assert len(bench['printed_runs'])==4 and all(r['config']['shoulder']=='printed' and r['profiles']['example']['peak_nm']<=bench['budget']['torqueNm']+1e-6 for r in bench['printed_runs'])
    assert [cycle['cases'][k]['last_cycle']['outcome'] for k in ['late','slow_tx','imu','joint']]==[14,15,13,5]
    assert cycle['cadence_frames_compared']>=150 and cycle['cases']['group_auto']['frames']==37
    assert cycle['group_request_bytes']==20 and cycle['group_replies_bytes']==168
    assert cycle['cases']['group_walk']['frames']==25 and cycle['cases']['group_timing']['messages'][-1].startswith('TIMING samples=100 complete12=100')
    sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
    if not (sdk/'SCS.cpp').is_file():sdk=ROOT/'checks/fixtures/ftservo'
    assert cycle['sdk_transport_sha256']==digest(sdk/'SCS.cpp')
    bus=json.loads((ROOT/'checks/bus_trials.json').read_text())
    paths={'policy':'../checks/fixtures/before_support_step.wasm','run':'src/run.mjs','world':'src/world.mjs','geometry':'src/geometry.json','inertia':'src/inertia.json'}
    assert {k:digest(ROOT/'lab'/path) for k,path in paths.items()}==bus['hashes']
    assert bus['deadline']=={'reason':'deadline_before_target','time_s':.02}
    assert bus['checked_joint_samples']==1200 and bus['different_from_release_samples']>100
    assert len(bus['pairs'])==66 and bus['original_count']==34 and bus['group_joint_samples']==1440
    for i,r in enumerate(bus['pairs']):
        labels={'5','2.5/reply','2.5/request'}
        if i<34:labels|={'0','12'}
        if i<2:labels|={'5/reply','5/request'}
        assert set(r['profiles'])==labels
    freq=json.loads((ROOT/'checks/cadence_trials.json').read_text())
    assert freq['bus_report_sha256']==digest(ROOT/'checks/bus_trials.json') and freq['policy_sha256']==digest(ROOT/'checks/fixtures/before_support_step.wasm')
    assert freq['cadence_sha256']==digest(ROOT/'lab/src/cadence.mjs') and freq['group_sample']=='reply' and freq['scan_ms']==2.5
    assert [sum(r['series']==g for r in freq['pairs']) for g in ['development','reserved','final']]==[16,32,32]
    assert all(set(r['profiles'])=={'0','0.65','0.85'} for r in freq['pairs'])
    for group in ['development','reserved','final']:
        for mode in ['home','yard','incline']:
            cases=[r for r in freq['pairs'] if r['series']==group and r['config']['mode']==mode]
            if cases:assert freq['summary'][group+'_'+mode]=={h:sum(r['profiles'][h]['passed'] for r in cases) for h in ['0','0.65','0.85']}
    step=json.loads((ROOT/'checks/support_step.json').read_text())
    archived=(ROOT/'checks/cadence_trials.json').read_bytes()
    assert step['cadence_reference_sha256']==hashlib.sha256(archived[archived.index(b'\n  "pairs": ['):]).hexdigest()
    step_paths={**paths,'current':'policy.wasm','before':'../checks/fixtures/before_support_step.wasm','cadence':'src/cadence.mjs'}
    del step_paths['policy']
    assert step['hashes']=={key:digest(ROOT/'lab'/path) for key,path in step_paths.items()}
    pairs=step['pairs']
    assert [sum(p['series']==g for p in pairs) for g in ('diagnosis','reference','fresh_single','fresh_group','extended')]==[32,32,32,32,16]
    def configs(group):
        return {(p['config']['mode'],p['config']['height'],p['config']['seed'],p['config']['mass'],p['config']['voltage']) for p in pairs if p['series']==group}
    assert configs('fresh_single')==configs('fresh_group')
    slopes=[p for p in pairs if p['config'].get('bankStart')=='surface']
    assert len(slopes)==40 and all(abs(g-1)<.05 for p in slopes for v in ('before','current') for g in p[v]['placement']['pad_gap_mm'])
    assert len([p for p in slopes if 'legacy_start' in p])==8
    for p in slopes:
        if 'legacy_start' in p:
            assert max(p['legacy_start']['placement']['pad_gap_mm'])<-8
    seen={p['config']['seed'] for p in freq['pairs']}
    assert not seen.intersection(v[2] for v in configs('fresh_single')|configs('extended'))
    for group,summary in step['summary'].items():
        for mode,counts in summary.items():
            cases=[p for p in pairs if p['series']==group and p['config']['mode']==mode]
            assert counts=={'n':len(cases),**{v:sum(p[v]['passed'] for p in cases) for v in ('before','current')}}
    faults=[p for p in pairs if 'pre_cutout' in p['before']]
    assert len(faults)==2 and {p['before']['cutout']['joint'] for p in faults}=={2,5}
    for p in faults:
        samples=p['before']['pre_cutout']
        assert len(samples)==20 and all(abs(f['measured_deg']-f['target_deg'])>23 and f['contact_n']>0 and abs(f['torque_nm']-.7)<1e-6 for f in samples)
        assert p['current']['passed'] and p['current']['cutout'] is None
    bank_trace=ROOT/'checks/loaded_bank_trace.json'
    bank_fit=json.loads((ROOT/'checks/loaded_bank_fit.json').read_text())
    assert bank_fit['trace_sha256']==digest(bank_trace) and bank_fit['frames']==450 and not bank_fit['intersections_mm3']
    bank=json.loads(bank_trace.read_text())
    assert len(bank['frames'])==900 and bank['config']['revision']=='support-step-v2' and bank['config']['height']==-15
    native=json.loads((ROOT/'checks/loaded_bank_native.json').read_text())
    assert native['frames']==900 and native['decision_differences']==0 and native['max_angle_difference_deg']<.01 and native['surface_frames']>0
    actions=json.loads((ROOT/'checks/support_step_acceptance.json').read_text())
    assert len(actions['combined_routes'])==24 and all(r['settings']['revision']=='support-step-v2' and r['settings']['scanMs']==5 for r in actions['combined_routes'])
    moves=actions['maneuvers']
    assert moves['ccw']['yaw_degrees']>0>moves['cw']['yaw_degrees'] and moves['left']['lateral_mm']>0>moves['right']['lateral_mm']
    assert moves['forward']['forward_mm']>0>moves['reverse']['forward_mm'] and not any(m['fallen'] for m in moves.values())
    assert actions['faults']['restrained']['state']==3 and actions['faults']['imu']['state']==5
    active=json.loads((ROOT/'checks/bank_stance_acceptance.json').read_text())
    assert len(active['combined_routes'])==24 and all(r['settings']['revision']=='bank-stance-v1' for r in active['combined_routes'])
    moves=active['maneuvers']
    assert moves['ccw']['yaw_degrees']>0>moves['cw']['yaw_degrees'] and moves['left']['lateral_mm']>0>moves['right']['lateral_mm']
    assert moves['forward']['forward_mm']>0>moves['reverse']['forward_mm'] and not any(m['fallen'] for m in moves.values())
    assert active['faults']['restrained']['state']==3 and active['faults']['imu']['state']==5
    motion=json.loads((ROOT/'checks/motion_fit.json').read_text())
    assert not motion['intersections_mm3'] and motion['trace_sha256']==digest(ROOT/'checks/indoor_trace.json')
    assert json.loads((ROOT/'checks/frame_fit.json').read_text())['drive_key_paths']==16
    assert len(json.loads((ROOT/'checks/frame_layers.json').read_text()))==2
    quantities={'Load_Arm':4,'Service_Deck':1,'Sensor_Deck':1,'Range_Carrier':1,'Centre_Frame':1,'Idler_Cap':2}
    grams=0.
    for name,count in quantities.items():
        sliced=json.loads((ROOT/f'checks/ST3215_{name}_P1S_slice.json').read_text())
        grams+=count*sliced['sliced_plates'][0]['filaments'][0]['main_used_g']
    thigh_layers=json.loads((ROOT/'checks/thigh_layers.json').read_text())
    assert len(thigh_layers)==2 and all(r['screw_sections']>=77 and r['connector_sections']>170 for r in thigh_layers)
    assert all(r['tie_insertion_layers']>=142 and r['support_segments_touching_gauges']['tie']==0 for r in thigh_layers)
    fitted=json.loads((ROOT/'checks/thigh_fit.json').read_text())
    assert len(fitted)==4 and all(r['knee']['continuous_lower_bound_mm']>0 and r['hip']['continuous_lower_bound_mm']>0 for r in fitted)
    grams+=sum(2*r['printed_part_g'] for r in thigh_layers)
    inertia=json.loads((ROOT/'lab/src/inertia.json').read_text())
    assert abs(sum(inertia['budget_g'].values())-1000*inertia['estimate_kg'])<.001
    verify_battery(grams,html)
    for doc in ROOT.rglob('*.md'):
        if any(k in doc.parts for k in ['node_modules','.pio','.venv','licenses']):continue
        for label,url in re.findall(r'\[([^\]]+)\]\(([^)\s]+)\)',doc.read_text()):
            if not url.startswith(('https://','http://','#')):assert (doc.parent/urlsplit(url).path).exists(),(doc.name,url)
    if check_only:
        print('Terrain release inputs verified.')
        return
    (ROOT/'checks/release.json').write_text(json.dumps(dict(offline_page_sha256=digest(ROOT/'Terrain_Lab.html'),firmware_sha256=digest(firm),default_revision='bank-stop-v1',default_shoulders='printed',default_start='checked',default_foot_placement='feet',default_release='gentle',default_cadence='slope',default_foot_profile='sphere',contact_profile_routes=27,power_routes=18,battery_routes=70,passive_leg_calibration=True,neutral_template_sha256=digest(ROOT/'mechanics/neutral_template.pdf'),wireless_control=True,wireless_trace_hz=50,bank_stride_fresh_routes=52,bank_stride_development_routes=4,external_video_tracking=True,default_pack_g=80,descent_simulation_matched_trials=49,descent_new_crossings=30,traverse_matched_trials=66,traverse_new_crossings=24,traverse_wasm_sha256=digest(ROOT/'lab/traverse.wasm'),terrain_auto_matched_trials=64,terrain_auto_wasm_sha256=digest(ROOT/'lab/terrain-auto.wasm'),bank_crossing_fresh=12,crawl_matched_trials=37,crawl_wasm_sha256=digest(ROOT/'lab/crawl.wasm'),edge_matched_trials=46,edge_runs=138,edge_wasm_sha256=digest(ROOT/'lab/edge-swing.wasm'),swing_paired_trials=79,swing_wasm_sha256=digest(ROOT/'lab/swing-clearance.wasm'),knee_cadence_trials=98,arm_wasm_sha256=digest(ROOT/'lab/arm-start.wasm'),wasm_sha256=digest(ROOT/'lab/bank-stop.wasm'),wide_wasm_sha256=digest(ROOT/'lab/bank-stance.wasm'),normal_wasm_sha256=digest(ROOT/'lab/policy.wasm'),mujoco_version=json.loads((ROOT/'checks/routes.json').read_text())['engine'],verified_print_projects=len(projects),physical_tests=0),indent=2))
    dest=ROOT/'RoboDog_Terrain_Kit.zip';tmp=dest.with_suffix('.tmp')
    with ZipFile(tmp,'w',ZIP_DEFLATED,compresslevel=7) as z:
        for p in sorted(ROOT.rglob('*')):
            rel=p.relative_to(ROOT)
            if any(a in {'.venv','.pio','node_modules','__pycache__','.DS_Store','.gitignore'} for a in rel.parts) or p in [tmp,dest] or not p.is_file():continue
            if rel == Path('mechanics/Waveshare_12DOF.step'):continue
            z.write(p,'terrain_lab/'+str(rel))
        for path in shared:
            z.write(ROOT.parent/path,path)
    with ZipFile(tmp) as z:
        names=z.namelist()
        assert z.testzip() is None and len(names)==len(set(names))
        assert {'terrain_lab/Terrain_Lab.html', *shared}.issubset(names)
    tmp.replace(dest);print(dest,round(dest.stat().st_size/1024**2,1),'MiB')
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only',action='store_true',help='validate the inputs without replacing the archive or release report')
    validate(parser.parse_args().check_only)
