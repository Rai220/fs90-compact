"""Exercise the deployed control loop with deterministic substitute I/O clocks and the USB packet decoder."""
import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'controller'))
from usb import frame

def build_fixture(build,sdk):
    for name in ('Arduino','Wire','Preferences','SCServo','VL53L4CD'):
        (build/(name+'.h')).write_text('#include "ControlIOFixture.h"\n')
    exe=build/'cycle'
    subprocess.run(['c++','-std=c++17','-O2','-I'+str(build),'-I'+str(ROOT/'checks/fixtures'),'-I'+str(ROOT/'controller/include'),
                    '-I'+str(sdk),str(sdk/'SCS.cpp'),str(ROOT/'checks/fixtures/control_cycle.cpp'),'-o',str(exe)],check=True)
    return exe

def run_checks(export=None,export_fault=None):
    results={}
    line_bytes=0
    digest=lambda path:hashlib.sha256((ROOT/path).read_bytes()).hexdigest()
    sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
    if not sdk.is_dir():sdk=ROOT/'checks/fixtures/ftservo'
    with tempfile.TemporaryDirectory() as tmp:
        build=Path(tmp)
        exe=build_fixture(build,sdk)
        for mode in ('arm_roll','arm_interrupted','arm_rotate','arm_lowg','arm_inverted','arm_nodata','arm_rocking','arm_cancel','arm_cancel_off','arm_slow_bus','arm_bad_joint','arm_final_missing','arm_fall','nominal','wrap','late','slow_tx','imu','joint','knee_lag','gap','missed_slot','backpressure','timing','missing','group_walk','group_timing','force_group','auto_partial','manual_single','group_auto',
                     'group_missing','group_status','group_checksum','group_voltage','group_overvoltage','single_voltage','group_temperature','group_position','group_duplicate','group_truncated','group_absent',
                     'phone_usb','phone_loss','phone_recover','phone_fault','knee_cadence','auto_gait','stride_gait','traverse_gait','crawl_gait','edge_gait','clearance_gait','bank_gait','park_stop','btest_lift','btest_negative','btest_pose','btest_fault','btest_stop','btest_lag','btest_ack','btest_limit_ack'):
            lines=subprocess.check_output([exe,mode],text=True).splitlines()
            trace=[line for line in lines if line.startswith(('F2 ','F3 '))]
            other=[line for line in lines if not line.startswith(('F2 ','F3 '))]
            frames=[frame(line,i) for i,line in enumerate(trace)]
            results[mode]=dict(frames=len(frames),messages=other)
            if frames:results[mode]['last_cycle']=frames[-1]['cycle']
            if mode.startswith('phone_'):
                assert not frames and len(other)==1 and ('passed' in other[0] or 'invalidated' in other[0] or 'rejected' in other[0])
            elif mode=='knee_cadence':
                assert all(len(line)+1==560 for line in trace) and 'CADENCE ACTIVE KNEE' in other
                assert frames[78]['kneeCadence']['legs']==1 and frames[88]['command']['hz']==.75
                assert all(f['kneeCadence']['legs']==0 for f in frames[115:130])
                assert frames[-1]['cycle']['outcome']==6 and frames[-1]['cutout']['reason']=='tracking'
                angles=next(l for l in other if l.startswith('ARMPOSE')).split()[1:]
                config=dict(mode='flat',seed=0,height=0,mass=1.33,voltage=10.5,revision='bank-stop-v1',
                            armPose=list(map(float,angles)),kneeCadence=True)
                capture=dict(format='terrain-trace-2',source='hardware',config=config,frames=frames,
                             capture_end='persistent joint tracking error',capture_warnings=['Сигналы датчиков и приводов заданы программно в проверке прошивки.'])
                (ROOT/'checks/knee_example.json').write_text(json.dumps(capture,separators=(',',':'))+'\n')
            elif mode.startswith('arm_'):
                poses=[list(map(float,l.split()[1:])) for l in other if l.startswith('ARMPOSE ')]
                if mode in ('arm_roll','arm_interrupted','arm_fall'):
                    assert len(poses)==1 and frames[-1]['cycle']['outcome']==13 and other[-1]=='OFF IMU/tilt'
                    assert len(frames)==(6 if mode=='arm_fall' else 2) and frames[0]['out']['valid']&1
                    results[mode]['arm_pose']=poses[0]
                    if mode=='arm_roll':
                        assert .20<poses[0][0]<.22 and abs(frames[0]['out']['roll']-poses[0][0]*180/3.14159265)<.01
                        capture=dict(format='terrain-trace-2',source='hardware',config=dict(mode='flat',seed=0,height=0,mass=1.33,
                            voltage=10.5,revision='bank-stop-v1',armPose=poses[0]),frames=frames,capture_end='IMU/tilt',
                            capture_warnings=['Пример из теста прошивки на компьютере. Датчики и шина серв воспроизведены программно.'])
                        (ROOT/'checks/arm_example.json').write_text(json.dumps(capture,indent=2)+'\n')
                else:
                    assert not poses and not frames and 'ARMED' not in other
                    expected={'arm_cancel':'OFF arm cancelled','arm_cancel_off':'OFF operator','arm_slow_bus':'ERR ARM motion or stale IMU',
                              'arm_bad_joint':'ERR final pose/feedback id=3','arm_final_missing':'ERR ARM motion or stale IMU'}
                    assert other[-1]==expected.get(mode,'ERR ARM hold stationary and level'),other
            elif mode in ('auto_gait','traverse_gait','stride_gait'):
                traverse=mode=='traverse_gait'
                revision='bank-stride-v1' if mode=='stride_gait' else 'traverse-v1' if traverse else 'terrain-auto-v1'
                assert 'TRACE READY '+revision in other and 'ERR GAIT requires torque off' in other
                assert frames[-1]['cutout']['reason']=='imu'
                changes=list(map(int,other[-1].split()[1:]))
                assert changes[0]==0 and any(90<=j<330 for j in changes) and any(j>=330 for j in changes),changes
                results[mode]['switch_frames']=changes
                pose=next(l for l in other if l.startswith('ARMPOSE')).split()[1:]
                capture=dict(format='terrain-trace-2',source='hardware',frames=frames,
                    config=dict(mode='flat',seed=0,height=0,mass=1.35,voltage=10.5,revision=revision,armPose=list(map(float,pose))),
                    capture_end='IMU/tilt',capture_warnings=['Стенд прошивки с программными датчиками и приводами.'])
                sample='stride_example.json' if mode=='stride_gait' else 'traverse_example.json' if traverse else 'auto_example.json'
                (ROOT/'checks'/sample).write_text(json.dumps(capture,separators=(',',':'))+'\n')
            elif mode in ('clearance_gait','edge_gait','crawl_gait'):
                is_edge=mode=='edge_gait'
                revision={'crawl_gait':'crawl-v1','edge_gait':'edge-swing-v1','clearance_gait':'swing-clearance-v1'}[mode]
                assert 'TRACE READY '+revision in other and 'ERR GAIT requires torque off' in other
                assert any(f['out']['state']==2 for f in frames) and frames[-1]['cycle']['outcome']==6
                pose=next(l for l in other if l.startswith('ARMPOSE')).split()[1:]
                capture=dict(format='terrain-trace-2',source='hardware',frames=frames,
                             config=dict(mode='flat',seed=0,height=0,mass=1.35,voltage=10.5,
                                         revision=revision,armPose=list(map(float,pose))),
                             capture_end='persistent joint tracking error',
                             capture_warnings=['Стенд программной проверки прошивки, датчики заданы программно.'])
                if is_edge:
                    first,last=map(int,other[-1].split()[1:])
                    assert 90<=first<120 and last==161 and not frames[last+1]['out']['valid']&4
                    results[mode]['delayed_frames_inclusive']=[first,last]
                (ROOT/'checks'/({'crawl_gait':'crawl_example.json','edge_gait':'edge_example.json','clearance_gait':'swing_example.json'}[mode])).write_text(json.dumps(capture,separators=(',',':'))+'\n')
            elif mode=='bank_gait':
                assert len(frames)==10 and other[:5]==['TRACE READY bank-stop-v1','GAIT NORMAL','TRACE READY support-step-v2','GAIT BANK','TRACE READY bank-stance-v1']
                assert 'ERR GAIT requires torque off' in other and other[-1]=='GAIT NORMAL'
            elif mode=='park_stop':
                assert len(frames)==15 and 'TRACE READY bank-stop-v1' in other and frames[8]['out']['state']==0 and frames[13]['out']['state']==1
            elif mode.startswith('btest_'):
                if mode in ('btest_pose','btest_ack','btest_limit_ack'):
                    assert other==[{'btest_pose':'ERR calibration or initial pose','btest_ack':'OFF bench target failed','btest_limit_ack':'ERR PWM limit'}[mode]]
                else:
                    end={'btest_fault':'btest feedback','btest_stop':'bench stop','btest_lag':'btest joint lag'}.get(mode,'btest complete')
                    assert other[-1]=='OFF '+end and other[0].startswith('BTEST 3 ') and other[0].endswith(' 270 1800 30')
                    samples=[line for line in other if line.startswith('B ')]
                    assert (len(samples)>=72) if end=='btest complete' else (len(samples)==7)
                    if end=='btest complete':assert int(samples[-1].split()[1])>=1460
            elif mode in ('nominal','wrap','group_walk'):
                assert len(frames)==25 and [f['cycle']['start_us'] for f in frames]==[i*20000+(0 if i%3==0 else -250) for i in range(25)]
                for f in frames:
                    c=f['cycle'];assert c['environment_us']==612 and c['feedback_us']==(2675 if mode=='group_walk' else 4740) and c['work_us']==c['feedback_us']+1652 and c['outcome']==0
                    assert f['servo']['load']==[i*10*(-1 if i%2 else 1) for i in range(1,13)]
                    assert f['servo']['voltage_v']==[round(10.2+i*.1,1) for i in range(1,13)]
                    assert f['servo']['temperature_c']==list(range(27,39))
                if mode=='nominal':
                    line_bytes=len(trace[0])+1
                    assert line_bytes==544
                    changed=trace[-1][:50]+('1' if trace[-1][50]=='0' else '0')+trace[-1][51:]
                    for bad,n in [(changed,24),(trace[-1][:-2],24),(trace[-1],25)]:
                        try:frame(bad,n)
                        except ValueError:pass
                        else:raise AssertionError('accepted damaged or out-of-sequence frame')
            elif mode=='knee_lag':
                assert len(frames)==35 and [f['cycle']['outcome'] for f in frames]==[0]*34+[3]
                assert frames[-1]['cutout']['joint']==2 and abs(frames[14]['out']['angles'][2]-frames[14]['measured'][2])<23
            elif mode=='group_auto':
                rates=[f['command']['hz'] for f in frames]
                assert len(rates)==37 and .83<rates[0]<.85 and abs(rates[24]-.65)<1e-5 and .76<rates[-1]<.78
            elif mode=='manual_single':assert frames[0]['cycle']['feedback_us']==4740
            elif mode=='group_timing':
                assert 'BUS ACTIVE GROUP' in other and 'complete12=100 bad_mask=0x000' in other[-1] and 'max_bus_us=3300' in other[-1] and 'p50_bus_us=2350 p95_bus_us=3300' in other[-1]
            elif mode in ('force_group','auto_partial'):
                assert other==['ERR GROUP feedback mask='+('0xfff' if mode=='force_group' else '0x040')]
            elif mode in ('group_voltage','group_overvoltage'):
                dv=99 if mode=='group_voltage' else 130
                assert frames==[] and len(other)==1 and other[0].startswith(f'OFF GROUP feedback mask=0x040 rail_id=7 rail_dV={dv} sample_us=')
                assert 0<int(other[0].split('sample_us=')[1])<20000
            elif mode=='single_voltage':
                assert len(frames)==45 and len(other)==1 and 'rail_id=1 rail_dV=95 sample_us=' in other[0]
                assert frames[-1]['cycle']['start_us']<int(other[0].split('sample_us=')[1])
                capture=dict(format='terrain-trace-2',source='hardware',feedback_bus='single',frames=frames,
                             config=dict(mode='flat',seed=0,height=0,mass=1.35,voltage=10.5,revision='support-step-v2',armPose=[0,0]),
                             capture_end=other[0][4:],capture_warnings=['Стенд прошивки с программными показаниями напряжения.'])
                (ROOT/'checks/supply_example.json').write_text(json.dumps(capture,ensure_ascii=False,separators=(',',':'))+'\n')
            elif mode.startswith('group_'):
                mask='0xfff' if mode in ('group_duplicate','group_absent') else '0x800' if mode=='group_truncated' else '0x040'
                assert frames==[] and other==['OFF GROUP feedback mask='+mask]
            elif mode in ('late','slow_tx','imu','joint'):
                assert frames[-1]['cycle']['outcome']=={'late':14,'slow_tx':15,'imu':13,'joint':5}[mode]
                assert frames[-1]['cutout']['reason']=={'late':'deadline_before_target','slow_tx':'deadline_after_target','imu':'imu','joint':'tracking'}[mode]
            elif mode in ('timing','missing'):
                expected=('complete12=100 bad_mask=0x000 imu_missing=0 no_tx_margin=0' if mode=='timing' else
                          'complete12=0 bad_mask=0x010 imu_missing=0 no_tx_margin=100')
                assert expected in other[-1] and not trace
            else:
                assert other==[{'backpressure':'TRACE END USB TX full','gap':'OFF servo feedback/power/temperature id=7','missed_slot':'OFF missed control period'}[mode]]
            output={'group_walk':export,'knee_lag':export_fault}.get(mode)
            if output:
                Path(output).write_text(json.dumps(dict(format='terrain-trace-2',source='hardware',
                    config=dict(mode='flat',seed=0,height=0,mass=1.33,voltage=10.5,revision='support-step-v2'),
                    feedback_bus='group' if mode=='group_walk' else 'single',capture_end='fixture',capture_warnings=[],frames=frames)))
        # Compare the C++ and browser supervisors bit-for-bit at thresholds, during loss, turns and manual changes.
        states=[]
        for hz,forward,side,yaw,adaptive,fresh,grade,count in [
                (0,1,0,0,1,1,.16,8),(0,1,0,0,1,1,.1601,28),(0,1,0,0,1,1,-.10,6),
                (0,1,0,0,1,1,-.0999,33),(0,1,0,0,1,1,-.25,24),(0,1,0,0,1,0,.3,3),
                (0,1,0,1,1,1,-.25,21),(0,0,1,0,1,1,.3,12),(.45,1,0,0,1,1,.3,1),(0,1,0,0,0,1,.3,26)]:
            states.extend([[hz,forward,side,yaw,adaptive,fresh,grade]]*count)
        lines=''.join(' '.join(map(str,row))+'\n' for row in states)
        board=subprocess.check_output([exe,'rate_vectors'],input=lines,text=True).split()
        js="""import fs from 'node:fs';import {Cadence} from './src/cadence.mjs';const c=new Cadence();
        for(const row of JSON.parse(fs.readFileSync(0,'utf8'))){const [hz,forward,side,yaw,adaptive,fresh,grade]=row.map(Math.fround);
         const applied=c.select({hz,forward,side,yaw,adaptive},fresh,grade);
         console.log(new Uint32Array(new Float32Array([applied]).buffer)[0]);}"""
        frontend=subprocess.check_output(['node','--input-type=module','-e',js],input=json.dumps(states),text=True,cwd=ROOT/'lab').split()
        assert board==frontend and len(board)==len(states)
    files=['controller/src/main.cpp','controller/include/RadioControl.h','controller/include/RadioNet.h','controller/src/RadioNet.cpp','checks/fixtures/radio_cases.h','controller/include/ArmImu.h','controller/include/KneeCadence.h','controller/include/Estimator.h','controller/include/TerrainController.h','controller/include/EdgeSwing.h','controller/include/AutoGait.h','controller/include/GroupFeedback.h','controller/include/Cadence.h','lab/src/cadence.mjs','controller/include/TracePacket.h','controller/include/ControlCycle.h','controller/usb.py']
    data=dict(cadence_frames_compared=len(board),board_connected=False,clock='injected microseconds',period_us=20000,servo_baud=1000000,
              group_request_bytes=20,group_replies_bytes=12*14,sdk_transport_sha256=hashlib.sha256((sdk/'SCS.cpp').read_bytes()).hexdigest(),feedback_exchange_bytes=8+6+15,target_bytes=8+8*12,serial_line_bytes=line_bytes,
              sha256={k:digest(k) for k in files},cases=results)
    (ROOT/'checks/control_cycle.json').write_text(json.dumps(data,indent=2))
    print('Verified host firmware scenarios:',', '.join(results))
if __name__=='__main__':
    cli=argparse.ArgumentParser();cli.add_argument('--export-fixture');args=cli.parse_args();run_checks(args.export_fixture)
