"""Pseudo-terminal integration check for recording and interruptible timed commands; no hardware required."""
import binascii,json,os,pty,select,struct,subprocess,sys,tempfile,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def serial_frame(i,f,protocol):
    o=f['out'];c=f['command']
    vals=[i,*f['raw'],*f['measured'],c['forward'],c['side'],c['yaw'],c['hz'],int(c['adaptive']),
          o['state'],o['reason'],o['attempts'],o['speed'],o['relief'],o['roll'],o['pitch'],o['valid'],*o['angles']]
    if protocol!='old':
        p=struct.pack('<I48f5Ii12h12B12B',*vals,i*20000+(100 if i%2 else 0),100 if i%2 else 0,620,4400,6500,0,
                      *range(-6,6),*range(104,116),*range(28,40))
        if protocol=='knee':p+=struct.pack('<fI',.85,16|(1 if i==7 else 0))
        version='F3' if protocol=='knee' else 'F2'
        return f"{version} {p.hex()}{binascii.crc_hqx(p,0xffff):04x}\n"
    return 'F '+' '.join(format(v,'.8g') for v in vals)+'\n'
def check(protocol):
    master,slave=pty.openpty();port=os.ttyname(slave)
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'stand.json'
        args=[sys.executable,'-u']
        if sys.platform=='darwin':
            # Pseudo terminals have no IOSSIOSPEED ioctl. Retain real POSIX serial I/O and bypass only baud programming.
            args+=['-c',"import sys,serial,runpy;serial.Serial._set_special_baudrate=lambda s,b:None;sys.argv=sys.argv[1:];runpy.run_path(sys.argv[0],run_name='__main__')"]
        options=['--shoulder','printed'] if protocol=='timed' else []
        process=subprocess.Popen(args+[str(ROOT/'controller/usb.py'),port,'--record',str(path),*options],
                                 stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        try:
            first=process.stdout.readline();assert 'SCAN' in first,first
            def user(text):
                process.stdin.write(text+'\n');process.stdin.flush()
            received=bytearray()
            def until(target,t=2):
                start=time.monotonic()
                while time.monotonic()-start<t:
                    while b'\n' in received:
                        line,_,tail=received.partition(b'\n');received[:]=tail
                        if line.decode().strip()==target:return
                    if select.select([master],[],[],.1)[0]:received.extend(os.read(master,4096))
                raise AssertionError(target)
            user('BUS GROUP');until('BUS GROUP');user('TIMING');until('TIMING')
            if protocol=='timed':
                user('GAIT PARK');until('GAIT PARK')
            revision={'old':'support-balance-v1','timed':'bank-stop-v1','knee':'bank-stop-v1'}.get(protocol,'support-step-v2')
            if protocol=='edge':
                for cmd in ('RADIO ON','RADIO INFO','RADIO OFF'):user(cmd);until(cmd)
                user('GAIT EDGE');until('GAIT EDGE');revision='edge-swing-v1'
            if protocol=='stride':
                user('GAIT STRIDE');until('GAIT STRIDE');revision='bank-stride-v1'
            elif protocol=='traverse':
                user('GAIT TRAVERSE');until('GAIT TRAVERSE');revision='traverse-v1'
            if protocol=='auto':
                user('GAIT AUTO');until('GAIT AUTO');revision='terrain-auto-v1'
            if protocol=='crawl':
                user('GAIT CRAWL');until('GAIT CRAWL');revision='crawl-v1'
            if protocol=='clearance':
                user('GAIT CLEARANCE');until('GAIT CLEARANCE');revision='swing-clearance-v1'
            if protocol=='knee':user('CADENCE KNEE');until('CADENCE KNEE')
            user('ARM');until('LOG 1');until('ARM');os.write(master,('TRACE READY '+revision+'\n').encode()+(b'' if protocol=='old' else b'BUS ACTIVE GROUP\nARMPOSE 0.12 -0.04\nCAPS HZ_AUTO\n')+(b'CADENCE ACTIVE KNEE\n' if protocol=='knee' else b'')+b'ARMED\n')
            frames=json.loads((ROOT/'checks/indoor_trace.json').read_text())['frames'][:15]
            if protocol=='early':
                reason='servo feedback/power/temperature id=7 rail_id=7 rail_dV=99 sample_us=3112'
                os.write(master,('OFF '+reason+'\n').encode())
                user('EXIT');until('OFF')
                process.wait(timeout=3);out=process.stdout.read()
                capture=json.loads(path.read_text())
                assert process.returncode==0 and capture['frames']==[] and capture['capture_end']==reason,out
                print('early cutoff saved');return
            os.write(master,''.join(serial_frame(i,f,protocol) for i,f in enumerate(frames)).encode())
            default_rate='0.85' if protocol=='old' else '0'
            until(f'DRIVE 0 0 0 {default_rate} 1')
            user('RUN W 8');until(f'DRIVE 1 0 0 {default_rate} 1');user('HZ 0.65');until('DRIVE 1 0 0 0.65 1');user('HZ AUTO');until(f'DRIVE 1 0 0 {default_rate} 1');user('STOP');until('STOP')
            if protocol=='corrupt':
                broken=serial_frame(15,frames[0],protocol)
                os.write(master,(broken[:-5]+'xxxx\n').encode());until('OFF')
            elif protocol in ('clearance','edge','crawl','auto','traverse','stride'):
                user('OFF');until('OFF');os.write(master,b'OFF operator\n')
                user('GAIT PARK');until('GAIT PARK')
                os.write(master,b'TRACE READY bank-stop-v1\n')
                while True:
                    line=process.stdout.readline()
                    assert line
                    if line.strip()=='TRACE READY bank-stop-v1':break
                user('EXIT');until('OFF')
            else:
                user('EXIT');until('OFF');os.write(master,b'OFF operator\n')
            # Wait with stdin open: a serial decode error must finish and save without another keypress.
            process.wait(timeout=3);out=process.stdout.read()
            assert process.returncode==0,out
            v=json.loads(path.read_text());assert len(v['frames'])==15 and v['source']=='hardware' and v['config']['revision']==revision,out
            assert v['config'].get('armPose')==([.12,-.04] if protocol!='old' else None)
            assert bool(v['config'].get('kneeCadence'))==(protocol=='knee')
            if protocol=='knee':
                assert v['frames'][7]['kneeCadence']['legs']==1 and v['frames'][7]['command']['requestedHz']==0
                assert abs(v['frames'][7]['kneeCadence']['baseHz']-.85)<1e-6
            assert v['config'].get('shoulder')==('printed' if protocol=='timed' else None)
            assert v['config']['mass']==(1.35 if protocol=='timed' else 1.33)
            assert abs(v['frames'][-1]['out']['angles'][4]-frames[-1]['out']['angles'][4])<.001
            assert v.get('feedback_bus')==(None if protocol=='old' else 'group')
            assert bool(v['capture_warnings'])==(protocol=='corrupt')
            assert ('cycle' in v['frames'][0])==(protocol!='old')
            if protocol!='old':assert v['frames'][1]['cycle']['start_us']==20100 and v['frames'][1]['servo']['load']==list(range(-6,6))
            if protocol!='corrupt':assert v['capture_end']=='operator'
            print(protocol,'passed, 15 continuous frames')
        finally:
            if process.poll() is None:process.kill();process.wait()
            os.close(master);os.close(slave)
if __name__=='__main__':
    for protocol in ('old','timed','knee','clearance','edge','crawl','auto','traverse','stride','corrupt','early'):check(protocol)
