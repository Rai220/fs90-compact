"""Run the passive calibration over a PTY and fault-inject the real ESP32 command loop."""
import hashlib
import json
import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import time
from tempfile import TemporaryDirectory

from check_control_cycle import ROOT, build_fixture

LEGS=('FL','FR','RL','RR')
ZERO=(2011,2157,1943)

class Rig:
    def __init__(self,exe):
        self.process=subprocess.Popen([exe,'teach_io'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    def line(self,s):
        self.process.stdin.write(s+'\n');self.process.stdin.flush()
        records=[]
        while True:
            v=self.process.stdout.readline()
            if not v:raise RuntimeError('Firmware fixture closed')
            if v.strip()=='.':return '\n'.join(records)
            records.append(v.strip())
    def pose(self,leg,q):
        return self.line('@POSE '+str(1+3*LEGS.index(leg))+' '+' '.join(map(str,q)))
    def stop(self):
        self.process.stdin.close();assert self.process.wait(timeout=3)==0

def poses(zero,signs):
    result=[]
    for i in range(7):
        q=list(zero)
        if i%2:q[i//2]+=signs[i//2]*(140+i)
        result.append(q)
    return result

def readback(r,leg):
    return list(map(int,r.line('TEACH GET '+leg).split()[3:]))

def mark(r,leg,i,q):
    r.pose(leg,q)
    response=r.line('TEACH POSE '+str(i))
    assert response=='TEACH POSE '+leg+' '+str(i)+' '+' '.join(map(str,q)),response

def pty_capture(r,tmp):
    # The user's actual CLI and pySerial use a pseudo-terminal. Each requested pose is held by the fixture.
    leg='FR';signs=[-1,1,-1];steps=poses(ZERO,signs)
    master,slave=pty.openpty();dest=tmp/'right.json'
    args=[sys.executable,'-u']
    if sys.platform=='darwin':
        # The macOS PTY lacks the physical USB UART's IOSSIOSPEED operation.
        args+=['-c',"import sys,serial,runpy;serial.Serial._set_special_baudrate=lambda s,b:None;sys.argv=sys.argv[1:];runpy.run_path(sys.argv[0],run_name='__main__')"]
    cli=subprocess.Popen(args+[str(ROOT/'controller/teach.py'),os.ttyname(slave),leg,str(dest)],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    cli.stdin.write('\n'*12);cli.stdin.flush()
    pending=b'';retry=True;save_attempts=0;deadline=time.monotonic()+20
    try:
        while cli.poll() is None:
            if time.monotonic()>deadline:raise TimeoutError("Teach CLI stalled")
            if not select.select([master],[],[],.25)[0]:continue
            pending+=os.read(master,8192)
            while b'\n' in pending:
                text,pending=pending.split(b'\n',1);cmd=text.decode().strip()
                if cmd.startswith('TEACH POSE '):
                    i=int(cmd.split()[-1])
                    # First attempt moves the hip instead of the abduction joint.
                    r.pose(leg,steps[3] if i==1 and retry else steps[i])
                    if i==1:retry=False
                if cmd=="TEACH SAVE":
                    r.pose(leg,steps[5] if not save_attempts else steps[-1]);save_attempts+=1
                resp=r.line(cmd)
                if resp:os.write(master,(resp+'\n').encode())
        output=cli.stdout.read();assert cli.returncode==0,output
        assert 'id=4' in output and 'id=6' in output and '8–20°' in output and save_attempts==2
    finally:
        if cli.poll() is None:cli.kill();cli.wait()
        os.close(master);os.close(slave)
    record=json.loads(dest.read_bytes())
    assert record['zero']==list(ZERO) and record['signs']==signs and record['poses']==steps and record['end']=='saved'
    return record

def main():
    with TemporaryDirectory() as td:
        tmp=Path(td)
        sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
        exe=build_fixture(tmp,sdk if sdk.is_dir() else ROOT/'checks/fixtures/ftservo')
        r=Rig(exe)
        try:
            r.line('@OLD');r.line('@RESET')
            assert readback(r,'FL')==[1900,1,1901,1,1902,1]
            assert r.line('TEACH BEGIN FL')=='TEACH READY FL'
            for cmd in ['ARM','BENCH 1 5','LEGTEST FL','CAL 1 1','RADIO ON']:
                assert r.line(cmd)=='ERR teach active'
            assert r.line('@PHONE')=='PHONE 0'
            assert r.line('TEACH SAVE')==r.line('TEACH POSE 1')=='ERR teach order'
            r.pose('FL',[690,2100,2000]);assert r.line('TEACH POSE 0')=='ERR teach wrap id=1'
            for fault,why in [('TORQUE','torque'),('MODE','mode'),('ABSENT','feedback'),('MOVING','moving')]:
                r.pose('FL',ZERO);r.line('@'+fault+' 2');assert r.line('TEACH POSE 0')=='ERR teach '+why+' id=2';r.line('@'+fault+' 0')
            mark(r,'FL',0,ZERO)
            # Re-requesting an acknowledged mark returns the original measured data.
            r.pose('FL',(2150,2110,2200));assert r.line('TEACH POSE 0').endswith('2011 2157 1943')
            for dx,dy,reason in [(80,0,'travel id=1'),(228,0,'travel id=1'),(120,31,'other_axis id=2')]:
                r.pose('FL',(ZERO[0]+dx,ZERO[1]+dy,ZERO[2]));assert r.line('TEACH POSE 1')=='ERR teach '+reason
            q=poses(ZERO,[1,-1,1]);mark(r,'FL',1,q[1]);assert r.line('TEACH POSE 2')=='ERR teach return id=1'
            assert r.line('TEACH END')=='TEACH END'
            r.line('@RESET');assert readback(r,'FL')==[1900,1,1901,1,1902,1]
            cases=[]
            for i in range(8):
                leg=LEGS[i%4];signs=[1 if i&(1<<j) else -1 for j in range(3)]
                initial=readback(r,leg);q=poses(ZERO,signs)
                assert r.line('TEACH BEGIN '+leg).startswith('TEACH READY')
                for j,v in enumerate(q):mark(r,leg,j,v)
                r.pose(leg,q[5]);assert 'ERR teach return' in r.line('TEACH SAVE')
                r.pose(leg,ZERO);r.line('@NVS 1');assert r.line('TEACH SAVE')=='ERR teach save';r.line('@NVS 0')
                if i==0:
                    r.line('@RESET');assert readback(r,leg)==initial
                    r.line('TEACH BEGIN '+leg)
                    for j,v in enumerate(q):mark(r,leg,j,v)
                expected=[v for pair in zip(ZERO,signs) for v in pair]
                assert r.line('TEACH SAVE')=='TEACH SAVED '+leg+' '+' '.join(map(str,expected))
                r.line('@RESET');assert readback(r,leg)==expected
                cases.append(dict(leg=leg,signs=signs))
            # The original one-joint calibration remains authoritative inside a stored leg record.
            before=readback(r,'RR');r.pose('RR',(2134,2080,2010))
            assert r.line('CAL 11 -1')=='CAL 11 2080 -1';r.line('@RESET')
            assert readback(r,'RR')==before[:2]+[2080,-1]+before[4:]
            sample=pty_capture(r,tmp)
            assert r.line('@COUNTS')=='COUNTS 0 0 0'
            r.line('@RESET'); assert readback(r,'FR')==[2011,-1,2157,1,1943,-1]
        finally:r.stop()
    sample.update(source='fixture',utc=None)
    (ROOT/'checks/teach_example.json').write_text(json.dumps(sample,ensure_ascii=False,indent=2)+'\n')
    files=['controller/teach.py','controller/include/PassivePose.h','controller/src/main.cpp',
           'checks/fixtures/teach_fixture.h','checks/fixtures/ControlIOFixture.h','checks/check_teach.py']
    report=dict(physical_tests=0,servo_target_writes=0,torque_enables=0,cases=cases,pty_leg='FR',
        hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in files})
    (ROOT/'checks/teach.json').write_text(json.dumps(report,indent=2)+'\n')
    print('All four legs and eight sign combinations, power cycle, NVS failure, isolation and PTY confirmed.')

if __name__=='__main__':main()
