"""Run the real single-leg firmware loop and its USB recording client against substituted servo I/O."""
import os
import select
import time
import hashlib
import json
import sys
import tempfile
from pathlib import Path
import subprocess

from check_control_cycle import ROOT, build_fixture
from leg import collect, decode, LEGS, COUNT


class ReplayPort:
    def __init__(self, response):
        self.pending=['STATUS armed=0']
        self.response=response
        self.commands=[]

    def write(self, packet):
        command=packet.decode().strip();self.commands.append(command)
        if command.startswith(('LEGTEST ','LEGPRESS ')):self.pending.extend(self.response)

    def readline(self):
        return (self.pending.pop(0)+'\n').encode() if self.pending else b''


def timed_capture(folder,lines,press=False):
    master,slave=os.openpty();path=folder/'one-leg.json'
    args=[sys.executable]
    if sys.platform=='darwin':
        args+=['-c',"import sys,serial,runpy;serial.Serial._set_special_baudrate=lambda s,b:None;sys.argv=sys.argv[1:];runpy.run_path(sys.argv[0],run_name='__main__')"]
    process=subprocess.Popen(args+[str(ROOT/'controller/leg.py'),os.ttyname(slave),'FL',str(path),'--shoulder','printed']+(['--press'] if press else []),stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    deadline=time.monotonic()+10;buffer=bytearray();index=0;start=None;keep=[]
    try:
        while process.poll() is None and time.monotonic()<deadline:
            if select.select([master],[],[],.003)[0]:
                buffer.extend(os.read(master,4096))
                while b'\n' in buffer:
                    raw,_,buffer=buffer.partition(b'\n')
                    cmd=raw.decode().strip()
                    if cmd=='STATUS':os.write(master,b'STATUS armed=0\n')
                    elif cmd==('LEGPRESS FL' if press else 'LEGTEST FL'):
                        start=time.monotonic();os.write(master,(lines[0]+'\n').encode());index=1
                    elif cmd=='LEGKEEP':keep.append(time.monotonic()-start)
                    else:raise AssertionError(cmd)
            if start is not None and index<len(lines) and time.monotonic()-start>=min(index,201)*.02:
                os.write(master,(lines[index]+'\n').encode());index+=1
        assert process.wait(timeout=1)==0,process.stdout.read()
        record=json.loads(path.read_text());assert len(record['samples'])==201 and record['shoulder']=='printed' and record['source']=='serial' and record['end']=='leg complete'
        assert (record.get('test')=='press')==press
        gaps=[b-a for a,b in zip([0]+keep,keep+[4.02])]
        assert len(keep)>20 and max(gaps)<.35
        return dict(samples=201,heartbeats=len(keep),maximum_gap_s=round(max(gaps),3),transport='pseudo-terminal')
    finally:
        if process.poll() is None:process.kill();process.wait()
        os.close(master);os.close(slave);process.stdout.close()


def run():
    sdk=ROOT/'controller/.pio/libdeps/esp32dev/FTServo/src'
    if not sdk.is_dir():sdk=ROOT/'checks/fixtures/ftservo'
    reports={}
    with tempfile.TemporaryDirectory() as tmp:
        exe=build_fixture(Path(tmp),sdk)
        reasons={'feedback':'leg feedback id=11','temperature':'leg temperature id=10','voltage':'leg voltage id=10','jam':'leg tracking id=12','jam_hip':'leg tracking id=11','jam_roll':'leg tracking id=10',
                 'heartbeat':'leg USB heartbeat','missed':'leg missed period','slow':'leg deadline after target',
                 'tx':'leg USB TX full','stop':'leg stop','enable':'leg enable id=11','pwm':'leg PWM id=10'}
        nominal=None
        for case in [*LEGS,'wrap','busy','pose','absent',*reasons]:
            lines=subprocess.check_output([exe,'leg_'+case],text=True).splitlines()
            leg=case if case in LEGS else 'RR'
            denied=case in ('absent','pose')
            assert (lines[-1]=={'pose':'ERR leg pose id=10','absent':'ERR leg feedback id=12'}[case] if denied else
                    lines[-1]=='OFF '+reasons.get(case,'leg complete')),(case,lines[-1])
            f=[]
            for line in lines:
                if line.startswith('L1 '):f.append(decode(line,leg,len(f),f[-1]['us'] if f else -1))
            rec={'format':'terrain-leg-1','source':'fixture','leg':leg,'samples':[]}
            if case=='busy':
                assert lines.count('ERR leg test active')==2
            else:
                port=ReplayPort(lines)
                try:collect(port,rec)
                except ValueError:assert denied
                else:assert not denied and rec['samples']==f
            if case in (*LEGS,'wrap','busy'):
                assert len(f)==COUNT and f[-1]['us']==4020000 and all(s['fault']==0 for s in f)
                assert max(abs(x) for x in f[-1]['measured'])<.1
                assert max(abs(v) for s in f for v in s['target'])>15
            if case=='FL':nominal=lines
            if case=='jam':
                assert len(f)<COUNT and f[-1]['fault']==3
                (ROOT/'checks/leg_example.json').write_text(json.dumps(rec,separators=(',',':')))
            reports[case]={'samples':len(f),'end':lines[-1]}
        cli=timed_capture(Path(tmp),nominal)
        for fault in ('crc','gap','false_finish','wrong_leg','truncated'):
            lines=nominal.copy()
            if fault=='crc':lines[4]=lines[4][:-1]+('8' if lines[4][-1]!='8' else '7')
            if fault=='gap':del lines[4]
            if fault=='false_finish':lines=lines[:4]+[lines[-1]]
            if fault=='wrong_leg':lines[0]=lines[0].replace('FL','RR')
            if fault=='truncated':lines[4]=lines[4][:-4]
            port=ReplayPort(lines);partial={'leg':'FL','samples':[]}
            try:collect(port,partial)
            except ValueError:
                assert len(partial['samples'])<COUNT
                if fault!='false_finish':assert port.commands[-1]=='OFF'
            else:raise AssertionError(fault)
    files=['controller/include/LegTest.h','controller/include/TracePacket.h','controller/src/main.cpp',
           'controller/leg.py','controller/leg-policy.cpp','lab/leg-test.wasm','checks/leg_example.json',
           'checks/fixtures/control_cycle.cpp','checks/fixtures/ControlIOFixture.h']
    h=lambda p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
    (ROOT/'checks/leg_test.json').write_text(json.dumps(dict(physical_tests=0,cli=cli,cases=reports,
             sha256={p:h(p) for p in files}),indent=2))
    print(reports)

if __name__=='__main__':run()
