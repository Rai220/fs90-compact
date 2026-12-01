"""Run the one-servo capture CLI on a pseudo-terminal carrying packets from the compiled firmware fixture."""
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]


def capture(path,lines,up=1,armed=False):
    master,slave=os.openpty()
    args=[sys.executable]
    if sys.platform=='darwin':
        # The macOS pseudo-terminal does not implement IOSSIOSPEED; only skip baud programming.
        args+=['-c',"import sys,serial,runpy;serial.Serial._set_special_baudrate=lambda s,b:None;sys.argv=sys.argv[1:];runpy.run_path(sys.argv[0],run_name='__main__')"]
    proc=subprocess.Popen(args+[str(ROOT/'controller/bench.py'),os.ttyname(slave),str(path),
            '--id','3','--up',str(up),'--mass-g','450','--tare-g','5'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    commands=[];buffer=bytearray();deadline=time.monotonic()+9
    try:
        while proc.poll() is None and time.monotonic()<deadline:
            if not select.select([master],[],[],.1)[0]:continue
            buffer.extend(os.read(master,16384))
            while b'\n' in buffer:
                raw,_,rest=buffer.partition(b'\n');buffer=bytearray(rest)
                command=raw.decode().strip();commands.append(command)
                if command=='STATUS':
                    os.write(master,f'STATUS armed={int(armed)} IMU=1\n'.encode())
                elif command==f'BTEST 3 {up*12}':
                    os.write(master,('\n'.join(lines)+'\n').encode())
                elif command!='OFF':raise AssertionError(command)
        code=proc.wait(timeout=1)
        return commands,code
    finally:
        if proc.poll() is None:proc.kill();proc.wait()
        os.close(slave);os.close(master);proc.stdout.close()


def check():
    data=json.loads((ROOT/'checks/control_cycle.json').read_text())['cases']
    with tempfile.TemporaryDirectory() as temp:
        folder=Path(temp)
        for mode,up,expected in [('btest_lift',1,0),('btest_negative',-1,0),('btest_fault',1,1),('bad',1,1),('armed',1,1)]:
            lines=data.get(mode,data['btest_lift'])['messages']
            if mode=='bad':lines=[lines[0], 'B 10 5 12.00 0.01 105 27 -30']
            path=folder/(mode+'.json')
            commands,exit_code=capture(path,lines,up,mode=='armed')
            assert exit_code==expected and commands[0]=='STATUS'
            result=json.loads(path.read_text())
            assert result['source']=='serial'
            if mode=='armed':assert commands==['STATUS'] and not result['samples']
            if mode=='bad':assert 'Некорректный кадр B' in result['end']
            if mode=='btest_fault':assert result['end']=='btest feedback' and len(result['samples'])==7
            if not expected:
                assert commands==['STATUS',f'BTEST 3 {up*12}'] and result['end']=='btest complete'
                assert len(result['samples'])==len(lines)-2 and result['samples'][-1]['angle_deg']*up>11
            if mode=='btest_lift':
                # The public example cannot be mistaken for an observation from an assembled robot.
                del result['utc'];result['source']='synthetic'
                (ROOT/'checks/bench_example.json').write_text(json.dumps(result,indent=2)+'\n')
                old=path.read_bytes()
                commands,exit_code=capture(path,lines)
                assert exit_code!=0 and commands==[] and path.read_bytes()==old
    print('Capture verified with positive and negative lifts, signal loss, corrupt reply, active robot and existing file.')


if __name__=='__main__':check()
