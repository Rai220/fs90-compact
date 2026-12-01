"""Compare the ESP32's compiled cutoff with the simulator, including real failure and pass traces."""
import json
import subprocess
import tempfile
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
# Each line begins with session ID. A new ID models ARM with cleared counters.
rows=[]
def add(session,state=1,valid=7,roll=0.,pitch=0.,axis=0,error=0.):
    angles=[0.]*12
    angles[axis]=error
    rows.append([session,state,valid,roll,pitch,*angles,*([0.]*12)])
for i in range(66):
    add(1,axis=2,error=23 if i<24 else (0 if i==43 else 23.1))
for i in range(38):
    add(2,axis=i%2,error=-40)
add(3,valid=6)
add(4,state=4)
add(5,roll=-44)
add(6,pitch=44)
add(7,pitch=42)
run=json.loads((ROOT/'checks/indoor_trace.json').read_text())
for f in run['frames']:
    o=f['out']
    rows.append([8,o['state'],o['valid'],o['roll'],o['pitch'],*o['angles'],*f['measured']])
data=''.join(' '.join(map(str,row))+'\n' for row in rows)
native=r"""
#include <iostream>
#include "DriveGuard.h"
int main(){
 terrain::DriveGuard guard;
 int session,last=-1,state,flags;float r,p,targets[12],measured[12];
 while(std::cin>>session>>state>>flags>>r>>p){
  if(session!=last){guard.reset();last=session;}
  for(float &v:targets)std::cin>>v;
  for(float &v:measured)std::cin>>v;
  std::cout<<(guard.unsafeAttitude(flags&1,terrain::State(state),r*terrain::DEG,p*terrain::DEG)?-2:guard.trackingFault(targets,measured))<<'\n';
 }
}
"""
browser=r"""
import fs from 'node:fs';
import {driveCutout} from './src/run.mjs';
let last=-1,lag;
for(const row of fs.readFileSync(0,'utf8').trim().split('\n')){
 const [session,state,valid,roll,pitch,...q]=row.split(' ').map(Number);
 if(session!==last){last=session;lag=new Uint8Array(12);}
 const stop=driveCutout(lag,{state,valid,roll,pitch,angles:q.slice(0,12)},q.slice(12),0);
 console.log(!stop?-1:stop.reason==='imu'?-2:stop.joint);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe=Path(tmp)/'guard'
    subprocess.run(['c++','-std=c++17','-O2','-I',str(ROOT/'controller/include'),'-x','c++','-','-o',str(exe)],input=native,text=True,check=True)
    def run(args,cwd):
        r=subprocess.run(args,cwd=cwd,input=data,capture_output=True,text=True,check=True)
        return list(map(int,r.stdout.split()))
    board=run([str(exe)],tmp)
    sim=run(['node','--input-type=module','-e',browser],ROOT/'lab')
assert board==sim and len(board)==len(rows)
assert all(x==-1 for x in board[:63]) and board[63]==2
assert all(x==-1 for x in board[66:104]) and board[104:109]==[-2,-2,-2,-2,-1]
assert all(x==-1 for x in board[109:])
out=dict(frames=len(rows),recorded_frames=len(rows)-109,mismatches=0,trace_js_equivalent_to_firmware=True)
(ROOT/'checks/drive_guard.json').write_text(json.dumps(out,indent=2))
print(out)
