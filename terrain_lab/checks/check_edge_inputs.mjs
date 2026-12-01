// Exercise the production WASM on the recorded board inputs with one signal changed at a time.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {drivePolicy,newPolicy} from '../lab/src/run.mjs';
import {seedAttitude} from '../lab/src/arm-start.mjs';

const read=path=>fs.readFileSync(new URL(path,import.meta.url));
const wasm=new WebAssembly.Module(read('../lab/edge-swing.wasm'));
const capture=JSON.parse(read('./edge_example.json'));
const [first,last]=JSON.parse(read('./control_cycle.json')).cases.edge_gait.delayed_frames_inclusive;
function replay(edit){
 const policy=newPolicy(wasm),trace=[];
 seedAttitude(policy,capture.config);
 for(const [i,source] of capture.frames.entries()){
  const frame={raw:[...source.raw],measured:source.measured,command:{...source.command}};
  edit?.(frame,i);
  const out=drivePolicy(policy,frame);
  trace.push({state:out.state,active:!!policy.edgeShape()});
 }
 return trace;
}

const nominal=replay();
assert.deepEqual(nominal.flatMap((f,i)=>f.active?[i]:[]),Array.from({length:last-first+1},(_,i)=>i+first));
// An elevated but unchanging apparent floor, a stationary body, and an untrusted
// flow measurement can each enter the normal high-step state from the absolute range signal.
for(const change of [f=>{f.raw[7]=248;},f=>{f.raw[8]=0;},f=>{f.raw[10]&=~4;}]){
 const trace=replay(change);
 assert.ok(trace.some(f=>f.state===2));
 assert.ok(trace.every(f=>!f.active));
}
for(const command of [{forward:0},{yaw:1},{side:1},{adaptive:false}]){
 const trace=replay((f,i)=>{if(i>=first+5)Object.assign(f.command,command);});
 assert.ok(trace[first+4].active);
 assert.ok(trace.slice(first+5).every(f=>!f.active));
}
for(const loss of [1,14,15]){
 const at=first+6;
 const trace=replay((f,i)=>{if(i>=at&&i<at+loss)f.raw[10]&=~8;});
 assert.ok(trace[at-1].active);
 assert.equal(trace[at+loss-1].active,loss<15);
 assert.equal(trace[at+loss].active,loss<15);
}
const noImu=replay((f,i)=>{if(i===first+5)f.raw[10]&=~1;});
assert.ok(noImu[first+4].active&&!noImu[first+5].active);
console.log('Verified unchanged apparent floor, zero speed, lost flow, stop, yaw, lateral, manual, 1/14/15 range frames and IMU loss.');
