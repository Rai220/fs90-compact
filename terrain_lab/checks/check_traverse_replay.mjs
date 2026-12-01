// Replay the firmware binary protocol with the offline controller, including an IMU cutout.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {newPolicy,drivePolicy} from '../lab/src/run.mjs';
import {seedAttitude} from '../lab/src/arm-start.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const profile=process.argv[2]??'traverse';
if(!['traverse','stride'].includes(profile))throw Error('Choose traverse or stride.');
const capture=JSON.parse(read(profile+'_example.json')),host=JSON.parse(read('control_cycle.json')).cases[profile+'_gait'];
const wasm=new WebAssembly.Module(read('../lab/'+(profile==='stride'?'bank-stride':'traverse')+'.wasm')),p=newPolicy(wasm);
seedAttitude(p,capture.config);
let error=0,maxSlew=0,peakTurn=0,peakStrength=0,previous=Array(12).fill(0),mode=-1;
const switches=[];
for(const [i,f] of capture.frames.entries()){
 const out=drivePolicy(p,f);
 assert.equal(out.state,f.out.state);assert.equal(out.reason,f.out.reason);
 if(mode!==p.gaitMode()){mode=p.gaitMode();switches.push(i);}
 error=Math.max(error,...out.angles.map((x,j)=>Math.abs(x-f.out.angles[j])));
 maxSlew=Math.max(maxSlew,...out.angles.map((x,j)=>Math.abs(x-previous[j])));previous=out.angles;
 peakTurn=Math.max(peakTurn,Math.abs(p.courseTurn()));peakStrength=Math.max(peakStrength,p.supportStrength());
}
assert.equal(capture.frames.length,601);assert.deepEqual(switches,host.switch_frames);
assert.equal(capture.frames.at(-1).cutout.reason,'imu');
assert.ok(error<.01&&maxSlew<3.201&&peakTurn>.3&&peakStrength>.9);
// Verify that a commanded turn, stop, or loss of flow releases the correction.
// Reuse one level support frame; only the ground-relative velocity is varied.
function sample(side){
 const q=newPolicy(wasm),command={forward:1,side:0,yaw:0,hz:.85,adaptive:true};
 const f={raw:[0,0,9.80665,0,0,0,160,280,.3,side,15],measured:Array(12).fill(0),command};
 for(let i=0;i<150;i++)drivePolicy(q,f);
 return {q,f};
}
for(const sign of [-1,1]){
 const {q}=sample(sign*.3);assert.ok(sign*q.crossTrack()>70&&sign*q.courseTurn()<-.8);
 for(const request of ['side','yaw','stop','flow']){
  const {q,f}=sample(sign*.3);
  if(request==='flow')f.raw[10]&=~4;
  else if(request==='stop')f.command.forward=0;
  else f.command[request]=.7;
  for(let i=0;i<70;i++)drivePolicy(q,f);
  assert.equal(q.courseTurn(),0);assert.equal(q.supportStrength(),0);
 }
}
console.log({native_frames:capture.frames.length,switches,max_target_error_deg:error,max_slew_deg:maxSlew,peak_support:peakStrength,peak_turn:peakTurn});
