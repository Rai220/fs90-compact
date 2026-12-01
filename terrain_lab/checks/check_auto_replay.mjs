import assert from 'node:assert/strict';
import fs from 'node:fs';
import {newPolicy,drivePolicy,defaultCommand} from '../lab/src/run.mjs';
import {seedAttitude} from '../lab/src/arm-start.mjs';
const read=f=>fs.readFileSync(new URL(f,import.meta.url));
const wasm=new WebAssembly.Module(read('../lab/terrain-auto.wasm')),capture=JSON.parse(read('auto_example.json'));
const native=JSON.parse(read('control_cycle.json')).cases.auto_gait.switch_frames;
const p=newPolicy(wasm);seedAttitude(p,capture.config);
const modes=[];let maxError=0,last=-1,maxSlew=0,previous=Array(12).fill(0);
for(const [i,f] of capture.frames.entries()){
 const v=drivePolicy(p,f);
 assert.equal(v.state,f.out.state);assert.equal(v.reason,f.out.reason);
 maxError=Math.max(maxError,...v.angles.map((a,j)=>Math.abs(a-f.out.angles[j])));
 maxSlew=Math.max(maxSlew,...v.angles.map((a,j)=>Math.abs(a-previous[j])));previous=v.angles;
 if(p.gaitMode()!==last){modes.push(i);last=p.gaitMode();}
}
assert.deepEqual(modes,native);assert.ok(maxError<.01&&maxSlew<3.201);
assert.equal(capture.frames.at(-1).cutout.reason,'imu');
const commanded={...defaultCommand,forward:0};
function pose(angles,flags=15){
 const q=newPolicy(wasm),roll=12*Math.PI/180;
 drivePolicy(q,{raw:[0,9.80665*Math.sin(roll),9.80665*Math.cos(roll),0,0,0,160,270,0,0,flags],measured:angles,command:commanded});
 return [!!q.planeFresh(),q.gaitMode(),Math.atan(q.planeSide())*180/Math.PI];
}
const neutral=Array(12).fill(0),leveled=neutral.map((v,i)=>i%3===0?(i%6===0?-12:12):0);
const a=pose(neutral),b=pose(leveled),twist=pose(neutral.map((v,j)=>j===2?-40:v));
assert.ok(a[0]&&a[1]===1&&Math.abs(a[2]-12)<.1);
assert.ok(b[0]&&b[1]===0&&Math.abs(b[2])<3);
assert.deepEqual(twist.slice(0,2),[false,0]);assert.deepEqual(pose(neutral,14).slice(0,2),[false,0]);
const halted=newPolicy(wasm);seedAttitude(halted,capture.config);
for(let i=0;i<=native[1];i++)drivePolicy(halted,capture.frames[i]);
assert.ok(halted.transition()>0);
const before=Array.from({length:12},(_,j)=>halted.target(j));
const stop=drivePolicy(halted,{...capture.frames[native[1]+1],command:commanded});
assert.equal(stop.state,0);assert.equal(halted.transition(),0);
assert.ok(stop.angles.every((x,j)=>Math.abs(x-before[j])<3.201));
console.log({native_frames:capture.frames.length,switch_frames:modes,max_error_deg:maxError,max_slew_deg:maxSlew,
 inferred_deg_same_IMU:[a[2],b[2]],twisted_footprint_accepted:twist[0]});
