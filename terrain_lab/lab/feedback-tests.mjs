import assert from 'node:assert/strict';
import fs from 'node:fs';
import {drivePolicy,defaultCommand,newPolicy} from './src/run.mjs';
const wasm=new WebAssembly.Module(fs.readFileSync(new URL('bank-stop.wasm',import.meta.url)));
const p=newPolicy(wasm),geometry=JSON.parse(fs.readFileSync(new URL('src/geometry.json',import.meta.url)));
const delta=(geometry.sensor_xyz_m.front[2]-geometry.sensor_xyz_m.down[2])*1000;
const down=160,front=(down+delta)/Math.cos(35*Math.PI/180);
const samples=[];let angles=Array(12).fill(0);
for(let k=0;k<360;k++){
 const f={time:k*.02,raw:[0,0,9.80665,0,0,0,down,front,.4,0,15],measured:angles.slice(),command:defaultCommand};
 samples.push(f);angles=drivePolicy(p,f).angles;
}
const results={};
for(const condition of ['walking','same_angles_zero_speed','same_angles_no_optics','no_optics_following_targets','swing_encoder_lag','early_obstacle']){
 const policy=newPolicy(wasm),events=[];let prior=-1,previous=Array(12).fill(0);
 for(const item of samples){const f={...item,raw:[...item.raw],measured:[...item.measured]};
  if(condition==='same_angles_zero_speed')f.raw[8]=0;
  if(condition==='no_optics_following_targets')f.measured=previous;
  if(condition.includes('no_optics')){f.raw[8]=0;f.raw[10]&=~4;}
  if(condition==='swing_encoder_lag'&&item.time>1.2&&item.time<2.8){f.measured[1]-=25;f.measured[4]-=25;}
  if(condition==='early_obstacle'&&item.time>2&&item.time<2.5)f.raw[7]-=22;
  const o=drivePolicy(policy,f);previous=o.angles;if(o.state!==prior){events.push({time:item.time,state:o.state,reason:o.reason});prior=o.state;}
 }
 results[condition]=events;
}
assert.deepEqual(results.walking.map(v=>v.state),[1]);
assert.deepEqual(results.same_angles_zero_speed.map(v=>v.state),[1,2,3]);
assert.ok(results.same_angles_no_optics.every(v=>v.reason!==2&&v.state!==3));
assert.deepEqual(results.no_optics_following_targets.map(v=>v.state),[1]);
assert.ok(results.swing_encoder_lag.some(v=>v.state===2&&v.reason===3));
assert.ok(results.early_obstacle.some(v=>v.state===2&&v.reason===1));
// Replay a short ledge sighting followed by flat ground. All joints track their targets.
// The preview laser clears first. Distance still needed by the hind feet depends on measured speed.
function ledge(speed,cancel=false){
 const p=newPolicy(wasm),events=[];let target=Array(12).fill(0),prior=-1,peak=0,cleared=null;
 for(let k=0;k<1100;k++){
  const t=k*.02,seen=t>=2&&t<2.6;
  const command=cancel&&t>=3?{...defaultCommand,forward:-1}:defaultCommand;
  const f={raw:[0,0,9.80665,0,0,0,down,front-(seen?24:0),speed/(down-6.17),0,15],measured:target,command};
  const o=drivePolicy(p,f);target=o.angles;peak=Math.max(peak,o.clearance);
  if(o.state!==prior){events.push([t,o.state,o.reason]);if(prior===2&&o.state===1)cleared=t;prior=o.state;}
 }
 return {peak_mm:peak,exit_s:cleared,events};
}
results.slow_ledge=ledge(40);results.fast_ledge=ledge(80);results.driver_reverse=ledge(40,true);
assert.ok(results.slow_ledge.peak_mm>400);
assert.ok(results.slow_ledge.exit_s>results.fast_ledge.exit_s+4);
assert.equal(results.driver_reverse.exit_s,3);
// Exercise the biased range pair with identical IMU, advancing flow, and encoders following their last commands.
function offsetCase(profile){
 const p=newPolicy(wasm),events=[];
 let joints=Array(12).fill(0),last=-1;
 for(let k=0;k<420;k++){
  const t=k*.02,frame=profile(t);
  const raw=[0,0,9.80665,0,0,0,down,front-frame.mm/Math.cos(35*Math.PI/180),.4,0,frame.range===false?7:15];
  const out=drivePolicy(p,{raw,measured:joints,command:{...defaultCommand,...frame.command}});
  joints=out.angles;
  if(last!==out.state)events.push({time:t,state:out.state,reason:out.reason});
  last=out.state;
 }
 return events;
}
results.biased_ledge=offsetCase(t=>({mm:-17+(t>=3&&t<4?19:0)}));
results.biased_flat=offsetCase(t=>({mm:-17+5*Math.sin(2*Math.PI*.85*t)}));
results.brief_flash=offsetCase(t=>({mm:-17+(t>=3&&t<3.08?25:0)}));
results.return_from_deep_trough=offsetCase(t=>({mm:t<3?-34:-16}));
results.slow_drift=offsetCase(t=>({mm:-20+t*1.2}));
results.range_returns_on_new_floor=offsetCase(t=>({mm:t<3?-22:0,range:t<3||t>=4}));
results.reverse_with_rise=offsetCase(t=>({mm:t<3?-22:0,command:{forward:t<3?1:-1}}));
assert.ok(results.biased_ledge.some(e=>e.reason===8&&e.state===2));
for(const key of ['biased_flat','brief_flash','slow_drift','return_from_deep_trough','range_returns_on_new_floor','reverse_with_rise']){
 assert.deepEqual(results[key].map(e=>e.state),[1],key);
}
// Prescribe world-space foot positions independently of the gait; invert the leg geometry to get encoder readings.
const rad=Math.PI/180;
function footAngles(frontSlope,rearSlope,roll){
 return geometry.legs.flatMap((l,i)=>{
  const side=i%2?-1:1,slope=i<2?frontSlope:rearSlope;
  const worldY=87*side,worldZ=-171+worldY*Math.tan(slope*rad);
  const y=side*(Math.cos(roll)*worldY+Math.sin(roll)*worldZ-l.roll[1]*1000);
  const down=Math.sin(roll)*worldY-Math.cos(roll)*worldZ;
  const sideArm=l.lateral_mm,reach=Math.sqrt(y*y+down*down-sideArm*sideArm);
  const rollJoint=Math.atan2(y,down)-Math.atan2(sideArm,reach);
  const [a,b]=l.length_mm,x=-9,z=reach-l.hip_drop_mm;
  const knee=-Math.acos((x*x+z*z-a*a-b*b)/(2*a*b));
  const hip=Math.atan2(x,z)-Math.atan2(b*Math.sin(knee),a+b*Math.cos(knee));
  return [rollJoint,hip,knee].map((q,j)=>Math.round((q/rad-l.home_deg[j])*4096/360)*360/4096);
 });
}
function sampleSupport(policy,frontSlope,rearSlope,bodyRoll,frames,flags=15){
 const roll=bodyRoll*rad,measured=footAngles(frontSlope,rearSlope,roll);
 const raw=[0,9.80665*Math.sin(roll),9.80665*Math.cos(roll),0,0,0,down,front,.4,0,flags];
 let out;
 for(let k=0;k<frames;k++)out=drivePolicy(policy,{raw,measured,command:defaultCommand});
 return out.surface;
}
const observer=newPolicy(wasm);
results.support_observer={};
for(const [slope,roll] of [[10,-4],[-10,4],[0,4]]){
 observer.reset();
 const estimate=sampleSupport(observer,slope,slope,roll,500);
 assert.ok(estimate!==null&&Math.abs(estimate-slope)<.2);
 results.support_observer['slope_'+slope+'_body_'+roll]=estimate;
}
assert.equal(sampleSupport(observer,10,-10,0,120),null); // front/rear disagreement outlasts the freshness interval
assert.ok(sampleSupport(observer,-10,-10,4,400)<-9);
assert.equal(sampleSupport(observer,-10,-10,4,1,14),null);
results.support_observer.disagreement_expired=true;
results.support_observer.imu_loss_invalidated=true;
fs.writeFileSync(new URL('../checks/feedback.json',import.meta.url),JSON.stringify(results,null,2));
console.log(results);
