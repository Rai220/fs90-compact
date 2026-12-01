import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import fs from 'node:fs';
import load from '@mujoco/mujoco';
import {MeteredRun as Run,validWork} from './src/power-run.mjs';
import {defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';
import {shaftStep,readMeter,meterStats,railMinima,cutoffRail} from './src/power.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const sha=b=>createHash('sha256').update(b).digest('hex');
const near=(x,y)=>assert.ok(Math.abs(x-y)<1e-8,JSON.stringify([x,y]));
const csv='time_s,voltage_v,current_a\n0,12,2\n1,12,2\n2,12,-2\n5,12,2\n6,12,2';
const meter=meterStats(readMeter(csv),1);
near(meter.seconds,3);near(meter.drawMah,4.5/3.6);near(meter.returnMah,.5/3.6);near(meter.drawWh,.015);near(meter.returnWh,1/600);
near(meter.netA,4/3);assert.equal(meter.gaps,1);
for(const bad of [csv.replace('1,12,2','0,12,2'),csv.replace('1,12,2','1,,2'),csv.replace('6,12,2','6,12,NaN')])
 assert.throws(()=>readMeter(bad));
const frames=JSON.parse(read('../checks/supply_example.json')),rails=railMinima(frames.frames),cutoff=cutoffRail(frames.capture_end);
assert.equal(cutoff.id,1);assert.equal(cutoff.v,9.5);assert.ok(cutoff.t>frames.frames.at(-1).cycle.start_us/1e6);
assert.deepEqual(rails.legs.map(r=>[r.id,r.v]),[[1,10.3],[4,10.6],[7,10.9],[10,11.2]]);
const mj=await load(),wasm=new WebAssembly.Module(read('arm-start.wasm'));
function evaluate(mode,seed,height,voltage,footProfile,stationary){
 const config={mode,seed,height,voltage,footProfile,revision:'bank-stop-v1',shoulder:'printed',mass:nominalMass('printed'),
  varied:true,armStart:'checked',armRelease:'gentle',armSupport:'feet',bankStart:'surface',scanMs:5};
 const r=new Run(mj,wasm,config);
 try{
  const start=sha(JSON.stringify([r.shapes,Array.from(r.data.qpos)])),cmd={...defaultCommand,hz:0,forward:stationary?0:1};
  const maxTicks=stationary?3000:mode==='incline'?9000:18000,delta=new Float64Array(12);
  let produced=0,absorbed=0,peak=0,maxTorque=0,holdTorque=0,work50=0,negative50=0,peak50=0,intervals=0;
  // Accumulate the 2 ms reference until the next USB frame, excluding the unfinished tail in both sums.
  let blockPlus=0,blockMinus=0,blockPeak=0;
  while(r.ticks<maxTicks&&!r.cutout&&!r.fallen){
   if(r.ticks>0&&r.ticks%10===0){produced+=blockPlus;absorbed+=blockMinus;peak=Math.max(peak,blockPeak);blockPlus=blockMinus=blockPeak=0;intervals++;}
   const tick=r.ticks;delta.set(r.data.qpos.subarray(7,19));
   r.tick(cmd);if(r.ticks===tick)break;
   let plus=0,minus=0;
   for(let i=0;i<12;i++){
    const torque=r.data.actuator_force[i],work=torque*(r.data.qpos[7+i]-delta[i]);
    plus+=Math.max(0,work);minus+=Math.max(0,-work);
    maxTorque=Math.max(maxTorque,Math.abs(torque));
    if(stationary&&r.time>2)holdTorque=Math.max(holdTorque,Math.abs(torque));
   }
   blockPlus+=plus;blockMinus+=minus;blockPeak=Math.max(blockPeak,plus/.002);
  }
  for(let i=1;i<r.history.length;i++){
   const s=shaftStep(r.history[i-1],r.history[i]);work50+=s.positive;negative50+=s.negative;peak50=Math.max(peak50,s.positive/s.dt);
  }
  assert.equal(intervals,r.history.length-1);
  assert.ok(r.history.every((f,i)=>validWork(f.shaft,i)));
  near(r.history.reduce((sum,f)=>sum+f.shaft.positive_j,0),produced);
  near(r.history.reduce((sum,f)=>sum+f.shaft.negative_j,0),absorbed);
  near(Math.max(...r.history.map(f=>f.shaft.peak_w)),peak);
  const duration=intervals*.02,v=r.report(),score=r.routeResult();
  return {config,stationary,start_sha256:start,seconds:duration,forward_mm:v.forward_mm,passed:score?.passed??null,cutout:r.cutout,
   power_2ms:{positive_j:produced,negative_j:absorbed,positive_mean_w:produced/duration,positive_peak_w:peak},
   power_20ms:{positive_j:work50,negative_j:negative50,positive_mean_w:work50/duration,positive_peak_w:peak50},
   max_torque_nm:maxTorque,holding_peak_after_2s_nm:holdTorque};
 }finally{r.dispose();}
}
const cases=[];
for(const [mode,seed,height] of [['home',73127,23],['yard',52237,18],['incline',81017,-12]]){
 for(const profile of ['sphere','ring']){
  const rows=[10.5,11.1,11.7].map(v=>evaluate(mode,seed,height,v,profile,false));
  assert.equal(new Set(rows.map(v=>v.start_sha256)).size,1);
  cases.push(...rows);
 }
}
cases.push(evaluate('flat',42,0,11.1,'ring',true));
const files=['power-trials.mjs','src/power.mjs','src/power-run.mjs','src/run.mjs','src/world.mjs','arm-start.wasm','../checks/supply_example.json'];
fs.writeFileSync(new URL('../checks/power.json',import.meta.url),JSON.stringify({physical_tests:0,engine:mj.mj_versionString(),
 hashes:Object.fromEntries(files.map(f=>[f,sha(read(f))])),meter_fixture:meter,rails,cutoff,cases},null,2)+'\n');
console.log(cases.map(c=>[c.config.mode,c.config.footProfile,c.config.voltage,c.forward_mm,c.passed,c.power_2ms.positive_mean_w.toFixed(2),c.power_20ms.positive_mean_w.toFixed(2)]));
