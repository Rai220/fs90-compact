// Hold the dog and terrain fixed while changing the modeled servo supply.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {BatteryRun} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const sha=b=>createHash('sha256').update(b).digest('hex');
if(isMainThread){
 const source=JSON.parse(read('../checks/bank_stride.json'));
 const jobs=source.rows.filter(r=>r.series==='fresh'&&r.config.mode==='crossing'&&Math.abs(r.config.height)===18&&r.config.voltage===10.5);
 assert.equal(jobs.length,8);
 const rows=Array(jobs.length);
 await Promise.all(Array.from({length:3},(_,i)=>new Promise((ok,fail)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:jobs.map((row,k)=>[k,row]).filter(([k])=>k%3===i)});
  w.on('message',([k,row])=>{rows[k]=row;console.log(k,row.config.seed,row.config.height,row.results.map(r=>r.passed));});
  w.on('error',fail);w.on('exit',c=>c?fail(Error('worker '+c)):ok());
 })));
 const inputs=['stride-voltage.mjs','../checks/bank_stride.json','bank-stride.wasm','src/run.mjs','src/battery.mjs','src/world.mjs'];
 fs.writeFileSync(new URL('../checks/bank_stride_voltage.json',import.meta.url),JSON.stringify({physical_tests:0,rows,
  hashes:Object.fromEntries(inputs.map(p=>[p,sha(read(p))]))},null,2)+'\n');
}else{
 const mj=await load(),module=new WebAssembly.Module(read('bank-stride.wasm'));
 for(const [k,row] of workerData){
  const results=[];
  for(const voltage of [10.5,11.1,11.7]){
   const r=new BatteryRun(mj,module,{...row.config,revision:'bank-stride-v1',voltage});
   try{
    const start=sha(JSON.stringify([r.shapes,Array.from(r.data.qpos),Array.from(r.data.qvel),r.config.armPose]));
    assert.equal(start,row.runs['bank-stride-v1'].start);
    while(r.ticks<40000&&!r.cutout&&!r.fallen)r.tick({...defaultCommand,hz:0});
    const score=r.routeResult(),report=r.report(),cut=report.cutout;
    let event=null;
    if(cut?.reason==='tracking'){
     const j=cut.joint,late=r.history.slice(-20);
     event={id:j+1,seconds:cut.time_s,error_at_stop_deg:cut.error_deg,window_frames:late.length,
      min_error_deg:Math.min(...late.map(f=>Math.abs(f.out.angles[j]-f.measured[j]))),
      peak_abs_moment_nm:Math.max(...late.map(f=>Math.abs(f.effort[j])))};
    }
    if(voltage===10.5){
     const expected=row.runs['bank-stride-v1'];assert.equal(report.forward_mm,expected.forward_mm);
     assert.equal(score.passed,expected.passed);assert.deepEqual(cut,expected.cutout);
    }
    results.push({voltage,start,passed:score.passed,issues:score.issues,exit_s:score.exit_s,
      max_lateral_mm:report.max_lateral_mm,forward_mm:report.forward_mm,tracking_stop:event});
   }finally{r.dispose();}
  }
  const config={...row.config};delete config.voltage;
  parentPort.postMessage([k,{config,results}]);
 }
}
