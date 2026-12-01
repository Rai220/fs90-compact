// Reproduce the five 10.5 V tracking stops. At each observation sample only
// the vertical ground reaction on the foot whose drive will stop the run.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {BatteryRun} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
import {verticalReaction} from './src/vertical-reaction.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const inputs=['press-route.mjs','../checks/bank_stride_voltage.json','bank-stride.wasm','src/vertical-reaction.mjs','src/run.mjs','src/battery.mjs','src/world.mjs'];
const reference=JSON.parse(read(inputs[1])),mj=await load(),mod=new WebAssembly.Module(read('bank-stride.wasm'));
const rows=[];
for(const row of reference.rows){
 const first=row.results.find(r=>r.voltage===10.5),event=first.tracking_stop;
 if(!event)continue;
 const leg=['fl','fr','rl','rr'][Math.floor((event.id-1)/3)];
 const r=new BatteryRun(mj,mod,{...row.config,revision:'bank-stride-v1',voltage:10.5});
 const pad=mj.mj_name2id(r.model,mj.mjtObj.mjOBJ_GEOM.value,'pad_'+leg),buffer=new mj.DoubleBuffer(6);
 try{
  let pending=0;const last=[];
  while(r.ticks<40000&&!r.cutout&&!r.fallen){
   if(r.ticks%10===0)pending=verticalReaction(mj,r.model,r.data,pad,buffer);
   const before=r.history.length;
   r.tick({...defaultCommand,hz:0});
   if(r.history.length!==before){last.push(pending);if(last.length>20)last.shift();}
  }
  assert.equal(r.cutout.joint+1,event.id);assert.equal(r.cutout.time_s,event.seconds);assert.equal(last.length,20);
  rows.push({leg,seed:row.config.seed,bank_deg:row.config.height,drive:event.id,stop_s:event.seconds,force_z_n:last.map(v=>+v.toFixed(3))});
 }finally{buffer.delete();r.dispose();}
}
assert.equal(rows.length,5);
const hashes=Object.fromEntries(inputs.map(p=>[p,createHash('sha256').update(read(p)).digest('hex')]));
fs.writeFileSync(new URL('../checks/press_route.json',import.meta.url),JSON.stringify({physical_tests:0,observation_hz:50,voltage:10.5,rows,hashes},null,2)+'\n');
console.log(rows);
