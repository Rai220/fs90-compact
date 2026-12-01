// Reproduce the recorded support-balance-v1 experiments with their original controller.
import fs from 'node:fs';
import load from '@mujoco/mujoco';
import {Run} from './src/run.mjs';
const mj=await load(),w=new WebAssembly.Module(fs.readFileSync(new URL('../checks/fixtures/before_support_step.wasm',import.meta.url)));
const results=[];
for(const mode of ['home','yard'])for(const seed of [157,181,223,269,311,367])for(const [profile,mass,voltage,downBias,frontBias] of [
 ['nominal',1.33,10.5,0,0],['heavy_low',1.45,10.5,3,-4],['light_charged',1.15,12.0,-3,4]]){
 const r=new Run(mj,w,{mode,height:mode==='home'?20:16,seed,mass,voltage,downBias,frontBias});
 for(let i=0;i<18000&&!r.fallen;i++)r.tick();
 const v={...r.report(),...r.routeResult()};
 v.profile=profile;results.push(v);r.dispose();
}
fs.writeFileSync(new URL('../checks/sensitivity.json',import.meta.url),JSON.stringify(results,null,2));
for(const mode of ['home','yard'])for(const p of ['nominal','heavy_low','light_charged']){
 const v=results.filter(x=>x.settings.mode===mode&&x.profile===p);console.log(mode,p,v.filter(x=>x.passed).length,v.length);}
