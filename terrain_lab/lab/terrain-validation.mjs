// Reproduce the recorded support-balance-v1 experiments with their original controller.
// Fresh paired routes for the printed thighs. Keep the configurations stable when changing the controller.
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run} from './src/run.mjs';

const digest=bytes=>createHash('sha256').update(bytes).digest('hex');
const read=rel=>fs.readFileSync(new URL(rel,import.meta.url));
const mj=await load(),bytes=read('../checks/fixtures/before_support_step.wasm'),policy=new WebAssembly.Module(bytes);
const rows=[];
const seeds=[1009,1031,1061,1093,1151,1171,1213,1237,1279,1301,1327,1361];
const masses=[1.29,1.33,1.37];
const voltages=[10.5,11.1,11.7];
const heights={home:[15,18,20,22],yard:[10,14,16,18]};
for(const mode of ['home','yard']){
 for(const [i,seed] of seeds.entries()){
  const config={mode,seed,varied:true,height:heights[mode][i%4],mass:masses[i%3],
   voltage:voltages[Math.floor(i/3)%3],downBias:[0,-2,2][i%3],frontBias:[1,0,-2,2][i%4]};
  const run=new Run(mj,policy,config);
  for(let tick=0;tick<18000&&!run.fallen;tick++)run.tick();
  const report=run.report();
  rows.push({...report,...run.routeResult()});
  run.dispose();
 }
}
const result={engine:mj.mj_versionString(),policy_sha256:digest(bytes),inertia_sha256:digest(read('src/inertia.json')),
 geometry_sha256:digest(read('src/geometry.json')),runs:rows};
fs.writeFileSync(new URL('../checks/terrain_validation.json',import.meta.url),JSON.stringify(result,null,2));
for(const mode of ['home','yard']){
 const tests=rows.filter(r=>r.settings.mode===mode);
 console.log(mode,tests.filter(r=>r.passed).length,'/',tests.length,tests.filter(r=>!r.passed).map(r=>[r.settings.seed,r.issues]));
}
