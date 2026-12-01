// Reproduce the recorded support-balance-v1 experiments with their original controller.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run,drivePolicy,newPolicy,defaultCommand} from './src/run.mjs';
const mj=await load();
const policy=process.env.TERRAIN_NATIVE?(await import('./native.mjs')).nativePolicy(process.env.TERRAIN_NATIVE):
 new WebAssembly.Module(fs.readFileSync(new URL('../checks/fixtures/before_support_step.wasm',import.meta.url)));
const reports=[];
for(const [mode,level] of [['flat',0],['step',15],['step',20],['indoor',20],['incline',12],['gravel',16],['slick',0]]){
 for(const seed of [12,42,87])for(const adaptive of [false,true]){
  const run=new Run(mj,policy,{mode,height:level,seed});
  const cmd={...defaultCommand,adaptive};
  for(let i=0;i<9000&&!run.fallen;i++)run.tick(cmd);
  const r=run.report();r.adaptive=adaptive;r.endpoint=mode==='step'||mode==='indoor'?r.sill_cleared_s!==null:r.forward_mm>=600;
  r.passed=!r.fallen&&!r.cutout&&r.max_lateral_mm<230&&r.endpoint;
  if(run.bank)Object.assign(r,run.routeResult());
  assert.ok(r.peak_Nm.every(v=>Number.isFinite(v)&&v<=.701));
  // Replay only sensor frames and desired commands. World pose is intentionally excluded.
  const replay=typeof policy==='function'?policy():newPolicy(policy);
  for(const f of run.history){const out=drivePolicy(replay,f);assert.deepEqual(out,f.out);}
  reports.push(r);run.dispose();
  console.log(mode,level,seed,adaptive,r.forward_mm,r.max_lateral_mm,r.max_tilt_deg,r.sill_cleared_s,r.passed,r.events.map(e=>e.state+':'+e.reason).join(','));
 }
}
fs.writeFileSync(new URL('../checks/routes.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),policy_replay:'every 50 Hz observation / 12 setpoints',runs:reports},null,2));
