// Compare initialization with identical cradle loading, release pose, drive limits and randomized sensors.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run,defaultCommand,drivePolicy,newPolicy} from './src/run.mjs';
import {armGaits,seedAttitude} from './src/arm-start.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url)),sha=b=>createHash('sha256').update(b).digest('hex');
const mj=await load(),mod=new WebAssembly.Module(read('arm-start.wasm'));
const sample={material:'tile',normal_g:350,pull_gf:[63,70,77],source:'example',note:''};
const footGrip={format:'terrain-grip-1',samples:[sample]};
const cmd={...defaultCommand,hz:0};
function trial(config){
 const run=new Run(mj,mod,config);
 try{
  const a=run.armCheck,first=run.data.qpos.slice(),seconds=config.mode==='incline'?18:36;
  assert.ok(run.data.eq_active.every(v=>v===0));
  assert.equal(a.motor_peak_nm,0);assert.equal(a.samples.at(-1).count,6);
  for(let k=0;k<seconds*500&&!run.cutout&&!run.fallen;k++)run.tick(cmd);
  if(run.ticks>=100){assert.ok(!run.armAssist);assert.ok(run.data.qfrc_applied.every(f=>f===0));}
  const v=run.report(),route=run.routeResult(),history=run.history,firstWalk=history.find(f=>f.out.state===1||f.out.state===2);
  // Replay with the same pre-arm seed, including the first attitude transfer.
  const p=newPolicy(mod);p.armGait(armGaits[config.revision]);seedAttitude(p,run.config);
  for(const f of history){
   const out=drivePolicy(p,f);
   assert.equal(out.state,f.out.state);assert.equal(out.valid,f.out.valid);assert.deepEqual(out.angles,f.out.angles);
  }
  return {passed:route.passed,issues:route.issues,cutout:run.cutout,forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,
   first_walk_s:firstWalk?.time??null,first_advance:history.slice(0,6).map(f=>({t:f.time,accel_m_s2:Math.hypot(...f.raw.slice(0,3)),state:f.out.state,valid:f.out.valid})),
   frames:history.length,seconds:run.time,pose_rad:a.pose,start_backoff_mm:a.start_backoff_mm,support_force_z_n:a.support_force_z_n,prearm:a.samples,pad_loads_n:a.pad_loads_n,lowered_mm:a.lowered_mm,
   motor_peak_nm:a.motor_peak_nm,released_qpos_sha256:sha(new Uint8Array(first.buffer,first.byteOffset,first.byteLength)),
   first_observation_sha256:sha(JSON.stringify([history[0].raw,history[0].measured]))};
 }finally{run.dispose();}
}
const cases=[];
for(const [mode,height,seed,varied,material] of [
 ['home',20,42,false,true],['home',20,101,false,true],['home',20,42,false,false],
 ['home',15,31051,true,false],['yard',18,31121,true,false],['yard',16,42,false,false],
 ['incline',12,42,false,false],['incline',-18,19001,true,false]]){
 for(const armSupport of ['feet','raised'])for(const armRelease of ['sudden','gentle']){
  const config={mode,height,seed,varied,armSupport,armRelease,revision:'bank-stop-v1',shoulder:'printed',voltage:10.5,
   scanMs:5,bankStart:'surface',...(material?{footGrip}:{})};
  const checked=trial({...config,armStart:'checked'}),first=trial({...config,armStart:'first'});
  assert.equal(checked.released_qpos_sha256,first.released_qpos_sha256);
  assert.equal(checked.first_observation_sha256,first.first_observation_sha256);
  assert.ok(armSupport==='feet'?checked.pad_loads_n.every(f=>f>.1):checked.pad_loads_n.every(f=>f<.01));
  cases.push({config,checked,first});console.log(mode,seed,armSupport,material,checked.first_walk_s,checked.forward_mm,checked.passed,first.first_walk_s);
 }
}
const ordinary=new WebAssembly.Module(read('bank-stop.wasm'));
const validation=[];
for(const [i,seed] of [52103,52121,52147,52153,52177,52189,52201,52223,52237,52249,52267,52289].entries()){
 for(const mode of ['home','yard']){
  const config={mode,seed,varied:true,height:mode==='home'?[15,18,20][i%3]:[12,16,18][i%3],
   mass:1.3490778524131664+(i%2)*.06,voltage:[10.5,11.1,11.7][Math.floor(i/2)%3],
   revision:'bank-stop-v1',shoulder:'printed',scanMs:5,bankStart:'surface'};
  const checked=trial({...config,armStart:'checked',armSupport:'feet',armRelease:'gentle'});
  const base=new Run(mj,ordinary,config);
  try{
   while(base.ticks<18000&&!base.fallen&&!base.cutout)base.tick(cmd);
   validation.push({config,checked:{passed:checked.passed,forward_mm:checked.forward_mm,
    first_walk_s:checked.first_walk_s,issues:checked.issues,cutout:checked.cutout},
    ground_start:{...base.routeResult(),forward_mm:base.report().forward_mm}});
  }finally{base.dispose();}
 }
}
const maneuvers=[];
for(const [name,forward,side,yaw] of [['forward',1,0,0],['reverse',-1,0,0],['left',0,1,0],['right',0,-1,0],['turnLeft',0,0,1],['turnRight',0,0,-1]]){
 const r=new Run(mj,mod,{mode:'flat',seed:42,shoulder:'printed',scanMs:5,revision:'bank-stop-v1',armStart:'checked',armSupport:'feet',armRelease:'gentle'});
 try{
  for(let i=0;i<3000&&!r.fallen&&!r.cutout;i++)r.tick({...cmd,forward,side,yaw});
  const v=r.report(),q=r.data.qpos.subarray(3,7);
  const turn=Math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))*180/Math.PI;
  assert.ok(!r.cutout&&!r.fallen&&(!forward||forward*v.forward_mm>50)&&(!side||side*v.lateral_mm>50)&&(!yaw||yaw*turn>35),
   JSON.stringify({name,turn,v}));
  maneuvers.push({name,seconds:r.time,forward_mm:v.forward_mm,lateral_mm:v.lateral_mm,yaw_deg:turn});
 }finally{r.dispose();}
}

const capture=JSON.parse(read('../checks/arm_example.json')),policy=newPolicy(mod);seedAttitude(policy,capture.config);
let maxError=0;
for(const f of capture.frames){
 const o=drivePolicy(policy,f);assert.equal(o.state,f.out.state);assert.equal(o.valid,f.out.valid);
 assert.ok(Math.abs(o.roll-f.out.roll)<.001);
 for(let j=0;j<12;j++)maxError=Math.max(maxError,Math.abs(o.angles[j]-f.out.angles[j]));
}
assert.ok(maxError<.003);
const files=['arm-trials.mjs','src/run.mjs','src/world.mjs','src/arm-start.mjs','src/app.mjs','src/grip.mjs','arm-start.wasm',
 '../controller/include/ArmImu.h','../controller/include/Estimator.h','../controller/src/main.cpp','../controller/usb.py','../checks/arm_example.json'];
fs.writeFileSync(new URL('../checks/arm_start.json',import.meta.url),JSON.stringify({physical_trials:0,engine:mj.mj_versionString(),
 hashes:Object.fromEntries(files.map(f=>[f,sha(read(f))])),host_replay_max_error_deg:maxError,maneuvers,validation,cases},null,2)+'\n');
