// Reproduce the recorded support-balance-v1 experiments with their original controller.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run,newPolicy,drivePolicy,defaultCommand} from './src/run.mjs';
const park=process.argv.includes('--current');
const wide=park||process.argv.includes('--wide');
const current=wide||process.argv.includes('--normal');
const path=park?'bank-stop.wasm':wide?'bank-stance.wasm':current?'policy.wasm':'../checks/fixtures/before_support_step.wasm';
const mj=await load(),wasm=new WebAssembly.Module(fs.readFileSync(new URL(path,import.meta.url)));
const createRun=options=>new Run(mj,wasm,current?{...options,scanMs:5,revision:park?'bank-stop-v1':wide?'bank-stance-v1':'support-step-v2'}:options);
const command=current?{...defaultCommand,hz:0}:defaultCommand;
const reports=[];
for(const mode of ['home','yard'])for(const seed of [19,31,53,73,101,131])for(const adaptive of [false,true]){
 const r=createRun({mode,seed,height:mode==='home'?20:16});
 for(let j=0;j<18000&&!r.fallen&&!r.cutout;j++)r.tick({...command,adaptive});
 const out=r.report();out.adaptive=adaptive;
 // Both routes must finish in lane, with all feet past the last terrain feature.
 Object.assign(out,r.routeResult());
 const p=newPolicy(wasm);for(const f of r.history)assert.deepEqual(drivePolicy(p,f),f.out);
 reports.push(out);console.log(mode,seed,adaptive,out.passed,out.forward_mm,out.max_lateral_mm);r.dispose();
}
const faults={};
for(const fault of ['restrained','imu','flow','range']){
 const r=createRun({mode:'flat',fault});
 for(let j=0;j<6000&&!r.fallen&&!r.cutout;j++)r.tick(command);
 faults[fault]={...r.report(),state:r.frame.state,valid:r.frame.valid};
 if(fault==='restrained'){assert.equal(r.frame.state,3);assert.ok(Math.abs(r.report().forward_mm)<10);}
 if(fault==='imu')assert.equal(r.frame.state,5);
 if(fault==='flow')assert.equal(r.frame.valid&2,0);
 if(fault==='range')assert.equal(r.frame.valid&4,0);
 r.dispose();
}
const maneuvers={};
for(const [key,f,s,y] of [['forward',1,0,0],['reverse',-1,0,0],['left',0,1,0],['right',0,-1,0],['ccw',0,0,1],['cw',0,0,-1]]){
 const r=createRun({mode:'flat'});let angle=0,prev=0;
 for(let i=0;i<3000;i++){r.tick({...command,forward:f,side:s,yaw:y});
  const a=9*r.index.chassis,R=r.data.xmat,now=Math.atan2(R[a+3],R[a]);angle+=Math.atan2(Math.sin(now-prev),Math.cos(now-prev));prev=now;}
 const v=r.report();maneuvers[key]={forward_mm:v.forward_mm,lateral_mm:v.lateral_mm,yaw_degrees:Math.round(angle*180/Math.PI),fallen:r.fallen};
 assert.ok(!r.fallen && !r.cutout && (!f||v.forward_mm*f>100) && (!s||v.lateral_mm*s>35) && (!y||angle*y>.3),JSON.stringify(maneuvers[key]));r.dispose();
}
fs.writeFileSync(new URL(park?'../checks/bank_stop_acceptance.json':wide?'../checks/bank_stance_acceptance.json':current?'../checks/support_step_acceptance.json':'../checks/acceptance.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),combined_routes:reports,faults,maneuvers},null,2));
