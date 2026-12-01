import fs from 'node:fs';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run,drivePolicy,newPolicy,defaultCommand} from './src/run.mjs';
// Replay the particular run where the previous controller left the lane before clearing the sill.
const bank=process.argv.includes('--loaded-bank');
const config=bank?{mode:'incline',height:-15,seed:14177,varied:true,mass:1.45,voltage:10.5,scanMs:2.5,groupSample:'reply',revision:'support-step-v2'}:
 {mode:'home',height:20,seed:269,mass:1.15,voltage:12,downBias:-3,frontBias:4,revision:'support-balance-v1'};
const modulePath=bank?'policy.wasm':'../checks/fixtures/before_support_step.wasm';
const mj=await load(),w=new WebAssembly.Module(fs.readFileSync(new URL(modulePath,import.meta.url))),r=new Run(mj,w,config);
const command=bank?{...defaultCommand,hz:0}:defaultCommand;
for(let k=0;k<(bank?9000:18000)&&!r.cutout&&!r.fallen;k++)r.tick(command);
const source={format:'terrain-trace-2',source:'simulation',config:r.config,frames:r.history};
fs.writeFileSync(new URL(bank?'../checks/loaded_bank_trace.json':'../checks/indoor_trace.json',import.meta.url),JSON.stringify(source));
if(process.env.TERRAIN_NATIVE){
 const {nativePolicy}=await import('./native.mjs'),n=nativePolicy(process.env.TERRAIN_NATIVE)(),b=newPolicy(new WebAssembly.Module(fs.readFileSync(new URL('policy.wasm',import.meta.url))));
 let maxDegrees=0,maxReferenceError=0,relativeFrames=0,maxSurfaceError=0,maxHeadingError=0,surfaceFrames=0;
 for(const f of r.history){
  const a=drivePolicy(n,f),v=drivePolicy(b,f);assert.equal(a.state,v.state);assert.equal(a.reason,v.reason);
  if(bank){assert.deepEqual(v.angles,f.out.angles);assert.equal(v.reason,f.out.reason);}
  assert.equal(!!a.reference,!!v.reference);
  if(a.reference)maxReferenceError=Math.max(maxReferenceError,Math.abs(a.reference.rise-v.reference.rise),Math.abs(a.reference.floor-v.reference.floor));
  assert.equal(a.surface===null,v.surface===null);
  if(v.surface!==null){
   surfaceFrames++;maxSurfaceError=Math.max(maxSurfaceError,Math.abs(a.surface-v.surface));
  }
  maxHeadingError=Math.max(maxHeadingError,Math.abs(a.headingError-v.headingError));
  if(v.reason===8)relativeFrames++;
  maxDegrees=Math.max(maxDegrees,...a.angles.map((q,i)=>Math.abs(q-v.angles[i])));
 }
 assert.ok(maxDegrees<.01&&maxReferenceError<.02&&(bank||relativeFrames>0)&&surfaceFrames>0&&maxSurfaceError<.01&&maxHeadingError<.01);
 const report={revision:'support-step-v2',frames:r.history.length,seed:config.seed,decision_differences:0,max_angle_difference_deg:maxDegrees,relative_edge_frames:relativeFrames,max_reference_difference_mm:maxReferenceError,surface_frames:surfaceFrames,max_surface_difference_deg:maxSurfaceError,max_heading_difference_deg:maxHeadingError};
 fs.writeFileSync(new URL(bank?'../checks/loaded_bank_native.json':'../checks/native_replay.json',import.meta.url),JSON.stringify(report,null,2));
}
console.log(r.report());r.dispose();
