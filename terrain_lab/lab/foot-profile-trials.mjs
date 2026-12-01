// Separate the profile effect from changing the collision algorithm (analytic sphere versus convex mesh).
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {geometry,nominalMass} from './src/world.mjs';
import {footProfiles} from './src/foot-profile.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url)),hash=b=>createHash('sha256').update(b).digest('hex');
const common={revision:'bank-stop-v1',shoulder:'printed',armStart:'checked',armSupport:'feet',armRelease:'gentle',scanMs:5,bankStart:'surface'};
function routes(){
 const reference=JSON.parse(read('../checks/knee_cadence.json')).rows;
 const cases=[52237,67111,67157].map(seed=>({series:'tracking',config:{...reference.find(c=>c.config.seed===seed&&c.config.mode==='yard').config,kneeCadence:seed!==52237}}));
 for(const [i,seed] of [73103,73109,73121,73127,73133,73141,73147,73169].entries()){
  for(const mode of ['home','yard','incline']){
   const heights={home:[15,18,20,23],yard:[12,16,18,22],incline:[12,-12,18,-18]};
   cases.push({series:'new',config:{...common,mode,seed,height:heights[mode][i%4],varied:true,
    voltage:[10.5,11.1,11.7][i%3],mass:nominalMass('printed')+[0,.06][Math.floor(i/2)%2]}});
  }
 }
 return cases;
}
function evaluate(mj,w,config,footProfile){
 const r=new Run(mj,w,{...config,footProfile});
 try{
  const ticks=config.mode==='incline'?9000:18000,cmd={...defaultCommand,hz:0};
  while(r.ticks<ticks&&!r.fallen&&!r.cutout)r.tick(cmd);
  const route=r.routeResult(),v=r.report();
  return {...route,cutout:r.cutout,seconds:r.time,forward_mm:v.forward_mm,lateral_mm:v.max_lateral_mm,
   max_tilt_deg:v.max_tilt_deg,peak_nm:v.peak_Nm,peak_limit_pct:Math.max(...v.at_limit_pct),pad_loads_at_arm_n:r.armCheck.pad_loads_n,
   terrain_sha256:hash(JSON.stringify(r.shapes))};
 }finally{r.dispose();}
}
function checkCompiled(mj,w,profile){
 const r=new Run(mj,w,{...common,mode:'flat',seed:42,footProfile:profile});
 try{
  const m=r.model,d=r.data,rows=[];
  for(const [i,name] of ['fl','fr','rl','rr'].entries()){
   const g=mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM.value,'pad_'+name);
   const b=m.geom_bodyid[g],mesh=m.geom_dataid[g],v0=m.mesh_vertadr[mesh],count=m.mesh_vertnum[mesh];
   const center=d.site_xpos.slice(3*r.footSites[i],3*r.footSites[i]+3);
   const R=d.geom_xmat.subarray(9*g,9*g+9),offset=d.geom_xpos.subarray(3*g,3*g+3);
   const M=d.xmat.subarray(9*b,9*b+9),axis=geometry.legs[i].axis;
   const comp=(a,b,k)=>a[3*k]*b[0]+a[3*k+1]*b[1]+a[3*k+2]*b[2];
   const normal=[0,1,2].map(k=>comp(M,axis,k)),points=[];
   for(let j=0;j<count;j++){
    const p=m.mesh_vert.subarray(3*(v0+j),3*(v0+j+1));
    points.push([0,1,2].map(k=>1000*(offset[k]-center[k]+comp(R,p,k))));
   }
   let error=0;
   for(let k=0;k<720;k++){
    const z=2*(k+.5)/720-1,a=k*2.39996323,n=[Math.sqrt(1-z*z)*Math.cos(a),Math.sqrt(1-z*z)*Math.sin(a),z];
    const projection=v=>v[0]*n[0]+v[1]*n[1]+v[2]*n[2];
    const extent=Math.max(...points.map(projection)),ideal=profile==='ring'?6.1*Math.sqrt(Math.max(0,1-projection(normal)**2))+1:7;
    error=Math.max(error,Math.abs(extent-ideal));
   }
   assert.ok(count>=390&&error<.12,JSON.stringify({profile,name,count,error}));
   rows.push({leg:name,vertices:count,tested_directions:720,max_support_error_mm:error});
  }
  return rows;
 }finally{r.dispose();}
}
if(isMainThread){
 const jobs=routes(),groups=Array.from({length:3},(_,i)=>jobs.filter((_,j)=>j%3===i));
 const results=await Promise.all(groups.map(group=>new Promise((ok,fail)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:group});w.once('message',ok);w.once('error',fail);w.once('exit',c=>{if(c)fail(Error('worker exit '+c));});
 })));
 const rows=results.flat().sort((a,b)=>a.config.seed-b.config.seed||a.config.mode.localeCompare(b.config.mode));
 const mj=await load(),w=new WebAssembly.Module(read('arm-start.wasm'));
 const compiled=Object.fromEntries(footProfiles.filter(x=>x!=='sphere').map(p=>[p,checkCompiled(mj,w,p)])),counts={};
 for(const c of rows){
  assert.equal(new Set(Object.values(c.runs).map(v=>v.terrain_sha256)).size,1);
  const key=c.series+'_'+c.config.mode,totals=counts[key]??={n:0,sphere:0,'mesh-sphere':0,ring:0};totals.n++;
  for(const p of footProfiles)totals[p]+=+c.runs[p].passed;
 }
 const inputs=['foot-profile-trials.mjs','src/foot-profile.mjs','src/world.mjs','src/run.mjs','src/arm-start.mjs','src/geometry.json','arm-start.wasm'];
 fs.writeFileSync(new URL('../checks/foot_profiles.json',import.meta.url),JSON.stringify({physical_tests:0,engine:mj.mj_versionString(),
  hashes:Object.fromEntries(inputs.map(p=>[p,hash(read(p))])),compiled,counts,rows},null,2)+'\n');console.log(counts);
}else{
 const mj=await load(),w=new WebAssembly.Module(read('arm-start.wasm')),out=[];
 for(const {series,config} of workerData){
  out.push({series,config,runs:Object.fromEntries(footProfiles.map(p=>[p,evaluate(mj,w,config,p)]))});
 }
 parentPort.postMessage(out);
}
