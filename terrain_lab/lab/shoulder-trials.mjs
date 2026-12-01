// Compare complete robots on identical terrain and commands. No measured hardware data.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {legs,nominalMass,inertia,modelXML} from './src/world.mjs';
import printed from './src/shoulder-inertia.json' with {type:'json'};
import hulls from './src/shoulder-hulls.json' with {type:'json'};

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const digest=x=>createHash('sha256').update(x).digest('hex');
const mj=await load(),policy=new WebAssembly.Module(read('bank-stop.wasm'));
const command={...defaultCommand,hz:0},revision='bank-stop-v1';
const id=(m,type,name)=>mj.mj_name2id(m,mj.mjtObj[type].value,name);
const dot=(v,w)=>v.reduce((sum,x,j)=>sum+x*w[j],0);
function pointInWorld(d,body,point){
 const rot=d.xmat.subarray(9*body,9*body+9);
 return [0,1,2].map(k=>d.xpos[3*body+k]+dot(rot.subarray(k*3,k*3+3),point));
}
function contactCount(d,geoms,other=null){
 const list=d.contact;let found=0;
 try{
  for(let j=0;j<list.size();j++){
   const c=list.get(j);
   if((geoms.has(c.geom1)&&(other===null||c.geom2===other))||(geoms.has(c.geom2)&&(other===null||c.geom1===other)))found++;
   c.delete();
  }
 }finally{list.delete();}
 return found;
}

function validateModel(kind){
 const nominal=new Run(mj,policy,{mode:'flat',shoulder:kind});
 try{assert.equal(nominal.config.mass,nominalMass(kind));}finally{nominal.dispose();}
 const xml=modelXML('flat',[],nominalMass(kind),undefined,undefined,kind);
 const m=mj.MjModel.from_xml_string(xml),d=new mj.MjData(m);
 const bodies=kind==='printed'?printed.bodies:inertia.bodies;
 const rows=[];
 try{
  assert.equal(m.nmesh,4);assert.equal(m.nbody,14);assert.equal(m.nu,12);
  assert.ok(Math.abs(m.body_mass.reduce((a,b)=>a+b,0)-nominalMass(kind))<5e-7);
  for(const [i,name] of legs.entries()){
   const body=id(m,'mjOBJ_BODY',name+'_roll'),geom=id(m,'mjOBJ_GEOM','shoulder_'+name);
   assert.ok(body>0&&geom>0);assert.equal(m.geom_bodyid[geom],body);
   assert.ok(Math.abs(m.body_mass[body]-bodies[name+'_roll'].mass_kg)<1e-7);
   const centre=Array.from(m.body_ipos.subarray(3*body,3*body+3));
   assert.ok(Math.hypot(...centre.map((x,j)=>x-bodies[name+'_roll'].com_m[j]))<1e-7);
   const [w,x,y,z]=m.body_iquat.subarray(4*body,4*body+4);
   const axes=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
               [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
               [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];
   const principal=m.body_inertia.subarray(3*body,3*body+3);
   const tensor=[[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]].map(([a,b])=>
    axes[a].reduce((sum,v,j)=>sum+v*principal[j]*axes[b][j],0));
   const tensorError=Math.max(...tensor.map((v,j)=>Math.abs(v-bodies[name+'_roll'].inertia[j])));
   assert.ok(tensorError<1e-10,[kind,name,tensorError]);
   const mesh=m.geom_dataid[geom],first=m.mesh_vertadr[mesh],count=m.mesh_vertnum[mesh];
   const source=hulls[kind][name+'_roll'];
   let maxError=0,probe;
   for(const angle of [0,-15,25]){
    d.qpos[7+3*i]=angle*Math.PI/180;mj.mj_forward(m,d);
    const pos=d.geom_xpos.subarray(3*geom,3*geom+3),rot=d.geom_xmat.subarray(9*geom,9*geom+9);
    const actual=Array.from({length:count},(_,j)=>{
     const v=m.mesh_vert.subarray(3*(first+j),3*(first+j+1));
     return [0,1,2].map(k=>pos[k]+dot(rot.subarray(k*3,k*3+3),v));
    });
    for(const v of source){
     const p=pointInWorld(d,body,v);
     maxError=Math.max(maxError,Math.min(...actual.map(w=>Math.hypot(...w.map((x,j)=>x-p[j])))));
    }
    if(angle===0)probe=pointInWorld(d,body,source[0]);
   }
   assert.ok(maxError<2e-7,[kind,name,maxError]);
   // A fixed 1 mm sphere at a CAD hull vertex must contact this moving shoulder.
   const probeXml=xml.replace('</worldbody>','<geom name="probe" type="sphere" size=".001" pos="'+probe.join(' ')+'" contype="1" conaffinity="2"/></worldbody>');
   const test=mj.MjModel.from_xml_string(probeXml),data=new mj.MjData(test);
   try{
    mj.mj_forward(test,data);const g=id(test,'mjOBJ_GEOM','shoulder_'+name),obstacle=id(test,'mjOBJ_GEOM','probe');
    assert.ok(contactCount(data,new Set([g]),obstacle)>0,[kind,name]);
   }finally{data.delete();test.delete();}
   // Return this joint to neutral before the next independent probe.
   d.qpos[7+3*i]=0;
   rows.push({leg:name,hull_vertices:count,max_world_error_mm:maxError*1000,max_inertia_error_kg_m2:tensorError,probe_contact:true});
  }
 }finally{d.delete();m.delete();}
 return rows;
}

function trial(settings){
 const r=new Run(mj,policy,settings);
 try{
  const ids=new Set(legs.map(n=>id(r.model,'mjOBJ_GEOM','shoulder_'+n)));
  assert.equal(ids.size,4);let shoulderContactFrames=0,samples=0;
  while(r.ticks<18000&&!r.cutout&&!r.fallen){
   r.tick(command);
   if(r.ticks%10===0){
    samples++;if(contactCount(r.data,ids)>0)shoulderContactFrames++;
   }
  }
  const report=r.report();
  return {...r.routeResult(),forward_mm:report.forward_mm,max_lateral_mm:report.max_lateral_mm,
   max_tilt_deg:report.max_tilt_deg,seconds:report.seconds,peak_Nm:report.peak_Nm,at_limit_pct:report.at_limit_pct,
   crossed_s:r.crossed,fallen:r.fallen,shoulder_contact_frames:shoulderContactFrames,sampled_frames:samples,
   terrain_sha256:digest(JSON.stringify(r.shapes))};
 }finally{r.dispose();}
}

const models=Object.fromEntries(['printed','metal'].map(k=>[k,validateModel(k)]));
if(process.argv.includes('--model-only')){console.log(models);process.exit(0);}
const cases=[];
for(const mode of ['home','yard']){
 for(const seed of [19,31,42,53,73,101,131])cases.push({series:'fixed',config:{mode,seed,height:mode==='home'?20:16,varied:false}});
 for(const [i,seed] of [31039,31051,31063,31079,31091,31121].entries()){
  const height=mode==='home'?[15,18,20,15,18,20][i]:[10,14,18,10,14,18][i];
  cases.push({series:'varied',config:{mode,seed,height,varied:true}});
 }
}
for(const c of cases){
 Object.assign(c.config,{revision,scanMs:5,voltage:10.5});
 c.runs={};
 for(const [label,kind,mass] of [['metal','metal',nominalMass('metal')],['printed','printed',nominalMass('printed')],
                   ['metal_equal_mass','metal',nominalMass('printed')]]){
  c.runs[label]=trial({...c.config,mass,shoulder:kind});
 }
 assert.equal(new Set(Object.values(c.runs).map(v=>v.terrain_sha256)).size,1);
 console.log(c.series,c.config.mode,c.config.seed,...Object.values(c.runs).map(r=>[r.passed,r.forward_mm]));
}
const hashes=Object.fromEntries(['shoulder-trials.mjs','package-lock.json','src/cadence.mjs','src/shoulder-inertia.json','src/shoulder-hulls.json','src/inertia.json','src/geometry.json',
 'src/world.mjs','src/run.mjs','bank-stop.wasm','../mechanics/print/ST3215_Shoulder.stl','../mechanics/Waveshare_12DOF.step'].map(p=>[p,digest(read(p))]));
const report={engine:mj.mj_versionString(),physical_trials:0,command,mass_kg:{printed:nominalMass('printed'),metal:nominalMass('metal')},models,hashes,cases};
fs.writeFileSync(new URL('../checks/shoulder_routes.json',import.meta.url),JSON.stringify(report,null,2)+'\n');
