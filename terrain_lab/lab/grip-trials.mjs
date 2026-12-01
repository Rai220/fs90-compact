// Paired tests using demonstration forces only. Inspect solver contacts as well as travel.
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {applyGrip,materialOf,measureGrip,gripValues} from './src/grip.mjs';
import {legs} from './src/world.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const hash=b=>createHash('sha256').update(b).digest('hex');
const sample=material=>({material,source:'example',normal_g:350,pull_gf:[63,70,77],note:''});
const profile=materials=>({format:'terrain-grip-1',samples:materials.map(sample)});
assert.deepEqual(measureGrip(sample('tile')),{min:.18,median:.2,max:.22});
assert.equal(measureGrip({...sample('rug'),pull_gf:[77,60,100,63]}).median,(77/350+63/350)/2);
for(const invalid of [{normal_g:0},{source:'unknown'},{material:'__proto__'},{pull_gf:[0,1,2]},{pull_gf:[1,2]},{pull_gf:[1,2,Infinity]}]){
 assert.throws(()=>measureGrip({...sample('tile'),...invalid}));
}
assert.throws(()=>gripValues(profile(['tile','tile'])));
const mj=await load(),policy=new WebAssembly.Module(read('bank-stop.wasm'));
function trial(config,materials,kind,cone){
 const footGrip={...profile(materials),cone},options=kind==='stock'?{}:{footGrip,...(kind==='matched'?{gripReference:true}:{})};
 const r=new Run(mj,policy,{...config,...options});
 try{
  const surface=new Map(),pads=new Set(),id=name=>mj.mj_name2id(r.model,mj.mjtObj.mjOBJ_GEOM.value,name);
  legs.forEach(l=>pads.add(id('pad_'+l)));
  const geoms=[{name:'floor',mu:['yard','gravel'].includes(config.mode)?.60:.65},...r.shapes];
  for(const geom of geoms)surface.set(id(geom.name),{...geom,material:materialOf(geom.name,config.mode)});
  const expected=gripValues(footGrip),changed=geoms.filter(g=>expected.has(materialOf(g.name,config.mode)));
  assert.equal(r.model.npair,kind==='stock'?0:4*changed.length);
  for(let p=0;p<r.model.npair;p++){
   const a=r.model.pair_geom1[p],b=r.model.pair_geom2[p],s=surface.get(pads.has(a)?b:a);
   assert.ok(s&&expected.has(s.material)&&(pads.has(a)||pads.has(b)));
   const mu=kind==='matched'?s.mu:expected.get(s.material);
   for(const v of r.model.pair_friction.slice(5*p,5*p+2))assert.ok(Math.abs(mu-v)<1e-9);
  }
  const observed={},unrelated={stoneFloor:0,otherPad:0};
  function inspectContacts(){
   const contacts=r.data.contact;
   try{for(let i=0;i<contacts.size();i++){
    const c=contacts.get(i);
    try{
     const a=c.geom1,b=c.geom2,s=surface.get(pads.has(a)?b:a);
     if(s&&(pads.has(a)||pads.has(b))){
      const mu=kind==='measured'&&expected.has(s.material)?expected.get(s.material):s.mu;
      const f=c.friction;assert.ok(Math.abs(f[0]-mu)<1e-8&&Math.abs(f[1]-mu)<1e-8,JSON.stringify([kind,s.name,f[0],mu]));
      const stat=observed[s.material]??={contacts:0,min:Infinity,max:0};
      stat.contacts++;stat.min=Math.min(stat.min,f[0]);stat.max=Math.max(stat.max,f[0]);
      if(!expected.has(s.material))unrelated.otherPad++;
     }else if(surface.has(a)&&surface.has(b)){
      const sa=surface.get(a),sb=surface.get(b);
      if(sa.loose||sb.loose){
       assert.ok(Math.abs(c.friction[0]-Math.max(sa.mu,sb.mu))<1e-8);
       unrelated.stoneFloor++;
      }
     }
    }finally{c.delete();}
   }}finally{contacts.delete();}
  }
  inspectContacts();
  const cmd={...defaultCommand,hz:0};
  while(r.ticks<(['home','yard'].includes(config.mode)?18000:9000)&&!r.cutout&&!r.fallen){
   r.tick(cmd);
   if(r.ticks%20===0)inspectContacts();
  }
  const first=r.history[0],start_accel_m_s2=Math.hypot(...first.raw.slice(0,3));
  const v=r.report(),route=r.routeResult();
  return {forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,passed:route?.passed??null,issues:route?.issues??[],
   start_accel_m_s2,cutout:r.cutout,seconds:r.time,pairs:r.model.npair,course_sha256:hash(JSON.stringify(r.shapes)),observed,unrelated};
 }finally{r.dispose();}
}
// Pull a constrained sled at constant speed. The spring force is independent of the contact readings.
function tow(loadPerFoot,angle,mu,cone){
 const mass=4*loadPerFoot,g=9.81,speed=.03,rad=angle*Math.PI/180;
 const pads=legs.map((leg,i)=>'<geom name="pad_'+leg+'" type="sphere" size=".007" pos="'+
   [(i<2?.05:-.05),(i%2?-.04:.04),0].join(' ')+'"/>').join('');
 const xml='<mujoco><option timestep=".002" integrator="implicitfast" iterations="45"/>'+
  '<default><geom condim="3" solref=".009 1" solimp=".92 .98 .001" friction=".65 .004 .00015"/></default>'+
  '<worldbody><geom name="floor" type="plane" size="1 1 .1" priority="1"/><body pos="0 0 .008">'+
  '<joint type="slide" axis="'+[Math.cos(rad),Math.sin(rad),0].join(' ')+'"/><joint type="slide" axis="0 0 1"/>'+
  '<inertial pos="0 0 0" mass="'+mass+'" diaginertia=".003 .003 .004"/>'+pads+'</body></worldbody></mujoco>';
 const record={format:'terrain-grip-1',cone,samples:[{...sample('tile'),pull_gf:[mu*350,mu*350,mu*350]}]};
 const m=mj.MjModel.from_xml_string(applyGrip(xml,[],'flat',record)),d=new mj.MjData(m);
 try{
  for(let k=0;k<250;k++)mj.mj_step(m,d);
  const start=d.qpos[0];let sum=0,velocity=0,n=0;
  for(let k=0;k<1000;k++){
   const force=2200*(start+speed*(k+1)*.002-d.qpos[0])+35*(speed-d.qvel[0]);
   d.qfrc_applied[0]=force;mj.mj_step(m,d);
   if(k>=500){sum+=force;velocity+=d.qvel[0];n++;}
  }
  const actual=sum/n/(mass*g);
  assert.ok(Math.abs(velocity/n-speed)<.0005);
  return {cone,load_per_pad_kg:loadPerFoot,angle_deg:angle,mu,mean_draw_N:sum/n,mean_speed_m_s:velocity/n,effective_mu:actual};
 }finally{d.delete();m.delete();}
}
const pulls=[];
for(const cone of ['pyramidal','elliptic'])for(const load of [.33,.66])for(const mu of [.2,.65])for(const angle of [0,45,90]){
 const result=tow(load,angle,mu,cone);
 const angleScale=angle===45&&cone==='pyramidal'?Math.SQRT1_2:1;
 assert.ok(Math.abs(result.effective_mu-mu*angleScale)<.01,JSON.stringify(result));pulls.push(result);
}

const cases=[];
for(const [mode,height,materials,seeds,varied] of [
 ['flat',0,['tile'],[42],false],['home',20,['tile'],[42,101],false],
 ['home',20,['rug','sill'],[31051,31121],true],['yard',18,['soil'],[31121,31039],true],
 ['home',20,['seam','slick'],[42],false],['yard',16,['base'],[42],false],
 ['gravel',16,['stone'],[42],false],['incline',12,['slope'],[42],false]]){
 for(const seed of seeds){
  const config={mode,height,seed,varied,scanMs:5,voltage:10.5,revision:'bank-stop-v1',bankStart:'surface',shoulder:'printed'};
  const runs={};
  for(const kind of ['stock','matched','measured'])runs[kind]=trial(config,materials,kind,'pyramidal');
  for(const kind of ['matched','measured'])runs[kind+'_elliptic']=trial(config,materials,kind,'elliptic');
  assert.equal(new Set(Object.values(runs).map(r=>r.course_sha256)).size,1);
  for(const m of materials)assert.ok(runs.measured.observed[m]?.contacts>0,JSON.stringify({mode,seed,m,run:runs.measured}));
  if(mode==='yard'||mode==='gravel')assert.ok(runs.measured.unrelated.stoneFloor>0);
  cases.push({config,profile:profile(materials),runs});
  console.log(mode,seed,Object.values(runs).map(v=>[v.forward_mm,v.passed]));
 }
}
const files=['grip-trials.mjs','src/run.mjs','src/world.mjs','src/grip.mjs','src/grip-panel.mjs','src/app.mjs','src/page.html','bank-stop.wasm','src/shoulder-inertia.json','src/shoulder-hulls.json','src/inertia.json','src/geometry.json'];
fs.writeFileSync(new URL('../checks/foot_grip.json',import.meta.url),JSON.stringify({physical_trials:0,engine:mj.mj_versionString(),
 hashes:Object.fromEntries(files.map(p=>[p,hash(read(p))])),pulls,cases},null,2)+'\n');
