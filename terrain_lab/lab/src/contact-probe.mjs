// Ground truth for the dynamics inspector. The controller receives only its normal sensor observations.
import {Run} from './run.mjs';
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const vector=(arr,i)=>Array.from(arr.subarray(3*i,3*i+3));
const rad=180/Math.PI;
const legNames=['fl','fr','rl','rr'],axes=['roll','hip','knee'];
const rotateBack=(frame,v)=>[0,1,2].map(k=>frame[k]*v[0]+frame[k+3]*v[1]+frame[k+6]*v[2]);

export class ContactProbe {
 constructor(run,j){
  if(!Number.isInteger(j)||j<0||j>11)throw Error('Неизвестный сустав.');
  this.run=run;this.j=j;
  const {mj,model:m}=run;
  const id=(type,k)=>mj.mj_id2name(m,type.value,k);
  const body=run.index[legNames[Math.floor(j/3)]+'_'+axes[j%3]];
  this.joint=m.body_jntadr[body];this.dof=m.jnt_dofadr[this.joint];
  this.names=[];this.inside=[];
  for(let g=0;g<m.ngeom;g++){
   let b=m.geom_bodyid[g];
   this.names.push(m.names[m.name_geomadr[g]]?id(mj.mjtObj.mjOBJ_GEOM,g):id(mj.mjtObj.mjOBJ_BODY,b));
   while(b&&b!==body)b=m.body_parentid[b];this.inside.push(b===body);
  }
  this.local=new mj.DoubleBuffer(6);this.generalized=new mj.DoubleBuffer(m.nv);
 }
 dispose(){this.generalized.delete();this.local.delete();}
 sample(){
  const {run,joint,dof,j}=this,{mj,data:d,model:m}=run;
  const pivot=vector(d.xanchor,joint),axis=vector(d.xaxis,joint),contacts=[];
  const torque=(p,force,spin)=>dot(axis,cross(p.map((x,i)=>x-pivot[i]),force))+dot(axis,spin);
  const local=this.local.GetView(),vec=d.contact;
  let total=0;
  try{for(let i=0;i<vec.size();i++){
   const c=vec.get(i);
   try{
    const a=c.geom1,b=c.geom2,sign=Number(this.inside[b])-Number(this.inside[a]);
    if(!sign||c.efc_address<0)continue;
    mj.mj_contactForce(m,d,i,local);
    if(local[0]<=1e-8)continue;
    const frame=c.frame,point=Array.from(c.pos),normal=[0,1,2].map(k=>sign*frame[k]);
    const f=rotateBack(frame,local).map(x=>sign*x),spin=rotateBack(frame,local.subarray(3)).map(x=>sign*x);
    const moment=torque(point,f,spin),len=Math.hypot(...f);
    const normalMoment=torque(point,normal.map(x=>x*local[0]),[0,0,0]);
    const part=sign===1?b:a,terrain=sign===1?a:b;
    total+=moment;
    const memberFrame=d.xmat.subarray(9*m.geom_bodyid[part],9*m.geom_bodyid[part]+9);
    const outwardLocal=rotateBack(memberFrame,normal).map(x=>-x);
    contacts.push({outward_local:outwardLocal,part:this.names[part],surface:this.names[terrain],point_m:point,normal,force_n:f,
     normal_n:local[0],force_norm_n:len,moment_nm:moment,normal_moment_nm:normalMoment,
     lever_mm:1000*dot(axis,cross(point.map((x,k)=>x-pivot[k]),f))/len});
   }finally{c.delete();}
  }}finally{vec.delete();}
  // Compare the independently reconstructed moment with only contact rows of the constraint Jacobian.
  const firstContact=mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS.value;
  const rows=Array.from(d.efc_force,(f,i)=>d.efc_type[i]>=firstContact?f:0),generalized=this.generalized.GetView();
  if(rows.length)mj.mj_mulJacTVec(m,d,generalized,rows);else generalized.fill(0);
  const reference=generalized[dof],angle=d.qpos[m.jnt_qposadr[joint]]*rad;
  const range=Array.from(m.jnt_range.subarray(2*joint,2*joint+2),v=>v*rad);
  return {contacts,axis,pivot_m:pivot,contact_nm:total,reference_nm:reference,other_constraint_nm:d.qfrc_constraint[dof]-reference,
   motor_nm:d.actuator_force[j],motor_range_nm:Array.from(m.actuator_forcerange.subarray(2*j,2*j+2)),
   angle_deg:angle,limit_deg:range,limit_margin_deg:Math.min(angle-range[0],range[1]-angle)};
 }
}

// Replay from the original release with the recorded commands. The state and forces of an arbitrary saved
// pose alone cannot reproduce frictional contacts or a moving stone.
export async function inspectContactWindow(mj,wasm,config,frames,joint,end,progress){
 if(!Number.isInteger(end)||end<0||end>=frames.length||!frames[end].qpos)throw Error('Нужен кадр физического заезда.');
 const start=Math.max(0,end-20),run=new Run(mj,wasm,config);
 let probe;
 try{
  probe=new ContactProbe(run,joint);const samples=[];
  for(let i=0;i<=end;i++){
   const f=frames[i],cmd={...f.command,hz:f.command.requestedHz??f.command.hz};
   if(config.stopTest&&run.ticks===Math.round(config.stopTest.stop_s*500))run.model.opt.noslip_iterations=config.stopTest.noslip_iterations;
   const state=i>=start?probe.sample():null;
   for(let t=0;t<10&&!run.fallen&&!run.cutout;t++)run.tick(cmd);
   const calc=run.history[i];
   const near=(a,b,tol)=>a?.length===b?.length&&a.every((v,k)=>Math.abs(v-b[k])<=tol);
   if(!calc||!near(calc.qpos,f.qpos,1e-7)||!near(calc.effort,f.effort,1e-5)||
      !near(calc.raw,f.raw,1e-4)||!near(calc.measured,f.measured,.001)||!near(calc.out.angles,f.out.angles,.001)||
      calc.out.state!==f.out.state||calc.out.reason!==f.out.reason||calc.cutout?.reason!==f.cutout?.reason)
    throw Error('Физика разошлась с записью на кадре '+i+'. Проверьте версию полигона и условия старта.');
   if(state){
    if(Math.abs(state.reference_nm-state.contact_nm)>1e-5||Math.abs(f.effort[joint]-state.motor_nm)>1e-5)
     throw Error('Невязка сил или времени измерения на кадре '+i+'.');
    samples.push({...state,frame:i,time:f.time,target_deg:f.out.angles[joint],measured_deg:f.measured[joint]});
   }
   if(progress&&i%60===0)await progress(i,end);
  }
  return samples;
 }finally{probe?.dispose();run.dispose();}
}
