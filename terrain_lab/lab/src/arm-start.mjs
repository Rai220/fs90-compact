// The removable cradle supports the chassis and the twelve joints at CAD neutral, with all motors off.
export const armGaits={'support-step-v2':0,'bank-stance-v1':1,'bank-stop-v1':2,'swing-clearance-v1':2,'edge-swing-v1':2,'crawl-v1':2,'terrain-auto-v1':2,'traverse-v1':2,'descent-v1':2,'bank-stride-v1':2};
export function seedAttitude(policy,config){
 const pose=config.armPose;
 if(pose===undefined)return;
 if(!Array.isArray(pose)||pose.length!==2||pose.some(a=>!Number.isFinite(a)||Math.abs(a)>.601)||
    !Object.hasOwn(armGaits,config.revision)||!policy.armSeed)throw Error('Несовместимая начальная ориентация ESP32.');
 policy.armSeed(...pose,armGaits[config.revision]);
}
export function cradle(xml){
 const joints=['fl','fr','rl','rr'].flatMap(leg=>['roll','hip','knee'].map(axis=>
  '<joint joint1="j_'+leg+'_'+axis+'" solref=".004 1"/>'));
 return xml.replace('</worldbody>','</worldbody><equality><weld body1="world" body2="chassis" solref=".004 1"/>'+joints.join('')+'</equality>');
}
export function releaseCradle(run,random){
 const {mj,model,data,policy,config}=run;
 if(!['checked','first'].includes(config.armStart)||!Object.hasOwn(armGaits,config.revision)||!policy.armSample||model.neq!==13)throw Error('Не загружена модель проверки включения.');
 policy.armReset();
 const noise=size=>config.noise?(random()-.5)*2*size:0;
 const samples=[];let ready=false,motorPeak=0;
 // Start the approach on the floor if the generated carpet edge would bisect the neutral footprint.
 const rug=run.shapes.find(s=>s.name==='carpet'||s.name==='rug');
 let backoff=0;
 if(rug){
  mj.mj_forward(model,data);
  const front=Math.max(...run.footSites.map(site=>data.site_xpos[3*site]));
  backoff=Math.max(0,front+.008-(rug.pos[0]-rug.size[0]));
  model.eq_data[3]-=backoff;data.qpos[0]-=backoff;
 }
 model.actuator_forcerange.fill(0);
 // The external support lowers at up to 4 mm/s until the pads carry about 90% of normal weight.
 // Force readings are available to this placement fixture only.
 const initialZ=model.eq_data[5],grade=run.bank?.roll??0;
 const target=.90*config.mass*9.81*Math.cos(grade*Math.PI/180);
 if((config.armSupport??'feet')==='feet'){
  let stable=0;
  for(let i=0;i<1500&&stable<15;i++){
   mj.mj_step(model,data);
   const loads=data.sensordata.subarray(0,4),delta=target-loads.reduce((a,b)=>a+b,0);
   stable=Math.abs(delta)<.02*target&&loads.every(n=>n>.1)?stable+1:0;
   model.eq_data[5]-=Math.max(-.000008,Math.min(.000008,delta*.0000008));
  }
  if(stable<15)throw Error('Не удалось выставить четыре стопы под нагрузку перед включением.');
 }
 for(let i=0;i<500&&!ready;i++){
  mj.mj_step(model,data);
  motorPeak=Math.max(motorPeak,...data.actuator_force.map(Math.abs));
  if((i+1)%10)continue;
  const read=(start,size)=>Array.from(data.sensordata.slice(start,start+3),x=>Math.fround(x+noise(size)));
  const accel=read(7,.09),gyro=read(4,.003),us=(i+1)*2000;
  ready=Boolean(policy.armSample(us,...accel,...gyro,1));
  samples.push({us,accel,gyro,count:policy.armCount()});
 }
 if(!ready)throw Error('За 1 с на опоре не получены шесть неподвижных отсчётов IMU.');
 const pose=[policy.armAngle(0),policy.armAngle(1)];
 if(config.armStart==='checked'){
  config.armPose=pose;
  seedAttitude(policy,config);
 }else{
  // Same gait and physical release, using the original first-frame estimator.
  policy.armGait(armGaits[config.revision]);
  delete config.armPose;
 }
 // Isolate the support wrench. Contact and joint-limit reactions stay in the solver.
 if(config.armRelease==='gentle'){
  const forces=Array.from(data.efc_force,(f,i)=>data.efc_type[i]===mj.mjtConstraint.mjCNSTR_EQUALITY.value?f:0);
  mj.mj_mulJacTVec(model,data,data.qfrc_applied,forces);
  run.armAssist=data.qfrc_applied.slice();
 }
 const held=Array.from(data.qpos),padLoads=Array.from(data.sensordata.slice(0,4));
 data.eq_active.fill(0);run.limits();mj.mj_forward(model,data);
 return {samples,pose,motor_peak_nm:motorPeak,start_backoff_mm:1000*backoff,held,support_force_z_n:run.armAssist?.[2]??null,pad_loads_n:padLoads,lowered_mm:1000*(initialZ-model.eq_data[5]),first_free_accel:Array.from(data.sensordata.slice(7,10))};
}
