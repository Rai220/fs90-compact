// Relative surface velocity at the solved contact point (MuJoCo ground truth).
// Platform motion and rigid rotation of a foot about the contact are both included.
const legs=['fl','fr','rl','rr'];
function pointVelocity(mj,m,d,geom,point,buffer){
 if(m.geom_bodyid[geom]===0)return [0,0,0];
 const v=buffer.GetView();
 mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_GEOM.value,geom,v,0);
 const a=3*geom,x=point[0]-d.geom_xpos[a],y=point[1]-d.geom_xpos[a+1],z=point[2]-d.geom_xpos[a+2];
 return [v[3]+v[1]*z-v[2]*y,v[4]+v[2]*x-v[0]*z,v[5]+v[0]*y-v[1]*x];
}
export class PadSlip{
 constructor(run){
  this.run=run;
  const {mj,model}=run;
  this.pads=legs.map(k=>mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM.value,'pad_'+k));
  this.sensor=new mj.DoubleBuffer(6);
 }
 sample(){
  const {mj,model:m,data:d}=this.run,rows=legs.map(()=>({normal:0,speed:0,side:0}));
  const contacts=d.contact;
  try{
   for(let j=0;j<contacts.size();j++){
    const c=contacts.get(j);
    try{
     const a=this.pads.indexOf(c.geom1),b=this.pads.indexOf(c.geom2);
     if(c.efc_address<0||(a<0)===(b<0))continue;
     const pad=a>=0?c.geom1:c.geom2,other=a>=0?c.geom2:c.geom1;
     // Only compare soles with terrain. Loose stones are moving terrain bodies.
     if(!(m.geom_contype[other]&5))continue;
     const f=this.sensor.GetView();mj.mj_contactForce(m,d,j,f);
     const n=f[0];if(n<=0)continue;
     const body=pointVelocity(mj,m,d,pad,c.pos,this.sensor),ground=pointVelocity(mj,m,d,other,c.pos,this.sensor);
     const v=body.map((u,k)=>u-ground[k]),frame=c.frame;
     const normalVelocity=v[0]*frame[0]+v[1]*frame[1]+v[2]*frame[2];
     const tangent=v.map((u,k)=>1000*(u-normalVelocity*frame[k]));
     const row=rows[Math.max(a,b)];row.normal+=n;row.speed+=n*Math.hypot(...tangent);row.side+=n*tangent[1];
    }finally{c.delete();}
   }
  }finally{contacts.delete();}
  return rows.map(r=>r.normal>.15?{normal:r.normal,speed:r.speed/r.normal,side:r.side/r.normal}:null);
 }
 dispose(){this.sensor.delete();}
}

export function validPadSlip(v){
 return Array.isArray(v)&&v.length===4&&v.every(r=>r===null||(Array.isArray(r)&&r.length===3&&
  r.every(Number.isFinite)&&r[0]>.149&&r[1]>=0&&Math.abs(r[2])<=r[1]+.011));
}

// Capture the same physics instant as qpos at the start of each 20 ms observation,
// even when the simulated servo bus takes several physics ticks to return the angles.
export function runWithPadSlip(run,command){
 const probe=new PadSlip(run);
 const end=run.crossing?40000:['home','yard'].includes(run.config.mode)?18000:9000;
 let pending=null,firstEdge=null;
 try{
  while(run.ticks<end&&!run.cutout&&!run.fallen){
   if(run.ticks%10===0)pending=probe.sample().map(r=>r&&[r.normal,r.speed,r.side].map(x=>Math.round(x*100)/100));
   const count=run.history.length;
   run.tick(command);
   if(count<run.history.length)run.history.at(-1).padSlip=pending;
   if(firstEdge===null&&run.crossing?.offSide)firstEdge=run.time;
  }
 }finally{probe.dispose();}
 return firstEdge;
}
