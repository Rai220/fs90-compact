// Motion against an independent moving surface, including rolling and tangential projection.
import assert from 'node:assert/strict';
import load from '../lab/node_modules/@mujoco/mujoco/mujoco.js';
import {PadSlip} from '../lab/src/pad-slip.mjs';
const mj=await load();
const model=mj.MjModel.from_xml_string('<mujoco><worldbody>'+
 '<body name="platform"><joint name="belt" type="slide" axis="0 1 0"/><geom name="stone" type="box" size=".2 .2 .01" mass="4" contype="4" conaffinity="2"/></body>'+
 '<body name="leg" pos="0 0 .0198"><freejoint/><geom name="pad_fl" type="sphere" size=".01" mass="1" contype="2" conaffinity="5"/></body></worldbody></mujoco>');
const data=new mj.MjData(model),probe=new PadSlip({mj,model,data});
const jac=new mj.DoubleBuffer(3*model.nv),rot=new mj.DoubleBuffer(3*model.nv);
try{
 function sample(belt,side,omega,lift=0){
  data.qvel.fill(0);data.qvel[0]=belt;data.qvel[2]=side;data.qvel[4]=omega;data.qpos[3]=.0198+lift;
  mj.mj_forward(model,data);
  const [pad,...rest]=probe.sample();assert.ok(rest.every(v=>v===null));
  if(lift){assert.equal(pad,null);return null;}
  assert.ok(pad.normal>.15);
  const cs=data.contact,c=cs.get(0);
  try{
   const point=Array.from(c.pos),vel=b=>{
    const jp=jac.GetView();mj.mj_jac(model,data,jp,rot.GetView(),point,b);
    return Array.from({length:3},(_,k)=>data.qvel.reduce((sum,v,j)=>sum+v*jp[k*model.nv+j],0));
   };
   const a=vel(model.geom_bodyid[probe.pads[0]]),b=vel(model.geom_bodyid[mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM.value,'stone')]);
   const reference=a.map((v,j)=>v-b[j]);
   assert.ok(Math.abs(1000*reference[1]-pad.side)<1e-7);
  }finally{c.delete();cs.delete();}
  return pad;
 }
 assert.ok(Math.abs(sample(0,.12,0).speed-120)<1e-7);
 assert.ok(Math.abs(sample(.09,.12,0).side-30)<1e-7);
 assert.ok(sample(.12,.12,0).speed<1e-7);
 const rolling=sample(0,.12,-12);assert.ok(rolling.speed<2);
 sample(0,0,0,.03);
 console.log('120 mm/s sliding, 30 mm/s relative to platform, translating together, rolling and unloaded pad verified.');
}finally{jac.delete();rot.delete();probe.dispose();data.delete();model.delete();}
