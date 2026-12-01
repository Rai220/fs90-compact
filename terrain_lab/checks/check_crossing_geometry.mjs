// Intersect the exact rendered triangle grid at test points, then cast rays into the compiled MuJoCo geom.
import assert from 'node:assert/strict';
import load from '../lab/node_modules/@mujoco/mujoco/mujoco.js';
import {course,modelXML} from '../lab/src/world.mjs';
import {crossingMesh} from '../lab/src/crossing.mjs';
const mj=await load();
for(const deg of [-18,-9,0,12,18]){
 const shapes=course('crossing',23,deg,false),s=shapes[0],mesh=crossingMesh(s);
 const model=mj.MjModel.from_xml_string(modelXML('crossing',shapes,1.35,undefined,undefined,'printed')),d=new mj.MjData(model);
 try{
  mj.mj_forward(model,d);
  const id=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM.value,'slope');
  const elevation=(x,y)=>1-mj.mj_rayHfield(model,d,id,[x,y,1],[0,0,-1],null);
  assert.ok(Math.abs((elevation(1.2,.2)-elevation(1.2,-.2))/.4-Math.tan(deg*Math.PI/180))<.00001);
  assert.ok(elevation(s.entry+.000001,.15)<.000002&&elevation(s.exit-.000001,-.1)<.000002);
  let worst=0;
  for(let n=0;n<mesh.indices.length;n+=3){
   const [a,b,c]=mesh.indices.slice(n,n+3);
   const at=k=>s.pos[k]+s.size[k]*(mesh.positions[3*a+k]+mesh.positions[3*b+k]+mesh.positions[3*c+k])/3;
   worst=Math.max(worst,Math.abs(at(2)-elevation(at(0),at(1))));
  }
  assert.ok(worst<.000003,'display/physics surface mismatch '+worst);
  console.log(deg,mesh.indices.length/3,'triangles; maximum discrepancy (mm)',1000*worst);
 }finally{d.delete();model.delete();}
}
