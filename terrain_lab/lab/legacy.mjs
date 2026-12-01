// Compare with the original 220 g model and its angle-feedback controller on the exact same terrain.
import load from '@mujoco/mujoco';
import fs from 'node:fs';
import {course,terrainGeom} from './src/world.mjs';
import {Run,modelXML} from '../../simulator/src/physics.mjs';
import {DRIVES} from '../../simulator/src/loads.mjs';
const mj=await load(),results=[];
for(const mode of ['home','yard'])for(const seed of [19,31,53,73,101,131]){
 const shapes=course(mode,seed,mode==='home'?20:16),loose=shapes.filter(s=>s.loose);
 let xml=modelXML([],.65,DRIVES.baseline).replace('contype="2" conaffinity="1"','contype="2" conaffinity="5"')
 .replace('size="3 1 .1" contype="1" conaffinity="2"','size="4 2 .1" priority="1" contype="1" conaffinity="6" friction="'+(mode==='yard'?.60:.65)+' .004 .00015"')
 .replace('</worldbody>',()=>shapes.map(terrainGeom).join('')+'</worldbody>');
 if(loose.length)xml=xml.replace(/(<key name="stand" qpos="[^"]+)/,(_,q)=>q+' '+loose.flatMap(s=>[...s.pos,1,0,0,0]).join(' '));
 const r=Object.create(Run.prototype),model=mj.MjModel.from_xml_string(xml);
 Object.assign(r,{mj,model,data:new mj.MjData(model),drive:DRIVES.baseline,speedCurve:true,auto:true,feedbackOnly:true,step:false,
 shapes:[shapes.find(s=>s.name==='sill')||{pos:[5,0,0],size:[.01,.01,.001]}]});r.reset();
 let maxY=0;for(let t=0;t<18000&&!r.fallen;t++){r.tick(1.15,1);maxY=Math.max(maxY,Math.abs(r.data.qpos[1]));}
 const feet=Array.from({length:4},(_,i)=>r.data.site_xpos[i*3]);
 results.push({mode,seed,final_x_mm:Math.round(r.data.qpos[0]*1000),max_lateral_mm:Math.round(maxY*1000),fallen:r.fallen,
  endpoint:feet.every(x=>x>(mode==='home'?1.103:1.110)),brain:r.brain.state});r.dispose();
}
fs.writeFileSync(new URL('../checks/fs90_comparison.json',import.meta.url),JSON.stringify(results,null,2));
