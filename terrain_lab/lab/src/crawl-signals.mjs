// Bench inputs, no physics: replay one gait cycle stream while altering one kind of sensor.
import geometry from './geometry.json' with {type:'json'};
import {defaultCommand,drivePolicy,newPolicy} from './run.mjs';

export function crawlSignals(wasm){
 const {front,down}=geometry.sensor_xyz_m,downMm=160;
 const frontMm=(downMm+1000*(front[2]-down[2]))/Math.cos(35*Math.PI/180);
 const reference=[];
 function experiment(kind){
  const p=newPolicy(wasm),events=[];let desired=Array(12).fill(0),last=-1;
  for(let i=0;i<450;i++){
   const measured=(kind==='stopped'||kind==='blind'?reference[i]:desired).slice();
   const raw=[0,0,9.80665,0,0,0,downMm,frontMm,.4,0,15];
   if(kind==='walk')reference.push(measured);
   if(kind==='lag'&&i>=70&&i<200){measured[1]-=18;measured[4]-=18;}
   if(kind==='stopped'||kind==='blind')raw[8]=0;
   if(kind==='blind')raw[10]&=~4;
   if(kind==='rise'&&i>=100&&i<150)raw[7]-=22;
   const out=drivePolicy(p,{measured,raw,command:defaultCommand});desired=out.angles;
   if(out.state!==last){events.push({frame:i,state:out.state,reason:out.reason});last=out.state;}
  }
  return events;
 }
 return Object.fromEntries(['walk','stopped','blind','lag','rise'].map(k=>[k,experiment(k)]));
}
