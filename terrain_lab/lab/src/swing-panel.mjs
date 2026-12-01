import {foot} from './leg-fixture.mjs';
import {legs} from './world.mjs';

// Both traces use the same clock. Draw encoder forward kinematics in a leg-fixed frame.
export function swingPanel(kinematics,open){
 const el=id=>document.getElementById(id),panel=el('swingPair'),canvas=el('swingPaths');
 const colors=['#995518','#11649a'];
 let traces=[],cached='';
 function clear(){traces=[];cached='';panel.hidden=true;}
 function set(original,modified){
  clear();traces=[original,modified].map(r=>({config:r.config,frames:r.history}));
  if(traces.some(r=>!r.frames.length)){clear();return;}
  const joint=original.cutout?.joint??modified.cutout?.joint;
  if(Number.isInteger(joint))el('joint').value=joint;
 }
 function update(frames,index,joint){
  const match=traces.find(t=>t.frames===frames);
  panel.hidden=!match;
  if(!match)return;
  const shared=Math.min(...traces.map(t=>t.frames.length))-1;
  const end=Math.max(0,Math.min(index,shared)),leg=Math.floor(joint/3),key=end+'-'+leg;
  for(const [i,id] of ['swingOriginal','swingModified'].entries()){
   const button=el(id);
   button.setAttribute('aria-pressed',String(traces[i]===match));
   button.onclick=()=>open(traces[i],end);
  }
  if(cached===key)return;
  cached=key;
  const start=Math.max(0,end-60);
  const paths=traces.map(t=>t.frames.slice(start,end+1).map(f=>{
   const [x,,down]=foot(kinematics,legs[leg],f.measured.slice(leg*3,leg*3+3));return [x,-down];
  }));
  const names=['левая передняя','правая передняя','левая задняя','правая задняя'];
  const seconds=k=>traces[0].frames[k].time.toFixed(2).replace('.',',');
  el('swingWindow').textContent=names[leg][0].toUpperCase()+names[leg].slice(1)+' лапа · '+seconds(start)+'–'+seconds(end)+
   ' с. Общая запись до '+seconds(shared)+' с.';
  const points=paths.flat(),xs=points.map(p=>p[0]),zs=points.map(p=>p[1]);
  const g=canvas.getContext('2d'),w=canvas.width,h=canvas.height;
  const minX=Math.floor((Math.min(...xs)-3)/10)*10,maxX=Math.ceil((Math.max(...xs)+3)/10)*10;
  const minZ=Math.floor((Math.min(...zs)-3)/10)*10,maxZ=Math.ceil((Math.max(...zs)+3)/10)*10;
  const scale=Math.min((w-77)/(maxX-minX),(h-48)/(maxZ-minZ));
  const x=v=>48+(w-77-(maxX-minX)*scale)/2+(v-minX)*scale,y=v=>h-28-(v-minZ)*scale;
  g.clearRect(0,0,w,h);g.font='12px system-ui';g.lineWidth=1;
  for(let v=minX;v<=maxX;v+=10){
   g.strokeStyle='#d4dacf';g.beginPath();g.moveTo(x(v),y(minZ));g.lineTo(x(v),y(maxZ));g.stroke();
   g.fillStyle='#425044';g.textAlign='center';g.fillText(v,x(v),h-11);
  }
  for(let v=minZ;v<=maxZ;v+=10){
   g.strokeStyle='#d4dacf';g.beginPath();g.moveTo(x(minX),y(v));g.lineTo(x(maxX),y(v));g.stroke();
   g.fillStyle='#425044';g.textAlign='right';g.fillText(v,x(minX)-5,y(v)+4);
  }
  paths.forEach((points,i)=>{
   g.strokeStyle=g.fillStyle=colors[i];g.lineWidth=2.2;g.setLineDash(i?[]:[5,3]);
   g.beginPath();points.forEach(([a,b],j)=>j?g.lineTo(x(a),y(b)):g.moveTo(x(a),y(b)));g.stroke();g.setLineDash([]);
   const [a,b]=points.at(-1);g.beginPath();g.arc(x(a),y(b),i?3:4.5,0,2*Math.PI);g.fill();
  });
 }
 return {clear,set,update};
}
