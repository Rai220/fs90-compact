import {profiles} from './school-drives.mjs';
import {GRAVITY,staticLoad,loadColor} from './loads.mjs';
const el=id=>document.getElementById(id);
const num=(x,n=1)=>x.toFixed(n).replace('.',',');
const names=['Передняя левая','Передняя правая','Задняя левая','Задняя правая'];
const cells=[];
const signed=x=>(x>0.0005?'+':'')+num(Math.abs(x)<.0005?0:x,3);
export function setupLoads(){
 for(const [key,drive] of Object.entries(profiles))el('drive').add(new Option(drive.label,key));
 for(const [i,name] of names.entries()){
  const label=document.createElement('span');label.textContent=name;el('liveGrid').append(label);
  for(const [j,joint] of ['бедро','колено'].entries()){
   const ch=i*2+j,title=name+' · '+joint;
   const tr=el('channels').insertRow();tr.dataset.joint=ch;
   for(const value of [title,'','','','','',''])tr.insertCell().textContent=value;
   el('traceJoint').add(new Option(title,ch));
   const tile=document.createElement('button');tile.type='button';tile.className='livecell';tile.dataset.channel=ch;
   tile.setAttribute('aria-label',title+' · показать график');tile.title=title+' · показать график';
   tile.onclick=()=>{el('traceJoint').value=ch;el('traceJoint').dispatchEvent(new Event('change'));};
   const moment=document.createElement('b'),percent=document.createElement('span'),bar=document.createElement('i');
   tile.append(moment,percent,bar);el('liveGrid').append(tile);
   cells.push({tr,tile,moment,percent});
  }
 }
 for(const id of ['hipAngle','kneeAngle','share'])el(id).oninput=drawStatic;
 for(const [name,h,k,load] of [['neutral',-20,40,.5],['reach',8,64,1]]){
  el(name).onclick=()=>{el('hipAngle').value=h;el('kneeAngle').value=k;el('share').value=load;drawStatic();};
 }
 drawStatic();
}
export function drawStatic(){
 const h=+el('hipAngle').value,k=+el('kneeAngle').value,share=+el('share').value,d=profiles[el('drive').value];
 const s=staticLoad(h,k,d.mass,share);
 el('hipDisplay').textContent=h+'°';el('kneeDisplay').textContent=k+'°';
 el('leverHip').textContent=num(Math.abs(s.fx));el('leverKnee').textContent=num(Math.abs(s.fx-s.kx));
 el('statHip').textContent=num(s.hip,3);el('statKnee').textContent=num(s.knee,3);
 const hipLever=Math.abs(s.fx),kneeLever=Math.abs(s.fx-s.kx);
 const supportForce=d.cap*1000/Math.max(hipLever,kneeLever);
 el('supportForce').textContent=num(supportForce,2);
 el('supportGrams').textContent=num(supportForce*1000/GRAVITY,0);
 el('limitingJoint').textContent=hipLever>=kneeLever?'бедро':'колено';
 el('vertical').textContent=num(s.force,2);el('simMass').textContent=num(d.mass,d.extra?1:0);
 el('budget').textContent=num(d.cap,3);el('stall').textContent=num(d.stall,3);
 const x=98,y=34,scale=1.62;
 const kx=x+scale*s.kx,ky=y+scale*s.kz,fx=x+scale*s.fx,fy=y+scale*s.fz;
 el('links').setAttribute('points',x+','+y+' '+kx+','+ky+' '+fx+','+fy);
 for(const [id,px,py] of [['pinH',x,y],['pinK',kx,ky],['pinF',fx,fy]]){
  el(id).setAttribute('cx',px);el(id).setAttribute('cy',py);
 }
 el('groundForce').setAttribute('d',`M ${fx} ${fy+28} V ${fy+3}`);
 const arrow=el('actionLine');arrow.setAttribute('d',`M ${fx} 22 V ${fy}`);
 el('kneeLabel').setAttribute('x',kx-8);el('kneeLabel').setAttribute('y',ky-10);
 el('footLabel').setAttribute('x',fx+9);el('footLabel').setAttribute('y',fy+19);
}
export function showLoads(run,pilotLabel){
 cells.forEach(({tr,tile,moment,percent},j)=>{
  const s=run.joints[j],t=run.ticks||1;
  const load=s.use===null?'—':num(100*s.use,0)+'%';
  moment.textContent=signed(s.now);percent.textContent=load;
  tile.setAttribute('aria-pressed',String(j===+el('traceJoint').value));
  tile.style.setProperty('--fill',((s.use??0)*100)+'%');
  tile.style.setProperty('--color',loadColor(s));
  tr.cells[1].textContent=moment.textContent;tr.cells[2].textContent=signed(s.demand);
  tr.cells[3].textContent=num(s.limit,3);tr.cells[4].textContent=num(s.peak,3);
  tr.cells[5].textContent=num(Math.sqrt(s.squares/t),3);tr.cells[6].textContent=num(s.limited/t*100,1)+' %';
 });
 drawTrace(run);
 if(run.step){
  const label={approach:'Поиск кромки',climb:'Высокий шаг',halt:'Попытка закончена · стойка',level:'Возврат к ходьбе'};
  el('stepStatus').textContent=(pilotLabel??(run.auto?label[run.brain.state]:run.drive.gaitTable?'Плавный шаг':'Обычный шаг'))+' · '+
   (run.crossedAt!==null?'Все лапы наверху к '+num(run.crossedAt,2)+' с':'Переход четырьмя лапами пока не подтверждён');
 }
}

function drawTrace(run){
 const canvas=el('torqueTrace'),ctx=canvas.getContext('2d');
 const width=canvas.clientWidth,height=canvas.clientHeight;if(!width||!height)return;
 const dpi=Math.min(window.devicePixelRatio||1,2);
 if(canvas.width!==Math.round(width*dpi)||canvas.height!==Math.round(height*dpi)){
  canvas.width=Math.round(width*dpi);canvas.height=Math.round(height*dpi);
 }
 ctx.setTransform(dpi,0,0,dpi,0,0);ctx.clearRect(0,0,width,height);
 const left=50,right=width-9,top=9,bottom=height-19,mid=(top+bottom)/2;
 const cap=run.drive.cap,j=+el('traceJoint').value;
 ctx.font='10px ui-monospace,monospace';ctx.fillStyle='#b0b8a9';ctx.strokeStyle='#424b44';ctx.lineWidth=1;
 for(const [y,label] of [[top,'+'+num(cap,3)],[mid,'0'],[bottom,'−'+num(cap,3)]]){
  ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();ctx.fillText(label,1,y+3);
 }
 ctx.fillText('−2 с',left,height-3);ctx.textAlign='right';ctx.fillText('сейчас',right,height-3);ctx.textAlign='start';
 const capacity=run.torqueHistory.length/8,count=Math.min(run.ticks,capacity);
 ctx.beginPath();ctx.strokeStyle='#d2ee87';ctx.lineWidth=1.4;
 for(let t=run.ticks-count;t<run.ticks;t++){
  const x=right-(run.ticks-1-t)/(capacity-1)*(right-left);
  const y=mid-run.torqueHistory[(t%capacity)*8+j]/cap*(mid-top);
  if(t===run.ticks-count)ctx.moveTo(x,y);else ctx.lineTo(x,y);
 }
 ctx.stroke();
}
