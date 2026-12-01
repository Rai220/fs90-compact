import {readMeter,meterStats,railMinima,cutoffRail,shaftStep} from './power.mjs';

const el=id=>document.getElementById(id),num=(x,d=2)=>Number.isFinite(x)?x.toFixed(d).replace('.',','):'—';
const legNames=['Передняя левая','Передняя правая','Задняя левая','Задняя правая'];
export const exampleMeter='time_s,voltage_v,current_a\n'+
 Array.from({length:201},(_,i)=>{
  const t=i/20,load=i<40||i>=180?1:i%20<5?6:3;
  return [t.toFixed(2),(11.6-.06*load).toFixed(2),load].join(',');
 }).join('\n');
export function describeCutoff(reason){
 const cut=cutoffRail(reason);
 return cut?'Отключение по питанию · ID '+cut.id+' · '+num(cut.v,1)+' В · '+num(cut.t,3)+' с.':'';
}
// Plot bucket ranges so short observed peaks survive display decimation. Blank buckets stay blank.
function chart(rows,maxGap){
 const c=el('meterPlot'),g=c.getContext('2d'),w=c.width,h=c.height,left=45,right=w-8,top=17,bottom=h-23;
 const duration=rows.at(-1).t-rows[0].t,x=t=>left+(right-left)*(t-rows[0].t)/duration;
 const tracks=[{value:r=>r.v,name:'В',color:'#0e679a'},{value:r=>r.a,name:'А',color:'#a64c20'}];
 g.clearRect(0,0,w,h);g.font='12px system-ui';
 for(const [j,tr] of tracks.entries()){
  let lo=j===0?Infinity:0,hi=j===0?-Infinity:0;
  for(const r of rows){const n=tr.value(r);lo=Math.min(n,lo);hi=Math.max(n,hi);}
  if(j===0){lo=Math.max(0,Math.floor((lo-.04)*10)/10);hi=Math.ceil((hi+.04)*10)/10;}
  if(lo===hi)hi++;
  const y0=top+j*(bottom-top)/2,y1=y0+(bottom-top)/2-11,y=n=>y1-(n-lo)*(y1-y0)/(hi-lo);
  g.fillStyle=tr.color;g.textAlign='left';g.fillText(num(hi,1)+' '+tr.name,0,y0+3);g.fillText(num(lo,1),0,y1+2);
  const baseline=y(j===0?lo:0);
  g.strokeStyle='#c4c9bf';g.beginPath();g.moveTo(left,baseline);g.lineTo(right,baseline);g.stroke();
  g.strokeStyle=tr.color;g.lineWidth=1.4;g.beginPath();
  let col=-1,first=0,min=0,max=0,last=0,lastT=-Infinity;
  function flush(){if(col<0)return;g.lineTo(col,y(first));g.lineTo(col,y(min));g.lineTo(col,y(max));g.lineTo(col,y(last));}
  for(const r of rows){
   const next=Math.round(x(r.t)),v=tr.value(r),breakHere=r.t-lastT>maxGap+1e-9;
   if(breakHere||next!==col){flush();if(breakHere)g.moveTo(next,y(v));col=next;first=min=max=v;}
   else{min=Math.min(min,v);max=Math.max(max,v);}
   last=v;lastT=r.t;
  }
  flush();g.stroke();
 }
 g.fillStyle='#34483d';g.fillText(num(rows[0].t,1)+' с',left,h-3);
 g.textAlign='right';g.fillText(num(rows.at(-1).t,1)+' с',right,h-3);
}
function interval(frames,i){
 const s=frames[i].shaft;
 if(s)return {positive:s.positive_j,negative:s.negative_j,peak:s.peak_w,dt:s.steps*.002};
 const a=shaftStep(frames[i-1],frames[i]);return a&&{...a,peak:a.positive/a.dt};
}
export function attachPowerPanel(get,showDemo){
 let rows=null,label='',previous=null,seen=0,work=0,absorbed=0,seconds=0,peak=0,cutAt='',cachedRail,lastRailIndex=-1;
 const panel=el('powerPanel');
 function meter(){
  if(!rows)return;
  try{
   const gap=el('meterGap').valueAsNumber,v=meterStats(rows,gap),capacity=el('usableMah').valueAsNumber;
   const runtime=el('usableMah').validity.valid&&capacity>0&&v.netA>0&&v.gaps===0?60*(capacity/1000)/v.netA:null;
   el('meterTitle').textContent=label+' · '+rows.length+' отсчётов · учтено '+num(v.seconds)+' из '+num(v.span)+' с · пропусков '+v.gaps+'.';
   el('meterRead').textContent='Минимум '+num(v.minV)+' В · пик разряда '+num(Math.max(0,v.peak))+' А · пик отдаваемой мощности '+num(Math.max(0,v.peakW),1)+' Вт.';
   el('meterEnergy').textContent=v.seconds?'Отдано '+num(v.drawMah)+' мА·ч / '+num(v.drawWh,4)+' Вт·ч. Обратный поток '+
    num(v.returnMah)+' мА·ч / '+num(v.returnWh,4)+' Вт·ч. Средний ток с учётом знака '+num(v.netA)+' А.':'Интервал интегрирования отсутствует.';
   el('meterRuntime').textContent=runtime===null?'':'При таком среднем токе и введённой полезной ёмкости · '+num(runtime,1)+' мин.';
   chart(rows,gap);el('meterData').hidden=false;el('meterError').textContent='';
  }catch(e){el('meterData').hidden=true;el('meterError').textContent=e.message;}
 }
 function load(text,name){rows=readMeter(text);label=name;meter();}
 el('meterExample').onclick=()=>load(exampleMeter,'Демонстрационный ваттметр');
 el('meterFile').onchange=async e=>{
  try{const f=e.target.files[0];if(!f)return;if(f.size>8e6)throw Error('Файл больше 8 МБ.');
   load(await f.text(),f.name);
  }catch(err){rows=null;el('meterData').hidden=true;el('meterError').textContent=err.message;}
  finally{e.target.value='';}
 };
 el('meterClear').onclick=()=>{rows=null;el('meterError').textContent='';el('meterData').hidden=true;};
 el('meterGap').oninput=el('usableMah').oninput=meter;
 el('railDemo').onclick=showDemo;
 function update(){
  if(!panel.open)return;
  const {frames,hardware,reason,index}=get();
  if(previous!==frames||frames.length<seen){previous=frames;seen=0;work=0;absorbed=0;seconds=0;peak=0;cutAt='';cachedRail=null;lastRailIndex=-1;}
  if(hardware){
   if(!cachedRail||seen!==frames.length){cachedRail=railMinima(frames);seen=frames.length;}
   const v=frames[index]?.servo?.voltage_v;
   el('powerRun').textContent=cachedRail.spread?'Разброс между приводами в одном опросе до '+num(cachedRail.spread.range,1)+' В.':'Запись без телеметрии напряжения.';
   if(lastRailIndex!==index){
    lastRailIndex=index;
    el('railRows').replaceChildren();
    for(const [i,r] of cachedRail.legs.entries()){
     if(!r)continue;
     const tr=el('railRows').insertRow();
     for(const value of [legNames[i],v?num(Math.min(...v.slice(3*i,3*i+3)),1):'—',num(r.v,1),'ID '+r.id+' · '+num(r.t,3)+' с'])tr.insertCell().textContent=value;
    }
   }
   cutAt=describeCutoff(reason);
  }else{
   for(let i=Math.max(1,seen);i<frames.length;i++){
    const s=interval(frames,i);if(!s)continue;
    work+=s.positive;absorbed+=s.negative;seconds+=s.dt;peak=Math.max(peak,s.peak);
   }
   seen=frames.length;
   const now=index>0?interval(frames,index):null;
   el('powerRun').textContent=seconds?'На 12 валах за весь записанный участок '+num(seconds)+' с · положительная работа '+num(work,1)+
    ' Дж · отрицательная работа по модулю '+num(absorbed,1)+' Дж. Средняя положительная мощность '+num(work/seconds)+
    ' Вт, максимум за '+(frames[0]?.shaft?'2 мс ':'20 мс (оценка по сохранённым кадрам) ')+num(peak)+' Вт, выбранный интервал '+num(now?.positive/now?.dt)+' Вт.':'Запустите заезд для расчёта работы на валах.';
  }
  el('railTable').hidden=!hardware||!cachedRail?.spread;
  el('powerCut').textContent=hardware?cutAt:'';
 }
 panel.ontoggle=()=>{if(panel.open)update();};return update;
}
