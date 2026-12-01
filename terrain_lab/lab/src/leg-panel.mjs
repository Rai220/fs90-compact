import {poseLabels,guideAngles,inspectTeach} from './teach-pose.mjs';
import {View} from './view.mjs';
import {idsFor,fixturePolicy,makeFixture,simulateLeg,inspectLeg,pressReading} from './leg-fixture.mjs';
import bank from '../../checks/press_route.json' with {type:'json'};
const $=id=>document.getElementById(id);
const num=(v,d=1)=>v.toLocaleString('ru-RU',{minimumFractionDigits:d,maximumFractionDigits:d});
function graph(points,idx){
 const c=$('legPath'),g=c.getContext('2d');g.clearRect(0,0,c.width,c.height);
 const colors=['#277489','#ae6533'];
 const all=points.flatMap(p=>[p.goal,p.actual]);
 const min=[0,1,2].map(j=>Math.min(...all.map(p=>p[j]))),max=[0,1,2].map(j=>Math.max(...all.map(p=>p[j])));
 const scale=Math.min(5,190/Math.max(1,max[0]-min[0],max[1]-min[1]),96/Math.max(1,max[2]-min[2]));
 [0,1].forEach((axis,panel)=>{
  const x0=panel*c.width/2;
  g.fillStyle='#34493e';g.font='13px sans-serif';g.fillText(panel?'Вид спереди · наружу':'Вид сбоку · вперёд',x0+10,18);
  const project=p=>[x0+16+(p[axis]-min[axis])*scale,126+(p[2]-max[2])*scale];
  g.strokeStyle='#d2d9cd';g.lineWidth=1;g.beginPath();g.moveTo(x0+9,125);g.lineTo(x0+220,125);g.stroke();
  for(const [k,key] of ['goal','actual'].entries()){
   g.strokeStyle=colors[k];g.lineWidth=2;g.beginPath();
   points.forEach((p,i)=>{const [x,y]=project(p[key]);if(i)g.lineTo(x,y);else g.moveTo(x,y);});g.stroke();
   const [x,y]=project(points[idx][key]);g.fillStyle=colors[k];g.beginPath();g.arc(x,y,k?3:4.5,0,2*Math.PI);g.fill();
  }
  g.fillStyle='#516255';g.font='11px sans-serif';g.fillText('10 мм',x0+167,148);
  g.fillRect(x0+165,133,10*scale,1.5);
 });
}
function endLabel(end){
 if(end==='leg complete')return 'Шаг завершён';
 if(end.startsWith('leg tracking id='))return 'Снятие момента по ошибке сустава ID '+end.split('=')[1];
 if(end.startsWith('leg temperature id='))return 'Снятие момента по температуре ID '+end.split('=')[1];
 if(end.startsWith('leg voltage id='))return 'Снятие момента по напряжению ID '+end.split('=')[1];
 if(end.startsWith('leg feedback id='))return 'Снятие момента по обратной связи ID '+end.split('=')[1];
 return 'Остановка · '+end;
}
export function attachLegPanel(mj,wasm,modelBytes,shoulderBytes,pause){
 const dialog=$('legDialog'),policy=fixturePolicy(wasm);
 let view,fixture,record,analysis,teaching,teachAngles,neutralFoot,idx=0,playing=false,started=0,loading=null,raf=0;
 const setPlay=value=>{playing=value;$('legPlay').textContent=value?'Пауза':'Воспроизвести';};
 function showError(err){
  setPlay(false);record=null;analysis=null;teaching=null;$('legSave').disabled=true;$('legOutput').hidden=true;
  $('legInfo').textContent='';$('legError').textContent=err.message;$('legError').hidden=false;
 }
 function poseView(angles){
  angles.forEach((v,i)=>fixture.data.qpos[i]=v*Math.PI/180);mj.mj_forward(fixture.model,fixture.data);
  for(const [name,o] of view.bodies){
   const id=fixture.index[name];o.visible=id!==undefined;
   if(o.visible){o.position.fromArray(fixture.data.xpos,3*id);const q=fixture.data.xquat,k=4*id;o.quaternion.set(q[k+1],q[k+2],q[k+3],q[k]);}
  }
 }
 function teachLayout(active){
  for(const id of ['legGraph','legJointTable','legControls','legCursor'])$(id).hidden=active;
  $('teachPanel').hidden=!active;
 }
 function stage(i){
  const q=teachAngles[i],side=teaching.leg.endsWith('L')?1:-1;
  poseView(q);$('teachStage').value=i;
  const xyz=fixture.data.site_xpos.subarray(3*fixture.site,3*fixture.site+3);
  const delta=Array.from(xyz,(v,j)=>1000*(v-neutralFoot[j])*(j===1?side:1));
  $('teachFoot').textContent='Смещение стопы от нейтрали · вперёд '+num(delta[0])+' мм · наружу '+num(delta[1])+' мм · вверх '+num(delta[2])+' мм.';
  const ids=idsFor(teaching.leg);
  $('teachRows').replaceChildren(...q.map((v,j)=>{
   const row=document.createElement('tr');
   for(const t of [['Отведение','Бедро','Колено'][j]+' · ID '+ids[j],num(v)+'°',teaching.poses?teaching.poses[i][j]:'—'])row.insertCell().textContent=t;
   return row;
  }));
  $('teachDirections').textContent=i%2?'Двигайте только сустав ID '+ids[Math.floor(i/2)]+'. Два соседних сустава удерживайте в нейтрали.':'Выставьте три сустава в исходную позу и удерживайте лапу.';
 }
 function showTeach(data){
  const angles=data?inspectTeach(data):guideAngles();
  const r=data||{leg:$('legSide').value,shoulder:$('legShoulder').value};
  const next=makeFixture(mj,r.leg,null,r.shoulder);
  setPlay(false);fixture?.dispose();fixture=next;record=null;analysis=null;teaching=r;teachAngles=angles;
  $('legSide').value=r.leg;$('legShoulder').value=r.shoulder;view.selectShoulders(r.shoulder);
  $('legOutput').hidden=false;$('legError').hidden=true;$('legSave').disabled=true;teachLayout(true);
  view.setCourse([]);poseView([0,0,0]);neutralFoot=fixture.data.site_xpos.slice(3*fixture.site,3*fixture.site+3);
  $('legInfo').textContent=data?((r.source==='fixture'?'Стендовая запись с имитацией приводов':'Запись ручной калибровки ESP32')+' · '+r.leg+' · нейтрали '+r.zero.join(', ')+' · знаки '+r.signs.map(x=>x>0?'+1':'−1').join(', ')):
    'Ориентир CAD · '+r.leg+' · семь поз мастера. Положительное движение показано на 12°.';
  stage(0);view.frameVisibleBodies([.52*(r.leg.startsWith('F')?1:-1),.35,r.leg.endsWith('L')?-1:1]);
 }
 for(const [i,name] of poseLabels.entries())$('teachStage').add(new Option((i+1)+'. '+name,i));
 $('teachStage').onchange=()=>stage(+$('teachStage').value);
 $('legTeach').onclick=()=>{try{showTeach(null);}catch(e){showError(e);}};
 for(const id of ['legSide','legShoulder'])$(id).onchange=()=>{if(teaching)$('legTeach').click();};
 function scaleResult(){
  const r=record,reading=pressReading(r,policy),sim=r.source==='simulation';
  $('legWeigh').hidden=!(reading&&r.source==='serial');
  if(!reading){$('legPlateau').textContent='Нет завершённой пробы со стабильной позой на интервале 1,60–2,80 с.';return;}
  if(reading.newtons===null){$('legPlateau').textContent=r.source==='serial'?'Введите устойчивое показание с дисплея за 1,60–2,80 с и сохраните JSON.':'Для этого прогона внешнее измерение отсутствует.';return;}
  const {newtons,arms,moments}=reading;
  $('legPlateau').textContent=(sim?'Модель':'По весам')+' · '+num(newtons,2)+' Н ('+num(newtons/.00980665,0)+' г). Плечи вертикальной силы для отведения, бедра и колена: '+arms.map(a=>num(a,1)).join(' / ')+' мм. Моменты от этой силы: '+moments.map(t=>num(t,3)).join(' / ')+' Н·м.';
 }
 $('legGrams').oninput=()=>{
  if(record?.test!=='press'||record.source!=='serial')return;
  const input=$('legGrams');
  if(input.value!==''&&input.validity.valid)record.scale_g=input.valueAsNumber;
  else delete record.scale_g;
  $('legSave').disabled=!input.validity.valid;scaleResult();
 };
 function showFrame(frame){
  idx=frame;const s=record.samples[idx];$('legCursor').value=idx;
  $('legTime').textContent=num(s.us/1e6,2)+' с';graph(analysis.positions,idx);
  poseView(s.measured);
  if(record.test==='press')$('legInstant').textContent=record.source==='simulation'?'Сила в выбранном кадре '+num(s.vertical_n,2)+' Н.':'Внешние весы считываются вручную в интервале удержания.';
  const ids=idsFor(record.leg),sim=record.source==='simulation';
  $('legRows').replaceChildren(...s.target.map((v,j)=>{
   const tr=document.createElement('tr');
   for(const t of [['Отведение','Бедро','Колено'][j]+' · '+ids[j],num(v)+'°',num(s.measured[j])+'°',num(analysis.peak[j])+'°',
      sim?num(s.moment[j],2):s.load[j],sim?'—':num(s.decivolts[j]/10)+' В · '+s.temp_c[j]+' °C']){
    tr.insertCell().textContent=t;
   }
   return tr;
  }));
 }
 function display(r){
  const inspected=inspectLeg(r,policy),newFixture=r.samples.length?makeFixture(mj,r.leg,null,r.shoulder??'metal',r.test==='press'):null;
  fixture?.dispose();fixture=newFixture;record=r;teaching=null;teachLayout(false);analysis=inspected;setPlay(false);
  $('legError').hidden=true;$('legOutput').hidden=false;$('legSave').disabled=false;
  const sim=r.source==='simulation',press=r.test==='press';
  view.setCourse(press&&fixture?[fixture.plate]:[]);
  $('legScale').hidden=!press;
  $('legCondition').value=press?'scale':r.locked??'free';
  if(press){
   $('legGrams').value=r.scale_g??'';
   const peaks=bank.rows.map(x=>Math.max(...x.force_z_n));
   $('legReference').textContent='Для сравнения, в пяти остановках на косогоре ±18° при 10,5 В пики на передней стопе за последние 0,4 с составили '+num(Math.min(...peaks),2)+'–'+num(Math.max(...peaks),2)+' Н. На весах корпус горизонтален.';
   scaleResult();
  }
  $('legSide').value=r.leg;
  const shoulder=r.shoulder??'metal';$('legShoulder').value=shoulder;view.selectShoulders(shoulder);
  $('legInfo').textContent=(sim?'Симуляция · корпус закреплён':r.source==='serial'?'Запись ESP32':'Проверочная запись · имитация шины')+' · '+r.leg+(r.shoulder?(shoulder==='printed'?' · печатное плечо':' · заводское плечо'):sim?' · заводское плечо':' · тип плеча не записан')+' · '+(press&&r.end==='leg complete'?'Проба завершена':endLabel(r.end))+' · кадров '+r.samples.length;
  if(!r.samples.length){$('legOutput').hidden=true;return;}
  $('legLoadLabel').textContent=sim?'Момент, Н·м':'LOAD';$('legVLabel').textContent=sim?'Питание / нагрев':'Напряжение / нагрев';
  $('legStats').textContent='Подъём стопы по энкодерам '+num(inspected.maxLift)+' мм. Наибольшая ошибка положения '+num(inspected.maxError)+' мм.';
  if(press)$('legStats').textContent='Цель опускается на 4 мм от нейтрали. Наибольшая ошибка стопы '+num(inspected.maxError)+' мм.';
  $('legCursor').max=r.samples.length-1;
  showFrame(r.samples.at(-1).fault?r.samples.length-1:press?Math.min(99,r.samples.length-1):0);
  const side=r.leg.endsWith('L')?1:-1,end=r.leg.startsWith('F')?1:-1;
  view.frameVisibleBodies([.52*end,.35,-side]);

 }
 function calculate(){try{display(simulateLeg(mj,policy,$('legSide').value,$('legCondition').value==='free'?null:$('legCondition').value,$('legShoulder').value));}catch(e){showError(e);}}
 function animate(now){
  if(!dialog.open)return;
  if(playing){
   const us=(now-started)*1000;let next=idx;
   while(next+1<record.samples.length&&record.samples[next+1].us<=us)next++;
   if(next!==idx)showFrame(next);if(idx===record.samples.length-1)setPlay(false);
  }
  if(view&&fixture&&(record||teaching)){view.controls.update();view.renderer.render(view.scene,view.camera);}
  raf=requestAnimationFrame(animate);
 }
 $('openLeg').disabled=false;$('openLeg').onclick=async()=>{
  pause();dialog.showModal();
  try{
   if(!view){view=new View($('legStage'));loading=(async()=>{
     await view.load(modelBytes);
     await view.loadShoulders(shoulderBytes);
    })();view.dots.forEach(d=>d.visible=false);}
   await loading;if(!dialog.open)return;
   if(!record&&!teaching)calculate();cancelAnimationFrame(raf);raf=requestAnimationFrame(animate);
  }catch(e){showError(e);}
 };
 $('legRun').onclick=calculate;
 $('legClose').onclick=()=>dialog.close();dialog.addEventListener('close',()=>{setPlay(false);cancelAnimationFrame(raf);});
 $('legCursor').oninput=()=>{setPlay(false);if(record)showFrame(+$('legCursor').value);};
 $('legPlay').onclick=()=>{
  if(playing){setPlay(false);return;}
  if(idx===record.samples.length-1)showFrame(0);started=performance.now()-record.samples[idx].us/1000;setPlay(true);
 };
 $('legImport').onclick=()=>$('legFile').click();
 $('legFile').onchange=async e=>{const file=e.target.files[0];e.target.value='';if(!file)return;
  try{if(file.size>1e6)throw Error('Слишком большая запись одной лапы');const data=JSON.parse(await file.text());if(data.format==='terrain-teach-1')showTeach(data);else display(data);}catch(err){showError(err);}
 };
 $('legSave').onclick=()=>{
  if(!record)return;
  const url=URL.createObjectURL(new Blob([JSON.stringify(record)],{type:'application/json'}));
  const a=document.createElement('a');a.href=url;a.download='leg-'+record.leg+'-'+record.source+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
 };
}
