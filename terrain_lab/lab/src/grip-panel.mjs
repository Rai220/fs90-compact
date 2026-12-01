import {materials,materialOf,measureGrip,gripValues} from './grip.mjs';

const byId=id=>document.getElementById(id);
const number=n=>n.toLocaleString('ru-RU',{maximumFractionDigits:3});
export function attachGripPanel(restart){
 let samples=[],displayedRun=null;
 const material=byId('gripMaterial');
 for(const [key,label] of Object.entries(materials))material.add(new Option(label,key));
 const cone=byId('gripCone');cone.onchange=()=>{if(samples.length)restart();};
 const selected=()=>samples.length?{format:'terrain-grip-1',cone:cone.value,samples:[...samples]}:undefined;
 function render(){
  const list=byId('gripRows');list.replaceChildren();byId('gripSave').disabled=!samples.length;
  for(const s of samples){
   const tr=list.insertRow(),v=measureGrip(s);
   for(const value of [materials[s.material],s.source==='example'?'Демо':s.note||'Ручной замер',
    number(s.normal_g),s.pull_gf.map(number).join(' · '),number(v.median)+' ('+number(v.min)+'–'+number(v.max)+')'])tr.insertCell().textContent=value;
   const b=document.createElement('button');b.textContent='Убрать';b.setAttribute('aria-label','Убрать · '+materials[s.material]);b.onclick=()=>change(samples.filter(x=>x!==s));tr.insertCell().append(b);
  }
  byId('gripTable').hidden=!samples.length;
 }
 function change(next){
  samples=next;byId('gripError').textContent='';render();restart();
 }
 function upsert(sample){
  measureGrip(sample);
  change([...samples.filter(s=>s.material!==sample.material),sample]);
 }
 byId('gripApply').onclick=()=>{
  try{
   const note=byId('gripNote').value.trim();
   const raw=byId('gripForce').value.trim(),pull_gf=raw?raw.split(/[;\s]+/).map(v=>Number(v.replace(',','.'))):[];
   upsert({material:material.value,source:'manual',normal_g:byId('gripNormal').valueAsNumber,pull_gf,note});
  }catch(e){byId('gripError').textContent=e.message;}
 };
 byId('gripExample').onclick=()=>upsert({material:material.value,source:'example',normal_g:350,pull_gf:[63,70,77],note:''});
 byId('gripSave').onclick=()=>{
  const url=URL.createObjectURL(new Blob([JSON.stringify(selected(),null,2)],{type:'application/json'})),a=document.createElement('a');
  a.href=url;a.download='terrain-grip.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),500);
 };
 byId('gripFile').onchange=async e=>{
  try{
   const file=e.target.files[0];if(!file)return;
   if(file.size>16000)throw Error('Файл замеров больше 16 КБ.');
   const profile=JSON.parse(await file.text());gripValues(profile);cone.value=profile.cone??'pyramidal';change(profile.samples);
  }catch(err){byId('gripError').textContent=err.message;}
  finally{e.target.value='';}
 };
 render();
 return {selected,clear(){samples=[];cone.value='pyramidal';render();byId('gripError').textContent='';},
  show(run,hardware){
   if(displayedRun===run)return;
   displayedRun=run;
   const field=byId('gripActive'),profile=run.config.footGrip;field.textContent='';
   if(!profile||hardware)return;
   const present=new Set(['floor',...run.shapes.map(s=>s.name)].map(name=>materialOf(name,run.config.mode)));
   const matched=profile.samples.filter(s=>present.has(s.material)).map(s=>materials[s.material]+' μ '+number(measureGrip(s).median)+(s.source==='example'?' (демо)':''));
   field.textContent=matched.length?'Сцепление стоп на этом маршруте · '+matched.join(', ')+'.':'Выбранные покрытия отсутствуют на этом маршруте.';
   if(matched.length&&profile.cone==='elliptic')field.textContent+=' Круговая модель трения для всей сцены.';
   if(run.config.gripReference)field.textContent='Контрольный заезд со штатным сцеплением.';
  }
 };
}
