import page from '../../controller/data/phone.html';

// The phone page and command arbitration are identical to the ESP32. The local
// bridge substitutes the network and feeds the selected direction to the 3D robot.
export function attachPhoneLab(module,controls){
 const api=new WebAssembly.Instance(module,{}).exports;
 api.resetRadio(crypto.getRandomValues(new Uint32Array(1))[0]||1);
 const panel=document.getElementById('phonePanel'),slot=document.getElementById('phoneSlot');
 const read=document.getElementById('phoneResult');
 let run=null,direction=3,blockedUntil=0,note='',timer;
 const now=()=>performance.now()>>>0;
 function end(reason){
  if(run)controls.stop();
  run=null;direction=3;note=reason;api.invalidateRadio();
 }
 function apply(action){
  if(action===10){end('Приводы отключены');return;}
  if(action===1||action===2||action===11||action===12||action===13||action===14){
   run=controls.arm(action);
   if(!run){end('Не удалось подготовить позу');return;}
   direction=3;note='';controls.move(3);return;
  }
  if(action){direction=action;controls.move(action);}
 }
 function tick(){
  if(!run)return;
  if(!controls.current(run)||run.fallen||run.cutout||run.time>=180){end(run.cutout?.reason||'Заезд завершён');return;}
  const effect=api.radioTimeout(now());
  if(effect===10){end('Потеря команд пульта');read.textContent='Приводы выключены после 1,2 с без команд.';}
  else if(effect===3){apply(3);read.textContent='Стойка после 0,35 с без команд.';}
 }
 const bridge={
  save:controls.save,canSave:controls.canSave,
  drop(){if(run){blockedUntil=performance.now()+2000;read.textContent='Связь прервана на 2 с.';}},
  state(){
   if(performance.now()<blockedUntil)throw Error('Связь прервана');
   tick();const f=run?.history.at(-1),o=f?.out;
   let lag=0,joint=0;
   if(f)f.measured.forEach((v,j)=>{const err=Math.round(Math.abs(o.angles[j]-v));if(err>lag){lag=err;joint=j+1;}});
   return {stamp:now(),generation:api.radioGeneration()>>>0,owner:api.radioOwner()>>>0,mode:run?2:0,
    direction,state:o?.state??0,valid:o?.valid??0,speed:Math.round(o?.speed??0),lag,joint,rail:f?Math.round(run.config.voltage*10):0,
    release:api.radioRelease(),selectedGait:run?.policy.gaitMode?.()??-1,delayed:!!run?.policy.edgeShape?.(),note};
  },
  send(words){
   if(!panel.open||performance.now()<blockedUntil)return false;
   tick();const effect=api.radioAccept(...words,now(),run?2:0);
   if(effect===1||effect===2||effect===11||effect===12||effect===13||effect===14)read.textContent='';
   apply(effect);return !!effect;
  }
 };
 panel.ontoggle=()=>{
  clearInterval(timer);
  if(panel.open){
   window.terrainPhoneLab=bridge;
   const frame=document.createElement('iframe');frame.title='Пульт робособаки в 3D-полигоне';frame.srcdoc=page;
   slot.replaceChildren(frame);timer=setInterval(tick,20);
  }else{end('');slot.replaceChildren();delete window.terrainPhoneLab;blockedUntil=0;read.textContent='';}
 };
 return {active:()=>!!run,direction:()=>direction};
}
