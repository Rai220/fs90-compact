import load from '@mujoco/mujoco';
import {MODES,Run} from './physics.mjs';
import {profiles,smoothTable} from './school-drives.mjs';
import {setupLoads,drawStatic,showLoads} from './load-panel.mjs';
import {setupMotion} from './controls.mjs';
import {View} from './view.mjs';
import {getLaunchCourse,updateCourseLinks} from '../course-links.mjs';
const $=id=>document.getElementById(id);
const fmt=(n,d=1)=>n.toLocaleString('ru-RU',{minimumFractionDigits:d,maximumFractionDigits:d});
async function unpack(id){
 const bytes=Uint8Array.from(atob($(id).textContent),c=>c.charCodeAt(0));
 return new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
}
let run,view,mj,mode='rocks',playing=false,last=0,debt=0,dirty=true,finished=false;
const motion=setupMotion($('direction'),$('motionPad'),()=>{
 if(!run||run.fallen)return;
 if(!playing){debt=0;last=0;}
 playing=true;finished=false;dirty=true;indicators();
});
function indicators(){
 if(!run)return;
 showLoads(run);
 $('routeStatus').hidden=!run.route;
 if(run.route)$('routeStatus').textContent=run.finishAt===null?'Финишная линия в 40 см от старта':'Все четыре лапы за линией 40 см к '+fmt(run.finishAt,2)+' с';
 $('play').textContent=playing?'Ⅱ Пауза':run.fallen?'↺ Новый заезд':run.time?'▶ Продолжить':'▶ Начать заезд';
 $('state').textContent=(run.fallen?'Опрокидывание':finished?'Тест завершён':playing?'Заезд':run.time?'Пауза':'Готов к старту')+' · '+MODES[mode].name;
 $('timer').textContent=fmt(run.time,2)+' с';$('dist').textContent=fmt((run.data.qpos[0]-run.startX)*1000,0);
 const {pitch,roll}=run.attitude();$('pitch').textContent=fmt(pitch);$('roll').textContent=fmt(roll);
 $('yaw').textContent=fmt(run.yawTravel,1)+'°';
 $('commandName').textContent=$('direction').selectedOptions[0].textContent;
 $('force').textContent=fmt(run.peakTorque,3);
 [...$('feet').children].forEach((el,i)=>el.classList.toggle('on',run.data.sensordata[i]>.03));
}
function restart(){
 if(!mj)return;
 motion.stopKeys();
 const profile=profiles[$('drive').value];
 const drive=$('walkShape').value==='smooth'?{...profile,gaitTable:smoothTable}:profile;
 const next=new Run(mj,mode,+$('level').value,+$('grip').value,+$('seed').value,drive,$('brain').value==='off'?false:$('brain').value,$('speedCurve').checked);
 run?.dispose();run=next;playing=false;finished=false;debt=0;dirty=true;
 view.updateCourse(run.shapes,mode);indicators();
}
function terrain(name,height=MODES[name].level){
 updateCourseLinks(name);
 mode=name;$('trialLong').hidden=!['home','yard'].includes(mode);syncWalkShape();$('brainWrap').hidden=name!=='step';$('stepStatus').hidden=!['step','home'].includes(name);$('seedwrap').hidden=!['rocks','yard'].includes(name);const opt=MODES[name];$('levelwrap').hidden=name==='flat';
 $('level').min=name==='ramp'?2:1;$('level').max=name==='ramp'?20:26;$('level').value=height;
 $('levelLabel').textContent={step:'Высота уступа',ramp:'Угол подъёма',rocks:'Высота камней',home:'Высота порога',yard:'Высота камней'}[name]||'';
 $('levelOut').textContent=height+' '+opt.unit;
 document.querySelectorAll('[data-mode]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.mode===mode)));
 restart();
}
for(const [id,opt] of Object.entries(MODES)){
 const b=document.createElement('button');b.dataset.mode=id;b.title=opt.desc;
 const c=document.createElement('canvas');c.width=230;c.height=34;b.append(c,document.createTextNode(opt.name));
 $('cards').append(b);b.onclick=()=>terrain(id);
 const ctx=c.getContext('2d');ctx.strokeStyle='#aab891';ctx.lineWidth=2;ctx.beginPath();
 for(let j=0;j<230;j++){const x=j/230;let y=25;
  if(id==='ramp')y-=Math.max(0,x-.22)*25;if(id==='step'&&x>.48)y-=13;
  if(id==='home')y-=x>.70?13:x>.2&&x<.45?3:0;
  if(id==='yard')y-=x>.56?(x-.56)*30:x>.14?Math.abs(Math.sin(27*x))*7:0;
  if(id==='rocks')y-=Math.abs(Math.sin(x*12)*Math.cos(x*20))*15;
  if(j===0)ctx.moveTo(j,y);else ctx.lineTo(j,y);
 }ctx.stroke();
}
$('play').onclick=()=>{if(!run)return;if(run.fallen)restart();motion.stopKeys();finished=false;playing=!playing;debt=0;indicators();};
$('single').onclick=()=>{if(!run||run.fallen)return;playing=false;finished=false;const command=motion.command();for(let i=0;i<10;i++)run.tick(+$('rate').value,...command);dirty=true;indicators();};
setupLoads();
function syncWalkShape(){
 const adaptive=mode==='step'&&$('brain').value!=='off';
 const select=$('walkShape');
 select.disabled=adaptive;
 select.value=adaptive?'classic':select.dataset.manual;
 const smooth=select.value==='smooth';
 $('rate').disabled=smooth||adaptive;
 $('rate').value=smooth?.95:adaptive?1.15:($('rate').dataset.classic??1.15);
 $('rateOut').textContent=fmt(+$('rate').value,2)+' Гц';
}
function applyWalkShape(){
 $('walkShape').dataset.manual=$('walkShape').value;
 syncWalkShape();restart();
}
$('walkShape').onchange=applyWalkShape;
function chooseDrive(){
 const drive=profiles[$('drive').value],brain=$('brain');
 for(const option of brain.options)option.disabled=(option.value==='feedback'&&drive.sense==='none')||(option.value==='on'&&!!drive.sense);
 if(brain.selectedOptions[0].disabled)brain.value='off';
 $('senseInfo').textContent=drive.sense==='none'?'Восемь обычных FS90. ESP32 задаёт позу и скорость шага. Углы и моменты на экране вычисляет симулятор.':
   drive.sense==='front'?'Два FS90-FB передают углы передних бёдер. Контроллер использует их для автоматического высокого шага.':'Восемь FS90-FB передают углы всех суставов.';
 const school=$('drive').value==='school';
 $('walkShapeField').hidden=false;$('walkShape').value=school?'smooth':'classic';
 drawStatic();applyWalkShape();
}
$('drive').onchange=chooseDrive;
chooseDrive();
$('brain').onchange=()=>{syncWalkShape();restart();};
$('speedCurve').onchange=restart;
$('reset').onclick=restart;
$('seed').onchange=restart;
function trial(seconds){
 if(!run)return;
 restart();const hz=+$('rate').value,command=motion.command();
 for(let i=0;i<seconds*500&&!run.fallen;i++)run.tick(hz,...command);
 finished=true;dirty=true;indicators();
}
$('trial').onclick=()=>trial(20);
$('trialLong').onclick=()=>trial(40);
for(const id of ['grip','level']){
 $(id).oninput=()=>{if(id==='grip')$('gripOut').textContent=fmt(+$('grip').value,2);else $('levelOut').textContent=$('level').value+' '+MODES[mode].unit;};
 $(id).onchange=restart;
}
$('rate').oninput=()=>{$('rate').dataset.classic=$('rate').value;$('rateOut').textContent=fmt(+$('rate').value,2)+' Гц';};
document.querySelectorAll('[data-cam]').forEach(b=>b.onclick=()=>{
 view?.camera(b.dataset.cam);document.querySelectorAll('[data-cam]').forEach(x=>x.setAttribute('aria-pressed',String(x===b)));dirty=true;
});
document.addEventListener('keydown',e=>{if(e.repeat||e.ctrlKey||e.metaKey||e.altKey)return;
 if(e.target.closest?.('input,select,textarea,summary')||e.target.isContentEditable)return;
 if(e.target.closest?.('button')&&e.code==='Space'&&!e.target.closest('#motionPad'))return;
 if(e.code==='Space'){e.preventDefault();$('play').click();}if(e.code==='KeyR')restart();});
function pauseOnLeave(){
 motion.stopKeys();playing=false;debt=0;last=0;indicators();
}
window.addEventListener('blur',pauseOnLeave);
document.addEventListener('visibilitychange',()=>{if(document.hidden)pauseOnLeave();});
$('direction').addEventListener('change',indicators);
$('traceJoint').onchange=indicators;
let lastReadout=0;
function frame(stamp){
 const dt=Math.min(.09,(stamp-(last||stamp))/1000);last=stamp;
 if(playing){const hz=+$('rate').value,command=motion.command();debt+=dt;while(debt>=.002&&!run.fallen){run.tick(hz,...command);debt-=.002;}
  if(run.fallen){motion.stopKeys();playing=false;dirty=true;}
 }
 view.draw(run,$('contacts').checked,+$('traceJoint').value);if(dirty||(playing&&stamp-lastReadout>=40)){indicators();dirty=false;lastReadout=stamp;}
 requestAnimationFrame(frame);
}
async function start(){
 try{
  const [wasm,model]=await Promise.all([unpack('wasmBlob'),unpack('cadBlob')]);
  view=new View($('stage'));await view.load(model);mj=await load({wasmBinary:new Uint8Array(wasm)});
  const course=getLaunchCourse();
  if(location.hash==='#school'||location.hash==='#school-front'||(!location.hash&&course)){
   const front=location.hash==='#school-front';
   $('drive').value=front?'front':'school';chooseDrive();$('brain').value=front?'feedback':'off';terrain(course?.name??(front?'step':'flat'),course?.height);
  }else if(location.hash==='#feedback'){
   $('drive').value='baseline';chooseDrive();$('brain').value='off';$('walkShape').value='smooth';applyWalkShape();terrain(course?.name??'flat',course?.height);
  }else{
   if(location.hash==='#step')$('brain').value='on';
   terrain(course?.name??(location.hash==='#step'?'step':mode),course?.height);
  }
  $('play').disabled=false;requestAnimationFrame(frame);
 }catch(e){$('error').textContent='Не удалось запустить полигон. Откройте файл в современном Chrome, Edge или Firefox с WebGL 2. '+(e.message||e);console.error(e);}
}
start();
