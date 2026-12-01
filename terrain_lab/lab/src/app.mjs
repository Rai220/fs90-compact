import {runWithPadSlip,validPadSlip} from './pad-slip.mjs';
import {attachVideoPanel} from './video-panel.mjs';
import {crawlSignals} from './crawl-signals.mjs';
import {decodeRadioTrace} from './radio-trace.mjs';
import {attachPhoneLab} from './phone-lab.mjs';
import {attachPowerPanel,describeCutoff} from './power-panel.mjs';
import supplyExample from '../../checks/supply_example.json';
import {swingPanel} from './swing-panel.mjs';
import {fixturePolicy} from './leg-fixture.mjs';
import {armGaits,seedAttitude} from './arm-start.mjs';
import {footProfiles} from './foot-profile.mjs';
import {attachContactPanel} from './contact-panel.mjs';
import {Cadence} from './cadence.mjs';
import {attachGripPanel} from './grip-panel.mjs';
import {gripValues,materialOf} from './grip.mjs';
import {attachLegPanel} from './leg-panel.mjs';
import load from '@mujoco/mujoco';
import {analyseBench} from './bench.mjs';
import benchExample from '../../checks/bench_example.json' with {type:'json'};
import {validWork} from './power-run.mjs';
import {BatteryRun as Run,batteryEngine,deckMassChange,validPack} from './battery.mjs';
import {newPolicy,drivePolicy,defaultCommand,defaultConfig,states,reasons} from './run.mjs';
import {terrains,nominalMass} from './world.mjs';
import {brakeTrial,scoreStop} from './brake.mjs';
import {View} from './view.mjs';
import {attachShoulderMotion} from './shoulder-motion.mjs';
import {getLaunchCourse,updateCourseLinks} from '../../../simulator/course-links.mjs';
import {sampleSupport,supportGeometry,validSupport} from './support.mjs';
const $=id=>document.getElementById(id);
const legs=['Передняя Л','Передняя П','Задняя Л','Задняя П'],axes=['отведение','бедро','колено'];
const commands=[['KeyQ','↶ Влево',0,0,1],['KeyW','↑ Вперёд',1,0,0],['KeyE','↷ Вправо',0,0,-1],['KeyA','← Вбок',0,1,0],['Space','Стойка',0,0,0],['KeyD','Вбок →',0,-1,0],['KeyS','↓ Назад',-1,0,0]];
let swingView,phoneLab;
const phoneButtons={3:4,4:1,5:6,6:3,7:5,8:0,9:2};
let captureMeta={},captureTimes=null,setupError="";
let benchPreview=null,benchActive=null,previousVoltage=null;
let mj,policy,autoPolicy,traversePolicy,descentPolicy,stridePolicy,crawlPolicy,swingPolicy,edgePolicy,bankPolicy,parkPolicy,startPolicy,before,beforeRange,beforeBalance,beforeStep,view,live,playback,frames,selected=1,playing=false,last=0,debt=0,lastUI=-1,source='simulation',events=[],replayClearance=[],replayReference=[],replayAttitude=[],replayShapes=[],replayFeet=[],replayGaits=[];
const number=(v,d=0)=>Number.isFinite(v)?v.toFixed(d).replace('.',','):'—';
const command=()=>{
 const index=phoneLab?.active()?phoneButtons[phoneLab.direction()]:selected;
 const [, ,forward,side,yaw]=commands[index];
 return {...defaultCommand,hz:Number($('hz').value),forward,side,yaw,adaptive:$('adaptive').value!=='0'};
};
let turnDemoEnd=null;
function choose(i){turnDemoEnd=null;selected=i;[...$('pad').children].forEach((b,j)=>b.setAttribute('aria-pressed',String(i===j)));}
commands.forEach((c,i)=>{const b=document.createElement('button');b.textContent=c[1];b.onclick=()=>{choose(i);if(live&&!setupError&&!playback&&!live.fallen&&!live.cutout)playing=true;};$('pad').append(b);});choose(1);
Object.entries(terrains).forEach(([k,v])=>$('mode').add(new Option(v,k)));$('mode').value='home';
for(let i=0;i<12;i++){const tr=$('joints').insertRow(),name=legs[Math.floor(i/3)]+' · '+axes[i%3];tr.insertCell().textContent=name;
 for(let j=0;j<4;j++)tr.insertCell();$('joint').add(new Option(name,i));}
for(const id of ['downBias','frontBias']){
 for(let mm=-6;mm<=6;mm++)$(id).add(new Option(mm>0?'+'+mm:String(mm),String(mm),mm===0,mm===0));
}
function selectedMass(shoulder){
 const value=$('mass').value;
 const field=$('packGrams'),correction=shoulder!=='legacy'&&field.value!==''?(field.valueAsNumber-80)/1000+deckMassChange:0;
 if(value==='auto')return shoulder==='legacy'?defaultConfig.mass:nominalMass(shoulder)+correction;
 if(value==='payload60')return nominalMass(shoulder)+correction+.060;
 if(value==='printed-mass')return nominalMass('printed');
 return Number(value);
}
const gripPanel=attachGripPanel(restart);
const powerPanel=attachPowerPanel(()=>({frames:frames||live?.history||[],hardware:source==='hardware',
 reason:captureMeta?.capture_end,index:playback?+$('timeline').value:(live?.history.length??0)-1}),()=>{
 if(!live)return;
 clearSupplyCases();
 const example=structuredClone(supplyExample);
 beginReplay(example.frames,example.config,'hardware',{capture_end:example.capture_end,capture_warnings:example.capture_warnings,feedback_bus:example.feedback_bus});
 replayAt(example.frames.length-1);
});
function settings(){
 const kind=$('scanKind').value,groupSample=['reply','request'].includes(kind)?kind:null;
 const shoulder=$('shoulder').value;
 const pack=$('packGrams');pack.disabled=shoulder==='legacy';
 const battery=pack.disabled||pack.value===''?{}:{packGrams:pack.valueAsNumber};
 const mass=selectedMass(shoulder);
 const arm=$('armStart');arm.disabled=!['0','1','bank-stop','bank-stance','clearance','edge','crawl','auto-gait','traverse','descent','bank-stride'].includes($('adaptive').value);
 if(arm.disabled)arm.value='';
 $('armSupportWrap').hidden=$('armReleaseWrap').hidden=!arm.value;
 $('bankStart').disabled=!!arm.value;
 if(arm.value)$('bankStart').value='surface';
 const knee=$('kneeCadence');knee.disabled=arm.disabled||$('adaptive').value==='0';
 if(knee.disabled)knee.value='slope';
 const footGrip=gripPanel.selected();
 return {...defaultConfig,...battery,...($('footProfile').value!=='sphere'?{footProfile:$('footProfile').value}:{}),...(knee.value==='knee'?{kneeCadence:true}:{}),...(arm.value?{armStart:arm.value,armSupport:$('armSupport').value,armRelease:$('armRelease').value}:{}),...(footGrip?{footGrip}:{}),...(shoulder==='legacy'?{}:{shoulder}),mode:$('mode').value,height:Number($('level').value),seed:Number($('seed').value),mass,voltage:+$('voltage').value,fault:$('fault').value,...(benchActive?{servoBench:benchActive}:{}),
 ...($('mode').value==='incline'?{bankStart:$('bankStart').value}:{}),scanMs:kind==='instant'?0:Number($('scanMs').value),...(groupSample?{groupSample}:{}),downBias:+$('downBias').value,frontBias:+$('frontBias').value,
 varied:$('variation').value==='varied',revision:({'bank-stride':'bank-stride-v1','descent':'descent-v1','traverse':'traverse-v1','auto-gait':'terrain-auto-v1','crawl':'crawl-v1','edge':'edge-swing-v1','clearance':'swing-clearance-v1','bank-stop':'bank-stop-v1','bank-stance':'bank-stance-v1','prior-step':'support-balance-v1','before':'before-clearance','before-range':'before-range-reference','before-balance':'range-reference-v1'}[$('adaptive').value]||'support-step-v2')};}
const isAuto=r=>r==='terrain-auto-v1'||r==='traverse-v1'||r==='descent-v1'||r==='bank-stride-v1';
const moduleFor=s=>s.revision==='bank-stride-v1'?stridePolicy:s.revision==='descent-v1'?descentPolicy:s.revision==='traverse-v1'?traversePolicy:s.revision==='terrain-auto-v1'?autoPolicy:s.revision==='crawl-v1'?crawlPolicy:s.revision==='edge-swing-v1'?edgePolicy:s.revision==='swing-clearance-v1'?swingPolicy:s.kneeCadence||s.armStart||s.armPose?startPolicy:s.revision==='bank-stop-v1'?parkPolicy:s.revision==='bank-stance-v1'?bankPolicy:s.revision==='before-clearance'?before:s.revision==='support-step-v2'?policy:s.revision==='support-balance-v1'?beforeStep:s.revision==='range-reference-v1'?beforeBalance:beforeRange;
let openedTraceHash=null;
const videoPanel=attachVideoPanel(()=>({frames,index:+$('timeline').value,hash:openedTraceHash}),record=>{
 clearSupplyCases();clearFootPair();clearShoulderPair();clearBrakePair();
 beginReplay(record.frames,record.config,'simulation');replayAt(0);
},replayAt);
function leaveReplay(){videoPanel.clear();openedTraceHash=null;$('stopReading').hidden=true;playback?.dispose();playback=null;frames=null;source='simulation';captureMeta={};captureTimes=null;$('useCaptureTiming').hidden=true;$('back').hidden=true;$('hardware').textContent='';if(live)view.setCourse(live.shapes);}
function restart(){
 turnDemoEnd=null;
 if(!mj)return false;
 if($('shoulder').value!=='legacy'&&!$('packGrams').validity.valid){playing=false;$('packGrams').reportValidity();return false;}
 if(!$('scanMs').checkValidity()){playing=false;$('scanMs').reportValidity();return false;}
 bankComparison=null;$('strideStatus').textContent='';$('descentStatus').textContent='';$('descentFirst').onclick=null;$('bankOld').onclick=$('bankNew').onclick=null;clearCrawlPair();swingView?.clear();clearSupplyCases();clearFootPair();clearShoulderPair();clearBrakePair();leaveReplay();playing=false;debt=0;
 const s=settings();let next;
 try{next=new Run(mj,moduleFor(s),s);}
 catch(err){setupError=err.message;$('status').textContent='Не удалось подготовить заезд';$('message').textContent=setupError;return false;}
 setupError='';live?.dispose();live=next;live.recordSupport=true;view.setCourse(live.shapes);lastUI=-1;
 $('message').textContent='';$('timeline').value=0;events=[];update();return true;
}
function scanMode(kind,milliseconds){
 const field=$('scanMs'),single=kind==='single',instant=kind==='instant';
 $('scanKind').value=kind;field.disabled=instant;$('scanTimeWrap').hidden=instant;
 field.min=single?'3.48':'1.88';
 if(!instant)field.value=milliseconds??(single?5:2.5);
}
$('scanKind').onchange=()=>{
 const kind=$('scanKind').value;
 const wasGroup=!$('scanMs').disabled&&$('scanMs').min==='1.88';
 const duration=wasGroup&&['reply','request'].includes(kind)?$('scanMs').value:undefined;
 scanMode(kind,duration);restart();
};
function useRecordedTiming(key){
 if(!captureTimes)return;
 const kind=captureMeta.feedback_bus==='group'?'reply':'single',duration=captureTimes[key];
 scanMode(kind,duration);restart();
}
$('useTypical').onclick=()=>useRecordedTiming('median');
$('useSlow').onclick=()=>useRecordedTiming('p95');
function modeChange(height){const m=$('mode').value,bank=['incline','crossing'].includes(m);$('trial').textContent=m==='crossing'?'Заезд 80 с':['home','yard'].includes(m)?'Заезд 36 с':'Заезд 18 с';$('levelWrap').hidden=['flat','slick'].includes(m);
 updateCourseLinks(m);
 $('bankStartWrap').hidden=m!=='incline';
 $('variationWrap').hidden=!['home','yard','incline','crossing'].includes(m);
 $('levelName').textContent=bank?'Уклон, °':['gravel','yard'].includes(m)?'Камни, мм':'Порог, мм';
 $('level').min=bank?-25:1;$('level').max=bank?25:40;$('level').value=height??(bank?12:['gravel','yard'].includes(m)?16:20);restart();}
$('mode').onchange=()=>{$('bankStart').value='surface';modeChange();};
function preset(values,height,bus='instant'){
 clearBench();gripPanel.clear();
 $('packGrams').value='';
 scanMode(bus);
 const defaults={footProfile:'sphere',kneeCadence:'slope',armStart:'',armSupport:'feet',armRelease:'gentle',shoulder:'legacy',bankStart:'legacy',hz:'0.85',variation:'fixed',mass:'1.33',voltage:'10.5',downBias:0,frontBias:0,fault:'none',adaptive:'prior-step'};
 for(const [id,value] of Object.entries({...defaults,...values}))$(id).value=String(value);
 choose(1);modeChange(height);
}
function clearBench(){
 if(previousVoltage!==null)$('voltage').value=previousVoltage;
 benchActive=null;previousVoltage=null;$('voltage').disabled=false;$('clearBench').hidden=true;
 $('voltage').querySelector('[data-bench]')?.remove();
}
$('clearBench').onclick=()=>{clearBench();restart();};
$('benchExample').onclick=()=>showBench(benchExample);
function showBench(record){
 benchPreview=null;$('benchPreview').hidden=false;$('applyBench').disabled=true;
 const c=$('benchCurve'),g=c.getContext('2d'),w=c.width,h=c.height;
 g.clearRect(0,0,w,h);const result=analyseBench(record),samples=record.samples;
 benchPreview={record,result};$('applyBench').disabled=result.reasons.length>0;
 const info=[record.source==='synthetic'?'Демонстрационные данные':'Запись короткого подъёма', 'ID '+record.servo_id+' · груз с подвесом '+number(record.mass_g,1)+' г · тара '+number(record.tare_g,1)+' г',
  'Цель '+number(record.target_deg)+'° · отсчётов '+samples.length,'питание '+number(result.minV,1)+'–'+number(result.maxV,1)+' В · максимум '+number(result.maxTemp)+' °C'];
 if(result.torqueNm!==null)info.push('удержание 0,5 с · '+number(result.torqueNm,3)+' Н·м');
 if(result.speedDps!==null)info.push('средняя скорость на 20–80% хода от '+number(result.speedDps,1)+' °/с');
 $('benchStats').textContent=info.concat(result.reasons).join(' · ');
 if(!samples.length)return;
 const min=Math.min(0,record.target_deg,...samples.map(s=>s.angle_deg))-2,max=Math.max(0,record.target_deg,...samples.map(s=>s.angle_deg))+2;
 const y=q=>8+(max-q)/(max-min)*(h-28),x=ms=>30+ms/1500*(w-40);
 g.strokeStyle='#225f92';g.setLineDash([5,3]);g.beginPath();g.moveTo(x(0),y(record.target_deg));g.lineTo(x(1500),y(record.target_deg));g.stroke();g.setLineDash([]);
 g.strokeStyle='#a85917';g.lineWidth=2;g.beginPath();samples.forEach((s,i)=>i?g.lineTo(x(s.ms),y(s.angle_deg)):g.moveTo(x(s.ms),y(s.angle_deg)));g.stroke();
 g.fillStyle='#48534c';g.font='11px sans-serif';g.fillText(number(record.target_deg)+'°',0,y(record.target_deg)+4);g.fillText('0 с',x(0),h-2);g.fillText('1,5 с',w-32,h-2);
}
$('benchFile').onchange=async e=>{
 try{const file=e.target.files[0];if(!file)return;if(file.size>120000)throw Error('Слишком большой файл измерения');
  showBench(JSON.parse(await file.text()));
 }catch(err){benchPreview=null;$('benchPreview').hidden=false;$('applyBench').disabled=true;$('benchStats').textContent=err.message;$('benchCurve').getContext('2d').clearRect(0,0,320,100);}
 finally{e.target.value='';}
};
$('applyBench').onclick=()=>{
 if(!benchPreview||benchPreview.result.reasons.length||!$('scanMs').checkValidity())return;
 const voltage=$('voltage');clearBench();previousVoltage=voltage.value;
 const value=benchPreview.result.voltage.toFixed(1);
 if(![...voltage.options].some(o=>o.value===value)){const opt=new Option(value,value);opt.dataset.bench='1';voltage.add(opt);}
 voltage.value=value;voltage.disabled=true;benchActive=benchPreview.record;$('clearBench').hidden=false;restart();
};
$('swingCase').onclick=()=>{
 preset({armStart:'checked',footProfile:'ring',mode:'home',variation:'varied',seed:73127,
  shoulder:'printed',mass:'payload60',adaptive:'clearance',hz:'0',voltage:'10.5'},23,'single');
 $('trial').click();
};
$('kneeCase').onclick=()=>preset({armStart:'checked',kneeCadence:'knee',mode:'yard',variation:'varied',seed:52237,
 shoulder:'printed',mass:'auto',adaptive:'bank-stop',hz:'0',voltage:'11.1'},18,'single');
const printedCase={shoulder:'printed',mass:'auto',adaptive:'bank-stop',hz:'0'};
$('printedSill').onclick=()=>preset({...printedCase,mode:'home',seed:101},20,'single');
$('printedRocks').onclick=()=>preset({...printedCase,mode:'yard',seed:31121,variation:'varied'},18,'single');
$('biasedSill').onclick=()=>preset({mode:'home',seed:269,mass:'1.15',voltage:'12.0',downBias:-3,frontBias:4});
$('driftTest').onclick=()=>preset({mode:'home',variation:'varied',seed:907});
$('bankTest').onclick=()=>preset({mode:'incline',seed:12});
const loadedCase={seed:14177,variation:'varied',mass:'1.45',voltage:'10.5',hz:'0',adaptive:'1'};
$('loadedBank').onclick=()=>preset({...loadedCase,mode:'incline'},-15,'reply');
$('loadedYard').onclick=()=>preset({...loadedCase,mode:'yard'},18,'reply');
$('steepBank').onclick=()=>preset({seed:19001,variation:'varied',mass:'1.33',voltage:'10.5',hz:'0',adaptive:'bank-stop',bankStart:'surface',mode:'incline'},18,'single');
function clearBrakePair(){
 $('brakePair').hidden=true;$('brakeRows').replaceChildren();
}
function showStopReading(score,origin,config){
 const el=$('stopReading');el.hidden=!score;
 if(!score)return;
 const log=score.segments.map((s,i)=>{
  const period=i?'следующие 10 с':'первые 3 с';
  const value=s.optical_left_mm===null?'—':number(s.optical_left_mm,1)+' мм';
  return period+' '+value+' (покрытие '+number(100*s.coverage)+'%)';
 });
 const model=origin==='simulation'&&config.stopTest?' · итераций NoSlip после остановки '+config.stopTest.noslip_iterations:'';
 el.textContent='Команда стойки на '+number(score.time_s,2)+' с'+(origin==='hardware'&&score.nominal_clock?' (время по номинальному периоду)':'')+model+'. Смещение по оптике вдоль боковой оси корпуса (влево +) · '+log.join(', ')+'.';
}
$('brakeTest').onclick=()=>{
 if(!restart())return;
 const settings=live.config,hz=Number($('hz').value);
 const results=[0,2].map(it=>brakeTrial(batteryEngine(mj,settings),moduleFor(settings),settings,it,5,hz,command().adaptive));
 function open(result){
  if(!result.frames.length)return;
  beginReplay(result.frames,result.config,'simulation');
  replayAt(result.score?.index??result.frames.length-1);
 }
 for(const r of results){
  const tr=$('brakeRows').insertRow(),b=document.createElement('button');
  const it=r.config.stopTest.noslip_iterations;
  b.textContent=it?'NoSlip · 2 итерации':'Базовый · 0 итераций';
  b.onclick=()=>open(r);b.disabled=!r.frames.length;tr.insertCell().append(b);
  for(let i=0;i<2;i++)tr.insertCell().textContent=number(r.score?.segments[i].distance_mm,1);
  if(r.fallen||r.cutout)b.append(' · прерван');
 }
 $('brakePair').hidden=false;open(results[0]);
 if(!results[0].frames.length)$('message').textContent='Заезд завершился до первого кадра управления.';
};
for(const id of ['footProfile','kneeCadence','armStart','armSupport','armRelease','shoulder','bankStart','level','seed','fault','adaptive','mass','voltage','downBias','frontBias','variation','scanMs'])$(id).onchange=()=>{if($(id).validity.valid)restart();else $(id).reportValidity();};
$('play').onclick=()=>{if(setupError||!live)return;if(playback)leaveReplay();if(live.cutout)return;if(live.fallen||live.time>=180)restart();playing=!playing;debt=0;update();};
$('step').onclick=()=>{if(setupError||!live)return;if(playback)leaveReplay();playing=false;for(let i=0;i<10&&live.time<180;i++)live.tick(command());update();};
$('packGrams').onchange=()=>restart();
let signalCases;
function showSignal(){
 if(!crawlPolicy||!$('crawlSensors').open)return;
 signalCases??=crawlSignals(crawlPolicy);
 const marks=signalCases[$('crawlSignal').value];
 $('signalRead').textContent=marks.map(v=>number(v.frame*.02,2)+' с · '+states[v.state]+(v.reason?' ('+reasons[v.reason]+')':'')).join(' → ');
}
$('crawlSensors').ontoggle=showSignal;$('crawlSignal').onchange=showSignal;
for(const name of legs){
 const row=$('crawlFeet').insertRow();
 for(const label of [name,'—','—'])row.insertCell().textContent=label;
}
function clearCrawlPair(){
 $('crawlPair').hidden=true;$('watchCrawl').onclick=$('watchEdge').onclick=null;
}
$('crawlYard').onclick=()=>{
 preset({mode:'yard',seed:91139,variation:'varied',footProfile:'ring',armStart:'checked',
  shoulder:'printed',adaptive:'crawl',mass:'auto',packGrams:100,hz:'0',voltage:'11.1'},25,'single');
 if(!live||setupError)return;
 $('joint').value='5';
 const baseline={...live.config,revision:'edge-swing-v1'},edge=new Run(mj,edgePolicy,baseline);
 try{
  edge.recordSupport=true;const cmd=command();runTrial(edge,cmd);runTrial(live,cmd);
  const last=edge.history.at(-1);if(!last||!live.history.length)return;
  const station=last.qpos[0];
  let closest=0;
  for(let i=1;i<live.history.length;i++)
   if(Math.abs(live.history[i].qpos[0]-station)<Math.abs(live.history[closest].qpos[0]-station))closest=i;
  const bind=(id,r,idx)=>{
   const list=r.history,cfg=r.config;
   $(id).onclick=()=>{beginReplay(list,cfg,'simulation');replayAt(idx);};
  };
  bind('watchEdge',edge,edge.history.length-1);bind('watchCrawl',live,closest);
  const outcome=r=>r.report().forward_mm+' мм · '+(r.routeResult().passed?'маршрут пройден':r.routeResult().issues.join(', '));
  $('crawlComparison').textContent='Диагональный шаг — '+outcome(edge)+'. Шаг по одной лапе — '+outcome(live)+'. Обе записи открываются при ближайшем продольном положении корпуса к концу первого заезда.';
  $('crawlPair').hidden=false;$('watchCrawl').click();
 }finally{edge.dispose();}
};
let bankComparison=null;
function compareBankRuns(previousRevision,descent,stride=false){
 if(!live||setupError)return;
 const cfg=settings(),currentRevision=stride?'bank-stride-v1':descent?'descent-v1':'traverse-v1',cmd=command();
 const simulate=revision=>{
  const config={...cfg,revision},r=new Run(mj,moduleFor(config),config);
  try{r.recordSupport=true;let firstEdge=null;
   if(stride)firstEdge=runWithPadSlip(r,cmd);else runTrial(r,cmd);
   return {list:r.history,config:r.config,report:r.report(),score:r.routeResult(),firstEdge};}
  finally{r.dispose();}
 };
 const old=simulate(previousRevision),now=simulate(currentRevision);
 if(!old.list.length||!now.list.length){$('message').textContent='Одна из моделей остановилась до первого кадра.';return;}
 bankComparison={old,now,descent};
 const describe=v=>number(v.report.max_lateral_mm)+' мм сноса · '+(v.score.passed?'маршрут пройден':v.score.issues.join(', '));
 $('bankResult').textContent='Охра — '+describe(old)+'. Зелёный — '+describe(now)+'.';
 $('bankOld').textContent=stride?'Удержание курса':descent?'Без переноса опоры':'Прежний курс';
 $('bankNew').textContent=stride?'Шаг вверх по косогору':descent?'С переносом опоры':'С поправкой';
 const show=(v,i)=>{
  beginReplay(v.list,v.config,'simulation');
  replayAt(Math.min(v.list.length-1,i));
 };
 const at=()=>frames?Number($('timeline').value):0;
 $('bankOld').onclick=()=>show(old,at());$('bankNew').onclick=()=>show(now,at());
 const failed=old.report.cutout??now.report.cutout;
 if(descent&&failed?.reason==='tracking')$('joint').value=String(failed.joint);
 show(now,Math.min(old.list.length,now.list.length)-1);
 const first=descent?replayGaits.findIndex(v=>v.shift>0): -1;
 $('descentFirst').hidden=first<0;
 $('descentFirst').onclick=first<0?null:()=>show(now,first);
 if(stride){
  const when=old.firstEdge??old.report.cutout?.time_s??now.firstEdge??now.report.cutout?.time_s;
  const what=old.firstEdge!==null?'Исходная походка впервые вынесла нагруженную стопу за край':old.report.cutout?'Исходная походка отключила приводы':now.firstEdge!==null?'Новая походка впервые вынесла нагруженную стопу за край':'Новая походка отключила приводы';
  $('strideStatus').textContent='Удержание курса · '+describe(old)+'. Шаг вверх · '+describe(now)+'.'+(when==null?'':' '+what+' на '+number(when,2)+' с.');
  if(when!=null)show(now,Math.min(now.list.length-1,Math.round(when/.02)));
 }
 if(descent){
  const status=old.score.passed===now.score.passed?'Исход одинаковый':now.score.passed?'С переносом опоры маршрут пройден':'С переносом опоры маршрут потерян';
  $('descentStatus').textContent=status+'. '+(first<0?'Перенос в этом заезде не включался.':'Первый перенос на '+number(now.list[first].time,2)+' с.')+
   (failed?.reason==='tracking'?' Отключение на '+number(failed.time_s,2)+' с · '+legs[Math.floor(failed.joint/3)]+' · '+axes[failed.joint%3]+'.':'');
 }
}
$('strideDemo').onclick=()=>{
 preset({mode:'crossing',seed:248510,variation:'varied',footProfile:'sphere',armStart:'checked',
  shoulder:'printed',adaptive:'bank-stride',mass:'auto',packGrams:80,hz:'0',voltage:'10.5'},18,'single');
 compareBankRuns('traverse-v1',false,true);
};
$('strideCurrent').onclick=()=>{if(restart())compareBankRuns('traverse-v1',false,true);};
$('bankCourse').onclick=()=>{
 preset({mode:'crossing',seed:134087,variation:'varied',footProfile:'ring',armStart:'checked',
  shoulder:'printed',adaptive:'traverse',mass:'auto',packGrams:100,hz:'0',voltage:'10.5'},15,'single');
 compareBankRuns('terrain-auto-v1',false);
};
function descentPreset(failed){
 preset({mode:'crossing',seed:failed?247803:193478,variation:'varied',footProfile:failed?'ring':'sphere',armStart:'checked',
  shoulder:'printed',adaptive:'descent',mass:'auto',packGrams:failed?60:80,hz:'0',voltage:failed?'11.7':'10.5'},14,'single');
 compareBankRuns('traverse-v1',true);
}
$('descentDemo').onclick=()=>descentPreset(false);
$('descentLoss').onclick=()=>descentPreset(true);
$('descentCurrent').onclick=()=>{
 if(!['crossing','yard','home'].includes($('mode').value)){
  $('descentStatus').textContent='Выберите маршрут «Пол → косогор → пол», «Квартира» или «Двор».';return;
 }
 if(restart())compareBankRuns('traverse-v1',true);
};
$('autoBank').onclick=()=>{
 preset({mode:'crossing',seed:102161,variation:'fixed',footProfile:'sphere',armStart:'checked',
  shoulder:'printed',adaptive:'auto-gait',mass:'auto',packGrams:60,hz:'0',voltage:'10.5'},12,'single');
 $('trial').click();
};
function gaitReading(p){
 return {mode:p.gaitMode(),blend:p.transition(),fresh:p.planeFresh(),side:Math.atan(p.planeSide())*180/Math.PI,
  fore:Math.atan(p.planeFore())*180/Math.PI,correction:p.rangeCorrection(),strength:p.supportStrength?.(),deviation:p.crossTrack?.(),turn:p.courseTurn?.(),shift:p.descentShift?.()};
}
const gaitName=m=>m?'Диагональный шаг':'Шаг по одной лапе';
function edgeDemo(mode){
 const home=mode==='home';
 preset({mode,seed:home?82021:52237,variation:'varied',footProfile:home?'ring':'sphere',armStart:'checked',
  bankStart:'surface',shoulder:'printed',adaptive:'edge',mass:'auto',packGrams:100,hz:'0',voltage:'11.1'},18,'single');
 $('joint').value=home?'2':'5';$('trial').click();
}
$('edgeSill').onclick=()=>edgeDemo('home');
$('edgeYard').onclick=()=>edgeDemo('yard');
$('packSill').onclick=()=>{
 preset({mode:'home',seed:82021,variation:'varied',footProfile:'ring',armStart:'checked',shoulder:'printed',
  adaptive:'bank-stop',mass:'auto',packGrams:100,hz:'0',voltage:'11.1'},18,'single');
 $('joint').value='2';$('trial').click();
};
function runTrial(run,cmd){
 const end=run.config.mode==='crossing'?40000:['home','yard'].includes(run.config.mode)?18000:9000;
 while(run.ticks<end&&!run.fallen&&!run.cutout)run.tick(cmd);
}
let supplyGeneration=0;
function clearSupplyCases(){
 ++supplyGeneration;$('powerCases').tBodies[0].replaceChildren();$('powerCompareStatus').textContent='';
 $('powerCases').hidden=$('powerLegend').hidden=true;$('powerCompare').disabled=false;
}
$('powerCompare').onclick=async()=>{
 if(!live||!restart())return;
 if(live.config.servoBench){$('powerCompareStatus').textContent='Замер сервы привязан к одному напряжению. Уберите замер для сравнения трёх условий.';return;}
 const sequence=supplyGeneration,base=live.config,cmd=command(),runs=[];
 $('powerCompare').disabled=true;
 try{
  for(const voltage of [10.5,11.1,11.7]){
   $('powerCompareStatus').textContent='Заезд при '+number(voltage,1)+' В…';
   await new Promise(resolve=>setTimeout(resolve,0));
   if(sequence!==supplyGeneration)return;
   const config={...base,voltage},r=new Run(mj,moduleFor(config),config);
   try{
    r.recordSupport=true;runTrial(r,cmd);
    const energy=r.history.reduce((e,f)=>e+f.shaft.positive_j,0),duration=r.history.at(-1)?.time??0;
    runs.push({config:r.config,frames:r.history,distance:r.report().forward_mm,watts:duration?energy/duration:null,
     score:r.routeResult(),stopped:!!(r.cutout||r.fallen)});
   }finally{r.dispose();}
  }
  for(const r of runs){
   const tr=$('powerCases').tBodies[0].insertRow(),b=document.createElement('button');b.textContent=number(r.config.voltage,1)+' В';
   b.disabled=!r.frames.length;b.onclick=()=>{beginReplay(r.frames,r.config,'simulation');replayAt(r.frames.length-1);};tr.insertCell().append(b);
   for(const x of [r.distance,number(r.watts,2),r.score?(r.score.passed?'Пройден':r.score.issues.join(', ')):(r.stopped?'Прерван':'Завершён')])tr.insertCell().textContent=x;
  }
  $('powerCases').hidden=$('powerLegend').hidden=false;$('powerCompareStatus').textContent='';
 }catch(e){if(sequence===supplyGeneration)$('powerCompareStatus').textContent=e.message;}
 finally{if(sequence===supplyGeneration)$('powerCompare').disabled=false;}
};
function clearFootPair(){
 $('footResults').tBodies[0].replaceChildren();$('footResults').hidden=true;$('footMessage').textContent='';
}
$('footCompare').onclick=async()=>{
 if(!live||!restart())return;
 const start=live,cmd=command(),button=$('footCompare'),results=[];
 button.disabled=true;
 try{
  for(const footProfile of footProfiles){
   if(live!==start||playback)return;
   $('footMessage').textContent='Считаю заезд '+(results.length+1)+' из 3…';
   await new Promise(ok=>setTimeout(ok,0));
   if(live!==start||playback)return;
   const config={...start.config,footProfile},run=new Run(mj,moduleFor(config),config);
   try{
    run.recordSupport=true;runTrial(run,cmd);
    results.push({config:run.config,frames:run.history,report:run.report(),route:run.routeResult()});
   }finally{run.dispose();}
  }
  for(const [i,result] of results.entries()){
   const row=$('footResults').tBodies[0].insertRow(),open=document.createElement('button');
   open.textContent=['Сфера','Сфера · сетка','Кольцо · сетка'][i];open.disabled=!result.frames.length;
   open.onclick=()=>{beginReplay(result.frames,result.config,'simulation');replayAt(result.frames.length-1);};
   row.insertCell().append(open);
   for(const v of [result.report.forward_mm,result.report.max_lateral_mm,
    result.route?(result.route.passed?'Пройден':result.route.issues.join(', ')):result.report.cutout?'Отключение':result.report.fallen?'Падение':'Завершён'])row.insertCell().textContent=v;
  }
  $('footResults').hidden=false;$('footMessage').textContent='Выберите модель стопы в таблице, чтобы открыть её запись.';
 }catch(e){clearFootPair();$('footMessage').textContent=e.message;}
 finally{button.disabled=false;}
};
$('contactExample').onclick=()=>{
 preset({armStart:'checked',footProfile:'sphere',kneeCadence:'slope',mode:'yard',variation:'varied',seed:52237,
  shoulder:'printed',mass:'auto',adaptive:'bank-stop',hz:'0',voltage:'11.1'},18,'single');
 $('joint').value='5';$('trial').click();$('inspectContact').click();
};
function clearShoulderPair(){
 $('shoulderRows').replaceChildren();$('shoulderPair').hidden=true;
}
$('compareShoulders').onclick=()=>{
 if(!live||!restart())return;
 const base=live.config,cmd=command(),results=[];
 for(const kind of ['printed','metal']){
  const config={...base,shoulder:kind,mass:selectedMass(kind)},run=new Run(mj,moduleFor(config),config);
  try{
   run.recordSupport=true;runTrial(run,cmd);
   results.push({config:run.config,frames:run.history,report:run.report(),route:run.routeResult()});
  }finally{run.dispose();}
 }
 function open(result){
  if(!result.frames.length)return;
  beginReplay(result.frames,result.config,'simulation');replayAt(result.frames.length-1);
 }
 for(const result of results){
  const {config,report,route}=result,row=$('shoulderRows').insertRow(),button=document.createElement('button');
  button.textContent=config.shoulder==='printed'?'Печатные':'Заводские';button.disabled=!result.frames.length;
  button.onclick=()=>open(result);row.insertCell().append(button);
  const status=route?(route.passed?'Пройден':route.issues.join(', ')):(report.fallen?'Падение':report.cutout?'Отключение приводов':'Завершён');
  for(const value of [number(config.mass,3),report.forward_mm,report.max_lateral_mm,status])row.insertCell().textContent=value;
 }
 $('shoulderPair').hidden=false;open(results[0]);
};
$('trial').onclick=()=>{if(!live||!restart())return;const cmd=command();runTrial(live,cmd);update();
 const r=live.report(),route=live.routeResult(),parts=[];
 if(route)parts.push(route.passed?'Маршрут пройден.':'Маршрут не пройден — '+route.issues.join(', ')+'.');
 if(r.cutout)parts.push((r.cutout.reason.startsWith('deadline_')?'Истёк срок такта. ':'')+'Приводы отключены на '+number(r.cutout.time_s,2)+' с.');
 if(r.sill_cleared_s!=null)parts.push('Все четыре лапы за порогом к '+number(r.sill_cleared_s,2)+' с.');
 parts.push('Боковой снос до '+r.max_lateral_mm+' мм.');
 if(!live.config.armPose&&live.history.length===1&&r.cutout?.reason==='imu'){
  const raw=live.history[0].raw,accel=Math.hypot(...raw.slice(0,3));
  if((raw[10]&1)&&(accel<7.5||accel>12.5))parts.push('Старт походки отклонён. Первая норма ускорения '+number(accel,2)+' м/с² вне диапазона инициализации IMU 7,5–12,5 м/с².');
 }
 if(isAuto(live.config.revision)&&live.history.length){
  beginReplay(live.history,live.config,'simulation');
  const first=replayGaits.findIndex((v,i)=>i&&v.mode!==replayGaits[i-1].mode);
  replayAt(first<0?live.history.length-1:first);
  parts.push('Продвижение '+r.forward_mm+' мм.');
  if(route?.exit_s!=null)parts.push('Все четыре стопы вышли на ровный пол к '+number(route.exit_s,2)+' с.');
 }
 if(live.config.revision==='edge-swing-v1'&&live.history.length){
  beginReplay(live.history,live.config,'simulation');
  const first=replayShapes.indexOf(true),selected=replayShapes.filter(Boolean).length;
  const high=live.history.findIndex(f=>f.out.state===2);
  replayAt(first>=0?first:high>=0?high:live.history.length-1);
  parts.push('За весь заезд корпус прошёл '+r.forward_mm+' мм.');
  parts.push(first>=0?'Задержка выноса с '+number(live.history[first].time,2)+' с. Суммарно '+number(selected*.02,2)+' с.':'Весь заезд с обычным выносом лапы.');
  if(first>=0||high>=0)parts.push('Запись открыта на момент выбора.');
 }
 if(live.config.revision==='swing-clearance-v1'){
  const original={...live.config,revision:'bank-stop-v1'},control=new Run(mj,moduleFor(original),original);
  try{
   control.recordSupport=true;runTrial(control,cmd);swingView.set(control,live);
   const other=control.routeResult(),originalReport=control.report();
   parts.push('Изменённый перенос / исходный: '+r.forward_mm+' / '+originalReport.forward_mm+' мм.'+
    (other?' Исходный маршрут '+(other.passed?'пройден.':'не пройден: '+other.issues.join(', ')+'.'):''));
  }finally{control.dispose();}
 }
 if(live.config.kneeCadence&&cmd.hz===0){
  const control={...live.config,kneeCadence:false},slope=new Run(mj,moduleFor(control),control);
  try{
   runTrial(slope,cmd);const count=live.history.filter(f=>f.kneeCadence.legs).length,other=slope.routeResult();
   parts.push('Темп по коленям · '+r.forward_mm+' мм. Только по уклону · '+slope.report().forward_mm+' мм'+
     (other?(other.passed?' · маршрут пройден':' · маршрут не пройден'):'')+'. Снижение по коленям активно '+number(count*.02,2)+' с.');
  }finally{slope.dispose();}
 }
 if(live.bench){
  const {servoBench,...config}=live.config,nominal=new Run(mj,moduleFor(config),config);
  try{
   runTrial(nominal,cmd);const baseline=nominal.report(),score=nominal.routeResult();
   parts.push('Продвижение с ограничениями '+r.forward_mm+' мм, с расчётным приводом '+baseline.forward_mm+' мм при тех же условиях.');
   if(score)parts.push(score.passed?'Расчётный привод прошёл маршрут.':'Расчётный привод также проверен · '+score.issues.join(', ')+'.');
  }finally{nominal.dispose();}
 }
 if(live.config.footGrip){
  const names=new Set(['floor',...live.shapes.map(s=>s.name)].map(n=>materialOf(n,live.config.mode)));
  if(live.config.footGrip.samples.some(s=>names.has(s.material))){
   const config={...live.config,gripReference:true},reference=new Run(mj,moduleFor(config),config);
   try{
    runTrial(reference,cmd);
    const baseline=reference.report(),score=reference.routeResult();
    parts.push('Сцепление стоп · с заданным коэффициентом '+r.forward_mm+' мм, со штатным при том же порядке контактов '+baseline.forward_mm+' мм.');
    if(score)parts.push('Парный контроль · '+(score.passed?'маршрут пройден':score.issues.join(', '))+'.');
    const {footGrip,...original}=live.config,stock=new Run(mj,moduleFor(original),original);
    try{
     runTrial(stock,cmd);const stockReport=stock.report(),stockScore=stock.routeResult();
     parts.push('Исходная сцена · '+stockReport.forward_mm+' мм'+(stockScore?(stockScore.passed?', маршрут пройден':', маршрут не пройден'):'')+'.');
     if(stockScore&&stockScore.passed!==score.passed)parts.push('Исходная сцена и парный контроль разошлись по исходу при одних коэффициентах. Результат чувствителен к обработке контактов.');
    }finally{stock.dispose();}
   }finally{reference.dispose();}
  }
 }
 update();$('message').textContent=parts.join(' ');};
$('reset').onclick=restart;$('back').onclick=()=>{leaveReplay();update();};
document.addEventListener('keydown',e=>{if($('legDialog').open||e.repeat||e.metaKey||e.ctrlKey||e.altKey||e.target.closest('select,input,textarea')||playback)return;
 const i=commands.findIndex(c=>c[0]===e.code);if(i<0||!live||setupError)return;e.preventDefault();choose(i);playing=true;});
window.addEventListener('blur',()=>{playing=false;debt=0;});document.addEventListener('visibilitychange',()=>{if(document.hidden){playing=false;debt=0;}});
function plot(list,end){
 const c=$('plot'),ctx=c.getContext('2d'),j=+$('joint').value;ctx.clearRect(0,0,c.width,c.height);
 ctx.strokeStyle='#bcc4b9';ctx.beginPath();ctx.moveTo(0,42);ctx.lineTo(c.width,42);ctx.stroke();
 ctx.strokeStyle='#287257';ctx.lineWidth=2;ctx.beginPath();let started=false;
 for(let i=Math.max(0,end-99);i<=end;i++){let v=source==='hardware'?list[i]?.servo?.load[j]:list[i]?.effort?.[j];if(!Number.isFinite(v))continue;
 const x=(99-end+i)*c.width/99,y=42-v/(source==='hardware'?1000:(playback||live).cap)*38;if(!started){ctx.moveTo(x,y);started=true;}else ctx.lineTo(x,y);}ctx.stroke();
}
const trackingLimit=23;
function drawJointAngles(list,end){
 const canvas=$('jointAngles'),ctx=canvas.getContext('2d'),joint=Number($('joint').value);
 const w=canvas.width,h=canvas.height,left=35,right=w-8,top=8,bottom=h-20;
 ctx.clearRect(0,0,w,h);
 $('findLag').hidden=list.at(-1)?.cutout?.reason!=='tracking';
 if(end<0){$('angleReadout').textContent='';return;}
 const first=Math.max(0,end-99),stamp=f=>f.cycle?f.cycle.start_us/1e6:f.time;
 const frame=list[end],finish=stamp(frame),start=stamp(list[first]);
 const x=i=>right-(right-left)*(finish-stamp(list[i]))/Math.max(.02,finish-start);
 const measured=i=>list[i].measured[joint],target=i=>list[i].out.angles[joint];
 let low=-10,high=10;
 for(let i=first;i<=end;i++){
  low=Math.min(low,measured(i),target(i));high=Math.max(high,measured(i),target(i));
  if(Math.abs(target(i)-measured(i))>trackingLimit){
   const a=i===first?x(i):(x(i-1)+x(i))/2,b=i===end?x(i):(x(i)+x(i+1))/2;
   ctx.fillStyle='#f7d9cf';ctx.fillRect(a,top,Math.max(1,b-a),bottom-top);
  }
 }
 low=10*Math.floor(low/10);high=10*Math.ceil(high/10);
 const y=angle=>bottom-(angle-low)*(bottom-top)/(high-low);
 ctx.font='11px sans-serif';ctx.lineWidth=1;
 for(const angle of [low,0,high]){
  ctx.strokeStyle='#c9d2c7';ctx.beginPath();ctx.moveTo(left,y(angle));ctx.lineTo(right,y(angle));ctx.stroke();
  ctx.fillStyle='#4a594f';ctx.fillText(angle+'°',1,y(angle)+4);
 }
 for(const [get,color] of [[target,'#225f92'],[measured,'#a85917']]){
  ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(x(first),y(get(first)));
  for(let i=first+1;i<=end;i++)ctx.lineTo(x(i),y(get(i)));ctx.stroke();
  ctx.fillStyle=color;ctx.beginPath();ctx.arc(right,y(get(end)),2,0,Math.PI*2);ctx.fill();
 }
 ctx.fillStyle='#4a594f';ctx.fillText(number(start,2)+' с',left,h-3);
 ctx.textAlign='right';ctx.fillText(number(finish,2)+' с',right,h-3);ctx.textAlign='left';
 let consecutive=0;
 for(let i=end;i>=0&&i>end-20&&Math.abs(target(i)-measured(i))>trackingLimit;i--)consecutive++;
 $('angleReadout').textContent='Цель '+number(target(end),1)+'° · энкодер '+number(measured(end),1)+'° · разница '+number(Math.abs(target(end)-measured(end)),1)+'° · выше 23° подряд '+consecutive+' из 20 кадров.';
}
$('findLag').onclick=()=>{
 const list=frames||live.history,stop=list.at(-1)?.cutout;
 if(stop?.reason!=='tracking')return;
 const j=stop.joint,above=f=>Math.abs(f.out.angles[j]-f.measured[j])>trackingLimit;
 let i=list.length-1;while(i>0&&above(list[i-1]))i--;
 if(!playback)beginReplay(list,live.config,'simulation');
 $('joint').value=String(j);replayAt(i);
};
function track(run,list,end){
 const visible=['home','yard','crossing'].includes(run.config.mode)&&source==='simulation';
 $('trackWrap').hidden=!visible;if(!visible)return;
 const c=$('track'),g=c.getContext('2d'),w=c.width,h=c.height,bank=run.crossing?.shape;
 const finish=(bank?bank.exit:run.finishX)-run.start[0];
 const pair=bankComparison,paired=pair&&(list===pair.old.list||list===pair.now.list);
 $('bankCompare').hidden=!paired;
 const other=paired?(list===pair.old.list?pair.now:pair.old):null;
 const points=[[0,0]];
 for(let i=0;i<=end;i+=5){const q=list[i].qpos;points.push([q[0]-run.start[0],q[1]-run.start[1]]);}
 if(end>=0){const q=list[end].qpos;points.push([q[0]-run.start[0],q[1]-run.start[1]]);}
 const alternate=[];
 if(other)for(let i=0;i<=Math.min(end,other.list.length-1);i+=5){
  const q=other.list[i].qpos;alternate.push([q[0]-run.start[0],q[1]-run.start[1]]);
 }
 const bounds=points.concat(alternate);
 const right=Math.max(1.5,bank?finish+.12:0,...bounds.map(p=>p[0]+.07)),left=Math.min(-.1,...bounds.map(p=>p[0]-.05));
 const scale=Math.min((w-12)/(right-left),(h-12)/(2*Math.max(bank?.size[1]??.27,...bounds.map(p=>Math.abs(p[1])+.04))));
 const X=x=>6+(x-left)*scale,Y=y=>h/2-y*scale;
 g.clearRect(0,0,w,h);g.fillStyle='#e8eee5';g.fillRect(0,Y(.23),w,.46*scale);
 if(bank){
  const entry=X(bank.entry-run.start[0]),exit=X(finish);
  g.fillStyle='#cddbc9';g.fillRect(entry,Y(.23),exit-entry,.46*scale);
  g.strokeStyle='#78857a';g.lineWidth=1;g.strokeRect(entry,Y(bank.size[1]),exit-entry,2*bank.size[1]*scale);
 }
 g.strokeStyle='#54665a';g.setLineDash([4,3]);g.beginPath();g.moveTo(X(finish),Y(-.23));g.lineTo(X(finish),Y(.23));g.stroke();g.setLineDash([]);
 const stroke=(path,color)=>{g.strokeStyle=color;g.lineWidth=2;g.beginPath();path.forEach(([x,y],i)=>i?g.lineTo(X(x),Y(y)):g.moveTo(X(x),Y(y)));g.stroke();};
 if(other)stroke(alternate,other===pair.old?'#a66032':'#225640');
 stroke(points,paired&&list===pair.old.list?'#a66032':'#225640');
 const [x,y]=points.at(-1);g.fillStyle='#bf572c';g.beginPath();g.arc(X(x),Y(y),3.5,0,2*Math.PI);g.fill();
}
function drawAttitude(surface,roll,heading){
 const c=$('tiltView'),g=c.getContext('2d'),w=c.width;
 g.clearRect(0,0,w,c.height);g.fillStyle='#f4f5ee';g.fillRect(0,0,w,c.height);
 g.font='12px sans-serif';g.fillStyle='#55635b';g.fillText('Л',12,48);g.fillText('П',w-19,48);
 g.strokeStyle='#98a396';g.setLineDash([4,4]);g.beginPath();g.moveTo(32,45);g.lineTo(w-32,45);g.stroke();g.setLineDash([]);
 function bar(angle,radius,color){
  if(!Number.isFinite(angle))return;
  const a=angle*Math.PI/180,x=radius*Math.cos(a),y=radius*Math.sin(a);
  g.beginPath();g.moveTo(w/2-x,45-y);g.lineTo(w/2+x,45+y);g.strokeStyle=color;g.lineWidth=3;g.stroke();g.lineWidth=1;
 }
 bar(surface,96,'#267052');bar(roll,62,'#ac6027');
 $('attitudeText').textContent='Вид сзади · опора (зелёная) '+number(surface,1)+'° · корпус (охра) '+number(roll,1)+'° · ошибка курса '+number(heading,1)+'°';
}
function drawSupport(rows){
 const canvas=$('supportPlot'),g=canvas.getContext('2d'),w=canvas.width,h=canvas.height;
 canvas.hidden=!rows;
 if(!rows){$('supportStats').textContent=source==='hardware'?'На роботе силы в стопах не измеряются.':'В этой записи силы опоры не сохранены.';return;}
 const {count,hull,margin}=supportGeometry(rows);
 const scale=Math.min((h/2-17)/Math.max(145,...rows.map(p=>Math.abs(p[0]))),
                      (w/2-37)/Math.max(110,...rows.map(p=>Math.abs(p[1]))));
 const x=p=>w/2-p[1]*scale,y=p=>h/2-p[0]*scale;
 g.clearRect(0,0,w,h);g.lineWidth=1;g.strokeStyle='#c7d0c4';g.setLineDash([3,4]);
 g.beginPath();g.moveTo(w/2,10);g.lineTo(w/2,h-10);g.stroke();g.setLineDash([]);
 if(hull.length>1){
  g.beginPath();hull.forEach((p,i)=>i?g.lineTo(x(p),y(p)):g.moveTo(x(p),y(p)));
  if(hull.length>2){g.closePath();g.fillStyle='#daeadc';g.fill();}
  g.strokeStyle='#42765c';g.lineWidth=2;g.stroke();
 }
 g.font='12px sans-serif';
 rows.forEach((p,i)=>{
  g.beginPath();g.arc(x(p),y(p),5,0,Math.PI*2);g.fillStyle=p[2]>.15?'#256548':'#fff';g.fill();g.strokeStyle='#53695b';g.lineWidth=1.5;g.stroke();
  g.fillStyle='#263c30';g.textAlign=i%2?'left':'right';
  g.fillText(['ПЛ','ПП','ЗЛ','ЗП'][i],x(p)+(i%2?9:-9),y(p)+4);
 });
 g.strokeStyle='#983a16';g.lineWidth=2.5;g.beginPath();
 g.moveTo(w/2-6,h/2);g.lineTo(w/2+6,h/2);g.moveTo(w/2,h/2-6);g.lineTo(w/2,h/2+6);g.stroke();
 g.fillStyle='#536259';g.textAlign='center';g.fillText('Нос ↑',w/2,12);
 const offset=margin===null?'':(' · центр масс '+(margin>=0?'внутри на ':'снаружи на ')+number(Math.abs(margin))+' мм');
 $('supportStats').textContent='В опоре '+count+' из 4'+offset+'. Силы по нормали (Н) · '+rows.map((p,i)=>['ПЛ','ПП','ЗЛ','ЗП'][i]+' '+number(p[2],1)).join(' · ');
}
$('beforeStop').onclick=()=>{
 const list=frames||live.history,stop=list.at(-1)?.cutout;
 if(!stop)return;
 if(!playback)beginReplay(list,live.config,'simulation');
 replayAt(Math.max(0,list.length-1-25));
};
let markedRecording=null,markedFrames=0;
function markKneeEvents(list,enabled){
 const select=$('kneeMark');
 if(markedRecording!==list){
  markedRecording=list;markedFrames=0;select.replaceChildren(new Option('Выберите момент',''));
 }
 if(enabled)for(;markedFrames<list.length;++markedFrames){
  const f=list[markedFrames],mask=f.kneeCadence?.legs;
  if(!mask||mask===list[markedFrames-1]?.kneeCadence?.legs)continue;
  const time=f.cycle?f.cycle.start_us/1e6:f.time,names=legs.filter((_,i)=>mask&(1<<i));
  select.add(new Option(number(time,2)+' с · '+names.join(', '),String(markedFrames)));
 }
 $('kneeMarks').hidden=!enabled||select.options.length<2;
}
$('kneeMark').onchange=()=>{
 const index=$('kneeMark').value;if(!index)return;
 if(!playback)beginReplay(live.history,live.config,'simulation');
 replayAt(Number(index));
};
const updateContact=attachContactPanel(()=>{
 if(!live)return null;
 const run=playback||live,list=frames||live.history;
 return {world:view.world,mj:run.mj,wasm:moduleFor(run.config),config:run.config,frames:list,
  index:playback?+$('timeline').value:list.length-1,joint:+$('joint').value,hardware:source==='hardware'};
},()=>{
 if(!playback&&live?.history.length){
  const lastFrame=live.history.length-1;
  beginReplay(live.history,live.config,'simulation');replayAt(lastFrame);
 }
});
function update(){
 if(!live)return;videoPanel.update();powerPanel();updateContact();const r=playback||live,list=frames||live.history,idx=playback?+$('timeline').value:list.length-1;
 if($('powerPanel').open){
  const p=r.config.packGrams;
  $('packRead').textContent=source==='hardware'?'Показания в записи ESP32.':
   p!==undefined?'В этом заезде батарея '+number(p,1)+' г, масса собаки '+number(r.config.mass,3)+' кг. Центр батареи принят по месту установки на деке.':
   r.config.shoulder?'Исходная модель с батареей 80 г. Введите массу своего пакета, чтобы пересчитать центр масс и инерцию корпуса.':'Массу батареи можно задать для сборки с печатными или заводскими плечами.';
 }
 const f=list[idx],o=f?.out||r.frame,onRobot=source==='hardware',eff=onRobot?null:f?.effort,t=playback?(f.cycle?f.cycle.start_us/1e6:f.time):r.time;
 if(view.shoulderMotion)view.shoulderMotion.hardware=onRobot;
 swingView?.update(list,idx,+$('joint').value);
 drawSupport(onRobot?null:(f?f.support:sampleSupport(r)));
 $('beforeStop').hidden=onRobot||!list.at(-1)?.cutout;
 const cycle=onRobot?f?.cycle:null,previous=idx>0?list[idx-1]?.cycle:null;
 $('cycleInfo').hidden=!cycle;
 if(cycle){
  const interval=previous?(cycle.start_us-previous.start_us)/1000:null;
  $('cycleInfo').textContent='Интервал '+number(interval,2)+' мс · опоздание старта '+number(cycle.late_us/1000,2)+' мс · датчики '+number(cycle.environment_us/1000,2)+' мс · опрос 12 серв '+number(cycle.feedback_us/1000,2)+' мс · до завершения команды или отключения '+number(cycle.work_us/1000,2)+' мс.';
 }
 $('jointUnits').textContent=onRobot?'· показания приводов':'· угол и момент';
 $('loadHead').textContent=onRobot?'LOAD':'Н·м';$('extraHead').textContent=onRobot?'В / °C':'От предела';
 $('modelBudget').hidden=onRobot;$('budgetKind').textContent=r.bench?
  ((r.config.servoBench.source==='synthetic'?'демонстрационные данные':'данные короткого подъёма')+' · скорость задания '+number(r.bench.speedDps,1)+' °/с · бюджет'):
  'непрерывный расчётный бюджет';
 $('plotUnits').textContent=onRobot?'LOAD · последние 100 кадров':'Момент за последние 2 с';
 if(!playback){$('timeline').max=Math.max(0,idx);$('timeline').value=Math.max(0,idx);}
 markKneeEvents(list,r.config.kneeCadence);
 const armInfo=$('armInfo'),pose=r.config.armPose;
 armInfo.hidden=!pose&&!r.armCheck;
 if(!armInfo.hidden){
  const q=pose??r.armCheck.pose;
  armInfo.textContent=(onRobot?'Ориентация ESP32 перед включением':r.config.armStart==='first'?'Сравнение · начальный угол берётся после снятия опоры':'Ориентация на опоре')+
   ' · крен '+number(q[0]*180/Math.PI,1)+'° · тангаж '+number(q[1]*180/Math.PI,1)+'°'+(r.armCheck?' · отсчётов на опоре '+r.armCheck.samples.length+' · нагрузка четырёх стоп '+number(r.armCheck.pad_loads_n.reduce((a,b)=>a+b,0),1)+' Н'+(r.armCheck.start_backoff_mm>.05?' · перед ковром отступ '+number(r.armCheck.start_backoff_mm,1)+' мм':''):'')+'.';
 }
 gripPanel.show(r,onRobot);view.selectShoulders(r.config.shoulder);
 $('shownShoulder').textContent=r.config.shoulder==='printed'?'печатные плечи':r.config.shoulder==='metal'?'заводские плечи':onRobot?'исполнение плеч в записи не указано':'заводские плечи · прежняя модель контакта';
 $('cap').textContent=number(r.cap,2);$('shownV').textContent=number(r.config.voltage,1);$('shownM').textContent=number(r.config.mass,2);$('tm').textContent=number(t,2)+' с';$('play').textContent=playing?'Пауза':live.time?'Продолжить':'Старт';
 $('dist').textContent=source==='hardware'?'—':number(1000*(r.data.qpos[0]-r.start[0]))+' мм';
 $('speed').textContent=o.valid&2?number(o.speed)+' мм/с':'—';$('roll').textContent=number(o.roll,1)+'°';
 $('status').textContent=setupError&&!playback?'Не удалось подготовить заезд':playback?'Просмотр записи':r.fallen?'Опрокидывание':playing?'Идёт заезд':r.time>=180?'Лимит записи 180 с':'На паузе';
 $('brain').textContent=states[o.state]+' · '+reasons[o.reason];
 $('sensor').textContent='Оптика '+(o.valid&2?'✓':'—')+'   ·   IMU '+(o.valid&1?'✓':'—')+'   ·   Перепад впереди '+(o.valid&4?number(o.relief)+' мм':'—');
 $('autoDecision').hidden=!isAuto(r.config.revision);
 if(!$('autoDecision').hidden){
  const v=playback?replayGaits[idx]:gaitReading(r.policy);
  $('autoSelected').textContent=gaitName(v.mode)+(v.blend?' · меняет походку':'');
  $('autoPlane').textContent=(v.fresh?'Оценка опоры по IMU и суставам · поперёк '+number(v.side,1)+'°, вдоль '+number(v.fore,1)+'°':'Оценка плоскости опоры устарела')+
   ' · поправка к перепаду дальномеров '+number(v.correction)+' мм';
  if(v.strength!==undefined)$('autoPlane').textContent+=' · боковое смещение по оптике '+number(v.deviation)+' мм · снижение корпуса по заданию '+number(12*v.strength,1)+' мм';
  if(r.config.revision==='bank-stride-v1')$('autoPlane').textContent+=' · поправка направления шага '+number(v.strength*v.turn/1.75*180/Math.PI,1)+'°';
  $('strideSlip').hidden=!f?.padSlip;
  if(f?.padSlip)$('strideSlip').textContent='Скольжение в контакте с грунтом, мм/с · '+f.padSlip.map((row,i)=>legs[i]+' '+(row?number(row[1]):'без опоры')).join(' · ')+'. Расчёт по физике модели.';
  if(v.shift!==undefined)$('autoPlane').textContent+=' · перенос опоры вперёд '+number(v.shift,1)+' мм';
  const pair=bankComparison;
  const compared=playback&&pair?.descent&&(list===pair.now.list||list===pair.old.list);
  $('descentSupport').hidden=!compared;
  if(compared&&f){
   const last=idx?list[idx-1].out.angles:Array(12).fill(0);
   const error=j=>number(last[j]-f.measured[j],1)+'°';
   const loads=f.support?.map(row=>row[2]),sum=loads?.reduce((a,b)=>a+b,0);
   $('descentSupport').textContent='Ошибка разгибания колена к началу такта · слева '+error(2)+' · справа '+error(5)+
    '. Передние стопы несут '+(sum>.15?number(100*(loads[0]+loads[1])/sum)+'% суммы нормальных сил в модели.':'—');
  }
  $('autoSwitches').hidden=!playback;
 }
 $('crawlFootfall').hidden=r.config.revision!=='crawl-v1';
 if(!$('crawlFootfall').hidden){
  const [mask,hz]=playback?replayFeet[idx]:[r.policy.crawlMask(),r.policy.crawlHz()];
  $('crawlTempo').textContent='Частота полного цикла '+number(hz,2)+' Гц'+(onRobot?' · контакт стоп в записи ESP32 не измеряется':' · контакт в модели от 0,15 Н');
  for(let i=0;i<4;i++){
   const row=$('crawlFeet').rows[i],load=onRobot?null:f?.support?.[i]?.[2];
   row.cells[1].textContent=(mask&(1<<i))?'Перенос':'Опора';
   row.cells[2].textContent=load==null?'—':number(load,2)+' Н';
   row.cells[2].style.fontWeight=load>.15?'bold':'normal';
  }
 }
 $('edgeDecision').hidden=!['crawl-v1','edge-swing-v1','terrain-auto-v1','traverse-v1','descent-v1','bank-stride-v1'].includes(r.config.revision);
 if(!$('edgeDecision').hidden){
  const delayed=playback?replayShapes[idx]:r.policy.edgeShape();
  $('edgeDecision').textContent='Вынос лапы · '+(delayed?'с задержкой после подъёма':'обычный')+(playback?' · пересчитано по записи датчиков':'');
 }
 const reference=o.reference??(playback?replayReference[idx]:null);
 if(o.stepHeight>0)$('sensor').textContent+=' · Заданный подъём стопы '+number(o.stepHeight)+' мм';
 if(reference)$('sensor').textContent+=' · Недавний фон '+number(reference.floor)+' мм · Подъём от фона '+number(reference.rise)+' мм';
 $('attitude').hidden=!['support-step-v2','bank-stop-v1','bank-stance-v1','support-balance-v1','swing-clearance-v1','edge-swing-v1','crawl-v1','terrain-auto-v1','traverse-v1','descent-v1','bank-stride-v1'].includes(r.config.revision);
 if(!$('attitude').hidden){
  const replay=playback?replayAttitude[idx]:null;
  drawAttitude(o.surface??replay?.[0],o.valid&1?o.roll:null,o.headingError??replay?.[1]);
 }
 if(f?.command?.hz>0)$('sensor').textContent+=' · Команда частоты '+number(f.command.hz,2)+' Гц';
 if(f?.kneeCadence){
  const k=f.kneeCadence,names=legs.filter((_,i)=>k.legs&(1<<i));
  $('sensor').textContent+=' · По уклону '+number(k.baseHz,2)+' Гц'+(names.length?' · Отставание колена: '+names.join(', '):'');
 }
 const stop=playback?f?.cutout:r.cutout;
 if(stop){
  $('status').textContent=stop.reason==='tracking'?'Защита привода · '+legs[Math.floor(stop.joint/3)]+' · '+axes[stop.joint%3]:'Защита IMU';
  $('brain').textContent=stop.reason==='tracking'?'Приводы отключены · ошибка '+number(stop.error_deg,1)+'°':'Приводы отключены · IMU';
 }
 $('play').disabled=!!live.cutout&&!playback;$('step').disabled=!!live.cutout&&!playback;
 if(stop?.reason?.startsWith('deadline_')){
  $('status').textContent='Приводы отключены · время такта';
  $('brain').textContent=stop.reason==='deadline_before_target'?'Срок истёк до отправки цели':'Передача цели вышла за 20 мс';
 }
 const clearance=o.clearance??(playback?replayClearance[idx]:0);
 if(o.state===2&&clearance>0)$('sensor').textContent+=' · До прохода задних лап по оценке '+number(clearance)+' мм';
 for(let i=0;i<12;i++){const row=$('joints').rows[i].cells,pct=eff?Math.abs(eff[i])/r.cap*100:NaN;
 row[1].textContent=number(o.angles[i],1)+'°';row[2].textContent=number(f?.measured[i],1)+'°';if(onRobot){
   row[3].textContent=number(f?.servo?.load[i]);row[4].textContent=f?.servo?number(f.servo.voltage_v[i],1)+' / '+number(f.servo.temperature_c[i]):'—';continue;
  }
  row[3].textContent=number(eff?.[i],2);
 row[4].innerHTML=Number.isFinite(pct)?'<i><b style="width:'+Math.min(100,pct)+'%;background:'+(pct>=95?'#ce513e':pct>=60?'#d29218':'#43846b')+'"></b></i>'+number(pct)+'%':'—';}
 $('log').replaceChildren(...(playback?events:live.events).filter(e=>e.time<=t).slice(-6).map(e=>{const li=document.createElement('li');li.textContent=number(e.time,2)+' с · '+states[e.state]+' · '+reasons[e.reason];return li;}));
 plot(list,idx);drawJointAngles(list,idx);track(r,list,idx);view.draw(r,eff);
}
function replayAt(index){
 if(!playback||!frames.length)return;const f=frames[index];
 if(source!=='hardware'&&f.qpos)playback.setPose(f.qpos);else{const q=playback.data.qpos.slice();q.set(f.measured.map(v=>v*Math.PI/180),7);playback.setPose(q);}
 $('timeline').value=index;update();
}
function beginReplay(list,s,origin,meta={}){
 const wasm=moduleFor(s),other=new Run(mj,wasm,s);
 // The recorded pre-arm angles remain authoritative when a trace is re-exported.
 if(s.armPose)other.config.armPose=[...s.armPose];
 try{const p=newPolicy(wasm);
  if(p.armGait)p.armGait(armGaits[s.revision]);
  seedAttitude(p,s);let discrepancies=0,maxError=0;const nextEvents=[],clearances=[],references=[],attitudes=[],shapes=[],feet=[],gaits=[];
  const cadence=new Cadence();let rateDifferences=0;
  for(let i=0;i<list.length;i++){const f=list[i],old=f.out;
   if(s.kneeCadence){
    const c={...f.command,hz:f.command.requestedHz??f.command.hz},b=cadence.select(c,p.groundReady(),p.groundGrade());
    for(let j=2;j<12;j+=3)p.measured(j,f.measured[j]);
    const hz=p.kneeRate(b,c.forward,c.side,c.yaw,c.hz,+c.adaptive);
    if(Math.abs(b-f.kneeCadence.baseHz)>.00001||Math.abs(hz-f.command.hz)>.00001||p.kneeLegs()!==f.kneeCadence.legs)++rateDifferences;
   }
   const v=drivePolicy(p,f);
   if(old){if(old.state!==v.state||old.reason!==v.reason)discrepancies++;
    for(let j=0;j<12;j++)maxError=Math.max(maxError,Math.abs(old.angles[j]-v.angles[j]));}
   const recorded=old||v;
   if(!i||list[i-1].out.state!==recorded.state||list[i-1].out.reason!==recorded.reason)nextEvents.push({time:origin==='hardware'&&f.cycle?f.cycle.start_us/1e6:f.time,state:recorded.state,reason:recorded.reason});
   if(p.gaitMode)gaits.push(gaitReading(p));
   if(p.crawlMask)feet.push([p.crawlMask(),p.crawlHz()]);
   if(p.edgeShape)shapes.push(!!p.edgeShape());
   clearances.push(v.clearance);references.push(v.reference);attitudes.push([v.surface,v.headingError]);
   // Preserve the recorded decisions so that exporting or rechecking the trace keeps the evidence.
   if(!old)f.out=v;
  }
  leaveReplay();playback=other;frames=list;source=origin;captureMeta=meta;events=nextEvents;replayClearance=clearances;replayReference=references;replayAttitude=attitudes;replayShapes=shapes;replayFeet=feet;replayGaits=gaits;playing=false;
  $('autoSwitches').replaceChildren();
  gaits.forEach((v,i)=>{
   if(i&&v.mode===gaits[i-1].mode)return;
   const b=document.createElement('button');b.textContent=number(list[i].time,2)+' с · '+gaitName(v.mode);
   b.onclick=()=>replayAt(i);$('autoSwitches').append(b);
  });debt=0;
  showStopReading(scoreStop(list,origin),origin,s);view.setCourse(other.shapes);$('back').hidden=false;$('timeline').max=list.length-1;
  $('message').textContent='Пересчитано кадров '+list.length+'. Расхождений состояний '+discrepancies+'. Макс. разница целей '+number(maxError,4)+'°.';
  if(s.kneeCadence)$('message').textContent+=' Расхождений темпа и сработавших коленей '+rateDifferences+'.';
  if(origin==='hardware'){
   const notes=['Стендовая запись. График LOAD показывает регистр привода.'];
   if(!list[0].cycle)notes[0]='Стендовая запись прежнего формата. Доступны углы и команды.';
   if(meta.feedback_bus)notes.push('Опрос серв · '+(meta.feedback_bus==='group'?'групповой':'по одной')+'.');
   const reads=list.filter(f=>f.cycle?.outcome===0).map(f=>f.cycle.feedback_us).sort((a,b)=>a-b);
   if(reads.length){
    const at=q=>reads[Math.ceil(q*reads.length)-1]/1000;
    captureTimes={median:at(.5),p95:at(.95)};
    $('useCaptureTiming').hidden=false;
    $('timingSummary').textContent='Опрос в '+reads.length+' тактах с отправленной целью · медиана '+number(at(.5),3)+' мс · P95 '+number(at(.95),3)+' мс.';
    for(const [id,key] of [['useTypical','median'],['useSlow','p95']]){
     const t=captureTimes[key];$(id).disabled=!meta.feedback_bus||t<(meta.feedback_bus==='group'?1.88:3.48)||t>19;
    }
   }
   if(meta.capture_end)notes.push('Отключение · '+meta.capture_end+'.');
   if(meta.capture_warnings?.length)notes.push('Замечания записи · '+meta.capture_warnings.join(', '));
   $('hardware').textContent=notes.join(' ');
  }
 }catch(e){if(playback!==other)other.dispose();throw e;}
}
$('timeline').oninput=()=>{if(!live)return;const i=+$('timeline').value;if(!playback&&live.history.length)beginReplay(live.history,live.config,'simulation');replayAt(i);};
$('joint').onchange=update;
$('save').onclick=()=>{if(!live)return;const list=frames||live.history;if(!list.length){$('message').textContent=live.fallen?'Модель упала до первого полного опроса суставов. В записи нет кадров контроллера.':'Сначала выполните шаг или заезд.';return;}
 const blob=new Blob([JSON.stringify({format:'terrain-trace-2',source,...captureMeta,config:(playback||live).config,frames:list})],{type:'application/json'});
 const a=document.createElement('a'),url=URL.createObjectURL(blob);a.href=url;a.download='robodog-trace.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1500);};
const vector=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(Number.isFinite);
function validate(v){
 if(v.source==='hardware'&&v.config?.servoBench!==undefined)throw Error('Параметры модели сервы допустимы только в симуляции');
 if(v.config?.footGrip!==undefined){
  if(v.source!=='simulation')throw Error('Замер сцепления здесь относится к модели контакта.');
  gripValues(v.config.footGrip);
 }
 if(v.config?.gripReference!==undefined&&(typeof v.config.gripReference!=='boolean'||!v.config.footGrip))throw Error('Некорректное сопоставление покрытий.');
 const cfg=v.config;
 if(cfg?.revision==='descent-v1'&&v.source!=='simulation')throw Error('Этот эксперимент записывается только в симуляции.');
 if(cfg?.packGrams!==undefined&&(v.source!=='simulation'||!['printed','metal'].includes(cfg.shoulder)||!validPack(cfg.packGrams)))throw Error('Некорректная масса батареи в записи.');
 if(cfg?.footProfile!==undefined&&(v.source!=='simulation'||!footProfiles.includes(cfg.footProfile)))throw Error('Неизвестная модель контакта стопы в записи.');
 if(cfg?.kneeCadence!==undefined&&(typeof cfg.kneeCadence!=='boolean'||(cfg.kneeCadence&&!Object.hasOwn(armGaits,cfg.revision))))throw Error('Некорректный режим темпа по коленям.');
 if(cfg?.armStart!==undefined&&(!['checked','first'].includes(cfg.armStart)||v.source!=='simulation'||
  !Object.hasOwn(armGaits,cfg.revision)||(cfg.armStart==='checked')!==(cfg.armPose!==undefined)))throw Error('Некорректный режим снятия опоры.');
 if(cfg?.armPose!==undefined&&(!vector(cfg.armPose,2)||!Object.hasOwn(armGaits,cfg.revision)||cfg.armPose.some(a=>Math.abs(a)>.601)))throw Error('Некорректная начальная ориентация.');
 if(cfg?.armSupport!==undefined&&(!cfg.armStart||!['feet','raised'].includes(cfg.armSupport)))throw Error('Некорректная постановка стоп.');
 if(cfg?.armRelease!==undefined&&(!cfg.armStart||!['gentle','sudden'].includes(cfg.armRelease)))throw Error('Некорректное снятие опоры.');
 const test=v.config?.stopTest;
 if(test!==undefined&&(!test||typeof test.adaptive!=='boolean'||v.source!=='simulation'||![0,2,10].includes(test.noslip_iterations)||!Number.isFinite(test.stop_s)||test.stop_s<.5||test.stop_s>30||
   !(test.requested_hz===0||Number.isFinite(test.requested_hz)&&test.requested_hz>=.45&&test.requested_hz<=1.35)))throw Error('Некорректные параметры испытания остановки');
 const s=v.config,origin=v.source;if(v.format!=='terrain-trace-2'||!s||!Object.hasOwn(terrains,s.mode)||!['simulation','hardware'].includes(origin)||
 (s.bankStart!==undefined&&!['legacy','surface'].includes(s.bankStart))||(s.groupSample!==undefined&&!['request','reply'].includes(s.groupSample))||
 ((s.scanMs!==undefined||s.groupSample!==undefined)&&
  !(s.scanMs===0&&s.groupSample===undefined||Number.isFinite(s.scanMs)&&s.scanMs>=(s.groupSample?1.88:3.48)&&s.scanMs<=19))||(s.varied!==undefined&&typeof s.varied!=='boolean')||(s.revision!==undefined&&!['current','before-clearance','before-range-reference','range-reference-v1','support-balance-v1','support-step-v2','bank-stance-v1','bank-stop-v1','swing-clearance-v1','edge-swing-v1','crawl-v1','terrain-auto-v1','traverse-v1','descent-v1','bank-stride-v1'].includes(s.revision))||
 ['downBias','frontBias'].some(key=>s[key]!==undefined&&!Number.isFinite(s[key]))||
 (s.shoulder!==undefined&&!['printed','metal'].includes(s.shoulder))||!Number.isInteger(s.seed)||!Number.isFinite(s.height)||s.height<(['incline','crossing'].includes(s.mode)?-25:0)||s.height>(['incline','crossing'].includes(s.mode)?25:45)||!Number.isFinite(s.mass)||s.mass<1.15||s.mass>1.6||!Number.isFinite(s.voltage)||s.voltage<10.2||s.voltage>12.6||!Array.isArray(v.frames)||(v.frames.length===0&&(origin!=='hardware'||!(v.capture_end||v.capture_warnings?.length)))||v.frames.length>9000)throw Error('Неверная конфигурация или длина записи');
 if(origin==='hardware'){
  if(v.feedback_bus!=null&&!['group','single'].includes(v.feedback_bus))throw Error('Неизвестный режим опроса');
  if(v.capture_end!=null&&typeof v.capture_end!=='string'||v.capture_warnings!=null&&(!Array.isArray(v.capture_warnings)||!v.capture_warnings.every(w=>typeof w==='string')))throw Error('Некорректная отметка завершения');
  const timed=v.frames[0]?.cycle!=null;
  for(const [i,f] of v.frames.entries()){
   if(!timed&&!f?.cycle&&!f?.servo)continue;
   const c=f?.cycle,a=f?.servo,us=n=>Number.isSafeInteger(n)&&n>=0;
   if(!timed||!a||!c||!['start_us','late_us','environment_us','feedback_us','work_us'].every(k=>us(c[k]))||
    (i===0?c.start_us!==0:c.start_us<=v.frames[i-1].cycle.start_us)||c.environment_us+c.feedback_us>c.work_us||
    !Number.isInteger(c.outcome)||c.outcome<0||c.outcome>15||!vector(a.load,12)||!vector(a.temperature_c,12)||!vector(a.voltage_v,12))throw Error('Некорректные показания ESP32 в кадре '+i);
  }
 }
 for(const [i,f] of v.frames.entries()){
  if(f?.shaft!==undefined||v.frames[0]?.shaft!==undefined){
   if(origin!=='simulation'||!v.frames[0]?.shaft||!validWork(f?.shaft,i))throw Error('Некорректная работа серв в кадре '+i);
  }
  const c=f?.command;if(!c||!vector(f.raw,11)||!vector(f.measured,12)||!Number.isFinite(f.time)||Math.abs(f.time-i*.02)>.001||
 (!!s.kneeCadence!==(f.kneeCadence!=null))||
 (f.kneeCadence&&(!Number.isFinite(f.kneeCadence.baseHz)||f.kneeCadence.baseHz<.44999||f.kneeCadence.baseHz>1.35001||
 !Number.isInteger(f.kneeCadence.legs)||f.kneeCadence.legs<0||f.kneeCadence.legs>15||(f.kneeCadence.legs&&c.requestedHz!==0)))||
 (f.padSlip!=null&&(origin!=='simulation'||!validPadSlip(f.padSlip)))||(f.support!=null&&(origin!=='simulation'||!validSupport(f.support)))||
 ![c.forward,c.side,c.yaw,c.hz].every(Number.isFinite)||typeof c.adaptive!=='boolean'||!f.out||!vector(f.out.angles,12)||!Number.isInteger(f.out.state)||!Number.isInteger(f.out.reason)||
 (origin==='simulation'&&(!vector(f.qpos,19+(['gravel','yard'].includes(s.mode)?84:0))||!vector(f.effort,12))))throw Error('Повреждён или пропущен кадр '+i);}
}
$('file').onchange=async e=>{try{const file=e.target.files[0];if(!file)return;if(file.size>65e6)throw Error('Файл больше 65 МБ');const buf=await file.arrayBuffer(),hash=globalThis.crypto?.subtle?Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',buf)),v=>v.toString(16).padStart(2,'0')).join(''):null;
 const input=JSON.parse(new TextDecoder().decode(buf)),v=input.format==='terrain-radio-1'?decodeRadioTrace(input):input;validate(v);clearSupplyCases();clearFootPair();clearShoulderPair();clearBrakePair();
 if(!v.frames.length){
  playing=false;leaveReplay();update();
  $('message').textContent='Запись ESP32 завершена до первого кадра. '+[describeCutoff(v.capture_end),v.capture_end,...(v.capture_warnings||[])].filter(Boolean).join(' · ');
  return;
 }
 beginReplay(v.frames,v.config,v.source,v.source==='hardware'?{feedback_bus:v.feedback_bus,capture_end:v.capture_end,capture_warnings:v.capture_warnings}:{});openedTraceHash=hash;replayAt(0);}catch(err){$('message').textContent=err.message;}finally{e.target.value='';}};
async function unpack(id){const b=Uint8Array.from(atob($(id).textContent),c=>c.charCodeAt(0));return new Response(new Blob([b]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();}
function animate(now){if(!live){requestAnimationFrame(animate);return;}const dt=Math.min(.08,(now-(last||now))*.001);last=now;
 if(playing&&!playback){const end=turnDemoEnd??180;debt+=dt;while(debt>=.002&&!live.fallen&&!live.cutout&&live.time<end){live.tick(command());debt-=.002;}if(live.fallen||live.cutout||live.time>=end){playing=false;turnDemoEnd=null;}}
 if(now-lastUI>75){update();lastUI=now;}else{const r=playback||live,f=playback?frames[+$('timeline').value]:live.history.at(-1);view.draw(r,source==='hardware'?null:f?.effort);}
 requestAnimationFrame(animate);}
try{const [m,w,g,old,prior,oldBalance,oldStep,bankBytes,parkBytes,shoulderBytes,armBytes]=await Promise.all(['mj','policy','cad','before','rangeOld','balanceOld','stepOld','bankStance','bankStop','shoulderCad','armStartWasm'].map(unpack));mj=await load({wasmBinary:new Uint8Array(m)});[policy,before,beforeRange,beforeBalance,beforeStep,bankPolicy,parkPolicy,startPolicy]=await Promise.all([w,old,prior,oldBalance,oldStep,bankBytes,parkBytes,armBytes].map(bytes=>WebAssembly.compile(bytes)));
 phoneLab=attachPhoneLab(await WebAssembly.compile(await unpack('radioWasm')),{
  arm(action){
   $('adaptive').value=action===14?'bank-stride':action===13?'traverse':action===12?'auto-gait':action===11?'crawl':action===2?'edge':'bank-stop';$('armStart').value='checked';$('hz').value='0';
   return restart()?live:null;
  },
  move(action){choose(phoneButtons[action]);playing=true;},
  stop(){choose(4);playing=false;debt=0;},
  save:()=>$('save').click(),canSave:()=>!!live?.history.length,
  current:r=>r===live&&!playback
 });
 stridePolicy=await WebAssembly.compile(await unpack('strideWasm'));
 descentPolicy=await WebAssembly.compile(await unpack('descentWasm'));
 traversePolicy=await WebAssembly.compile(await unpack('traverseWasm'));
 autoPolicy=await WebAssembly.compile(await unpack('autoWasm'));
 crawlPolicy=await WebAssembly.compile(await unpack('crawlWasm'));
 edgePolicy=await WebAssembly.compile(await unpack('edgeWasm'));
 swingPolicy=await WebAssembly.compile(await unpack('swingWasm'));
 view=new View($('stage'));await view.load(g);await view.loadShoulders(shoulderBytes);const legModule=await WebAssembly.compile(await unpack('legPolicy'));
 swingView=swingPanel(fixturePolicy(legModule),(record,index)=>{beginReplay(record.frames,record.config,'simulation');replayAt(index);});
 attachLegPanel(mj,legModule,g,shoulderBytes,()=>{playing=false;});
 const course=getLaunchCourse();
 if(course)$('mode').value=course.name;
 view.shoulderMotion=attachShoulderMotion(view,()=>{
  $('mode').value='flat';modeChange();
  if(!live||setupError)return false;
  choose(0);turnDemoEnd=6;playing=true;debt=0;update();return true;
 });
 modeChange(course?.height);$('compareShoulders').disabled=false;$('play').disabled=false;
 if(new URLSearchParams(location.search).get('demo')==='turn')$('turnShoulders').click();
 requestAnimationFrame(animate);}
catch(e){$('status').textContent='Ошибка запуска · '+e.message;console.error(e);}
