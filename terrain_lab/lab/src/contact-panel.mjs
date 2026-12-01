import * as T from 'three';
import {inspectContactWindow} from './contact-probe.mjs';

const fmt=(value,d=2)=>value.toFixed(d).replace('.',',');
const names={fl:'передняя левая',fr:'передняя правая',rl:'задняя левая',rr:'задняя правая'};
function nameOf(name){
 const [part,id]=name.split('_');
 if(part==='pad')return 'стопа '+names[id];
 if(names[part])return ({knee:'голень',hip:'бедро',roll:'плечо'}[id]||id)+' · '+names[part];
 const tile=name.match(/^soil(\d+)_(\d+)$/);
 if(tile)return 'грунт '+tile[1]+'·'+tile[2];
 return name==='floor'?'основание':name==='sill'?'порог':name;
}

function contactArrows(world){
 const group=new T.Group(),pool=[];world.add(group);
 let previous;
 return sample=>{
  if(previous===sample)return;previous=sample;group.visible=!!sample;
  if(!sample)return;
  pool.forEach(v=>{v.arrow.visible=false;v.arm.visible=false;});
  sample.contacts.forEach((c,i)=>{
   if(!pool[i]){
    const arrow=new T.ArrowHelper(new T.Vector3(0,0,1),new T.Vector3(),.1,0x006ead);
    const geom=new T.BufferGeometry().setAttribute('position',new T.Float32BufferAttribute(new Float32Array(6),3));
    const arm=new T.Line(geom,new T.LineBasicMaterial({color:0xc54a12,depthTest:false}));
    arrow.line.material.depthTest=false;arrow.cone.material.depthTest=false;
    arm.renderOrder=10;arrow.line.renderOrder=11;arrow.cone.renderOrder=11;
    group.add(arrow,arm);pool.push({arrow,arm});
   }
   const {arrow,arm}=pool[i],len=Math.min(.12,c.force_norm_n*.006);
   arrow.visible=arm.visible=true;arrow.position.fromArray(c.point_m);
   arrow.setDirection(new T.Vector3(...c.force_n).normalize());arrow.setLength(len,Math.min(.011,len*.35),Math.min(.006,len*.20));
   arm.geometry.attributes.position.array.set([...sample.pivot_m,...c.point_m]);arm.geometry.attributes.position.needsUpdate=true;
   arm.geometry.computeBoundingSphere();
  });
 };
}

export function attachContactPanel(getContext,freeze){
 const el=id=>document.getElementById(id),button=el('inspectContact'),status=el('contactStatus'),body=el('contactTable').tBodies[0];
 let renderer=null,lastList=null,lastJoint=-1,wasHardware=false,lastSample,rows=[],version=0,busy=false,pendingIndex=-1,failed=false;
 function update(){
  const ctx=getContext();if(!ctx)return;
  renderer??=contactArrows(ctx.world);
  if(lastList!==ctx.frames||lastJoint!==ctx.joint||wasHardware!==ctx.hardware||(busy&&ctx.index!==pendingIndex)){
   ++version;busy=false;failed=false;rows=[];lastList=ctx.frames;lastJoint=ctx.joint;wasHardware=ctx.hardware;lastSample=undefined;
   status.textContent='';el('contactDetail').hidden=true;renderer(null);
  }
  el('contactPanel').hidden=ctx.hardware;
  button.disabled=busy||!ctx.frames.length;
  const row=rows.find(x=>x.frame===ctx.index);
  if(row===lastSample)return;
  lastSample=row;renderer(row??null);el('contactDetail').hidden=!row;
  if(!row){if(!busy&&!failed)status.textContent='';return;}
  status.textContent='Кадр '+row.frame+' · '+fmt(row.time)+' с. Окно разбора '+fmt(rows[0].time)+'–'+fmt(rows.at(-1).time)+' с.';
  el('contactSummary').textContent='Привод '+fmt(row.motor_nm,3)+' Н·м · предел в эту сторону '+fmt(Math.abs(row.motor_range_nm[row.motor_nm<0?0:1]),3)+
   ' Н·м. Сумма моментов контактов '+fmt(row.contact_nm,3)+' Н·м. До ближайшей границы угла модели '+fmt(row.limit_margin_deg,1)+'°.';
  body.replaceChildren();
  for(const c of row.contacts){
   const tr=body.insertRow();
   for(const value of [nameOf(c.part)+' / '+nameOf(c.surface),fmt(c.force_norm_n),fmt(c.lever_mm,1),fmt(c.moment_nm,3)])tr.insertCell().textContent=value;
  }
  if(!row.contacts.length){const td=body.insertRow().insertCell();td.colSpan=4;td.textContent='В этом кадре внешних касаний у выбранного звена и его дочерних звеньев нет.';}
 }
 button.onclick=async()=>{
  freeze();update();const ctx=getContext();
  if(!ctx||ctx.hardware||!ctx.frames.length)return;
  const ticket=++version;busy=true;pendingIndex=ctx.index;failed=false;button.disabled=true;
  try{
   const result=await inspectContactWindow(ctx.mj,ctx.wasm,ctx.config,ctx.frames,ctx.joint,ctx.index,async(i,end)=>{
    if(ticket!==version)throw Error('Заезд изменён.');
    status.textContent='Повтор физики · кадр '+i+' из '+end;
    await new Promise(ok=>setTimeout(ok,0));
   });
   if(ticket===version){rows=result;lastSample=undefined;}
  }catch(e){if(ticket===version){rows=[];lastSample=undefined;renderer(null);el('contactDetail').hidden=true;failed=true;status.textContent=e.message;}}
  finally{if(ticket===version){busy=false;update();}}
 };
 return update;
}
