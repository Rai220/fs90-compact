const actions=[
 ['forwardLeft',1,1,'↖','Вперёд-влево'],['1',1,0,'↑','Вперёд'],['forwardRight',1,-1,'↗','Вперёд-вправо'],
 ['left',0,1,'↶','Разворот влево'],['0',0,0,'■','Стойка'],['right',0,-1,'↷','Разворот вправо'],
 ['backLeft',-1,1,'↙','Назад, нос влево'],['-1',-1,0,'↓','Назад'],['backRight',-1,-1,'↘','Назад, нос вправо']
];
const motionKeys=new Set(['KeyW','ArrowUp','KeyS','ArrowDown','KeyA','ArrowLeft','KeyD','ArrowRight']);
export function setupMotion(select,pad,onDrive){
 const held=new Set(),buttons=new Map();
 const active=(one,two)=>Number(held.has(one)||held.has(two));
 select.replaceChildren();
 for(const [id,, ,icon,name] of actions){
  select.add(new Option(name,id));
  const button=document.createElement('button');button.type='button';button.dataset.motion=id;
  button.setAttribute('aria-label',name);button.title=name;
  const symbol=document.createElement('span');symbol.textContent=icon;symbol.setAttribute('aria-hidden','true');
  button.append(symbol);buttons.set(id,button);pad.append(button);
  button.onclick=()=>{held.clear();choose(id);onDrive();};
 }
 function choose(id){
  select.value=id;
  for(const [value,btn] of buttons)btn.setAttribute('aria-pressed',String(value===id));
 }
 function stopKeys(){
  if(held.size){held.clear();choose('0');}
 }
 function applyKeys(){
  const forward=active('KeyW','ArrowUp')-active('KeyS','ArrowDown');
  const turn=active('KeyA','ArrowLeft')-active('KeyD','ArrowRight');
  const match=actions.find(([,f,s])=>f===forward&&s===turn);
  choose(match[0]);
 }
 select.onchange=()=>{held.clear();choose(select.value);};
 document.addEventListener('keydown',e=>{
  if(!motionKeys.has(e.code)||e.altKey||e.ctrlKey||e.metaKey||e.target.isContentEditable||
      e.target.closest?.('input,select,textarea'))return;
  e.preventDefault();
  if(e.repeat||held.has(e.code))return;
  held.add(e.code);applyKeys();onDrive();
 });
 document.addEventListener('keyup',e=>{
  if(held.delete(e.code)){e.preventDefault();applyKeys();}
 });
 choose('1');
 return {
  command(){const [,forward,turn]=actions.find(([id])=>id===select.value);return [forward,turn];},
  stopKeys,
  stand(){held.clear();choose('0');}
 };
}
