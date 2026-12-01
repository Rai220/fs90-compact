export const poseLabels=['Нейтраль','Отведение наружу','Возврат после отведения','Бедро вперёд','Возврат бедра','Разгибание колена','Возврат колена'];
const triple=(v,test)=>Array.isArray(v)&&v.length===3&&v.every(test);
export function inspectTeach(r){
 if(!r||r.format!=='terrain-teach-1'||!['serial','fixture'].includes(r.source)||!['FL','FR','RL','RR'].includes(r.leg)||
    !['printed','metal'].includes(r.shoulder)||!Array.isArray(r.poses)||r.poses.length>7)throw Error('Неизвестная запись ручной калибровки.');
 if(r.end!=='saved')throw Error('Сохранение калибровки не подтверждено. Записано поз: '+r.poses.length+' из 7.');
 if(r.poses.length!==7||!triple(r.zero,x=>Number.isInteger(x)&&x>=700&&x<=3395)||!triple(r.signs,x=>x===1||x===-1))
  throw Error('Неверная нейтраль или направления суставов.');
 return r.poses.map((pose,i)=>{
  if(!triple(pose,x=>Number.isInteger(x)&&x>=0&&x<=4095))throw Error('Повреждены отсчёты энкодеров.');
  return pose.map((x,j)=>{
   const delta=(x-r.zero[j])*r.signs[j],active=i%2===1&&j===Math.floor(i/2);
   if(i===0&&delta!==0||active&&(delta<92||delta>227)||!active&&Math.abs(delta)>22)throw Error('Поза '+(i+1)+' не согласуется с нейтралью и знаком сустава.');
   return delta*360/4096;
  });
 });
}
export function guideAngles(){return poseLabels.map((_,i)=>[0,1,2].map(j=>i===2*j+1?12:0));}
