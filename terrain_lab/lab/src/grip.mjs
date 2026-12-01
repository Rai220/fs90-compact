// A horizontal, steady pull measures the sliding force divided by the normal load.
export const materials={
 tile:'Плитка и основной пол', rug:'Ковёр', slick:'Гладкая полоса', sill:'Порог', seam:'Стыки пола',
 base:'Ровное основание двора', soil:'Поверхность грунта', stone:'Камни', slope:'Настил косогора'
};
export function materialOf(name,mode){
 if(name==='floor')return ['gravel','yard'].includes(mode)?'base':'tile';
 if(name==='carpet')return 'rug';
 if(name.startsWith('seam'))return 'seam';
 if(name.startsWith('soil'))return 'soil';
 if(name.startsWith('rock')||name.startsWith('loose'))return 'stone';
 return name;
}

export function measureGrip(sample){
 if(!sample||!Object.hasOwn(materials,sample.material)||!['manual','example'].includes(sample.source)||
    !Number.isFinite(sample.normal_g)||sample.normal_g<=0||sample.normal_g>10000||
    typeof sample.note!=='string'||sample.note.length>120||!Array.isArray(sample.pull_gf)||
    sample.pull_gf.length<3||sample.pull_gf.length>12)throw Error('Нужны покрытие, нагрузка и от 3 до 12 замеров силы.');
 const ratios=sample.pull_gf.map(v=>{
  if(!Number.isFinite(v)||v<=0||v>10000)throw Error('Укажите положительные показания силы в грамм-силах.');
  const mu=v/sample.normal_g;
  if(mu>3)throw Error('Отношение силы к нагрузке превышает диапазон модели (3). Проверьте единицы.');
  return mu;
 }).sort((a,b)=>a-b);
 const m=Math.floor(ratios.length/2);
 return {min:ratios[0],median:ratios.length%2?ratios[m]:(ratios[m-1]+ratios[m])/2,max:ratios.at(-1)};
}
export function gripValues(profile){
 if(profile?.format!=='terrain-grip-1'||(profile.cone!==undefined&&!['elliptic','pyramidal'].includes(profile.cone))||!Array.isArray(profile.samples)||profile.samples.length<1||
    profile.samples.length>Object.keys(materials).length)throw Error('Неверный формат замеров сцепления.');
 const values=new Map();
 for(const sample of profile.samples){
  const stats=measureGrip(sample);
  if(values.has(sample.material))throw Error('Покрытие указано дважды.');
  values.set(sample.material,stats.median);
 }
 return values;
}
export function applyGrip(xml,shapes,mode,profile,reference=false){
 const values=gripValues(profile);
 const outdoor=['yard','gravel'].includes(mode),surfaces=[{name:'floor',mu:outdoor?.60:.65},...shapes];
 const pairs=[];
 for(const {name,mu} of surfaces){
  const material=materialOf(name,mode);
  if(!values.has(material))continue;
  const slide=reference?mu:values.get(material);
  for(const leg of ['fl','fr','rl','rr']){
   // Match the current dynamic pair's normal solver, contact dimension and margins.
   pairs.push('<pair geom1="pad_'+leg+'" geom2="'+name+'" condim="3" solref=".009 1" solimp=".92 .98 .001 .5 2" friction="'+slide+' '+slide+' .004 .00015 .00015"/>');
  }
 }
 if(!pairs.length)return xml;
 if(profile.cone==='elliptic')xml=xml.replace('<option ','<option cone="elliptic" ');
 return xml.replace('</worldbody>','</worldbody><contact>'+pairs.join('')+'</contact>');
}
