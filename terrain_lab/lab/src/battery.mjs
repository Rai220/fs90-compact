import cad from '../../checks/cad_inertia.json' with {type:'json'};
import fit from '../../checks/battery_fit.json' with {type:'json'};
import reference from './inertia.json' with {type:'json'};
import {MeteredRun} from './power-run.mjs';

export const deckMassChange=cad.estimate_kg-reference.estimate_kg;
export const validPack=g=>Number.isFinite(g)&&g>=60&&g<=100;
const assembly=cad.bodies.chassis,packCentre=fit.nominal_pack_center_chassis_m;

// The original 80 g pack is already in the chassis. Add the mass difference at its own
// centre. Other payload selections retain the original model's distributed chassis ballast.
export function fittedChassis(totalKg,grams){
 if(!validPack(grams)||!Number.isFinite(totalKg)||totalKg<=0)throw Error('Масса Tattu должна быть от 60 до 100 г.');
 const dm=(grams-80)/1000,base=totalKg-dm;
 const delta=packCentre.map((v,i)=>v-assembly.com_m[i]);
 const centre=assembly.com_m.map((v,i)=>v+delta[i]*dm/totalKg);
 const [x,y,z]=delta,shift=[y*y+z*z,x*x+z*z,x*x+y*y,-x*y,-x*z,-y*z];
 const [l,w,h]=[.060,.030,.023],box=[w*w+h*h,l*l+h*h,l*l+w*w,0,0,0];
 const inertia=assembly.inertia.map((v,i)=>v*base/assembly.mass_kg+dm*box[i]/12+shift[i]*base*dm/totalKg);
 return {centre,inertia};
}

// Only model construction is scoped to this run. Multiple robots may share the same
// MuJoCo WASM instance at different battery weights, including during replay analysis.
export function batteryEngine(mj,config){
 if(config.packGrams===undefined)return mj;
 if(!['metal','printed'].includes(config.shoulder)||!validPack(config.packGrams))throw Error('Проверьте сборку и массу аккумулятора.');
 const header=/(<body name="chassis"[^>]*><freejoint\/><inertial )pos="[^"]+" mass="([^"]+)" fullinertia="[^"]+"/;
 return Object.create(mj,{MjModel:{value:{from_xml_string(xml){
  const match=header.exec(xml);
  if(!match)throw Error('В модели не найдена инерция корпуса.');
  const {centre,inertia}=fittedChassis(Number(match[2]),config.packGrams);
  return mj.MjModel.from_xml_string(xml.replace(header,()=>match[1]+'pos="'+centre.join(' ')+'" mass="'+match[2]+'" fullinertia="'+inertia.join(' ')+'"'));
 }}}});
}

export class BatteryRun extends MeteredRun{
 constructor(mj,wasm,config){
  super(batteryEngine(mj,config),wasm,config);
 }
}
