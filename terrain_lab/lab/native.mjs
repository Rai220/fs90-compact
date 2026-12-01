// Native replay of exactly the policy deployed on the ESP32. One instance per loaded library.
import koffi from 'koffi';
export function nativePolicy(file){
 const lib=koffi.load(file),fn=(name,result,args=[])=>lib.func(name,result,args);
 const p={reset:fn('reset','void'),measured:fn('measured','void',['int','float']),
 sensors:fn('sensors','void',[...Array(10).fill('float'),'int',...Array(4).fill('float'),'int']),
 target:fn('target','float',['int']),tilt:fn('tilt','float',['int'])};
 for(const key of ['state','reason','attempts','valid','referenceReady','groundReady'])p[key]=fn(key,'int');
 for(const key of ['phase','relief','speed','clearance','stepHeight','floorLevel','localRise','groundGrade','courseError'])p[key]=fn(key,'float');
 return ()=>{p.reset();return p;};
}
