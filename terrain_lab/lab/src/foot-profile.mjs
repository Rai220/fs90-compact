// Convex support profiles. Both meshes use the same angular discretization and solver settings.
export const footProfiles=['sphere','mesh-sphere','ring'];
export function padAsset(profile){
 if(!footProfiles.includes(profile))throw Error('Неизвестная форма стопы.');
 if(profile==='sphere')return '';
 const major=profile==='ring'?.0061:0,minor=profile==='ring'?.001:.007;
 const vertices=[];
 for(let band=-6;band<=6;band++){
  const angle=band*Math.PI/12,r=major+minor*Math.cos(angle),z=minor*Math.sin(angle);
  const count=r<1e-10?1:36;
  for(let k=0;k<count;k++){const phi=k*2*Math.PI/count;
   vertices.push(...[r*Math.cos(phi),r*Math.sin(phi),z].map(x=>x.toFixed(8)));
  }
 }
 return '<mesh name="pad_profile" vertex="'+vertices.join(' ')+'"/>';
}
export function padGeom(name,position,axis,profile){
 const tag='<geom name="pad_'+name+'" pos="'+position+'" ';
 return tag+(profile==='sphere'?'type="sphere" size=".007"/>':'type="mesh" mesh="pad_profile" zaxis="'+axis+'"/>');
}
