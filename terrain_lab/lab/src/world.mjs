import {crossingShape,crossingAsset,crossingSurface} from './crossing.mjs';
import {padAsset,padGeom} from './foot-profile.mjs';
import geometry from './geometry.json' with {type:'json'};
import inertia from './inertia.json' with {type:'json'};
import printedShoulders from './shoulder-inertia.json' with {type:'json'};
import shoulderHulls from './shoulder-hulls.json' with {type:'json'};
export {geometry,inertia};
export const nominalMass=shoulder=>shoulder==='printed'?printedShoulders.estimated_full_kg:inertia.estimate_kg;
export const legs=['fl','fr','rl','rr'];
export const terrains={
 home:'Квартира · весь маршрут', yard:'Двор · весь маршрут', flat:'Плитка', indoor:'Комната · ковёр и порог', step:'Порожек', incline:'Косогор', crossing:'Пол → косогор → пол',
 gravel:'Двор · грунт и гравий', slick:'Гладкая полоса'
};
export function random(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};}
export function course(mode,seed,height,varied=false){
 const shapes=[],rng=random(seed);
 const add=(name,pos,size,mu,color,options={})=>shapes.push({name,pos,size,mu,color,type:'box',...options});
 const h=height/1000;
 if(mode==='crossing')return [crossingShape(height,varied?.50+.28*rng():.68)];
 if(mode==='home'){
  add('rug',[.21,0,.0025],[.10,.39,.0025],.9,0x828065);
  add('slick',[.54,0,.0006],[.13,.40,.0006],.08,0x9cadae);
  for(let k=0;k<3;k++)add('seam'+k,[.77+k*.04,0,.0015+k*.0005],[.012,.38,.0015+k*.0005],.68,0xa99e84);
  add('sill',[1.04,0,h/2],[.055,.38,h/2],.62,0xa58256);
 }
 if(mode==='yard'){
  // Raised bank with a continuous approach and departure wedge (wedges approximated by ellipsoids).
  for(let j=0;j<17;j++)for(let k=-5;k<=5;k++){
   const rad=h*(.25+.7*rng()),y=k*.056+.016*(rng()-.5);
   const bank=.035*(.5+y/.65)*Math.sin(Math.PI*j/16);
   add('soil'+j+'_'+(k+5),[.20+j*.052,y,-.020],[.070,.064,.020+bank+rad],.58+.20*rng(),0x968e73,{type:'ellipsoid'});
  }
 }
 if(mode==='step'||mode==='indoor'){
  if(mode==='indoor')add('carpet',[.21,0,.0025],[.12,.35,.0025],.90,0x828065);
  add('sill',[.43,0,h/2],[.055,.35,h/2],.62,0xa58256);
 }
 if(mode==='slick')add('slick',[.54,0,.0005],[.31,.36,.0005],.08,0x9cadae);
 if(mode==='incline'){
  // Keep the low edge flush with the floor on both left- and right-hand banks.
  const angle=height*Math.PI/180;
  add('slope',[.65,0,.35*Math.abs(Math.sin(angle))-.009*Math.cos(angle)],[1.10,.35,.009],varied ? .50+.28*rng() : .70,0x9f976f,{roll:height});
 }
 if(mode==='gravel'||mode==='yard'){
  if(mode==='gravel')for(let j=0;j<17;j++)for(let k=-4;k<=4;k++){
   const r=h*(.45+.55*rng()),sx=.015+.022*rng(),sy=.010+.016*rng();
   add('rock'+j+'_'+(k+4),[.22+j*.058+.015*(rng()-.5),k*.055+.025*(rng()-.5),-.17*r],[sx,sy,1.17*r],
     .62+.20*rng(),[0x888571,0x948b78,0x73776b][j%3],{type:'ellipsoid',yaw:Math.round(rng()*180)});
  }
  // Mobile gravel receives gravity and interacts with both the ground and other stones.
  for(let j=0;j<12;j++){
   const r=.006+rng()*.006;
   add('loose'+j,[.30+rng()*.60,(rng()-.5)*.38,h+r],[r*1.3,r*.9,r],
     .55,0x786c59,{type:'ellipsoid',loose:true,mass:2600*4*Math.PI/3*r**3*1.17});
  }
 }
 if(varied&&(mode==='home'||mode==='yard')){
  // Same seed reproduces the material and dimensions, independent of virtual sensor noise.
  const material=random((Math.imul(seed,2654435761)^0x51de)>>>0);
  const between=(lo,hi)=>lo+(hi-lo)*material();
  if(mode==='home'){
   const rug=shapes.find(s=>s.name==='rug'),slick=shapes.find(s=>s.name==='slick'),sill=shapes.find(s=>s.name==='sill');
   rug.size[0]=between(.075,.12);rug.pos[2]=rug.size[2]=between(.0015,.004);rug.mu=between(.65,1);
   slick.pos[0]=between(.50,.56);slick.size[0]=between(.085,.15);slick.mu=between(.05,.16);
   sill.pos[0]=between(1.00,1.10);sill.size[0]=between(.035,.075);sill.mu=between(.50,.80);
  }else{
   const grip=between(.78,1.13),relief=between(.80,1.25);
   for(const s of shapes){
    s.mu*=grip;
    if(s.name.startsWith('soil'))s.size[2]=.020+(s.size[2]-.020)*relief;
   }
  }
 }
 return shapes;
}
const xyz=a=>a.map(v=>Number(v.toFixed(7))).join(' ');
export function terrainGeom(s){
 if(s.type==='hfield')return crossingSurface(s);
 const attrs='name="'+s.name+'" type="'+s.type+'" size="'+xyz(s.size)+'" euler="'+[s.roll||0,0,s.yaw||0].join(' ')+'" contype="'+(s.loose?4:1)+'" conaffinity="'+(s.loose?7:6)+'" group="0" priority="1" friction="'+s.mu+' .004 .00015"';
 return s.loose?'<body name="b_'+s.name+'" pos="'+xyz(s.pos)+'"><freejoint/><geom '+attrs+' mass="'+s.mass+'"/></body>':'<geom '+attrs+' pos="'+xyz(s.pos)+'"/>';
}
export function modelXML(mode,shapes,mass,referenceFrame,bankStart,shoulder,footProfile='sphere'){
 if(shoulder!==undefined&&!['printed','metal'].includes(shoulder))throw Error('Неизвестная конструкция плеча');
 if(shoulder&&referenceFrame)throw Error('Архивная рама использует свою сборку плеч');
 mass??=shoulder?nominalMass(shoulder):1.33;
 const hulls=shoulder?shoulderHulls[shoulder]:null;
 const joints=[],motors=[],touch=[];
 const foot=padAsset(footProfile);
 const shells=hulls?Object.entries(hulls).map(([name,points])=>
  '<mesh name="shell_'+name+'" vertex="'+points.map(p=>p.join(' ')).join(' ')+'"/>').join(''):'';
 const field=shapes.find(s=>s.type==='hfield');
 const assets=foot||shells||field?'<asset>'+shells+foot+(field?crossingAsset(field):'')+'</asset>':'';
 const inertial=name=>{
  const parts=referenceFrame?.inertia??inertia;
  const b=(shoulder==='printed'&&printedShoulders.bodies[name])||parts.bodies[name];
  const m=b.mass_kg+(name==='chassis'?mass-(shoulder?nominalMass(shoulder):parts.estimate_kg):0);
  // Payload variation is central ballast. Its local distribution follows the chassis inertia per unit mass.
  return '<inertial pos="'+xyz(b.com_m)+'" mass="'+m.toFixed(7)+'" fullinertia="'+b.inertia.map(v=>(v*m/b.mass_kg).toPrecision(9)).join(' ')+'"/>';
 };
 for(const [i,name] of legs.entries()){
  const l=geometry.legs[i],s=i%2?-1:1;
  const bodies=['roll','hip','knee'],axes=[[s,0,0],l.axis,l.axis],lim=[[-15,25],[-35,50],[-44,38]];
  const link=bodies.map((b,j)=>{
   const id=name+'_'+b;motors.push('<position name="m_'+id+'" joint="j_'+id+'" kp="15" kv=".29" forcerange="-.70 .70"/>');
   return '<body name="'+id+'" pos="'+xyz(l[b])+'"><joint name="j_'+id+'" axis="'+xyz(axes[j])+'" range="'+lim[j].join(' ')+'"/>';
  });
  joints.push(link[0]+inertial(name+'_roll')+
   (hulls?'<geom name="shoulder_'+name+'" type="mesh" mesh="shell_'+name+'_roll"/>':'')+
   '<geom type="box" size=".018 .022 .014" pos="0 '+s*.014+' 0"/>'+link[1]+
   inertial(name+'_hip')+
   '<geom type="capsule" fromto="0 0 0 '+xyz(l.knee)+'" size=".010"/>'+
   '<geom type="box" size=".019 .015 .018" pos=".047 0 -.067"/>'+
   (referenceFrame?'':l.thigh_boxes.map(b=>'<geom type="box" pos="'+xyz(b.pos)+'" size="'+xyz(b.size)+'" xyaxes="'+xyz(b.xaxis)+' '+xyz(b.yaxis)+'"/>').join(''))+link[2]+
   inertial(name+'_knee')+
   '<geom type="capsule" fromto="0 0 0 '+xyz(l.toe.map(x=>x*.85))+'" size=".008"/>'+
   padGeom(name,xyz(l.toe),xyz(l.axis),footProfile)+
   '<site name="tip_'+name+'" pos="'+xyz(l.toe)+'" size=".009"/>'+
   '</body></body></body>');
  touch.push('<touch site="tip_'+name+'"/>');
 }
 const slope=shapes.find(s=>s.name==='slope'&&s.type==='box');
 // Chassis and feet rotate with the bank. Vertical height projects onto its normal by cos(roll).
 const levelZ=geometry.reference_body_height_m+.001;
 const z=slope&&bankStart==='surface'?slope.pos[2]+(slope.size[2]+levelZ)/Math.cos(slope.roll*Math.PI/180):
  levelZ+(slope?slope.pos[2]+.009:0);
 return '<mujoco model="Terrain quadruped"><compiler angle="degree"/><option timestep=".002" gravity="0 0 -9.81" integrator="implicitfast" iterations="45"/>'+
 '<default><joint damping=".018" armature=".00024"/><geom contype="2" conaffinity="5" group="1" condim="3" friction=".65 .004 .00015" solref=".009 1" solimp=".92 .98 .001"/></default>'+
 assets+'<worldbody><geom name="floor" type="plane" size="4 2 .1" group="0" priority="1" contype="1" conaffinity="6" friction="'+((mode==='gravel'||mode==='yard')?.60:.65)+' .004 .00015"/>'+
 '<body name="chassis" pos="0 0 '+z+'" euler="'+(slope?slope.roll:0)+' 0 0"><freejoint/>'+
 inertial('chassis')+
 // Bounding solids for the two rails, transoms, decks and passive-horn caps, relative to the four shoulder axes.
 (referenceFrame?.collision??[-1,1].map(s=>'<geom type="box" pos="0 '+s*.030+' 0" size=".106458 .002 .01851"/>'+
  '<geom type="box" pos="'+s*.103458+' 0 0" size=".003 .032 .01851"/>'+
  '<geom type="box" pos="'+s*.146808+' 0 0" size=".00310 .02855 .01255"/>'+
  '<geom type="box" pos="0 0 '+s*.02031+'" size=".108 .027 .0018"/>').join(''))+
 '<geom type="box" pos="-.055 0 .034" size=".030 .015 .012"/><geom type="box" pos=".025 0 .038" size=".032 .020 .008"/>'+
 '<geom type="capsule" fromto=".095 0 .025 .154 0 .041" size=".008"/>'+
 '<site name="imu" size=".001"/><site name="down" pos="'+xyz(geometry.sensor_xyz_m.down)+'" zaxis="0 0 -1" size=".001"/>'+
 '<site name="front" pos="'+xyz(geometry.sensor_xyz_m.front)+'" zaxis=".5735764 0 -.8191520" size=".001"/>'+
 '<site name="flow_cam" pos="-.030 0 -.0305" size=".001"/><site name="flow_depth" pos="-.030 0 -.0305" zaxis="0 0 -1" size=".001"/>'+
 joints.join('')+'</body>'+shapes.map(terrainGeom).join('')+'</worldbody><actuator>'+motors.join('')+'</actuator>'+
 '<sensor>'+touch.join('')+'<gyro site="imu"/><accelerometer site="imu"/><rangefinder site="down"/><rangefinder site="front"/><velocimeter site="flow_cam"/><rangefinder site="flow_depth"/></sensor></mujoco>';
}
