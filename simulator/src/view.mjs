import * as T from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js';
import {CameraFollow} from '../camera-follow.mjs';
import {loadColor} from './loads.mjs';
import {HOME,RAD} from './physics.mjs';
const map=(x,y,z)=>new T.Vector3(x,z,-y);
const material=(c)=>new T.MeshStandardMaterial({color:c,roughness:.91});
const standingBodyHeight=.065071;
const cameraAimHeight=.043;
const verticalFov=36;
export class View{
 constructor(host){
  this.host=host;this.renderer=new T.WebGLRenderer({antialias:true,alpha:false,powerPreference:'low-power'});
  const r=this.renderer;r.setPixelRatio(Math.min(devicePixelRatio,2));r.shadowMap.enabled=true;r.shadowMap.type=T.PCFSoftShadowMap;
  r.toneMapping=T.ACESFilmicToneMapping;r.toneMappingExposure=1.03;host.prepend(r.domElement);
  const scene=this.scene=new T.Scene();scene.background=new T.Color(0xc1c3ad);scene.fog=new T.FogExp2(0xc1c3ad,.48);
  const cam=this.cam=new T.PerspectiveCamera(verticalFov,1,.004,14);
  this.controls=new OrbitControls(cam,r.domElement);Object.assign(this.controls,{enableDamping:true,minDistance:.21,maxDistance:1.45,minPolarAngle:.08,maxPolarAngle:Math.PI*.485});
  scene.add(new T.HemisphereLight(0xfff5d8,0x586258,1.62));
  this.sun=new T.DirectionalLight(0xffefd1,2.35);this.sun.castShadow=true;this.sun.shadow.mapSize.set(2048,2048);
  Object.assign(this.sun.shadow.camera,{left:-.43,right:.43,top:.40,bottom:-.40,near:.1,far:2.1});this.sun.shadow.normalBias=.00026;scene.add(this.sun,this.sun.target);
  const plane=new T.Mesh(new T.PlaneGeometry(8,4),material(0x9b9c86));plane.rotation.x=-Math.PI/2;plane.position.y=-.0008;plane.receiveShadow=true;scene.add(plane);
  const track=new T.Mesh(new T.BoxGeometry(2.8,.009,.62),material(0xbab395));track.position.set(.65,-.0045,0);track.receiveShadow=true;scene.add(track);
  const grid=[];
  for(let x=-.7;x<=2.01;x+=.05)grid.push(x,.00011,-.31,x,.00011,.31);
  for(let z=-.30;z<=.301;z+=.05)grid.push(-.75,.00011,z,2.05,.00011,z);
  const lines=new T.BufferGeometry();lines.setAttribute('position',new T.Float32BufferAttribute(grid,3));
  scene.add(new T.LineSegments(lines,new T.LineBasicMaterial({color:0x595e4a,transparent:true,opacity:.19})));
  this.courseGroup=new T.Group();scene.add(this.courseGroup);
  this.root=new T.Group();scene.add(this.root);this.hips=[];this.knees=[];
  this.mark=new T.Group();scene.add(this.mark);
  this.points=Array.from({length:4},()=>{const o=new T.Mesh(new T.RingGeometry(.008,.0096,34),new T.MeshBasicMaterial({color:0xc4ff71,side:T.DoubleSide,depthTest:false,transparent:true,opacity:.9}));o.rotation.x=-Math.PI/2;o.renderOrder=5;this.mark.add(o);return o;});
  this.follow=new T.Vector3();
  this.cameraFollow=new CameraFollow({radius:.018,heightBand:.008,snapDistance:.25});
  this.followCameraInput=host.ownerDocument.getElementById('followCamera');
  this.followCameraInput.addEventListener('change',()=>{
   if(this.followCameraInput.checked)this.centerCamera();
  });
  this.camera('orbit');
  new ResizeObserver(()=>this.resize()).observe(host);this.resize();
 }
 resize(){
  const w=this.host.clientWidth,h=this.host.clientHeight;
  if(!w||!h)return;
  this.renderer.setSize(w,h,false);
  this.cam.aspect=w/h;
  // Preserve enough horizontal field of view on narrow stages without moving the camera or changing its orbit distance.
  const fieldScale=Math.max(1,1.25/this.cam.aspect);
  this.cam.fov=T.MathUtils.radToDeg(2*Math.atan(fieldScale*Math.tan(T.MathUtils.degToRad(verticalFov/2))));
  this.cam.updateProjectionMatrix();
 }
 camera(mode){
  const offset=mode==='side'?new T.Vector3(.006,.075,.35):mode==='top'?new T.Vector3(.01,.44,.012):new T.Vector3(.186,.15,.264);
  this.centerCamera(offset);
 }
 centerCamera(offset=this.cam.position.clone().sub(this.controls.target)){
  this.controls.target.copy(this.follow);this.controls.target.y+=cameraAimHeight;
  this.cam.position.copy(this.controls.target).add(offset);this.controls.update();
 }
 async load(buffer){
  const gltf=await new GLTFLoader().parseAsync(buffer,'');
  const bodyH=standingBodyHeight,positions=new Map();
  const makeGroup=(parent,p)=>{const g=new T.Group();g.position.copy(p);parent.add(g);return g;};
  const zero=map(0,0,bodyH);
  for(let i=0;i<4;i++){
   const a=i<2?1:-1,s=i%2?-1:1;
   const hp=map(a*.042,s*.0422,.011),kp=map(.04*Math.sin(-20*a*RAD),s*.0182,-.04*Math.cos(20*RAD));
   const h=makeGroup(this.root,hp),k=makeGroup(h,kp);
   this.hips.push(h);this.knees.push(k);positions.set(h,hp.clone().add(zero));positions.set(k,kp.clone().add(hp).add(zero));
  }
  this.cables=[];this.servos=[];this.servoEdges=[];
  const meshes=[];gltf.scene.traverse(o=>{if(o.isMesh)meshes.push(o);});
  for(const mesh of meshes){
   const match=/^(-?1)_(-?1)_(.+)$/.exec(mesh.name);let parent=this.root;
   if(match){
    const i=(+match[1]===1?0:2)+(+match[2]===1?0:1), part=match[3];
    if(['shin','knee_horn','knee_ties','knee_center'].includes(part)) parent=this.knees[i];
    else if(['thigh','knee_servo','knee_spindle','knee_mount_screws','hip_horn','hip_ties','hip_center'].includes(part))parent=this.hips[i];
    if(part==='leg_lead'){
     mesh.geometry=mesh.geometry.clone();
     this.cables.push({i,attr:mesh.geometry.attributes.position,rest:mesh.geometry.attributes.position.array.slice(),pivot:positions.get(this.hips[i])});
    }
   }
   parent.add(mesh);mesh.position.copy(positions.get(parent)||zero).multiplyScalar(-1);
   mesh.castShadow=true;mesh.receiveShadow=true;
   if(mesh.material){
    const m=mesh.material=mesh.material.clone();m.roughness=.74;m.metalness=.05;
    const part=match?match[3]:mesh.name;
    const tint=/^(body|thigh|shin|battery_tray)$/.test(part)?0xdf9d47:
      /servo$/.test(part)?0x385875:/pcb|antenna/.test(part)?0x317266:
      /ties|band|regulator|power_pack|faces/.test(part)?0x3c4441:null;
    if(match&&['hip_servo','knee_servo'].includes(part)){
     const leg=(+match[1]===1?0:2)+(+match[2]===1?0:1);
     const index=2*leg+(part==='knee_servo'?1:0);
     this.servos[index]=m;
     const edge=new T.LineSegments(new T.EdgesGeometry(mesh.geometry,35),new T.LineBasicMaterial({color:0xf1f6df}));
     edge.visible=false;mesh.add(edge);this.servoEdges[index]=edge;
    }
    if(tint!==null){m.vertexColors=false;m.color.setHex(tint);}
   }
  }
 }
 updateCourse(shapes,mode){
  for(const child of [...this.courseGroup.children]){child.geometry.dispose();child.material.dispose();this.courseGroup.remove(child);}
  shapes.forEach((s,i)=>{
   const stone=s.type==='ellipsoid',geo=stone?new T.IcosahedronGeometry(1,2):new T.BoxGeometry(2,2,2);
   const m=material(stone?[0x797d6a,0x8d907c,0x8b826f,0x6c7569][i%4]:(s.color??0xb7ab8d));m.flatShading=stone;
   const mesh=new T.Mesh(geo,m);mesh.position.copy(map(...s.pos));mesh.scale.set(s.size[0],s.size[2],s.size[1]);
   mesh.rotation.z=-(s.pitch||0)*RAD;mesh.rotation.y=(s.yaw||0)*RAD;mesh.castShadow=true;mesh.receiveShadow=true;this.courseGroup.add(mesh);
  });
  if(mode==='home'||mode==='yard'){
   const surface=shapes.at(-1);
   const height=mode==='home'?surface.pos[2]+surface.size[2]:(.40-.305)*Math.tan(6*RAD);
   const points=[map(.40,-.30,height+.0006),map(.40,.30,height+.0006)];
   const line=new T.Line(new T.BufferGeometry().setFromPoints(points),new T.LineBasicMaterial({color:0x365a48}));
   this.courseGroup.add(line);
  }
 }
 draw(run,markers,selected){
  const q=run.data.qpos;
  this.servos.forEach((m,j)=>{
   m.color.set(loadColor(run.joints[j]));this.servoEdges[j].visible=j===selected;
  });
  this.root.position.copy(map(q[0],q[1],q[2]));this.root.quaternion.set(q[4],q[6],-q[5],q[3]);
  for(let i=0;i<4;i++){
   this.hips[i].rotation.z=q[7+2*i]-HOME[2*i]*RAD;this.knees[i].rotation.z=q[8+2*i]-HOME[2*i+1]*RAD;
   const foot=run.data.site_xpos.subarray(3*i,3*i+3);this.points[i].position.copy(map(...foot));this.points[i].position.y-=.003;
   this.points[i].visible=markers&&run.data.sensordata[i]>.03;
  }
  for(const cable of this.cables){
   const {attr,rest,pivot,i}=cable,d=this.hips[i].rotation.z;
   for(let v=0;v<rest.length;v+=3){
    const weight=T.MathUtils.clamp((pivot.y-rest[v+1]-.003)/.023,0,1),a=d*weight;
    const x=rest[v]-pivot.x,y=rest[v+1]-pivot.y;
    attr.array[v]=pivot.x+x*Math.cos(a)-y*Math.sin(a);attr.array[v+1]=pivot.y+x*Math.sin(a)+y*Math.cos(a);
   }attr.needsUpdate=true;
  }
  const {x,y,z}=this.root.position;
  const groundY=y-standingBodyHeight,now=performance.now()/1000;
  let delta;
  if(run!==this.trackedRun){
   this.trackedRun=run;
   this.cameraFollow.reset(x,groundY,z,now);
   delta=new T.Vector3(x,groundY,z).sub(this.follow);
  }else{
   delta=this.cameraFollow.update(x,groundY,z,now);
  }
  this.follow.add(delta);
  if(this.followCameraInput.checked){this.cam.position.add(delta);this.controls.target.add(delta);}
  this.sun.position.set(this.follow.x+.35,.80+this.follow.y,this.follow.z+.32);this.sun.target.position.copy(this.follow);
  this.controls.update();this.renderer.render(this.scene,this.cam);
 }
}
