import {crossingMesh} from './crossing.mjs';
import * as T from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
import {GLTFLoader} from 'three/examples/jsm/loaders/GLTFLoader.js';
import {CameraFollow} from '../../../simulator/camera-follow.mjs';
export class View {
 constructor(host){
  this.renderer=new T.WebGLRenderer({antialias:true,powerPreference:'low-power'});
  const r=this.renderer;r.shadowMap.enabled=true;r.shadowMap.type=T.PCFSoftShadowMap;r.setPixelRatio(Math.min(devicePixelRatio,1.65));host.append(r.domElement);
  this.scene=new T.Scene();this.scene.background=new T.Color(0xd5daca);this.scene.fog=new T.FogExp2(0xd5daca,.20);
  this.camera=new T.PerspectiveCamera(35,1,.01,15);this.controls=new OrbitControls(this.camera,r.domElement);
  Object.assign(this.controls,{minDistance:.29,maxDistance:2.7,maxPolarAngle:1.53,enableDamping:true});
  this.controls.target.set(0,.115,0);this.camera.position.set(.51,.35,.57);
  this.follow=new CameraFollow();
  this.followEnabled=true;
  this.scene.add(new T.HemisphereLight(0xfff9e2,0x68716a,2.0));
  const sun=this.sun=new T.DirectionalLight(0xffebd0,2.7);sun.position.set(2,4,1.3);sun.castShadow=true;sun.shadow.mapSize.set(1024,1024);Object.assign(sun.shadow.camera,{left:-.65,right:.65,top:.65,bottom:-.65,near:.05,far:6});sun.shadow.normalBias=.0007;this.scene.add(sun,sun.target);
  this.world=new T.Group();this.world.rotation.x=-Math.PI/2;this.scene.add(this.world);
  const floor=new T.Mesh(new T.PlaneGeometry(12,6),new T.MeshStandardMaterial({color:0xb7bdab}));floor.receiveShadow=true;floor.position.z=-.001;this.world.add(floor);
  const grid=new T.GridHelper(6,90,0x8a9185,0x9fa796);grid.material.transparent=true;grid.material.opacity=.45;this.scene.add(grid);
  this.bodies=new Map();this.course=new T.Group();this.world.add(this.course);
  this.sun.target.position.copy(this.controls.target);
  this.dots=Array.from({length:12},()=>{const o=new T.Mesh(new T.SphereGeometry(.008,12,8),new T.MeshBasicMaterial());this.world.add(o);return o;});
  new ResizeObserver(()=>{const w=host.clientWidth,h=host.clientHeight;r.setSize(w,h,false);this.camera.aspect=w/h;this.camera.updateProjectionMatrix();}).observe(host);
 }
 async load(bytes){
  const meshes=await loadMeshes(bytes);
  for(const o of meshes){o.castShadow=true;o.receiveShadow=true;this.bodies.set(o.name,o);this.world.add(o);o.scale.set(1,1,1);}
  if(this.bodies.size!==13)throw Error('Ожидалось 13 подвижных групп CAD');
 }
 async loadShoulders(bytes){
  const meshes=await loadMeshes(bytes);
  if(meshes.length!==4||new Set(meshes.map(o=>o.name)).size!==4)throw Error('В модели должны быть четыре плеча');
  this.shoulders=new Map();
  for(const printed of meshes){
   const factory=this.bodies.get(printed.name);
   if(!factory||!printed.name.endsWith('_roll'))throw Error('Неверная геометрия плеча');
   this.shoulders.set(printed.name,{printed,metal:factory});
   printed.castShadow=true;printed.receiveShadow=true;printed.visible=false;this.world.add(printed);
  }
  this.activeShoulder='metal';
 }
 selectShoulders(type){
  const kind=type==='printed'?'printed':'metal';
  if(this.activeShoulder===kind)return;
  for(const [name,pair] of this.shoulders){
   pair.printed.visible=kind==='printed';pair.metal.visible=kind==='metal';this.bodies.set(name,pair[kind]);
  }
  this.activeShoulder=kind;
 }
 setCameraFollowing(enabled){
  if(enabled===this.followEnabled)return;
  this.followEnabled=enabled;
  if(enabled){
   // The light has continued tracking the robot while the observer was stationary.
   const center=this.sun.target.position;
   this.camera.position.add(center.clone().sub(this.controls.target));
   this.controls.target.copy(center);
   this.controls.update();
  }
 }
 frameVisibleBodies(direction){
  this.world.updateWorldMatrix(true,true);
  const points=[],box=new T.Box3();
  for(const o of this.bodies.values()){
   if(!o.visible)continue;
   o.geometry.computeBoundingBox();
   const {min,max}=o.geometry.boundingBox;
   for(const x of [min.x,max.x])for(const y of [min.y,max.y])for(const z of [min.z,max.z]){
    const point=new T.Vector3(x,y,z).applyMatrix4(o.matrixWorld);
    points.push(point);box.expandByPoint(point);
   }
  }
  const center=box.getCenter(new T.Vector3()),dir=new T.Vector3(...direction).normalize();
  this.camera.position.copy(center).add(dir);this.camera.lookAt(center);this.camera.updateMatrixWorld();
  const right=new T.Vector3().setFromMatrixColumn(this.camera.matrixWorld,0),up=new T.Vector3().setFromMatrixColumn(this.camera.matrixWorld,1);
  const tanY=Math.tan(T.MathUtils.degToRad(this.camera.fov/2)),tanX=tanY*this.camera.aspect;
  let distance=this.controls.minDistance;
  for(const point of points){
   const offset=point.sub(center),projection=Math.max(Math.abs(offset.dot(right))/tanX,Math.abs(offset.dot(up))/tanY);
   distance=Math.max(distance,offset.dot(dir)+1.14*projection+.015);
  }
  this.controls.target.copy(center);this.camera.position.copy(center).addScaledVector(dir,distance);
  const body=this.bodies.get('chassis');
  if(body?.visible){
   const p=body.position;
   this.follow.reset(p.x,p.z,-p.y,performance.now()*.001);
  }
  this.sun.target.position.copy(center);this.controls.update();
 }
 setCourse(shapes){
  for(const o of [...this.course.children]){o.geometry.dispose();o.material.dispose();this.course.remove(o);}
  this.loose=new Map();
  for(const s of shapes){
   const rock=s.type==='ellipsoid';let g;
   if(s.type==='hfield'){
    const {positions,indices}=crossingMesh(s);g=new T.BufferGeometry();
    g.setAttribute('position',new T.Float32BufferAttribute(positions,3));g.setIndex(indices);g.computeVertexNormals();
   }else g=rock?new T.IcosahedronGeometry(1,1):new T.BoxGeometry(2,2,2);
   const o=new T.Mesh(g,new T.MeshStandardMaterial({color:s.color,roughness:.92,flatShading:rock}));
   o.position.fromArray(s.pos);o.scale.fromArray(s.size);o.rotation.set((s.roll||0)*Math.PI/180,0,(s.yaw||0)*Math.PI/180);
   o.receiveShadow=true;o.castShadow=true;this.course.add(o);if(s.loose)this.loose.set('b_'+s.name,o);
  }
 }
 draw(run,effort,showLoads=true){
  const d=run.data;const pose=(o,id)=>{o.position.fromArray(d.xpos,id*3);let k=id*4;o.quaternion.set(d.xquat[k+1],d.xquat[k+2],d.xquat[k+3],d.xquat[k]);};
  for(const [n,o] of this.bodies)pose(o,run.index[n]);
  this.shoulderMotion?.update();
  for(const [n,o] of this.loose)pose(o,run.index[n]);
  for(let j=0;j<12;j++){const dot=this.dots[j];dot.visible=showLoads&&!!effort;
   dot.position.fromArray(d.xpos,3*run.index[['fl','fr','rl','rr'][Math.floor(j/3)]+'_'+['roll','hip','knee'][j%3]]);
   const v=Math.abs(effort?.[j]||0)/run.cap;dot.material.color.setHex(v>=.95?0xef6349:v>=.60?0xffb526:0x318e74);}
  const delta=this.follow.update(d.qpos[0],d.qpos[2],-d.qpos[1],performance.now()*.001);
  if(this.followEnabled){this.controls.target.add(delta);this.camera.position.add(delta);}
  const shadowCenter=this.sun.target.position.add(delta);
  this.sun.position.set(shadowCenter.x+1.1,shadowCenter.y+2.3,shadowCenter.z+1.3);
  this.controls.update();this.renderer.render(this.scene,this.camera);
 }
}

export async function loadMeshes(bytes){
 const model=await new GLTFLoader().parseAsync(bytes,'');
 const meshes=[];
 model.scene.traverse(o=>{
  if(!o.isMesh)return;
  // The STEP-derived GLBs carry vertex colours and omit a material. glTF's
  // metallic default needs an environment map; these housings and links are matte.
  if(o.geometry.hasAttribute('color')&&o.material.isMeshStandardMaterial){
   o.material.metalness=.08;o.material.roughness=.78;
  }
  meshes.push(o);
 });
 return meshes;
}
