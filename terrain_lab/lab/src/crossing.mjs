// A walk from level ground onto a transverse bank and back to level. All lengths in metres.
// The front and rear of the obstacle have continuous height and slope.
export function crossingShape(deg,mu=.68){
 const nx=65,ny=17,halfX=.96,halfY=.32,peak=2*halfY*Math.tan(Math.abs(deg)*Math.PI/180);
 const pos=[1.20,0,0],left=pos[0]-halfX;
 const values=[];
 for(let j=0;j<ny;j++){
  const row=[];
  for(let i=0;i<nx;i++){
   const t=Math.min(1,i/20,(nx-1-i)/20);
   const bank=t*t*(3-2*t),side=j/(ny-1);
   row.push(deg===0?0:bank*(deg>0?side:1-side));
  }
  values.push(row);
 }
 return {name:'slope',type:'hfield',nx,ny,pos,size:[halfX,halfY,Math.max(.000001,peak)],values,mu,color:0x96a381,
  entry:left,plateauStart:left+.60,plateauEnd:left+2*halfX-.60,exit:left+2*halfX,deg};
}
export function crossingAsset(s){
 // MJCF reads elevation rows as image scan lines, starting at positive Y.
 return '<hfield name="bankGrid" nrow="'+s.ny+'" ncol="'+s.nx+'" size="'+s.size.join(' ')+' .012" elevation="'+
  s.values.slice().reverse().flat().join(' ')+'"/>';
}
export function crossingSurface(s){
 return '<geom name="slope" type="hfield" hfield="bankGrid" pos="'+s.pos.join(' ')+'" contype="1" conaffinity="6" group="0" priority="1" friction="'+s.mu+' .004 .00015"/>';
}
export function crossingMesh(s){
 const positions=[],indices=[];
 for(let j=0;j<s.ny;j++)for(let i=0;i<s.nx;i++){
  positions.push(2*i/(s.nx-1)-1,2*j/(s.ny-1)-1,s.values[j][i]);
  if(j+1<s.ny&&i+1<s.nx){
   const a=j*s.nx+i,b=a+1,c=a+s.nx,d=c+1;
   indices.push(a,b,d,a,d,c);
  }
 }
 return {positions,indices};
}

// Only the course scorer receives simulated contacts and pad positions.
export class CrossingScore{
 constructor(shape){
  this.shape=shape;this.loaded=[0,0,0,0];this.exitContact=[false,false,false,false];this.offSide=false;this.finishTime=null;
 }
 sample(run){
  const s=this.shape,d=run.data;
  let beyond=true;
  for(const [leg,site] of run.footSites.entries()){
   const x=d.site_xpos[3*site],y=d.site_xpos[3*site+1],loaded=d.sensordata[leg]>.15;
   beyond&&=x>s.exit+.008;
   if(x>s.entry&&x<s.exit&&Math.abs(y)>s.size[1]-.008&&loaded)this.offSide=true;
   if(x>=s.plateauStart&&x<=s.plateauEnd&&Math.abs(y)<s.size[1]-.008&&loaded){
    const z=d.site_xpos[3*site+2],top=(y*Math.tan(s.deg*Math.PI/180)+s.size[2]*.5);
    if(Math.abs(z-top-.007/Math.cos(s.deg*Math.PI/180))<.004)this.loaded[leg]++;
   }
   if(x>s.exit+.008&&loaded)this.exitContact[leg]=true;
  }
  if(beyond&&this.finishTime===null&&this.exitContact.every(Boolean))this.finishTime=run.time;
 }
 result(run){
  const issues=[];
  if(run.cutout)issues.push('отключение приводов');
  if(run.fallen)issues.push('падение');
  if(run.maxY>=.23)issues.push('боковой снос ≥ 230 мм');
  if(this.offSide)issues.push('нагруженная стопа вышла за боковую кромку');
  if(this.loaded.some(n=>!n))issues.push('не все четыре стопы опирались на косогор');
  if(this.finishTime===null)issues.push('четыре стопы не вышли на ровный пол');
  return {passed:!issues.length,issues,plateau_contacts:[...this.loaded],off_side:this.offSide,exit_s:this.finishTime};
 }
}
