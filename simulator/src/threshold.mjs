// Two ideal short-range beams mounted on the chassis, pointing along body -Z.
// Return gravity-referenced elevation difference in metres. Both can hit a riser.
function rangeToGround(origin,dir,box){
 const floor=-origin[2]/dir[2];
 if(dir[2]>=-.1||floor<=0||floor>.25)return null;
 let near=0,far=floor;
 for(let i=0;i<3;i++){
  const lo=box.pos[i]-box.size[i]-origin[i],hi=box.pos[i]+box.size[i]-origin[i];
  if(Math.abs(dir[i])<1e-8){if(lo>0||hi<0)return floor;continue;}
  const a=lo/dir[i],b=hi/dir[i];
  near=Math.max(near,Math.min(a,b));far=Math.min(far,Math.max(a,b));
  if(near>far)return floor;
 }
 return near;
}
export function probeDifference(q,box){
 const [w,x,y,z]=q.subarray(3,7);
 const forward=[1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)];
 const down=[-2*(x*z+w*y),-2*(y*z-w*x),2*(x*x+y*y)-1];
 function elevation(offset){
  const origin=forward.map((v,i)=>q[i]+offset*v+.0033*down[i]);
  const d=rangeToGround(origin,down,box);
  return d===null?null:origin[2]+d*down[2];
 }
 const nose=elevation(.043),tail=elevation(-.043);
 return nose===null||tail===null?null:nose-tail;
}
// Clipped to the printed leg's joint envelopes. Rear knees bend in the opposite direction.
export function highTargets(phase,amplitude){
 const result=[];
 for(let leg=0;leg<4;leg++){
  const front=leg<2?1:-1;
  const t=((phase+(leg===1||leg===2?.5:0))%1+1)%1;
  const stance=.54,p=t<stance?t/stance:(t-stance)/(1-stance);
  const swing=t<stance?0:Math.sin(Math.PI*p)**1.2;
  const stride=t<stance?1-2*p:-Math.cos(Math.PI*p);
  const hip=front*Math.max(-32,Math.min(8,-14.5+(leg<2?-4:5)+front*8*stride+14*swing));
  const knee=front*(29+35*swing);
  result.push(-20*front+amplitude*(hip+20*front),40*front+amplitude*(knee-40*front));
 }
 return result;
}
export class Threshold{
 constructor(feedbackOnly=false,reference=[1.20,1.10]){
  this.feedbackOnly=feedbackOnly;
  this.tripAngles=reference.map(v=>Math.max(1.75,v+.65));
  this.state='approach';this.highFrames=0;this.levelFrames=0;this.elapsed=0;this.delta=0;this.detected=false;this.hipTime=[-100,-100];this.clock=0;this.reason=null;this.levelSeen=false;}
 update(delta,heading,hipError=[0,0]){
  this.clock+=.02;
  this.delta=delta;
  if(this.state==='approach'){
   this.highFrames=!this.feedbackOnly&&delta!==null&&delta>.0035?this.highFrames+1:0;
   hipError.forEach((e,i)=>{if(this.clock>.9&&e>this.tripAngles[i])this.hipTime[i]=this.clock;});
   const blocked=this.clock-Math.min(...this.hipTime)<1.1;
   if(this.highFrames>=2||blocked){this.reason=this.highFrames>=2?'range':'hip tracking';this.state='climb';this.heading=heading;this.elapsed=0;this.detected=true;}
  }else if(this.state==='climb'){
   this.elapsed+=.02;
   if(this.feedbackOnly){if(this.elapsed>=2.8)this.state='halt';return;}
   this.levelSeen ||= delta!==null&&delta>.0035;
   this.levelFrames=this.levelSeen&&delta!==null&&Math.abs(delta)<.002?this.levelFrames+1:0;
   if(this.elapsed>=10||delta===null||Math.cos(heading-this.heading)<Math.cos(Math.PI/6))this.state='halt';
   else if(this.levelFrames>=65)this.state='level';
  }
 }
}
