import {Run} from './run.mjs';

// Observe integrated motion on each solver step and attach the preceding interval to the 50 Hz frame.
export class MeteredRun extends Run{
 timestep=this.model.opt.timestep;
 previousAngles=new Float64Array(12);
 tally={positive_j:0,negative_j:0,peak_w:0,steps:0};
 observe(command){
  const frame=super.observe(command);
  frame.shaft={...this.tally};
  this.tally.positive_j=this.tally.negative_j=this.tally.peak_w=this.tally.steps=0;
  return frame;
 }
 tick(command){
  const before=this.ticks;
  this.previousAngles.set(this.data.qpos.subarray(7,19));
  super.tick(command);
  if(this.ticks===before)return;
  let positive=0,negative=0;
  const tau=this.data.actuator_force,q=this.data.qpos;
  for(let i=0;i<12;i++){
   const work=tau[i]*(q[7+i]-this.previousAngles[i]);
   if(work>0)positive+=work;else negative-=work;
  }
  this.tally.positive_j+=positive;this.tally.negative_j+=negative;this.tally.steps++;
  this.tally.peak_w=Math.max(this.tally.peak_w,positive/this.timestep);
 }
}
export function validWork(s,i){
 if(!s||s.steps!==(i===0?0:10)||![s.positive_j,s.negative_j,s.peak_w].every(x=>Number.isFinite(x)&&x>=0))return false;
 if(i===0)return s.positive_j===0&&s.negative_j===0&&s.peak_w===0;
 return s.peak_w*.02+1e-8>=s.positive_j&&s.peak_w*.002<=s.positive_j+1e-8;
}
