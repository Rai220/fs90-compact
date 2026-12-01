// Mirrors Cadence.h. All recorded commands include the resolved frequency so the gait can be replayed directly.
const f=Math.fround,fast=f(.85),slow=f(.65),step=f(.01);
export class Cadence{
 constructor(){this.slow=false;this.hz=fast;}
 select(command,groundReady,grade){
  if(command.hz>0){this.slow=false;this.hz=f(command.hz);return command.hz;}
  const straight=command.adaptive&&command.forward>f(.45)&&Math.abs(command.yaw)<f(.05)&&Math.abs(command.side)<f(.05);
  if(!straight||!groundReady||Math.abs(grade)<f(.10))this.slow=false;
  else if(Math.abs(grade)>f(.16))this.slow=true;
  const current=Math.max(slow,Math.min(fast,this.hz)),goal=this.slow?slow:fast;
  this.hz=f(current+Math.max(-step,Math.min(step,f(goal-current))));
  return this.hz;
 }
}
