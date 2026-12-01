// The three measurements have distinct sources: pack terminals, servo rails and joint output shafts.
const decimal=/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/;
export function readMeter(text){
 const lines=text.trim().replace(/^\uFEFF/,'').split(/\r?\n/);
 if(lines.length<3||lines.length>150001)throw Error('Нужно 2–150 000 отсчётов ваттметра.');
 const sep=lines[0].includes(';')?';':',';
 if(lines[0].split(sep).map(x=>x.trim()).join(',')!=='time_s,voltage_v,current_a')
  throw Error('Заголовок CSV должен содержать time_s,voltage_v,current_a.');
 let last=-1;
 return lines.slice(1).map((line,i)=>{
  const fields=line.split(sep).map(x=>x.trim()),[t,v,a]=fields.map(Number);
  if(fields.length!==3||!fields.every(x=>decimal.test(x)&&Number.isFinite(Number(x)))||
    t<0||t<=last||t>1e8||v<0||v>60||Math.abs(a)>500)
   throw Error('Проверьте время, напряжение и ток в строке '+(i+2)+'. Десятичный разделитель — точка.');
  last=t;return {t,v,a};
 });
}
// Areas of a positive and a negative lobe of the linear interpolant, including a sign crossing.
function lobes(a,b,dt){
 if(a*b>=0){const area=(a+b)*.5*dt;return [Math.max(0,area),Math.max(0,-area)];}
 const left=dt*Math.abs(a)/(Math.abs(a)+Math.abs(b)),right=dt-left;
 return a>0?[a*left/2,-b*right/2]:[b*right/2,-a*left/2];
}
export function meterStats(rows,maxGap){
 if(!Number.isFinite(maxGap)||maxGap<=0||maxGap>60)throw Error('Укажите допустимый интервал от 0 до 60 с.');
 let t=0,draw=0,back=0,en=0,ret=0,gaps=0,peak=-Infinity,minV=Infinity,peakW=-Infinity,maxDt=0;
 for(let i=0;i<rows.length;i++){
  const row=rows[i];peak=Math.max(peak,row.a);minV=Math.min(minV,row.v);peakW=Math.max(peakW,row.v*row.a);
  if(!i)continue;
  const prev=rows[i-1],dt=row.t-prev.t;maxDt=Math.max(maxDt,dt);
  if(dt>maxGap+1e-9){gaps++;continue;}
  const [d,r]=lobes(prev.a,row.a,dt),[w,h]=lobes(prev.a*prev.v,row.a*row.v,dt);
  draw+=d;back+=r;en+=w;ret+=h;t+=dt;
 }
 return {seconds:t,span:rows.at(-1).t-rows[0].t,gaps,maxDt,peak,minV,peakW,
  drawMah:draw/3.6,returnMah:back/3.6,drawWh:en/3600,returnWh:ret/3600,netA:t?(draw-back)/t:null};
}
export function cutoffRail(reason){
 const m=typeof reason==='string'&&reason.match(/\brail_id=(\d+) rail_dV=(\d+) sample_us=(\d+)$/);
 if(!m)return null;
 const [id,dv,us]=m.slice(1).map(Number);
 return id>=1&&id<=12&&dv<=255&&(dv<102||dv>127)&&Number.isSafeInteger(us)&&us<=4294967295?{id,v:dv/10,t:us/1e6}:null;
}
export function shaftStep(prev,now){
 const dt=now.time-prev.time;if(!prev.effort||!now.effort||!prev.qpos||!now.qpos||dt<=0||dt>.04)return null;
 let positive=0,negative=0;
 for(let j=0;j<12;j++){
  const dq=now.qpos[7+j]-prev.qpos[7+j];
  const [p,n]=lobes(dq*prev.effort[j],dq*now.effort[j],1);
  positive+=p;negative+=n;
 }
 return {dt,positive,negative};
}
export function railMinima(rows){
 const legs=Array(4).fill(null);
 let spread=null;
 for(const f of rows){
  if(!f.servo?.voltage_v)continue;
  const v=f.servo.voltage_v,t=f.cycle?.start_us/1e6;
  for(let j=0;j<12;j++){
   const k=Math.floor(j/3);
   if(!legs[k]||v[j]<legs[k].v)legs[k]={v:v[j],id:j+1,t};
  }
  const range=Math.max(...v)-Math.min(...v);
  if(!spread||range>spread.range)spread={range,t};
 }
 return {legs,spread};
}
