import demoRun from '../../checks/video_example_trace.json' with {type:'json'};
import demoVideo from '../../checks/video_example.json' with {type:'json'};

const finite=Number.isFinite;
const rad=Math.PI/180;
const wrapped=x=>Math.atan2(Math.sin(x),Math.cos(x));
const stamp=f=>f.cycle?f.cycle.start_us/1e6:f.time;
const fmt=(n,d=1)=>n.toLocaleString('ru-RU',{maximumFractionDigits:d,minimumFractionDigits:d});

export function validateVideo(v,hash,list){
 if(v?.format!=='terrain-video-1'||!hash||v.trace_sha256!==hash)
  throw Error('Видео привязано к другому журналу. Откройте исходный JSON того же заезда.');
 if(!list[0]?.cycle&&!list[0]?.qpos)throw Error('У этого журнала нет измеренных времён тактов. Нужна запись USB F2/F3 или Wi-Fi.');
 const auto=v.video_anchor_s===null&&v.robot_anchor_s===null;
 if((!auto&&![v.video_anchor_s,v.robot_anchor_s].every(x=>finite(x)&&x>=0))||!Array.isArray(v.samples)||
    v.samples.length<3||v.samples.length>250000||!v.samples.every((s,i)=>Array.isArray(s)&&s.length===2&&
     finite(s[0])&&(i?s[0]>v.samples[i-1][0]:s[0]===0)&&(s[1]===null||
     (Array.isArray(s[1])&&s[1].length===3&&s[1].every(finite))))||
    v.video_anchor_s>v.samples.at(-1)[0]||v.robot_anchor_s>stamp(list.at(-1)))
  throw Error('Проверьте отсчёты камеры и время общего события.');
}

function lower(a,t){
 let l=0,h=a.length;
 while(l<h){const m=(l+h)>>>1;if(a[m]<t)l=m+1;else h=m;}
 return l;
}

// An offset is identifiable only with a distinct bidirectional turn. Limit the
// search to the shared start gesture and refuse competing correlation peaks.
export function alignVideo(v,frames){
 const rt=frames.map(stamp),vt=v.samples.map(s=>s[0]),angles=[];
 let previous=null,angle=0,part=0;
 for(const [t,p] of v.samples){
  if(!p){previous=null;angles.push(null);continue;}
  if(previous===null||t-previous.t>.12){part++;angle=p[2]*rad;}
  else angle+=wrapped((p[2]-previous.yaw)*rad);
  angles.push({angle,part});previous={t,yaw:p[2]};
 }
 function interpolate(times,t,values){
  const j=lower(times,t);
  if(!j||j>=times.length||times[j]-times[j-1]>.12)return null;
  const a=values[j-1],b=values[j];
  if(!a||!b||a.part!==b.part)return null;
  return {part:a.part,angle:a.angle+(b.angle-a.angle)*(t-times[j-1])/(times[j]-times[j-1])};
 }
 const gyro=frames.map(f=>{
  if(!(f.out.valid&1))return null;
  return {angle:(Math.sin(f.out.roll*rad)*f.raw[4]+Math.cos(f.out.roll*rad)*f.raw[5])/Math.cos(f.out.pitch*rad),part:0};
 });
 const candidates=[],obs=[];
 for(let i=2;i<=350;i++){
  const t=i*.04,a=interpolate(vt,t-.08,angles),b=interpolate(vt,t+.08,angles);
  if(a&&b&&a.part===b.part)obs.push([t,(b.angle-a.angle)/.16]);
 }
 for(let n=-400;n<=400;n++){
  const shift=n*.02;
  let xy=0,xx=0,yy=0,pos=0,neg=0,count=0,excited=0;
  for(const [t,cam] of obs){
   const tr=t+shift;
   if(tr<.08||tr>14)continue;
   const mid=interpolate(rt,tr,gyro),lo=interpolate(rt,tr-.06,gyro),hi=interpolate(rt,tr+.06,gyro);
   if(!mid||!lo||!hi)continue;
   const g=(lo.angle+2*mid.angle+hi.angle)*.25;
   xx+=cam*cam;yy+=g*g;xy+=cam*g;
   if(cam>.25&&g>.25)pos++;
   if(cam<-.25&&g<-.25)neg++;
   if(Math.abs(cam)>.25||Math.abs(g)>.25)excited++;
   count++;
  }
  if(count>=60&&pos>=6&&neg>=6&&excited>=16&&xx>.1&&yy>.1)
   candidates.push({shift,score:2*xy/(xx+yy)});
 }
 candidates.sort((a,b)=>b.score-a.score);
 const best=candidates[0],runner=best&&candidates.find(c=>Math.abs(c.shift-best.shift)>.34);
 if(!best||Math.abs(best.shift)>=7.98||best.score<.85||(runner&&runner.score>best.score-.09))
  throw Error('Не удалось однозначно совместить повороты IMU и видеометки. Задайте время одного общего события параметрами --video-anchor и --robot-anchor.');
 return best;
}

function optical(f){
 if(!(f.out.valid&2))return null;
 const r=f.raw,h=r[6]-6.17-30*Math.tan(f.out.pitch*rad);
 return [h*(r[8]+r[4]),h*(r[9]-r[3])+30*r[5]];
}

// Integrate only complete intervals observed by both instruments. Use the video
// heading to express optical velocities in the fixed printed board's XY axes.
export function compareVideo(v,frames){
 const times=frames.map(stamp),speed=frames.map(optical);
 const shift=v.robot_anchor_s-v.video_anchor_s;
 const rows=[],segments=[],cameraSegments=[];
 let segment=null,cameraSeg=null,coverage=0,observed=0,overlap=0;
 for(let i=1;i<v.samples.length;i++){
  const [s0,p]=v.samples[i-1],[s1,q]=v.samples[i],a=s0+shift,b=s1+shift,dt=b-a;
  overlap+=Math.max(0,Math.min(b,times.at(-1))-Math.max(a,times[0]));
  if(!p||!q||dt>.12||a<times[0]-1e-8||b>times.at(-1)+1e-8){segment=null;cameraSeg=null;continue;}
  if(!cameraSeg){cameraSeg={a,rows:[{t:a,x:p[0],y:p[1]}]};cameraSegments.push(cameraSeg);}
  cameraSeg.rows.push({t:b,x:q[0],y:q[1]});
  observed+=dt;
  const start=Math.max(0,lower(times,a)-1),yaw=p[2]*rad,dyaw=wrapped((q[2]-p[2])*rad);
  let dx=0,dy=0,covered=0;
  for(let j=start;j+1<times.length&&times[j]<b;j++){
   const lo=Math.max(times[j],a),hi=Math.min(times[j+1],b),gap=times[j+1]-times[j];
   if(hi-lo<1e-9)continue;
   if(!speed[j]||!speed[j+1]||gap>.06)break;
   for(const t of [lo,hi]){
    const k=(t-times[j])/gap,ang=yaw+dyaw*(t-a)/dt;
    const u=speed[j][0]+k*(speed[j+1][0]-speed[j][0]),l=speed[j][1]+k*(speed[j+1][1]-speed[j][1]);
    dx+=(hi-lo)*.5*(u*Math.cos(ang)-l*Math.sin(ang));
    dy+=(hi-lo)*.5*(u*Math.sin(ang)+l*Math.cos(ang));
   }
   covered+=hi-lo;
  }
  if(Math.abs(dt-covered)>1e-7){segment=null;continue;}
  if(!segment){segment={a,rows:[]};segments.push(segment);segment.rows.push({t:a,x:p[0],y:p[1],ox:p[0],oy:p[1]});}
  const last=segment.rows.at(-1),row={t:b,x:q[0],y:q[1],ox:last.ox+dx,oy:last.oy+dy};
  segment.rows.push(row);rows.push(row);coverage+=dt;
 }
 return {segments,cameraSegments,coverage,observed,overlap,rows};
}

export function attachVideoPanel(getRun,startDemo,jump){
 const el=id=>document.getElementById(id),panel=el('videoPanel'),msg=el('videoInfo'),read=el('videoRead'),svg=el('videoPlot');
 let data=null,owner=null,lastTime=-Infinity,request=0;
 const node=(name,attrs)=>{const e=document.createElementNS('http://www.w3.org/2000/svg',name);
  for(const [k,val] of Object.entries(attrs))e.setAttribute(k,val);return e;};
 function clear(){
  request++;data=null;owner=null;lastTime=-Infinity;svg.replaceChildren();svg.style.display='none';read.textContent='';msg.textContent='';
 }
 function attach(v,hash,frames){
  validateVideo(v,hash,frames);
  const sync=v.video_anchor_s===null?alignVideo(v,frames):null;
  const aligned=sync?{...v,video_anchor_s:Math.max(0,-sync.shift),robot_anchor_s:Math.max(0,sync.shift)}:v;
  const result=compareVideo(aligned,frames);
  if(!result.observed)throw Error('В пределах журнала нет непрерывных измерений внешней камеры.');
  owner=frames;data=result;lastTime=-Infinity;
  msg.textContent='Общее время '+fmt(result.overlap,2)+' с · камера '+fmt(result.observed,2)+' с · камера и оптика '+fmt(result.coverage,2)+' с · непрерывных участков '+result.segments.length+'.';
  msg.textContent+=' Синхронизация '+(sync?'по поворотам, совпадение '+fmt(sync.score*100,0)+'%':'по указанному общему событию')+' · время ESP32 минус время видео '+fmt(aligned.robot_anchor_s-aligned.video_anchor_s,2)+' с.';
  const points=result.segments.flatMap(s=>s.rows),external=result.cameraSegments.flatMap(s=>s.rows);
  const xs=[...external.map(p=>p.x),...points.map(p=>p.ox)],ys=[...external.map(p=>p.y),...points.map(p=>p.oy)];
  const extent=a=>a.reduce(([l,h],x)=>[Math.min(l,x),Math.max(h,x)],[Infinity,-Infinity]);
  const [x0,x1]=extent(xs),[y0,y1]=extent(ys),z=Math.min(486/Math.max(x1-x0,20),170/Math.max(y1-y0,20));
  const X=x=>260+z*(x-(x1+x0)/2),Y=y=>103-z*(y-(y1+y0)/2);
  svg.replaceChildren();svg.style.display='block';
  for(const [segments,x,y,color,dash] of [[result.cameraSegments,'x','y','#236151','none'],[result.segments,'ox','oy','#a45123','5 3']]){
   for(const s of segments){
    s.times=s.rows.map(r=>r.t);
    svg.append(node('polyline',{points:s.rows.map(r=>X(r[x]).toFixed(2)+','+Y(r[y]).toFixed(2)).join(' '),
     stroke:color,'stroke-width':2,fill:'none','stroke-dasharray':dash}));
   }
  }
  const target=65/z,unit=10**Math.floor(Math.log10(target));
  const length=unit*([5,2,1].find(n=>unit*n<=target)??1),right=16+z*length;
  svg.append(node('path',{d:'M16 186v5H'+right+'v-5',fill:'none',stroke:'#53655e','stroke-width':1.4}));
  const scale=node('text',{x:16,y:182,fill:'#43544d','font-size':12});scale.textContent=fmt(length,length<1?2:0)+' мм';svg.append(scale);
  result.cursor=node('circle',{r:4,fill:'#20332c',visibility:'hidden'});svg.append(result.cursor);
  result.xy=r=>[X(r.x),Y(r.y)];
  result.starts=result.segments.map(s=>s.a);result.cameraStarts=result.cameraSegments.map(s=>s.a);
  if(points.length){
   const peak=points.reduce((best,r)=>Math.abs(r.oy-r.y)>Math.abs(best.oy-best.y)?r:best,points[0]);
   result.peak=peak.t;msg.textContent+=' Наибольшее расхождение поперёк трассы '+fmt(Math.abs(peak.oy-peak.y))+' мм.';
  }else msg.textContent+=' Бортовая оптика недоступна. Показано движение по внешней камере.';
  el('videoPeak').disabled=!points.length;
 }
 function at(segments,starts,t){
  const s=segments[lower(starts,t+1e-9)-1];
  if(!s||t>s.times.at(-1)+1e-8)return null;
  return {base:s.rows[0],r:s.rows[Math.max(0,lower(s.times,t+1e-8)-1)]};
 }
 function update(){
  if(!panel.open||!data)return;
  const run=getRun();if(run.frames!==owner){clear();el('videoPeak').disabled=true;return;}
  const t=stamp(run.frames[run.index]);if(t===lastTime)return;lastTime=t;
  const pair=at(data.segments,data.starts,t),camera=at(data.cameraSegments,data.cameraStarts,t);
  if(!camera){
   read.textContent='В этот момент общего измерения нет. Внешняя камера не видит положение корпуса.';data.cursor.setAttribute('visibility','hidden');return;
  }
  const {r,base}=pair||camera;
  read.textContent='Время заезда '+fmt(r.t,2)+' с · от начала участка по X / Y, мм: видео '+fmt(r.x-base.x)+' / '+fmt(r.y-base.y)+(pair?' · оптика '+fmt(r.ox-base.x)+' / '+fmt(r.oy-base.y):' · бортовая оптика недоступна')+'.';
  const [cx,cy]=data.xy(r);data.cursor.setAttribute('cx',cx);data.cursor.setAttribute('cy',cy);data.cursor.setAttribute('visibility','visible');
 }
 el('videoPeak').onclick=()=>{if(data){const ts=owner.map(stamp),j=lower(ts,data.peak);jump(Math.min(j,ts.length-1));}};
 el('videoDemo').onclick=()=>{
  startDemo(demoRun);attach(demoVideo,demoVideo.trace_sha256,demoRun.frames);
  msg.textContent='Синтетическое видео заезда MuJoCo. '+msg.textContent;update();
 };
 el('videoFile').onchange=async e=>{
  const f=e.target.files[0],run=getRun();e.target.value='';if(!f)return;
  clear();const current=request;el('videoPeak').disabled=true;
  try{
   if(!run.hash||!run.frames)throw Error('Сначала откройте исходный журнал кнопкой «Открыть JSON».');
   if(f.size>32e6)throw Error('Файл траектории больше 32 МБ.');
   const v=JSON.parse(await f.text());if(current!==request||run.frames!==getRun().frames)return;
   attach(v,run.hash,run.frames);update();
  }catch(err){msg.textContent=err.message;}
 };
 return {update,clear(){clear();el('videoPeak').disabled=true;}};
}
