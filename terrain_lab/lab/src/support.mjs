// Each row is a pad centre in the horizontal plane relative to the robot's
// whole-system COM (forward mm, left mm), and its simulated normal force (N).
// Read the solved physics state. The ESP32 and the gait never receive these rows.
export function sampleSupport(run){
 const d=run.data,id=run.index.chassis,base=3*id,m=9*id;
 const x=d.xmat[m],y=d.xmat[m+3],length=Math.hypot(x,y);
 if(length<1e-6)return null;
 const c=x/length,s=y/length,com=d.subtree_com,sites=d.site_xpos,forces=d.sensordata;
 return run.footSites.map((site,i)=>{
  const dx=1000*(sites[3*site]-com[base]),dy=1000*(sites[3*site+1]-com[base+1]);
  return [Math.round((c*dx+s*dy)*10)/10,Math.round((-s*dx+c*dy)*10)/10,
          Math.round(forces[i]*1000)/1000];
 });
}
export function validSupport(rows){
 return Array.isArray(rows)&&rows.length===4&&rows.every(r=>Array.isArray(r)&&r.length===3&&
  r.every(Number.isFinite)&&Math.abs(r[0])<1000&&Math.abs(r[1])<1000&&r[2]>=0&&r[2]<1e5);
}
const cross=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
function boundary(points){
 const sorted=points.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
 if(sorted.length<2)return sorted;
 function half(rows){
  const chain=[];
  for(const p of rows){
   while(chain.length>1&&cross(chain.at(-2),chain.at(-1),p)<=0)chain.pop();
   chain.push(p);
  }
  chain.pop();return chain;
 }
 return half(sorted).concat(half(sorted.reverse()));
}
function distanceToEdge(a,b){
 const x=b[0]-a[0],y=b[1]-a[1],rr=x*x+y*y;
 const t=rr?Math.max(0,Math.min(1,-(a[0]*x+a[1]*y)/rr)):0;
 return Math.hypot(a[0]+t*x,a[1]+t*y);
}
export function supportGeometry(rows){
 const loaded=rows.filter(p=>p[2]>.15),hull=boundary(loaded);
 let margin=null;
 if(hull.length>=3){
  let inside=true,distance=Infinity;
  for(let i=0;i<hull.length;i++){
   const a=hull[i],b=hull[(i+1)%hull.length];
   inside&&=cross(a,b,[0,0])>=0;
   distance=Math.min(distance,distanceToEdge(a,b));
  }
  margin=inside?distance:-distance;
 }
 return {count:loaded.length,hull,margin};
}
