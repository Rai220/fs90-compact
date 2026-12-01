import assert from 'node:assert/strict';
import {compareVideo,validateVideo,alignVideo} from '../lab/src/video-panel.mjs';
const omega=t=>.82*Math.exp(-((t-2)**2)/.07)-.9*Math.exp(-((t-3.35)**2)/.13)+.65*Math.exp(-((t-4.2)**2)/.05);
const frames=[];let heading=0,x=0,y=0;
const pts=[];
for(let i=0;i<=500;i++){
 const t=.02*i,g=omega(t),ang=heading;
 heading+=.01*(g+omega(t+.02));
 const r=[0,0,9.81,0,0,g,156.17,200,20/150,(6-30*g)/150,15];
 frames.push({time:t,cycle:{start_us:i*20000},raw:r,out:{valid:(i>=356&&i<=375)?1:3,pitch:0,roll:0}});
 if(!(i%2))pts.push([t+1.32,(i>=154&&i<=163)?null:[x,y,ang*180/Math.PI]]);
 x+=.02*(20*Math.cos(ang)-6*Math.sin(ang));y+=.02*(20*Math.sin(ang)+6*Math.cos(ang));
}
const samples=[[0,null],...pts],v={format:'terrain-video-1',trace_sha256:'abc',video_anchor_s:1.32,robot_anchor_s:0,samples};
validateVideo(v,'abc',frames);
assert.throws(()=>validateVideo(v,'bad',frames));
assert.throws(()=>validateVideo({...v,samples:[...samples,samples.at(-1)]},'abc',frames));
const auto=alignVideo({...v,robot_anchor_s:null,video_anchor_s:null},frames);
assert.ok(Math.abs(auto.shift+1.32)<.05&&auto.score>.95,JSON.stringify(auto));
assert.throws(()=>alignVideo(v,frames.map(f=>({...f,raw:f.raw.map((x,i)=>i===5?0:x)}))));
const repeatFrames=frames.map(f=>({...f,raw:f.raw.map((val,j)=>j===5?Math.cos(f.time*Math.PI*2):val)}));
const repeated={...v,samples:pts.map(([t])=>[t,[0,0,Math.sin((t-1.32)*Math.PI*2)*180/(Math.PI*Math.PI*2)]])};
assert.throws(()=>alignVideo(repeated,repeatFrames));
const result=compareVideo(v,frames);
assert.equal(result.segments.length,3);
assert.ok(result.coverage<result.observed&&result.observed<result.overlap);
assert.ok(result.rows.every(r=>Math.hypot(r.x-r.ox,r.y-r.oy)<.43));
const drift=compareVideo(v,frames.map(f=>({...f,raw:f.raw.map((n,i)=>i===9?n+.1:n)})));
assert.ok(drift.rows.some(r=>Math.abs(r.y-r.oy)>45));
console.log(JSON.stringify({auto_shift_s:auto.shift,matching_score:auto.score,common_seconds:result.coverage,
 gap_segments:result.segments.length,max_injected_drift_mm:Math.max(...drift.rows.map(r=>Math.abs(r.y-r.oy)))}));
