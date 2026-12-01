// Stream one compact array of measured joint positions per route, including the settled starting pose.
import fs from 'node:fs';
import path from 'node:path';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {BatteryRun} from './src/battery.mjs';
import {Run,defaultCommand} from './src/run.mjs';

const dest=process.argv[2];if(!dest)throw Error('Expected temporary output directory');
const mj=await load();
const moduleFor=name=>new WebAssembly.Module(fs.readFileSync(new URL(name,import.meta.url)));
const park=moduleFor('bank-stop.wasm'),swing=moduleFor('swing-clearance.wasm');
const cases=[],jobs=[];
for(const [mode,seed,height,varied] of [['home',101,20,false],['yard',31121,18,true]])for(const hz of [0,.75]){
 jobs.push({wasm:park,hz,config:{mode,seed,height,varied,shoulder:'printed',scanMs:5,voltage:10.5,revision:'bank-stop-v1'}});
}
const development=JSON.parse(fs.readFileSync(new URL('../checks/swing_clearance.json',import.meta.url))).rows;
for(const seed of [73127,52237]){
 const c=development.find(row=>row.series==='development'&&row.config.seed===seed);
 jobs.push({wasm:swing,hz:0,expected:c.clearance,config:{...c.config,revision:'swing-clearance-v1'}});
}
const edgeCases=JSON.parse(fs.readFileSync(new URL('../checks/edge_swing.json',import.meta.url))).rows;
const edge=moduleFor('edge-swing.wasm');
for(const c of edgeCases.filter(r=>r.series==='development'||(r.series==='range_bias'&&r.config.mode==='home'&&r.config.seed===91153))){
 jobs.push({wasm:edge,runner:BatteryRun,hz:0,expected:c.runs.auto,config:{...c.config,revision:'edge-swing-v1'}});
}
const crawl=moduleFor('crawl.wasm');
const crawlRows=JSON.parse(fs.readFileSync(new URL('../checks/crawl_routes.json',import.meta.url))).rows;
for(const c of crawlRows.filter(r=>r.series==='development')){
 jobs.push({wasm:crawl,runner:BatteryRun,hz:0,expected:c.runs.crawl,config:{...c.config,revision:'crawl-v1'}});
}
const auto=moduleFor('terrain-auto.wasm');
const automatic=JSON.parse(fs.readFileSync(new URL('../checks/auto_gait.json',import.meta.url))).rows;
for(const c of automatic.filter(r=>r.series==='development'&&r.config.mode==='crossing'&&Math.abs(r.config.height)===12||
 r.series==='validation'&&r.config.mode==='crossing'&&r.config.height===18)){
 jobs.push({wasm:auto,runner:BatteryRun,hz:0,expected:c.runs.auto,limit:40000,config:{...c.config,revision:'terrain-auto-v1'}});
}
const traverseRows=JSON.parse(fs.readFileSync(new URL('../checks/traverse.json',import.meta.url))).rows;
const traverse=moduleFor('traverse.wasm');
for(const [seed,height] of [[134087,15],[102139,-18],[193950,-18]]){
 const row=traverseRows.find(r=>r.config.mode==='crossing'&&r.config.seed===seed&&r.config.height===height);
 jobs.push({wasm:traverse,runner:BatteryRun,hz:0,expected:row.runs.traverse,limit:40000,config:{...row.config,revision:'traverse-v1'}});
}
const descent=moduleFor('descent.wasm');
const descents=JSON.parse(fs.readFileSync(new URL('../checks/descent.json',import.meta.url))).rows;
for(const [seed,height] of [[193478,14],[247803,14],[248308,-14]]){
 const row=descents.find(r=>r.config.mode==='crossing'&&r.config.seed===seed&&r.config.height===height);
 jobs.push({wasm:descent,runner:BatteryRun,hz:0,expected:row.runs.descent,limit:40000,config:{...row.config,revision:'descent-v1'}});
}
const stride=moduleFor('bank-stride.wasm');
const strides=JSON.parse(fs.readFileSync(new URL('../checks/bank_stride.json',import.meta.url))).rows;
for(const [seed,height] of [[248510,18],[323111,-18],[324241,18]]){
 const row=strides.find(r=>r.config.mode==='crossing'&&r.config.seed===seed&&r.config.height===height);
 jobs.push({wasm:stride,runner:BatteryRun,hz:0,expected:row.runs['bank-stride-v1'],limit:40000,config:{...row.config,revision:'bank-stride-v1'}});
}
for(const {wasm,config,hz,expected,limit=18000,runner:Runner=Run} of jobs){
 const r=new Runner(mj,wasm,config);
 try{
  const angles=new Float64Array((limit+1)*12);
  angles.set(r.data.qpos.subarray(7,19));let n=1;
  while(r.ticks<limit&&!r.fallen&&!r.cutout){
   const before=r.ticks;r.tick({...defaultCommand,hz});
   if(r.ticks!==before){angles.set(r.data.qpos.subarray(7,19),n*12);n++;}
  }
  const blob=Buffer.from(angles.buffer,0,n*12*8),file=config.revision+'-'+config.mode+'-'+config.seed+'-'+hz+'.f64';
  if(expected&&(r.report().forward_mm!==expected.forward_mm||r.routeResult().passed!==expected.passed))throw Error('Trajectory differs from the paired swing trial.');
  fs.writeFileSync(path.join(dest,file),blob);
  cases.push({config:r.config,hz,file,samples:n,timestep_s:.002,passed:r.routeResult().passed,
   sha256:createHash('sha256').update(blob).digest('hex')});
 }finally{r.dispose();}
}
fs.writeFileSync(path.join(dest,'cases.json'),JSON.stringify(cases));
