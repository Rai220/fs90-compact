// MCU control loop with synthetic devices versus the offline controller, then single-signal counterfactuals.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {newPolicy,drivePolicy} from '../lab/src/run.mjs';
import {crawlSignals} from '../lab/src/crawl-signals.mjs';
import {seedAttitude} from '../lab/src/arm-start.mjs';
const read=f=>fs.readFileSync(new URL(f,import.meta.url));
const wasm=new WebAssembly.Module(read('../lab/crawl.wasm')),capture=JSON.parse(read('crawl_example.json'));
const p=newPolicy(wasm);seedAttitude(p,capture.config);
let maxError=0,seen=0;
for(const f of capture.frames){
 const out=drivePolicy(p,f);
 assert.equal(out.state,f.out.state);assert.equal(out.reason,f.out.reason);
 maxError=Math.max(maxError,...out.angles.map((a,j)=>Math.abs(a-f.out.angles[j])));
 const m=p.crawlMask();assert.ok([0,1,2,4,8].includes(m));seen|=m;
}
assert.equal(seen,15);assert.ok(maxError<.01);assert.equal(capture.frames.at(-1).cutout.joint,5);

const cases=crawlSignals(wasm);
assert.deepEqual(cases.walk.map(v=>v.state),[1]);
assert.ok(cases.lag.some(v=>v.state===2&&v.reason===3));
assert.deepEqual(cases.stopped.map(v=>v.state),[1,2,3]);
assert.ok(cases.blind.every(v=>v.reason!==2&&v.state!==3));
assert.ok(cases.rise.some(v=>v.state===2&&v.reason===1));
console.log(JSON.stringify({native_frames:capture.frames.length,max_target_difference_deg:maxError,cases}));
