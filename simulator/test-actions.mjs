// Compare the ESP32's action player with the browser, then exercise the same commands in MuJoCo.
import assert from 'node:assert/strict';
import {execFileSync} from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import load from '@mujoco/mujoco';
import {createActionPlayer} from './src/actions.mjs';
import {HOME, RAD, Run} from './src/physics.mjs';
import {profiles,smoothTable} from './src/school-drives.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const ids = ['run','crouch','bow','paw'];
const rounded = (n,digits=2)=>Number(n.toFixed(digits));
const channels = ['FL hip','FL knee','FR hip','FR knee','RL hip','RL knee','RR hip','RR knee'];

function compareFirmwareTargets() {
  execFileSync('python3',[path.join(here,'generate_actions.py'),'--check']);
  const dir=fs.mkdtempSync(path.join(os.tmpdir(),'fs90-action-'));
  try {
    const main=`
      #include "Actions.h"
      #include <cstdio>
      int main() {
        float start[8]={-14,47,-24,32,26,-52,15,-45}, out[8];
        const int counts[3]={1,8,40};
        for (int id=0;id<4;++id) for (int n:counts) {
          ActionPlayer player; player.start(static_cast<ActionId>(id),start,n);
          bool done=false;
          do {
            done=player.tick(out); std::printf("%d",int(done));
            for(float angle:out) std::printf(" %.7f",angle);
            std::puts("");
          } while(!done);
          if(!player.tick(out))return 1;
          for(int j=0;j<8;++j) if(out[j]!=homePose[j])return 2;
        }
      }`;
    const binary=path.join(dir,'parity');
    execFileSync(process.env.CXX||'c++',['-std=c++11','-I',path.join(here,'../firmware/RoboDogTest'),'-x','c++','-','-o',binary],{input:main});
    const rows=execFileSync(binary,{encoding:'utf8'}).trim().split('\n');
    const start=[-14,47,-24,32,26,-52,15,-45];
    let at=0,maximum=0;
    for(const id of ids) for(const cycles of [1,8,40]){
      const player=createActionPlayer(id,start,cycles);
      while(!player.finished){
        const [done,...reference]=rows[at++].split(' ').map(Number);
        const target=player.tick();
        assert.equal(Number(player.finished),done);
        for(let j=0;j<8;j++) maximum=Math.max(maximum,Math.abs(target[j]-reference[j]));
      }
      assert.deepEqual(player.tick(),HOME);
      player.reset();assert.equal(player.finished,false);
    }
    assert.equal(at,rows.length);assert.ok(maximum<.00002,maximum);
    return {frames:at,channels:8,max_abs_error_deg:rounded(maximum,7),start_pose_deg:start,cycles:[1,8,40]};
  }finally{fs.rmSync(dir,{recursive:true,force:true});}
}

function testAction(mj,id,friction,cycles=8){
  const walking=id==='walk';
  const drive={...profiles.front,gaitTable:smoothTable};
  const player=walking?null:createActionPlayer(id,HOME,cycles);
  const actionTicks=player?.durationTicks??createActionPlayer('run',HOME,cycles).durationTicks;
  const run=new Run(mj,'flat',0,friction,42,drive,false,true,player);
  try{
    const d=run.data,m=run.model;
    assert.ok(Math.abs(m.body_mass.reduce((a,b)=>a+b,0)*1000-196)<1e-7);
    const pads=[0,1,2,3].map(i=>mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM.value,'pad'+i));
    assert.ok(pads.every(g=>g>=0));
    // The capsule's central segment follows its local Z axis. The floor is world Z=0.
    const sole=g=>d.geom_xpos[3*g+2]-m.geom_size[3*g]-Math.abs(d.geom_xmat[9*g+8])*m.geom_size[3*g+1];
    const flightLengths=[],hipError=[0,0],clipped=channels.map(()=>0);
    let flight=0,allAirHeight=0,three=0,maxThree=0,maxLeftClearance=0,minChassis=Infinity,minPitch=Infinity;
    let speedStart, speedEnd, actionEnd, fullSpeedTicks=0,steadyFlightTicks=0;
    const pawX=[],z0=d.qpos[2],x0=d.qpos[0];
    const startTick=id==='run'||walking?(15+18)*10:0, endTick=id==='run'||walking?(15+18*(1+cycles))*10:0;
    for(let tick=1;tick<=(actionTicks+50)*10;tick++){
      run.tick(.95,walking&&tick<=actionTicks*10?1:0,0);
      assert.equal(run.fallen,false,id+' fell at '+run.time);
      if(tick===startTick)speedStart=d.qpos[0];
      if(tick===endTick)speedEnd=d.qpos[0];
      if(tick>actionTicks*10)continue;
      minChassis=Math.min(minChassis,d.qpos[2]);minPitch=Math.min(minPitch,run.attitude().pitch);
      const heights=pads.map(sole);
      if(d.ncon===0){flight++;allAirHeight=Math.max(allAirHeight,Math.min(...heights));}
      else if(flight){flightLengths.push(flight*2);flight=0;}
      if(tick>startTick&&tick<=endTick){
        fullSpeedTicks++;if(d.ncon===0)steadyFlightTicks++;
      }
      maxLeftClearance=Math.max(maxLeftClearance,heights[0]);
      const holdsLeft=d.sensordata[0]<.01&&[1,2,3].every(i=>d.sensordata[i]>.04)&&heights[0]>.001;
      three=holdsLeft?three+1:0;maxThree=Math.max(three,maxThree);
      if(id==='paw'&&[65,90,115,140,165].includes(tick/10))pawX.push(1000*(d.site_xpos[0]-d.qpos[0]));
      for(let j=0;j<8;j++)if(run.joints[j].clipped)clipped[j]++;
      for(const [k,j] of [0,2].entries())hipError[k]=Math.max(hipError[k],Math.abs(d.qpos[7+j]-d.ctrl[j])/RAD);
      if(tick===actionTicks*10){
        actionEnd={distance_mm:rounded(1000*(d.qpos[0]-x0)),time_s:rounded(run.time),peak_joint_torque_mNm:rounded(run.peakTorque*1000),
          joints:run.joints.map((s,j)=>({name:channels[j],peak_mNm:rounded(s.peak*1000),rms_mNm:rounded(1000*Math.sqrt(s.squares/run.ticks)),
            torque_limited_pct:rounded(clipped[j]*100/run.ticks)}))};
      }
    }
    if(flight)flightLengths.push(flight*2);
    const maxError=Math.max(...HOME.map((home,j)=>Math.abs(d.qpos[7+j]/RAD-home)));
    assert.ok(maxError<2&&Array.from(d.sensordata).every(f=>f>.05),JSON.stringify({id,maxError}));
    if(player){assert.equal(player.finished,true);assert.deepEqual(player.tick(),HOME);}
    const common={id,friction,cycles:walking||id==='run'?cycles:null,...actionEnd,
      all_four_feet_support_after_1s:true,final_max_home_error_deg:rounded(maxError),max_abs_tilt_deg:rounded(run.worstTilt),
      max_measured_front_hip_error_deg:hipError.map(x=>rounded(x)),fallen:false};
    if(id==='run'||walking){
      const clean=flightLengths.filter(ms=>ms>=6);
      return {...common,steady_speed_mm_s:rounded(1000*(speedEnd-speedStart)/((endTick-startTick)*.002)),
        contact_free_episodes_at_least_6ms:clean.length,longest_contact_free_ms:Math.max(0,...flightLengths),
        steady_contact_free_pct:rounded(100*steadyFlightTicks/fullSpeedTicks),max_simultaneous_sole_clearance_mm:rounded(1000*allAirHeight,3)};
    }
    if(id==='crouch'){
      const drop=1000*(z0-minChassis);assert.ok(drop>5 && run.worstTilt<1);
      return {...common,chassis_drop_mm:rounded(drop)};
    }
    if(id==='bow'){
      assert.ok(minPitch < -5.5);
      return {...common,nose_down_deg:rounded(-minPitch)};
    }
    const waves=pawX.slice(1).map((x,i)=>x-pawX[i]);
    assert.ok(maxThree*2>1500&&maxLeftClearance>.01&&waves.length===4&&waves.every((x,i)=>(i%2?x:-x)>8),JSON.stringify({friction,maxThree,maxLeftClearance,waves}));
    return {...common,left_forepaw_clearance_mm:rounded(maxLeftClearance*1000),continuous_three_feet_support_ms:maxThree*2,
      two_waves_signed_travel_mm:waves.map(x=>rounded(x))};
  }finally{run.dispose();}
}

const parity=compareFirmwareTargets(), mj=await load(), cases=[];
for(const mu of [.35,.65,.85]){
  const walk=testAction(mj,'walk',mu);cases.push(walk);
  const run=testAction(mj,'run',mu);cases.push(run);
  assert.ok(run.steady_speed_mm_s>2*walk.steady_speed_mm_s&&run.contact_free_episodes_at_least_6ms>=4&&run.max_simultaneous_sole_clearance_mm>0);
}
for(const n of [1,40])cases.push(testAction(mj,'run',.65,n));
for(const id of ['crouch','bow','paw'])for(const mu of [.35,.65,.85])cases.push(testAction(mj,id,mu));
const report={engine:'MuJoCo '+mj.mj_versionString(),physical_tests:0,profile:'2 FS90-FB + 6 FS90',mass_g:196,
  fixed_floor:'flat',command_dt_ms:20,integration_dt_ms:2,pwm_model:'position PD, torque/velocity envelope',
  walk_reference:'smooth 0.95 Hz',run_hz:50/18,run_comparison_window:'full cycles between run-in and run-out; same wall-clock interval for walk',
  flight_definition:'zero MuJoCo geometric contacts; reported events last at least 3 consecutive integration steps',
  parity,cases};
fs.writeFileSync(path.join(here,'../checks/motion_actions.json'),JSON.stringify(report,null,2)+'\n');
for(const r of cases)console.log(r.id,r.friction,r.cycles??'',r.steady_speed_mm_s??r.chassis_drop_mm??r.nose_down_deg??r.left_forepaw_clearance_mm);
console.log('Firmware/browser parity:',JSON.stringify(parity));
