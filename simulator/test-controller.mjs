import fs from 'node:fs';
import os from 'node:os';
import {createHash} from 'node:crypto';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {execFileSync} from 'node:child_process';
import {gaitTargets} from './src/physics.mjs';
import {smoothTable} from './src/school-drives.mjs';
import {highTargets} from './src/threshold.mjs';
const root=fileURLToPath(new URL('..',import.meta.url)), test=path.join(root,'firmware/test/host');
const temp=fs.mkdtempSync(path.join(os.tmpdir(),'robodog-test-'));
try{
 const bin=path.join(temp,'bench');
 execFileSync(process.env.CXX||'c++',['-std=c++17','-I',test,'-I',path.join(root,'firmware/RoboDogTest'),path.join(test,'bench.cpp'),'-o',bin]);
 const rows=execFileSync(bin,{encoding:'utf8'}).trim().split('\n').map(s=>s.split(',').map(Number));
 let phase=0,amplitude=0,error=0;
 for(const row of rows.slice(0,140)){
  phase+=.02*1.15;amplitude=Math.min(1,amplitude+.04);const expected=gaitTargets(phase,amplitude);
  row.forEach((x,i)=>error=Math.max(error,Math.abs(x-expected[i])));
 }
 phase=0;amplitude=0;let blend=0;
 for(const row of rows.slice(140,280)){
  phase+=.02*1.45;amplitude=Math.min(1,amplitude+.04);blend=Math.min(1,blend+.2);
  const lo=gaitTargets(phase,amplitude),hi=highTargets(phase,amplitude);
  row.forEach((x,i)=>error=Math.max(error,Math.abs(x-lo[i]-blend*(hi[i]-lo[i]))));
 }
 let at=280;
 for(const f of [-1,0,1])for(const side of [-1,1]){
  phase=0;amplitude=0;
  const direction=f||1,inner=f?.25:-1;
  for(let i=0;i<70;i++){
   phase+=direction*.02*1.15;amplitude=Math.min(1,amplitude+.04);
   const expected=gaitTargets(phase,amplitude,side*direction>0?inner:1,side*direction<0?inner:1);
   rows[at++].forEach((x,j)=>error=Math.max(error,Math.abs(x-expected[j])));
  }
 }
 for(const f of [-1,0,1])for(const side of [-1,0,1]){
  if(!f&&!side)continue;
  phase=0;amplitude=0;
  const direction=f||1,inner=f?.25:-1;
  for(let i=0;i<100;i++){
   amplitude=Math.max(0,Math.min(1,amplitude+(i<70?.04:-.04)));
   if(amplitude)phase+=direction*.02*.95;
   const expected=gaitTargets(phase,amplitude,side*direction>0?inner:1,side*direction<0?inner:1,smoothTable);
   rows[at++].forEach((x,j)=>error=Math.max(error,Math.abs(x-expected[j])));
  }
 }
 if(rows.length!==1500||!Number.isFinite(error)||error>.002)throw Error('Controller angle mismatch '+error);
 const files=['firmware/RoboDogTest/RoboDogTest.ino','firmware/RoboDogTest/Feedback.h','firmware/RoboDogTest/TerrainGait.h','firmware/RoboDogTest/TerrainGaitTables.h','firmware/RoboDogTest/Actions.h','firmware/RoboDogTest/ActionFrames.h','firmware/test/host/bench.cpp','firmware/test/host/Arduino.h','firmware/test/host/Preferences.h'];
 const source_sha256=Object.fromEntries(files.map(f=>[f,createHash('sha256').update(fs.readFileSync(path.join(root,f))).digest('hex')]));
 const checks=['two physical ADC channels with independent synthetic millivolt values; six missing readings','blank FRONT, persisted ALL/FRONT/NONE and legacy v1 calibration','TERRAIN, RUN, CROUCH, BOW, PAW; joint bounds and automatic home','fragmented and oversized USB input and invalid ranges','bounded return, busy rejection and completion timeout','disconnect, ADC loss, position, battery and timing faults','onboard BOOT finite terrain walk without USB, stop and release'];
 fs.writeFileSync(path.join(root,'checks/controller_test.json'),JSON.stringify({host_command_tests:'passed',mock_io_checks:checks,compared_angles:rows.length*8,maximum_error_deg:error,hardware_executed:false,source_sha256},null,2)+'\n');
 console.log('Controller commands passed;',rows.length*8,'target angles within',error,'degrees.');
}finally{fs.rmSync(temp,{recursive:true,force:true});}
