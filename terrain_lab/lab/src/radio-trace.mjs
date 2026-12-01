// Decode the fixed little-endian F2 frame and the 8-byte cadence trailer.
export function decodeRadioTrace(input){
 const c=input.capture;
 const uint=v=>Number.isInteger(v)&&v>=0&&v<=0xffffffff;
 const bit=v=>v===0||v===1;
 if(!c||(c.bankStride!==undefined&&(!bit(c.bankStride)||(c.bankStride&&(c.traverse||c.autoGait||c.crawl||c.edge))))||!uint(c.id)||!c.id||(c.traverse!==undefined&&(!bit(c.traverse)||(c.traverse&&(c.autoGait||c.crawl||c.edge))))||(c.autoGait!==undefined&&(!bit(c.autoGait)||(c.autoGait&&(c.crawl||c.edge))))||(c.crawl!==undefined&&(!bit(c.crawl)||(c.crawl&&c.edge)))||![c.edge,c.knee,c.group,c.open].every(bit)||![c.roll,c.pitch].every(Number.isFinite)||
    typeof c.end!=='string'||!uint(c.count)||c.count>9000||!uint(input.count)||input.count>c.count||
    !Array.isArray(input.blocks)||input.blocks.length>input.count||!Array.isArray(input.warnings)||!input.warnings.every(s=>typeof s==='string'))
  throw Error('Повреждены сведения о записи Wi-Fi.');
 const frames=[];
 for(const text of input.blocks){
  if(typeof text!=='string'||text.length>5888)throw Error('Неверный размер пакета Wi-Fi.');
  const bytes=Uint8Array.from(atob(text),x=>x.charCodeAt(0));
  if(!bytes.length||bytes.length%276||frames.length+bytes.length/276>input.count)throw Error('Неполные кадры Wi-Fi.');
  const v=new DataView(bytes.buffer);
  for(let offset=0;offset<bytes.length;offset+=276){
   const u32=n=>v.getUint32(offset+n,true),f32=n=>v.getFloat32(offset+n,true);
   const floats=(addr,n)=>Array.from({length:n},(_,i)=>f32(addr+4*i));
   const seq=u32(0);
   if(seq!==frames.length)throw Error('Нарушен порядок кадров Wi-Fi.');
   const raw=floats(4,11),measured=floats(48,12),[forward,side,yaw,hz,adaptive]=floats(96,5);
   const [state,reason,attempts,speed,relief,roll,pitch,valid]=floats(116,8),angles=floats(148,12);
   const cycle={start_us:u32(196),late_us:u32(200),environment_us:u32(204),feedback_us:u32(208),work_us:u32(212),outcome:u32(216)};
   if(![...raw,...measured,...angles,forward,side,yaw,hz,attempts,speed,relief,roll,pitch].every(Number.isFinite)||
      !bit(adaptive)||!uint(valid)||valid>7||!uint(state)||state>5||!uint(reason)||reason>8||
      (cycle.outcome===0&&cycle.late_us+cycle.work_us>=20000))throw Error('Некорректный такт Wi-Fi '+seq);
   const joints=fn=>Array.from({length:12},(_,i)=>fn(i));
   const servo={load:joints(i=>v.getInt16(offset+220+2*i,true)),voltage_v:joints(i=>bytes[offset+244+i]/10),temperature_c:joints(i=>bytes[offset+256+i])};
   const f={time:seq*.02,raw,measured,command:{forward,side,yaw,hz,adaptive:!!adaptive},out:{state,reason,attempts,speed,relief,roll,pitch,valid,angles},cycle,servo};
   if(c.knee){
    const flags=u32(272);if(flags>31||(flags&15)&&!(flags&16))throw Error('Повреждён темп коленей.');
    f.kneeCadence={baseHz:f32(268),legs:flags&15};if(flags&16)f.command.requestedHz=0;
   }
   if(cycle.outcome){
    const joint=cycle.outcome-1;
    f.cutout=joint<12?{reason:'tracking',joint,error_deg:Math.abs(angles[joint]-measured[joint])}:
     {reason:({13:'imu',14:'deadline_before_target',15:'deadline_after_target'})[cycle.outcome]};
    f.cutout.time_s=cycle.start_us/1e6;
   }
   frames.push(f);
  }
 }
 if(frames.length!==input.count)throw Error('Часть кадров Wi-Fi отсутствует.');
 const warnings=[...input.warnings];
 if(frames.length<c.count&&!warnings.length)warnings.push('Получена начальная часть записи.');
 return {format:'terrain-trace-2',source:'hardware',frames,feedback_bus:c.group?'group':'single',
  config:{mode:'flat',seed:0,height:0,mass:1.35,voltage:10.5,noise:false,fault:'none',armPose:[c.roll,c.pitch],
   revision:c.bankStride?'bank-stride-v1':c.traverse?'traverse-v1':c.autoGait?'terrain-auto-v1':c.crawl?'crawl-v1':c.edge?'edge-swing-v1':'bank-stop-v1',...(c.knee?{kneeCadence:true}:{})},
  capture_end:c.end,capture_warnings:warnings};
}
